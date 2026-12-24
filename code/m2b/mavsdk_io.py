#!/usr/bin/env python3
"""M2b 桥接（MAVSDK 侧，纯 asyncio——票据 12 实测：rclpy 与 mavsdk 同进程互锁）

职责:
  - mavsdk 遥测 → UDP 16100 发 JSON（ned/vel/q，30Hz 级）
  - UDP 16101 收 ros 侧控制帧 {"cmd":"track","ned":[..],"yaw":..} / {"cmd":"hold"}
  - FSM: HOLD(悬停流 2.5s) → offboard.start + arm → ENGAGED（UDP 16102 发 engaged 事件）
        → 收到 track 帧即 TRACK 跟随；track 帧断流 1.5s 回悬停保护
坐标: ros 侧统一 ENU；本进程只认 NED（换算在 ros 侧完成）
用法: python3 mavsdk_io.py

票94 遥操作注入（本文件=线上双进程桥的 MAVSDK 侧，改动行以本注释留痕；v1 只读规则
例外由票 94 票面明示。注意：票 94 票面原写「mavsdk_bridge.py 注入」作废——线上链
(m2b_route_flight.sh/m3_scene_flight.sh) 拉起的是本文件（票 12 拆双进程 UDP 交接的
MAVSDK 侧），mavsdk_bridge.py 为票 12 时代单进程旧桥不在线上链路；TRACK 断流悬停
先例(mavsdk_bridge.py:210-217)与本文件 :206-218 同构，注入语义照搬）：
  - `--manual-port N`（默认 0=关，不传=legacy 链路零改动）：本机 TCP 监听，行 JSON
    双向协议。上行 {"type":"mode","mode":"manual"|"auto"}（MANUAL 仅 ENGAGED 空闲悬停
    可进，退出=交还自动回 ENGAGED 悬停）与 {"type":"cmd","vx","vy","vz","wyaw"}
    （机体系：前/右/上 m/s + 偏航率 rad/s，桥内钳幅+0.5s 流式看门狗静默回零）。
    下行 {"type":"state",...}（ned/vel/q/fsm/manual_cmd/watchdog/fence ~20Hz）。
    MANUAL 态旁路 planner：ROS track 帧不消费；姿态翻滚看门狗对 MANUAL 同样生效。
  - `--fence N`（默认 0=关）：软围栏半宽 m（NED 原点=上电位置），越界朝外分量钳零
    （不 mutate 内部指令，退回自动解除；与 gateway_velocity 票 89 围栏同语义）。
  - MANUAL 推流 @20Hz 不断流——零速也是流,手柄断连桥接继续发零速流,PX4 failsafe
    不触发=稳悬停（81 §2.1 惯例）；第二道网=PX4 COM_OF_LOSS_T→Position（链路脚本
    参数钉扎）。
    票94 修复轮三（2026-10-03 方向轴互换诊断轮）:推流从 VelocityBodyYawspeed 改
    **VelocityNedYaw(dn,de,-vz,yaw_deg)**——根因实锤:MAVSDK-python 全系 yaw 量纲=度
    (VelocityBodyYawspeed.yawspeed_deg_s / VelocityNedYaw.yaw_deg),初版按 rad 传=
    转向指令缩小 57.3×(0.5rad/s 实测仅 0.4°/s)=转向死=用户「方向轴互换」体验根因;
    速度分量(m/s)无量纲问题,vx/vy 跟踪实测一直正确(沿机头 ±1°)。改为桥内自转
    机体系→NED（复用围栏 yaw 旋转式）+wyaw 桥内积分为 yaw 设定值(度在 push 边界
    换算),不再依赖 MAVSDK 机体系行为。线协议（cmd 帧机体系语义）不变。
"""
import asyncio
import json
import math
import re
import socket
import sys
import time

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw, VelocityNedYaw

from attitude_watchdog import AttitudeWatchdog

PORT_TELEM = 16100   # mavsdk -> ros
PORT_CTRL = 16101    # ros -> mavsdk
PORT_EVENT = 16102   # mavsdk -> ros（engaged 事件）

# 票94:MANUAL 指令适配域（机体系演示包络）+流式看门狗超时
MAN_VEL_MAX = (2.0, 2.0, 1.5)   # 前/右/上 m/s
MAN_YAWRATE_MAX = 1.0           # rad/s
MAN_CMD_TIMEOUT_S = 0.5         # 与狗端网关看门狗同窗（双层兜底的里层）
# 票94 修复轮:ENGAGED 前自起飞至悬停高度——速度档从地面推不动（推力/摩擦）,且 PX4
# COM_PRE_DISARM（默认 ~5s）会把「解锁未起飞」的机体自动落锁（实测实锤:接晚了=死杆）。
# 位置档从地面起飞是 m2b/m3 链验证过的路径,故爬升用位置悬停档完成,ENGAGED 即空中。
TAKEOFF_ALT_M = 2.5
TAKEOFF_TIMEOUT_S = 12.0

# 票60:PX4 failsafe 判定(statustext 与 px4.log 同源)。severity ≥ERROR 且命中
# 撞机/健康失效签名才触发——WARNING 级噪声(EKF reset 等)不停机。
_FAILSAFE_SEV = ('ERROR', 'CRITICAL', 'EMERGENCY')
_FAILSAFE_RE = re.compile(
    r'failsafe|land now|preflight fail|needs calibration|compass .*fault|'
    r'ekf .*(diverg|inconsist|fault)',
    re.IGNORECASE)

# 票71:姿态翻滚看门狗。PX4 failure_detector 需持续判据,翻滚类事件 fd_roll 仅
# 短暂跳变,commander 不 failsafe,唯一 statustext 触发器迟到到坠机后(票69 seg3
# 实锤:翻滚 4.5s 平台零动作)。双门(续二用户拍板):①倾角 45°/1s=正常飞行最大
# 倾角 26.4° 的 1.7× 裕度,兜倾翻型;②失控角速度 150°/s/1s,兜 seg3 型自旋主导
# 失控(真倾角全程≤29° 抓不住;正常三任务瞬时 |ω| max 111.5/116.4/112.2°/s 且
# 无持续≥0.8s>150 窗口,seg3 失控段持续 5.13s>180°/s)。
# 仅 ENGAGED/TRACK 判——介入前无 failsafe 通路,boot 段不判(gz-14540 实锤:
# 启动 yaw 对齐曾被错公式误读为伪倾角,公式已修,状态门语义保留)。
TILT_TRIP_DEG = 45.0
TILT_DWELL_S = 1.0
OMEGA_TRIP_DPS = 150.0
OMEGA_DWELL_S = 1.0


def yaw_enu_to_ned(yaw_enu):
    y = math.pi / 2.0 - yaw_enu
    return math.atan2(math.sin(y), math.cos(y))


def q_yaw(q):
    """NED 四元数 (w,x,y,z) → 偏航角 rad（围栏与 MANUAL 旋转共用,修复轮三提出）。"""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class IO:
    def __init__(self):
        self.sk_t = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sk_t.setblocking(False)   # 遥测发塞满即丢帧，绝不阻塞事件循环
        self.sk_c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sk_c.bind(('127.0.0.1', PORT_CTRL))
        self.sk_c.setblocking(False)
        self.sk_e = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd = None          # {"cmd":..,"ned":..,"yaw":..}
        self.cmd_t = 0.0

    def send_telem(self, ned, vel, q):
        pkt = json.dumps({'ned': ned, 'vel': vel, 'q': q}).encode()
        try:
            self.sk_t.sendto(pkt, ('127.0.0.1', PORT_TELEM))
        except BlockingIOError:
            pass  # 接收端未及时排空 → 丢帧（遥测宁缺勿阻塞）

    def send_event(self, name, reason=None):
        pkt = {'event': name}
        if reason:
            pkt['reason'] = reason
        self.sk_e.sendto(json.dumps(pkt).encode(),
                         ('127.0.0.1', PORT_EVENT))

    def poll_cmd(self):
        try:
            while True:
                data, _ = self.sk_c.recvfrom(4096)
                pkt = json.loads(data)
                if pkt.get('cmd') == 'track':
                    self.cmd = pkt
                    self.cmd_t = time.time()
                elif pkt.get('cmd') == 'hold':
                    self.cmd = None
        except BlockingIOError:
            pass


class ManualLink:
    """票94:遥操作 TCP 信道(本机监听,行 JSON 双向)——Windows 平台侧为客户端。

    上行 mode/cmd 帧→FSM;下行 state 帧(FSM tick 节奏 ~20Hz,最新遥测快照)。
    单客户端语义:新连接挤掉旧连接;写缓冲超限视为客户端僵死,挤掉重收;
    断连兜底=指令清零(零速流继续=悬停,watchdog 双层的外层在平台 WS 层)。
    """

    def __init__(self, fsm: 'FSM', port: int):
        self.fsm = fsm
        self.port = port
        self.writer = None

    async def serve(self):
        server = await asyncio.start_server(self._on_client, '0.0.0.0', self.port)
        print(f'[io] manual link listening :{self.port}', flush=True)
        async with server:
            await server.serve_forever()

    async def serve_owned(self, server):
        """测试入口:接受外部构建的 server(port=0 内核分配,测试取真实端口)。"""
        async with server:
            await server.serve_forever()

    async def _on_client(self, reader, writer):
        if self.writer is not None and self.writer is not writer:
            try:
                self.writer.close()
            except Exception:  # noqa: BLE001
                pass
        self.writer = writer
        print('[io] manual link connected', flush=True)
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                try:
                    pkt = json.loads(line)
                except Exception:  # noqa: BLE001
                    continue  # 非 JSON 行忽略(协议静默容错,与网关 /api/v1/cmd 同风格)
                self._handle(pkt)
        except Exception as e:  # noqa: BLE001
            print(f'[io] manual link 断开: {e!r}', flush=True)
        finally:
            if self.writer is writer:
                self.writer = None
            self.fsm.set_manual_cmd(0.0, 0.0, 0.0, 0.0)  # 断连兜底零速(悬停流继续)
            try:
                writer.close()
            except Exception:  # noqa: BLE001
                pass

    def _handle(self, pkt):
        t = pkt.get('type')
        if t == 'mode':
            ok, reason = self.fsm.request_manual(pkt.get('mode') == 'manual')
            self._send({'type': 'mode', 'ok': ok, 'reason': reason})
        elif t == 'cmd':
            self.fsm.set_manual_cmd(float(pkt.get('vx', 0.0)), float(pkt.get('vy', 0.0)),
                                    float(pkt.get('vz', 0.0)), float(pkt.get('wyaw', 0.0)))

    def _send(self, pkt):
        if self.writer is None:
            return
        try:
            if self.writer.transport.get_write_buffer_size() > 1 << 20:
                print('[io] manual link 写缓冲超限,挤掉客户端', flush=True)
                self.writer.close()
                self.writer = None
                return
            self.writer.write((json.dumps(pkt) + '\n').encode())
        except Exception:  # noqa: BLE001
            pass  # 下行尽力而为:遥测宁缺勿阻塞 FSM

    def send_state(self):
        """FSM tick 调用(~20Hz 下行)。"""
        f = self.fsm
        self._send({'type': 'state', 't': round(time.time(), 3), 'fsm': f.state,
                    'ned': [round(float(v), 3) for v in (f.ned_pos or (0.0, 0.0, 0.0))],
                    'vel': [round(float(v), 3) for v in (f.ned_vel or (0.0, 0.0, 0.0))],
                    'q': [round(float(v), 4) for v in (f.q or (1.0, 0.0, 0.0, 0.0))],
                    'manual_cmd': [round(float(v), 2) for v in f.man_cmd],
                    'watchdog_zeroed': bool(f.manual_zeroed),
                    'armed': bool(f.armed),
                    'fence_hit': bool(f.manual_fence_hit), 'fence': float(f.fence),
                    'fence_hit_axes': [bool(v) for v in f.fence_hit_axes],
                    'z_ceiling': float(f.z_ceiling), 'z_ceiling_hit': bool(f.z_ceiling_hit),
                    'fence_box': f.fence_box})


class FSM:
    def __init__(self, io: IO, drone: System, fence: float = 0.0,
                 fence_box: dict | None = None, z_ceiling: float = 0.0):
        self.io = io
        self.drone = drone
        self.state = 'HOLD'
        self.hold = None
        self.last_cmd = None
        self.t_state = time.time()
        self.started = False
        self.arm_tried = False
        self.arm_t = 0.0  # 票94:解锁时刻(自起飞超时基准)
        self.armed = False  # 票94:下行 state 快照(HUD 解锁态)
        self.ned_pos = None
        self.ned_vel = None  # 票94:下行 state 快照用
        # 票91:矩形围栏 {"n":[min,max],"e":[min,max]}(spawn 相对 m;None=旧方形 fence 口径)
        # 票60:非 None 即已判 failsafe——断 offboard 流+落停,事件重发给桥接
        self.failsafe = None
        self.fs_land_tried = False
        self.fs_events = 0
        self.t_fs_event = 0.0
        self.q = None  # 票71:最新姿态四元数 (w,x,y,z),遥测外流+翻滚看门狗共用
        self.w = None  # 票71 续二:最新机体角速度模 |ω| (deg/s),失控角速度门共用
        self.watchdog = AttitudeWatchdog(TILT_TRIP_DEG, TILT_DWELL_S,
                                         OMEGA_TRIP_DPS, OMEGA_DWELL_S)
        # 票94:MANUAL 态(仅 ENGAGED 空闲可进;退出=交还自动回 ENGAGED)
        self.fence = fence
        self.fence_box = fence_box
        # 票97:高度顶 m(ENU z 上限,0=关)——z 向无界爬升是「飞出地图」的洞之一
        self.z_ceiling = z_ceiling
        self.man_cmd = [0.0, 0.0, 0.0, 0.0]  # 机体系 vx,vy,vz,wyaw(上为正)
        self.man_t = 0.0                     # 最近一次 cmd 帧时刻(流式看门狗)
        self.manual_zeroed = False
        self.manual_fence_hit = False
        self.fence_hit_axes = [False, False, False, False]  # 票97:[n_min,n_max,e_min,e_max]
        self.z_ceiling_hit = False           # 票97:本拍高度顶钳制发生
        # 票94 修复轮三:yaw 设定值域(MANUAL 进入时对齐 EKF 航向;转向中按 wyaw 积分)
        self.man_yaw = None
        self.t_man_tick = 0.0  # 上次 MANUAL 推流时刻(wyaw 积分 dt 基准)

    def _clamp_into_domain(self, pos):
        """票97:位置点钳入作业域(矩形+高度顶;无围栏/参数缺失=原样)。

        用在 MANUAL→ENGAGED 交接:用户越界后切自动,hold 若原样取当前界外位置=机体
        定点悬停在界外(「无法飞回」实测根因之一);钳入域内=位置档自动飞回。"""
        if pos is None:
            return pos
        n, e, d = float(pos[0]), float(pos[1]), float(pos[2])
        if self.fence_box is not None:
            (n0, n1), (e0, e1) = self.fence_box['n'], self.fence_box['e']
            n = min(max(n, n0 + 0.5), n1 - 0.5)
            e = min(max(e, e0 + 0.5), e1 - 0.5)
        if self.z_ceiling > 0.0:
            d = max(d, -self.z_ceiling)
        return (n, e, d)

    def request_manual(self, on: bool):
        """票94:模式切换请求。MANUAL 仅 ENGAGED(空闲悬停)可进;退出交还自动。返回 (ok, reason)。"""
        if on:
            if self.state == 'MANUAL':
                return True, None
            if self.state != 'ENGAGED':
                return False, f'MANUAL 仅空闲悬停可进(当前 {self.state})'
            self.man_cmd = [0.0, 0.0, 0.0, 0.0]
            self.man_t = time.time()
            self.manual_zeroed = False
            self.man_yaw = q_yaw(self.q) if self.q is not None else 0.0  # 修复轮三
            self.t_man_tick = time.time()  # 修复轮三:进入即起算,首拍转向 dt 可用
            self.state = 'MANUAL'
            self.t_state = time.time()
            print('[io] → MANUAL(遥操作接管,planner 旁路)', flush=True)
            return True, None
        if self.state == 'MANUAL':
            self.hold = self._clamp_into_domain(self.ned_pos)  # 票97:界外交接=钳回域内自动飞回
            self.man_cmd = [0.0, 0.0, 0.0, 0.0]
            self.man_yaw = None  # 修复轮三:退出即弃,重进再对齐
            self.state = 'ENGAGED'
            self.t_state = time.time()
            print('[io] MANUAL 退出 → ENGAGED(交还自动,定点悬停)', flush=True)
        return True, None

    def set_manual_cmd(self, vx, vy, vz, wyaw):
        """票94:机体系指令(前/右/上 m/s+偏航率 rad/s),钳幅+刷新看门狗时戳。"""
        self.man_cmd = [
            max(-MAN_VEL_MAX[0], min(MAN_VEL_MAX[0], vx)),
            max(-MAN_VEL_MAX[1], min(MAN_VEL_MAX[1], vy)),
            max(-MAN_VEL_MAX[2], min(MAN_VEL_MAX[2], vz)),
            max(-MAN_YAWRATE_MAX, min(MAN_YAWRATE_MAX, wyaw)),
        ]
        self.man_t = time.time()

    def _manual_eff(self):
        """生效指令=钳幅指令经流式看门狗(静默回零)与软围栏(朝外钳零)两级修正。

        票94 修复轮三(方向轴互换诊断轮):返回 **NED 系** (dn,de,vz,yaw_sp_rad)——机体
        系→NED 自转在本桥做(复用围栏 yaw 旋转式),push 走 VelocityNedYaw;yaw 设定值:
        转向时按 wyaw 积分,松杆/看门狗回零时回贴当前 EKF 航向(设定值不跟丢实测航向,
        停转无回弹,长悬停无漂移)。yaw_sp 以 **rad** 返回,度换算在 push_vel 边界做
        (MAVSDK-python 全系 yaw 量纲=度:yawspeed_deg_s/yaw_deg——票94 初版按 rad 传
        =转向指令缩小 57.3×=转向死,即「方向轴互换」用户报告的根因;速度分量 m/s
        无量纲问题,跟踪实测一直正确)。
        """
        vx, vy, vz, wyaw = self.man_cmd
        now = time.time()
        watchdog_hit = (now - self.man_t) > MAN_CMD_TIMEOUT_S
        if watchdog_hit:
            vx = vy = vz = wyaw = 0.0
        self.manual_zeroed = bool(watchdog_hit)
        yaw = q_yaw(self.q) if self.q is not None else 0.0
        if self.man_yaw is None:
            self.man_yaw = yaw  # 修复轮三:域缺省兜底(单测直接构 FSM 场景)
        if abs(wyaw) < 1e-9:
            self.man_yaw = yaw  # 不转向:设定值回贴实测航向
        else:
            dt = min(0.2, max(0.0, now - self.t_man_tick)) if self.t_man_tick else 0.0
            self.man_yaw = (self.man_yaw + wyaw * dt + math.pi) % (2.0 * math.pi) - math.pi
        self.t_man_tick = now
        # 机体系 → NED 水平面(北=dn 东=de):前向沿航向,右向航向+90°
        cy, sy = math.cos(yaw), math.sin(yaw)
        dn = cy * vx - sy * vy
        de = sy * vx + cy * vy
        self.manual_fence_hit = False
        self.fence_hit_axes = [False, False, False, False]
        self.z_ceiling_hit = False
        if self.fence_box is not None and self.ned_pos is not None:
            # 票91:矩形围栏(绝对 bbox 内缩,spawn 相对逐轴)——朝外速度分量钳零(软钳同方形)
            # 票97:逐轴命中记录下行(前端定向引导);朝内分量永不钳=「越界朝内推杆可回」
            (n0, n1), (e0, e1) = self.fence_box['n'], self.fence_box['e']
            n, e = self.ned_pos[0], self.ned_pos[1]
            if n >= n1 and dn > 0:
                dn, self.manual_fence_hit, self.fence_hit_axes[1] = 0.0, True, True
            if n <= n0 and dn < 0:
                dn, self.manual_fence_hit, self.fence_hit_axes[0] = 0.0, True, True
            if e >= e1 and de > 0:
                de, self.manual_fence_hit, self.fence_hit_axes[3] = 0.0, True, True
            if e <= e0 and de < 0:
                de, self.manual_fence_hit, self.fence_hit_axes[2] = 0.0, True, True
        elif self.fence > 0.0 and self.ned_pos is not None:
            n, e = self.ned_pos[0], self.ned_pos[1]
            # 围栏按 NED 场地方向钳(指令已旋到 NED,直接钳朝外分量,不再旋回)
            if n >= self.fence and dn > 0:
                dn, self.manual_fence_hit, self.fence_hit_axes[1] = 0.0, True, True
            if n <= -self.fence and dn < 0:
                dn, self.manual_fence_hit, self.fence_hit_axes[0] = 0.0, True, True
            if e >= self.fence and de > 0:
                de, self.manual_fence_hit, self.fence_hit_axes[3] = 0.0, True, True
            if e <= -self.fence and de < 0:
                de, self.manual_fence_hit, self.fence_hit_axes[2] = 0.0, True, True
        # 票97:高度顶(只钳爬升,下降/平飞不受影响)
        if (self.z_ceiling > 0.0 and self.ned_pos is not None
                and -self.ned_pos[2] >= self.z_ceiling and vz > 0):
            vz, self.z_ceiling_hit = 0.0, True
        return dn, de, vz, self.man_yaw

    async def push_vel(self, dn, de, vz, yaw_sp_rad):
        # 票94 修复轮三:VelocityNedYaw(NED 速度+yaw 设定值),机体系→NED 旋转在
        # _manual_eff 完成;down 正=下,故 vz 取负;yaw **rad→deg** 边界换算
        # (MAVSDK-python VelocityNedYaw.yaw_deg——初版按 rad 传=57× 缩小=转向死);
        # 20Hz 不断流——零速也是流,手柄断连不触发 PX4 failsafe=稳悬停(81 §2.1 惯例)
        try:
            await asyncio.wait_for(
                self.drone.offboard.set_velocity_ned(
                    VelocityNedYaw(dn, de, -vz, math.degrees(yaw_sp_rad))), 0.5)
        except asyncio.TimeoutError:
            pass
        except Exception as e:  # noqa: BLE001
            print(f'[io] setpoint 异常: {e}', flush=True)

    async def tick_failsafe(self):
        if not self.fs_land_tried:
            self.fs_land_tried = True
            # 先断流(offboard.stop → PX4 失控保护兜底),再尽力下令落停;
            # 已撞机翻滚时 land 可能被拒,盲降由 PX4 failsafe 自行接管
            try:
                await asyncio.wait_for(self.drone.offboard.stop(), 2.0)
                print('[io] offboard 流已断(failsafe)', flush=True)
            except Exception as e:  # noqa: BLE001
                print(f'[io] offboard stop 异常: {e!r}', flush=True)
            try:
                await asyncio.wait_for(self.drone.action.land(), 3.0)
                print('[io] failsafe 落停下令', flush=True)
            except Exception as e:  # noqa: BLE001
                print(f'[io] land 下令异常(PX4 盲降兜底): {e!r}', flush=True)
        # 事件重发 3 次(UDP 尽力而为;桥接端幂等只认第一次)
        if self.fs_events < 3 and time.time() - self.t_fs_event > 0.5:
            self.io.send_event('failsafe', self.failsafe[:160])
            self.fs_events += 1
            self.t_fs_event = time.time()

    async def push(self, ned, yaw_ned):
        # MAVSDK PositionNedYaw 第4参=yaw_deg(度);线协议/内部恒 rad,换算钉在 push 边界
        # (票94 修复轮同原则,与 push_vel 一致;TRACK 轨迹跟踪 yaw 曾按 rad 直传=机头缩小
        # 57.3 倍静默偏,2026-10-03 修复)
        try:
            await asyncio.wait_for(
                self.drone.offboard.set_position_ned(
                    PositionNedYaw(ned[0], ned[1], ned[2], math.degrees(yaw_ned))), 0.5)
        except asyncio.TimeoutError:
            pass
        except Exception as e:  # noqa: BLE001
            print(f'[io] setpoint 异常: {e}', flush=True)

    async def tick(self):
        if self.ned_pos is None:
            return
        self.io.poll_cmd()
        # 票71:姿态翻滚看门狗双门(仅介入后判——介入前无 failsafe 通路;票94:MANUAL 同判)
        if (self.failsafe is None and self.state in ('ENGAGED', 'TRACK', 'MANUAL')):
            now = time.time()
            reason = self.watchdog.update_tilt(self.q, now) if self.q is not None else None
            if reason is None and self.w is not None:
                reason = self.watchdog.update_omega(self.w, now)
            if reason is not None:
                self.failsafe = reason
                print(f'[io] FAILSAFE 判定(姿态看门狗): {reason} '
                      f'—— 断流+落停+通知桥接', flush=True)
        if self.failsafe is not None:
            await self.tick_failsafe()
            return
        s = self.state
        if s == 'HOLD':
            self.hold = self.ned_pos
            await self.push(self.hold, 0.0)
            if time.time() - self.t_state > 2.5:
                self.state = 'ENGAGE'
                self.t_state = time.time()
                print('[io] → ENGAGE', flush=True)
        elif s == 'ENGAGE':
            await self.push(self.hold or self.ned_pos, 0.0)
            if not self.started:
                try:
                    await self.push(self.hold or self.ned_pos, 0.0)
                    await asyncio.wait_for(self.drone.offboard.start(), 2.0)
                    self.started = True
                    print('[io] offboard started', flush=True)
                except OffboardError as e:
                    print(f'[io] offboard start 拒绝: {e._result.result}', flush=True)
                    self.t_state = time.time()
                    return
                except asyncio.TimeoutError:
                    print('[io] offboard start 超时重试', flush=True)
                    self.t_state = time.time()
                    return
            if not self.arm_tried and time.time() - self.t_state > 1.0:
                try:
                    await asyncio.wait_for(self.drone.action.arm(), 2.0)
                    self.arm_tried = True
                    self.arm_t = time.time()
                    print('[io] armed', flush=True)
                except Exception as e:  # noqa: BLE001
                    print(f'[io] arm 失败重试: {e!r}', flush=True)
                    self.t_state = time.time()
                    return
            if self.arm_tried:
                # 票94:解锁即自起飞——位置档爬升到 TAKEOFF_ALT_M 悬停(推力/落地判据全交
                # PX4 位置控制器,与 m2b 位置起飞同路径);到高或超时才进 ENGAGED
                hold = self.hold or self.ned_pos
                await self.push((hold[0], hold[1], -TAKEOFF_ALT_M), 0.0)
                climbed = self.ned_pos is not None and self.ned_pos[2] < -(TAKEOFF_ALT_M - 0.8)
                if climbed or time.time() - self.arm_t > TAKEOFF_TIMEOUT_S:
                    self.state = 'ENGAGED'
                    self.hold = self.ned_pos  # 票94 修复轮:悬停点=当前空中位置——不更新会把
                    # 机体压回解锁前的地面目标点(实测:起飞→ENGAGED→被位置档按回地面)
                    self.io.send_event('engaged')
                    where = '空中' if climbed else '原地(起飞超时兜底,legacy 行为)'
                    print(f'[io] ENGAGED({where}) — 等 track 帧/遥操作接管', flush=True)
        elif s == 'ENGAGED':
            await self.push(self.hold or self.ned_pos, 0.0)
            if self.io.cmd is not None and time.time() - self.io.cmd_t < 0.5:
                self.state = 'TRACK'
                print('[io] track 帧 → TRACK', flush=True)
        elif s == 'TRACK':
            if self.io.cmd is not None and time.time() - self.io.cmd_t < 1.5:
                self.last_cmd = self.io.cmd
                await self.push(self.io.cmd['ned'], self.io.cmd['yaw'])
            elif self.last_cmd is not None and time.time() - self.io.cmd_t < 8.0:
                # 段间空档：保持最后指令而非冻结原地——无人机收敛到轨迹端点，
                # FSM 才能判定到达并推进下一段（2026-09-06 avoid case 死锁教训）
                await self.push(self.last_cmd['ned'], self.last_cmd['yaw'])
            else:
                print('[io] track 帧断流 → 悬停保护', flush=True)
                self.last_cmd = None
                self.hold = self.ned_pos
                self.io.cmd = None
                self.state = 'ENGAGED'
        elif s == 'MANUAL':
            # 票94:遥操作接管——ROS track 帧旁路(不消费,io.cmd 只在 TRACK 读);
            # 机体系零速也持续推流,offboard 存活信号不断(PX4 failsafe 不触发)
            eff = self._manual_eff()
            await self.push_vel(*eff)


async def amain(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--manual-port', type=int, default=0,
                        help='票94:遥操作 TCP 监听端口(0=关,legacy 链路零改动)')
    parser.add_argument('--fence', default='0',
                        help='票91:软围栏——单值=方形半宽 m(旧口径);或 n_min,n_max,e_min,e_max'
                             '=spawn 相对矩形(bbox 内缩矩形,drone_session 下发);0=关')
    parser.add_argument('--z-ceil', type=float, default=0.0,
                        help='票97:高度顶 m(ENU z 上限,0=关;drone_session 按 bbox 顶+2m 下发)')
    args = parser.parse_args(argv)

    io = IO()
    drone = System()
    print('[io] connecting udp://:14540 ...', flush=True)
    await drone.connect(system_address='udp://:14540')

    async def wait_conn():
        async for st in drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(wait_conn(), 60)
    print('[io] CONNECTED', flush=True)

    # 显式订流：解锁后 PX4 mavlink 带宽预算紧张，不订流的 LOCAL_POSITION_NED 会被饿死
    # 票94 兼容修:MAVSDK-python 3.x(环境实测 3.17.2)把 attitude_angular_velocity 改名
    # _body——getattr 双兼容(旧名 2.x 命中),数据同源=机体角速度;失配即 AttributeError
    # FATAL(mavsdk_io 整链起不来,遥操作与 m2b/m3 任务同炸)。
    rate_omega = getattr(drone.telemetry, 'set_rate_attitude_angular_velocity', None)         or getattr(drone.telemetry, 'set_rate_attitude_angular_velocity_body', None)
    try:
        await drone.telemetry.set_rate_position_velocity_ned(30.0)
        await drone.telemetry.set_rate_attitude_quaternion(30.0)
        if rate_omega is not None:
            await rate_omega(30.0)  # 票71 续二:失控角速度门
        # MAVSDK 3.x 已移除角速度定频 setter(流仍在,走默认流率)——跳过不视为失败
        print('[io] telemetry rate set 30Hz', flush=True)
    except Exception as e:  # noqa: BLE001
        print(f'[io] set_rate 失败: {e!r}', flush=True)

    # 票91:围栏双格式——4 逗号=spawn 相对矩形 {"n":[min,max],"e":[min,max]};单值=旧方形
    fence_box = None
    try:
        fvals = [float(v) for v in str(args.fence).split(',')]
    except ValueError:
        fvals = [0.0]
    if len(fvals) == 4:
        fence_box = {'n': fvals[:2], 'e': fvals[2:]}
        fence = max(abs(v) for v in fvals)  # 显示口径=最大半宽
    else:
        fence = fvals[0]
    fsm = FSM(io, drone, fence=fence, fence_box=fence_box, z_ceiling=args.z_ceil)
    link = ManualLink(fsm, args.manual_port) if args.manual_port else None

    async def pos_stream():
        async for pos in drone.telemetry.position_velocity_ned():
            fsm.ned_pos = (pos.position.north_m, pos.position.east_m,
                           pos.position.down_m)
            vel = (pos.velocity.north_m_s, pos.velocity.east_m_s,
                   pos.velocity.down_m_s)
            fsm.ned_vel = vel  # 票94:下行 state 快照
            # 票71:真实姿态四元数外流(原硬编码 identity——odom 朝向失真,且
            # 翻滚看门狗与桥接侧都无真实姿态可用)
            io.send_telem(fsm.ned_pos, vel, fsm.q or (1.0, 0.0, 0.0, 0.0))

    async def att_stream():
        async for q in drone.telemetry.attitude_quaternion():
            fsm.q = (q.w, q.x, q.y, q.z)

    async def omega_stream():
        # 票71 续二:机体角速度模 |ω|(deg/s)——失控角速度门数据源(IMU 级,
        # 不受 EKF 姿态跳变污染;正常飞行瞬时包络 max ~116°/s,阈值见 OMEGA_TRIP_DPS)
        omega_gen = getattr(drone.telemetry, 'attitude_angular_velocity', None)             or drone.telemetry.attitude_angular_velocity_body  # 票94 兼容修(3.x 改名,见上)
        async for av in omega_gen():
            fsm.w = math.sqrt(av.roll_rad_s ** 2 + av.pitch_rad_s ** 2
                              + av.yaw_rad_s ** 2) * 180.0 / math.pi

    async def armed_stream():
        # 票94:解锁态外流(state 帧 armed 字段,HUD/诊断用——落锁后指令无效要能一眼看出)
        async for a in drone.telemetry.armed():
            fsm.armed = a

    async def status_stream():
        # 票60:statustext 与 px4.log 同源。介入后(ENGAGED/TRACK)命中 failsafe
        # 签名即中止;起飞前 ERROR(arm 被 PX4 自拒,重试循环兜底)只记录不放大。
        async for st in drone.telemetry.status_text():
            sev = getattr(st.type, 'name', '')
            text = (st.text or '').strip()
            if not text:
                continue
            hit = sev in _FAILSAFE_SEV and _FAILSAFE_RE.search(text)
            if not hit:
                continue
            if fsm.state in ('ENGAGED', 'TRACK') and fsm.failsafe is None:
                fsm.failsafe = text
                print(f'[io] FAILSAFE 判定: {text} —— 断流+落停+通知桥接', flush=True)
            elif fsm.failsafe is None:
                print(f'[io] statustext(未介入,仅记录): {sev} {text}', flush=True)

    async def fsm_loop():
        while True:
            try:
                await fsm.tick()
            except Exception as e:  # noqa: BLE001
                print(f'[io] fsm_tick 异常: {e!r}', flush=True)
            if link is not None:
                link.send_state()
            await asyncio.sleep(0.05)

    tasks = [pos_stream(), att_stream(), omega_stream(), armed_stream(), status_stream(), fsm_loop()]
    if link is not None:
        tasks.append(link.serve())
    await asyncio.gather(*tasks)


def main():
    try:
        asyncio.run(amain(sys.argv[1:]))
    except asyncio.TimeoutError as e:
        print(f'[io] TIMEOUT: {e}', flush=True)
    except KeyboardInterrupt:
        pass
    except Exception as e:  # noqa: BLE001
        # 必须先打印再退出：os._exit 会吞掉解释器的 traceback（票据 12 教训）
        import traceback
        traceback.print_exc()
        print(f'[io] FATAL: {e!r}', flush=True)
    finally:
        import os
        os._exit(0)


if __name__ == '__main__':
    main()
