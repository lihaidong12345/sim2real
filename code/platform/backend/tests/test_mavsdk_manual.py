"""票94 无人机遥操作 · mavsdk_io MANUAL 态无头单测(假 mavsdk 模块,不起 SITL)。

注入点实锤:线上链拉起的是 code/m2b/mavsdk_io.py(票12 拆双进程 MAVSDK 侧),
票面写的 mavsdk_bridge.py 为旧单进程桥不在线上链路——本测试钉住 MANUAL 语义:
仅 ENGAGED 可进/退出交还自动/流式看门狗回零/软围栏朝外钳零/TCP 行 JSON 协议。
票94 修复轮三(方向轴互换诊断轮):推流钉 **VelocityNedYaw**(桥内自转机体系→NED
+yaw 设定值积分)——实测 PX4 body-yawspeed 字段不生效(0.5rad/s×3s 仅转 1.2°),
转向必须走 yaw 设定值通道;旋转矩阵钉死(前=沿航向/右=航向+90°)防回归。
SITL 真机 e2e(起降/接管/退出实测)按 grilling 拍板由用户在场时跑(挂账)。
"""
import asyncio
import importlib.util
import json
import math
import sys
import time
import types
from pathlib import Path

import pytest

M2B = Path(__file__).resolve().parents[3] / "m2b"  # code/m2b


def _install_fake_mavsdk():
    if 'mavsdk' in sys.modules:
        return
    mavsdk = types.ModuleType('mavsdk')

    class System:  # pragma: no cover - amain 才用,单测不触
        pass

    mavsdk.System = System
    offboard = types.ModuleType('mavsdk.offboard')

    class PositionNedYaw:
        def __init__(self, *a):
            self.args = a

    class VelocityBodyYawspeed:
        def __init__(self, forward, right, down, yawspeed):
            self.forward, self.right, self.down, self.yawspeed = forward, right, down, yawspeed

    class VelocityNedYaw:
        def __init__(self, north, east, down, yaw):
            self.north, self.east, self.down, self.yaw = north, east, down, yaw

    class OffboardError(Exception):
        pass

    offboard.PositionNedYaw = PositionNedYaw
    offboard.VelocityBodyYawspeed = VelocityBodyYawspeed
    offboard.VelocityNedYaw = VelocityNedYaw
    offboard.OffboardError = OffboardError
    mavsdk.offboard = offboard
    sys.modules['mavsdk'] = mavsdk
    sys.modules['mavsdk.offboard'] = offboard


def _load_mavsdk_io():
    _install_fake_mavsdk()
    sys.path.insert(0, str(M2B))
    spec = importlib.util.spec_from_file_location('mavsdk_io_under_test', M2B / 'mavsdk_io.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class FakeOffboard:
    def __init__(self):
        self.pos_calls = []
        self.vel_calls = []   # VelocityNedYaw(修复轮三起唯一推流通道)
        self.body_calls = []  # VelocityBodyYawspeed:修复轮三后必须恒空(钉死不再走机体系)

    async def set_position_ned(self, p):
        self.pos_calls.append(p.args)

    async def set_velocity_body(self, v):
        self.body_calls.append((v.forward, v.right, v.down, v.yawspeed))

    async def set_velocity_ned(self, v):
        self.vel_calls.append((v.north, v.east, v.down, v.yaw))


class FakeDrone:
    def __init__(self):
        self.offboard = FakeOffboard()


class RealIO:
    """绕开 UDP socket 的最小 IO 替身(poll_cmd 无外部输入)。"""

    def __init__(self):
        self.cmd = None
        self.cmd_t = 0.0

    def poll_cmd(self):
        pass

    def send_event(self, name, reason=None):
        pass


@pytest.fixture
def mio():
    mod = _load_mavsdk_io()
    return mod


def _engaged_fsm(mod, fence=2.0):
    fsm = mod.FSM(RealIO(), FakeDrone(), fence=fence)
    fsm.ned_pos = (0.0, 0.0, -0.2)
    fsm.ned_vel = (0.0, 0.0, 0.0)
    fsm.q = (1.0, 0.0, 0.0, 0.0)
    fsm.state = 'ENGAGED'
    return fsm


def test_manual_enter_only_from_engaged_and_exit_hands_back(mio):
    fsm = _engaged_fsm(mio)
    ok, reason = fsm.request_manual(True)
    assert (ok, fsm.state) == (True, 'MANUAL')
    # TRACK(任务在飞)不可进——票面「手动模式仅空闲可进入」
    fsm2 = _engaged_fsm(mio)
    fsm2.state = 'TRACK'
    ok2, reason2 = fsm2.request_manual(True)
    assert ok2 is False and '空闲' in reason2 and fsm2.state == 'TRACK'
    # 退出=交还自动:回 ENGAGED 且 hold=当前位置(定点悬停)
    ok3, _ = fsm.request_manual(False)
    assert ok3 is True and fsm.state == 'ENGAGED' and fsm.hold == (0.0, 0.0, -0.2)


@pytest.mark.asyncio
async def test_manual_streams_velocity_and_bypasses_track(mio):
    fsm = _engaged_fsm(mio)
    fsm.request_manual(True)
    # wyaw=0:转向积分按真实流逝时间,喂非零 wyaw 会引入 dt 依赖的微小 yaw_sp(机器一卡
    # 即 flaky)——轴映射钉扎用纯平移,转向积分另有 test_manual_wyaw_integrates_yaw_setpoint
    fsm.set_manual_cmd(1.0, 0.5, 0.2, 0.0)
    # TRACK 帧同时到达:MANUAL 态必须旁路(planner 输出不消费)
    fsm.io.cmd = {'cmd': 'track', 'ned': (5.0, 5.0, -5.0), 'yaw': 0.0}
    fsm.io.cmd_t = time.time()
    await fsm.tick()
    assert fsm.state == 'MANUAL'
    # 修复轮三:yaw=0(机头朝北)时 NED==机体系;down 取反(上为正),yaw 推送=度(0)
    dn, de, d, yaw_deg = fsm.drone.offboard.vel_calls[-1]
    assert (round(dn, 6), round(de, 6)) == (1.0, 0.5)
    assert d == -0.2 and abs(yaw_deg) < 1e-6
    assert fsm.drone.offboard.pos_calls == []  # 位置指令未被消费
    assert fsm.drone.offboard.body_calls == []  # 机体系推流已废(修复轮三钉死)


@pytest.mark.asyncio
async def test_track_push_yaw_rad_to_degrees(mio):
    """legacy TRACK 同族隐患修复钉扎:track 帧 yaw=rad(UDP 线协议)→ FSM.push 须换算成
    MAVSDK PositionNedYaw.yaw_deg(度)——按 rad 直传=机头设定值缩小 57.3 倍静默偏
    (π/2 被读成 1.57°),任务轨迹指标不受影响故此前测试全喂 yaw=0.0 测不出。"""
    fsm = _engaged_fsm(mio)
    fsm.state = 'TRACK'
    fsm.io.cmd = {'cmd': 'track', 'ned': (5.0, 5.0, -5.0), 'yaw': math.pi / 2}
    fsm.io.cmd_t = time.time()
    await fsm.tick()
    assert fsm.drone.offboard.vel_calls == []  # TRACK 走位置档不推速度
    n, e, d, yaw_deg = fsm.drone.offboard.pos_calls[-1]
    assert (n, e, d) == (5.0, 5.0, -5.0)
    assert abs(yaw_deg - 90.0) < 1e-3  # 度制:π/2 rad → 90°


@pytest.mark.asyncio
async def test_manual_rotation_follows_heading(mio):
    """修复轮三核心回归:机体系→NED 旋转钉死——前=沿航向,右=航向+90°(屏幕一致);
    yaw 推送=**度**(MAVSDK yaw_deg 量纲,初版按 rad 传=57× 缩小=转向死)。"""
    fsm = _engaged_fsm(mio)
    fsm.request_manual(True)
    half = math.sqrt(2) / 2
    # 机头朝东(yaw 90°):机体系前(1,0)→NED(0,1)=东;机体系右(0,1)→NED(-1,0)=南
    fsm.q = (half, 0.0, 0.0, half)
    fsm.set_manual_cmd(1.0, 0.0, 0.0, 0.0)
    await fsm.tick()
    dn, de, _, yaw_deg = fsm.drone.offboard.vel_calls[-1]
    assert abs(dn) < 1e-6 and abs(de - 1.0) < 1e-6   # 前进=沿机头(东)
    assert abs(yaw_deg - 90.0) < 1e-3                # yaw 设定值=当前航向,度制
    fsm.set_manual_cmd(0.0, 1.0, 0.0, 0.0)
    await fsm.tick()
    dn, de, _, _ = fsm.drone.offboard.vel_calls[-1]
    assert abs(dn + 1.0) < 1e-6 and abs(de) < 1e-6   # 右移=航向+90°(南)


@pytest.mark.asyncio
async def test_manual_wyaw_integrates_yaw_setpoint(mio):
    """修复轮三:转向走 yaw 设定值积分——wyaw=0.5rad/s 持续 0.1s → yaw_sp≈+0.05rad;
    松杆回贴当前 EKF 航向(无回弹无漂移)。"""
    fsm = _engaged_fsm(mio)
    fsm.request_manual(True)  # man_yaw 对齐 q → 0
    real_time = time.time
    t0 = real_time()
    # 拍1:转向(上拍时戳回拨 0.1s → dt=0.1)
    fsm.set_manual_cmd(0.0, 0.0, 0.0, 0.5)
    time.time = lambda: t0 + 0.1
    try:
        await fsm.tick()
        assert abs(fsm.man_yaw - 0.05) < 0.01
        # 拍2:松杆(wyaw=0)→ 回贴当前 EKF yaw=0
        fsm.set_manual_cmd(0.0, 0.0, 0.0, 0.0)
        t1 = t0 + 0.2
        time.time = lambda: t1
        await fsm.tick()
        assert abs(fsm.man_yaw) < 1e-9
    finally:
        time.time = real_time


@pytest.mark.asyncio
async def test_manual_watchdog_zeroes_on_silence(mio):
    fsm = _engaged_fsm(mio)
    fsm.request_manual(True)
    fsm.set_manual_cmd(1.0, 0.0, 0.0, 0.0)
    real_time = time.time
    t0 = real_time()
    time.time = lambda: t0 + 0.6  # 静默 >0.5s
    try:
        await fsm.tick()
    finally:
        time.time = real_time
    assert fsm.drone.offboard.vel_calls[-1] == (0.0, 0.0, 0.0, 0.0)
    assert fsm.manual_zeroed is True
    # 恢复发帧即解除
    fsm.set_manual_cmd(0.5, 0.0, 0.0, 0.0)
    await fsm.tick()
    assert fsm.manual_zeroed is False


@pytest.mark.asyncio
async def test_manual_fence_clamps_outward_with_yaw(mio):
    fsm = _engaged_fsm(mio, fence=2.0)
    fsm.request_manual(True)
    # 机头朝东(yaw 90°,NED 系):机体系前进 → 东分量 → 东边界钳零
    import math
    half = math.sqrt(2) / 2
    fsm.q = (half, 0.0, 0.0, half)  # yaw=π/2
    fsm.ned_pos = (0.0, 2.1, -0.2)  # e=2.1 ≥ fence
    fsm.set_manual_cmd(1.0, 0.0, 0.0, 0.0)
    eff = fsm._manual_eff()
    assert fsm.manual_fence_hit is True
    assert abs(eff[0]) < 1e-9 and abs(eff[1]) < 1e-9  # 前进分量整体钳零(纯朝外)
    # 北向边界不受东向越界影响:机头朝北(yaw 0)在同一点前进 → 北向朝内,放行
    fsm.q = (1.0, 0.0, 0.0, 0.0)
    fsm.set_manual_cmd(1.0, 0.0, 0.0, 0.0)
    eff2 = fsm._manual_eff()
    assert abs(eff2[0] - 1.0) < 1e-9


@pytest.mark.asyncio
async def test_manual_fence_box_rect_clamps_per_axis(mio):
    """票91:矩形围栏(bbox 内缩绝对矩形,spawn 相对逐轴钳)——kannonzaki 新 spawn(56,-10)
    实测边界值;逐轴独立,朝外钳零/朝内放行,与方形 fence 口径(上一用例)并存兼容。"""
    fsm = _engaged_fsm(mio)
    fsm.fence_box = {'n': [-19.5, 39.5], 'e': [-125.9, 13.9]}
    fsm.request_manual(True)
    fsm.q = (1.0, 0.0, 0.0, 0.0)  # 机头朝北:前进=+n
    fsm.ned_pos = (39.6, 0.0, -0.2)  # 北界 +39.5 外
    fsm.set_manual_cmd(1.0, 0.0, 0.0, 0.0)
    eff = fsm._manual_eff()
    assert fsm.manual_fence_hit is True and abs(eff[0]) < 1e-9  # 朝北钳零
    fsm.ned_pos = (0.0, 10.0, -0.2)  # 界内:东向前进放行(hit 态每次 _manual_eff 重算)
    fsm.set_manual_cmd(0.0, 1.0, 0.0, 0.0)
    eff2 = fsm._manual_eff()
    assert fsm.manual_fence_hit is False and abs(eff2[1] - 1.0) < 1e-9
    fsm.ned_pos = (0.0, 14.0, -0.2)  # 东界 +13.9 外
    fsm.set_manual_cmd(0.0, 1.0, 0.0, 0.0)
    eff3 = fsm._manual_eff()
    assert fsm.manual_fence_hit is True and abs(eff3[1]) < 1e-9  # 朝东钳零


@pytest.mark.asyncio
async def test_manual_link_tcp_protocol(mio):
    fsm = _engaged_fsm(mio)
    link = mio.ManualLink(fsm, 0)  # port 0=内核分配
    server = await asyncio.start_server(link._on_client, '127.0.0.1', 0)
    port = server.sockets[0].getsockname()[1]
    serve = asyncio.create_task(link.serve_owned(server))
    try:
        reader, writer = await asyncio.open_connection('127.0.0.1', port)
        writer.write((json.dumps({'type': 'mode', 'mode': 'manual'}) + '\n').encode())
        await writer.drain()
        # mode ack 行
        ack = json.loads((await asyncio.wait_for(reader.readline(), 3)).decode())
        assert ack == {'type': 'mode', 'ok': True, 'reason': None}
        assert fsm.state == 'MANUAL'
        # cmd 帧生效
        writer.write((json.dumps({'type': 'cmd', 'vx': 0.8, 'vy': -0.1, 'vz': 0.3, 'wyaw': 0.2}) + '\n').encode())
        await writer.drain()
        await asyncio.sleep(0.05)
        assert fsm.man_cmd == [0.8, -0.1, 0.3, 0.2]
        # 下行 state 帧(模拟 FSM tick 推流)
        link.send_state()
        st = json.loads((await asyncio.wait_for(reader.readline(), 3)).decode())
        assert st['type'] == 'state' and st['fsm'] == 'MANUAL' and st['fence'] == 2.0
        # 断连兜底:指令清零(零速流=悬停)。accept 循环不随客户端断开而终止,只 cancel。
        writer.close()
        await asyncio.sleep(0.1)
        assert fsm.man_cmd == [0.0, 0.0, 0.0, 0.0]
        assert link.writer is None
    finally:
        if not serve.done():
            serve.cancel()
            try:
                await serve
            except asyncio.CancelledError:
                pass


@pytest.mark.asyncio
async def test_manual_reject_when_not_engaged_via_link(mio):
    fsm = _engaged_fsm(mio)
    fsm.state = 'HOLD'
    link = mio.ManualLink(fsm, 0)
    server = await asyncio.start_server(link._on_client, '127.0.0.1', 0)
    port = server.sockets[0].getsockname()[1]
    serve = asyncio.create_task(link.serve_owned(server))
    try:
        reader, writer = await asyncio.open_connection('127.0.0.1', port)
        writer.write((json.dumps({'type': 'mode', 'mode': 'manual'}) + '\n').encode())
        await writer.drain()
        ack = json.loads((await asyncio.wait_for(reader.readline(), 3)).decode())
        assert ack['ok'] is False and fsm.state == 'HOLD'
        writer.close()
    finally:
        if not serve.done():
            serve.cancel()
            try:
                await serve
            except asyncio.CancelledError:
                pass


# ---------- 票97:高度顶 / 轴向命中 / 越界交接回域 ----------

@pytest.mark.asyncio
async def test_manual_z_ceiling_clamps_climb_only(mio):
    """票97:z 向无界爬升是「飞出地图」洞之一——高度顶只钳爬升,下降/平飞不受影响。"""
    fsm = _engaged_fsm(mio)
    fsm.fence = 0.0  # 关水平围栏,隔离 z 用例
    fsm.z_ceiling = 20.0
    fsm.request_manual(True)
    fsm.ned_pos = (0.0, 0.0, -20.5)  # z=20.5 已超顶
    fsm.set_manual_cmd(0.0, 0.0, 1.0, 0.0)  # 上推
    eff = fsm._manual_eff()
    assert fsm.z_ceiling_hit is True and abs(eff[2]) < 1e-9  # 爬升钳零
    fsm.set_manual_cmd(0.0, 0.0, -1.0, 0.0)  # 拉降
    eff2 = fsm._manual_eff()
    assert fsm.z_ceiling_hit is False and abs(eff2[2] + 1.0) < 1e-9  # 下降放行
    fsm.ned_pos = (0.0, 0.0, -5.0)  # 顶下:爬升放行
    fsm.set_manual_cmd(0.0, 0.0, 1.0, 0.0)
    eff3 = fsm._manual_eff()
    assert fsm.z_ceiling_hit is False and abs(eff3[2] - 1.0) < 1e-9


@pytest.mark.asyncio
async def test_manual_fence_axes_reported_and_inward_free(mio):
    """票97:命中轴下行(n_min,n_max,e_min,e_max)供 HUD 定向引导;越界后朝内推杆必须可回。"""
    fsm = _engaged_fsm(mio)
    fsm.fence_box = {'n': [-19.5, 39.5], 'e': [-125.9, 13.9]}
    fsm.request_manual(True)
    fsm.q = (1.0, 0.0, 0.0, 0.0)
    # 东界外:朝东推=命中 e_max(axes[3]),朝北分量不受影响
    fsm.ned_pos = (0.0, 14.0, -0.2)
    fsm.set_manual_cmd(0.5, 1.0, 0.0, 0.0)
    eff = fsm._manual_eff()
    assert fsm.manual_fence_hit is True
    assert eff[1] < 1e-9  # 朝东钳零
    assert fsm.fence_hit_axes == [False, False, False, True]
    # 同点朝内(向西)推:放行=「无法飞回」的解药钉扎
    fsm.set_manual_cmd(0.0, -1.0, 0.0, 0.0)
    eff2 = fsm._manual_eff()
    assert fsm.manual_fence_hit is False and abs(eff2[1] + 1.0) < 1e-9
    assert fsm.fence_hit_axes == [False, False, False, False]


@pytest.mark.asyncio
async def test_manual_exit_outside_domain_clamps_hold_back(mio):
    """票97:越界后交还自动,hold 原样取界外位置=机体定点悬停界外(「无法飞回」根因之一);
    交接时钳回域内(位置档自动飞回),高度顶同步钳。"""
    fsm = _engaged_fsm(mio)
    fsm.fence_box = {'n': [-19.5, 39.5], 'e': [-125.9, 13.9]}
    fsm.z_ceiling = 20.0
    fsm.request_manual(True)
    fsm.ned_pos = (45.0, 130.0, -25.0)  # n/e 双越界(n>39.5, e>13.9)+z 超顶
    ok, _ = fsm.request_manual(False)
    assert ok is True and fsm.state == 'ENGAGED'
    assert fsm.hold == (39.0, 13.4, -20.0)  # n/e 钳到界内 0.5m 余量,d 钳到 -z_ceiling
