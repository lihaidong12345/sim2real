#!/usr/bin/env python3
"""C33/票39：MAVSDK 运行期 EKF2 参数钉扎（m2b EV 模式用；m3 走 m3_fly_offboard --ev）。

用法: python3 c33_param_pin.py --set EKF2_GPS_CTRL=0 --set EKF2_EV_CTRL=15 [超时s]
连接 udp://:14540（与 m3/m2b offboard 同口），逐项 set_param_int（bitmask 参数为 INT32），
ext 协议回退。钉扎结果逐行打印，失败非零退出。
"""
import argparse
import asyncio
import sys
import time

from mavsdk import System


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", action="append", default=[], help="NAME=VALUE(int)")
    ap.add_argument("--setf", action="append", default=[],
                    help="NAME=VALUE(float)（如 IMU_ACCEL_CUTOFF=10.0,gz 毛刺防线票39）")
    ap.add_argument("timeout", nargs="?", type=int, default=30)
    args = ap.parse_args()
    if not args.set and not args.setf:
        ap.error("--set 或 --setf 至少一项")

    drone = System()
    log("connecting udp://:14540 ...")
    await drone.connect(system_address="udp://:14540")

    async def _c():
        async for st in drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(_c(), args.timeout)
    log("CONNECTED")

    rc = 0
    for kv in args.set:
        name, _, raw = kv.partition("=")
        val = int(raw)
        try:
            await drone.param.set_param_int(name, val)
            log(f"[ok] {name}={val}")
        except Exception as exc:  # noqa: BLE001 — int 失败回退 ext 协议（ParamExtInt bitmask）
            try:
                await drone.param.set_param_ext_int(name, val)
                log(f"[ok/ext] {name}={val}")
            except Exception as exc2:  # noqa: BLE001
                log(f"[FAIL] {name}={val}: {exc} / ext: {exc2}")
                rc = 1
    for kv in args.setf:
        name, _, raw = kv.partition("=")
        val = float(raw)
        try:
            await drone.param.set_param_float(name, val)
            log(f"[ok/float] {name}={val}")
        except Exception as exc:  # noqa: BLE001
            log(f"[FAIL] {name}={val}: {exc}")
            rc = 1
    return rc


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except asyncio.TimeoutError:
        log("FATAL: 连接超时")
        raise SystemExit(2)
