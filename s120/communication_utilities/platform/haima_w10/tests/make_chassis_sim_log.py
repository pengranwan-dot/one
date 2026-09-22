#!/usr/bin/env python3
"""合成底盘日志生成器：离线构造 CGW 回帧，按 20/100ms 节奏写 candump -l 格式。

用途：明天先用 vcan + canplayer 回放，看程序显示
lon_confirm/str_confirm 从 requesting 变 confirmed，不动实车。

生成（在 communication_utilities 目录）：
  python3 platform/haima_w10/tests/make_chassis_sim_log.py --out /tmp/chassis_sim.log
回放：
  sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
  canplayer -I /tmp/chassis_sim.log vcan0=can0

场景时间线（相对秒）：
  0-5    全部 Standby=0，READY 前 0x50 缺帧（验证 general_seen 逻辑）
  5-15   0x50 出现 VehRdySts=1/HV=1，其余仍 Standby（此时应 requesting）
  15-35  EHB/MCU/EPS/Park WorkMode=3，Veh_RunMode=3（应 confirmed）
  35-45  EPS_ErrLevel=3（应只有转向降级，纵向保持 confirmed）
  45-55  恢复正常（应回到 confirmed）
  55-65  全部回 Standby=0（对应 Active 1->0 退出）
"""

from __future__ import annotations

import argparse


def checksum(data7: bytes) -> int:
    s = 0
    for b in data7:
        s = (s + b) & 0xFF
    return s ^ 0xFF


def finish(data7: bytearray, roll: int) -> bytes:
    data7[6] = (data7[6] & 0xF0) | (roll & 0x0F)
    data7[7] = 0
    data7[7] = checksum(bytes(data7[:7]))
    return bytes(data7)


def brake_frame(ehb_mode: int, roll: int) -> bytes:
    d = bytearray(8)
    # EHB_WorkMode 位域需与生成代码一致：byte0 bit7-4。
    d[0] = ((ehb_mode & 0x0F) << 4) & 0xF0
    return finish(d, roll)


def park_frame(park_mode: int, park_st: int, roll: int) -> bytes:
    d = bytearray(8)
    d[0] = ((park_mode & 0x0F) << 4) & 0xF0
    d[0] |= (park_st & 0x03) << 2
    return finish(d, roll)


def steer_frame(eps_mode: int, roll: int) -> bytes:
    d = bytearray(8)
    d[0] = ((eps_mode & 0x0F) << 4) & 0xF0
    return finish(d, roll)


def drive_frame(mcu_mode: int, roll: int) -> bytes:
    d = bytearray(8)
    d[0] = ((mcu_mode & 0x0F) << 4) & 0xF0
    return finish(d, roll)


def veh_state_frame(run_mode: int, eps_err: int, mcu_err: int, ehb_err: int, epb_err: int,
                    roll: int) -> bytes:
    d = bytearray(8)
    d[0] = ((run_mode & 0x0F) << 4) & 0xF0
    d[2] = ((mcu_err & 0x03) << 6) | ((ehb_err & 0x03) << 4) | ((eps_err & 0x03) << 2) | (
        epb_err & 0x03)
    return finish(d, roll)


def dyn_frame(roll: int) -> bytes:
    return finish(bytearray(8), roll)


def bat_frame(roll: int) -> bytes:
    return finish(bytearray(8), roll)


def general_frame(ready: int, hv: int, roll: int) -> bytes:
    d = bytearray(8)
    # 0x50: byte1 bit4-3=VehHVSts(2bit), bit2=VehRdySts(1bit)；其余0。
    d[1] = ((hv & 0x03) << 3) | ((ready & 0x01) << 2)
    return finish(d, roll)


def emit(out, t: float, can_id: int, data: bytes) -> None:
    out.append(f"({t:.3f}) can0 {can_id:03X}#{data.hex().upper()}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    lines: list[str] = []
    t = 0.0
    roll_20 = 0
    roll_100 = 0

    def step_20(ehb, eps, mcu, park, park_st, run, eps_err, mcu_err, ehb_err, epb_err,
                with_general, ready, hv):
        nonlocal t, roll_20, roll_100
        emit(lines, t, 0x2C5, brake_frame(ehb, roll_20))
        emit(lines, t, 0x1FA, steer_frame(eps, roll_20))
        emit(lines, t, 0x1F1, drive_frame(mcu, roll_20))
        emit(lines, t, 0x1F9, park_frame(park, park_st, roll_20))
        emit(lines, t, 0x2B5, dyn_frame(roll_20))
        roll_20 = (roll_20 + 1) & 0x0F
        if with_general:
            emit(lines, t, 0x050, general_frame(ready, hv, roll_100))
        # 100ms 帧每 5 个 20ms 步发一次。
        if int(t * 50) % 5 == 0:
            emit(lines, t, 0x23A, veh_state_frame(run, eps_err, mcu_err, ehb_err, epb_err,
                                                 roll_100))
            emit(lines, t, 0x22A, bat_frame(roll_100))
            roll_100 = (roll_100 + 1) & 0x0F

    def run_phase(dur, **kw):
        nonlocal t
        steps = int(dur / 0.02)
        for _ in range(steps):
            step_20(**kw)
            t += 0.02

    run_phase(5, ehb=0, eps=0, mcu=0, park=0, park_st=1, run=0, eps_err=0, mcu_err=0,
              ehb_err=0, epb_err=0, with_general=False, ready=0, hv=0)
    run_phase(10, ehb=0, eps=0, mcu=0, park=0, park_st=1, run=0, eps_err=0, mcu_err=0,
              ehb_err=0, epb_err=0, with_general=True, ready=1, hv=1)
    run_phase(20, ehb=3, eps=3, mcu=3, park=3, park_st=1, run=3, eps_err=0, mcu_err=0,
              ehb_err=0, epb_err=0, with_general=True, ready=1, hv=1)
    run_phase(10, ehb=3, eps=0, mcu=3, park=3, park_st=1, run=0, eps_err=3, mcu_err=0,
              ehb_err=0, epb_err=0, with_general=True, ready=1, hv=1)
    run_phase(10, ehb=3, eps=3, mcu=3, park=3, park_st=0, run=3, eps_err=0, mcu_err=0,
              ehb_err=0, epb_err=0, with_general=True, ready=1, hv=1)
    run_phase(10, ehb=0, eps=0, mcu=0, park=0, park_st=0, run=0, eps_err=0, mcu_err=0,
              ehb_err=0, epb_err=0, with_general=True, ready=1, hv=1)

    with open(args.out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"wrote {len(lines)} frames to {args.out}")


if __name__ == "__main__":
    main()
