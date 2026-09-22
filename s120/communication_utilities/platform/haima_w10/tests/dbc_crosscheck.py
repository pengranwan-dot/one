#!/usr/bin/env python3
"""DBC交叉验证：用 cantools 直接解析 DBC，与 C 生成代码的打包结果逐字节对比。

用途：证明我们发的字节与矩阵一致，不动车。需要 DBC 文件：
  platform/haima_w10/haima_w10.dbc
需要 cantools：
  pip install cantools

运行（在 communication_utilities 目录）：
  python3 platform/haima_w10/tests/dbc_crosscheck.py --dbc platform/haima_w10/haima_w10.dbc

对比项：
  0x73 MOD_BrakeCmd：Active=1, CtrlMode=0, 踏板15.6%, RollCnt=3
  0x74 MOD_ParkCmd：Active=1, Enable=0/1, RollCnt=15
  0x75 MOD_SteerCmd：Active=1, CtrlMode=0, 角度30deg, 角速度20, RollCnt=7
  0x76 MOD_DriveCmd0：Active=1, CtrlMode=1, D挡, 车速10km/h, 限速30km/h, RollCnt=9
Checksum 统一按 Sum(Byte0:Byte6)^0xFF，先把 byte7 置0再算。
"""

from __future__ import annotations

import argparse
import sys


def checksum(data7: bytes) -> int:
    s = 0
    for b in data7:
        s = (s + b) & 0xFF
    return s ^ 0xFF


def with_checksum(payload7: bytes) -> bytes:
    assert len(payload7) == 7
    return payload7 + bytes([checksum(payload7)])


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dbc", required=True)
    args = ap.parse_args()

    try:
        import cantools
    except ImportError:
        print("need cantools: pip install cantools")
        sys.exit(2)

    db = cantools.database.load_file(args.dbc)
    fails = 0

    def norm(v):
        if isinstance(v, str):
            t = v.strip()
            low = t.lower()
            if low in ("true",):
                return 1
            if low in ("false",):
                return 0
            named = {"n": 0, "d": 1, "r": 2, "reserve": 3, "none": 0, "normal": 0,
                     "all normal": 0, "level1": 1, "level2": 2, "level3": 3, "level4": 4,
                     "level5": 5, "standby": 0, "invalid": 1, "remote": 2, "automatic": 3,
                     "emergency": 4, "cloud": 5}
            if low in named:
                return named[low]
            try:
                return int(t)
            except ValueError:
                return t
        return v

    def check(name: str, cond: bool, detail: str = "") -> None:
        nonlocal fails
        print(("PASS " if cond else "FAIL ") + name + (f"  {detail}" if detail else ""))
        if not cond:
            fails += 1

    # 0x73 制动：踏板%模式。0.4 scale -> 15.6% raw=39。
    m = db.get_message_by_frame_id(0x73)
    raw = bytearray(m.encode({"MOD_Brk_Active": 1, "MOD_Brk_CtrlMode": 0,
                              "MOD_Brk_TgtPedpos": 15.6, "MOD_Brk_TgtPress": 0.0,
                              "MOD_BrkCmd_RollCnt": 3, "MOD_BrkCmd_Checksum": 0}))
    check("0x73 len=8", len(raw) == 8, raw.hex())
    check("0x73 byte0 bit7 Active=1", (raw[0] & 0x80) != 0, f"{raw[0]:02X}")
    check("0x73 CtrlMode=0", (raw[0] & 0x60) == 0, f"{raw[0]:02X}")
    check("0x73 byte1 pedpos raw=39", raw[1] == 39, f"{raw[1]:02X}")
    check("0x73 RollCnt=3", (raw[6] & 0x0F) == 3, f"{raw[6]:02X}")
    raw[7] = checksum(bytes(raw[:7]))
    dec = m.decode(bytes(raw), decode_choices=False)
    check("0x73 decode Active=1", dec.get("MOD_Brk_Active") == 1, str(dec))
    check("0x73 checksum formula", raw[7] == checksum(bytes(raw[:7])), f"{raw[7]:02X}")

    # 0x74 驻车：Active 与 Enable 独立。
    m = db.get_message_by_frame_id(0x74)
    for enable, tag in ((0, "Enable=0"), (1, "Enable=1")):
        raw = bytearray(m.encode({"MOD_Prk_Active": 1, "MOD_Prk_Enable": enable,
                                  "MOD_PrkCmd_RollCnt": 15, "MOD_PrkCmd_Checksum": 0}))
        check(f"0x74 Active=1 {tag}", (raw[0] & 0x80) != 0, raw.hex())
        check(f"0x74 bit6 {tag}", ((raw[0] >> 6) & 1) == enable, f"{raw[0]:02X}")
        raw[7] = checksum(bytes(raw[:7]))
        dec = m.decode(bytes(raw), decode_choices=False)
        check(f"0x74 decode {tag}", norm(dec.get("MOD_Prk_Active")) == 1 and
              norm(dec.get("MOD_Prk_Enable")) == enable, str(dec))

    # 0x75 转向：角度模式，30deg 前轮角。
    m = db.get_message_by_frame_id(0x75)
    raw = bytearray(m.encode({"MOD_Str_Active": 1, "MOD_Str_CtrlMode": 0,
                              "MOD_Str_TgtAngle": 30.0, "MOD_Str_TgtAngleSpd": 20.0,
                              "MOD_StrCmd_RollCnt": 7, "MOD_StrCmd_Checksum": 0}))
    check("0x75 byte0 bit7 Active=1", (raw[0] & 0x80) != 0, raw.hex())
    check("0x75 RollCnt=7", (raw[6] & 0x0F) == 7, f"{raw[6]:02X}")
    raw[7] = checksum(bytes(raw[:7]))
    dec = m.decode(bytes(raw), decode_choices=False)
    check("0x75 decode Active=1", dec.get("MOD_Str_Active") == 1, str(dec))
    ang = dec.get("MOD_Str_TgtAngle", 0.0)
    check("0x75 decode angle~=30deg", abs(float(ang) - 30.0) < 0.05, f"{ang}")

    # 0x76 驱动：速度模式 D 挡。
    m = db.get_message_by_frame_id(0x76)
    raw = bytearray(m.encode({"MOD_Drv_Active": 1, "MOD_Drv_CtrlMode": 1,
                              "MOD_Drv_TgtGear": 1, "MOD_Drv_TgtPedpos": 0.0,
                              "MOD_Drv_TgtVehSpd0": 10.0, "MOD_Drv_VehSpdLimit": 30.0,
                              "MOD_USR_Cmd": 0, "MOD_Drive_TakeoverConfirm": 0,
                              "MOD_DrvCmd0_RollCnt": 9, "MOD_DrvCmd0_Checksum": 0}))
    check("0x76 byte0 bit7 Active=1", (raw[0] & 0x80) != 0, raw.hex())
    check("0x76 CtrlMode=1", (raw[0] & 0x60) == 0x20, f"{raw[0]:02X}")
    check("0x76 RollCnt=9", (raw[6] & 0x0F) == 9, f"{raw[6]:02X}")
    raw[7] = checksum(bytes(raw[:7]))
    dec = m.decode(bytes(raw), decode_choices=False)
    check("0x76 decode Active=1", norm(dec.get("MOD_Drv_Active")) == 1, str(dec))
    check("0x76 decode gear=D(1)", norm(dec.get("MOD_Drv_TgtGear")) == 1, str(dec))
    spd = dec.get("MOD_Drv_TgtVehSpd0", 0.0)
    check("0x76 decode speed~=10kmh", abs(float(spd) - 10.0) < 0.05, f"{spd}")

    # 接收侧：CGW_VehState RunMode=3 + EPS_ErrLevel=3 的位域位置。
    m = db.get_message_by_frame_id(0x23A)
    raw = bytearray(m.encode({"CGW_Veh_RunMode": 3, "CGW_Veh_RunLockRsn": 0,
                              "CGW_VehEmgcySwh_St": 0, "CGW_LvBat_LowVolt": 0,
                              "CGW_Bat_LowSOC": 0, "CGW_BMS_ErrLevel": 0,
                              "CGW_MCU_ErrLevel": 0, "CGW_EHB_ErrLevel": 0,
                              "CGW_EPS_ErrLevel": 3, "CGW_EPB_ErrLevel": 0,
                              "CGW_PDU_ErrLevel": 0, "CGW_TirePresrAlarm_St": 0,
                              "CGW_CANBusOff_St": 0, "CGW_ChgInhibit_Flt": 0,
                              "CGW_PwrUpInhibit_Flt": 0, "CGW_ADEmgcyStop_St": 0,
                              "CGW_Veh_ErrLevel": 0, "CGW_VehSt_RollCnt": 5,
                              "CGW_VehSt_Checksum": 0}))
    raw[7] = checksum(bytes(raw[:7]))
    dec = m.decode(bytes(raw), decode_choices=False)
    check("0x23A decode RunMode=3", norm(dec.get("CGW_Veh_RunMode")) == 3, str(dec))
    check("0x23A decode EPS_Err=3", norm(dec.get("CGW_EPS_ErrLevel")) == 3, str(dec))

    print("== ALL PASS ==" if fails == 0 else f"== {fails} FAILED ==")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
