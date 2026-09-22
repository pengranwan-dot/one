#!/usr/bin/env python3
"""Takeover probe: send ONLY 0x76 MOD_DriveCmd0 requesting Automatic mode.

Phase 1 (--pre-secs, default 1.0s): Active=0 baseline so the VCU sees a clean
rising edge of MOD_Drv_Active when phase 2 starts.
Phase 2 (--secs, default 5.0s): Active=1, TgtGear=N, TgtSpd=0, limit=1km/h,
TakeoverConfirm=1. 20ms period, auto-stop. Usage:
  probe_76_takeover.py [can0] [--secs 5] [--pre-secs 1] [--dry-run]
"""
import argparse, os, socket, struct, sys, threading, time

DBC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "..", "platform", "haima_w10")
FRAME_ID = 0x76
FMT = "=IB3x8s"


def encode(msg, vals):
    data = dict(vals)
    for s in msg.signals:
        if "RollCnt" in s.name or "Checksum" in s.name:
            data[s.name] = 0
    return bytearray(msg.encode(data, strict=False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("iface", nargs="?", default="can0")
    ap.add_argument("--secs", type=float, default=5.0)
    ap.add_argument("--pre-secs", type=float, default=1.0)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    import cantools
    db = cantools.database.load_file(os.path.join(DBC_DIR, "haima_w10.dbc"))
    msg = db.get_message_by_frame_id(FRAME_ID)
    have = {s.name for s in msg.signals}
    want = {
        "MOD_Drv_Active": 1,
        "MOD_Drv_CtrlMode": 1,
        "MOD_Drv_TgtGear": 0,
        "MOD_Drv_TgtPedpos": -100.0,  # 0 踏板 = raw offset -100
        "MOD_Drv_TgtVehSpd0": -100.0,  # 0km/h = raw offset -100
        "MOD_Drv_VehSpdLimit": 1.0,
        "MOD_USR_Cmd": 0,
        "MOD_Drive_TakeoverConfirm": 1,
    }
    missing = [k for k in want if k not in have]
    if missing:
        print("present signals:", sorted(have))
        raise SystemExit("DBC name mismatch, missing: %s" % missing)

    def csum(d):
        s = 0
        for b in d[:7]:
            s = (s + b) & 0xFF
        return s ^ 0xFF

    base = encode(msg, want)
    pre = encode(msg, dict(want, MOD_Drv_Active=0))
    for arr, tag in ((base, "active=1"), (pre, "active=0")):
        arr[7] = csum(arr)
        print("%s payload: %s" % (tag, arr.hex(" ")))
    if args.dry_run:
        print("DRY-RUN: bus untouched")
        return 0

    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((args.iface,))
    stop = threading.Event()
    phase = {"pre": True}
    roll = [0]

    def sender():
        while not stop.is_set():
            raw = pre if phase["pre"] else base
            raw = bytearray(raw)
            raw[6] = (raw[6] & 0xF0) | roll[0]  # RollCnt low nibble byte6
            raw[7] = csum(raw)
            s.send(struct.pack(FMT, FRAME_ID, 8, bytes(raw)))
            roll[0] = (roll[0] + 1) & 0xF
            time.sleep(0.020)

    th = threading.Thread(target=sender)
    th.start()
    print("phase1 active=0 x %.1fs" % args.pre_secs)
    time.sleep(args.pre_secs)
    phase["pre"] = False
    print("phase2 ACTIVE RISING EDGE -> probing %.1fs ... Ctrl+C aborts" % args.secs)
    try:
        time.sleep(args.secs)
    except KeyboardInterrupt:
        print("aborted")
    finally:
        stop.set()
        th.join(timeout=1)
        s.close()
    print("probe stopped, bus quiet")
    return 0


if __name__ == "__main__":
    sys.exit(main())
