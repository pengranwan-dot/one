#!/usr/bin/env python3
"""Takeover probe round 3: ALL four MOD frames active=1 at once.

Round 1/2 sent 0x76 only -> no reaction on any WorkMode. This round raises
Active on 0x73/0x74/0x75/0x76 simultaneously with zero-target payloads:
  brake  : CtrlMode=0 pedal, TgtPedpos=0, TgtPress=0
  park   : Enable=0 (no EPB action)
  steer  : CtrlMode=0 angle, TgtAngle=current(0 deg front), Spd=20 deg/s
  drive  : TgtGear=N, TgtSpd=0, limit=1km/h, TakeoverConfirm=1
Phase 1 (--pre-secs) sends all Active=0 baseline, phase 2 rising edge.
Usage: probe_all_active.py [can0] [--secs 5] [--pre-secs 1] [--dry-run]
"""
import argparse, os, socket, struct, sys, threading, time

DBC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "..", "platform", "haima_w10")
FMT = "=IB3x8s"

WANT = {
    0x73: {"MOD_Brk_Active": 1, "MOD_Brk_CtrlMode": 0,
           "MOD_Brk_TgtPedpos": 0, "MOD_Brk_TgtPress": 0},
    0x74: {"MOD_Prk_Active": 1, "MOD_Prk_Enable": 0},
    0x75: {"MOD_Str_Active": 1, "MOD_Str_CtrlMode": 0,
           "MOD_Str_TgtAngle": 0.0, "MOD_Str_TgtAngleSpd": 20.0},
    0x76: {"MOD_Drv_Active": 1, "MOD_Drv_CtrlMode": 1, "MOD_Drv_TgtGear": 0,
           "MOD_Drv_TgtPedpos": 0, "MOD_Drv_TgtVehSpd0": 0,
           "MOD_Drv_VehSpdLimit": 1.0, "MOD_USR_Cmd": 0,
           "MOD_Drive_TakeoverConfirm": 1},
}


def csum(d):
    s = 0
    for b in d[:7]:
        s = (s + b) & 0xFF
    return s ^ 0xFF


def build(db, fid, vals):
    msg = db.get_message_by_frame_id(fid)
    have = {s.name for s in msg.signals}
    missing = [k for k in vals if k not in have]
    if missing:
        raise SystemExit("DBC %03X missing signals: %s (present: %s)"
                         % (fid, missing, sorted(have)))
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

    frames = {}
    for fid, vals in WANT.items():
        act1 = build(db, fid, vals)
        act0 = build(db, fid, {k: (0 if k.endswith("_Active") else v)
                               for k, v in vals.items()})
        for arr in (act1, act0):
            arr[7] = csum(arr)
        frames[fid] = (act0, act1)
        print("0x%02X active=0: %s | active=1: %s"
              % (fid, act0.hex(" "), act1.hex(" ")))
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
            for fid, (act0, act1) in frames.items():
                raw = bytearray(act0 if phase["pre"] else act1)
                raw[6] = (raw[6] & 0xF0) | roll[0]
                raw[7] = csum(raw)
                s.send(struct.pack(FMT, fid, 8, bytes(raw)))
            roll[0] = (roll[0] + 1) & 0xF
            time.sleep(0.020)

    th = threading.Thread(target=sender)
    th.start()
    print("phase1 all active=0 x %.1fs" % args.pre_secs)
    time.sleep(args.pre_secs)
    phase["pre"] = False
    print("phase2 ALL ACTIVE rising edge -> probing %.1fs ... Ctrl+C aborts" % args.secs)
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
