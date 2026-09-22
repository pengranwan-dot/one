#!/usr/bin/env python3
"""SocketCAN integration test for communication_utilities_haima_w10.

Examples:
  # Test the already running process:
  ./utils/test_haima_process.py

  # Start the process and test it (arguments after -- are passed to it):
  ./utils/test_haima_process.py vcan0 --start -- \
      ./build/communication_utilities_haima_w10

The test prefers `cantools` (already used for codegen) to build valid
status frames; if cantools is unavailable it falls back to manual
byte construction. Only Python stdlib + optional cantools + SocketCAN.
"""

import argparse
import os
import signal
import socket
import struct
import subprocess
import sys
import time

COMMAND_IDS = {0x73, 0x74, 0x75, 0x76}  # MOD_Brake/Park/Steer/Drive
STATUS_IDS = {0x2C5, 0x1F9, 0x1FA, 0x1F1, 0x284, 0x23A, 0x2B5, 0x22A, 0x50}
DRIVE_ID = 0x76
FRAME_FORMAT = "=IB3x8s"

# MOD_Drv_TgtVehSpd0: (0.01, -100) kmph, bytes 2-3 big-endian (Motorola).
# 0 kmph -> raw (0+100)/0.01 = 10000 = 0x2710.
DRIVE_ZERO_SPEED_RAW = 10000


def placeholder_checksum(data7):
    return (sum(data7[:7]) ^ 0xFF) & 0xFF


def load_dbc():
    try:
        import cantools  # type: ignore
    except Exception:
        return None
    here = os.path.dirname(os.path.abspath(__file__))
    cand = [
        os.path.join(here, "..", "platform", "haima_w10", "haima_w10.dbc"),
        os.path.join(here, "haima_w10.dbc"),
    ]
    for p in cand:
        if os.path.exists(p):
            try:
                return cantools.database.load_file(p)
            except Exception:
                return None
    return None


_DB = load_dbc()

# (bid, {signal: value}) for a benign "autonomous, stopped, uncharged" state.
BASE_STATUS = {
    0x1F1: {"CGW_MCU_WorkMode": 3, "CGW_MCU_GearAct": 0, "CGW_MCU_RunDir": 0,
            "CGW_MCU_ThrotAct": 0, "CGW_MCU_MtrCurt": 0, "CGW_MCU_MtrSpd": 0},
    0x284: {"CGW_MCU_MtrTorqueAct": 0, "CGW_MCU_MtrTorquePeak": 100, "CGW_MCU_MtrTorque": 100},
    0x1F9: {"CGW_Park_WorkMode": 3, "CGW_Park_St": 0, "CGW_ParkRelseSwh_St": 0},
    0x1FA: {"CGW_EPS_WorkMode": 3, "CGW_EPS_StrTrq": 0, "CGW_EPS_StrWhlAngle": 0,
            "CGW_EPS_WhlSpd": 0},
    0x2C5: {"CGW_EHB_WorkMode": 3, "CGW_EHB_BrkPresur": 0, "CGW_EHB_BrkPedpos": 0},
    0x2B5: {"CGW_Veh_LongtdnalSpd": 0, "CGW_Veh_LongtdnalAccSpd": 0,
            "CGW_Veh_Curvture": 0, "CGW_Veh_RunDir": 0},
    0x23A: {"CGW_Veh_RunMode": 3, "CGW_Veh_RunLockRsn": 0, "CGW_VehEmgcySwh_St": 0,
            "CGW_Veh_ErrLevel": 0, "CGW_CANBusOff_St": 0, "CGW_ADEmgcyStop_St": 0,
            "CGW_PwrUpInhibit_Flt": 0},
    0x22A: {"CGW_BMS_VehBatSOC": 80, "CGW_BMS_BatVolt": 400, "CGW_BMS_BatTemp": 25,
            "CGW_BMS_ChgSt": 0, "CGW_BMS_ChgConnectSt": 0, "CGW_BMS_DisChgSt": 1},
    0x50: {"VehRdySts": 1, "VehHVSts": 1, "BcuChrgSts": 0, "BcuChrgMod": 0},
}


def valid_status_payload(can_id, roll=0, charging=False):
    vals = dict(BASE_STATUS.get(can_id, {}))
    if charging:
        if can_id == 0x22A:
            vals["CGW_BMS_ChgConnectSt"] = 1
            vals["CGW_BMS_ChgSt"] = 1
        if can_id == 0x23A:
            vals["CGW_Veh_RunLockRsn"] = 1
        if can_id == 0x50:
            vals["BcuChrgSts"] = 1
    if _DB is not None:
        try:
            msg = _DB.get_message_by_frame_id(can_id)
            data_in = {}
            for s in msg.signals:
                if "RollCnt" in s.name or "RllCnt" in s.name:
                    data_in[s.name] = roll & 0xF
                elif "Checksum" in s.name or "ChkSum" in s.name or "CheckSum" in s.name:
                    data_in[s.name] = 0
                elif s.name in vals:
                    # L3 conductor may override BASE_STATUS gear; cantools
                    # validates against min/max so clamp into range.
                    v = vals[s.name]
                    if s.minimum is not None and v < s.minimum:
                        v = s.minimum
                    if s.maximum is not None and v > s.maximum:
                        v = s.maximum
                    data_in[s.name] = v
                elif s.choices:
                    data_in[s.name] = list(s.choices)[0]
                else:
                    data_in[s.name] = s.minimum if s.minimum not in (None,) else 0
            raw = bytearray(msg.encode(data_in))
            raw[7] = placeholder_checksum(raw)
            return bytes(raw)
        except Exception:
            pass
    # Manual fallback: mode=3 in byte0 high nibble, zero elsewhere.
    data = bytearray(8)
    if can_id in (0x1F1, 0x1F9, 0x1FA, 0x2C5, 0x23A):
        data[0] = 0x30
    if can_id == 0x1F1 and not charging:
        data[0] = 0x30  # mode=3, gear N
    if can_id == 0x2B5:
        # acc 0 m/s^2 -> raw 4000 BE in bytes 0-1; speed 0 -> bytes 2-3 = 0
        data[0:2] = (4000).to_bytes(2, "big")
        data[2:4] = (0).to_bytes(2, "big")
        data[4:6] = (30000).to_bytes(2, "big")  # curvature 0
    if charging and can_id == 0x22A:
        data[6] |= 0x05  # ChgSt/ChgConnectSt bits (approx, cantools path is authoritative)
    data[6] = (data[6] & 0xF0) | (roll & 0x0F)
    data[7] = placeholder_checksum(data)
    return bytes(data)


def can_frame(can_id, data=b"\0" * 8):
    return struct.pack(FRAME_FORMAT, can_id, len(data), data)


def parse_args(argv=None):
    # NOTE: the process command must come before '--': e.g.
    #   test_haima_process.py vcan0 --duration 10 --start ./build/app
    # so the "interface" positional does not swallow the binary path.
    raw = sys.argv[1:] if argv is None else list(argv)
    command = []
    if "--" in raw:
        idx = raw.index("--")
        command = raw[idx + 1:]
        raw = raw[:idx]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface", nargs="?", default=None)
    parser.add_argument("--duration", type=float, default=6.0)
    parser.add_argument("--start", action="store_true")
    args = parser.parse_args(raw)
    args.command = command
    if args.start:
        if not args.command:
            parser.error("--start requires a process command after '--'")
    elif args.command:
        parser.error("process command requires --start")
    return args


def open_can(interface):
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((interface,))
    sock.settimeout(0.05)
    return sock


def select_interface(requested):
    if requested:
        return requested
    for candidate in ("vcan0", "can1", "can0"):
        if os.path.exists(f"/sys/class/net/{candidate}"):
            return candidate
    return "can0"


def drive_speed_raw(data):
    return int.from_bytes(data[2:4], "big")


def main():
    args = parse_args()
    args.interface = select_interface(args.interface)
    try:
        observer = open_can(args.interface)
        injector = open_can(args.interface)
    except OSError as exc:
        print(f"FAIL: cannot open SocketCAN interface {args.interface}: {exc}")
        return 2

    child = None
    if args.start:
        try:
            child = subprocess.Popen(args.command, start_new_session=True)
        except OSError as exc:
            print(f"FAIL: cannot start process: {exc}")
            return 2
        print(f"Started {' '.join(args.command)} (pid {child.pid})")

    half = args.duration / 2.0
    print(f"Testing communication_utilities_haima_w10 on {args.interface} for {args.duration:g}s")
    print("Expected TX: " + ", ".join(f"0x{x:02X}" for x in sorted(COMMAND_IDS)))
    print("Phase A: normal (autonomous, uncharged). Phase B: charging interlock.")
    print("cantools backend:", "yes" if _DB is not None else "no (manual fallback)")

    seen_tx = set()
    seen_rx = set()
    bad_checksum = 0
    roll_seen = {bid: set() for bid in COMMAND_IDS}
    drive_raw_phase_b = []
    t0 = time.monotonic()
    deadline = t0 + args.duration
    next_inject = 0.0
    roll = 0
    try:
        while time.monotonic() < deadline:
            now = time.monotonic()
            charging = (now - t0) >= half
            if now >= next_inject:
                for can_id in STATUS_IDS:
                    injector.send(can_frame(can_id, valid_status_payload(can_id, roll, charging)))
                roll = (roll + 1) & 0xF
                next_inject = now + 0.05
            try:
                raw = observer.recv(16)
            except socket.timeout:
                continue
            can_id, dlc, data = struct.unpack(FRAME_FORMAT, raw)
            can_id &= socket.CAN_EFF_MASK
            if can_id in COMMAND_IDS:
                seen_tx.add(can_id)
                payload = data[:dlc]
                if len(payload) >= 8:
                    if payload[7] != placeholder_checksum(payload):
                        bad_checksum += 1
                    else:
                        roll_seen[can_id].add(payload[6] & 0x0F)
                    if charging and can_id == DRIVE_ID:
                        drive_raw_phase_b.append(drive_speed_raw(payload))
                print(f"TX 0x{can_id:02X} [{dlc}] {payload.hex(' ')}")
            elif can_id in STATUS_IDS:
                seen_rx.add(can_id)
    finally:
        observer.close()
        injector.close()
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=2)

    if args.start and child is not None and child.returncode not in (0, -signal.SIGINT):
        print(f"FAIL: tested process exited with code {child.returncode}")
        return 1
    missing_tx = COMMAND_IDS - seen_tx
    if missing_tx:
        print("FAIL: process did not emit: " + ", ".join(f"0x{x:02X}" for x in sorted(missing_tx)))
        return 1
    if bad_checksum:
        print(f"FAIL: {bad_checksum} TX frames with invalid placeholder checksum")
        return 1
    for bid in COMMAND_IDS:
        if len(roll_seen[bid]) < 2:
            print(f"FAIL: 0x{bid:02X} RollCnt did not advance (seen {sorted(roll_seen[bid])})")
            return 1
    missing_rx = STATUS_IDS - seen_rx
    if missing_rx:
        print("FAIL: status frames not observed: " + ", ".join(f"0x{x:02X}" for x in sorted(missing_rx)))
        return 1
    # Charging interlock: drive target speed must stay at 0 kmph raw.
    if drive_raw_phase_b:
        bad = [r for r in drive_raw_phase_b if r != DRIVE_ZERO_SPEED_RAW]
        if bad:
            print(f"FAIL: charging phase drive speed raw not zero: sample {bad[:5]} "
                  f"(expected 0x{DRIVE_ZERO_SPEED_RAW:04X})")
            return 1
        print(f"PASS charging interlock: {len(drive_raw_phase_b)} drive frames all zero-speed.")
    else:
        print("WARN: no drive frames observed in charging phase; interlock not verified.")
    print("PASS: HAIMA_W10 process TX (+RollCnt/checksum) and status-frame path are active.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
