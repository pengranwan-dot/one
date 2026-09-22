#!/usr/bin/env python3
"""SocketCAN integration test for communication_utilities_s120c.

Examples:
  # Test the already running process:
  ./utils/test_s120c_process.py

  # Start the process and test it (arguments after -- are passed to it):
  ./utils/test_s120c_process.py can0 --start -- \
      ./build/communication_utilities_s120c

The test is deliberately dependency-free: it only uses Python's SocketCAN
support and the standard library.
"""

import argparse
import os
import signal
import socket
import struct
import subprocess
import sys
import time


COMMAND_IDS = {0x111, 0x112, 0x113, 0x114}
STATUS_IDS = {0x211, 0x213, 0x215, 0x217, 0x240, 0x250}
STEER_ID = 0x113
EXPECTED_ZERO_CURVATURE_RAW = 30000  # (0 - (-3)) / 0.0001 = 0x7530
FRAME_FORMAT = "=IB3x8s"


def can_frame(can_id, data=b"\0" * 8):
    return struct.pack(FRAME_FORMAT, can_id, len(data), data)


def valid_status_payload(can_id):
    """Build benign S120C status frames, not just checksum-valid zero frames."""
    data = bytearray(8)

    # Work-mode fields: 3 = autonomous.  The fields occupy bits 7..4.
    if can_id in (0x211, 0x213, 0x215, 0x217, 0x240):
        data[0] = 0x30

    if can_id == 0x217:  # CDCU_DriveStatus: autonomous mode, actual gear D.
        data[0] = 0x34  # mode=3 in bits 7..4, gear D=1 in bits 3..2

    if can_id == 0x215:  # CDCU_SteerStatus: zero angle and zero wheel speed.
        data[2:4] = (18000).to_bytes(2, "big")  # 18000 * .005 - 90 = 0 deg
        data[4:6] = (18000).to_bytes(2, "big")  # 18000 * .01 - 180 = 0 deg/s

    if can_id == 0x250:  # CDCU_VehDyncState: zero speed, acceleration, curvature.
        data[0:2] = (4000).to_bytes(2, "big")   # 4000 * .01 - 40 = 0 m/s^2
        data[2:4] = (0).to_bytes(2, "big")      # 0 * .00390625 = 0 km/h
        data[4:6] = (30000).to_bytes(2, "big")  # 30000 * .0001 - 3 = 0 curvature

    # S120C uses XOR(0xff) of the sum of bytes 0..6 as byte 7.
    data[7] = (sum(data[:7]) ^ 0xFF) & 0xFF
    return bytes(data)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface", nargs="?", default=None)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument(
        "--start", action="store_true",
        help="start the command following '--' and stop it after the test",
    )
    parser.add_argument(
        "command", nargs=argparse.REMAINDER,
        help="process command; required with --start",
    )
    args = parser.parse_args()
    if args.start:
        if not args.command or args.command[0] != "--":
            parser.error("--start requires a process command after '--'")
        args.command = args.command[1:]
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
            observer.close()
            injector.close()
            return 2
        print(f"Started {' '.join(args.command)} (pid {child.pid})")

    print(f"Testing communication_utilities_s120c on {args.interface} for {args.duration:g}s")
    print("Expected TX: " + ", ".join(f"0x{x:03X}" for x in sorted(COMMAND_IDS)))
    print("Injecting valid status frames: " + ", ".join(f"0x{x:03X}" for x in sorted(STATUS_IDS)))

    seen_tx = set()
    seen_rx = set()
    curvature_values = set()
    deadline = time.monotonic() + args.duration
    next_inject = 0.0
    try:
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_inject:
                for can_id in STATUS_IDS:
                    injector.send(can_frame(can_id, valid_status_payload(can_id)))
                next_inject = now + 0.05
            try:
                raw = observer.recv(16)
            except socket.timeout:
                continue
            can_id, dlc, data = struct.unpack(FRAME_FORMAT, raw)
            can_id &= socket.CAN_EFF_MASK
            if can_id in COMMAND_IDS:
                seen_tx.add(can_id)
                if can_id == STEER_ID and dlc >= 5:
                    curvature_values.add(int.from_bytes(data[3:5], "big"))
                print(f"TX 0x{can_id:03X} [{dlc}] {data[:dlc].hex(' ')}")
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

    missing_tx = COMMAND_IDS - seen_tx
    missing_rx = STATUS_IDS - seen_rx
    if args.start and child is not None and child.returncode not in (0, -signal.SIGINT):
        print(f"FAIL: tested process exited with code {child.returncode}")
        return 1
    if missing_tx:
        print("FAIL: process did not emit: " + ", ".join(f"0x{x:03X}" for x in sorted(missing_tx)))
        return 1
    if EXPECTED_ZERO_CURVATURE_RAW not in curvature_values:
        actual = ", ".join(f"0x{x:04X}" for x in sorted(curvature_values)) or "none"
        print(f"FAIL: 0x113 curvature raw value is {actual}; expected 0x{EXPECTED_ZERO_CURVATURE_RAW:04X}")
        return 1
    if missing_rx:
        print("FAIL: status frames were not observed on CAN: " + ", ".join(f"0x{x:03X}" for x in sorted(missing_rx)))
        return 1
    print("PASS: S120C process TX and SocketCAN status-frame path are active.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
