#!/usr/bin/env bash

set -euo pipefail

interface=""
mode="loopback"
duration=5

usage() {
    echo "Usage: $0 [--listen] [--duration SECONDS] [CAN_INTERFACE]"
    echo "  default       auto-select vcan0, then can1"
    echo "  --listen      listen for S120C ECU status frames; sends nothing"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --listen) mode="listen"; shift ;;
        --duration) duration="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        -*) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
        *) interface="$1"; shift ;;
    esac
done

if [[ -z "$interface" ]]; then
    if ip link show vcan0 >/dev/null 2>&1; then
        interface="vcan0"
    elif ip link show can1 >/dev/null 2>&1; then
        interface="can1"
    else
        echo "FAIL: no default CAN interface found (tried vcan0 and can1)." >&2
        ip -br link >&2
        exit 1
    fi
    echo "Using CAN interface: $interface"
fi

if ! ip link show "$interface" >/dev/null 2>&1; then
    echo "FAIL: CAN interface '$interface' does not exist."
    ip -br link
    exit 1
fi

exec python3 - "$interface" "$mode" "$duration" <<'PY'
import socket
import struct
import sys
import time

interface, mode, duration = sys.argv[1], sys.argv[2], float(sys.argv[3])
COMMAND_IDS = (0x111, 0x112, 0x113, 0x114)
STATUS_IDS = (0x211, 0x213, 0x215, 0x217, 0x240, 0x250)
frame_format = "=IB3x8s"

def frame(can_id, data=b"\0" * 8):
    return struct.pack(frame_format, can_id, len(data), data)

sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind((interface,))
sock.settimeout(0.2)

if mode == "listen":
    print(f"Listening on {interface} for S120C status frames for {duration:g}s")
    print("Expected IDs: " + ", ".join(f"0x{x:03X}" for x in STATUS_IDS))
    deadline = time.monotonic() + duration
    seen = set()
    while time.monotonic() < deadline:
        try:
            raw = sock.recv(16)
        except socket.timeout:
            continue
        can_id, dlc, data = struct.unpack(frame_format, raw)
        can_id &= socket.CAN_EFF_MASK
        print(f"RX 0x{can_id:03X} [{dlc}] {data[:dlc].hex(' ')}")
        if can_id in STATUS_IDS:
            seen.add(can_id)
    if seen:
        print("PASS: received S120C status frame(s): " +
              ", ".join(f"0x{x:03X}" for x in sorted(seen)))
        sys.exit(0)
    print("FAIL: no S120C status frame received.")
    sys.exit(1)

# CAN_RAW_RECV_OWN_MSGS = 4: receive our own frames for a local loopback test.
sock.setsockopt(socket.SOL_CAN_RAW, 4, 1)
print(f"Testing SocketCAN local loopback on {interface}")
seen = set()
for can_id in COMMAND_IDS:
    sock.send(frame(can_id))
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        try:
            raw = sock.recv(16)
        except socket.timeout:
            continue
        received_id, dlc, data = struct.unpack(frame_format, raw)
        received_id &= socket.CAN_EFF_MASK
        if received_id == can_id:
            print(f"PASS TX/RX 0x{can_id:03X} [{dlc}] {data[:dlc].hex(' ')}")
            seen.add(can_id)
            break
    else:
        print(f"FAIL RX 0x{can_id:03X}")

if seen == set(COMMAND_IDS):
    print("PASS: S120C CAN local loopback send/receive is normal.")
    sys.exit(0)
print("FAIL: SocketCAN local loopback is incomplete.")
sys.exit(1)
PY
