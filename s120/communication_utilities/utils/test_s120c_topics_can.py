#!/usr/bin/env python3
"""Inject autonomous state and print S120C body/upper CAN command frames."""
import socket
import struct
import time

FMT = "=IB3x8s"


def frame(can_id, data):
    return struct.pack(FMT, can_id, 8, bytes(data))


def main():
    tx = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    rx = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    tx.bind(("can1",))
    rx.bind(("can1",))
    rx.settimeout(0.02)
    end = time.monotonic() + 10.0
    print("injecting autonomous state; watching 0x115 and 0x158 for 10s", flush=True)
    while time.monotonic() < end:
        state = bytearray(8)
        state[0] = 0x30  # CDCU_Veh_RunMode = autonomous
        state[7] = (sum(state[:7]) ^ 0xFF) & 0xFF
        tx.send(frame(0x240, state))
        try:
            raw = rx.recv(16)
        except socket.timeout:
            continue
        can_id, dlc, data = struct.unpack(FMT, raw)
        can_id &= socket.CAN_EFF_MASK
        if can_id == 0x115:
            print("BODY  0x115:", data[:dlc].hex(" "), flush=True)
        elif can_id == 0x158:
            print("UPPER 0x158:", data[:dlc].hex(" "), flush=True)
    tx.close()
    rx.close()


if __name__ == "__main__":
    main()
