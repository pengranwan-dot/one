"""Decode live 0x23A (RunMode) and 0x22A (BMS) to confirm READY from real frames."""
import re
import subprocess
import sys

sys.path.insert(0, "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10")
import cantools

DB = cantools.database.load_file(
    "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10/haima_w10.dbc")


def grab(ids, seconds=5):
    out = subprocess.run(
        ["sshpass", "-p", "nvidia", "ssh", "-o", "StrictHostKeyChecking=no",
         "-o", "UserKnownHostsFile=/dev/null", "nvidia@192.168.8.21",
         f"timeout {seconds} candump can0 -x -t z"],
        capture_output=True, text=True, timeout=seconds + 20)
    seen = {}
    for line in out.stdout.splitlines():
        m = re.search(r"can0\s+RX\s+-\s+-\s+([0-9A-F]+)\s+\[8\]\s+((?:[0-9A-F]{2}\s*){8})", line)
        if not m:
            continue
        cid = int(m.group(1), 16)
        if cid in ids and cid not in seen:
            seen[cid] = bytes(int(b, 16) for b in m.group(2).split())
    return seen


def main():
    frames = grab({0x23A, 0x22A, 0x50}, 6)
    for cid, data in sorted(frames.items()):
        msg = DB.get_message_by_frame_id(cid)
        dec = msg.decode(data, decode_choices=False)
        print(f"--- 0x{cid:03X} {msg.name}: {data.hex(' ')}")
        for k, v in dec.items():
            print(f"    {k} = {v}")


if __name__ == "__main__":
    main()
