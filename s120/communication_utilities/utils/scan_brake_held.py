"""15s full-bus variant scan while brake is held; decode brake-relevant frames."""
import re
import subprocess
import sys
import collections

sys.path.insert(0, "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10")
import cantools

DB = cantools.database.load_file(
    "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10/haima_w10.dbc")

out = subprocess.run(
    ["sshpass", "-p", "nvidia", "ssh", "-o", "StrictHostKeyChecking=no",
     "-o", "UserKnownHostsFile=/dev/null", "nvidia@192.168.8.21",
     "timeout 15 candump can0 -x -t z"],
    capture_output=True, text=True, timeout=40)

payloads = collections.defaultdict(collections.Counter)
for line in out.stdout.splitlines():
    m = re.search(r"can0\s+RX\s+-\s+-\s+([0-9A-F]+)\s+\[8\]\s+((?:[0-9A-F]{2}\s*){8})", line)
    if not m:
        continue
    cid = int(m.group(1), 16)
    data = bytes(int(b, 16) for b in m.group(2).split())
    payloads[cid][data[:6]] += 1

print("=== byte0-5 variants per ID (15s, brake held) ===")
for cid in sorted(payloads):
    v = payloads[cid]
    if len(v) > 1:
        top = v.most_common(3)
        print(f"{cid:03X} distinct={len(v)}: " +
              " | ".join(f"{d.hex(' ')} x{c}" for d, c in top))

for cid in (0x2C5, 0x1F1, 0x284, 0x23A):
    if cid not in payloads:
        continue
    d = payloads[cid].most_common(1)[0][0]
    msg = DB.get_message_by_frame_id(cid)
    dec = msg.decode(bytes(d) + b"\x00\x00", decode_choices=False)
    interesting = {k: val for k, val in dec.items() if val not in (0, 0.0)}
    print(f"--- {cid:03X} {msg.name} non-zero: {interesting}")
