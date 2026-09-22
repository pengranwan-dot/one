"""Decode one live 0x23A frame passed as hex (no separators), or grab live from Jetson."""
import sys

sys.path.insert(0, "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10")
import cantools

DB = cantools.database.load_file(
    "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10/haima_w10.dbc")
msg = DB.get_message_by_frame_id(0x23A)

if len(sys.argv) > 1:
    data = bytes.fromhex(sys.argv[1])
else:
    import re
    import subprocess
    out = subprocess.run(
        ["sshpass", "-p", "nvidia", "ssh", "-o", "StrictHostKeyChecking=no",
         "-o", "UserKnownHostsFile=/dev/null", "nvidia@192.168.8.21",
         "timeout 3 candump can0 -x -n 100"],
        capture_output=True, text=True, timeout=25)
    data = None
    for line in out.stdout.splitlines():
        if " 23A " in line:
            m = re.search(r"23A\s+\[8\]\s+((?:[0-9A-F]{2}\s*){8})", line)
            if m:
                data = bytes(int(b, 16) for b in m.group(1).split())
    if data is None:
        print("no 0x23A seen")
        sys.exit(1)

dec = msg.decode(data, decode_choices=False)
print(f"0x23A {data.hex(' ')}")
for k, v in dec.items():
    print(f"  {k} = {v}")
