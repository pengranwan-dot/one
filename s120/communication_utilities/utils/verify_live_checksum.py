"""Verify xlsx Checksum (Sum(Byte0:Byte6)^0xFF) against live candump frames on Jetson."""
import re
import subprocess
import sys

FRAME_RE = re.compile(
    r"can0\s+RX\s+-\s+-\s+([0-9A-F]+)\s+\[8\]\s+((?:[0-9A-F]{2}\s*){8})"
)


def capture(seconds=10):
    out = subprocess.run(
        ["sshpass", "-p", "nvidia", "ssh", "-o", "StrictHostKeyChecking=no",
         "-o", "UserKnownHostsFile=/dev/null", "nvidia@192.168.8.21",
         f"timeout {seconds} candump can0 -x -t z"],
        capture_output=True, text=True, timeout=seconds + 20)
    return out.stdout


def main():
    text = capture()
    n_ok = n_bad = 0
    bad_samples = []
    ids = set()
    for line in text.splitlines():
        m = FRAME_RE.search(line)
        if not m:
            continue
        can_id = int(m.group(1), 16)
        if can_id == 0x002:
            continue  # 数采/测试盒自检帧（§10.2 已确认忽略），不参与校验
        ids.add(can_id)
        data = bytes(int(b, 16) for b in m.group(2).split())
        if len(data) != 8:
            continue
        expect = (sum(data[:7]) ^ 0xFF) & 0xFF
        if data[7] == expect:
            n_ok += 1
        else:
            n_bad += 1
            if len(bad_samples) < 6:
                bad_samples.append((can_id, data.hex(" "), expect))
    print(f"IDs seen ({len(ids)}): " + " ".join(f"{i:03X}" for i in sorted(ids)))
    print(f"Checksum verify: OK={n_ok} BAD={n_bad}")
    for can_id, hexs, expect in bad_samples:
        print(f"  BAD 0x{can_id:03X} [{hexs}] expect {expect:02X}")
    print("RESULT:", "PASS" if n_bad == 0 and n_ok > 100 else "FAIL")


if __name__ == "__main__":
    sys.exit(main())
