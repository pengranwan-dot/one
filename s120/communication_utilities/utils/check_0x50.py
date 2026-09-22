"""Check 0x50 presence and verify its checksum + parse VehRdySts/BcuChrgSts live."""
import re
import subprocess
import sys

FRAME_RE = re.compile(
    r"can0\s+RX\s+-\s+-\s+([0-9A-F]+)\s+\[8\]\s+((?:[0-9A-F]{2}\s*){8})"
)


def capture(seconds):
    out = subprocess.run(
        ["sshpass", "-p", "nvidia", "ssh", "-o", "StrictHostKeyChecking=no",
         "-o", "UserKnownHostsFile=/dev/null", "nvidia@192.168.8.21",
         f"timeout {seconds} candump can0 -x -t z"],
        capture_output=True, text=True, timeout=seconds + 20)
    return out.stdout


def main():
    text = capture(10)
    n50 = 0
    samples = []
    ids = set()
    for line in text.splitlines():
        m = FRAME_RE.search(line)
        if not m:
            continue
        can_id = int(m.group(1), 16)
        ids.add(can_id)
        if can_id != 0x50:
            continue
        data = bytes(int(b, 16) for b in m.group(2).split())
        expect = (sum(data[:7]) ^ 0xFF) & 0xFF
        ok = data[7] == expect
        n50 += 1
        if len(samples) < 6:
            samples.append((data.hex(" "), ok))
    print("IDs:", " ".join(f"{i:03X}" for i in sorted(ids)))
    print(f"0x50 count in 10s: {n50}")
    for hexs, ok in samples:
        print(f"  {hexs} checksum_{'OK' if ok else 'BAD'}")
    print("RESULT:", "PRESENT" if n50 > 0 else "ABSENT")


if __name__ == "__main__":
    sys.exit(main())
