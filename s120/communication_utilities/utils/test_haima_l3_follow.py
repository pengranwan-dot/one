#!/usr/bin/env python3
"""L3 follow test for haima_w10: gear-D status + control v=2.0 -> drive must follow.

Usage (vcan0, local only):
  ./utils/test_haima_l3_follow.py vcan0 --start -- ./build/communication_utilities_haima_w10
"""
import argparse, os, signal, socket, struct, subprocess, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_haima_process import valid_status_payload, STATUS_IDS, COMMAND_IDS  # noqa
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
    '..', 'communication_utilities_base/autonomous_proto/proto/python_out'))

FMT = "=IB3x8s"
DRIVE_ID = 0x76
# v=2.0m/s = 7.2km/h -> raw (7.2+100)/0.01 = 10720 = 0x29E0, bytes 2-3 BE
EXPECT_RAW = 10720
ZERO_RAW = 10000

def drive_raw(data):
    return int.from_bytes(data[2:4], "big")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("interface", nargs="?", default="vcan0")
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--start", action="store_true")
    ap.add_argument("--pub", action="store_true", help="also publish ROS2 control v=2.0")
    args, cmd = ap.parse_known_args()
    command = []
    if "--" in sys.argv:
        command = sys.argv[sys.argv.index("--") + 1:]
    child = None
    if args.start:
        child = subprocess.Popen(command, start_new_session=True)
        print(f"Started {' '.join(command)} (pid {child.pid})")
        time.sleep(1.5)
    # 1. auto_enable via communication_command binary
    import pathlib
    cc = pathlib.Path(__file__).parent.parent / "build" / "communication_command"
    if cc.exists():
        import subprocess as sp
        r = sp.run([str(cc), "auto_enable", "true"], capture_output=True, text=True, timeout=10)
        print("auto_enable:", [l for l in r.stdout.splitlines() if "response" in l])
    # 2. optional ROS2 control publisher (needs rclpy + running process)
    pub_proc = None
    if args.pub:
        pub_proc = subprocess.Popen(
            ["python3", "/tmp/haima_l3_pub.py"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        print("control publisher started (v=2.0 forward auto)")
    inj = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW); inj.bind((args.interface,))
    obs = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW); obs.bind((args.interface,)); obs.settimeout(0.05)
    # Gear-D override: monkeypatch BASE_STATUS gear to D(1) for follow phase
    import test_haima_process as thp
    thp.BASE_STATUS[0x1F1] = dict(thp.BASE_STATUS[0x1F1], CGW_MCU_GearAct=1)
    speeds, gears = [], set()
    t0 = time.monotonic(); nxt = 0; roll = 0
    try:
        while time.monotonic() - t0 < args.duration:
            now = time.monotonic()
            if now >= nxt:
                for i in STATUS_IDS:
                    inj.send(struct.pack(FMT, i, 8, valid_status_payload(i, roll, False)))
                roll = (roll + 1) & 0xF; nxt = now + 0.05
            try:
                raw = obs.recv(16)
            except socket.timeout:
                continue
            cid, dlc, data = struct.unpack(FMT, raw); cid &= socket.CAN_EFF_MASK
            if cid == DRIVE_ID and dlc >= 4:
                speeds.append(drive_raw(data[:dlc])); gears.add(data[1] & 0x03)
    finally:
        inj.close(); obs.close()
        if pub_proc and pub_proc.poll() is None:
            pub_proc.terminate()
        if child and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try: child.wait(timeout=2)
            except Exception: os.killpg(child.pid, signal.SIGTERM)
    print(f"drive frames: {len(speeds)}, gears seen: {sorted(gears)}")
    if not speeds:
        print("FAIL: no drive frames"); return 1
    # last 2s should follow 2.0m/s (raw 10720 +-2 LSB)
    tail = speeds[int(len(speeds) * 0.8):]
    ok = [s for s in tail if abs(s - EXPECT_RAW) <= 20]
    print(f"tail avg raw: {sum(tail)/len(tail):.1f} (expect {EXPECT_RAW}=2.0m/s, zero={ZERO_RAW})")
    if len(ok) < len(tail) * 0.8:
        print(f"FAIL: follow not reached, sample {[hex(s) for s in tail[:5]]}")
        return 1
    if 1 not in gears:
        print("FAIL: gear D never emitted"); return 1
    print("PASS L3: gear D + v=2.0m/s follow OK")
    return 0

if __name__ == "__main__":
    sys.exit(main())
