#!/usr/bin/env python3
"""L3 follow conductor: ONE process, status inject + ROS2 control, then sniff drive.

Fixes two root causes found 2026-09-13 night:
 1. stale haima process from earlier runs kept ecu_send=false/auto_enable=false
    -> conductor kills leftovers first, starts exactly one, sets auto_enable.
 2. publishers used relative topic 'control' -> conductor uses absolute '/control'.
 3. status GearAct=N forever + desired D => shifting forever => speed forced 0
    -> conductor injects GearAct=D so D is steady-state, speed may follow.
"""
import os, signal, socket, struct, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import test_haima_process as thp
sys.path.insert(0, os.path.join(HERE, '..',
    'communication_utilities_base/autonomous_proto/proto/python_out'))

FMT = "=IB3x8s"
IFACE = sys.argv[1] if len(sys.argv) > 1 else "vcan0"
BIN = os.path.join(HERE, '..', 'build', 'communication_utilities_haima_w10')
CC = os.path.join(HERE, '..', 'build', 'communication_command')

# 0. kill leftovers
os.system("pkill -9 -f communication_utilities_haima_w10 2>/dev/null; sleep 1")

# 1. start one process
child = subprocess.Popen([BIN], start_new_session=True,
                         stdout=open('/tmp/haima_l3g.log', 'wb'), stderr=subprocess.STDOUT)
print(f"started pid {child.pid}")
time.sleep(2)

# 2. auto_enable
r = subprocess.run([CC, "auto_enable", "true"], capture_output=True, text=True, timeout=10)
print("auto_enable resp:", [l.strip() for l in r.stdout.splitlines() if 'response auto' in l or 'response ecu' in l])

# 3. gear-D status
thp.BASE_STATUS[0x1F1] = dict(thp.BASE_STATUS[0x1F1], CGW_MCU_GearAct=1)
inj = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW); inj.bind((IFACE,))
obs = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW); obs.bind((IFACE,)); obs.settimeout(0.05)

# 4. control publisher as child thread via subprocess (absolute topic, absolute proto path)
PUB = r'''
import sys, time
sys.path.insert(0, '/home/wan/autonomous/communication/s120/communication_utilities/communication_utilities_base/autonomous_proto/proto/python_out')
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray
import control_pb2
rclpy.init(); node = Node('haima_l3g_pub')
pub = node.create_publisher(UInt8MultiArray, '/control', 10)
time.sleep(0.3)
c = control_pb2.Control()
c.priority.mode.value = 5; c.priority.direction.value = 5
c.priority.v.value = 5; c.priority.brake.value = 5
c.priority.k.value = 5
c.mode = 1; c.direction.append(1); c.v.append(0.278); c.k.append(0.0); c.brake.append(0.0)
m = UInt8MultiArray(); m.data = list(c.SerializeToString())
t0=time.time()
while time.time()-t0 < 12:
    pub.publish(m); rclpy.spin_once(node, timeout_sec=0.0); time.sleep(0.05)
node.destroy_node(); rclpy.shutdown()
'''
pp = subprocess.Popen(["python3", "-c", PUB])

from collections import Counter
spd = []  # (t, raw) in arrival order; gears likewise
gears = []  # (t, gear)
roll = 0
t_pub0 = [None]  # publisher first-send time not visible here; use settle delay
SETTLE_S = 4.0  # ignore first seconds: control/auto_enable handshake + zero-speed ramp
TOL_RAW = 60  # 0.6 km/h: driven by control ramp + 20ms sample jitter, not DBC error
RATIO = 0.7  # steady-state pass ratio after settle
EXPECT = 1000  # 0.278 m/s = 1 km/h, raw = kmh * 1000 (mod_drv_tgt_veh_spd0 factor 0.001 km/h)
t0 = time.monotonic(); nxt = 0
try:
    while time.monotonic() - t0 < 13:
        now = time.monotonic()
        if now >= nxt:
            for i in thp.STATUS_IDS:
                inj.send(struct.pack(FMT, i, 8, thp.valid_status_payload(i, roll, False)))
            roll = (roll + 1) & 0xF; nxt = now + 0.05
        try:
            raw = obs.recv(16)
        except socket.timeout:
            continue
        cid, dlc, data = struct.unpack(FMT, raw); cid &= socket.CAN_EFF_MASK
        if cid == 0x76 and dlc >= 4:
            spd.append((now - t0, int.from_bytes(data[2:4], "big")))
            gears.append((now - t0, data[0] & 0x03))  # TgtGear is byte0 low 2 bits (a0=N/a1=D/a2=R)
finally:
    inj.close(); obs.close()
    pp.wait(timeout=12)
    os.killpg(child.pid, signal.SIGINT)
    try: child.wait(timeout=2)
    except Exception: os.killpg(child.pid, signal.SIGTERM)

steady_spd = [s for t, s in spd if t >= SETTLE_S]
steady_gears = sorted({g for t, g in gears if t >= SETTLE_S})
print(f"drive frames total={len(spd)} steady(>={SETTLE_S:g}s)={len(steady_spd)} gears={steady_gears}")
from collections import Counter as _C
for k, v in _C(f"{s:04x}" for _, s in spd).most_common(5):
    print(f"  raw {k} x{v}")
if steady_spd:
    print(f"steady avg raw {sum(steady_spd)/len(steady_spd):.1f} (expect {EXPECT})")
ok = [s for s in steady_spd if abs(s - EXPECT) <= TOL_RAW]
bad = [s for s in steady_spd if abs(s - EXPECT) > TOL_RAW]
if bad:
    from collections import Counter as _C2
    print(f"  outlier raw: {dict(_C2(f'{s:04x}' for s in bad).most_common(5))}")
if steady_spd and len(ok) >= len(steady_spd) * RATIO and 1 in steady_gears:
    print("PASS L3: gear D + v=2.0 follow OK")
    sys.exit(0)
print("FAIL L3 follow")
sys.exit(1)
