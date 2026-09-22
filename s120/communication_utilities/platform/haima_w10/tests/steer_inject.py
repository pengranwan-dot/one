#!/usr/bin/env python3
"""直发 control 话题，让车辆以低速行驶并执行转向。
发送 proto Control（UInt8MultiArray）：mode=autonomous、direction=forward、
v=0.5m/s、brake=0、k=tan(front_deg)/wheel_base。
优先级设2000，压过bridge的1000；注入器退出时先发1秒停车帧。

用法（域控上，先source ROS环境，与通信程序同domain）：
  python3 /tmp/steer_inject.py --angle 5 --duration 4
  python3 /tmp/steer_inject.py --angle -5 --duration 4
"""
import argparse
import math
import struct
import time


def varint(x):
    out = bytearray()
    while True:
        b = x & 0x7F
        x >>= 7
        if x:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def tag(field, wt):
    return varint((field << 3) | wt)


def packed_doubles(field, values):
    if not values:
        return b""
    payload = b"".join(struct.pack("<d", v) for v in values)
    return tag(field, 2) + varint(len(payload)) + payload


def i32value(field, value):
    inner = tag(1, 0) + varint(value)
    return tag(field, 2) + varint(len(inner)) + inner


def priority_block(p=1000):
    fields = [i32value(1, p), i32value(2, p), i32value(3, p), i32value(4, p),
              i32value(5, p), i32value(6, p), i32value(7, p), i32value(8, p)]
    body = b"".join(fields)
    return tag(10, 2) + varint(len(body)) + body


def control_bytes(front_deg, wheel_base, priority=1001, speed_mps=0.5):
    k = math.tan(math.radians(front_deg)) / wheel_base
    msg = b""
    msg += tag(2, 0) + varint(1)                      # mode=autonomous
    # proto3 repeated enum packed varint：forward=[1]，挂D挡才会走车
    msg += tag(3, 2) + varint(1) + varint(1)  # direction=[forward]
    msg += packed_doubles(4, [k])                     # k
    msg += packed_doubles(5, [0.0])                   # kv
    msg += packed_doubles(6, [speed_mps])             # v，域控会被min(v,max_v=0.278)钳到1km/h
    msg += packed_doubles(9, [0.0])                   # brake=0，>0直接钳0速
    msg += priority_block(priority)                   # priority 必须大于bridge的1000
    return msg, k


def stop_bytes(wheel_base, priority=1001):
    msg = b""
    msg += tag(2, 0) + varint(1)                      # mode=autonomous
    msg += tag(3, 2) + varint(2) + varint(1024)  # direction=[neutral]
    msg += packed_doubles(4, [0.0])                   # k=0回中
    msg += packed_doubles(5, [0.0])                   # kv
    msg += packed_doubles(6, [0.0])                   # v=0
    msg += packed_doubles(9, [20.0])                  # brake=20刹停
    msg += priority_block(priority)
    return msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--angle", type=float, required=True, help="前轮角 度，+右 -左")
    ap.add_argument("--speed", type=float, default=0.5, help="目标车速 m/s，域控会被钳到max_v=0.278")
    ap.add_argument("--duration", type=float, default=8.0)
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--wheel-base", type=float, default=2.3)
    ap.add_argument("--priority", type=int, default=2000)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    payload, k = control_bytes(args.angle, args.wheel_base, args.priority, args.speed)
    print(f"front_deg={args.angle} k={k:.6f} v={args.speed} bytes={payload.hex()}")
    if args.dry_run:
        return

    import rclpy
    from std_msgs.msg import UInt8MultiArray

    rclpy.init()
    node = rclpy.create_node("steer_inject")
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
    qos = QoSProfile(depth=1)
    qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
    qos.history = QoSHistoryPolicy.KEEP_LAST
    qos.durability = QoSDurabilityPolicy.VOLATILE
    pub = node.create_publisher(UInt8MultiArray, "/control", qos)
    period = 1.0 / args.rate
    deadline = time.monotonic() + args.duration
    count = 0
    try:
        while time.monotonic() < deadline and rclpy.ok():
            m = UInt8MultiArray()
            m.data = list(payload)
            pub.publish(m)
            count += 1
            time.sleep(period)
    finally:
        print(f"sent {count} msgs, stopping: v=0 + brake=20 + neutral, 1s")
        stop = stop_bytes(args.wheel_base, args.priority)
        stop_deadline = time.monotonic() + 1.0
        while time.monotonic() < stop_deadline and rclpy.ok():
            m = UInt8MultiArray()
            m.data = list(stop)
            pub.publish(m)
            time.sleep(period)
        node.destroy_node()


if __name__ == "__main__":
    main()
