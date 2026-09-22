#!/usr/bin/env python3
"""Autoware 上游小转角注入器：发 /control/command/control_cmd + gear_cmd，
走完整 bridge 链路（bridge -> /control -> communication -> 0x75）。
静态测试：velocity=0，gear=NEUTRAL，车不动，只看轮子方向。

用法（域控，source ros 后）：
  python3 /tmp/autoware_steer_probe.py --angle 2 --duration 8
  python3 /tmp/autoware_steer_probe.py --angle 0 --duration 3
"""
import argparse
import time

import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import GearCommand


def now_msg(node):
    t = node.get_clock().now().to_msg()
    return t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--angle", type=float, required=True, help="前轮角 度（Autoware steering_tire_angle）")
    ap.add_argument("--speed", type=float, default=0.0, help="目标车速 m/s，>0自动挂D")
    ap.add_argument("--hold-d", action="store_true", help="速度0也保持D挡（稳挡位测试）")
    ap.add_argument("--duration", type=float, default=8.0)
    ap.add_argument("--rate", type=float, default=50.0)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("autoware_steer_probe")
    # ros2 topic pub 默认 transient_local + RELIABLE 能被bridge收到（state_qos系）。
    # control/gear订阅是chassis_qos(BEST_EFFORT)，但先用系统默认+可靠试通回调，
    # 通了再收紧QoS。两路分开发：cmd用可靠，gear用可靠。
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
    qos = QoSProfile(depth=10)
    qos.reliability = QoSReliabilityPolicy.RELIABLE
    qos.history = QoSHistoryPolicy.KEEP_LAST
    qos.durability = QoSDurabilityPolicy.VOLATILE
    pub_cmd = node.create_publisher(Control, "/control/command/control_cmd", qos)
    pub_gear = node.create_publisher(GearCommand, "/control/command/gear_cmd", qos)

    period = 1.0 / args.rate
    deadline = time.monotonic() + args.duration
    count = 0
    try:
        while time.monotonic() < deadline and rclpy.ok():
            stamp = now_msg(node)
            cmd = Control()
            cmd.stamp = stamp
            cmd.control_time = stamp
            cmd.lateral.stamp = stamp
            cmd.lateral.control_time = stamp
            cmd.lateral.steering_tire_angle = float(args.angle) * 3.14159265 / 180.0
            cmd.lateral.steering_tire_rotation_rate = 0.0
            cmd.lateral.is_defined_steering_tire_rotation_rate = False
            cmd.longitudinal.stamp = stamp
            cmd.longitudinal.control_time = stamp
            cmd.longitudinal.velocity = float(args.speed)
            cmd.longitudinal.acceleration = 0.0
            cmd.longitudinal.jerk = 0.0
            cmd.longitudinal.is_defined_acceleration = True
            cmd.longitudinal.is_defined_jerk = False
            pub_cmd.publish(cmd)
            gear = GearCommand()
            gear.stamp = stamp
            if float(args.speed) > 0.0 or args.hold_d:
                gear.command = GearCommand.DRIVE
            else:
                gear.command = GearCommand.NEUTRAL
            pub_gear.publish(gear)
            count += 1
            time.sleep(period)
    finally:
        # 先1秒零速指令让MCU主动减速，再回N退出（bridge超时刹车兜底）
        decel_deadline = time.monotonic() + 1.0
        while time.monotonic() < decel_deadline and rclpy.ok():
            stamp = now_msg(node)
            cmd = Control()
            cmd.stamp = stamp
            cmd.control_time = stamp
            cmd.lateral.stamp = stamp
            cmd.lateral.control_time = stamp
            cmd.lateral.steering_tire_angle = 0.0
            cmd.longitudinal.stamp = stamp
            cmd.longitudinal.control_time = stamp
            cmd.longitudinal.velocity = 0.0
            pub_cmd.publish(cmd)
            time.sleep(period)
        print(f"sent {count} cmd+gear, zeroing angle and speed")
        # 回中+零速3帧再退出（车由bridge超时刹车20停住）
        for _ in range(5):
            stamp = now_msg(node)
            cmd = Control()
            cmd.stamp = stamp
            cmd.control_time = stamp
            cmd.lateral.stamp = stamp
            cmd.lateral.control_time = stamp
            cmd.lateral.steering_tire_angle = 0.0
            cmd.longitudinal.stamp = stamp
            cmd.longitudinal.control_time = stamp
            cmd.longitudinal.velocity = 0.0
            pub_cmd.publish(cmd)
            gear = GearCommand()
            gear.stamp = stamp
            gear.command = GearCommand.NEUTRAL
            pub_gear.publish(gear)
            time.sleep(period)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
