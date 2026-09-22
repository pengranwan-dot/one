#!/usr/bin/env python3
"""Interactive ROS2 publisher for the S120C body/upper command topics.

No custom message is used.  The script publishes std_msgs/msg/Float64MultiArray.
"""

import argparse
import select
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


BODY_NAMES = [
    "headlight", "hazard", "left", "right", "reverse", "buzzer",
    "horn", "daylight", "brake", "fog", "width", "wiper", "charge_cover",
]
UPPER_NAMES = [
    "fan_switch", "fan_mode", "fan_gear", "fan_rpm",
    "water_switch", "water_mode", "water_gear", "water_rpm",
    "oil_switch", "oil_mode", "oil_gear", "oil_rpm",
]


class S120CTestPublisher(Node):
    def __init__(self, mode: str, body_topic: str, upper_topic: str, hz: float):
        super().__init__("test_s120c_commands")
        self.mode = mode
        self.body = [0.0] * 13
        self.upper = [0.0] * 12
        self.body_pub = (
            self.create_publisher(Float64MultiArray, body_topic, 10)
            if mode in ("body", "both") else None
        )
        self.upper_pub = (
            self.create_publisher(Float64MultiArray, upper_topic, 10)
            if mode in ("upper", "both") else None
        )
        self.timer = self.create_timer(1.0 / hz, self.publish_commands)
        self.body_topic = body_topic
        self.upper_topic = upper_topic

    def publish_commands(self):
        if self.body_pub is not None:
            msg = Float64MultiArray()
            msg.data = self.body
            self.body_pub.publish(msg)
        if self.upper_pub is not None:
            msg = Float64MultiArray()
            msg.data = self.upper
            self.upper_pub.publish(msg)

    def print_state(self):
        print("body :", [int(x) if x in (0.0, 1.0, 2.0) else x for x in self.body])
        print("upper:", self.upper)

    def body_set(self, name: str, value: float):
        if name not in BODY_NAMES:
            raise ValueError("body字段: " + ", ".join(BODY_NAMES))
        index = BODY_NAMES.index(name)
        if index == 12:
            value = max(0.0, min(2.0, value))
        else:
            value = 1.0 if value else 0.0
        self.body[index] = value

    def upper_set(self, name: str, value: float):
        if name not in UPPER_NAMES:
            raise ValueError("upper字段: " + ", ".join(UPPER_NAMES))
        index = UPPER_NAMES.index(name)
        if "switch" in name:
            value = max(0.0, min(2.0, value))
        elif "mode" in name:
            value = max(0.0, min(2.0, value))
        elif "gear" in name:
            value = max(0.0, min(3.0, value))
        elif "rpm" in name:
            value = max(2000.0, min(3500.0, value))
        self.upper[index] = value

    def turn_off(self):
        self.body = [0.0] * 13
        self.upper = [0.0] * 12
        self.upper[0] = self.upper[4] = self.upper[8] = 2.0
        self.upper[1] = self.upper[5] = self.upper[9] = 2.0
        self.upper[2] = self.upper[6] = self.upper[10] = 3.0


def print_help():
    print("""命令:
  left / right / hazard       设置转向灯
  headlight on|off            设置前大灯
  body <字段> <值>             修改body字段
  upper <字段> <值>            修改上装字段
  body_off                    关闭所有车身灯光
  upper_off                   关闭风机/水泵/油泵
  show                        显示当前数组
  help                        显示帮助
  q                           退出

body字段: headlight hazard left right reverse buzzer horn daylight brake fog width wiper charge_cover
upper字段: fan_switch fan_mode fan_gear fan_rpm water_switch water_mode water_gear water_rpm
            oil_switch oil_mode oil_gear oil_rpm

开关值: 0=KEEP, 1=ON, 2=OFF；mode: 0=档位, 1=转速, 2=禁用；gear: 0/1/2/3
""")


def main():
    parser = argparse.ArgumentParser(description="S120C body/upper topic test publisher")
    parser.add_argument("--mode", choices=("body", "upper", "both"), default="both",
                        help="发送body、upper或两者，默认both")
    parser.add_argument("--hz", type=float, default=10.0, help="发布频率，默认10Hz")
    parser.add_argument("--body-topic", default="/s120c/body_command")
    parser.add_argument("--upper-topic", default="/s120c/upper_command")
    args = parser.parse_args()

    rclpy.init()
    node = S120CTestPublisher(args.mode, args.body_topic, args.upper_topic, args.hz)
    print(f"发送模式: {args.mode}, 频率: {args.hz:g} Hz")
    print(f"body topic : {args.body_topic if node.body_pub else 'disabled'}")
    print(f"upper topic: {args.upper_topic if node.upper_pub else 'disabled'}")
    print_help()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            readable, _, _ = select.select([sys.stdin], [], [], 0.05)
            if not readable:
                continue
            line = sys.stdin.readline().strip()
            if not line:
                continue
            parts = line.split()
            try:
                command = parts[0].lower()
                if command in ("q", "quit", "exit"):
                    break
                if command == "help":
                    print_help()
                elif command == "show":
                    node.print_state()
                elif command == "left":
                    node.body_set("left", 1)
                    node.body_set("right", 0)
                    node.body_set("hazard", 0)
                elif command == "right":
                    node.body_set("left", 0)
                    node.body_set("right", 1)
                    node.body_set("hazard", 0)
                elif command == "hazard":
                    node.body_set("left", 0)
                    node.body_set("right", 0)
                    node.body_set("hazard", 1)
                elif command == "headlight" and len(parts) == 2:
                    node.body_set("headlight", 1 if parts[1].lower() == "on" else 0)
                elif command == "body" and len(parts) == 3:
                    node.body_set(parts[1], float(parts[2]))
                elif command == "upper" and len(parts) == 3:
                    node.upper_set(parts[1], float(parts[2]))
                elif command == "body_off":
                    node.body = [0.0] * 13
                elif command == "upper_off":
                    node.upper[0] = node.upper[4] = node.upper[8] = 2.0
                    node.upper[1] = node.upper[5] = node.upper[9] = 2.0
                    node.upper[2] = node.upper[6] = node.upper[10] = 3.0
                else:
                    print("命令格式错误，输入 help 查看用法")
                    continue
                node.print_state()
            except (TypeError, ValueError) as exc:
                print("错误:", exc)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
