#!/usr/bin/env python3
"""Interactive and fail-safe ROS 2 console for the S120C sweeper.

The command is published only after all 16 fields have been reviewed and the
operator confirms the summary.  Feedback from /s120c/sweeper_status is decoded
and printed whenever a state changes.
"""

import argparse
import select
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt8MultiArray


@dataclass(frozen=True)
class Field:
    name: str
    choices: Dict[int, str]


COMMAND_FIELDS = [
    Field("一键作业", {0: "关闭", 1: "开启"}),
    Field("作业模式", {0: "洗扫", 1: "清扫"}),
    Field("风机档位", {0: "保洁", 1: "标准", 2: "强力", 3: "飓风"}),
    Field("喷嘴", {0: "关闭", 1: "打开"}),
    Field("风机", {0: "关闭", 1: "打开"}),
    Field("扫盘", {0: "关闭", 1: "打开"}),
    Field("扫盘升降", {0: "无动作", 1: "下降", 2: "上升"}),
    Field("垃圾箱门升降", {0: "无动作", 1: "关闭", 2: "升起/打开"}),
    Field("垃圾箱升降", {0: "无动作", 1: "落下", 2: "举升"}),
    Field("喷杆", {0: "关闭", 1: "打开"}),
    Field("颚板", {0: "关闭", 1: "打开"}),
    Field("隔膜泵", {0: "关闭", 1: "打开"}),
    Field("水泵", {0: "关闭", 1: "打开"}),
    Field("颚板档位", {0: "关闭", 1: "1/2开", 2: "1/3开", 3: "全开"}),
    Field("扫盘档位", {0: "关闭", 1: "低速", 2: "中速", 3: "高速"}),
    Field("水泵档位", {0: "关闭", 1: "低速", 2: "中速", 3: "高速"}),
]


FEEDBACK_FIELDS = [
    Field("上装控制状态", {0: "未使能", 1: "已使能", 2: "状态2", 3: "状态3"}),
    Field("一键作业状态", {0: "关闭", 1: "开启"}),
    Field("作业模式状态", {0: "洗扫", 1: "清扫", 2: "模式2", 3: "模式3"}),
    Field("风机档位状态", {0: "保洁", 1: "标准", 2: "强力", 3: "飓风"}),
    Field("喷嘴状态", {0: "关闭", 1: "打开"}),
    Field("风机状态", {0: "关闭", 1: "打开"}),
    Field("扫盘状态", {0: "关闭", 1: "打开"}),
    Field("扫盘升降状态", {0: "无动作", 1: "下降", 2: "上升", 3: "状态3"}),
    Field("垃圾箱门状态(0x475 bit12)", {0: "关闭", 1: "打开"}),
    Field("垃圾箱升降状态(0x475 bit13)", {0: "升起", 1: "落下"}),
    Field("喷杆状态", {0: "关闭", 1: "打开"}),
    Field("颚板状态", {0: "关闭", 1: "打开"}),
    Field("隔膜泵状态", {0: "关闭", 1: "打开"}),
    Field("门关闭到位", {0: "否", 1: "是"}),
    Field("清水液位", {0: "状态0", 1: "状态1"}),
    Field("污水液位", {0: "状态0", 1: "状态1"}),
    Field("水泵状态", {0: "关闭", 1: "打开"}),
    Field("颚板档位状态", {0: "关闭", 1: "1/2开", 2: "1/3开", 3: "全开"}),
    Field("扫盘档位状态", {0: "关闭", 1: "低速", 2: "中速", 3: "高速"}),
    Field("水泵档位状态", {0: "关闭", 1: "低速", 2: "中速", 3: "高速"}),
]


def choice_text(field: Field) -> str:
    return ", ".join("{}={}".format(value, text) for value, text in field.choices.items())


def value_text(field: Field, value: int) -> str:
    return field.choices.get(value, "未知值")


def print_values(title: str, fields: List[Field], values: List[int]) -> None:
    print("\n{}".format(title))
    print("-" * 72)
    for index, (field, value) in enumerate(zip(fields, values)):
        print("[{:<2}] {:<30} = {:<2} {}".format(
            index, field.name, value, value_text(field, value)))
    print("原始数组: {}".format(values))


def configure(current: List[int]) -> Optional[List[int]]:
    candidate = list(current)
    print_values("当前/默认上装指令（尚未发送）", COMMAND_FIELDS, candidate)
    try:
        answer = input("\n是否修改其中的项目？[y/N]，输入 q 取消: ").strip().lower()
    except EOFError:
        return None
    if answer in ("q", "quit", "cancel", "取消"):
        print("本次配置已取消，未开始发送。")
        return None

    if answer in ("y", "yes", "是"):
        print("\n输入“编号 值”修改指定项目，例如：")
        print("  7 2   -> 垃圾箱门升起/打开")
        print("  8 1   -> 垃圾箱落下")
        print("输入 show 显示全部当前值，done 完成修改，q 取消。")
        while True:
            try:
                text = input("修改> ").strip()
            except EOFError:
                return None
            lower = text.lower()
            if lower in ("done", "d", "完成"):
                break
            if lower in ("q", "quit", "cancel", "取消"):
                print("本次配置已取消，未开始发送。")
                return None
            if lower in ("show", "s", "显示"):
                print_values("当前修改结果（尚未发送）", COMMAND_FIELDS, candidate)
                continue

            parts = text.split()
            if len(parts) != 2:
                print("  格式错误：请输入“编号 值”，例如 7 1。")
                continue
            try:
                index = int(parts[0], 10)
                value = int(parts[1], 10)
            except ValueError:
                print("  编号和值都必须是整数。")
                continue
            if index < 0 or index >= len(COMMAND_FIELDS):
                print("  编号超出范围，应为 0~{}。".format(len(COMMAND_FIELDS) - 1))
                continue

            field = COMMAND_FIELDS[index]
            if value not in field.choices:
                print("  {}可选值：{}".format(field.name, choice_text(field)))
                continue
            candidate[index] = value
            print("  已修改 [{}] {} = {} {}".format(
                index, field.name, value, value_text(field, value)))
    elif answer not in ("", "n", "no", "否"):
        print("无法识别该选项，本次配置已取消。")
        return None

    print_values("待发送指令（尚未发送）", COMMAND_FIELDS, candidate)
    if candidate[8] != 0:
        print("\n联锁提示：垃圾箱升降前会先确认垃圾箱门已打开；")
        print("落下与关门同时请求时，将等待 0x475 bit13=1 后再关门。")
    answer = input("\n确认以 20 Hz 持续发送以上指令？输入 YES 确认: ").strip()
    if answer != "YES":
        print("未确认，指令不会发送。")
        return None
    return candidate


class SweeperConsole(Node):
    def __init__(self, command_topic: str, status_topic: str, hz: float):
        super().__init__("s120c_sweeper_console")
        self.command_topic = command_topic
        self.status_topic = status_topic
        self.command = [0] * len(COMMAND_FIELDS)
        self.armed = False
        self.feedback = None  # type: Optional[List[int]]
        self.feedback_time = 0.0
        self.feedback_changed = False
        self.bad_feedback_length = None  # type: Optional[int]

        self.publisher = self.create_publisher(UInt8MultiArray, command_topic, 10)
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.subscription = self.create_subscription(
            UInt8MultiArray, status_topic, self.on_feedback, status_qos)
        self.timer = self.create_timer(1.0 / hz, self.publish_command)

    def publish_values(self, values: List[int]) -> None:
        msg = UInt8MultiArray()
        msg.data = values
        self.publisher.publish(msg)

    def publish_command(self) -> None:
        if self.armed:
            self.publish_values(self.command)

    def start(self, command: List[int]) -> None:
        self.command = list(command)
        self.armed = True
        self.publish_values(self.command)

    def stop(self) -> None:
        self.armed = False
        self.command = [0] * len(COMMAND_FIELDS)
        # Send one neutral frame.  The C++ controller then disables upper
        # control when this topic becomes stale after its command timeout.
        self.publish_values(self.command)

    def on_feedback(self, msg: UInt8MultiArray) -> None:
        if len(msg.data) != len(FEEDBACK_FIELDS):
            self.bad_feedback_length = len(msg.data)
            return
        values = [int(value) for value in msg.data]
        if values != self.feedback:
            self.feedback = values
            self.feedback_changed = True
        self.feedback_time = time.monotonic()

    def show_feedback(self) -> None:
        if self.feedback is None:
            extra = ""
            if self.bad_feedback_length is not None:
                extra = "，最近收到的数组长度为 {}，预期为 20".format(
                    self.bad_feedback_length)
            print("\n尚未收到 {} 的有效反馈{}。".format(self.status_topic, extra))
            return
        age = time.monotonic() - self.feedback_time
        print_values("上装实时反馈（消息年龄 {:.3f}s）".format(age),
                     FEEDBACK_FIELDS, self.feedback)
        self.feedback_changed = False


def print_runtime_help() -> None:
    print("""
运行命令：
  c / config   停止当前发送，重新逐项配置并确认
  s / show     显示当前发送指令
  f / feedback 立即显示最近一次上装反馈
  x / stop     发送一次全零安全指令并停止周期发送
  h / help     显示帮助
  q / quit     安全停止并退出
""")


def main() -> int:
    parser = argparse.ArgumentParser(description="S120C 上装交互控制与反馈显示")
    parser.add_argument("--command-topic", default="/s120c/sweeper_command")
    parser.add_argument("--status-topic", default="/s120c/sweeper_status")
    parser.add_argument("--hz", type=float, default=20.0)
    args = parser.parse_args()
    if args.hz <= 0.0:
        parser.error("--hz 必须大于 0")

    rclpy.init()
    node = SweeperConsole(args.command_topic, args.status_topic, args.hz)
    print("命令话题: {} (UInt8MultiArray, {} Hz)".format(
        args.command_topic, args.hz))
    print("反馈话题: {} (UInt8MultiArray)".format(args.status_topic))
    print("启动时不会发送任何指令，完成逐项检查并输入 YES 后才开始。")

    try:
        initial = configure(node.command)
        if initial is not None:
            node.start(initial)
            print("\n已开始发送。")
        print_runtime_help()

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.feedback_changed:
                node.show_feedback()
                print("命令> ", end="", flush=True)

            readable, _, _ = select.select([sys.stdin], [], [], 0.05)
            if not readable:
                continue
            line = sys.stdin.readline()
            if not line:
                break
            command = line.strip().lower()
            if not command:
                continue
            if command in ("q", "quit", "exit"):
                break
            if command in ("h", "help"):
                print_runtime_help()
            elif command in ("s", "show"):
                state = "正在周期发送" if node.armed else "已停止发送"
                print_values("当前指令：{}".format(state), COMMAND_FIELDS, node.command)
            elif command in ("f", "feedback"):
                node.show_feedback()
            elif command in ("x", "stop"):
                node.stop()
                print("已发送全零安全指令并停止周期发送。")
            elif command in ("c", "config"):
                node.armed = False
                candidate = configure(node.command)
                if candidate is not None:
                    node.start(candidate)
                    print("已开始发送新指令。")
                else:
                    print("保持停止状态。")
            else:
                print("未知命令，输入 h 查看帮助。")
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C。")
    finally:
        node.stop()
        # Give DDS a short opportunity to transmit the final neutral command.
        rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()
        print("已安全停止并退出。")
    return 0


if __name__ == "__main__":
    sys.exit(main())

