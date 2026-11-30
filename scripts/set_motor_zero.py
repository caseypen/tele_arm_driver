#!/usr/bin/env python3
"""Set one configured motor's current position as its zero through ROS 2."""

import argparse
import math
import re
import sys

import rclpy
from rclpy.node import Node
from tele_arm_msgs.srv import SetMotorZero


MOTOR_ID = re.compile(r"^(head_arm|tail_arm)_(j[1-4]|gripper)$")


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motor_id", help="例如 head_arm_j1 或 tail_arm_gripper")
    parser.add_argument("--service", default="/telearm/set_motor_zero",
                        help="SetMotorZero 服务名（默认：%(default)s）")
    parser.add_argument("--timeout", type=float, default=5.0,
                        help="等待服务和响应的超时秒数（默认：%(default)s）")
    parser.add_argument("--yes", action="store_true", help="跳过交互确认")
    args = parser.parse_args(argv)
    if not MOTOR_ID.fullmatch(args.motor_id):
        parser.error("motor_id 必须是 head_arm/tail_arm 的 j1～j4 或 gripper")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须是大于 0 的有限数值")
    return args


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    rclpy.init()
    node = Node("test_set_motor_zero")
    try:
        client = node.create_client(SetMotorZero, args.service)
        if not client.wait_for_service(timeout_sec=args.timeout):
            print(f"服务不可用：{args.service}", file=sys.stderr)
            return 1

        if not args.yes:
            try:
                answer = input(
                    f"将 {args.motor_id} 的当前位置设为零点。\n"
                    f"确认电机已停在物理零位后，输入完整电机 ID：")
            except EOFError:
                answer = ""
            if answer.strip() != args.motor_id:
                print("已取消，未发送标零请求。")
                return 2

        request = SetMotorZero.Request()
        request.motor_id = args.motor_id
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        if not future.done():
            print("等待标零响应超时。", file=sys.stderr)
            return 1
        if future.exception() is not None:
            print(f"标零调用失败：{future.exception()}", file=sys.stderr)
            return 1
        response = future.result()
        if not response.success:
            print(f"标零失败：{response.message}", file=sys.stderr)
            return 1
        print(f"标零成功：{args.motor_id}；{response.message}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
