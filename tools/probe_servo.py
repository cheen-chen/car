#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""舵机/电机单点自检工具（离线调试用，不进生产链路）。

前提：底盘控制进程（Python_4S_chassis_control_*.py）已经在运行，
否则控制指令不会被任何人消费，本工具会提示反馈时间戳不新鲜。

用途：
1. 量出 800/1500/2200 对应的真实轮胎角度，反算 LKAS 里 (pos-1500)/35 的换算系数；
2. 确认舵机中位微调（LKS 用 1530、底盘用 1500，两者差 30 是否有必要）；
3. 单独验证电机正反转与最低启动占空比。

用法：
    python3 tools/probe_servo.py                 # 默认 ROS1 模式扫一遍 800..2200
    python3 tools/probe_servo.py --positions 1500 1700
    python3 tools/probe_servo.py --duty 0.06 --hold 2.0   # 顺带测直线行驶
    python3 tools/probe_servo.py --comm shm               # 回退旧共享内存模式
"""

import argparse
import os
import sys
import time

_PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_REAL_PKG_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
for _p in (_PKG_DIR, _REAL_PKG_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import ros1_chassis_ipc
import shm_ipc

STALE_FEEDBACK_S = 2.0


def read_feedback_velocity(channel):
    """返回 (线速度 m/s, 时间戳是否新鲜)。"""
    _enc, _rpm, vel, _volt, ts = channel.read()
    fresh = (ts > 0.0) and (abs(time.monotonic() - ts) <= STALE_FEEDBACK_S)
    return float(vel), fresh


def parse_args(argv=None):
    clean_argv = ros1_chassis_ipc.strip_ros_args(argv)
    parser = argparse.ArgumentParser(description="舵机/电机单点自检")
    parser.add_argument("--comm", choices=["ros1", "shm"], default="ros1",
                        help="底盘通信后端：ros1（默认）或 shm（旧共享内存回退）")
    parser.add_argument("--cmd-topic", default=ros1_chassis_ipc.DEFAULT_CMD_TOPIC,
                        help="ROS1 控制指令发布话题")
    parser.add_argument("--feedback-topic", default="",
                        help="ROS1 反馈订阅话题（默认按 --feedback-source 自动选择）")
    parser.add_argument("--feedback-source", choices=["feedback", "odom"], default="feedback",
                        help="ROS1 反馈消息源：feedback 或 odom")
    parser.add_argument("--positions", type=int, nargs="*",
                        default=[1500, 800, 1000, 1200, 1400, 1600, 1800, 2000, 2200, 1500],
                        help="要测试的舵机位置序列")
    parser.add_argument("--hold", type=float, default=1.5, help="每个位置保持秒数")
    parser.add_argument("--duty", type=float, default=0.0,
                        help="测试时下发的占空比，0 表示只动舵机不动电机")
    return parser.parse_args(clean_argv)


def main():
    args = parse_args()

    if args.comm == "ros1":
        ros1_chassis_ipc.ensure_ros_node("probe_servo", anonymous=True)
        cmd = ros1_chassis_ipc.create_ros_cmd_publisher(topic=args.cmd_topic, connect_wait_s=1.0)
        cmd.init(reset=False)
        fb_topic = args.feedback_topic.strip() if args.feedback_topic else None
        fb = ros1_chassis_ipc.create_ros_feedback_subscriber(topic=fb_topic, source=args.feedback_source)
        fb.init(reset=False)
        # 等待 ROS1 反馈话题完成一次建连握手
        wait_deadline = time.monotonic() + 0.3
        while time.monotonic() < wait_deadline and not ros1_chassis_ipc.is_ros_shutdown():
            _, fresh_now = read_feedback_velocity(fb)
            if fresh_now:
                break
            time.sleep(0.05)
    else:
        cmd = shm_ipc.create_cmd_channel()
        cmd.init(reset=False)
        fb = shm_ipc.create_feedback_channel()
        fb.init(reset=False)

    seq = 0
    print("=" * 72)
    print(f" 舵机/电机自检 [{args.comm.upper()}] | 需要底盘进程在运行 | Ctrl+C 立即停车回正")
    print("=" * 72)

    _vel, fresh = read_feedback_velocity(fb)
    if not fresh:
        print("提示：底盘反馈时间戳不新鲜，底盘进程可能没启动——指令不会被真正执行。")

    try:
        for position in args.positions:
            if ros1_chassis_ipc.is_ros_shutdown():
                break
            deadline = time.monotonic() + args.hold
            print(f"\n>>> 目标舵机位置 {position}（保持 {args.hold}s，占空比 {args.duty}）")
            while time.monotonic() < deadline and not ros1_chassis_ipc.is_ros_shutdown():
                seq = (seq + 1) & 0xFFFFFFFF or 1
                cmd.write(int(position), float(args.duty), seq, time.monotonic())
                vel, _ = read_feedback_velocity(fb)
                print(f"    pos={position} duty={args.duty:.3f} vel={vel:+.3f} m/s", end="\r")
                time.sleep(0.05)
            print()
    except KeyboardInterrupt:
        print("\n已中断")
    finally:
        # 退出前务必零速回正，避免留下一个非零占空比
        try:
            for _ in range(5):
                seq = (seq + 1) & 0xFFFFFFFF or 1
                cmd.write(1500, 0.0, seq, time.monotonic())
                time.sleep(0.05)
            print("已下发零速回正指令")
        finally:
            if args.comm == "ros1":
                for ch in (cmd, fb):
                    if hasattr(ch, "close"):
                        try:
                            ch.close()
                        except Exception:
                            pass
                ros1_chassis_ipc.shutdown_ros_node("probe_servo exit")


if __name__ == "__main__":
    main()
