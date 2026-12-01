#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""超声波单点自检工具（离线调试用，不进生产链路）。

用途：
1. 标定盲区与最大量程——把车贴到墙边，看读数在多少 cm 开始失真；
2. 检查地面反射/邻车干扰——在真实车位里左右各测一遍，确认 30cm 阈值是否合适；
3. 区分"真障碍"和"无回波超时"——超时读数会被驱动映射为 max_range_cm，
   一定要配合 last_timed_out 一起看，否则会把"看不见"当成"很远"。

用法：
    python3 tools/probe_ultrasonic.py                 # 左右交替打印
    python3 tools/probe_ultrasonic.py --side right    # 只看右侧
    python3 tools/probe_ultrasonic.py --csv run.csv --seconds 30
"""

import argparse
import csv
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import Python_4S_Ultrasonic_202604v3 as Ultra
except Exception as exc:  # 典型原因：不在 Jetson 上，缺少 Jetson.GPIO
    print(f"无法加载超声波驱动: {exc}")
    print("该工具需要在 Jetson Nano 上运行（依赖 Jetson.GPIO）。")
    sys.exit(1)


def main():
    parser = argparse.ArgumentParser(description="超声波单点自检")
    parser.add_argument("--side", choices=["both", "left", "right"], default="both")
    parser.add_argument("--hz", type=float, default=10.0, help="采样频率")
    parser.add_argument("--seconds", type=float, default=0.0, help="运行时长，0 表示直到 Ctrl+C")
    parser.add_argument("--csv", default=None, help="把采样结果写入 CSV")
    args = parser.parse_args()

    right = Ultra.UltraObj(Ultra.RIGHT_TRIG_PIN, Ultra.RIGHT_ECHO_PIN, unit="cm")
    left = Ultra.UltraObj(Ultra.LEFT_TRIG_PIN, Ultra.LEFT_ECHO_PIN, unit="cm")

    period = 1.0 / max(0.1, args.hz)
    deadline = time.monotonic() + args.seconds if args.seconds > 0 else None

    writer = None
    csv_file = None
    if args.csv:
        csv_file = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.writer(csv_file)
        writer.writerow(["t_s", "right_cm", "right_raw_cm", "right_timeout",
                         "left_cm", "left_raw_cm", "left_timeout"])

    print("=" * 72)
    print(" 超声波自检  |  Ctrl+C 退出  |  超时读数为最大量程，不等同于无遮挡")
    print("=" * 72)

    start = time.monotonic()
    try:
        while True:
            loop_start = time.monotonic()
            if deadline is not None and loop_start > deadline:
                break

            dist_r = right.detection() if args.side in ("both", "right") else float("nan")
            dist_l = left.detection() if args.side in ("both", "left") else float("nan")

            t = loop_start - start
            print(
                f"[{t:6.2f}s] R:{dist_r:7.2f}cm raw={right.last_raw_distance:7.2f}"
                f" {'TIMEOUT' if right.last_timed_out else '       '}"
                f" | L:{dist_l:7.2f}cm raw={left.last_raw_distance:7.2f}"
                f" {'TIMEOUT' if left.last_timed_out else '       '}"
            )

            if writer:
                writer.writerow([f"{t:.3f}", f"{dist_r:.2f}", f"{right.last_raw_distance:.2f}",
                                 int(right.last_timed_out), f"{dist_l:.2f}",
                                 f"{left.last_raw_distance:.2f}", int(left.last_timed_out)])

            sleep_s = period - (time.monotonic() - loop_start)
            if sleep_s > 0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        print("\n已停止")
    finally:
        if csv_file:
            csv_file.close()
            print(f"采样已写入 {args.csv}")
        Ultra.GPIO.cleanup()


if __name__ == "__main__":
    main()
