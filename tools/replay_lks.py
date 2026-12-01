#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LKAS 离线回放工具（离线调试用，不进生产链路）。

把一段录好的行车视频喂给 LKAS 的图像处理链路，不需要摄像头、不需要车，
用来调 Canny / Hough / ROI 参数，并观察 CLAHE 与丢线迟滞的实际效果。

用法：
    python3 tools/replay_lks.py run.mp4                 # 打印统计
    python3 tools/replay_lks.py run.mp4 --out marked.mp4
    python3 tools/replay_lks.py run.mp4 --show          # 实时预览
    python3 tools/replay_lks.py run.mp4 --no-clahe      # 对比关闭 CLAHE 的效果
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import cv2 as cv
    import Python_4S_LKAS_20241119V1 as LKAS
except Exception as exc:
    print(f"无法加载 LKAS 链路: {exc}")
    sys.exit(1)


def classify(lane_state):
    if lane_state in ("single_left_est", "single_right_est"):
        return "single_est"
    if lane_state in ("single_left", "single_right"):
        return "single"
    if lane_state == "none":
        return "none"
    return "both"


def main():
    parser = argparse.ArgumentParser(description="LKAS 离线回放")
    parser.add_argument("video", help="输入视频路径")
    parser.add_argument("--out", default=None, help="输出叠加后的视频")
    parser.add_argument("--show", action="store_true", help="实时预览")
    parser.add_argument("--no-clahe", action="store_true", help="关闭 CLAHE")
    parser.add_argument("--no-adaptive-canny", action="store_true", help="关闭 Canny 强光自适应低阈值")
    parser.add_argument("--no-single-lane-est", action="store_true", help="关闭单边可见车道线在线半宽估中")
    parser.add_argument("--detect-mode", choices=("auto", "white", "canny"), default=LKAS.DEFAULT_DETECT_MODE,
                        help="检测模式：auto(白帽主检+Canny补缺) / white / canny")
    parser.add_argument("--tophat-width", type=int, default=LKAS.DEFAULT_TOPHAT_WIDTH,
                        help="水平白帽核宽(奇数px)")
    parser.add_argument("--tophat-min-thresh", type=int, default=LKAS.DEFAULT_TOPHAT_MIN_THRESH,
                        help="白帽响应最低门槛")
    parser.add_argument("--white-max-sat", type=int, default=LKAS.DEFAULT_WHITE_MAX_SAT,
                        help="白色低饱和度上限(HSV-S)")
    parser.add_argument("--lost-frames", type=int, default=LKAS.LOST_CONFIRM_FRAMES,
                        help="单边丢线确认帧数")
    args = parser.parse_args()

    LKAS.ENABLE_CLAHE = not args.no_clahe
    LKAS.ENABLE_ADAPTIVE_CANNY = not args.no_adaptive_canny
    LKAS.DETECT_MODE = args.detect_mode
    LKAS.TOPHAT_WIDTH = max(5, int(args.tophat_width) | 1)
    LKAS.TOPHAT_MIN_THRESH = max(1, int(args.tophat_min_thresh))
    LKAS.WHITE_MAX_SAT = max(10, min(255, int(args.white_max_sat)))
    stabilizer = LKAS.LaneErrorStabilizer(args.lost_frames)
    smoother = LKAS.ErrorSmoother(
        max_step=LKAS.DEFAULT_MAX_ERROR_STEP,
        deadband=LKAS.DEFAULT_ERROR_DEADBAND,
        alpha=LKAS.DEFAULT_ERROR_ALPHA,
    )
    lane_tracker = None if args.no_single_lane_est else LKAS.LaneWidthTracker()

    cap = cv.VideoCapture(args.video)
    if not cap.isOpened():
        print(f"打不开视频: {args.video}")
        sys.exit(2)

    target_w = LKAS.CAMERA_WIDTH
    target_h = LKAS.CAMERA_HEIGHT
    writer = None
    if args.out:
        fps = cap.get(cv.CAP_PROP_FPS) or 30.0
        writer = cv.VideoWriter(args.out, cv.VideoWriter_fourcc(*"mp4v"), fps, (target_w, target_h))

    stats = {"total": 0, "both": 0, "single_est": 0, "single": 0, "none": 0, "overexp_frames": 0}
    abs_err_sum = 0.0
    clipped_ratio_sum = 0.0
    servo_hist = {}

    print(
        f"回放 {args.video}  mode={LKAS.DETECT_MODE}  clahe={LKAS.ENABLE_CLAHE}  "
        f"tophat=({LKAS.TOPHAT_WIDTH}, min={LKAS.TOPHAT_MIN_THRESH}, sat<={LKAS.WHITE_MAX_SAT})  "
        f"lost_confirm={args.lost_frames}帧"
    )

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break

            if frame.shape[1] != target_w or frame.shape[0] != target_h:
                frame = cv.resize(frame, (target_w, target_h))

            exp_stats = LKAS.compute_roi_exposure_stats(frame)
            clipped_ratio_sum += exp_stats["clipped_ratio"]
            if exp_stats["clipped_ratio"] >= LKAS.OVEREXPOSE_WARN_RATIO:
                stats["overexp_frames"] += 1

            result, raw_err, lane_state = LKAS.process_image(
                frame, show_gui=False, return_state=True, detect_mode=LKAS.DETECT_MODE, lane_tracker=lane_tracker
            )
            servo = LKAS.compute_servo_command(raw_err, lane_state, stabilizer, smoother)
            abs_err_sum += abs(stabilizer.last_error)

            stats["total"] += 1
            stats[classify(lane_state)] += 1
            servo_hist[servo] = servo_hist.get(servo, 0) + 1

            if writer is not None:
                writer.write(result)
            if args.show:
                cv.imshow("replay", result)
                if cv.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        if args.show:
            cv.destroyAllWindows()

    total = max(1, stats["total"])
    print("-" * 60)
    print(f"总帧数       : {stats['total']}")
    print(f"双线正常     : {stats['both']} ({stats['both'] * 100.0 / total:.1f}%)")
    print(f"单线估中     : {stats['single_est']} ({stats['single_est'] * 100.0 / total:.1f}%)")
    print(f"单边丢线(满舵): {stats['single']} ({stats['single'] * 100.0 / total:.1f}%)")
    print(f"完全无车道线 : {stats['none']} ({stats['none'] * 100.0 / total:.1f}%)")
    print(f"ROI平均过曝占比 : {clipped_ratio_sum * 100.0 / total:.1f}%")
    print(f"严重过曝帧(>=15%): {stats['overexp_frames']} ({stats['overexp_frames'] * 100.0 / total:.1f}%)")
    print(f"平均|稳定后误差|: {abs_err_sum / total:.2f} px")
    if servo_hist:
        top = sorted(servo_hist.items(), key=lambda kv: kv[1], reverse=True)[:5]
        print("舵机指令分布(前5) : " + ", ".join(f"{pos}:{cnt}" for pos, cnt in top))
    print("提示：若 ROI 过曝占比高，实车需加 `--roi-ae` / `--exposure` 压低曝光或加遮光罩/偏振片；否则用 `--detect-mode` 对比 auto 与 canny。")


if __name__ == "__main__":
    main()
