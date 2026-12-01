#!/usr/bin/env python3
#coding=UTF-8
import argparse
import math
import signal
import time

import cv2 as cv
import numpy as np

import shm_ipc

CAMERA_WIDTH = 320
CAMERA_HEIGHT = 240

# 舵机映射与平滑配置
SERVO_CENTER_TRIM = 1530
SERVO_MIN = 800
SERVO_MAX = 2200
ERR_RANGE = 80.0
UART_UPPER = 2000.0
MAX_ERROR_STEP_PER_FRAME = 20.0
# 实车运行默认平滑参数：适度阻尼既抑制摆头又保留泊出快速回正能力
DEFAULT_MAX_ERROR_STEP = 8.0
DEFAULT_ERROR_DEADBAND = 3.0
DEFAULT_ERROR_ALPHA = 0.45

# 单线在线半宽估中配置：白色虚线单侧暂时缺失时，用实时自学习半宽保持赛道居中，不再直接致盲
DEFAULT_LANE_HALF_WIDTH_PX = 85.0
MIN_LANE_HALF_WIDTH_PX = 50.0
MAX_LANE_HALF_WIDTH_PX = 130.0
LANE_WIDTH_EMA_ALPHA = 0.20
SINGLE_LANE_MAX_EST_ERR = 28.0

# 光照归一化：局部对比度均衡，抑制顶灯反光/阴影边界造成的整帧丢线
CLAHE_CLIP_LIMIT = 2.0
CLAHE_TILE_GRID = (8, 8)
ENABLE_CLAHE = True

# 室外强光抗反光 & 白色虚线提取配置
DEFAULT_DETECT_MODE = "auto"      # auto(白帽主检+Canny局部补缺) / white / canny
DETECT_MODE = DEFAULT_DETECT_MODE
DEFAULT_TOPHAT_WIDTH = 29         # 水平白帽核宽(奇数px)：滤除宽反光与硬阴影，仅留窄白线
TOPHAT_WIDTH = DEFAULT_TOPHAT_WIDTH
DEFAULT_TOPHAT_MIN_THRESH = 8     # 白帽响应最低门槛（适度降低以兼容低曝光下的暗灰赛道白虚线）
TOPHAT_MIN_THRESH = DEFAULT_TOPHAT_MIN_THRESH
TOPHAT_MAX_THRESH = 65            # 自适应阈值上限，防高光区阈值过高吞掉淡白线
TOPHAT_STD_K = 1.6
DEFAULT_WHITE_MAX_SAT = 110       # HSV 低饱和白线门控上限，过滤彩色路肩/反光纸箱
WHITE_MAX_SAT = DEFAULT_WHITE_MAX_SAT
WHITE_MIN_LIGHTNESS = 22          # 最低灰度门槛（调低防低曝光下暗灰赛道白虚线被一刀切杀）

# 白色虚线专用 Hough 参数（适配 100mm 虚线 / 50mm 断口，降低投票门槛并拉大断口容忍度）
WHITE_HOF_THRESHOLD = 10
WHITE_HOF_MIN_LINE_LEN = 6
WHITE_HOF_MAX_LINE_GAP = 45
# Canny 兜底分支虚线友好参数（替代原 40/20/10 防止虚线漏检）
CANNY_FALLBACK_HOF_THRESHOLD = 20
CANNY_FALLBACK_MIN_LINE_LEN = 10
CANNY_FALLBACK_MAX_LINE_GAP = 25
# 路面 ROI 上沿比例（抬高至 0.52 以稳定框入 2~3 段 100mm 白色虚线）
LANE_ROI_TOP_RATIO = 0.52

# Canny 兜底分支自适应低阈值（强光低对比度时自动下调过高的默认 75）
ENABLE_ADAPTIVE_CANNY = True
ADAPTIVE_CANNY_MIN_LOW = 20

# ROI 过曝监控与按需 V4L2 曝光控制（默认关闭 --roi-ae）
OVEREXPOSE_PIXEL_THRESH = 250
OVEREXPOSE_WARN_RATIO = 0.15
OVEREXPOSE_WARN_INTERVAL_S = 3.0
DEFAULT_ROI_AE = False

# 丢线迟滞：连续若干帧只看到单侧车道线才认可满舵，避免压线/阴影导致甩头
LOST_CONFIRM_FRAMES = 5
SINGLE_SIDE_ERROR = 79.0

# 摄像头偶发丢帧容忍上限（防 5V/4A 供电瞬时压降直接杀死 LKS 进程）
MAX_CONSECUTIVE_READ_FAILS = 15

# 终点横向白色实线检测配置（垂直白帽抗斜阴影/PVC 反光 + 单条横向连续带判据）
FINISH_ROI_TOP_RATIO = 0.55
FINISH_ROI_BOTTOM_RATIO = 0.96
FINISH_ROI_X_MIN_RATIO = 0.20
FINISH_ROI_X_MAX_RATIO = 0.80
FINISH_VTOPHAT_HEIGHT = 19
FINISH_ROW_WHITE_RATIO = 0.38
FINISH_MIN_RUN_RATIO = 0.28
FINISH_MIN_BAND_H = 2
FINISH_MAX_BAND_H = 26

# 终点弯道专用行扫描连通跟踪配置（突破直道 20°~80° 倾角过滤与 ±40px 误差限幅）
CURVE_ROAD_TOP_RATIO = 0.45
CURVE_ROAD_BOTTOM_RATIO = 0.88
CURVE_LOOKAHEAD_PX = 52
CURVE_NEAR_WEIGHT = 0.30
CURVE_LOOKAHEAD_WEIGHT = 0.70
CURVE_MAX_X_JUMP = 30
CURVE_MIN_TRACK_PTS = 8
CURVE_TOPHAT_MIN_THRESH = 20      # 弯道全局白帽门槛，防止空灰路面噪点被二值化成假双线
CURVE_TOPHAT_STD_K = 2.0
CURVE_ERR_CLAMP_BOTH = 65.0
CURVE_ERR_CLAMP_SINGLE = 85.0
CURVE_BASE_GAIN = 5.0
CURVE_KICK_EX = 20.0
CURVE_HIGH_GAIN = 12.0
CURVE_SERVO_SMOOTH = 0.40
CURVE_SERVO_MAX_STEP = 95
CURVE_DEFAULT_HALF_WIDTH_RATIO = 0.24

DEFAULT_TRACKBAR_PARAMS = {
    'canny_low_threshold': 75,
    'hof_threshold': 40,
    'hof_min_line_len': 20,
    'hof_max_line_gap': 10,
}

_gui_enabled = False
_exit_flag = False


def _signal_handler(sig, frame):
    global _exit_flag
    _exit_flag = True


signal.signal(signal.SIGINT, _signal_handler)
if hasattr(signal, "SIGTERM"):
    signal.signal(signal.SIGTERM, _signal_handler)


def nothing(x):
    pass


def setup_gui():
    global _gui_enabled
    cv.namedWindow('adjust')
    cv.createTrackbar('canny_low_threshold', 'adjust', DEFAULT_TRACKBAR_PARAMS['canny_low_threshold'], 255, nothing)
    cv.createTrackbar('hof_threshold', 'adjust', DEFAULT_TRACKBAR_PARAMS['hof_threshold'], 255, nothing)
    cv.createTrackbar('hof_min_line_len', 'adjust', DEFAULT_TRACKBAR_PARAMS['hof_min_line_len'], 255, nothing)
    cv.createTrackbar('hof_max_line_gap', 'adjust', DEFAULT_TRACKBAR_PARAMS['hof_max_line_gap'], 255, nothing)
    cv.moveWindow('adjust', 0, 0)
    _gui_enabled = True


def _get_param(name):
    if _gui_enabled:
        return cv.getTrackbarPos(name, 'adjust')
    return DEFAULT_TRACKBAR_PARAMS[name]


def grayscale(image):
    # cv.VideoCapture 默认返回 BGR 图像
    return cv.cvtColor(image, cv.COLOR_BGR2GRAY)


def canny(image):
    low_threshold = max(1, _get_param('canny_low_threshold'))
    return cv.Canny(image, low_threshold, low_threshold * 3)


def gaussian_blur(image):
    kernel_size = 3
    return cv.GaussianBlur(image, (kernel_size, kernel_size), 0)


_clahe = None


def enhance_contrast(image):
    """CLAHE 局部对比度均衡。

    相比全局 equalizeHist，CLAHE 按小块统计直方图，不会把暗部纹理整体拉亮
    而制造伪边缘；对顶灯反光、桥下阴影这类光照不均场景收益最明显。
    旧版 OpenCV（无 createCLAHE）或显式关闭时原样返回。
    """
    global _clahe
    if not ENABLE_CLAHE or not hasattr(cv, "createCLAHE"):
        return image
    if _clahe is None:
        _clahe = cv.createCLAHE(clipLimit=CLAHE_CLIP_LIMIT, tileGridSize=CLAHE_TILE_GRID)
    return _clahe.apply(image)


def region_of_interest(image, show_gui=False):
    imshape = image.shape
    # 底部左右对称裁剪（均留 30px 边距），上沿抬高至 0.52 以稳定覆盖多段白色虚线
    vertices = np.array([[(30, imshape[0]), (imshape[1] * 4 / 34, imshape[0] * LANE_ROI_TOP_RATIO),
                          (imshape[1] * 30 / 34, imshape[0] * LANE_ROI_TOP_RATIO), (imshape[1] - 30, imshape[0])]],
                        dtype=np.int32)
    mask = np.zeros_like(image)

    if len(image.shape) > 2:
        channel_count = image.shape[2]
        ignore_mask_color = (255,) * channel_count
    else:
        ignore_mask_color = 255

    cv.fillPoly(mask, vertices, ignore_mask_color)
    masked_image = cv.bitwise_and(image, mask)
    if show_gui:
        cv.imshow('ROI image', masked_image)
        cv.moveWindow('ROI image', 390, 300)
    return masked_image


def weighted_img(img, initial_img):
    alpha = 0.8
    beta = 1.0
    lambda_ = 0.0
    return cv.addWeighted(initial_img, alpha, img, beta, lambda_)


def bypass_angle_filter(lines):
    low_thres = 20.0
    high_thres = 80.0
    filtered_lines = []
    if lines is None:
        return filtered_lines
    for line in lines:
        for x1, y1, x2, y2 in line:
            if x1 == x2 or y1 == y2:
                continue
            angle = abs(np.arctan((y2 - y1) / (x2 - x1)) * 180.0 / np.pi)
            if low_thres < angle < high_thres:
                filtered_lines.append([[x1, y1, x2, y2]])
    return filtered_lines


def hough_lines(image, threshold=None, min_line_len=None, max_line_gap=None):
    rho = 2
    theta = np.pi / 180
    thr = max(1, int(_get_param('hof_threshold') if threshold is None else threshold))
    min_len = max(1, int(_get_param('hof_min_line_len') if min_line_len is None else min_line_len))
    max_gap = max(0, int(_get_param('hof_max_line_gap') if max_line_gap is None else max_line_gap))
    return cv.HoughLinesP(image, rho, theta, thr, np.array([]), min_len, max_gap)


def _is_real_array(obj):
    return obj is not None and hasattr(obj, "ndim") and hasattr(obj, "shape") and int(obj.ndim) >= 2


def compute_adaptive_threshold(values, min_thresh=TOPHAT_MIN_THRESH,
                               max_thresh=TOPHAT_MAX_THRESH, std_k=TOPHAT_STD_K):
    """基于区域统计计算自适应白帽阈值；纯平/无白线区域返回 None 防误检。"""
    low_b = float(min_thresh)
    high_b = max(low_b, float(max_thresh))
    if values is None:
        return None

    if hasattr(values, "size") and hasattr(values, "ndim"):
        if int(values.size) == 0:
            return None
        peak = float(np.max(values))
        if peak < low_b:
            return None
        mean_v = float(np.mean(values))
        std_v = float(np.std(values))
    else:
        flat = []
        for item in values:
            if isinstance(item, (list, tuple)):
                flat.extend(float(x) for x in item)
            else:
                flat.append(float(item))
        if not flat:
            return None
        peak = max(flat)
        if peak < low_b:
            return None
        mean_v = sum(flat) / float(len(flat))
        var_v = sum((v - mean_v) ** 2 for v in flat) / float(len(flat))
        std_v = math.sqrt(var_v)

    thr = mean_v + float(std_k) * std_v
    return max(low_b, min(high_b, thr))


def _flatten_gray_band(rows):
    vals = []
    for row in rows:
        for px in row:
            if isinstance(px, (list, tuple)) and len(px) >= 3:
                vals.append(0.114 * float(px[0]) + 0.587 * float(px[1]) + 0.299 * float(px[2]))
            else:
                vals.append(float(px))
    return vals


def _precompute_frame_channels(image):
    """每帧预计算一次灰度与 HSV-S 通道，供曝光统计/直道/终止线/弯道四路复用，避免重复色彩转换。"""
    if not _is_real_array(image):
        return None, None
    if int(image.ndim) >= 3:
        gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY) if hasattr(cv, "COLOR_BGR2GRAY") else None
        hsv_s = (
            cv.cvtColor(image, cv.COLOR_BGR2HSV)[:, :, 1]
            if hasattr(cv, "COLOR_BGR2HSV")
            else None
        )
        return gray, hsv_s
    return image, None


def compute_roi_exposure_stats(image, roi_top_ratio=0.55, clip_thresh=OVEREXPOSE_PIXEL_THRESH, gray_frame=None):
    """统计下半部路面 ROI 亮度均值、P95 分位与过曝截断像素占比。"""
    empty = {"mean": 0.0, "p95": 0.0, "clipped_ratio": 0.0}
    if image is None and gray_frame is None:
        return empty

    if _is_real_array(gray_frame):
        h = int(gray_frame.shape[0])
        if h <= 0:
            return empty
        y0 = max(0, min(h - 1, int(h * float(roi_top_ratio))))
        gray_band = gray_frame[y0:]
        if int(gray_band.size) == 0:
            return empty
        total = float(gray_band.size)
        return {
            "mean": float(np.mean(gray_band)),
            "p95": float(np.percentile(gray_band, 95)),
            "clipped_ratio": float(np.sum(gray_band >= clip_thresh)) / total,
        }

    if _is_real_array(image):
        h = int(image.shape[0])
        if h <= 0:
            return empty
        y0 = max(0, min(h - 1, int(h * float(roi_top_ratio))))
        band = image[y0:]
        if int(band.size) == 0:
            return empty
        gray_band = cv.cvtColor(band, cv.COLOR_BGR2GRAY) if int(band.ndim) >= 3 else band
        total = float(gray_band.size)
        return {
            "mean": float(np.mean(gray_band)),
            "p95": float(np.percentile(gray_band, 95)),
            "clipped_ratio": float(np.sum(gray_band >= clip_thresh)) / total,
        }

    if isinstance(image, (list, tuple)) and len(image) > 0:
        h = len(image)
        y0 = max(0, min(h - 1, int(h * float(roi_top_ratio))))
        vals = _flatten_gray_band(image[y0:])
        n = len(vals)
        if n == 0:
            return empty
        vals.sort()
        pos = 0.95 * float(n - 1)
        lo = int(pos)
        hi = min(n - 1, lo + 1)
        frac = pos - lo
        p95 = vals[lo] * (1.0 - frac) + vals[hi] * frac
        clipped = sum(1 for v in vals if v >= clip_thresh)
        return {
            "mean": sum(vals) / float(n),
            "p95": p95,
            "clipped_ratio": float(clipped) / float(n),
        }

    return empty


def _set_cap_prop(cap, prop_name, value):
    prop_id = getattr(cv, prop_name, None)
    if prop_id is None or cap is None or not hasattr(cap, "set"):
        return False
    try:
        res = cap.set(prop_id, value)
        return True if res is None else bool(res)
    except Exception:
        return False


def _enable_manual_exposure(cap):
    # V4L2 OpenCV 通常以 1 表示手动曝光，部分旧后端接受 0.25
    if _set_cap_prop(cap, "CAP_PROP_AUTO_EXPOSURE", 1):
        return True
    return _set_cap_prop(cap, "CAP_PROP_AUTO_EXPOSURE", 0.25)


def open_camera(device, width=CAMERA_WIDTH, height=CAMERA_HEIGHT,
                exposure=None, brightness=None, gain=None, contrast=None):
    """优先以 V4L2 后端打开摄像头并应用分辨率与可选曝光/画质参数。"""
    cap = None
    v4l2_backend = getattr(cv, "CAP_V4L2", None)
    if v4l2_backend is not None:
        try:
            cap = cv.VideoCapture(device, v4l2_backend)
        except Exception:
            cap = None
        if cap is not None and not cap.isOpened():
            try:
                cap.release()
            except Exception:
                pass
            cap = None
    if cap is None:
        cap = cv.VideoCapture(device)

    _set_cap_prop(cap, "CAP_PROP_FRAME_WIDTH", width)
    _set_cap_prop(cap, "CAP_PROP_FRAME_HEIGHT", height)
    _set_cap_prop(cap, "CAP_PROP_BUFFERSIZE", 1)

    if exposure is not None:
        _enable_manual_exposure(cap)
        _set_cap_prop(cap, "CAP_PROP_EXPOSURE", float(exposure))
    if brightness is not None:
        _set_cap_prop(cap, "CAP_PROP_BRIGHTNESS", float(brightness))
    if gain is not None:
        _set_cap_prop(cap, "CAP_PROP_GAIN", float(gain))
    if contrast is not None:
        _set_cap_prop(cap, "CAP_PROP_CONTRAST", float(contrast))
    return cap


class CameraExposureController:
    """按需路面 ROI 自动曝光控制（仅在显式开启 --roi-ae 时生效，压低强日光过曝）。"""

    def __init__(self, cap, enabled=False, update_interval=5,
                 min_exposure=25.0, max_exposure=500.0,
                 target_p95_high=240.0, target_p95_low=140.0,
                 max_clipped_ratio=0.18, down_factor=0.80, up_factor=1.15,
                 min_mean_for_down=75.0, low_mean_thresh=55.0):
        self.cap = cap
        self.enabled = bool(enabled)
        self.update_interval = max(1, int(update_interval))
        self.min_exposure = float(min_exposure)
        self.max_exposure = max(self.min_exposure, float(max_exposure))
        self.target_p95_high = float(target_p95_high)
        self.target_p95_low = float(target_p95_low)
        self.max_clipped_ratio = float(max_clipped_ratio)
        self.down_factor = float(down_factor)
        self.up_factor = float(up_factor)
        self.min_mean_for_down = float(min_mean_for_down)
        self.low_mean_thresh = float(low_mean_thresh)
        self._frame_count = 0
        self._fail_count = 0
        self._manual_mode_set = False
        self.current_exposure = self._read_initial_exposure()

    def _read_initial_exposure(self):
        prop_id = getattr(cv, "CAP_PROP_EXPOSURE", None)
        if self.cap is not None and prop_id is not None and hasattr(self.cap, "get"):
            try:
                val = float(self.cap.get(prop_id))
                if not math.isnan(val) and val > 0.0:
                    return max(self.min_exposure, min(self.max_exposure, val))
            except Exception:
                pass
        return max(self.min_exposure, min(self.max_exposure, 100.0))

    def _apply_exposure(self, target):
        if getattr(cv, "CAP_PROP_EXPOSURE", None) is None:
            self.enabled = False
            return None
        if not self._manual_mode_set:
            _enable_manual_exposure(self.cap)
            self._manual_mode_set = True
        ok = _set_cap_prop(self.cap, "CAP_PROP_EXPOSURE", float(target))
        if ok:
            self._fail_count = 0
            self.current_exposure = float(target)
            return self.current_exposure
        self._fail_count += 1
        if self._fail_count >= 3:
            self.enabled = False
            print("[警告] 摄像头驱动不支持 V4L2 动态写入曝光，已自动停用 --roi-ae")
        return None

    def update(self, stats):
        if not self.enabled or self.cap is None or not stats:
            return None
        self._frame_count += 1
        if self._frame_count % self.update_interval != 0:
            return None

        clipped = float(stats.get("clipped_ratio", 0.0))
        p95 = float(stats.get("p95", 0.0))
        mean_raw = stats.get("mean")
        has_mean = (mean_raw is not None)
        mean_val = float(mean_raw) if has_mean else 120.0
        cur = self.current_exposure

        # 深灰路面暗部保护：路面整体均值过暗时主动回升曝光，禁止为了压掉局部窗光把赛道整片压黑
        if has_mean and mean_val < self.low_mean_thresh:
            target = min(self.max_exposure, max(cur + 1.0, cur * self.up_factor))
        elif ((clipped > self.max_clipped_ratio or p95 > self.target_p95_high)
              and (not has_mean or mean_val > self.min_mean_for_down)):
            target = max(self.min_exposure, min(cur - 1.0, cur * self.down_factor))
        elif p95 < self.target_p95_low and clipped < 0.01:
            target = min(self.max_exposure, max(cur + 1.0, cur * self.up_factor))
        else:
            return None

        if abs(target - cur) < 0.5:
            return None
        return self._apply_exposure(target)


def err_generator(err):
    k = (UART_UPPER - SERVO_CENTER_TRIM) / ERR_RANGE
    b = UART_UPPER - k * ERR_RANGE
    return k * err + b


def clamp_servo(pos):
    return max(SERVO_MIN, min(SERVO_MAX, int(pos)))


class ErrorSmoother:
    """限制单帧车道线丢失/抖动导致的偏差跳变幅度，支持死区与一阶低通平滑抑制摆头。"""

    def __init__(self, max_step=MAX_ERROR_STEP_PER_FRAME, deadband=0.0, alpha=1.0):
        self.max_step = max(0.1, float(max_step))
        self.deadband = max(0.0, float(deadband))
        self.alpha = max(0.05, min(1.0, float(alpha)))
        self.last_error = 0.0

    def reset(self, value=0.0):
        self.last_error = float(value)

    def update(self, raw_error):
        err = float(raw_error)
        if self.deadband > 0.0:
            if abs(err) <= self.deadband:
                err = 0.0
            else:
                err -= math.copysign(self.deadband, err)
        target = self.alpha * err + (1.0 - self.alpha) * self.last_error
        delta = target - self.last_error
        if delta > self.max_step:
            delta = self.max_step
        elif delta < -self.max_step:
            delta = -self.max_step
        self.last_error += delta
        return self.last_error


class LaneErrorStabilizer:
    """单边丢线迟滞确认。

    draw_lines 只要某一帧看不到左线就返回 -80（等效满舵），经 ErrorSmoother
    摊到几帧后仍会把方向盘打到极限，压斑马线或过阴影时表现为"甩头/画龙"。
    这里要求同一种丢线状态（单左/单右/全无）连续出现 confirm_frames 帧才认可，
    否则沿用上一帧误差；双线恢复（包括恰好居中返回 0.0）立即生效，不引入延迟。
    """

    def __init__(self, confirm_frames=LOST_CONFIRM_FRAMES):
        self.confirm_frames = max(1, int(confirm_frames))
        self.lost_frames = 0
        self.lost_mode = None
        self.last_error = 0.0

    @staticmethod
    def _classify_mode(raw_error, lane_state=None):
        if lane_state is not None:
            return lane_state
        if raw_error <= -SINGLE_SIDE_ERROR:
            return "single_left"
        if raw_error >= SINGLE_SIDE_ERROR:
            return "single_right"
        if raw_error == 0.0:
            return "none"
        return "both"

    def update(self, raw_error, lane_state=None):
        raw_error = float(raw_error)
        mode = self._classify_mode(raw_error, lane_state)

        if mode in ("both", "single_left_est", "single_right_est"):
            self.lost_frames = 0
            self.lost_mode = None
            self.last_error = raw_error
            return raw_error

        if mode != self.lost_mode:
            self.lost_mode = mode
            self.lost_frames = 1
        else:
            self.lost_frames += 1

        if self.lost_frames < self.confirm_frames:
            return self.last_error
        self.last_error = raw_error
        return raw_error


class LaneWidthTracker:
    """双线正常时在线学习赛道半宽(px)，单线可见时结合实测线位反推赛道中线。"""

    def __init__(self, initial_half_width=DEFAULT_LANE_HALF_WIDTH_PX,
                 min_half=MIN_LANE_HALF_WIDTH_PX,
                 max_half=MAX_LANE_HALF_WIDTH_PX,
                 alpha=LANE_WIDTH_EMA_ALPHA):
        self.min_half = float(min_half)
        self.max_half = max(self.min_half, float(max_half))
        self.alpha = max(0.05, min(1.0, float(alpha)))
        self.half_width = max(self.min_half, min(self.max_half, float(initial_half_width)))

    def update_both(self, left_x_err, right_x_err):
        width = float(right_x_err) - float(left_x_err)
        if width <= 40.0:
            return
        obs_half = 0.5 * width
        if self.min_half <= obs_half <= self.max_half:
            self.half_width = self.alpha * obs_half + (1.0 - self.alpha) * self.half_width

    def estimate_from_left(self, left_x_err, img_w):
        lx = float(left_x_err)
        middle_x = float(img_w // 2)
        if not (0.0 <= lx <= (middle_x + 15.0)):
            return None
        est_mid = lx + self.half_width
        err = middle_x - est_mid
        return max(-SINGLE_LANE_MAX_EST_ERR, min(SINGLE_LANE_MAX_EST_ERR, err))

    def estimate_from_right(self, right_x_err, img_w):
        rx = float(right_x_err)
        middle_x = float(img_w // 2)
        if not ((middle_x - 15.0) <= rx <= float(img_w)):
            return None
        est_mid = rx - self.half_width
        err = middle_x - est_mid
        return max(-SINGLE_LANE_MAX_EST_ERR, min(SINGLE_LANE_MAX_EST_ERR, err))


def compute_servo_command(raw_err, lane_state, stabilizer, smoother):
    """由单帧检测结果计算待发布的舵机指令。

    关键防偏逻辑：
    - 当单边丢线被迟滞器正式确认（|held_err| >= SINGLE_SIDE_ERROR，即 ±80）时，
      不让 ErrorSmoother 把状态拉向 ±80，而是直接复位平滑器并输出满舵标记（1060/2000）。
      这样既能让 APS 立刻识别单边丢线并回正，又能避免丢线切入/恢复时平滑器在
      [-40, +40] 双线区间内拖出十几帧虚假转向斜坡导致持续向左偏离赛道。
    """
    held_err = stabilizer.update(raw_err, lane_state=lane_state)
    if abs(held_err) >= SINGLE_SIDE_ERROR:
        smoother.reset(0.0)
        return clamp_servo(err_generator(-held_err))
    smoothed_err = smoother.update(held_err)
    return clamp_servo(err_generator(-smoothed_err))


def _classify_segment_side(x1, y1, x2, y2, img_w, ref_y):
    """按斜率符号、半区位置与参考行交点判定线段归属 ('left' / 'right' / None)。"""
    if x2 == x1:
        return None, 0.0, 0.0
    slope = float(y2 - y1) / float(x2 - x1)
    if abs(slope) < 1e-6:
        return None, 0.0, 0.0
    intercept = float(y1) - slope * float(x1)
    x_at_ref = (ref_y - intercept) / slope

    middle_x = img_w // 2
    side_margin_x = int(img_w * 0.08)
    ref_margin_x = img_w * 0.15
    ref_outer_margin_x = img_w * 0.35

    if slope > 0:
        if max(x1, x2) < (middle_x - side_margin_x):
            return None, 0.0, 0.0
        if not ((middle_x - ref_margin_x) <= x_at_ref <= (img_w + ref_outer_margin_x)):
            return None, 0.0, 0.0
        return "right", slope, x_at_ref

    if min(x1, x2) > (middle_x + side_margin_x):
        return None, 0.0, 0.0
    if not (-ref_outer_margin_x <= x_at_ref <= (middle_x + ref_margin_x)):
        return None, 0.0, 0.0
    return "left", slope, x_at_ref


def split_lines_by_side(lines, img_w, img_h):
    """按车道归属规则将线段拆分为 (left_lines, right_lines)。"""
    left_lines = []
    right_lines = []
    ref_y = img_h - 50
    if lines is None:
        return left_lines, right_lines
    for line in lines:
        for x1, y1, x2, y2 in line:
            side, _, _ = _classify_segment_side(x1, y1, x2, y2, img_w, ref_y)
            if side == "left":
                left_lines.append([[x1, y1, x2, y2]])
            elif side == "right":
                right_lines.append([[x1, y1, x2, y2]])
    return left_lines, right_lines


def merge_lane_lines_by_side(primary_lines, fallback_lines, img_w, img_h):
    """主分支（白帽）已检出的一侧直接保留，仅当某侧缺失时才用 Canny 补缺。"""
    p_left, p_right = split_lines_by_side(primary_lines, img_w, img_h)
    f_left, f_right = split_lines_by_side(fallback_lines, img_w, img_h)
    merged = []
    merged.extend(p_left if p_left else f_left)
    merged.extend(p_right if p_right else f_right)
    return merged


def draw_lines_with_state(image, lines, lane_tracker=None):
    """拟合左右车道线并返回 (横向误差, 检测状态)。

    状态取值为 'both' / 'single_left_est' / 'single_right_est' / 'single_left' / 'single_right' / 'none'，
    避免把"双线居中(error=0)"与"完全丢线(error=0)"混为一谈；传入 lane_tracker 时单线可用在线半宽估中。
    """
    right_y_set = []
    right_x_set = []
    right_slope_set = []
    right_x_ref_set = []

    left_y_set = []
    left_x_set = []
    left_slope_set = []
    left_x_ref_set = []

    img_w = image.shape[1]
    middle_x = img_w // 2
    max_y = image.shape[0]
    ref_y = max_y - 50
    cv.circle(image, (middle_x, ref_y), 10, (0, 0, 255), -1)

    if lines is not None:
        for line in lines:
            for x1, y1, x2, y2 in line:
                side, slope, x_at_ref = _classify_segment_side(x1, y1, x2, y2, img_w, ref_y)
                if side == "right":
                    right_y_set.extend((y1, y2))
                    right_x_set.extend((x1, x2))
                    right_slope_set.append(slope)
                    right_x_ref_set.append(x_at_ref)
                elif side == "left":
                    left_y_set.extend((y1, y2))
                    left_x_set.extend((x1, x2))
                    left_slope_set.append(slope)
                    left_x_ref_set.append(x_at_ref)

    left_x_err = 0.0
    right_x_err = 0.0

    if left_y_set:
        lindex = left_y_set.index(min(left_y_set))
        left_x_top = left_x_set[lindex]
        left_y_top = left_y_set[lindex]
        lslope = float(np.median(left_slope_set))
        left_x_err = float(np.median(left_x_ref_set))
        left_x_bottom = int(left_x_top + (max_y - left_y_top) / lslope)
        cv.line(image, (left_x_bottom, max_y), (left_x_top, left_y_top), (0, 255, 0), 10)
        cv.circle(image, (int(left_x_err), int(ref_y)), 10, (0, 255, 255), -1)

    if right_y_set:
        rindex = right_y_set.index(min(right_y_set))
        right_x_top = right_x_set[rindex]
        right_y_top = right_y_set[rindex]
        rslope = float(np.median(right_slope_set))
        right_x_err = float(np.median(right_x_ref_set))
        right_x_bottom = int(right_x_top + (max_y - right_y_top) / rslope)
        cv.line(image, (right_x_top, right_y_top), (right_x_bottom, max_y), (0, 255, 0), 10)
        cv.circle(image, (int(right_x_err), int(ref_y)), 10, (0, 255, 255), -1)

    if right_y_set and left_y_set:
        if right_x_err <= left_x_err + 20.0:
            # 左右线交叉或间距异常（多见于车位纸箱/阴影误检），安全输出无偏直行避免甩头
            return 0.0, "none"
        if lane_tracker is not None:
            lane_tracker.update_both(left_x_err, right_x_err)
        miderr_x = (right_x_err + left_x_err) / 2.0
        cv.circle(image, (int(miderr_x), int(max_y - 50)), 10, (0, 255, 255), -1)
        error = middle_x - miderr_x
        error = 40.0 if error > 40.0 else (-40.0 if error < -40.0 else error)
        lane_state = "both"
    elif left_y_set and not right_y_set:
        est = lane_tracker.estimate_from_left(left_x_err, img_w) if lane_tracker is not None else None
        if est is not None:
            cv.circle(image, (int(middle_x - est), int(ref_y)), 10, (255, 255, 0), -1)
            error = est
            lane_state = "single_left_est"
        else:
            error = -80.0
            lane_state = "single_left"
    elif not left_y_set and right_y_set:
        est = lane_tracker.estimate_from_right(right_x_err, img_w) if lane_tracker is not None else None
        if est is not None:
            cv.circle(image, (int(middle_x - est), int(ref_y)), 10, (255, 255, 0), -1)
            error = est
            lane_state = "single_right_est"
        else:
            error = 80.0
            lane_state = "single_right"
    else:
        error = 0.0
        lane_state = "none"
    return error, lane_state


def draw_lines(image, lines):
    error, _ = draw_lines_with_state(image, lines)
    return error


def _supports_white_tophat(image):
    required = (
        "COLOR_BGR2GRAY",
        "COLOR_BGR2HSV",
        "morphologyEx",
        "MORPH_TOPHAT",
        "getStructuringElement",
        "MORPH_RECT",
        "medianBlur",
    )
    return _is_real_array(image) and all(hasattr(cv, name) for name in required)


def extract_white_lane_edges(image, tophat_width=None, min_thresh=None, max_sat=None, show_gui=False,
                             gray_frame=None, hsv_s_frame=None):
    """室外强光/低曝光反光白色虚线主提取器：水平白帽形态学 + HSV 低饱和门控 + 2x2 分区自适应阈值。"""
    h, w = int(image.shape[0]), int(image.shape[1])
    y0 = max(0, int(h * LANE_ROI_TOP_RATIO) - 4)
    kw = max(5, int(TOPHAT_WIDTH if tophat_width is None else tophat_width) | 1)
    min_t = TOPHAT_MIN_THRESH if min_thresh is None else min_thresh
    sat_lim = WHITE_MAX_SAT if max_sat is None else max_sat

    # 优先复用主循环预计算的灰度与 HSV-S 通道，避免同帧重复色彩转换
    if _is_real_array(gray_frame):
        gray_band = gray_frame[y0:h]
        s_band = hsv_s_frame[y0:h] if _is_real_array(hsv_s_frame) else None
    else:
        band = image[y0:h]
        if int(band.ndim) >= 3:
            gray_band = cv.cvtColor(band, cv.COLOR_BGR2GRAY)
            s_band = cv.cvtColor(band, cv.COLOR_BGR2HSV)[:, :, 1]
        else:
            gray_band = band
            s_band = None

    kernel_h = cv.getStructuringElement(cv.MORPH_RECT, (kw, 1))
    tophat = cv.morphologyEx(gray_band, cv.MORPH_TOPHAT, kernel_h)
    valid = gray_band >= WHITE_MIN_LIGHTNESS
    if s_band is not None:
        valid = valid & (s_band <= sat_lim)
    gated = np.where(valid, tophat, 0).astype(np.uint8)

    band_h = int(gated.shape[0])
    mid_y = band_h // 2
    mid_x = w // 2
    mask_band = np.zeros_like(gated)

    for ys in (slice(0, mid_y), slice(mid_y, band_h)):
        for xs in (slice(0, mid_x), slice(mid_x, w)):
            quad = gated[ys, xs]
            thr = compute_adaptive_threshold(
                quad,
                min_thresh=min_t,
                max_thresh=TOPHAT_MAX_THRESH,
                std_k=TOPHAT_STD_K,
            )
            if thr is not None:
                mask_band[ys, xs] = np.where(quad >= thr, 255, 0).astype(np.uint8)

    # 不做 3x3 medianBlur，避免把远处仅 1~2px 宽的细白色虚线整条擦除
    full_mask = np.zeros((h, w), dtype=np.uint8)
    full_mask[y0:h, :] = mask_band
    edges = cv.Canny(full_mask, 50, 150)
    return region_of_interest(edges, show_gui=show_gui)


def extract_adaptive_canny_edges(image, show_gui=False, gray_frame=None):
    """ROI 局部 CLAHE + 自适应 Canny 边缘提取；桩环境保持原兼容路径。"""
    if not _is_real_array(image):
        gray = grayscale(image)
        gray = enhance_contrast(gray)
        blur_gray = gaussian_blur(gray)
        edge_image = canny(blur_gray)
        return region_of_interest(edge_image, show_gui=show_gui)

    h, w = int(image.shape[0]), int(image.shape[1])
    y0 = max(0, int(h * LANE_ROI_TOP_RATIO) - 4)
    gray = gray_frame if _is_real_array(gray_frame) else grayscale(image)
    gray_roi = gray[y0:h]
    enhanced_roi = enhance_contrast(gray_roi)
    blur_roi = gaussian_blur(enhanced_roi)

    low_thr = max(1, _get_param('canny_low_threshold'))
    if ENABLE_ADAPTIVE_CANNY and not _gui_enabled:
        roi_std = float(np.std(blur_roi))
        low_thr = max(ADAPTIVE_CANNY_MIN_LOW, min(low_thr, int(round(roi_std * 0.9))))
    high_thr = min(255, low_thr * 3)
    edge_roi = cv.Canny(blur_roi, low_thr, high_thr)

    full_edges = np.zeros((h, w), dtype=np.uint8)
    full_edges[y0:h, :] = edge_roi
    return region_of_interest(full_edges, show_gui=show_gui)


def process_image(image, show_gui=False, return_state=False, detect_mode=None, lane_tracker=None,
                  gray_frame=None, hsv_s_frame=None):
    mode = str(detect_mode or DETECT_MODE).strip().lower()
    active_edges = None

    if mode != "canny" and _supports_white_tophat(image):
        white_edges = extract_white_lane_edges(
            image, show_gui=False, gray_frame=gray_frame, hsv_s_frame=hsv_s_frame
        )
        raw_white = hough_lines(
            white_edges,
            threshold=WHITE_HOF_THRESHOLD,
            min_line_len=WHITE_HOF_MIN_LINE_LEN,
            max_line_gap=WHITE_HOF_MAX_LINE_GAP,
        )
        white_lines = bypass_angle_filter(raw_white)
        img_h, img_w = int(image.shape[0]), int(image.shape[1])
        p_left, p_right = split_lines_by_side(white_lines, img_w, img_h)

        if mode == "white" or (p_left and p_right):
            filtered_lines = white_lines
            active_edges = white_edges
        else:
            canny_edges = extract_adaptive_canny_edges(image, show_gui=False, gray_frame=gray_frame)
            canny_lines = bypass_angle_filter(
                hough_lines(
                    canny_edges,
                    threshold=CANNY_FALLBACK_HOF_THRESHOLD,
                    min_line_len=CANNY_FALLBACK_MIN_LINE_LEN,
                    max_line_gap=CANNY_FALLBACK_MAX_LINE_GAP,
                )
            )
            filtered_lines = merge_lane_lines_by_side(white_lines, canny_lines, img_w, img_h)
            active_edges = cv.bitwise_or(white_edges, canny_edges) if hasattr(cv, "bitwise_or") else white_edges

        if show_gui and active_edges is not None:
            cv.imshow('ROI image', active_edges)
            cv.moveWindow('ROI image', 390, 300)
    else:
        masked_edges = extract_adaptive_canny_edges(image, show_gui=show_gui, gray_frame=gray_frame)
        filtered_lines = bypass_angle_filter(hough_lines(masked_edges))

    line_image = np.zeros_like(image)
    err, lane_state = draw_lines_with_state(line_image, filtered_lines, lane_tracker=lane_tracker)
    lines_edges = weighted_img(line_image, image)
    if return_state:
        return lines_edges, err, lane_state
    return lines_edges, err


def _extract_row_runs_values(row_vals, lo, hi, max_gap=2):
    """在一行二值像素序列 [lo, hi) 中提取白色连通段列表 [(start, end), ...]。"""
    if lo >= hi:
        return []
    if hasattr(row_vals, "ndim") and hasattr(np, "flatnonzero"):
        nz = np.flatnonzero(row_vals[lo:hi])
        if nz.size == 0:
            return []
        xs = (nz + lo).tolist()
        runs = []
        start = xs[0]
        end = xs[0]
        for x in xs[1:]:
            if (x - end) <= max_gap:
                end = x
            else:
                runs.append((start, end))
                start = x
                end = x
        runs.append((start, end))
        return runs

    runs = []
    in_run = False
    start = 0
    end = 0
    for x in range(lo, hi):
        if row_vals[x] > 0:
            if not in_run:
                start = x
                end = x
                in_run = True
            elif (x - end) <= max_gap:
                end = x
            else:
                runs.append((start, end))
                start = x
                end = x
    if in_run:
        runs.append((start, end))
    return runs


def _find_horizontal_finish_bands(binary_roi, y0, img_h,
                                  row_ratio=FINISH_ROW_WHITE_RATIO,
                                  min_run_ratio=FINISH_MIN_RUN_RATIO,
                                  min_band_h=FINISH_MIN_BAND_H,
                                  max_band_h=FINISH_MAX_BAND_H):
    """从二值化 ROI 掩码中识别横跨本车道的单条横向白色终止实线。"""
    if binary_roi is None:
        return False, 0.0, []

    if _is_real_array(binary_roi):
        h, w = int(binary_roi.shape[0]), int(binary_roi.shape[1])
        rows_iter = binary_roi
    elif isinstance(binary_roi, (list, tuple)) and len(binary_roi) > 0:
        h = len(binary_roi)
        w = len(binary_roi[0]) if isinstance(binary_roi[0], (list, tuple)) else 0
        rows_iter = binary_roi
    else:
        return False, 0.0, []

    if h <= 0 or w <= 0 or img_h <= 0:
        return False, 0.0, []

    min_white_px = max(1, int(math.ceil(float(w) * float(row_ratio))))
    min_run_px = max(1, int(math.ceil(float(w) * float(min_run_ratio))))

    hit_rows = []
    for r in range(h):
        row_vals = rows_iter[r]
        if _is_real_array(binary_roi):
            white_cnt = int(np.count_nonzero(row_vals))
        else:
            white_cnt = sum(1 for v in row_vals if v > 0)
        if white_cnt < min_white_px:
            hit_rows.append(False)
            continue
        runs = _extract_row_runs_values(row_vals, 0, w, max_gap=2)
        longest = max((e - s + 1) for s, e in runs) if runs else 0
        hit_rows.append(longest >= min_run_px)

    bands = []
    in_band = False
    b_start = 0
    for r, flag in enumerate(hit_rows):
        if flag and not in_band:
            b_start = r
            in_band = True
        elif not flag and in_band:
            band_h = r - b_start
            if min_band_h <= band_h <= max_band_h:
                bands.append((int(y0 + b_start), int(y0 + r)))
            in_band = False
    if in_band:
        band_h = h - b_start
        if min_band_h <= band_h <= max_band_h:
            bands.append((int(y0 + b_start), int(y0 + h)))

    # 终止线应为单条有效横向白带；若同时存在 >=2 条较宽白带（如斑马线）直接排斥；
    # 若仅 1 条有效宽带伴随极薄反光细纹(<=2px)，优先保留主终止线避免误漏检。
    if len(bands) == 0:
        return False, 0.0, bands
    if len(bands) > 1:
        major_bands = [b for b in bands if (b[1] - b[0]) >= 3]
        if len(major_bands) != 1:
            return False, 0.0, bands
        selected = major_bands[0]
    else:
        selected = bands[0]

    y_bot = selected[1]
    y_ratio = max(0.0, min(1.0, float(y_bot) / float(img_h)))
    return True, y_ratio, [selected]


def detect_finish_line(image,
                       roi_top_ratio=FINISH_ROI_TOP_RATIO,
                       roi_bottom_ratio=FINISH_ROI_BOTTOM_RATIO,
                       x_min_ratio=FINISH_ROI_X_MIN_RATIO,
                       x_max_ratio=FINISH_ROI_X_MAX_RATIO,
                       vtophat_height=FINISH_VTOPHAT_HEIGHT,
                       min_thresh=None,
                       max_sat=None,
                       gray_frame=None,
                       hsv_s_frame=None):
    """检测本车道前方横跨车道的单条白色终止实线，返回 (detected, y_bot_ratio, bands)。

    采用垂直方向形态学白帽 + HSV 低饱和门控，抵抗终点处的斜向阴影与 PVC 顶灯反光；
    横向范围限制在车道中心区域，避免车位端线与路肩干扰。
    """
    if image is None:
        return False, 0.0, []

    if _supports_white_tophat(image):
        h, w = int(image.shape[0]), int(image.shape[1])
        if h <= 4 or w <= 4:
            return False, 0.0, []
        y0 = max(0, min(h - 2, int(h * float(roi_top_ratio))))
        y1 = max(y0 + 2, min(h, int(h * float(roi_bottom_ratio))))
        x0 = max(0, min(w - 2, int(w * float(x_min_ratio))))
        x1 = max(x0 + 2, min(w, int(w * float(x_max_ratio))))

        if _is_real_array(gray_frame):
            gray_roi = gray_frame[y0:y1, x0:x1]
            s_roi = hsv_s_frame[y0:y1, x0:x1] if _is_real_array(hsv_s_frame) else None
        else:
            roi = image[y0:y1, x0:x1]
            if int(roi.ndim) >= 3:
                gray_roi = cv.cvtColor(roi, cv.COLOR_BGR2GRAY)
                s_roi = cv.cvtColor(roi, cv.COLOR_BGR2HSV)[:, :, 1]
            else:
                gray_roi = roi
                s_roi = None

        kh = max(5, int(vtophat_height) | 1)
        kernel_v = cv.getStructuringElement(cv.MORPH_RECT, (1, kh))
        vtophat = cv.morphologyEx(gray_roi, cv.MORPH_TOPHAT, kernel_v)

        min_t = TOPHAT_MIN_THRESH if min_thresh is None else min_thresh
        sat_lim = WHITE_MAX_SAT if max_sat is None else max_sat
        valid = gray_roi >= WHITE_MIN_LIGHTNESS
        if s_roi is not None:
            valid = valid & (s_roi <= sat_lim)
        gated = np.where(valid, vtophat, 0).astype(np.uint8)

        thr = compute_adaptive_threshold(
            gated,
            min_thresh=min_t,
            max_thresh=TOPHAT_MAX_THRESH,
            std_k=1.5,
        )
        if thr is None:
            return False, 0.0, []
        mask = np.where(gated >= thr, 255, 0).astype(np.uint8)
        mask = cv.medianBlur(mask, 3)
        # 窄核横向闭运算：桥接斜出库时倾斜终止线在单行上的微断口，且高度仅 3px 不会粘连多条斑马线
        if hasattr(cv, "MORPH_CLOSE"):
            close_kernel = cv.getStructuringElement(cv.MORPH_RECT, (9, 3))
            mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, close_kernel)
        return _find_horizontal_finish_bands(mask, y0, h)

    # 离线纯 Python 二维灰度列表兼容路径（供无 OpenCV/NumPy 宿主机单元测试使用）
    if isinstance(image, (list, tuple)) and len(image) > 4 and isinstance(image[0], (list, tuple)):
        h = len(image)
        w = len(image[0])
        if w <= 4:
            return False, 0.0, []
        y0 = max(0, min(h - 2, int(h * float(roi_top_ratio))))
        y1 = max(y0 + 2, min(h, int(h * float(roi_bottom_ratio))))
        x0 = max(0, min(w - 2, int(w * float(x_min_ratio))))
        x1 = max(x0 + 2, min(w, int(w * float(x_max_ratio))))
        roi_vals = []
        for r in range(y0, y1):
            row = image[r][x0:x1]
            gray_row = []
            for px in row:
                if isinstance(px, (list, tuple)) and len(px) >= 3:
                    g = 0.114 * float(px[0]) + 0.587 * float(px[1]) + 0.299 * float(px[2])
                else:
                    g = float(px)
                gray_row.append(g)
            roi_vals.append(gray_row)
        # 用每列背景中位值近似垂直顶帽，模拟抗阴影效果
        rh = len(roi_vals)
        rw = len(roi_vals[0])
        bg = [sorted(roi_vals[r][c] for r in range(rh))[rh // 2] for c in range(rw)]
        diff_mat = [
            [max(0.0, roi_vals[r][c] - bg[c]) if roi_vals[r][c] >= WHITE_MIN_LIGHTNESS else 0.0
             for c in range(rw)]
            for r in range(rh)
        ]
        min_t = TOPHAT_MIN_THRESH if min_thresh is None else min_thresh
        thr = compute_adaptive_threshold(diff_mat, min_thresh=min_t, max_thresh=TOPHAT_MAX_THRESH, std_k=1.5)
        if thr is None:
            return False, 0.0, []
        mask = [[255 if diff_mat[r][c] >= thr else 0 for c in range(rw)] for r in range(rh)]
        return _find_horizontal_finish_bands(mask, y0, h)

    return False, 0.0, []


class CurveLaneTracker:
    """终点弯道专用行扫描连通跟踪器（不受直道 20°~80° 倾角过滤与 ±40px 误差限制）。

    工作原理：
    - 在下部路面带提取水平白帽抗反光白线掩码；
    - 从车头近端向上逐行连通跟踪左右白实线，急弯近水平段也能连贯跟随；
    - 融合近端行（稳车头）与前瞻行（提前入弯），结合分段高增益输出全范围舵角 [800, 2200]。
    """

    def __init__(self,
                 center_trim=SERVO_CENTER_TRIM,
                 base_gain=CURVE_BASE_GAIN,
                 kick_ex=CURVE_KICK_EX,
                 high_gain=CURVE_HIGH_GAIN,
                 smooth=CURVE_SERVO_SMOOTH,
                 max_step=CURVE_SERVO_MAX_STEP,
                 lookahead_px=CURVE_LOOKAHEAD_PX):
        self.center_trim = clamp_servo(center_trim)
        self.base_gain = float(base_gain)
        self.kick_ex = float(kick_ex)
        self.high_gain = float(high_gain)
        self.smooth = max(0.0, min(0.95, float(smooth)))
        self.max_step = max(1, int(max_step))
        self.lookahead_px = max(4, int(lookahead_px))
        self.last_servo = self.center_trim
        self.half_w_px = None
        self.last_valid = 0
        self.last_ex = 0.0

    def reset(self):
        self.last_servo = self.center_trim
        self.last_valid = 0
        self.last_ex = 0.0

    def _deviation(self, ex):
        dev = float(ex) * self.base_gain
        mag = abs(float(ex))
        if mag > self.kick_ex:
            extra = (mag - self.kick_ex) * (self.high_gain - self.base_gain)
            dev += extra if ex > 0.0 else -extra
        return dev

    @staticmethod
    def _track_side(bw_roi, side, w):
        h = int(bw_roi.shape[0]) if _is_real_array(bw_roi) else len(bw_roi)
        if h <= 0 or w <= 0:
            return []
        init_lo, init_hi = (0, int(w * 0.62)) if side == "L" else (int(w * 0.38), w)
        mid = w / 2.0

        def _scan(allow_cross_mid_seed):
            pts = []
            prev_x = None
            seed_min_row = max(0, h - max(8, h // 2)) if allow_cross_mid_seed else 0
            for r in range(h - 2, -1, -1):
                row_vals = bw_roi[r]
                if prev_x is None:
                    if allow_cross_mid_seed and r < seed_min_row:
                        break
                    lo, hi = init_lo, init_hi
                else:
                    # 追踪建立后沿上一行位置动态开窗，急弯里车道线跨越画面中线也能连续跟随
                    lo = max(0, int(prev_x) - CURVE_MAX_X_JUMP)
                    hi = min(w, int(prev_x) + CURVE_MAX_X_JUMP + 1)
                runs = _extract_row_runs_values(row_vals, lo, hi, max_gap=2)
                if not runs:
                    continue
                centers = [0.5 * (a + b) for a, b in runs]
                if prev_x is None:
                    if side == "L":
                        own = [c for c in centers if c < mid]
                        if own:
                            x = max(own)
                        elif allow_cross_mid_seed:
                            x = min(centers)
                        else:
                            continue
                    else:
                        own = [c for c in centers if c > mid]
                        if own:
                            x = min(own)
                        elif allow_cross_mid_seed:
                            x = max(centers)
                        else:
                            continue
                else:
                    x = min(centers, key=lambda v: abs(v - prev_x))
                    if abs(x - prev_x) > CURVE_MAX_X_JUMP:
                        continue
                pts.append((float(x), int(r)))
                prev_x = x
            return pts if len(pts) >= CURVE_MIN_TRACK_PTS else []

        pts = _scan(allow_cross_mid_seed=False)
        if not pts:
            # 急弯底部白线已跨过画面中线时，允许在底部半幅放宽初始种子避免整侧漏初始化
            pts = _scan(allow_cross_mid_seed=True)
        return pts

    @staticmethod
    def _x_at(pts, row_idx):
        for xx, yy in pts:
            if yy == row_idx:
                return float(xx)
        below = [(yy, xx) for xx, yy in pts if yy >= row_idx]
        above = [(yy, xx) for xx, yy in pts if yy <= row_idx]
        if not below or not above:
            return None
        y1, x1 = min(below)
        y2, x2 = max(above)
        if y1 == y2:
            return float(x1)
        return float(x1 + (x2 - x1) * (row_idx - y1) / float(y2 - y1))

    def _center_at(self, left_pts, right_pts, row_idx, w):
        xl = self._x_at(left_pts, row_idx)
        xr = self._x_at(right_pts, row_idx)
        hl = xl is not None
        hr = xr is not None
        if not (hl or hr):
            return None, 0
        fallback_hw = float(w) * CURVE_DEFAULT_HALF_WIDTH_RATIO
        if hl and hr and (xr - xl) >= 35.0:
            c = 0.5 * (xl + xr)
            hw = 0.5 * (xr - xl)
            if 35.0 <= hw <= float(w) * 0.45:
                self.half_w_px = hw if self.half_w_px is None else (0.7 * self.half_w_px + 0.3 * hw)
            return c, 2
        if hl:
            hw = self.half_w_px if self.half_w_px is not None else fallback_hw
            return xl + hw, 1
        if hr:
            hw = self.half_w_px if self.half_w_px is not None else fallback_hw
            return xr - hw, 1
        return None, 0

    def update_from_mask(self, bw_roi, img_w):
        """基于二值白线 ROI 掩码更新弯道跟踪并返回 (servo_pos, curve_valid, left_pts, right_pts)。"""
        if bw_roi is None:
            self.last_valid = 0
            return self.last_servo, 0, [], []
        h = int(bw_roi.shape[0]) if _is_real_array(bw_roi) else len(bw_roi)
        if h < 6 or img_w <= 10:
            self.last_valid = 0
            return self.last_servo, 0, [], []

        left_pts = self._track_side(bw_roi, "L", img_w)
        right_pts = self._track_side(bw_roi, "R", img_w)
        y_near = max(0, h - 8)
        y_la = max(0, h - min(self.lookahead_px, h - 2))

        cn, vn = self._center_at(left_pts, right_pts, y_near, img_w)
        cl, vl = self._center_at(left_pts, right_pts, y_la, img_w)

        if cn is not None and cl is not None:
            center = CURVE_NEAR_WEIGHT * cn + CURVE_LOOKAHEAD_WEIGHT * cl
            valid = 2 if (vn == 2 or vl == 2) else 1
        elif cl is not None:
            center = cl
            valid = vl
        elif cn is not None:
            center = cn
            valid = vn
        else:
            self.last_valid = 0
            return self.last_servo, 0, left_pts, right_pts

        # 极性对齐：center > w/2 表示弯道向右偏移 -> raw_ex > 0 -> servo > center_trim (右转)
        raw_ex = center - (float(img_w) / 2.0)
        clamp_lim = CURVE_ERR_CLAMP_BOTH if valid == 2 else CURVE_ERR_CLAMP_SINGLE
        ex = max(-clamp_lim, min(clamp_lim, raw_ex))
        self.last_ex = ex

        target = float(self.center_trim) + self._deviation(ex)
        target = float(clamp_servo(round(target)))
        blended = self.smooth * float(self.last_servo) + (1.0 - self.smooth) * target
        delta = blended - float(self.last_servo)
        if delta > self.max_step:
            blended = float(self.last_servo + self.max_step)
        elif delta < -self.max_step:
            blended = float(self.last_servo - self.max_step)

        self.last_servo = clamp_servo(round(blended))
        self.last_valid = valid
        return self.last_servo, valid, left_pts, right_pts

    def update(self, image, tophat_width=None, min_thresh=None, max_sat=None,
               gray_frame=None, hsv_s_frame=None):
        """从 BGR 帧提取抗反光弯道白线并输出 (servo_pos, curve_valid, left_pts, right_pts, y_top)。"""
        if image is None:
            self.last_valid = 0
            return self.last_servo, 0, [], [], 0

        if _supports_white_tophat(image):
            h, w = int(image.shape[0]), int(image.shape[1])
            y0 = max(0, min(h - 6, int(h * CURVE_ROAD_TOP_RATIO)))
            y1 = max(y0 + 6, min(h, int(h * CURVE_ROAD_BOTTOM_RATIO)))
            if _is_real_array(gray_frame):
                gray_band = gray_frame[y0:y1]
                s_band = hsv_s_frame[y0:y1] if _is_real_array(hsv_s_frame) else None
            else:
                band = image[y0:y1]
                if int(band.ndim) >= 3:
                    gray_band = cv.cvtColor(band, cv.COLOR_BGR2GRAY)
                    s_band = cv.cvtColor(band, cv.COLOR_BGR2HSV)[:, :, 1]
                else:
                    gray_band = band
                    s_band = None

            kw = max(5, int(TOPHAT_WIDTH if tophat_width is None else tophat_width) | 1)
            kh = max(5, int(FINISH_VTOPHAT_HEIGHT) | 1)
            min_t = max(CURVE_TOPHAT_MIN_THRESH, int(TOPHAT_MIN_THRESH if min_thresh is None else min_thresh))
            sat_lim = WHITE_MAX_SAT if max_sat is None else max_sat
            # 水平 + 垂直正交双白帽取最大：急弯近水平弧线与竖向白线均可强响应，同时滤除大片阴影与反光斑
            kernel_h = cv.getStructuringElement(cv.MORPH_RECT, (kw, 1))
            kernel_v = cv.getStructuringElement(cv.MORPH_RECT, (1, kh))
            tophat_h = cv.morphologyEx(gray_band, cv.MORPH_TOPHAT, kernel_h)
            tophat_v = cv.morphologyEx(gray_band, cv.MORPH_TOPHAT, kernel_v)
            tophat = np.maximum(tophat_h, tophat_v)
            valid = gray_band >= WHITE_MIN_LIGHTNESS
            if s_band is not None:
                valid = valid & (s_band <= sat_lim)
            gated = np.where(valid, tophat, 0).astype(np.uint8)

            # 使用整条路面带统一自适应高门槛（不做 2x2 分区），杜绝空灰象限噪点被放大成假双线
            thr = compute_adaptive_threshold(
                gated, min_thresh=min_t, max_thresh=TOPHAT_MAX_THRESH, std_k=CURVE_TOPHAT_STD_K
            )
            if thr is None:
                self.last_valid = 0
                return self.last_servo, 0, [], [], y0
            mask_band = np.where(gated >= thr, 255, 0).astype(np.uint8)
            servo, cvalid, lpts, rpts = self.update_from_mask(mask_band, w)
            return servo, cvalid, lpts, rpts, y0

        if isinstance(image, (list, tuple)) and len(image) > 6 and isinstance(image[0], (list, tuple)):
            h = len(image)
            w = len(image[0])
            y0 = max(0, min(h - 6, int(h * CURVE_ROAD_TOP_RATIO)))
            y1 = max(y0 + 6, min(h, int(h * CURVE_ROAD_BOTTOM_RATIO)))
            mask_band = [
                [255 if (float(px) >= 160.0) else 0 for px in image[r]]
                for r in range(y0, y1)
            ]
            servo, cvalid, lpts, rpts = self.update_from_mask(mask_band, w)
            return servo, cvalid, lpts, rpts, y0

        self.last_valid = 0
        return self.last_servo, 0, [], [], 0


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="LKS 车道线检测系统")
    parser.add_argument("--camera", type=int, default=0, help="摄像头设备编号")
    parser.add_argument("--headless", action="store_true", help="无图形界面模式运行")
    parser.add_argument("--no-clahe", action="store_true", help="关闭 CLAHE 光照归一化")
    parser.add_argument("--detect-mode", choices=("auto", "white", "canny"), default=DEFAULT_DETECT_MODE,
                        help="检测模式：auto(白帽主检+Canny补缺) / white(纯白帽虚线) / canny(旧版)")
    parser.add_argument("--tophat-width", type=int, default=DEFAULT_TOPHAT_WIDTH,
                        help="水平白帽核宽(奇数px)，需大于白线宽、小于光斑宽")
    parser.add_argument("--tophat-min-thresh", type=int, default=DEFAULT_TOPHAT_MIN_THRESH,
                        help="白帽响应最低门槛，室外强光淡白线可适当下调(如 7~10)")
    parser.add_argument("--white-max-sat", type=int, default=DEFAULT_WHITE_MAX_SAT,
                        help="白色低饱和度上限(HSV-S 0~255)，过滤彩色杂物")
    parser.add_argument("--white-hof-threshold", type=int, default=WHITE_HOF_THRESHOLD,
                        help="白色虚线 Hough 投票阈值")
    parser.add_argument("--white-min-line-len", type=int, default=WHITE_HOF_MIN_LINE_LEN,
                        help="白色虚线最小线段长度(px)")
    parser.add_argument("--white-max-line-gap", type=int, default=WHITE_HOF_MAX_LINE_GAP,
                        help="白色虚线最大允许断口连接间隙(px)")
    parser.add_argument("--no-adaptive-canny", action="store_true",
                        help="关闭 Canny 分支强光自适应低阈值")
    parser.add_argument("--no-single-lane-est", action="store_true",
                        help="关闭单边可见车道线时的在线半宽居中估计（退回纯双线居中+单线回正）")
    parser.add_argument("--lane-half-width", type=float, default=DEFAULT_LANE_HALF_WIDTH_PX,
                        help="单线估中初始半车道宽度(px)")
    parser.add_argument("--exposure", type=float, default=None,
                        help="可选手动固定摄像头曝光值(通过 V4L2 写入，不传则沿用相机默认)")
    parser.add_argument("--brightness", type=float, default=None, help="可选摄像头亮度")
    parser.add_argument("--gain", type=float, default=None, help="可选摄像头增益")
    parser.add_argument("--contrast", type=float, default=None, help="可选摄像头对比度")
    parser.add_argument("--roi-ae", action="store_true", default=DEFAULT_ROI_AE,
                        help="按需开启路面 ROI 自动压曝控制（默认关闭）")
    parser.add_argument("--record-video", type=str, default=None,
                        help="可选录制原始行车视频路径(如 logs/bright.mp4)，供 replay_lks.py 离线对比调参")
    parser.add_argument("--lost-frames", type=int, default=LOST_CONFIRM_FRAMES,
                        help="单边丢线连续多少帧后才认可满舵")
    parser.add_argument("--center-trim", type=int, default=SERVO_CENTER_TRIM,
                        help="视觉端直行舵机中位微调值")
    parser.add_argument("--max-error-step", type=float, default=DEFAULT_MAX_ERROR_STEP,
                        help="单帧允许的最大偏差变化量(px)，越小越平稳")
    parser.add_argument("--error-deadband", type=float, default=DEFAULT_ERROR_DEADBAND,
                        help="视觉横向偏差死区(px)，抑制微小噪点来回摆头")
    parser.add_argument("--error-alpha", type=float, default=DEFAULT_ERROR_ALPHA,
                        help="视觉偏差一阶低通平滑系数(0.05~1.0)，越小越柔和")
    return parser.parse_args(argv)


if __name__ == '__main__':
    args = parse_args()
    ENABLE_CLAHE = not args.no_clahe
    ENABLE_ADAPTIVE_CANNY = not args.no_adaptive_canny
    DETECT_MODE = args.detect_mode
    TOPHAT_WIDTH = max(5, int(args.tophat_width) | 1)
    TOPHAT_MIN_THRESH = max(1, int(args.tophat_min_thresh))
    WHITE_MAX_SAT = max(10, min(255, int(args.white_max_sat)))
    WHITE_HOF_THRESHOLD = max(1, int(args.white_hof_threshold))
    WHITE_HOF_MIN_LINE_LEN = max(1, int(args.white_min_line_len))
    WHITE_HOF_MAX_LINE_GAP = max(0, int(args.white_max_line_gap))
    LOST_CONFIRM_FRAMES = max(1, args.lost_frames)
    SERVO_CENTER_TRIM = clamp_servo(args.center_trim)

    show_gui = not args.headless
    if show_gui:
        setup_gui()

    lks_channel = shm_ipc.create_lks_channel()
    lks_channel.init(reset=True)
    lks_ext_channel = shm_ipc.create_lks_ext_channel()
    lks_ext_channel.init(reset=True)

    print(f"LKS 启动: camera={args.camera}, mode={DETECT_MODE}, clahe={ENABLE_CLAHE}, "
          f"tophat=({TOPHAT_WIDTH}, min={TOPHAT_MIN_THRESH}, sat<={WHITE_MAX_SAT}), "
          f"white_hough=({WHITE_HOF_THRESHOLD}/{WHITE_HOF_MIN_LINE_LEN}/{WHITE_HOF_MAX_LINE_GAP}), "
          f"roi_ae={args.roi_ae}, exp={args.exposure}, "
          f"lost_confirm={LOST_CONFIRM_FRAMES}帧, trim={SERVO_CENTER_TRIM}, "
          f"step={args.max_error_step}, deadband={args.error_deadband}, alpha={args.error_alpha}, "
          f"headless={args.headless}")

    stabilizer = LaneErrorStabilizer(LOST_CONFIRM_FRAMES)
    smoother = ErrorSmoother(
        max_step=args.max_error_step,
        deadband=args.error_deadband,
        alpha=args.error_alpha,
    )
    lane_tracker = None if args.no_single_lane_est else LaneWidthTracker(
        initial_half_width=args.lane_half_width
    )
    curve_tracker = CurveLaneTracker(center_trim=SERVO_CENTER_TRIM)
    cap = open_camera(
        args.camera,
        width=CAMERA_WIDTH,
        height=CAMERA_HEIGHT,
        exposure=args.exposure,
        brightness=args.brightness,
        gain=args.gain,
        contrast=args.contrast,
    )
    ae_ctrl = CameraExposureController(cap, enabled=args.roi_ae)
    writer = None
    if args.record_video and hasattr(cv, "VideoWriter") and hasattr(cv, "VideoWriter_fourcc"):
        writer = cv.VideoWriter(
            args.record_video,
            cv.VideoWriter_fourcc(*"mp4v"),
            20.0,
            (CAMERA_WIDTH, CAMERA_HEIGHT),
        )

    last_overexp_warn = 0.0
    consecutive_read_fails = 0
    try:
        while not _exit_flag and cap.isOpened():
            ret, frame = cap.read()
            if not ret:
                consecutive_read_fails += 1
                if consecutive_read_fails >= MAX_CONSECUTIVE_READ_FAILS:
                    print(f"[错误] 摄像头连续 {consecutive_read_fails} 帧读取失败，退出 LKS")
                    break
                if consecutive_read_fails in (1, 5, 10):
                    print(
                        f"[警告] 摄像头偶发丢帧 ({consecutive_read_fails}/{MAX_CONSECUTIVE_READ_FAILS})，重试中..."
                    )
                time.sleep(0.02)
                continue
            consecutive_read_fails = 0
            if writer is not None:
                writer.write(frame)

            gray_full, hsv_s_full = _precompute_frame_channels(frame)
            stats = compute_roi_exposure_stats(frame, gray_frame=gray_full)
            ae_ctrl.update(stats)
            now_mono = time.monotonic()
            if (stats["clipped_ratio"] >= OVEREXPOSE_WARN_RATIO
                    and (now_mono - last_overexp_warn) >= OVEREXPOSE_WARN_INTERVAL_S):
                last_overexp_warn = now_mono
                print(
                    f"[警告] 路面 ROI 过曝占比 {stats['clipped_ratio'] * 100.0:.1f}% "
                    f"(p95={stats['p95']:.0f})，传感器可能已截断，建议开启 --roi-ae 或降低 --exposure"
                )

            result, raw_err, lane_state = process_image(
                frame, show_gui=show_gui, return_state=True, lane_tracker=lane_tracker,
                gray_frame=gray_full, hsv_s_frame=hsv_s_full,
            )
            servo_position = compute_servo_command(raw_err, lane_state, stabilizer, smoother)
            finish_found, finish_y_ratio, finish_bands = detect_finish_line(
                frame, gray_frame=gray_full, hsv_s_frame=hsv_s_full,
            )
            curve_servo, curve_valid, curve_lpts, curve_rpts, curve_y0 = curve_tracker.update(
                frame, gray_frame=gray_full, hsv_s_frame=hsv_s_full,
            )

            pub_ts = time.monotonic()
            lks_channel.write(servo_position, pub_ts)
            lks_ext_channel.write(
                curve_servo,
                int(curve_valid),
                float(finish_y_ratio),
                1 if finish_found else 0,
                pub_ts,
            )

            if show_gui:
                if finish_found and finish_bands and hasattr(cv, "rectangle"):
                    y_top, y_bot = finish_bands[0]
                    cv.rectangle(result, (int(CAMERA_WIDTH * FINISH_ROI_X_MIN_RATIO), y_top),
                                 (int(CAMERA_WIDTH * FINISH_ROI_X_MAX_RATIO), y_bot), (0, 255, 255), 2)
                for cx, cy in curve_lpts:
                    cv.circle(result, (int(cx), int(curve_y0 + cy)), 2, (255, 80, 0), -1)
                for cx, cy in curve_rpts:
                    cv.circle(result, (int(cx), int(curve_y0 + cy)), 2, (0, 80, 255), -1)
                if hasattr(cv, "putText") and hasattr(cv, "FONT_HERSHEY_SIMPLEX"):
                    fin_tag = f"FIN={finish_y_ratio:.2f}" if finish_found else "FIN=--"
                    cv.putText(
                        result,
                        f"{DETECT_MODE} {lane_state} clip={stats['clipped_ratio'] * 100.0:.0f}% "
                        f"curv={curve_servo}({curve_valid}) {fin_tag}",
                        (6, 16),
                        cv.FONT_HERSHEY_SIMPLEX,
                        0.40,
                        (0, 255, 255),
                        1,
                    )
                cv.imshow('LKS', result)
                cv.moveWindow('LKS', 390, 0)
                if cv.waitKey(1) & 0xFF == ord('q'):
                    break
            else:
                time.sleep(0.005)
    finally:
        if writer is not None:
            writer.release()
        cap.release()
        if show_gui:
            cv.destroyAllWindows()
