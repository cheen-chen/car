#!/usr/bin/env python3
#coding=UTF-8
# ------------------------------------------------------------------ #
# @file    : Python_4S_APS_20260528V1.py
# @platform: Python 3.6+ (Jetson Nano)
# @brief   : APS 自动泊车决策主控（ROS1 底盘通信 + LKS 共享内存 + 三段式车位探测 + 双类型连续泊入/驶出/续行）
# ------------------------------------------------------------------ #

import argparse
import math
import os
import signal
import sys
import threading
import time

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_REAL_DIR = os.path.dirname(os.path.realpath(__file__))
for _p in (_THIS_DIR, _REAL_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import Python_4S_Ultrasonic_202604v3 as Ultra
import ros1_chassis_ipc
import shm_ipc

DEFAULT_DUTY = 0.061
DEFAULT_POSITION = 1540           # 实车机械直行中位（1500 会持续向左跑偏；见实车日志 1/aps.log L70-98）
SERVO_MIN = 800
SERVO_MAX = 2200
WHEEL_BASE = 25.0                 # 小车轴距 (cm)
ULTRASONIC_THRESHOLD = 42.0       # 障碍物判定上限 (cm)：覆盖实车居中巡航时 25~37cm 侧向纸箱，低于 50+cm 空车位与对侧墙
ULTRASONIC_MIN_VALID = 5.0        # 近距离盲区过滤下限 (cm)，与 SAFETY_STOP_CM 对齐避免死带
WARMUP_COUNT = 5                  # 巡航前预热丢弃超声波次数（确保填满中值窗）
DEBOUNCE_WINDOW_S = 0.10          # 状态机切换连续确认时间窗 (s)，与循环频率解耦
SAFETY_STOP_CM = 5.0              # 极近障碍硬停距离 (cm)：盲区内的真实回波不再被忽略
MIN_GAP_DURATION_S = 0.50         # 有效车位空档最小时长 (s)，过滤障碍物间窄缝
MIN_SLOT_LENGTH_CM = 20.0         # 有效车位最小估算长度 (cm)，存在速度反馈时生效
TIMEOUT_WARN_COUNT = 25           # 连续无回波超时告警阈值（帧）
MAX_SEARCH_DISTANCE_M = 4.5       # 第1车位巡航最大允许里程 (m)，收紧防冲出 6m 赛道
MAX_SEARCH_TIME_S = 22.0          # 第1车位巡航纯时间兜底超时 (s)
SECOND_SLOT_MAX_SEARCH_DISTANCE_M = 2.2  # 第2车位巡航最大允许里程 (m)，漏检时保底刹停不丢首车位分
SECOND_SLOT_MAX_SEARCH_TIME_S = 12.0     # 第2车位巡航纯时间兜底超时 (s)
CONTROL_LOOP_DT = 0.05            # 主控制周期 (s)
DEFAULT_STOP_WAIT_S = 0.50        # 步首打舵与停稳等待时长 (s)
PARKED_SETTLE_WAIT_S = 1.20       # 泊车入位后显式停稳保持时长 (s)，便于裁判清晰确认四轮停稳
FEEDBACK_STALE_TIMEOUT_S = 1.0    # 底盘反馈时间戳超时清零阈值 (s)，防串口卡顿时陈旧速度反复积分
ULTRA_CROSSTALK_DELAY_S = 0.015   # 左右超声波发射隔离间隔 (s)，避免窄通道声波余波串扰
ULTRA_GAP_TIMEOUT_IGNORE_FRAMES = 3  # 纸箱斜角偶发无回波超时忽略帧数，超此帧数才视为真开阔空档
DEFAULT_MEDIAN_WINDOW = 3         # 超声波中值滤波窗口（3 点兼顾抗单帧尖峰与低延迟）
START_GATE_COMMAND = "go"         # 启动门控唯一起始口令（区分大小写，首尾空白忽略）
START_GATE_HOLD_INTERVAL_S = 0.10 # 启动门控静止保持心跳周期 (s)，远小于底盘 2.0s 看门狗

# 侧向近距主动避让护栏与极近障碍短退脱困（避免泊出后偶发贴箱直接 SafetyStopError 退赛）
NEAR_AVOID_CM = 12.0              # 触发主动向反侧推离的侧向距离阈值 (cm)
NEAR_AVOID_KP = 22.0              # 侧向避让比例增益 (舵机单位/cm)
NEAR_AVOID_MAX_OFFSET = 220       # 侧向避让最大反打舵偏量
MAX_NEAR_ESCAPE_ATTEMPTS = 2      # 触发 <= safety_stop_cm 时最多尝试短退脱离次数，超限才硬停退出
NEAR_ESCAPE_BACK_M = 0.08         # 单次近距脱离短倒车位移 (m)
NEAR_ESCAPE_BACK_S = 0.35         # 无速度反馈时近距脱离短倒车时长 (s)
NEAR_ESCAPE_STEER_OFFSET = 320    # 近距脱离倒车时向障碍同侧打舵量（使车头向反侧摆离纸箱）

# LKS 巡航保护与防摆头平滑参数：
# 双线正常误差 ±40px 对应 [1295, 1765]，超出仅来自单边丢线满舵（1060 / 2000）
LKS_DUAL_MIN = 1295
LKS_DUAL_MAX = 1765
DEFAULT_LKS_CENTER = 1530         # 与 LKS 端 SERVO_CENTER_TRIM(1530) 对齐，消除直行 30 单位右偏零点差
LKS_STALE_TIMEOUT_S = 2.0
LKS_EXT_STALE_TIMEOUT_S = 1.5
CRUISE_STEER_GAIN = 0.75          # 巡航视觉纠偏缩放系数（兼顾稳态抗摆头与泊出快速回中）
CRUISE_SERVO_DEADBAND = 10        # 巡航舵机死区（±10 ≈ ±0.3°，滤除微小噪点又不吞小偏差）
CRUISE_MAX_OFFSET = 200           # 巡航单侧最大允许偏舵（±200 ≈ ±5.7°，大幅缩短泊出回正半径）
CRUISE_SERVO_ALPHA = 0.55         # 巡航舵机一阶低通平滑系数（0.05~1.0）
CRUISE_MAX_STEP = 35              # 巡航每周期(50ms)最大舵角变化量，兼顾平稳与回中响应
POST_EXIT_STRAIGHT_HOLD_S = 0.15  # 泊出后刚切回巡航的短暂直行稳定时长(s)，缩短盲直行距离

# 闭环执行保护：存在有效速度反馈时自动走 distance/alpha 闭环，max_time 兜底防编码器失速
CLOSED_LOOP_TIMEOUT_SCALE = 2.2
CLOSED_LOOP_TIMEOUT_MIN_S = 2.0

# 卡死检测与脱困：速度长时间不跟随指令时，反向短脉冲后重试该步
STUCK_SPEED_EPS = 0.02            # 判定停滞的速度阈值 (m/s)
STUCK_HOLD_S = 0.60               # 低速持续多久判定卡死 (s)
STUCK_GRACE_S = 0.60              # 每步起步后忽略多久再判卡死 (s)
RECOVERY_PULSE_S = 0.35           # 脱困反向脉冲时长 (s)
MAX_RECOVERY_ATTEMPTS = 2         # 单步最多脱困重试次数

PARKING_TYPES = ("vertical", "side")
SIDE_FIRST_TYPE_PRIOR = {"left": "side", "right": "vertical"}  # 官方赛道拓扑：左先水平、右先垂直
PARKING_LENGTH_THRESHOLD = 55.0       # 垂直/水平车位长度分界阈值 (cm)：< 55 为垂直，>= 55 为水平
PARKING_GAP_TIME_THRESHOLD_S = 1.20   # 无速度反馈时垂直/水平车位空档时长分界阈值 (s)
VERTICAL_MIN_SLOT_LENGTH_CM = 25.0    # 垂直车位最小有效长度 (cm)，过滤障碍物间窄缝
VERTICAL_MIN_GAP_DURATION_S = 0.55    # 无速度反馈时垂直车位空档最小时长 (s)
SIDE_MIN_SLOT_LENGTH_CM = 45.0        # 水平/侧方车位最小有效长度 (cm)，防止误把过渡夹缝当水平车位
SIDE_MIN_GAP_DURATION_S = 1.05        # 无速度反馈时水平/侧方车位空档最小时长 (s)
MAX_SLOT_LENGTH_CM = 150.0            # 有效车位最大允许长度 (cm)，防止双侧探测时空旷对侧孤立障碍误武装
MAX_GAP_DURATION_S = 4.0              # 无速度反馈时有效车位空档最大时长 (s)，超时重置为开阔路段
INTER_SLOT_CRUISE_TIME_S = 0.8        # 第1车位泊出后进入第2车位寻位前的纯时间兜底上限 (s)
INTER_SLOT_CRUISE_DISTANCE_M = 0.12   # 第1车位泊出后的短距过渡目标位移 (m)，避免跳过 27cm 垂直头箱
FINAL_CRUISE_TIME_S = 3.0             # 第2车位泊出后逼近终止线的纯时间兜底上限 (s)

# 终段越过白色终止实线 + 沿弯道行驶 50cm 后停车参数
FINISH_TRIGGER_Y_RATIO = 0.78         # 终止线底边抵达画面底沿比例门槛（越大越接近车头）
FINISH_SEEN_MIN_Y_RATIO = 0.58        # 认为已可靠看到前方终止线的最小 y 比例（用于过底沿消失触发）
FINISH_CONFIRM_FRAMES = 2             # 终止线视觉连续确认帧数
FINISH_CROSS_OFFSET_M = 0.15          # 终止线触发后继续直行过线偏置 (m)，补偿镜头近端盲区
FINISH_CROSS_TIME_S = 0.65            # 无编码器反馈时过线偏置时间兜底 (s)
POST_FINISH_CURVE_DISTANCE_M = 0.50   # 越过终止线后沿弯道行驶目标弧长 (m) = 50cm
POST_FINISH_CURVE_TIME_S = 2.4        # 无编码器反馈时弯道行驶 50cm 的时间兜底 (s)
FINISH_APPROACH_MAX_M_SIDE = 0.35     # 第2车位为水平车位时，直道逼近终止线的最大兜底位移 (m)
FINISH_APPROACH_MAX_M_VERTICAL = 0.16 # 第2车位为垂直车位时，4步驶出已逼近终止线，收紧直道兜底上限防冲出弯道 (m)
CURVE_FEEDFORWARD_OFFSET = 500        # 弯道视觉丢线时向车位同侧施加的定曲率前馈舵偏 (~14.3°)
CURVE_MAX_OFFSET = 660                # 弯道跟踪向弯内最大允许偏舵 (~18.9°)
CURVE_OUTER_ALLOW_OFFSET = 40         # 弯道跟踪向弯外最大允许微调舵偏，严防反打冲出外道
CURVE_SERVO_ALPHA = 0.65              # 弯道舵机一阶低通平滑系数
CURVE_MAX_STEP = 85                   # 弯道单周期(50ms)最大舵角变化量
CURVE_DUTY_OFFSET = 0.012             # 终点急弯大舵角(|偏量|>=250)时叠加动力补偿，防低电/大转向阻力憋停
CURVE_BOOST_STEER_OFFSET = 250        # 触发弯道动力补偿的最小舵角偏离量
CURVE_STALL_HOLD_S = 0.80             # 终点弯道持续低速判定堵转断电保护时长 (s)，防持续大电流烧电机
CURVE_STALL_GRACE_S = 0.40            # 进入弯道起步宽限时长 (s)，避开起步加速阶段

# 垂直入库末步（回正倒车入库）左右超声波自动居中微调参数
CENTER_ALIGN_MAX_CM = 38.0            # 左右双侧均 <= 此距离时视为处于车位两箱之间（结合实车库内 R≈30.6/L≈21.2 标定）
CENTER_ALIGN_SUM_MAX_CM = 60.0        # 左右超声之和上限 (cm)：匹配实测库内净空(~52cm)，超限说明某侧打偏到空隙
CENTER_ALIGN_DEADBAND_CM = 1.5        # 左右差值死区 (cm)，偏差在此范围内保持直行防抖动
CENTER_ALIGN_KP = 12.0                # 温和比例增益 (舵机单位/cm)：diff = right - left，倒车时向宽侧微打舵
CENTER_ALIGN_MAX_OFFSET = 70          # 最大居中修正舵量 (±70 ≈ ±2.0°)，防止倒车大幅偏舵将车头甩出车位边线

# ================================================================== #
# 泊车与驶出轨迹配置（左右完全独立，可直接分别微调互不干扰）
# ================================================================== #

# --- 右侧垂直泊车 / 驶出 ---
_RIGHT_VERTICAL_STEPS = [
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.01, "time": 1.5, "distance": 0.41, "desc": "直行倒车回退"},
    {"steer_offset": -700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.4, "alpha": 36.0, "desc": "左打舵前进"},
    {"steer_offset": 650, "duty_sign": -1, "duty_offset": 0.01, "time": 2.4, "alpha": 43.0, "desc": "右打舵倒车"},
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.01, "time": 0.9, "distance": 0.15, "center_align": True, "desc": "回正倒车入库"},
]

_RIGHT_VERTICAL_EXIT_STEPS = [
    {"steer_offset": 0, "duty_sign": 1, "duty_offset": 0.0, "time": 0.65, "distance": 0.14, "desc": "直行前进至库口"},
    {"steer_offset": 700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.80, "alpha": 35.0, "desc": "右满舵前进斜出"},
    {"steer_offset": -700, "duty_sign": -1, "duty_offset": 0.01, "time": 1.15, "alpha": 19.0, "desc": "左满舵短退避箱回正"},
    {"steer_offset": 700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.30, "alpha": 24.0, "desc": "右满舵前进回正入道中（略偏左防压线）"},
]

# --- 左侧垂直泊车 / 驶出（独立标定，不绑定右侧镜像） ---
_LEFT_VERTICAL_STEPS = [
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.01, "time": 1.1, "distance": 0.29, "desc": "直行倒车回退"},
    {"steer_offset": 700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.4, "alpha": 36.0, "desc": "右打舵前进"},
    {"steer_offset": -600, "duty_sign": -1, "duty_offset": 0.01, "time": 2.35, "alpha": 43.0, "desc": "左打舵倒车"},
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.01, "time": 0.8, "distance": 0.12, "center_align": True, "desc": "回正倒车入库"},
]

_LEFT_VERTICAL_EXIT_STEPS = [
    {"steer_offset": 0, "duty_sign": 1, "duty_offset": 0.0, "time": 0.65, "distance": 0.14, "desc": "直行前进至库口"},
    {"steer_offset": -700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.80, "alpha": 34.0, "desc": "左满舵前进斜出"},
    {"steer_offset": 700, "duty_sign": -1, "duty_offset": 0.01, "time": 0.55, "alpha": 6.0, "desc": "右满舵短退避箱回正"},
    {"steer_offset": -700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.70, "alpha": 34.0, "desc": "左满舵前进回正入道中"},
]

# --- 右侧水平(侧方)泊车 / 驶出 ---
_RIGHT_SIDE_STEPS = [
    {"steer_offset": 0, "duty_sign": 1, "duty_offset": 0.0, "time": 0.9, "distance": 0.12, "desc": "直行微调前移"},
    {"steer_offset": 700, "duty_sign": -1, "duty_offset": 0.0, "time": 1.35, "alpha": 32.0, "desc": "右打舵倒车"},
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.0, "time": 0.75, "distance": 0.1, "desc": "回正倒车"},
    {"steer_offset": -700, "duty_sign": -1, "duty_offset": 0.0, "time": 1.35, "alpha": 25.0, "desc": "左打舵倒车"},
    {"steer_offset": 700, "duty_sign": 1, "duty_offset": 0.0, "time": 0.55, "alpha": 5.0, "desc": "右打舵前进"},
]

_RIGHT_SIDE_EXIT_STEPS = [
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.0, "time": 0.35, "distance": 0.02, "desc": "直行倒车留出前距"},
    {"steer_offset": -700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.40, "alpha": 26.0, "desc": "左打舵前进驶出"},
    {"steer_offset": 0, "duty_sign": 1, "duty_offset": 0.0, "time": 0.85, "distance": 0.12, "desc": "回正前进脱库"},
    {"steer_offset": 700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.35, "alpha": 27.0, "desc": "右打舵前进回正入轨"},
]

# --- 左侧水平(侧方)泊车 / 驶出（独立标定，不绑定右侧镜像） ---
_LEFT_SIDE_STEPS = [
    {"steer_offset": 0, "duty_sign": 1, "duty_offset": 0.0, "time": 1.7, "distance": 0.18, "desc": "直行前移用掉前方空位"},
    {"steer_offset": -700, "duty_sign": -1, "duty_offset": 0.0, "time": 1.25, "alpha": 30.0, "desc": "左打舵倒车"},
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.0, "time": 0.7, "distance": 0.08, "desc": "回正倒车"},
    {"steer_offset": 700, "duty_sign": -1, "duty_offset": 0.0, "time": 1.2, "alpha": 23.0, "desc": "右打舵倒车"},
    {"steer_offset": -700, "duty_sign": 1, "duty_offset": 0.0, "time": 0.60, "alpha": 5.0, "desc": "左打舵前进"},
]

_LEFT_SIDE_EXIT_STEPS = [
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.0, "time": 0.45, "distance": 0.1, "desc": "直行微退留出前距"},
    {"steer_offset": 700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.50, "alpha": 28.0, "desc": "右打舵前进驶出"},
    {"steer_offset": 0, "duty_sign": 1, "duty_offset": 0.0, "time": 1.10, "distance": 0.18, "desc": "回正前进脱库"},
    {"steer_offset": -700, "duty_sign": 1, "duty_offset": 0.0, "time": 1.65, "alpha": 33.0, "desc": "左打舵前进回正入轨（略偏左防压线）"},
]

# 泊车与驶出方式统一配置表（左右 4 套泊入/驶出序列完全独立，同时支持开环 time 与闭环 distance/alpha）
PARKING_CONFIG = {
    "right_vertical": {
        "name": "右侧垂直泊车",
        "exit_name": "右侧垂直车位驶出",
        "side": "right",
        "type": "vertical",
        "steps": _RIGHT_VERTICAL_STEPS,
        "exit_steps": _RIGHT_VERTICAL_EXIT_STEPS,
    },
    "left_vertical": {
        "name": "左侧垂直泊车",
        "exit_name": "左侧垂直车位驶出",
        "side": "left",
        "type": "vertical",
        "steps": _LEFT_VERTICAL_STEPS,
        "exit_steps": _LEFT_VERTICAL_EXIT_STEPS,
    },
    "right_side": {
        "name": "右侧侧方停车",
        "exit_name": "右侧水平车位驶出",
        "side": "right",
        "type": "side",
        "steps": _RIGHT_SIDE_STEPS,
        "exit_steps": _RIGHT_SIDE_EXIT_STEPS,
    },
    "left_side": {
        "name": "左侧侧方停车",
        "exit_name": "左侧水平车位驶出",
        "side": "left",
        "type": "side",
        "steps": _LEFT_SIDE_STEPS,
        "exit_steps": _LEFT_SIDE_EXIT_STEPS,
    },
}


class ParkingTimeoutError(RuntimeError):
    """巡航找车位超时或里程超限异常。"""


class SafetyStopError(RuntimeError):
    """极近障碍触发硬保护停车。"""


class ParkingStuckError(RuntimeError):
    """泊车动作执行中车辆卡死且脱困重试失败。"""


class ParkingMissionIncompleteError(RuntimeError):
    """双车位任务未完成垂直与水平全部泊入、驶出及续行阶段。"""


def clamp_servo(position):
    return max(SERVO_MIN, min(SERVO_MAX, int(position)))


def build_mode_key(side, slot_type):
    """根据泊车方向 ('right'/'left') 与车位类型 ('vertical'/'side'/'horizontal') 组合模式名。"""
    norm_side = str(side).strip().lower()
    if norm_side not in ("right", "left"):
        raise ValueError(f"不支持的泊车方向: {side}")
    norm_type = str(slot_type).strip().lower()
    if norm_type == "horizontal":
        norm_type = "side"
    if norm_type not in PARKING_TYPES:
        raise ValueError(f"不支持的车位类型: {slot_type}")
    mode = f"{norm_side}_{norm_type}"
    if mode not in PARKING_CONFIG:
        raise ValueError(f"未定义的泊车模式: {mode}")
    return mode


def resolve_parking_steps(direction, base_duty=DEFAULT_DUTY, servo_center=DEFAULT_POSITION, step_key="steps",
                          left_steer_trim=0, right_steer_trim=0, symmetric_steer_clamp=False,
                          vertical_final_distance=None):
    """根据基础占空比、机械中位与左右独立微调解析泊入或驶出各步目标舵角、占空比及开/闭环条件。"""
    cfg = PARKING_CONFIG.get(direction)
    if not cfg:
        return []

    side = cfg.get("side")
    slot_type = cfg.get("type")
    side_trim = int(right_steer_trim) if side == "right" else int(left_steer_trim)
    eff_center = clamp_servo(int(servo_center) + side_trim)
    max_sym_offset = min(SERVO_MAX - eff_center, eff_center - SERVO_MIN)

    resolved = []
    for raw in cfg.get(step_key, []):
        if isinstance(raw, (tuple, list)):
            pos, duty, dur, desc = raw
            resolved.append({
                "pos": clamp_servo(pos),
                "duty": float(duty),
                "time": float(dur),
                "desc": str(desc),
            })
            continue

        if "pos" in raw:
            pos = clamp_servo(int(raw["pos"]) + side_trim)
        else:
            steer_off = int(raw.get("steer_offset", 0))
            if symmetric_steer_clamp and steer_off != 0:
                steer_off = max(-max_sym_offset, min(max_sym_offset, steer_off))
            pos = clamp_servo(eff_center + steer_off)
        if "duty" in raw:
            duty = float(raw["duty"])
        else:
            sign = float(raw.get("duty_sign", 1.0))
            offset = float(raw.get("duty_offset", 0.0))
            duty = sign * (float(base_duty) + offset)

        step = {
            "pos": pos,
            "duty": duty,
            "time": float(raw["time"]),
            "desc": str(raw.get("desc", "")),
            "steer_center": eff_center,
        }
        if "distance" in raw and raw["distance"] is not None:
            dist_val = float(raw["distance"])
            if (step_key == "steps" and slot_type == "vertical"
                    and raw.get("center_align") and vertical_final_distance is not None):
                dist_val = max(0.02, float(vertical_final_distance))
            step["distance"] = dist_val
        if "alpha" in raw and raw["alpha"] is not None:
            step["alpha"] = float(raw["alpha"])
        if raw.get("center_align"):
            step["center_align"] = True
        resolved.append(step)
    return resolved


def resolve_exit_steps(direction, base_duty=DEFAULT_DUTY, servo_center=DEFAULT_POSITION,
                       left_steer_trim=0, right_steer_trim=0, symmetric_steer_clamp=False):
    """解析指定泊车模式对应的自动驶出序列。"""
    return resolve_parking_steps(
        direction,
        base_duty=base_duty,
        servo_center=servo_center,
        step_key="exit_steps",
        left_steer_trim=left_steer_trim,
        right_steer_trim=right_steer_trim,
        symmetric_steer_clamp=symmetric_steer_clamp,
    )


def format_parking_plan(direction,
                        base_duty=DEFAULT_DUTY,
                        servo_center=DEFAULT_POSITION,
                        closed_loop=False,
                        step_key="steps",
                        end_label="停车",
                        left_steer_trim=0,
                        right_steer_trim=0,
                        symmetric_steer_clamp=False,
                        vertical_final_distance=None):
    """根据 PARKING_CONFIG 自动生成可读轨迹描述。"""
    if direction not in PARKING_CONFIG:
        return "未知序列"
    steps = resolve_parking_steps(
        direction,
        base_duty=base_duty,
        servo_center=servo_center,
        step_key=step_key,
        left_steer_trim=left_steer_trim,
        right_steer_trim=right_steer_trim,
        symmetric_steer_clamp=symmetric_steer_clamp,
        vertical_final_distance=vertical_final_distance,
    )
    parts = []
    for idx, step in enumerate(steps, start=1):
        duty = step["duty"]
        action = "前进" if duty > 0 else ("倒车" if duty < 0 else "停车")
        if closed_loop and "distance" in step:
            target = f"{step['distance']:.2f}m(兜底{step['time']}s)"
        elif closed_loop and "alpha" in step:
            target = f"{step['alpha']:.1f}°(兜底{step['time']}s)"
        else:
            target = f"{step['time']}s"
        align_tag = "[超声居中]" if step.get("center_align") else ""
        parts.append(f"步骤{idx}:舵{step['pos']}{action}({step['desc']}{align_tag}){target}")
    parts.append(end_label)
    return " -> ".join(parts)


def format_exit_plan(direction, base_duty=DEFAULT_DUTY, servo_center=DEFAULT_POSITION, closed_loop=False):
    """根据 PARKING_CONFIG 自动生成可读泊出轨迹描述。"""
    return format_parking_plan(
        direction,
        base_duty=base_duty,
        servo_center=servo_center,
        closed_loop=closed_loop,
        step_key="exit_steps",
        end_label="驶出完成",
    )


class _SideSlotTracker:
    """单侧超声波独立三段式车位状态跟踪器：第1障碍 -> 空车位间隙 -> 第2障碍。"""

    def __init__(self, side, side_name, sensor):
        self.side = side
        self.side_name = side_name
        self.sensor = sensor
        self.state = "SEEK_FIRST_OBSTACLE"
        self.hit_since = None
        self.near_since = None
        self.first_obs_ts = None
        self.first_obs_dist = None
        self.gap_start_ts = None
        self.gap_end_ts = None
        self.second_obs_dist = None
        self.gap_vel_list = []
        self.last_gap_ts = None
        self.gap_distance_cm = 0.0
        self.gap_timeout_streak = 0

    def reset_to_open(self):
        self.state = "SEEK_FIRST_OBSTACLE"
        self.hit_since = None
        self.first_obs_ts = None
        self.first_obs_dist = None
        self.gap_start_ts = None
        self.gap_end_ts = None
        self.second_obs_dist = None
        self.gap_vel_list = []
        self.last_gap_ts = None
        self.gap_distance_cm = 0.0
        self.gap_timeout_streak = 0

    def confirm(self, condition, at_time, debounce_window_s):
        """时间窗去抖：条件需连续满足 debounce_window_s 才返回 True。

        用时间而不是帧数，是为了和循环频率解耦——超声波超时 30ms、共享内存
        抖动都会改变单帧耗时，按帧计数会让"100ms 确认"变成 60~200ms 漂移。
        """
        if not condition:
            self.hit_since = None
            return False
        if debounce_window_s <= 0.0:
            return True
        if self.hit_since is None:
            self.hit_since = at_time
            return False
        # 1e-6 容差：浮点累加的 0.1 可能算成 0.09999999，避免恰好卡在窗口边界
        return (at_time - self.hit_since) >= (debounce_window_s - 1e-6)

    def update(self, distance, at_velocity, now, is_valid_obstacle, ultrasonic_threshold,
               debounce_window_s, base_min_gap_s, eff_min_gap_s, eff_min_len_cm,
               eff_max_gap_s, eff_max_len_cm, is_timed_out=False):
        """推进单侧三段式探测状态机，确认有效车位时返回 slot_info 字典，否则返回 None。"""
        if self.state == "SEEK_FIRST_OBSTACLE":
            self.gap_timeout_streak = 0
            if self.confirm((not is_timed_out) and is_valid_obstacle(distance), now, debounce_window_s):
                self.first_obs_ts = now
                self.first_obs_dist = distance
                self.hit_since = None
                self.state = "SEEK_SLOT_GAP"
                print(
                    f"[{self.side_name}超声波] 检测到第1个障碍物边界 "
                    f"distance={distance:.2f} cm，等待进入空车位"
                )
            return None

        if self.state == "SEEK_SLOT_GAP":
            # 纸箱斜角偶发无回波超时(400cm)在短突发窗口内忽略，防提前切入空档拉长实测车位；
            # 若连续超时超过阈值则视为真实大空间开阔空档。
            if is_timed_out:
                self.gap_timeout_streak += 1
                if self.gap_timeout_streak <= ULTRA_GAP_TIMEOUT_IGNORE_FRAMES:
                    self.hit_since = None
                    return None
            else:
                self.gap_timeout_streak = 0

            if self.confirm(distance > ultrasonic_threshold, now, debounce_window_s):
                self.gap_start_ts = now
                self.last_gap_ts = now
                self.gap_distance_cm = 0.0
                self.gap_vel_list = [abs(at_velocity)]
                self.gap_timeout_streak = 0
                self.hit_since = None
                self.state = "SEEK_SECOND_OBSTACLE"
                print(f"[{self.side_name}超声波] 已进入中间空车位区域 distance={distance:.2f} cm")
            return None

        if self.state == "SEEK_SECOND_OBSTACLE":
            dt_gap = max(0.0, now - self.last_gap_ts) if self.last_gap_ts is not None else 0.0
            self.last_gap_ts = now
            self.gap_distance_cm += abs(at_velocity) * dt_gap * 100.0
            self.gap_vel_list.append(abs(at_velocity))
            cand_duration = max(0.0, now - self.gap_start_ts) if self.gap_start_ts is not None else 0.0
            if cand_duration > 1e-6:
                cand_len_cm = self.gap_distance_cm
                cand_vel = (cand_len_cm / 100.0) / cand_duration
            else:
                cand_vel = sum(self.gap_vel_list) / len(self.gap_vel_list) if self.gap_vel_list else 0.0
                cand_len_cm = 0.0
            has_vel_feedback = (cand_vel > 0.05)

            # 空档上限重置：防止双侧探测时空闲对侧经过单个孤立物体后跨越开阔路段误触发假车位
            if has_vel_feedback and eff_max_len_cm > 0.0:
                too_long = (cand_len_cm > (eff_max_len_cm + 1e-6))
            else:
                too_long = (eff_max_gap_s > 0.0 and cand_duration > (eff_max_gap_s + 1e-6))
            if too_long:
                print(
                    f"[{self.side_name}超声波] 空档过长重置 "
                    f"(耗时={cand_duration:.2f}s, 长度={cand_len_cm:.1f}cm, "
                    f"上限={eff_max_gap_s:.2f}s/{eff_max_len_cm:.1f}cm)，视为开阔路段"
                )
                self.reset_to_open()
                return None

            if self.confirm((not is_timed_out) and is_valid_obstacle(distance), now, debounce_window_s):
                if has_vel_feedback and eff_min_len_cm > 0.0:
                    # 存在有效车速反馈时，按物理车位长度校验主门槛，并保留基础最小时长滤除极短毛刺
                    too_short_time = (
                        base_min_gap_s > 0.0
                        and cand_duration < (base_min_gap_s - 1e-6)
                    )
                    too_short_len = (cand_len_cm < (eff_min_len_cm - 1e-6))
                else:
                    # 无速度反馈（开环）时，退回按空档时长校验目标车位门槛
                    too_short_time = (eff_min_gap_s > 0.0 and cand_duration < (eff_min_gap_s - 1e-6))
                    too_short_len = False

                if too_short_time or too_short_len:
                    print(
                        f"[{self.side_name}超声波] 空档过窄忽略 "
                        f"(耗时={cand_duration:.2f}s, 长度={cand_len_cm:.1f}cm, "
                        f"要求>={eff_min_gap_s:.2f}s / >={eff_min_len_cm:.1f}cm)，继续寻位"
                    )
                    self.first_obs_ts = now
                    self.first_obs_dist = distance
                    self.gap_start_ts = None
                    self.last_gap_ts = None
                    self.gap_distance_cm = 0.0
                    self.gap_vel_list = []
                    self.gap_timeout_streak = 0
                    self.hit_since = None
                    self.state = "SEEK_SLOT_GAP"
                    return None

                self.gap_end_ts = now
                self.second_obs_dist = distance
                print(
                    f"[{self.side_name}超声波] 检测到第2个障碍物边界 "
                    f"distance={distance:.2f} cm，自动判定为{self.side_name}车位，准备泊车"
                )
                return {
                    "side": self.side,
                    "first_obs_dist": self.first_obs_dist,
                    "second_obs_dist": self.second_obs_dist,
                    "first_obs_ts": self.first_obs_ts,
                    "gap_start_ts": self.gap_start_ts,
                    "gap_end_ts": self.gap_end_ts,
                    "gap_duration": cand_duration,
                    "ave_velocity": cand_vel,
                    "parking_length_cm": cand_len_cm,
                }
        return None


class APSController:
    """APS 自动泊车控制器，封装跨进程通信、双侧自动车位探测、状态流转与轨迹执行。"""

    def __init__(self,
                 cmd_channel,
                 lks_channel,
                 feedback_channel,
                 right_ultra,
                 left_ultra,
                 default_duty=DEFAULT_DUTY,
                 servo_center=DEFAULT_POSITION,
                 vel_scale=1.0,
                 ultrasonic_threshold=ULTRASONIC_THRESHOLD,
                 ultrasonic_min_valid=ULTRASONIC_MIN_VALID,
                 warmup_count=WARMUP_COUNT,
                 debounce_window_s=DEBOUNCE_WINDOW_S,
                 safety_stop_cm=SAFETY_STOP_CM,
                 min_gap_duration_s=MIN_GAP_DURATION_S,
                 min_slot_length_cm=MIN_SLOT_LENGTH_CM,
                 max_gap_duration_s=MAX_GAP_DURATION_S,
                 max_slot_length_cm=MAX_SLOT_LENGTH_CM,
                 max_search_distance=MAX_SEARCH_DISTANCE_M,
                 max_search_time=MAX_SEARCH_TIME_S,
                 second_slot_max_search_distance=SECOND_SLOT_MAX_SEARCH_DISTANCE_M,
                 second_slot_max_search_time=SECOND_SLOT_MAX_SEARCH_TIME_S,
                 loop_dt=CONTROL_LOOP_DT,
                 stop_wait_s=DEFAULT_STOP_WAIT_S,
                 parked_settle_s=PARKED_SETTLE_WAIT_S,
                 feedback_stale_timeout_s=FEEDBACK_STALE_TIMEOUT_S,
                 ultra_crosstalk_delay_s=ULTRA_CROSSTALK_DELAY_S,
                 left_steer_trim=0,
                 right_steer_trim=0,
                 symmetric_steer_clamp=False,
                 vertical_final_distance=None,
                 lks_stale_timeout_s=LKS_STALE_TIMEOUT_S,
                 cruise_guard=True,
                 closed_loop=True,
                 stuck_speed_eps=STUCK_SPEED_EPS,
                 stuck_hold_s=STUCK_HOLD_S,
                 stuck_grace_s=STUCK_GRACE_S,
                 recovery_pulse_s=RECOVERY_PULSE_S,
                 max_recovery_attempts=MAX_RECOVERY_ATTEMPTS,
                 clock=time.monotonic,
                 sleeper=time.sleep,
                 length_threshold_cm=PARKING_LENGTH_THRESHOLD,
                 gap_time_threshold_s=PARKING_GAP_TIME_THRESHOLD_S,
                 vertical_min_slot_length_cm=VERTICAL_MIN_SLOT_LENGTH_CM,
                 vertical_min_gap_duration_s=VERTICAL_MIN_GAP_DURATION_S,
                 side_min_slot_length_cm=SIDE_MIN_SLOT_LENGTH_CM,
                 side_min_gap_duration_s=SIDE_MIN_GAP_DURATION_S,
                 inter_slot_cruise_s=INTER_SLOT_CRUISE_TIME_S,
                 inter_slot_cruise_distance_m=INTER_SLOT_CRUISE_DISTANCE_M,
                 final_cruise_time_s=FINAL_CRUISE_TIME_S,
                 use_track_order_prior=True,
                 near_avoid_enabled=True,
                 near_avoid_cm=NEAR_AVOID_CM,
                 near_avoid_kp=NEAR_AVOID_KP,
                 near_avoid_max_offset=NEAR_AVOID_MAX_OFFSET,
                 max_near_escape_attempts=MAX_NEAR_ESCAPE_ATTEMPTS,
                 lks_ext_channel=None,
                 finish_trigger_y_ratio=FINISH_TRIGGER_Y_RATIO,
                 finish_confirm_frames=FINISH_CONFIRM_FRAMES,
                 finish_cross_offset_m=FINISH_CROSS_OFFSET_M,
                 finish_cross_time_s=FINISH_CROSS_TIME_S,
                 post_finish_curve_distance_m=POST_FINISH_CURVE_DISTANCE_M,
                 post_finish_curve_time_s=POST_FINISH_CURVE_TIME_S,
                 finish_approach_max_m_side=FINISH_APPROACH_MAX_M_SIDE,
                 finish_approach_max_m_vertical=FINISH_APPROACH_MAX_M_VERTICAL,
                 finish_approach_max_m=None,
                 curve_ff_offset=CURVE_FEEDFORWARD_OFFSET,
                 curve_max_offset=CURVE_MAX_OFFSET,
                 curve_outer_allow_offset=CURVE_OUTER_ALLOW_OFFSET,
                 curve_servo_alpha=CURVE_SERVO_ALPHA,
                 curve_max_step=CURVE_MAX_STEP,
                 curve_duty_offset=CURVE_DUTY_OFFSET,
                 center_align_enabled=True,
                 center_align_max_cm=CENTER_ALIGN_MAX_CM,
                 center_align_sum_max_cm=CENTER_ALIGN_SUM_MAX_CM,
                 center_align_deadband_cm=CENTER_ALIGN_DEADBAND_CM,
                 center_align_kp=CENTER_ALIGN_KP,
                 center_align_max_offset=CENTER_ALIGN_MAX_OFFSET,
                 cruise_steer_gain=CRUISE_STEER_GAIN,
                 cruise_servo_deadband=CRUISE_SERVO_DEADBAND,
                 cruise_max_offset=CRUISE_MAX_OFFSET,
                 cruise_servo_alpha=CRUISE_SERVO_ALPHA,
                 cruise_max_step=CRUISE_MAX_STEP,
                 post_exit_straight_s=POST_EXIT_STRAIGHT_HOLD_S,
                 lks_center=DEFAULT_LKS_CENTER):
        self.cmd_channel = cmd_channel
        self.lks_channel = lks_channel
        self.lks_ext_channel = lks_ext_channel
        self.feedback_channel = feedback_channel
        self.right_ultra = right_ultra
        self.left_ultra = left_ultra
        self.default_duty = float(default_duty)
        self.servo_center = clamp_servo(servo_center)
        self.lks_center = clamp_servo(lks_center)
        self.vel_scale = float(vel_scale)
        self.ultrasonic_threshold = float(ultrasonic_threshold)
        self.ultrasonic_min_valid = float(ultrasonic_min_valid)
        self.warmup_count = int(warmup_count)
        self.debounce_window_s = max(0.0, float(debounce_window_s))
        self.safety_stop_cm = float(safety_stop_cm)
        self.min_gap_duration_s = max(0.0, float(min_gap_duration_s))
        self.min_slot_length_cm = max(0.0, float(min_slot_length_cm))
        self.max_gap_duration_s = max(0.0, float(max_gap_duration_s))
        self.max_slot_length_cm = max(0.0, float(max_slot_length_cm))
        self.max_search_distance = float(max_search_distance)
        self.max_search_time = float(max_search_time)
        self.second_slot_max_search_distance = max(0.0, float(second_slot_max_search_distance))
        self.second_slot_max_search_time = max(0.0, float(second_slot_max_search_time))
        self.loop_dt = float(loop_dt)
        self.stop_wait_s = float(stop_wait_s)
        self.parked_settle_s = max(0.0, float(parked_settle_s))
        self.feedback_stale_timeout_s = max(0.0, float(feedback_stale_timeout_s))
        self.ultra_crosstalk_delay_s = max(0.0, float(ultra_crosstalk_delay_s))
        self.left_steer_trim = int(left_steer_trim)
        self.right_steer_trim = int(right_steer_trim)
        self.symmetric_steer_clamp = bool(symmetric_steer_clamp)
        self.vertical_final_distance = (
            None if vertical_final_distance is None else max(0.02, float(vertical_final_distance))
        )
        self.lks_stale_timeout_s = max(0.0, float(lks_stale_timeout_s))
        self.cruise_guard = bool(cruise_guard)
        self.closed_loop = bool(closed_loop)
        self.stuck_speed_eps = float(stuck_speed_eps)
        self.stuck_hold_s = float(stuck_hold_s)
        self.stuck_grace_s = float(stuck_grace_s)
        self.recovery_pulse_s = float(recovery_pulse_s)
        self.max_recovery_attempts = max(0, int(max_recovery_attempts))
        self.clock = clock
        self.sleep = sleeper
        self.length_threshold_cm = max(0.0, float(length_threshold_cm))
        self.gap_time_threshold_s = max(0.0, float(gap_time_threshold_s))
        self.vertical_min_slot_length_cm = max(0.0, float(vertical_min_slot_length_cm))
        self.vertical_min_gap_duration_s = max(0.0, float(vertical_min_gap_duration_s))
        self.side_min_slot_length_cm = max(0.0, float(side_min_slot_length_cm))
        self.side_min_gap_duration_s = max(0.0, float(side_min_gap_duration_s))
        self.inter_slot_cruise_s = max(0.0, float(inter_slot_cruise_s))
        self.inter_slot_cruise_distance_m = (
            None if inter_slot_cruise_distance_m is None else max(0.0, float(inter_slot_cruise_distance_m))
        )
        self.final_cruise_time_s = max(0.0, float(final_cruise_time_s))
        self.use_track_order_prior = bool(use_track_order_prior)
        self.near_avoid_enabled = bool(near_avoid_enabled)
        self.near_avoid_cm = max(0.0, float(near_avoid_cm))
        self.near_avoid_kp = max(0.0, float(near_avoid_kp))
        self.near_avoid_max_offset = max(0, int(near_avoid_max_offset))
        self.max_near_escape_attempts = max(0, int(max_near_escape_attempts))
        self.finish_trigger_y_ratio = max(0.1, min(1.0, float(finish_trigger_y_ratio)))
        self.finish_confirm_frames = max(1, int(finish_confirm_frames))
        self.finish_cross_offset_m = max(0.0, float(finish_cross_offset_m))
        self.finish_cross_time_s = max(0.0, float(finish_cross_time_s))
        self.post_finish_curve_distance_m = max(0.0, float(post_finish_curve_distance_m))
        self.post_finish_curve_time_s = max(0.0, float(post_finish_curve_time_s))
        self.finish_approach_max_m_side = max(0.0, float(finish_approach_max_m_side))
        self.finish_approach_max_m_vertical = max(0.0, float(finish_approach_max_m_vertical))
        self.finish_approach_max_m = (
            None if finish_approach_max_m is None else max(0.0, float(finish_approach_max_m))
        )
        self.curve_ff_offset = max(0, int(curve_ff_offset))
        self.curve_max_offset = max(0, int(curve_max_offset))
        self.curve_outer_allow_offset = max(0, int(curve_outer_allow_offset))
        self.curve_servo_alpha = max(0.05, min(1.0, float(curve_servo_alpha)))
        self.curve_max_step = max(0, int(curve_max_step))
        self.curve_duty_offset = max(0.0, float(curve_duty_offset))
        self.center_align_enabled = bool(center_align_enabled)
        self.center_align_max_cm = max(0.0, float(center_align_max_cm))
        self.center_align_sum_max_cm = max(0.0, float(center_align_sum_max_cm))
        self.center_align_deadband_cm = max(0.0, float(center_align_deadband_cm))
        self.center_align_kp = max(0.0, float(center_align_kp))
        self.center_align_max_offset = max(0, int(center_align_max_offset))
        self.cruise_steer_gain = max(0.0, min(1.5, float(cruise_steer_gain)))
        self.cruise_servo_deadband = max(0, int(cruise_servo_deadband))
        self.cruise_max_offset = max(0, int(cruise_max_offset))
        self.cruise_servo_alpha = max(0.05, min(1.0, float(cruise_servo_alpha)))
        self.cruise_max_step = max(0, int(cruise_max_step))
        self.post_exit_straight_s = max(0.0, float(post_exit_straight_s))
        self._last_cruise_servo = float(self.servo_center)
        self._seq = 0
        self._ever_moved = False
        self._has_negative_vel = False
        self.mission_state = "IDLE"
        self.mission_history = []
        self.mission_progress = self._init_mission_progress()
        self.step = 1

    def _init_mission_progress(self):
        return {
            "required_types": list(PARKING_TYPES),
            "completed_types": [],
            "remaining_types": list(PARKING_TYPES),
            "detected_side": None,
            "detected_sides": [],
            "type_status": {
                slot_type: {
                    "detected": False,
                    "side": None,
                    "mode": None,
                    "parked_in": False,
                    "exited": False,
                    "resumed_cruise": False,
                }
                for slot_type in PARKING_TYPES
            },
            "slots": [],
            "mission_completed": False,
        }

    def _set_mission_state(self, state):
        self.mission_state = state
        self.mission_history.append(state)
        print(f"[任务状态] -> {state}")

    def _resolve_side(self, direction_or_side):
        if direction_or_side in ("right", "left"):
            return direction_or_side
        cfg = PARKING_CONFIG.get(direction_or_side)
        if cfg is not None:
            return cfg["side"]
        raise ValueError(f"不支持的泊车方向或模式: {direction_or_side}")

    def _next_seq(self):
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        if self._seq == 0:
            self._seq = 1
        return self._seq

    def read_lks_servo(self):
        servo_pos, lks_ts = self.lks_channel.read()
        clamped = clamp_servo(servo_pos)
        return clamped, float(lks_ts)

    def read_lks_ext(self):
        """读取 LKS 扩展视觉通道：(curve_servo, curve_valid, finish_y_ratio, finish_detected, ts)。"""
        if self.lks_ext_channel is None:
            return self.lks_center, 0, 0.0, 0, 0.0
        curve_pos, curve_valid, finish_y, finish_det, ext_ts = self.lks_ext_channel.read()
        return clamp_servo(curve_pos), int(curve_valid), float(finish_y), int(finish_det), float(ext_ts)

    def read_feedback(self):
        signed_enc, motor_rpm, linear_vel, vesc_volt, fb_ts = self.feedback_channel.read()
        ts_val = float(fb_ts)
        stale = (
            self.feedback_stale_timeout_s > 0.0
            and ts_val > 0.0
            and (self.clock() - ts_val) > self.feedback_stale_timeout_s
        )
        eff_vel = 0.0 if stale else (float(linear_vel) * self.vel_scale)
        eff_rpm = 0.0 if stale else float(motor_rpm)
        return {
            "signed_encoder": int(signed_enc),
            "motor_rpm": eff_rpm,
            "linear_vel": eff_vel,
            "vesc_volt": float(vesc_volt),
            "ts": ts_val,
            "stale": stale,
        }

    def _read_ultrasonics(self):
        """交替读取左右超声波，中间按 ultra_crosstalk_delay_s 隔离以防窄通道声波余波串扰。"""
        right_dist = float(self.right_ultra.detection())
        if self.ultra_crosstalk_delay_s > 0.0:
            self.sleep(self.ultra_crosstalk_delay_s)
        left_dist = float(self.left_ultra.detection())
        return right_dist, left_dist

    def _sleep_loop_remainder(self):
        """扣减超声波防串扰间隔后的剩余循环睡眠时长，保持主控制周期稳定。"""
        if self.loop_dt > 0.0:
            rem = max(0.0, self.loop_dt - self.ultra_crosstalk_delay_s)
            if rem > 0.0:
                self.sleep(rem)

    def run(self, position=None, duty=None, stopFlag=False):
        """下发舵机与电机控制指令并返回当前 feedback 线速度 (m/s)。"""
        if position is None:
            position = self.servo_center
        if duty is None:
            duty = self.default_duty
        target_duty = 0.0 if stopFlag else float(duty)
        target_pos = clamp_servo(position)

        seq = self._next_seq()
        self.cmd_channel.write(target_pos, target_duty, seq, self.clock())

        if stopFlag and self.stop_wait_s > 0:
            self.sleep(self.stop_wait_s)

        fb = self.read_feedback()
        if abs(fb["linear_vel"]) > 0.05:
            # 记录"确实测到过车速"，作为闭环执行与卡死检测的使能条件，避免反馈缺失时误触发
            self._ever_moved = True
        if fb["linear_vel"] < -0.02:
            # 记录底盘编码器具备有符号倒车速度，用于 runModel 区分正向推进与反向滑行/反弹
            self._has_negative_vel = True
        return target_pos, fb["linear_vel"]

    def hold_still(self):
        """下发一帧零速回正心跳；不读反馈，避免污染 _ever_moved。"""
        seq = self._next_seq()
        self.cmd_channel.write(clamp_servo(self.servo_center), 0.0, seq, self.clock())
        return seq

    def wait_for_vision_startup(self, max_checks=30, interval_s=0.5):
        """等待 LKS 视觉程序开始输出数据，等待期间保持车辆静止。"""
        print("等待视觉程序启动...")
        initial_servo, initial_ts = self.read_lks_servo()
        for idx in range(1, max_checks + 1):
            # 保持零速心跳，确保底盘静止等待
            self.run(self.servo_center, 0.0, stopFlag=False)
            current_servo, current_ts = self.read_lks_servo()
            is_fresh_frame = (current_ts > 0.0) and (abs(self.clock() - current_ts) <= 2.0)
            has_progressed = (current_ts > initial_ts and current_ts > 0.0) or (current_servo != initial_servo)
            if is_fresh_frame or has_progressed:
                print(f"视觉程序已启动，当前舵机角度: {current_servo}")
                return True
            self.sleep(interval_s)
            print(f"等待中... ({idx}/{max_checks})")
        print("警告：视觉程序可能未启动，继续执行...")
        return False

    def wait_for_start_command(self, input_fn=None, output_fn=None,
                               hold_interval_s=START_GATE_HOLD_INTERVAL_S):
        """启动门控：车辆保持静止并持续喂心跳，直到终端输入精确的小写 go。

        返回 True 表示收到 go（可以启动任务）；返回 False 表示 stdin 已关闭(EOF)
        或零速保持失败，任务不得启动。Ctrl+C / SIGTERM 会以 KeyboardInterrupt 向上抛出。
        """
        input_fn = input if input_fn is None else input_fn
        output_fn = _default_gate_output if output_fn is None else output_fn
        hold_interval_s = max(0.02, float(hold_interval_s))

        try:
            self.hold_still()
        except Exception as exc:
            output_fn(f"[启动控制] 零速保持失败：{exc}")
            return False

        stop_event = threading.Event()
        hold_failed = threading.Event()

        def _keep_still():
            # 用 Event.wait 而不是 self.sleep：测试里的 sleeper 是假时钟，不会真正阻塞
            while not stop_event.wait(hold_interval_s):
                try:
                    self.hold_still()
                except Exception as exc:
                    hold_failed.set()
                    output_fn(f"[启动控制] 零速保持失败：{exc}")
                    return

        thread = threading.Thread(target=_keep_still, name="aps-start-gate-hold")
        thread.daemon = True
        thread.start()
        try:
            output_fn("[启动控制] 车辆保持静止，等待输入 go 启动任务（仅小写 go 生效，Ctrl+C 取消）")
            while True:
                try:
                    output_fn("go> ")
                    raw = input_fn()
                except (EOFError, OSError):
                    output_fn("[启动控制] 标准输入已关闭（EOF），未收到 go，任务不启动")
                    return False
                text = "" if raw is None else str(raw).strip()
                if text == START_GATE_COMMAND:
                    if hold_failed.is_set():
                        output_fn("[启动控制] 零速保持已失效，任务不启动")
                        return False
                    output_fn("[启动控制] 收到 go，开始执行赛题任务")
                    return True
                if text == "":
                    output_fn("[启动控制] 输入为空，车辆保持静止，请重新输入 go")
                else:
                    output_fn("[启动控制] 输入无效，仅接受小写 go；车辆保持静止")
        finally:
            stop_event.set()
            thread.join(timeout=1.0)

    def _is_valid_obstacle(self, distance):
        return self.ultrasonic_min_valid < distance <= self.ultrasonic_threshold

    @staticmethod
    def _clamp_lks_soft(position):
        return max(LKS_DUAL_MIN, min(LKS_DUAL_MAX, int(position)))

    def _reset_cruise_servo_filter(self):
        """将巡航舵机平滑状态复位到机械中位，避免泊车期间的视觉残余偏角在切回巡航首帧甩头。"""
        self._last_cruise_servo = float(self.servo_center)

    def _apply_gap_guard(self, position, side_is_right=None, state="CRUISE_TRACK",
                         right_state=None, left_state=None):
        """在确认经过空车位缺口期禁止向车位侧内打舵，其余区间原样放行。"""
        pos = int(position)
        if state == "CRUISE_TRACK":
            return pos

        if side_is_right is None and (right_state is not None or left_state is not None):
            right_in_gap = (right_state == "SEEK_SECOND_OBSTACLE")
            left_in_gap = (left_state == "SEEK_SECOND_OBSTACLE")
            if right_in_gap and left_in_gap:
                return self.servo_center
            if right_in_gap:
                return min(self.servo_center, pos)
            if left_in_gap:
                return max(self.servo_center, pos)
            return pos

        if state == "SEEK_SECOND_OBSTACLE":
            # 正在经过已知泊车侧的空车位缺口：禁止向泊车侧内打舵
            if side_is_right:
                return min(self.servo_center, pos)
            return max(self.servo_center, pos)

        return pos

    def _guard_cruise_servo(self, position, side_is_right=None, state="CRUISE_TRACK",
                            right_state=None, left_state=None):
        """巡航视觉转向安全保护：拦截单边丢线满舵回正，并叠加空档禁内偏约束。"""
        pos = int(position)
        if pos < LKS_DUAL_MIN or pos > LKS_DUAL_MAX:
            return self.servo_center
        return self._apply_gap_guard(
            pos,
            side_is_right=side_is_right,
            state=state,
            right_state=right_state,
            left_state=left_state,
        )

    def _smooth_cruise_servo(self, target_position, side_is_right=None, state="CRUISE_TRACK",
                             right_state=None, left_state=None):
        """巡航舵机防摆头滤波：死区 + 比例增益衰减 + 一阶低通 + 单步变化率限速。"""
        offset = float(target_position) - float(self.servo_center)
        if self.cruise_servo_deadband > 0:
            if abs(offset) <= self.cruise_servo_deadband:
                offset = 0.0
            else:
                offset -= math.copysign(self.cruise_servo_deadband, offset)
        scaled = offset * self.cruise_steer_gain
        if self.cruise_max_offset > 0:
            scaled = max(-float(self.cruise_max_offset), min(float(self.cruise_max_offset), scaled))
        damped_target = float(self.servo_center) + scaled

        prev = float(self._last_cruise_servo)
        ema_pos = self.cruise_servo_alpha * damped_target + (1.0 - self.cruise_servo_alpha) * prev
        if self.cruise_max_step > 0:
            delta = ema_pos - prev
            if delta > self.cruise_max_step:
                ema_pos = prev + self.cruise_max_step
            elif delta < -self.cruise_max_step:
                ema_pos = prev - self.cruise_max_step

        smoothed = clamp_servo(round(ema_pos))

        # 经过空车位缺口时平滑输出同样严禁向车位侧内偏
        if state == "SEEK_SECOND_OBSTACLE" and side_is_right is not None:
            smoothed = min(self.servo_center, smoothed) if side_is_right else max(self.servo_center, smoothed)
        elif side_is_right is None and (right_state is not None or left_state is not None):
            right_in_gap = (right_state == "SEEK_SECOND_OBSTACLE")
            left_in_gap = (left_state == "SEEK_SECOND_OBSTACLE")
            if right_in_gap and left_in_gap:
                smoothed = self.servo_center
            elif right_in_gap:
                smoothed = min(self.servo_center, smoothed)
            elif left_in_gap:
                smoothed = max(self.servo_center, smoothed)

        self._last_cruise_servo = float(smoothed)
        return smoothed

    def _apply_side_repulsion(self, position, right_dist, left_dist):
        """巡航侧向近距主动避让护栏：贴近纸箱(<=near_avoid_cm)时禁止向箱侧打舵并温和反打推离。"""
        pos = int(position)
        if not self.near_avoid_enabled or self.near_avoid_cm <= 0.0:
            return pos

        right_close = (
            not getattr(self.right_ultra, "last_timed_out", False)
            and 0.0 < float(right_dist) <= self.near_avoid_cm
        )
        left_close = (
            not getattr(self.left_ultra, "last_timed_out", False)
            and 0.0 < float(left_dist) <= self.near_avoid_cm
        )
        if not (right_close or left_close):
            return pos

        new_pos = pos
        if right_close and not left_close:
            repulse = min(
                self.near_avoid_max_offset,
                int(round((self.near_avoid_cm - float(right_dist)) * self.near_avoid_kp)),
            )
            safe_max = clamp_servo(self.servo_center - repulse)
            new_pos = min(pos, safe_max)
        elif left_close and not right_close:
            repulse = min(
                self.near_avoid_max_offset,
                int(round((self.near_avoid_cm - float(left_dist)) * self.near_avoid_kp)),
            )
            safe_min = clamp_servo(self.servo_center + repulse)
            new_pos = max(pos, safe_min)
        else:
            # 双侧同时贴近时向宽侧微偏居中
            diff = float(right_dist) - float(left_dist)
            bias = int(round(diff * self.near_avoid_kp * 0.5))
            lim = self.near_avoid_max_offset // 2
            bias = max(-lim, min(lim, bias))
            new_pos = clamp_servo(self.servo_center + bias)

        if new_pos != pos:
            self._last_cruise_servo = float(new_pos)
        return new_pos

    def _escape_near_obstacle(self, side):
        """极近障碍短退脱离：向障碍同侧打舵短倒车，使车头向反侧摆离障碍并清空超声波历史窗。"""
        side_name = "右侧" if side == "right" else "左侧"
        # 阿克曼倒车几何：左侧有障碍 -> 左打舵倒车使车头向右远离左侧障碍；右侧严格镜像
        steer_dir = 1 if side == "right" else -1
        escape_pos = clamp_servo(self.servo_center + steer_dir * NEAR_ESCAPE_STEER_OFFSET)
        print(f"[近距脱困] {side_name}障碍过近，执行舵角={escape_pos} 短退脱离...")

        # 先刹停并切好脱困舵角
        self.run(escape_pos, 0.0, stopFlag=True)

        t0 = self.clock()
        last_t = t0
        backed_m = 0.0
        max_back_s = max(0.8, NEAR_ESCAPE_BACK_S * 2.2) if self._ever_moved else NEAR_ESCAPE_BACK_S
        while True:
            now = self.clock()
            dt = max(0.0, now - last_t)
            last_t = now
            _, vel = self.run(escape_pos, -abs(self.default_duty))
            backed_m += abs(vel) * dt
            elapsed = now - t0
            if self._ever_moved and backed_m >= NEAR_ESCAPE_BACK_M:
                break
            if elapsed >= max_back_s:
                break
            if self.loop_dt > 0:
                self.sleep(self.loop_dt)

        # 脱困后将舵机预置到远离障碍侧并停稳，随后清空超声波历史缓冲
        away_pos = clamp_servo(self.servo_center - steer_dir * min(140, self.near_avoid_max_offset))
        self.run(away_pos, 0.0, stopFlag=True)
        self._last_cruise_servo = float(away_pos)
        self._reset_ultrasonic_filter(self.right_ultra)
        self._reset_ultrasonic_filter(self.left_ultra)

    def _check_near_obstacle(self, sensor, side_name, distance, now, near_since,
                             side=None, escape_counts=None):
        """极近障碍保护（先尝试短退脱离，超限才硬停）与超声波连续超时告警。

        返回 (更新后的 near_since, 是否执行了脱困动作 escaped)。
        """
        consec_to = getattr(sensor, "consecutive_timeouts", 0)
        if consec_to >= TIMEOUT_WARN_COUNT and consec_to % TIMEOUT_WARN_COUNT == 0:
            print(f"[警告] {side_name}超声波连续 {consec_to} 次无回波超时，请检查传感器接线或安装角度")

        # 极近障碍硬保护：盲区（<= ultrasonic_min_valid）内的真实回波不再被当作噪声丢掉。
        # 超时读数（last_timed_out）已被驱动映射为最大量程，此处只认有效回波。
        near_obstacle = (not getattr(sensor, "last_timed_out", False)
                         and 0.0 < distance <= self.safety_stop_cm)
        if near_obstacle:
            if near_since is None:
                return now, False
            if (now - near_since) >= (max(self.debounce_window_s, 0.05) - 1e-6):
                if (side is not None and escape_counts is not None
                        and self.max_near_escape_attempts > 0
                        and escape_counts.get(side, 0) < self.max_near_escape_attempts):
                    escape_counts[side] = escape_counts.get(side, 0) + 1
                    print(
                        f"[近距保护] {side_name}超声波检测到极近障碍 {distance:.1f} cm"
                        f"（阈值 {self.safety_stop_cm:.1f} cm），"
                        f"第 {escape_counts[side]}/{self.max_near_escape_attempts} 次短退脱离"
                    )
                    self._escape_near_obstacle(side)
                    return None, True
                self.run(self.servo_center, 0.0, stopFlag=True)
                raise SafetyStopError(
                    f"{side_name}超声波检测到极近障碍 {distance:.1f} cm"
                    f"（硬停阈值 {self.safety_stop_cm:.1f} cm），已停车"
                )
            return near_since, False
        return None, False

    def _select_cruise_servo(self, raw_position, lks_ts, side_is_right, state, now, lks_stale_warned,
                             right_state=None, left_state=None):
        """巡航视觉有效性校验与转向防偏保护。"""
        lks_stale = (self.lks_stale_timeout_s > 0.0 and lks_ts > 0.0
                     and (now - lks_ts) > self.lks_stale_timeout_s)
        if lks_stale:
            if not lks_stale_warned:
                print(
                    f"[警告] LKS 视觉舵角超过 {self.lks_stale_timeout_s:.1f} s 未更新，"
                    f"巡航回正为中位 {self.servo_center}"
                )
                lks_stale_warned = True
            self._reset_cruise_servo_filter()
            return self.servo_center, lks_stale_warned

        if self.cruise_guard:
            raw_pos = int(raw_position)
            if raw_pos < LKS_DUAL_MIN or raw_pos > LKS_DUAL_MAX:
                guarded = self.servo_center
            else:
                aligned = clamp_servo(self.servo_center + (raw_pos - self.lks_center))
                guarded = self._apply_gap_guard(
                    aligned,
                    side_is_right=side_is_right,
                    state=state,
                    right_state=right_state,
                    left_state=left_state,
                )
            position = self._smooth_cruise_servo(
                guarded,
                side_is_right=side_is_right,
                state=state,
                right_state=right_state,
                left_state=left_state,
            )
        else:
            position = raw_position
        return position, False

    def _select_curve_servo(self, curve_pos, curve_valid, ext_ts, side_is_right, now):
        """终点弯道转向控制：弯道行扫描视觉为主 + 禁止大幅外偏 + 丢线同侧定曲率前馈兜底。"""
        turn_sign = 1 if side_is_right else -1  # 右侧泊车向右弯(+)，左侧泊车向左弯(-)
        ext_fresh = (
            ext_ts > 0.0
            and (self.lks_stale_timeout_s <= 0.0 or (now - ext_ts) <= LKS_EXT_STALE_TIMEOUT_S)
        )
        if ext_fresh and int(curve_valid) >= 1:
            aligned_offset = float(int(curve_pos) - int(self.lks_center))
            if turn_sign > 0:
                clamped_offset = max(-float(self.curve_outer_allow_offset),
                                     min(float(self.curve_max_offset), aligned_offset))
            else:
                clamped_offset = max(-float(self.curve_max_offset),
                                     min(float(self.curve_outer_allow_offset), aligned_offset))
            target = float(self.servo_center) + clamped_offset
            source = "vision"
        else:
            target = float(self.servo_center + turn_sign * self.curve_ff_offset)
            source = "feedforward"

        prev = float(self._last_cruise_servo)
        ema_pos = self.curve_servo_alpha * target + (1.0 - self.curve_servo_alpha) * prev
        if self.curve_max_step > 0:
            delta = ema_pos - prev
            if delta > self.curve_max_step:
                ema_pos = prev + self.curve_max_step
            elif delta < -self.curve_max_step:
                ema_pos = prev - self.curve_max_step
        smoothed = clamp_servo(round(ema_pos))
        self._last_cruise_servo = float(smoothed)
        return smoothed, source

    def _slot_filter_thresholds(self, slot_type=None):
        """按目标车位类型返回 (最小空档时长s, 最小空档长度cm)，过滤障碍物间过渡夹缝。"""
        if slot_type == "side":
            return (
                max(self.min_gap_duration_s, self.side_min_gap_duration_s),
                max(self.min_slot_length_cm, self.side_min_slot_length_cm),
            )
        return (
            max(self.min_gap_duration_s, self.vertical_min_gap_duration_s),
            max(self.min_slot_length_cm, self.vertical_min_slot_length_cm),
        )

    @staticmethod
    def _pick_confirmed_slot(right_res, left_res):
        """双侧同帧同时确认车位时的确定性仲裁：优先更早进入空档、其次有效障碍更近的一侧。"""
        if right_res is not None and left_res is None:
            return right_res
        if left_res is not None and right_res is None:
            return left_res
        if right_res is None and left_res is None:
            return None

        r_start = right_res["gap_start_ts"] if right_res.get("gap_start_ts") is not None else float("inf")
        l_start = left_res["gap_start_ts"] if left_res.get("gap_start_ts") is not None else float("inf")
        if abs(r_start - l_start) > 1e-6:
            chosen = right_res if r_start < l_start else left_res
        else:
            r_dist = min(right_res["first_obs_dist"], right_res["second_obs_dist"])
            l_dist = min(left_res["first_obs_dist"], left_res["second_obs_dist"])
            chosen = right_res if r_dist <= l_dist else left_res
        chosen_name = "右侧" if chosen["side"] == "right" else "左侧"
        print(f"[双侧探测] 左右同帧同时满足车位条件，按确定性优先级选定{chosen_name} ({chosen['side']})")
        return chosen

    def checkParking(self, target_side=None, start_time=None, skip_warmup=False, stop_on_confirm=True,
                     min_gap_duration_s=None, min_slot_length_cm=None,
                     max_gap_duration_s=None, max_slot_length_cm=None,
                     max_search_distance=None, max_search_time=None,
                     target_label=None):
        """三段式车位探测：默认左右双超声波并行自动判侧；第2车位可由首车位结果锁定同侧寻位。"""
        locked_side = self._resolve_side(target_side) if target_side is not None else None
        if locked_side is None:
            mode_label = target_label or "左右双侧自动车位探测"
            sensor_desc = "左右双侧超声波"
        else:
            locked_name = "右侧" if locked_side == "right" else "左侧"
            mode_label = target_label or f"{locked_name}同侧自动车位探测"
            sensor_desc = f"{locked_name}超声波（同侧锁定，双侧防撞）"

        eff_min_gap_s = (
            self.min_gap_duration_s if min_gap_duration_s is None
            else max(0.0, float(min_gap_duration_s))
        )
        eff_min_len_cm = (
            self.min_slot_length_cm if min_slot_length_cm is None
            else max(0.0, float(min_slot_length_cm))
        )
        eff_max_gap_s = (
            self.max_gap_duration_s if max_gap_duration_s is None
            else max(0.0, float(max_gap_duration_s))
        )
        eff_max_len_cm = (
            self.max_slot_length_cm if max_slot_length_cm is None
            else max(0.0, float(max_slot_length_cm))
        )
        eff_max_search_dist = (
            self.max_search_distance if max_search_distance is None
            else max(0.0, float(max_search_distance))
        )
        eff_max_search_time = (
            self.max_search_time if max_search_time is None
            else max(0.0, float(max_search_time))
        )

        if start_time is None:
            start_time = self.clock()

        right_tracker = _SideSlotTracker("right", "右侧", self.right_ultra)
        left_tracker = _SideSlotTracker("left", "左侧", self.left_ultra)
        warmup_counter = self.warmup_count if skip_warmup else 0
        if not skip_warmup:
            self._reset_cruise_servo_filter()
        lks_stale_warned = False
        escape_counts = {"right": 0, "left": 0}

        vel_list = []
        cruise_start = None
        last_tick = None
        active_search_elapsed = 0.0
        traveled_search_m = 0.0
        confirmed_slot = None

        print(
            f"开始巡航探测车位（{sensor_desc}，模式: {mode_label}，"
            f"门槛: 长度>={eff_min_len_cm:.1f}cm / 时长>={eff_min_gap_s:.2f}s，"
            f"上限: {eff_max_len_cm:.1f}cm / {eff_max_gap_s:.2f}s，"
            f"防出界: {eff_max_search_dist:.1f}m / {eff_max_search_time:.1f}s）..."
        )

        while True:
            now = self.clock()
            raw_position, lks_ts = self.read_lks_servo()
            right_dist, left_dist = self._read_ultrasonics()

            # 预热期间保持静止并同时填满左右滤波窗口，避免传感器未就绪时盲走
            if warmup_counter < self.warmup_count:
                warmup_counter += 1
                print(
                    f"[预热过滤] {warmup_counter}/{self.warmup_count}  "
                    f"R={right_dist:.2f} cm  L={left_dist:.2f} cm"
                )
                self.run(self.servo_center, 0.0)
                self._sleep_loop_remainder()
                continue

            if cruise_start is None:
                cruise_start = now
                last_tick = now
                active_search_elapsed = max(0.0, now - start_time)

            right_tracker.near_since, r_escaped = self._check_near_obstacle(
                self.right_ultra, "右侧", right_dist, now, right_tracker.near_since,
                side="right", escape_counts=escape_counts,
            )
            if r_escaped:
                left_tracker.near_since = None
                last_tick = self.clock()
                continue
            left_tracker.near_since, l_escaped = self._check_near_obstacle(
                self.left_ultra, "左侧", left_dist, now, left_tracker.near_since,
                side="left", escape_counts=escape_counts,
            )
            if l_escaped:
                right_tracker.near_since = None
                last_tick = self.clock()
                continue

            dt = max(0.0, now - last_tick)
            last_tick = now
            active_search_elapsed += dt

            if locked_side is None:
                position, lks_stale_warned = self._select_cruise_servo(
                    raw_position,
                    lks_ts,
                    side_is_right=None,
                    state="DUAL_SEARCH",
                    now=now,
                    lks_stale_warned=lks_stale_warned,
                    right_state=right_tracker.state,
                    left_state=left_tracker.state,
                )
            else:
                active_tracker = right_tracker if locked_side == "right" else left_tracker
                position, lks_stale_warned = self._select_cruise_servo(
                    raw_position,
                    lks_ts,
                    side_is_right=(locked_side == "right"),
                    state=active_tracker.state,
                    now=now,
                    lks_stale_warned=lks_stale_warned,
                )

            position = self._apply_side_repulsion(position, right_dist, left_dist)

            _, at_velocity = self.run(position, self.default_duty)
            vel_list.append(abs(at_velocity))
            traveled_search_m += abs(at_velocity) * dt
            ave_velocity = sum(vel_list) / len(vel_list) if vel_list else 0.0
            right_to = bool(getattr(self.right_ultra, "last_timed_out", False))
            left_to = bool(getattr(self.left_ultra, "last_timed_out", False))

            if locked_side is None:
                print(
                    f"[双侧探测] R({right_tracker.state})={right_dist:.2f}cm "
                    f"L({left_tracker.state})={left_dist:.2f}cm "
                    f"vel={at_velocity:.3f} m/s raw={raw_position} servo={position}"
                )
                right_res = right_tracker.update(
                    right_dist, at_velocity, now,
                    self._is_valid_obstacle, self.ultrasonic_threshold,
                    self.debounce_window_s, self.min_gap_duration_s,
                    eff_min_gap_s, eff_min_len_cm, eff_max_gap_s, eff_max_len_cm,
                    is_timed_out=right_to,
                )
                left_res = left_tracker.update(
                    left_dist, at_velocity, now,
                    self._is_valid_obstacle, self.ultrasonic_threshold,
                    self.debounce_window_s, self.min_gap_duration_s,
                    eff_min_gap_s, eff_min_len_cm, eff_max_gap_s, eff_max_len_cm,
                    is_timed_out=left_to,
                )
                confirmed_slot = self._pick_confirmed_slot(right_res, left_res)
            else:
                active_tracker = right_tracker if locked_side == "right" else left_tracker
                active_dist = right_dist if locked_side == "right" else left_dist
                active_to = right_to if locked_side == "right" else left_to
                print(
                    f"[{active_tracker.side_name}同侧] state={active_tracker.state} "
                    f"R={right_dist:.2f}cm L={left_dist:.2f}cm "
                    f"vel={at_velocity:.3f} m/s raw={raw_position} servo={position}"
                )
                confirmed_slot = active_tracker.update(
                    active_dist, at_velocity, now,
                    self._is_valid_obstacle, self.ultrasonic_threshold,
                    self.debounce_window_s, self.min_gap_duration_s,
                    eff_min_gap_s, eff_min_len_cm, eff_max_gap_s, eff_max_len_cm,
                    is_timed_out=active_to,
                )

            if confirmed_slot is not None:
                break

            if eff_max_search_time > 0.0 and active_search_elapsed > eff_max_search_time:
                self.run(self.servo_center, 0.0, stopFlag=True)
                raise ParkingTimeoutError(f"巡航寻找车位超过最大时长 {eff_max_search_time:.1f} s")

            if eff_max_search_dist > 0.0 and ave_velocity > 0.0 and traveled_search_m > eff_max_search_dist:
                self.run(self.servo_center, 0.0, stopFlag=True)
                raise ParkingTimeoutError(f"巡航行驶里程超过 {eff_max_search_dist:.1f} m，未找到完整车位")

            self._sleep_loop_remainder()

        if stop_on_confirm:
            self.run(self.servo_center, 0.0, stopFlag=True)

        return confirmed_slot

    def classify_slot_type(self, slot_info):
        """根据实测车位长度（或开环空档时长）判定车位类型为 'vertical' 或 'side'。"""
        ave_vel = float(slot_info.get("ave_velocity", 0.0))
        length_cm = float(slot_info.get("parking_length_cm", 0.0))
        gap_duration = float(slot_info.get("gap_duration", 0.0))
        if ave_vel > 0.05 and length_cm > 0.0:
            return "side" if length_cm >= self.length_threshold_cm else "vertical"
        return "side" if gap_duration >= self.gap_time_threshold_s else "vertical"

    @staticmethod
    def _reset_ultrasonic_filter(sensor):
        """清除超声波历史滤波缓冲，避免泊车前几步停读后的陈旧读数污染末步居中判断。"""
        mf = getattr(sensor, "_median_filter", None)
        if mf is not None and hasattr(mf, "buffer") and hasattr(mf.buffer, "clear"):
            mf.buffer.clear()
        lpf = getattr(sensor, "_adaptive_lpf", None)
        if lpf is not None and hasattr(lpf, "estimate"):
            lpf.estimate = None

    @staticmethod
    def _is_median_window_ready(sensor):
        """判断真实超声波中值窗口是否已填满，防止清空缓存后首帧毛刺直接透传。"""
        mf = getattr(sensor, "_median_filter", None)
        if mf is None or not hasattr(mf, "buffer") or not hasattr(mf, "window_size"):
            return True
        return len(mf.buffer) >= int(mf.window_size)

    def _compute_center_align_servo(self, base_position):
        """垂直末步回正倒车时按左右超声波差值计算小幅居中舵角，返回 (舵角, 右距, 左距, 是否生效)。"""
        right_dist, left_dist = self._read_ultrasonics()
        if not (self._is_median_window_ready(self.right_ultra)
                and self._is_median_window_ready(self.left_ultra)):
            # 中值滤波窗尚在预热填充，先保持直行不打偏舵防首帧尖峰甩尾
            return clamp_servo(base_position), right_dist, left_dist, False
        right_valid = (
            not getattr(self.right_ultra, "last_timed_out", False)
            and 0.0 < right_dist <= self.center_align_max_cm
        )
        left_valid = (
            not getattr(self.left_ultra, "last_timed_out", False)
            and 0.0 < left_dist <= self.center_align_max_cm
        )
        if not (right_valid and left_valid):
            return clamp_servo(base_position), right_dist, left_dist, False
        if self.center_align_sum_max_cm > 0.0 and (right_dist + left_dist) > self.center_align_sum_max_cm:
            # 双侧之和超出车位净空物理上限，说明至少一侧打偏到箱角/空隙，保持直行防止反甩车头出线
            return clamp_servo(base_position), right_dist, left_dist, False

        diff_cm = right_dist - left_dist
        if abs(diff_cm) <= self.center_align_deadband_cm:
            return clamp_servo(base_position), right_dist, left_dist, True

        # 倒车时车尾向转向方向偏移：right > left 表示右侧空隙更大，微向右打舵 (+offset) 把车尾带向居中
        eff_err = diff_cm - math.copysign(self.center_align_deadband_cm, diff_cm)
        raw_offset = int(round(self.center_align_kp * eff_err))
        clamped_offset = max(-self.center_align_max_offset, min(self.center_align_max_offset, raw_offset))
        return clamp_servo(int(base_position) + clamped_offset), right_dist, left_dist, True

    def runModel(self, position=None, duty=None, **kwargs):
        """轨迹控制基本模块：按目标位移 (distance)、转角积分 (alpha) 或时间 (time) 执行单步动作。"""
        if "distance" not in kwargs and "alpha" not in kwargs and "time" not in kwargs:
            raise ValueError("runModel 必须提供 'distance'、'alpha' 或 'time' 终止条件，防止死循环")

        if position is None:
            position = self.servo_center
        if duty is None:
            duty = self.default_duty
        position = clamp_servo(position)
        use_center_align = bool(kwargs.get("center_align", False) and self.center_align_enabled)

        align_suffix = ", center_align=True" if use_center_align else ""
        print(f"\n---------- step {self.step} (pos={position}, duty={duty:.3f}{align_suffix}) ----------")
        self.run(position, duty=0.0, stopFlag=True)

        if use_center_align:
            self._reset_ultrasonic_filter(self.right_ultra)
            self._reset_ultrasonic_filter(self.left_ultra)

        start_time = self.clock()
        last_time = start_time
        active_elapsed = 0.0
        phase_elapsed = 0.0
        total_distance = 0.0
        total_alpha = 0.0
        stuck_since = None
        recovery_attempts = 0
        current_pos = position
        steer_center_arg = kwargs.get("steer_center")
        eff_steer_center = self.servo_center if steer_center_arg is None else clamp_servo(steer_center_arg)
        self._active_steer_center = eff_steer_center
        steering_angle = math.radians((position - float(eff_steer_center)) / 35.0)
        max_time = kwargs.get("max_time")

        while True:
            current_time = self.clock()
            delta_time = max(0.0, current_time - last_time)
            active_elapsed += delta_time
            phase_elapsed += delta_time
            fb = self.read_feedback()
            instant_velocity = fb["linear_vel"]
            if instant_velocity < -0.02:
                self._has_negative_vel = True

            # 方向感知进度积分：忽略与目标方向相反的残余滑行或碰撞回弹（同时兼容无符号速度反馈）
            if duty > 1e-4:
                eff_progress_v = instant_velocity if instant_velocity > 0.0 else 0.0
            elif duty < -1e-4:
                if instant_velocity < 0.0:
                    eff_progress_v = -instant_velocity
                elif self._has_negative_vel:
                    eff_progress_v = 0.0
                else:
                    eff_progress_v = instant_velocity
            else:
                eff_progress_v = abs(instant_velocity)

            total_distance += eff_progress_v * delta_time
            if abs(steering_angle) > 0.001:
                angular_velocity = eff_progress_v * math.tan(steering_angle) / (WHEEL_BASE / 100.0)
                total_alpha += abs(angular_velocity * delta_time)

            if "distance" in kwargs:
                if total_distance >= kwargs["distance"]:
                    print(
                        f"达到目标位移: {kwargs['distance']:.2f}m "
                        f"(累计={total_distance:.2f}m, 耗时={active_elapsed:.2f}s, 速度={instant_velocity:.3f} m/s)"
                    )
                    break
            elif "alpha" in kwargs:
                if total_alpha >= math.radians(kwargs["alpha"]):
                    print(
                        f"达到目标转角: {kwargs['alpha']:.1f}° "
                        f"(位移={total_distance:.2f}m, 耗时={active_elapsed:.2f}s, 实测速度={instant_velocity:.3f} m/s)"
                    )
                    break
            elif "time" in kwargs:
                if active_elapsed >= kwargs["time"]:
                    print(
                        f"达到目标时间: {kwargs['time']}s "
                        f"(有效耗时={active_elapsed:.2f}s, 累计位移={total_distance:.2f}m, "
                        f"编码器速度={instant_velocity:.3f} m/s, 累计积分转角={math.degrees(total_alpha):.1f}°)"
                    )
                    break

            if ("distance" in kwargs or "alpha" in kwargs) and max_time is not None and max_time > 0:
                if active_elapsed >= float(max_time):
                    print(
                        f"[闭环兜底超时] 达到保护上限 {float(max_time):.2f}s "
                        f"(累计位移={total_distance:.2f}m, 累计转角={math.degrees(total_alpha):.1f}°)"
                    )
                    break

            # 卡死检测：只在"确实测到过车速"且非库内末步(防紧邻蓝线与纸箱时反冲撞箱压线)时启用
            if (self._ever_moved and (not use_center_align) and abs(duty) > 1e-4
                    and phase_elapsed >= self.stuck_grace_s):
                if abs(instant_velocity) < self.stuck_speed_eps:
                    if stuck_since is None:
                        stuck_since = current_time
                    elif (current_time - stuck_since) >= self.stuck_hold_s:
                        recovery_attempts += 1
                        if recovery_attempts > self.max_recovery_attempts:
                            self.run(self.servo_center, 0.0, stopFlag=True)
                            raise ParkingStuckError(
                                f"第 {self.step} 步连续 {self.max_recovery_attempts} 次脱困失败，已停车"
                            )
                        print(
                            f"[脱困] 车速持续低于 {self.stuck_speed_eps:.3f} m/s，"
                            f"第 {recovery_attempts}/{self.max_recovery_attempts} 次反向脉冲"
                        )
                        rec_res = self.recover_from_stuck(position, duty)
                        if isinstance(rec_res, (tuple, list)) and len(rec_res) >= 2:
                            backed_dist, backed_alpha = float(rec_res[0]), float(rec_res[1])
                            total_distance = max(0.0, total_distance - backed_dist)
                            total_alpha = max(0.0, total_alpha - backed_alpha)
                        # 回扣卡死停滞与反向脉冲耗时，避免单次脱困后立即撞上 max_time 提前截断转角
                        active_elapsed = max(0.0, active_elapsed - self.stuck_hold_s - self.recovery_pulse_s)
                        phase_elapsed = 0.0
                        stuck_since = None
                        last_time = self.clock()
                        continue
                else:
                    stuck_since = None

            if use_center_align:
                current_pos, r_dist, l_dist, align_active = self._compute_center_align_servo(position)
                print(
                    f"[超声居中] R={r_dist:.1f}cm L={l_dist:.1f}cm "
                    f"diff={r_dist - l_dist:+.1f}cm active={align_active} servo={current_pos}"
                )
            else:
                current_pos = position

            self.run(current_pos, duty)
            last_time = current_time
            if use_center_align:
                self._sleep_loop_remainder()
            elif self.loop_dt > 0:
                self.sleep(self.loop_dt)

        # 步尾立即切零速而不额外阻塞/回中，减少步间死停，由下一步首或 parking() 结尾统一等待与回正
        self.run(current_pos, 0.0, stopFlag=False)
        self.step += 1

    def recover_from_stuck(self, position, duty):
        """反向短脉冲脱困：保持当前舵角停稳后反向推一下，再停稳重试原动作，并返回 (回退位移m, 回退转角rad)。"""
        self.run(position, 0.0, stopFlag=True)
        eff_center = getattr(self, "_active_steer_center", self.servo_center)
        steering_angle = math.radians((position - float(eff_center)) / 35.0)
        backed_dist = 0.0
        backed_alpha = 0.0
        t_prev = self.clock()
        deadline = t_prev + self.recovery_pulse_s
        while True:
            t_now = self.clock()
            if t_now >= deadline:
                break
            dt = max(0.0, t_now - t_prev)
            t_prev = t_now
            _, rev_vel = self.run(position, -duty)
            step_d = abs(rev_vel) * dt
            backed_dist += step_d
            if abs(steering_angle) > 0.001:
                backed_alpha += abs(step_d * math.tan(steering_angle) / (WHEEL_BASE / 100.0))
            if self.loop_dt > 0:
                self.sleep(self.loop_dt)
            else:
                break
        self.run(position, 0.0, stopFlag=True)
        return backed_dist, backed_alpha

    def _execute_steps(self, direction, step_key="steps", header_label="执行泊车", end_label="停车"):
        """执行指定泊车或驶出序列：存在有效速度反馈且启用闭环时走 distance/alpha 闭环，否则自动降级为 time 开环。"""
        cfg = PARKING_CONFIG.get(direction)
        if cfg is None:
            print(f"未知泊车方式: {direction}，已停车")
            self.run(self.servo_center, 0.0, stopFlag=True)
            return

        use_closed_loop = bool(self.closed_loop and self._ever_moved)
        mode_label = "里程+转角闭环" if use_closed_loop else "定时开环"
        steps = resolve_parking_steps(
            direction,
            base_duty=self.default_duty,
            servo_center=self.servo_center,
            step_key=step_key,
            left_steer_trim=self.left_steer_trim,
            right_steer_trim=self.right_steer_trim,
            symmetric_steer_clamp=self.symmetric_steer_clamp,
            vertical_final_distance=self.vertical_final_distance,
        )
        title = cfg.get("exit_name", cfg["name"]) if step_key == "exit_steps" else cfg["name"]
        print(f">>> {header_label}: {title} ({direction}) [{mode_label}]")
        print(
            f"    轨迹: {format_parking_plan(direction, base_duty=self.default_duty, servo_center=self.servo_center, closed_loop=use_closed_loop, step_key=step_key, end_label=end_label, left_steer_trim=self.left_steer_trim, right_steer_trim=self.right_steer_trim, symmetric_steer_clamp=self.symmetric_steer_clamp, vertical_final_distance=self.vertical_final_distance)}"
        )
        for step in steps:
            pos = step["pos"]
            duty = step["duty"]
            dur = step["time"]
            desc = step["desc"]
            step_center_align = bool(step.get("center_align", False) and self.center_align_enabled)
            extra_kw = {}
            if step_center_align:
                extra_kw["center_align"] = True
            if "steer_center" in step and step["steer_center"] is not None:
                extra_kw["steer_center"] = step["steer_center"]
            align_note = " [超声自动居中]" if step_center_align else ""
            if use_closed_loop and "distance" in step:
                max_t = max(CLOSED_LOOP_TIMEOUT_MIN_S, dur * CLOSED_LOOP_TIMEOUT_SCALE)
                print(
                    f"    -> 执行动作: {desc}{align_note} | 舵机={pos}, 占空比={duty:.3f}, "
                    f"目标位移={step['distance']:.2f}m (兜底{max_t:.1f}s)"
                )
                self.runModel(position=pos, duty=duty, distance=step["distance"], max_time=max_t, **extra_kw)
            elif use_closed_loop and "alpha" in step:
                max_t = max(CLOSED_LOOP_TIMEOUT_MIN_S, dur * CLOSED_LOOP_TIMEOUT_SCALE)
                print(
                    f"    -> 执行动作: {desc}{align_note} | 舵机={pos}, 占空比={duty:.3f}, "
                    f"目标转角={step['alpha']:.1f}° (兜底{max_t:.1f}s)"
                )
                self.runModel(position=pos, duty=duty, alpha=step["alpha"], max_time=max_t, **extra_kw)
            else:
                print(f"    -> 执行动作: {desc}{align_note} | 舵机={pos}, 占空比={duty:.3f}, 时长={dur}s")
                self.runModel(position=pos, duty=duty, time=dur, **extra_kw)

        self.run(self.servo_center, 0.0, stopFlag=True)

    def _hold_parked_settle(self):
        """入位后显式零速心跳停稳保持，确保裁判清晰确认四轮停在车位内且不触发底盘看门狗。"""
        if self.parked_settle_s <= 0.0:
            return
        print(f"[入位停稳] 保持四轮静止 {self.parked_settle_s:.2f}s 供裁判确认...")
        deadline = self.clock() + self.parked_settle_s
        step_s = START_GATE_HOLD_INTERVAL_S
        while True:
            self.hold_still()
            rem = deadline - self.clock()
            if rem <= 1e-6:
                break
            self.sleep(min(step_s, rem))

    def parking(self, direction):
        """执行泊车序列：存在有效速度反馈且启用闭环时走 distance/alpha 闭环，入位后显式停稳。"""
        self._execute_steps(direction, step_key="steps", header_label="执行泊车", end_label="停车")
        self._hold_parked_settle()

    def exit_parking(self, direction):
        """执行泊出序列：驶出当前车位并回正停稳，清空超声波历史滤波窗后准备切回巡航。"""
        self._execute_steps(direction, step_key="exit_steps", header_label="驶出车位", end_label="驶出完成")
        self._reset_ultrasonic_filter(self.right_ultra)
        self._reset_ultrasonic_filter(self.left_ultra)

    def cruise_along_track(self, duration_s, distance_m=None, side=None):
        """泊出后沿赛道 LKS 视觉巡航继续行驶，带侧向避让护栏、近距脱困及定距/定时双终止条件。"""
        norm_side = self._resolve_side(side) if side is not None else None
        side_is_right = None if norm_side is None else (norm_side == "right")
        label = ("右侧" if side_is_right else "左侧") if norm_side is not None else "双侧"
        duration_s = max(0.0, float(duration_s))
        target_distance_m = None if distance_m is None else max(0.0, float(distance_m))

        start_time = self.clock()
        last_time = start_time
        active_elapsed = 0.0
        traveled_m = 0.0
        frames = 0
        right_near_since = None
        left_near_since = None
        escape_counts = {"right": 0, "left": 0}
        lks_stale_warned = False
        self._reset_cruise_servo_filter()
        eff_straight_hold = min(self.post_exit_straight_s, duration_s * 0.4) if duration_s > 0.0 else 0.0

        dist_desc = f", 目标位移={target_distance_m:.2f}m" if (target_distance_m is not None and target_distance_m > 0.0) else ""
        print(f">>> 沿赛道继续行驶（{label}泊出续行，侧向避让护栏，目标时长={duration_s:.2f}s{dist_desc}）...")

        while True:
            now = self.clock()
            raw_position, lks_ts = self.read_lks_servo()
            right_dist, left_dist = self._read_ultrasonics()

            right_near_since, r_escaped = self._check_near_obstacle(
                self.right_ultra, "右侧", right_dist, now, right_near_since,
                side="right", escape_counts=escape_counts,
            )
            if r_escaped:
                left_near_since = None
                last_time = self.clock()
                continue
            left_near_since, l_escaped = self._check_near_obstacle(
                self.left_ultra, "左侧", left_dist, now, left_near_since,
                side="left", escape_counts=escape_counts,
            )
            if l_escaped:
                right_near_since = None
                last_time = self.clock()
                continue

            dt = max(0.0, now - last_time)
            last_time = now
            active_elapsed += dt

            if self.cruise_guard and eff_straight_hold > 0.0 and active_elapsed < (eff_straight_hold - 1e-6):
                # 刚驶出车位前短暂直行稳态，让双侧车道线先重新进入摄像头视野再切入温和巡线
                position = self.servo_center
                self._last_cruise_servo = float(self.servo_center)
            else:
                position, lks_stale_warned = self._select_cruise_servo(
                    raw_position, lks_ts, side_is_right, "CRUISE_TRACK", now, lks_stale_warned
                )

            position = self._apply_side_repulsion(position, right_dist, left_dist)

            _, at_velocity = self.run(position, self.default_duty)
            frames += 1
            traveled_m += abs(at_velocity) * dt

            print(
                f"[{label}巡航] t={active_elapsed:.2f}/{duration_s:.2f}s "
                f"R={right_dist:.2f}cm L={left_dist:.2f}cm vel={at_velocity:.3f} m/s "
                f"traveled={traveled_m:.2f}m raw={raw_position} servo={position}"
            )

            if duration_s <= 0.0 and (target_distance_m is None or target_distance_m <= 0.0):
                break
            if (target_distance_m is not None and target_distance_m > 0.0
                    and self._ever_moved and traveled_m >= target_distance_m):
                break
            if duration_s > 0.0 and active_elapsed >= (duration_s - 1e-6):
                break

            self._sleep_loop_remainder()

        return {
            "duration": active_elapsed,
            "distance_m": traveled_m,
            "frames": frames,
        }

    def cruise_finish_and_curve(self, side, second_slot_type=None):
        """第2车位泊出终段控制：逼近并越过终点白色实线，再沿车位同侧弯道行驶 50cm 后停车。"""
        norm_side = self._resolve_side(side)
        side_is_right = (norm_side == "right")
        label = "右侧" if side_is_right else "左侧"
        curve_dir_label = "右弯" if side_is_right else "左弯"

        # 若显式关闭弯道段（distance=0 且 time=0），退化为纯直道续行以兼容旧配置
        if self.post_finish_curve_distance_m <= 0.0 and self.post_finish_curve_time_s <= 0.0:
            info = self.cruise_along_track(duration_s=self.final_cruise_time_s, side=norm_side)
            info.update({
                "finish_trigger_reason": "disabled_curve",
                "approach_distance_m": info["distance_m"],
                "cross_distance_m": 0.0,
                "curve_distance_m": 0.0,
                "curve_frames": 0,
            })
            return info

        if self.finish_approach_max_m is not None:
            approach_max_m = self.finish_approach_max_m
        elif second_slot_type == "side":
            approach_max_m = self.finish_approach_max_m_side
        else:
            approach_max_m = self.finish_approach_max_m_vertical
        approach_max_s = max(0.0, float(self.final_cruise_time_s))

        self._reset_cruise_servo_filter()
        escape_counts = {"right": 0, "left": 0}
        lks_stale_warned = False
        total_frames = 0
        total_elapsed = 0.0

        # -------- 阶段 A：沿直道逼近终点白色实线（视觉优先 + 编码器/时间兜底） --------
        print(
            f">>> 终段冲线[{label}泊车/{curve_dir_label}] 阶段A: 逼近终止线 "
            f"(视觉底沿阈值={self.finish_trigger_y_ratio:.2f}, 兜底上限={approach_max_m:.2f}m/{approach_max_s:.2f}s)..."
        )
        last_time = self.clock()
        approach_elapsed = 0.0
        approach_dist = 0.0
        right_near_since = None
        left_near_since = None
        eff_straight_hold = min(self.post_exit_straight_s, approach_max_s * 0.4) if approach_max_s > 0.0 else 0.0

        bottom_hit_count = 0
        seen_hit_count = 0
        ever_seen_finish = False
        lost_after_seen_count = 0
        finish_trigger_reason = "time_fallback"

        while True:
            now = self.clock()
            raw_position, lks_ts = self.read_lks_servo()
            _, _, finish_y, finish_det, ext_ts = self.read_lks_ext()
            right_dist, left_dist = self._read_ultrasonics()

            right_near_since, r_escaped = self._check_near_obstacle(
                self.right_ultra, "右侧", right_dist, now, right_near_since,
                side="right", escape_counts=escape_counts,
            )
            if r_escaped:
                left_near_since = None
                last_time = self.clock()
                continue
            left_near_since, l_escaped = self._check_near_obstacle(
                self.left_ultra, "左侧", left_dist, now, left_near_since,
                side="left", escape_counts=escape_counts,
            )
            if l_escaped:
                right_near_since = None
                last_time = self.clock()
                continue

            dt = max(0.0, now - last_time)
            last_time = now
            approach_elapsed += dt
            total_elapsed += dt

            if self.cruise_guard and eff_straight_hold > 0.0 and approach_elapsed < (eff_straight_hold - 1e-6):
                position = self.servo_center
                self._last_cruise_servo = float(self.servo_center)
            else:
                position, lks_stale_warned = self._select_cruise_servo(
                    raw_position, lks_ts, side_is_right, "CRUISE_TRACK", now, lks_stale_warned
                )
            position = self._apply_side_repulsion(position, right_dist, left_dist)

            _, at_velocity = self.run(position, self.default_duty)
            total_frames += 1
            approach_dist += abs(at_velocity) * dt

            ext_fresh = (ext_ts > 0.0 and (now - ext_ts) <= LKS_EXT_STALE_TIMEOUT_S)
            if ext_fresh and finish_det == 1:
                lost_after_seen_count = 0
                if finish_y >= FINISH_SEEN_MIN_Y_RATIO:
                    seen_hit_count += 1
                    if seen_hit_count >= self.finish_confirm_frames:
                        ever_seen_finish = True
                if finish_y >= self.finish_trigger_y_ratio:
                    bottom_hit_count += 1
                else:
                    bottom_hit_count = 0
            else:
                bottom_hit_count = 0
                if ever_seen_finish:
                    lost_after_seen_count += 1

            print(
                f"[终段逼近] t={approach_elapsed:.2f}s dist={approach_dist:.2f}m "
                f"fin={finish_det}(y={finish_y:.2f}) vel={at_velocity:.3f} m/s servo={position}"
            )

            if bottom_hit_count >= self.finish_confirm_frames:
                finish_trigger_reason = "vision_bottom"
                print(f"[终止线确认] 视觉检测到终止线抵达底沿 (y={finish_y:.2f})，开始越线进入{curve_dir_label}")
                break
            if ever_seen_finish and lost_after_seen_count >= 2:
                finish_trigger_reason = "vision_passed"
                print(f"[终止线确认] 终止线已移出画面底沿，开始越线进入{curve_dir_label}")
                break
            if approach_max_m > 0.0 and self._ever_moved and approach_dist >= approach_max_m:
                finish_trigger_reason = "distance_fallback"
                print(f"[终段兜底] 已直行 {approach_dist:.2f}m 达逼近上限，切换过线入弯")
                break
            if approach_max_s > 0.0 and approach_elapsed >= (approach_max_s - 1e-6):
                finish_trigger_reason = "time_fallback"
                print(f"[终段兜底] 已直行 {approach_elapsed:.2f}s 达逼近时长上限，切换过线入弯")
                break

            self._sleep_loop_remainder()

        # -------- 阶段 B：仅视觉触发时短直行越过白色终止线远边（兜底触发已直行足距，直接入弯防冲外道） --------
        cross_dist = 0.0
        cross_elapsed = 0.0
        need_cross_offset = finish_trigger_reason in ("vision_bottom", "vision_passed")
        if need_cross_offset and (self.finish_cross_offset_m > 0.0 or self.finish_cross_time_s > 0.0):
            print(
                f">>> 终段冲线[{label}] 阶段B: 越过终止线远边 "
                f"(目标={self.finish_cross_offset_m:.2f}m / 兜底={self.finish_cross_time_s:.2f}s)..."
            )
            last_time = self.clock()
            right_near_since = None
            left_near_since = None
            cross_max_s = (
                max(1.5, self.finish_cross_time_s * 2.5)
                if self._ever_moved and self.finish_cross_offset_m > 0.0
                else self.finish_cross_time_s
            )
            while True:
                now = self.clock()
                raw_position, lks_ts = self.read_lks_servo()
                right_dist, left_dist = self._read_ultrasonics()

                right_near_since, r_escaped = self._check_near_obstacle(
                    self.right_ultra, "右侧", right_dist, now, right_near_since,
                    side="right", escape_counts=escape_counts,
                )
                if r_escaped:
                    left_near_since = None
                    last_time = self.clock()
                    continue
                left_near_since, l_escaped = self._check_near_obstacle(
                    self.left_ultra, "左侧", left_dist, now, left_near_since,
                    side="left", escape_counts=escape_counts,
                )
                if l_escaped:
                    right_near_since = None
                    last_time = self.clock()
                    continue

                dt = max(0.0, now - last_time)
                last_time = now
                cross_elapsed += dt
                total_elapsed += dt

                position, lks_stale_warned = self._select_cruise_servo(
                    raw_position, lks_ts, side_is_right, "CRUISE_TRACK", now, lks_stale_warned
                )
                position = self._apply_side_repulsion(position, right_dist, left_dist)

                _, at_velocity = self.run(position, self.default_duty)
                total_frames += 1
                cross_dist += max(0.0, at_velocity) * dt

                if self._ever_moved and self.finish_cross_offset_m > 0.0 and cross_dist >= self.finish_cross_offset_m:
                    print(f"[越线完成] 过线偏置位移={cross_dist:.2f}m (耗时={cross_elapsed:.2f}s)")
                    break
                if cross_max_s > 0.0 and cross_elapsed >= (cross_max_s - 1e-6):
                    print(f"[越线完成] 过线偏置耗时={cross_elapsed:.2f}s (位移={cross_dist:.2f}m)")
                    break
                self._sleep_loop_remainder()

        # -------- 阶段 C：沿车位同侧弯道行驶 50cm 后停车 --------
        print(
            f">>> 终段冲线[{label}] 阶段C: 沿{curve_dir_label}行驶 "
            f"(目标={self.post_finish_curve_distance_m:.2f}m / 兜底={self.post_finish_curve_time_s:.2f}s)..."
        )
        last_time = self.clock()
        curve_elapsed = 0.0
        curve_dist = 0.0
        curve_frames = 0
        curve_stalled = False
        curve_stall_since = None
        right_near_since = None
        left_near_since = None
        curve_max_s = (
            max(2.6, self.post_finish_curve_time_s * 1.5)
            if self._ever_moved and self.post_finish_curve_distance_m > 0.0
            else self.post_finish_curve_time_s
        )

        while True:
            now = self.clock()
            curve_pos, curve_valid, _, _, ext_ts = self.read_lks_ext()
            right_dist, left_dist = self._read_ultrasonics()

            right_near_since, r_escaped = self._check_near_obstacle(
                self.right_ultra, "右侧", right_dist, now, right_near_since,
                side="right", escape_counts=escape_counts,
            )
            if r_escaped:
                left_near_since = None
                curve_stall_since = None
                last_time = self.clock()
                continue
            left_near_since, l_escaped = self._check_near_obstacle(
                self.left_ultra, "左侧", left_dist, now, left_near_since,
                side="left", escape_counts=escape_counts,
            )
            if l_escaped:
                right_near_since = None
                curve_stall_since = None
                last_time = self.clock()
                continue

            dt = max(0.0, now - last_time)
            last_time = now
            curve_elapsed += dt
            total_elapsed += dt

            position, curve_src = self._select_curve_servo(
                curve_pos, curve_valid, ext_ts, side_is_right, now
            )
            position = self._apply_side_repulsion(position, right_dist, left_dist)
            steer_mag = abs(int(position) - int(self.servo_center))
            curve_duty = self.default_duty + (
                self.curve_duty_offset if steer_mag >= CURVE_BOOST_STEER_OFFSET else 0.0
            )
            _, at_velocity = self.run(position, curve_duty)
            total_frames += 1
            curve_frames += 1
            curve_dist += max(0.0, at_velocity) * dt

            print(
                f"[终点{curve_dir_label}] t={curve_elapsed:.2f}s dist={curve_dist:.2f}/{self.post_finish_curve_distance_m:.2f}m "
                f"src={curve_src} raw_curv={curve_pos}(v={curve_valid}) vel={at_velocity:.3f} m/s "
                f"duty={curve_duty:.3f} servo={position}"
            )

            if (self._ever_moved and self.post_finish_curve_distance_m > 0.0
                    and curve_dist >= self.post_finish_curve_distance_m):
                print(
                    f"[终点弯道完成] 沿{curve_dir_label}行驶 {curve_dist:.2f}m "
                    f"(目标 {self.post_finish_curve_distance_m:.2f}m, 耗时={curve_elapsed:.2f}s)，准备停车"
                )
                break
            if self._ever_moved and curve_elapsed >= CURVE_STALL_GRACE_S:
                if abs(at_velocity) < self.stuck_speed_eps:
                    if curve_stall_since is None:
                        curve_stall_since = now
                    elif (now - curve_stall_since) >= CURVE_STALL_HOLD_S:
                        curve_stalled = True
                        print(
                            f"[终点弯道堵转保护] 车速持续低于 {self.stuck_speed_eps:.3f} m/s "
                            f"达 {CURVE_STALL_HOLD_S:.2f}s (已行 {curve_dist:.2f}m)，立即断电停车防烧电机"
                        )
                        self.run(self.servo_center, 0.0, stopFlag=True)
                        break
                else:
                    curve_stall_since = None
            if curve_max_s > 0.0 and curve_elapsed >= (curve_max_s - 1e-6):
                print(
                    f"[终点弯道完成] 沿{curve_dir_label}行驶耗时 {curve_elapsed:.2f}s "
                    f"(累计={curve_dist:.2f}m)，准备停车"
                )
                break
            self._sleep_loop_remainder()

        return {
            "duration": total_elapsed,
            "distance_m": approach_dist + cross_dist + curve_dist,
            "frames": total_frames,
            "finish_trigger_reason": finish_trigger_reason,
            "approach_distance_m": approach_dist,
            "cross_distance_m": cross_dist,
            "curve_distance_m": curve_dist,
            "curve_frames": curve_frames,
            "curve_stalled": curve_stalled,
        }

    def verify_mission_completion(self, progress):
        """严格校验垂直与水平两次泊车、两次驶出及两次沿赛道续行是否全部完成。"""
        if not isinstance(progress, dict):
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(f"任务进度结构无效: {progress}")

        slot_records = progress.get("slots", [])
        completed_types = progress.get("completed_types", [])
        remaining_types = progress.get("remaining_types", [])
        detected_side = progress.get("detected_side")
        type_status = progress.get("type_status", {})

        if len(slot_records) != 2:
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(
                f"任务未完成两次泊车，仅记录 {len(slot_records)} 次"
            )
        if set(completed_types) != set(PARKING_TYPES) or len(completed_types) != len(PARKING_TYPES):
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(
                f"任务未覆盖全部泊车类型，已完成: {completed_types}"
            )
        if len(remaining_types) != 0:
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(
                f"任务仍有未完成泊车类型: {remaining_types}"
            )
        if slot_records[0].get("slot_type") == slot_records[1].get("slot_type"):
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(
                f"两次泊车类型重复: {slot_records[0].get('slot_type')}"
            )
        if detected_side not in ("right", "left"):
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(f"自动识别的侧别无效: {detected_side}")

        for slot_type in PARKING_TYPES:
            ts = type_status.get(slot_type, {})
            expected_mode = build_mode_key(detected_side, slot_type)
            if not (
                ts.get("detected")
                and ts.get("side") == detected_side
                and ts.get("mode") == expected_mode
                and ts.get("parked_in")
                and ts.get("exited")
                and ts.get("resumed_cruise")
            ):
                self.run(self.servo_center, 0.0, stopFlag=True)
                raise ParkingMissionIncompleteError(
                    f"车位类型 {slot_type} 状态未完整闭环: {ts}"
                )

        for rec in slot_records:
            rec_side = rec.get("side")
            rec_type = rec.get("slot_type")
            rec_mode = rec.get("mode")
            if rec_side != detected_side or rec_type not in PARKING_TYPES:
                self.run(self.servo_center, 0.0, stopFlag=True)
                raise ParkingMissionIncompleteError(
                    f"第 {rec.get('index')} 个车位侧别/类型记录异常: {rec}"
                )
            expected_mode = build_mode_key(rec_side, rec_type)
            cruise_frames = rec.get("cruise_info", {}).get("frames", 0)
            if (
                rec_mode != expected_mode
                or not rec.get("parked_in")
                or not rec.get("exited")
                or not rec.get("resumed_cruise")
                or cruise_frames <= 0
            ):
                self.run(self.servo_center, 0.0, stopFlag=True)
                raise ParkingMissionIncompleteError(
                    f"第 {rec.get('index')} 个车位 ({rec_mode}) 流程未完整结束: {rec}"
                )

    def _run_slot_cycle(self, slot_index, side, mode, slot_type, detected_type,
                        slot_info, park_state, exit_state, cruise_state, cruise_duration_s,
                        cruise_distance_m=None, is_final_slot=False):
        """执行单个车位的泊入、自动驶出与沿赛道续行闭环，实时更新任务进度并返回车位记录。"""
        status = self.mission_progress["type_status"][slot_type]
        status["detected"] = True
        status["side"] = side
        status["mode"] = mode

        self._set_mission_state(park_state)
        self.parking(mode)
        status["parked_in"] = True

        self._set_mission_state(exit_state)
        self.exit_parking(mode)
        status["exited"] = True

        self._set_mission_state(cruise_state)
        if is_final_slot:
            cruise_info = self.cruise_finish_and_curve(side=side, second_slot_type=slot_type)
        else:
            cruise_info = self.cruise_along_track(
                duration_s=cruise_duration_s,
                distance_m=cruise_distance_m,
                side=side,
            )
        resumed_cruise = cruise_info["frames"] > 0
        status["resumed_cruise"] = resumed_cruise

        record = {
            "index": slot_index,
            "side": side,
            "mode": mode,
            "slot_type": slot_type,
            "detected_type": detected_type,
            "slot_info": slot_info,
            "cruise_info": cruise_info,
            "parked_in": True,
            "exited": True,
            "resumed_cruise": resumed_cruise,
        }
        self.mission_progress["slots"].append(record)
        self.mission_progress["completed_types"].append(slot_type)
        if slot_type in self.mission_progress["remaining_types"]:
            self.mission_progress["remaining_types"].remove(slot_type)
        print(
            f"[任务进度] 第{slot_index}车位 ({mode}) 泊入+驶出+续行已完成 | "
            f"已完成={self.mission_progress['completed_types']} | "
            f"待完成={self.mission_progress['remaining_types']}"
        )
        return record

    def execute_dual_parking(self):
        """全自动双车位连续泊车任务：双侧自动判侧，结合赛道先验防误判，同侧完成垂直与水平各一次并越线弯道停车。"""
        self.mission_history = []
        self.mission_progress = self._init_mission_progress()

        # 阶段 1：左右双侧同时自动探测第 1 个车位（完全基于传感器结果自动判侧，无人工选侧）
        self._set_mission_state("SEARCH_FIRST_SLOT")
        min_gap_1, min_len_1 = self._slot_filter_thresholds(None)
        slot1_info = self.checkParking(
            target_side=None,
            start_time=self.clock(),
            skip_warmup=False,
            min_gap_duration_s=min_gap_1,
            min_slot_length_cm=min_len_1,
            target_label="第1车位双侧自动探测",
        )

        # 阶段 2：自动判定第 1 个车位侧别与类型，并锁定同侧剩余未完成的另一种车位类型
        self._set_mission_state("RESOLVE_FIRST_SLOT")
        detected_side = slot1_info.get("side")
        if detected_side not in ("right", "left"):
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(f"第1车位未能确定有效侧别: {slot1_info}")

        side_name = "右侧" if detected_side == "right" else "左侧"
        detected_type_1 = self.classify_slot_type(slot1_info)
        first_type = detected_type_1
        prior_type = SIDE_FIRST_TYPE_PRIOR.get(detected_side) if self.use_track_order_prior else None
        if prior_type is not None and first_type != prior_type:
            print(
                f"[赛道先验保护] 自动识别为{side_name}车位，实测长度={slot1_info['parking_length_cm']:.1f} cm "
                f"初判为 {first_type}，按官方赛道布局(左先水平/右先垂直)校正第1车位为 {prior_type}"
            )
            first_type = prior_type
        second_type = "side" if first_type == "vertical" else "vertical"
        first_mode = build_mode_key(detected_side, first_type)
        second_mode = build_mode_key(detected_side, second_type)

        self.mission_progress["detected_side"] = detected_side
        self.mission_progress["detected_sides"].append(detected_side)
        self.mission_progress["type_status"][first_type].update({
            "detected": True,
            "side": detected_side,
            "mode": first_mode,
        })
        print(
            f"[自动判侧+第1车位确认] 目标侧别={side_name}({detected_side}), "
            f"实测长度={slot1_info['parking_length_cm']:.1f} cm, "
            f"空档耗时={slot1_info['gap_duration']:.2f} s, 平均速度={slot1_info['ave_velocity']:.3f} m/s | "
            f"识别类型={first_type}(初判={detected_type_1}) | 第1模式={PARKING_CONFIG[first_mode]['name']} ({first_mode}) | "
            f"同侧锁定第2模式={PARKING_CONFIG[second_mode]['name']} ({second_mode})"
        )

        # 阶段 3~5：第 1 车位泊入 -> 自动驶出 -> 短距过渡续行（防跳过 27cm 垂直头箱）
        self._run_slot_cycle(
            slot_index=1,
            side=detected_side,
            mode=first_mode,
            slot_type=first_type,
            detected_type=detected_type_1,
            slot_info=slot1_info,
            park_state="PARK_IN_FIRST_SLOT",
            exit_state="EXIT_FIRST_SLOT",
            cruise_state="CRUISE_AFTER_FIRST_SLOT",
            cruise_duration_s=self.inter_slot_cruise_s,
            cruise_distance_m=self.inter_slot_cruise_distance_m,
            is_final_slot=False,
        )

        if not self.mission_progress["remaining_types"]:
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError("第1车位完成后待完成类型列表异常为空")
        target_type_2 = self.mission_progress["remaining_types"][0]
        second_mode = build_mode_key(detected_side, target_type_2)

        # 阶段 6：沿赛道继续行驶并在已识别的同侧探测第 2 个车位（免原地预热，收紧防出界上限）
        self._set_mission_state("SEARCH_SECOND_SLOT")
        min_gap_2, min_len_2 = self._slot_filter_thresholds(target_type_2)
        slot2_max_dist = (
            min(self.max_search_distance, self.second_slot_max_search_distance)
            if self.second_slot_max_search_distance > 0.0
            else self.max_search_distance
        )
        slot2_max_time = (
            min(self.max_search_time, self.second_slot_max_search_time)
            if self.second_slot_max_search_time > 0.0
            else self.max_search_time
        )
        slot2_info = self.checkParking(
            target_side=detected_side,
            start_time=self.clock(),
            skip_warmup=True,
            min_gap_duration_s=min_gap_2,
            min_slot_length_cm=min_len_2,
            max_search_distance=slot2_max_dist,
            max_search_time=slot2_max_time,
            target_label=f"第2车位同侧({side_name})自动探测[{PARKING_CONFIG[second_mode]['name']}]",
        )

        # 阶段 7：确认第 2 个车位并按互补类型锁定执行另一种泊车
        self._set_mission_state("RESOLVE_SECOND_SLOT")
        slot2_side = slot2_info.get("side")
        if slot2_side != detected_side:
            self.run(self.servo_center, 0.0, stopFlag=True)
            raise ParkingMissionIncompleteError(
                f"第2车位侧别异常: 期望同侧 {detected_side}，实际 {slot2_side}"
            )
        detected_type_2 = self.classify_slot_type(slot2_info)
        self.mission_progress["detected_sides"].append(slot2_side)
        self.mission_progress["type_status"][target_type_2].update({
            "detected": True,
            "side": slot2_side,
            "mode": second_mode,
        })
        if detected_type_2 != target_type_2:
            print(
                f"[{side_name}第2车位提示] 实测判定为 {detected_type_2}，"
                f"为确保垂直与水平各完成一次，按待完成类型执行 {PARKING_CONFIG[second_mode]['name']} ({second_mode})"
            )
        else:
            print(
                f"[{side_name}第2车位确认] 实测长度={slot2_info['parking_length_cm']:.1f} cm, "
                f"空档耗时={slot2_info['gap_duration']:.2f} s | "
                f"执行第2模式={PARKING_CONFIG[second_mode]['name']} ({second_mode})"
            )

        # 阶段 8~10：第 2 车位泊入 -> 自动驶出 -> 越过终点白色实线并沿弯道行驶 50cm
        self._run_slot_cycle(
            slot_index=2,
            side=slot2_side,
            mode=second_mode,
            slot_type=target_type_2,
            detected_type=detected_type_2,
            slot_info=slot2_info,
            park_state="PARK_IN_SECOND_SLOT",
            exit_state="EXIT_SECOND_SLOT",
            cruise_state="CRUISE_AFTER_SECOND_SLOT",
            cruise_duration_s=self.final_cruise_time_s,
            is_final_slot=True,
        )

        # 阶段 11：严格结束判定与最终安全停车
        self._set_mission_state("VERIFY_COMPLETION")
        self.verify_mission_completion(self.mission_progress)
        self.mission_progress["mission_completed"] = True
        self._set_mission_state("MISSION_COMPLETE")
        self.run(self.servo_center, 0.0, stopFlag=True)

        return {
            "side": detected_side,
            "detected_sides": list(self.mission_progress["detected_sides"]),
            "first_mode": first_mode,
            "second_mode": second_mode,
            "completed_types": list(self.mission_progress["completed_types"]),
            "remaining_types": list(self.mission_progress["remaining_types"]),
            "slots": list(self.mission_progress["slots"]),
            "mission_progress": self.mission_progress,
            "mission_history": list(self.mission_history),
            "completed": True,
        }


def parse_args(argv=None):
    clean_argv = ros1_chassis_ipc.strip_ros_args(argv)
    parser = argparse.ArgumentParser(description="APS 全自动双侧识别与双车位泊车决策主控")
    parser.add_argument("--comm", choices=["ros1", "shm"], default="ros1",
                        help="底盘通信后端：ros1（默认）或 shm（回退旧共享内存）")
    parser.add_argument("--node-name", default="aps_controller", help="ROS1 节点名称")
    parser.add_argument("--cmd-topic", default=ros1_chassis_ipc.DEFAULT_CMD_TOPIC,
                        help="ROS1 底盘控制发布话题")
    parser.add_argument("--feedback-topic", default="",
                        help="ROS1 底盘反馈订阅话题（默认按 --feedback-source 自动选择）")
    parser.add_argument("--feedback-source", choices=["feedback", "odom"], default="feedback",
                        help="ROS1 反馈消息源：feedback (/aps/chassis_feedback) 或 odom (/odom)")
    parser.add_argument("--ros-connect-wait", type=float, default=1.0,
                        help="ROS1 控制话题建连等待时长(s)")
    parser.add_argument("--length-threshold", type=float, default=PARKING_LENGTH_THRESHOLD,
                        help="垂直与水平车位判定的长度分界阈值(cm)")
    parser.add_argument("--gap-time-threshold", type=float, default=PARKING_GAP_TIME_THRESHOLD_S,
                        help="无速度反馈时垂直与水平车位判定的空档时长分界阈值(s)")
    parser.add_argument("--vertical-min-slot-length", type=float, default=VERTICAL_MIN_SLOT_LENGTH_CM,
                        help="垂直车位最小有效长度(cm)，过滤纸箱间窄缝")
    parser.add_argument("--vertical-min-gap-time", type=float, default=VERTICAL_MIN_GAP_DURATION_S,
                        help="无速度反馈时垂直车位空档最小时长(s)")
    parser.add_argument("--side-min-slot-length", type=float, default=SIDE_MIN_SLOT_LENGTH_CM,
                        help="水平/侧方车位最小有效长度(cm)，跳过垂直与水平区间过渡夹缝")
    parser.add_argument("--side-min-gap-time", type=float, default=SIDE_MIN_GAP_DURATION_S,
                        help="无速度反馈时水平/侧方车位空档最小时长(s)")
    parser.add_argument("--max-slot-length", type=float, default=MAX_SLOT_LENGTH_CM,
                        help="有效车位最大允许长度(cm)，超过则重置为开阔路段，0 表示禁用")
    parser.add_argument("--max-gap-time", type=float, default=MAX_GAP_DURATION_S,
                        help="无速度反馈时有效车位空档最大时长(s)，超过则重置为开阔路段，0 表示禁用")
    parser.add_argument("--inter-cruise-time", type=float, default=INTER_SLOT_CRUISE_TIME_S,
                        help="第1车位驶出后进入第2车位探测前的纯时间兜底上限(s)")
    parser.add_argument("--inter-cruise-distance", type=float, default=INTER_SLOT_CRUISE_DISTANCE_M,
                        help="第1车位驶出后进入第2车位探测前的短距目标位移(m)，防跳过 27cm 垂直头箱")
    parser.add_argument("--final-cruise-time", type=float, default=FINAL_CRUISE_TIME_S,
                        help="第2车位驶出后逼近终止线的纯时间兜底上限(s)")
    parser.add_argument("--no-track-order-prior", action="store_true",
                        help="关闭官方赛道顺序先验校验(默认开启：左侧先水平、右侧先垂直)")
    parser.add_argument("--near-avoid-cm", type=float, default=NEAR_AVOID_CM,
                        help="巡航侧向近距主动推离距离阈值(cm)，0 表示禁用")
    parser.add_argument("--max-near-escape", type=int, default=MAX_NEAR_ESCAPE_ATTEMPTS,
                        help="触发极近障碍硬停前最多尝试短退脱离次数(0 表示立即硬停)")
    parser.add_argument("--second-max-search-distance", type=float, default=SECOND_SLOT_MAX_SEARCH_DISTANCE_M,
                        help="第2车位巡航最大允许里程(m)，漏检时保底刹停防冲出赛道")
    parser.add_argument("--second-max-search-time", type=float, default=SECOND_SLOT_MAX_SEARCH_TIME_S,
                        help="第2车位巡航最大允许时长(s)")
    parser.add_argument("--finish-trigger-y", type=float, default=FINISH_TRIGGER_Y_RATIO,
                        help="终点横向白线视觉触发的画面底沿归一化 y 阈值(0.1~1.0)")
    parser.add_argument("--finish-cross-offset", type=float, default=FINISH_CROSS_OFFSET_M,
                        help="检测到终止线后继续直行越过白线远边的补偿位移(m)")
    parser.add_argument("--post-finish-curve-distance", type=float, default=POST_FINISH_CURVE_DISTANCE_M,
                        help="越过终止线后沿终点弯道行驶的目标弧长(m)，默认 0.50m (50cm)")
    parser.add_argument("--post-finish-curve-time", type=float, default=POST_FINISH_CURVE_TIME_S,
                        help="无速度反馈时终点弯道行驶 50cm 的时间兜底(s)")
    parser.add_argument("--finish-approach-max-m", type=float, default=None,
                        help="可选：统一覆盖第2车位泊出后逼近终止线的最大兜底距离(m)")
    parser.add_argument("--curve-ff-offset", type=int, default=CURVE_FEEDFORWARD_OFFSET,
                        help="终点弯道视觉丢线时向车位同侧施加的定曲率前馈舵偏量")
    parser.add_argument("--curve-duty-offset", type=float, default=CURVE_DUTY_OFFSET,
                        help="终点急弯大舵角(|偏量|>=250)时叠加的动力补偿占空比，防低电憋停")
    parser.add_argument("--duty", type=float, default=DEFAULT_DUTY, help="巡航/泊车基础占空比")
    parser.add_argument("--servo-center", type=int, default=DEFAULT_POSITION,
                        help="底盘机械直行舵机中位（默认 1540，实车标定后可统一覆盖）")
    parser.add_argument("--left-steer-trim", type=int, default=0,
                        help="左侧泊入/泊出独立舵机微调偏移（舵机单位）")
    parser.add_argument("--right-steer-trim", type=int, default=0,
                        help="右侧泊入/泊出独立舵机微调偏移（舵机单位）")
    parser.add_argument("--symmetric-steer-clamp", action="store_true",
                        help="当 servo_center!=1500 时按两侧最小余量对称限幅满舵，避免左右转弯半径不对称")
    parser.add_argument("--vertical-final-distance", type=float, default=None,
                        help="可选：覆盖垂直入库末步倒车深度(m)，用于实车微调防压后沿蓝色实线")
    parser.add_argument("--center-align-max-cm", type=float, default=CENTER_ALIGN_MAX_CM,
                        help="垂直末步超声居中单侧有效距离上限(cm，默认 38.0)")
    parser.add_argument("--center-align-sum-max-cm", type=float, default=CENTER_ALIGN_SUM_MAX_CM,
                        help="垂直末步超声居中左右距离之和上限(cm，默认 60.0)")
    parser.add_argument("--center-align-max-offset", type=int, default=CENTER_ALIGN_MAX_OFFSET,
                        help="垂直末步超声居中最大修正舵偏量（默认 70）")
    parser.add_argument("--vel-scale", type=float, default=1.0,
                        help="编码器线速度标定比例系数（1米直行实测校正）")
    parser.add_argument("--stop-wait", type=float, default=DEFAULT_STOP_WAIT_S,
                        help="每步起步前打舵与停稳等待时长(s)")
    parser.add_argument("--parked-settle-time", type=float, default=PARKED_SETTLE_WAIT_S,
                        help="泊车入位后保持四轮静止供裁判确认的停稳时长(s)")
    parser.add_argument("--feedback-stale-timeout", type=float, default=FEEDBACK_STALE_TIMEOUT_S,
                        help="底盘速度反馈过期清零阈值(s)，0 表示禁用")
    parser.add_argument("--ultra-crosstalk-delay", type=float, default=ULTRA_CROSSTALK_DELAY_S,
                        help="左右超声波触发隔离间隔(s)，防窄通道余波串扰，0 表示禁用")
    parser.add_argument("--median-window", type=int, default=DEFAULT_MEDIAN_WINDOW,
                        help="超声波驱动中值滤波窗口大小（默认 3）")
    parser.add_argument("--open-loop", action="store_true",
                        help="强制使用纯时间开环泊车（禁用里程/转角闭环）")
    parser.add_argument("--no-cruise-guard", action="store_true",
                        help="关闭巡航阶段防向车位侧猛打舵保护")
    parser.add_argument("--cruise-steer-gain", type=float, default=CRUISE_STEER_GAIN,
                        help="巡航视觉纠偏比例缩放系数(0.0~1.5)，调小可抑制巡线摆头")
    parser.add_argument("--cruise-deadband", type=int, default=CRUISE_SERVO_DEADBAND,
                        help="巡航舵机死区（舵机单位），滤除微小抖动来回打舵")
    parser.add_argument("--cruise-max-offset", type=int, default=CRUISE_MAX_OFFSET,
                        help="巡航单侧最大允许偏舵（舵机单位），0 表示不额外收窄")
    parser.add_argument("--cruise-servo-alpha", type=float, default=CRUISE_SERVO_ALPHA,
                        help="巡航舵机一阶低通平滑系数(0.05~1.0)，越小越平稳")
    parser.add_argument("--cruise-max-step", type=int, default=CRUISE_MAX_STEP,
                        help="巡航单控制周期(50ms)最大舵角步进，0 表示不限速")
    parser.add_argument("--post-exit-straight-time", type=float, default=POST_EXIT_STRAIGHT_HOLD_S,
                        help="泊出后切回巡航初期强制直行稳态时长(s)，待双线重新入框")
    parser.add_argument("--lks-center", type=int, default=DEFAULT_LKS_CENTER,
                        help="视觉端直行中位参考值（默认 1530 与 LKAS --center-trim 对齐，消除零点偏置）")
    parser.add_argument("--no-center-align", action="store_true",
                        help="关闭垂直入库末步（回正倒车入库）左右超声波自动居中微调")
    parser.add_argument("--no-start-gate", action="store_true",
                        help="跳过启动门控（仅供 roslaunch/无人值守调试；比赛请勿使用）")
    parser.add_argument("--threshold", type=float, default=ULTRASONIC_THRESHOLD, help="超声波障碍判定阈值(cm)")
    parser.add_argument("--min-valid", type=float, default=ULTRASONIC_MIN_VALID,
                        help="超声波有效障碍物下限(cm)，建议不高于 --safety-stop 以避免死带")
    parser.add_argument("--max-search-time", type=float, default=MAX_SEARCH_TIME_S, help="巡航找车位最大超时(s)")
    parser.add_argument("--max-search-distance", type=float, default=MAX_SEARCH_DISTANCE_M, help="巡航最大距离(m)")
    parser.add_argument("--debounce", type=float, default=DEBOUNCE_WINDOW_S,
                        help="状态机切换确认时间窗(s)，0 表示单帧即确认")
    parser.add_argument("--safety-stop", type=float, default=SAFETY_STOP_CM,
                        help="极近障碍硬停距离(cm)，巡航阶段生效")
    parser.add_argument("--min-gap-time", type=float, default=MIN_GAP_DURATION_S,
                        help="有效车位空档最小时长(s)")
    parser.add_argument("--min-slot-length", type=float, default=MIN_SLOT_LENGTH_CM,
                        help="有效车位最小长度(cm)，存在速度反馈时生效")
    return parser.parse_args(clean_argv)


def _default_gate_output(message):
    """启动门控输出：强制 flush，兼容 tee / roslaunch 管道。"""
    print(message, flush=True)


def _install_sigterm_handler():
    def _on_term(sig, frame):
        raise KeyboardInterrupt()

    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _on_term)


if __name__ == "__main__":
    raw_argv = list(sys.argv[1:])
    args = parse_args(raw_argv)
    _install_sigterm_handler()

    comm_mode = args.comm
    lks_channel = shm_ipc.create_lks_channel()
    lks_channel.init(reset=False)
    lks_ext_channel = shm_ipc.create_lks_ext_channel()
    lks_ext_channel.init(reset=False)

    if comm_mode == "ros1":
        ros1_chassis_ipc.ensure_ros_node(args.node_name)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "cmd_topic", ("--cmd-topic",), "~cmd_topic", str)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "feedback_topic", ("--feedback-topic",), "~feedback_topic", str
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "feedback_source", ("--feedback-source",), "~feedback_source", str
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "ros_connect_wait", ("--ros-connect-wait",), "~ros_connect_wait", float
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "duty", ("--duty",), "~duty", float)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "servo_center", ("--servo-center",), "~servo_center", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "left_steer_trim", ("--left-steer-trim",), "~left_steer_trim", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "right_steer_trim", ("--right-steer-trim",), "~right_steer_trim", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "symmetric_steer_clamp", ("--symmetric-steer-clamp",), "~symmetric_steer_clamp", bool
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "center_align_max_offset",
            ("--center-align-max-offset",), "~center_align_max_offset", int
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "vel_scale", ("--vel-scale",), "~vel_scale", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "stop_wait", ("--stop-wait",), "~stop_wait", float)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "parked_settle_time", ("--parked-settle-time",), "~parked_settle_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "feedback_stale_timeout",
            ("--feedback-stale-timeout",), "~feedback_stale_timeout", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "ultra_crosstalk_delay",
            ("--ultra-crosstalk-delay",), "~ultra_crosstalk_delay", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "median_window", ("--median-window",), "~median_window", int
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "open_loop", ("--open-loop",), "~open_loop", bool)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "inter_cruise_time", ("--inter-cruise-time",), "~inter_cruise_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "inter_cruise_distance", ("--inter-cruise-distance",), "~inter_cruise_distance", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "final_cruise_time", ("--final-cruise-time",), "~final_cruise_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "no_track_order_prior", ("--no-track-order-prior",), "~no_track_order_prior", bool
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "near_avoid_cm", ("--near-avoid-cm",), "~near_avoid_cm", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "max_near_escape", ("--max-near-escape",), "~max_near_escape", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "finish_trigger_y", ("--finish-trigger-y",), "~finish_trigger_y", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "finish_cross_offset", ("--finish-cross-offset",), "~finish_cross_offset", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "post_finish_curve_distance",
            ("--post-finish-curve-distance",), "~post_finish_curve_distance", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "post_finish_curve_time",
            ("--post-finish-curve-time",), "~post_finish_curve_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "curve_ff_offset", ("--curve-ff-offset",), "~curve_ff_offset", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "cruise_steer_gain", ("--cruise-steer-gain",), "~cruise_steer_gain", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "cruise_deadband", ("--cruise-deadband",), "~cruise_deadband", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "cruise_max_offset", ("--cruise-max-offset",), "~cruise_max_offset", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "cruise_servo_alpha", ("--cruise-servo-alpha",), "~cruise_servo_alpha", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "cruise_max_step", ("--cruise-max-step",), "~cruise_max_step", int
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "post_exit_straight_time", ("--post-exit-straight-time",), "~post_exit_straight_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "lks_center", ("--lks-center",), "~lks_center", int)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "no_start_gate", ("--no-start-gate",), "~no_start_gate", bool
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "threshold", ("--threshold",), "~threshold", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "min_valid", ("--min-valid",), "~min_valid", float)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "max_search_time", ("--max-search-time",), "~max_search_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "max_search_distance", ("--max-search-distance",), "~max_search_distance", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "second_max_search_distance",
            ("--second-max-search-distance",), "~second_max_search_distance", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "second_max_search_time",
            ("--second-max-search-time",), "~second_max_search_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "debounce", ("--debounce",), "~debounce", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "safety_stop", ("--safety-stop",), "~safety_stop", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "min_gap_time", ("--min-gap-time",), "~min_gap_time", float)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "min_slot_length", ("--min-slot-length",), "~min_slot_length", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "max_slot_length", ("--max-slot-length",), "~max_slot_length", float
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "max_gap_time", ("--max-gap-time",), "~max_gap_time", float)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "length_threshold", ("--length-threshold",), "~length_threshold", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "gap_time_threshold", ("--gap-time-threshold",), "~gap_time_threshold", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "vertical_min_slot_length",
            ("--vertical-min-slot-length",), "~vertical_min_slot_length", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "vertical_min_gap_time",
            ("--vertical-min-gap-time",), "~vertical_min_gap_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "side_min_slot_length", ("--side-min-slot-length",), "~side_min_slot_length", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "side_min_gap_time", ("--side-min-gap-time",), "~side_min_gap_time", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "vertical_final_distance",
            ("--vertical-final-distance",), "~vertical_final_distance", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "finish_approach_max_m", ("--finish-approach-max-m",), "~finish_approach_max_m", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "curve_duty_offset", ("--curve-duty-offset",), "~curve_duty_offset", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "center_align_max_cm", ("--center-align-max-cm",), "~center_align_max_cm", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "center_align_sum_max_cm",
            ("--center-align-sum-max-cm",), "~center_align_sum_max_cm", float
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "no_center_align", ("--no-center-align",), "~no_center_align", bool
        )
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "no_cruise_guard", ("--no-cruise-guard",), "~no_cruise_guard", bool
        )

        cmd_channel = ros1_chassis_ipc.create_ros_cmd_publisher(
            topic=args.cmd_topic,
            connect_wait_s=args.ros_connect_wait,
        )
        cmd_channel.init(reset=True)
        fb_topic = args.feedback_topic.strip() if args.feedback_topic else None
        feedback_channel = ros1_chassis_ipc.create_ros_feedback_subscriber(
            topic=fb_topic,
            source=args.feedback_source,
        )
        feedback_channel.init(reset=False)
        print(
            f"APS 底盘通信已就绪 [ROS1 模式] | pub={args.cmd_topic} | "
            f"sub=({args.feedback_source}:{feedback_channel.topic})"
        )
    else:
        cmd_channel = shm_ipc.create_cmd_channel()
        cmd_channel.init(reset=True)
        feedback_channel = shm_ipc.create_feedback_channel()
        feedback_channel.init(reset=False)
        print("APS 底盘通信已就绪 [SHM 模式]")

    right_ultra = Ultra.UltraObj(
        Ultra.RIGHT_TRIG_PIN, Ultra.RIGHT_ECHO_PIN, unit="cm", median_window=args.median_window
    )
    left_ultra = Ultra.UltraObj(
        Ultra.LEFT_TRIG_PIN, Ultra.LEFT_ECHO_PIN, unit="cm", median_window=args.median_window
    )

    controller = APSController(
        cmd_channel=cmd_channel,
        lks_channel=lks_channel,
        lks_ext_channel=lks_ext_channel,
        feedback_channel=feedback_channel,
        right_ultra=right_ultra,
        left_ultra=left_ultra,
        default_duty=args.duty,
        servo_center=args.servo_center,
        left_steer_trim=args.left_steer_trim,
        right_steer_trim=args.right_steer_trim,
        symmetric_steer_clamp=args.symmetric_steer_clamp,
        vertical_final_distance=args.vertical_final_distance,
        vel_scale=args.vel_scale,
        stop_wait_s=args.stop_wait,
        parked_settle_s=args.parked_settle_time,
        feedback_stale_timeout_s=args.feedback_stale_timeout,
        ultra_crosstalk_delay_s=args.ultra_crosstalk_delay,
        cruise_guard=not args.no_cruise_guard,
        closed_loop=not args.open_loop,
        ultrasonic_threshold=args.threshold,
        ultrasonic_min_valid=args.min_valid,
        debounce_window_s=args.debounce,
        safety_stop_cm=args.safety_stop,
        min_gap_duration_s=args.min_gap_time,
        min_slot_length_cm=args.min_slot_length,
        max_gap_duration_s=args.max_gap_time,
        max_slot_length_cm=args.max_slot_length,
        max_search_time=args.max_search_time,
        max_search_distance=args.max_search_distance,
        second_slot_max_search_distance=args.second_max_search_distance,
        second_slot_max_search_time=args.second_max_search_time,
        length_threshold_cm=args.length_threshold,
        gap_time_threshold_s=args.gap_time_threshold,
        vertical_min_slot_length_cm=args.vertical_min_slot_length,
        vertical_min_gap_duration_s=args.vertical_min_gap_time,
        side_min_slot_length_cm=args.side_min_slot_length,
        side_min_gap_duration_s=args.side_min_gap_time,
        inter_slot_cruise_s=args.inter_cruise_time,
        inter_slot_cruise_distance_m=args.inter_cruise_distance,
        final_cruise_time_s=args.final_cruise_time,
        use_track_order_prior=not args.no_track_order_prior,
        near_avoid_enabled=(args.near_avoid_cm > 0.0),
        near_avoid_cm=args.near_avoid_cm,
        max_near_escape_attempts=args.max_near_escape,
        finish_trigger_y_ratio=args.finish_trigger_y,
        finish_cross_offset_m=args.finish_cross_offset,
        post_finish_curve_distance_m=args.post_finish_curve_distance,
        post_finish_curve_time_s=args.post_finish_curve_time,
        finish_approach_max_m=args.finish_approach_max_m,
        curve_ff_offset=args.curve_ff_offset,
        curve_duty_offset=args.curve_duty_offset,
        center_align_enabled=not args.no_center_align,
        center_align_max_cm=args.center_align_max_cm,
        center_align_sum_max_cm=args.center_align_sum_max_cm,
        center_align_max_offset=args.center_align_max_offset,
        cruise_steer_gain=args.cruise_steer_gain,
        cruise_servo_deadband=args.cruise_deadband,
        cruise_max_offset=args.cruise_max_offset,
        cruise_servo_alpha=args.cruise_servo_alpha,
        cruise_max_step=args.cruise_max_step,
        post_exit_straight_s=args.post_exit_straight_time,
        lks_center=args.lks_center,
    )

    parked_cleanly = False
    try:
        # 上电初期保持静止，直到视觉启动后立即进入全自动双侧车位探测
        controller.run(controller.servo_center, 0.0, stopFlag=False)
        controller.wait_for_vision_startup()

        start_confirmed = True
        if not args.no_start_gate:
            start_confirmed = controller.wait_for_start_command()
        if not start_confirmed:
            print("[启动控制] 未收到 go，双车位任务未启动；车辆保持停止")
        else:
            print("启动全自动双车位泊车任务（双侧自动判侧 + 不固定垂直/水平顺序）...")

            result = controller.execute_dual_parking()
            parked_cleanly = bool(result.get("completed"))
            print(
                f"双车位泊车任务全部完成 | 自动识别侧别={result['side']} | "
                f"顺序={result['first_mode']} -> {result['second_mode']} | "
                f"状态流转={' -> '.join(result['mission_history'])} | 已停车"
            )

    except ParkingTimeoutError as e:
        print(f"[安全退出] {e}")
    except SafetyStopError as e:
        print(f"[安全退出] {e}")
    except ParkingStuckError as e:
        print(f"[安全退出] {e}")
    except ParkingMissionIncompleteError as e:
        print(f"[安全退出] {e}")
    except KeyboardInterrupt:
        print("\n收到中断信号，正在停车退出...")
    finally:
        try:
            controller.run(controller.servo_center, 0.0, stopFlag=not parked_cleanly)
            if comm_mode == "ros1":
                for _ in range(2):
                    controller.run(controller.servo_center, 0.0, stopFlag=False)
                    time.sleep(0.05)
        except Exception:
            pass
        finally:
            if comm_mode == "ros1":
                for ch in (cmd_channel, feedback_channel):
                    if hasattr(ch, "close"):
                        try:
                            ch.close()
                        except Exception:
                            pass
                ros1_chassis_ipc.shutdown_ros_node("aps controller exit")
            if hasattr(Ultra, "GPIO") and hasattr(Ultra.GPIO, "cleanup"):
                try:
                    Ultra.GPIO.cleanup()
                except Exception:
                    pass
