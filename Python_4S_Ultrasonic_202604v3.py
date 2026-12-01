#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ------------------------------------------------------------------ #
# @file    : ultrasonic_driver_final.py
# @brief   : 超声波传感器驱动 - 自适应滤波 + 多单位支持 + 经典日志格式
# @author  : Gemini-AI-Collaborator
# @date    : 2026-04
# ------------------------------------------------------------------ #

import time
import collections
import statistics
import Jetson.GPIO as GPIO

# ================================================================== #
# 全局配置区
# ================================================================== #
# 调试开关：True 为运行采样并展示对比图表；False 为常规实时读取模式
ENABLE_VISUALIZATION = False  
# 可视化模式下的采样样本数
VISUALIZATION_SAMPLES = 100

# 硬件引脚定义 (BOARD 编码)
LEFT_TRIG_PIN = 11  
LEFT_ECHO_PIN = 13  
RIGHT_TRIG_PIN = 31
RIGHT_ECHO_PIN = 33

# GPIO 编码模式
GPIO_MODE = GPIO.BOARD

# 测量量程与超时配置
MAX_RANGE_CM = 400.0
ECHO_TIMEOUT_S = 0.03
DEFAULT_MEDIAN_WINDOW = 3


# ================================================================== #
# 核心滤波算法实现
# ================================================================== #

class MedianFilter:
    """滑动窗口中值滤波器：用于剔除尖峰噪点。"""
    def __init__(self, window_size: int = DEFAULT_MEDIAN_WINDOW):
        size = max(1, int(window_size))
        self.window_size = size
        self.buffer = collections.deque(maxlen=size)

    def update(self, value: float) -> float:
        self.buffer.append(value)
        return statistics.median(self.buffer)


class AdaptiveLowPassFilter:
    """自适应一阶低通滤波器：解决物理突变时的延迟与马刺问题。"""
    def __init__(self, alpha_min: float = 0.1, alpha_max: float = 1.0, threshold: float = 5.0):
        self.alpha_min = alpha_min
        self.alpha_max = alpha_max
        self.threshold = threshold
        self.estimate = None

    def update(self, value: float) -> float:
        if self.estimate is None:
            self.estimate = value
            return self.estimate

        diff = abs(value - self.estimate)
        if diff > self.threshold:
            current_alpha = self.alpha_max
        else:
            current_alpha = self.alpha_min + (self.alpha_max - self.alpha_min) * (diff / self.threshold)

        self.estimate = current_alpha * value + (1.0 - current_alpha) * self.estimate
        return self.estimate


# ================================================================== #
# 传感器驱动实现
# ================================================================== #

class UltraObj:
    """超声波传感器驱动类，支持 mm/cm/m 单位换算与自适应双重滤波。"""

    def __init__(self, trig_pin: int, echo_pin: int, mode: int = GPIO_MODE, unit: str = "mm",
                 max_range_cm: float = MAX_RANGE_CM, echo_timeout_s: float = ECHO_TIMEOUT_S,
                 median_window: int = DEFAULT_MEDIAN_WINDOW):
        self._mode = mode
        self._trig_pin = trig_pin
        self._echo_pin = echo_pin
        self.unit = unit.lower()
        self.max_range_cm = float(max_range_cm)
        self.echo_timeout_s = float(echo_timeout_s)
        self.median_window = max(1, int(median_window))

        # 内部记录原始数据与超时状态供外部诊断使用
        self.last_raw_distance = 0.0
        self.last_timed_out = False
        self.consecutive_timeouts = 0

        # 初始化中值滤波器
        self._median_filter = MedianFilter(window_size=self.median_window)

        # 根据单位自动设定突变阈值（约物理意义上的 5cm）
        if self.unit == "mm":
            adaptive_threshold = 50.0
        elif self.unit == "m":
            adaptive_threshold = 0.05
        else:  # cm
            adaptive_threshold = 5.0

        self._adaptive_lpf = AdaptiveLowPassFilter(
            alpha_min=0.1,
            alpha_max=1.0,
            threshold=adaptive_threshold
        )

        # 硬件 GPIO 配置（避免重复初始化警告，并确保 TRIG 初始拉低）
        if not hasattr(GPIO, "getmode") or GPIO.getmode() != self._mode:
            GPIO.setmode(self._mode)
        GPIO.setup(self._trig_pin, GPIO.OUT)
        GPIO.output(self._trig_pin, GPIO.LOW)
        GPIO.setup(self._echo_pin, GPIO.IN)

    def _convert_unit(self, distance_cm: float) -> float:
        """将厘米距离换算为当前配置单位。"""
        if self.unit == "mm":
            return distance_cm * 10.0
        if self.unit == "m":
            return distance_cm * 0.01
        return distance_cm

    def _measure_raw(self) -> float:
        """执行硬件脉冲测量并进行超时保护与单位换算。"""
        GPIO.output(self._trig_pin, GPIO.HIGH)
        time.sleep(0.0001)
        GPIO.output(self._trig_pin, GPIO.LOW)

        wait_high_deadline = time.monotonic() + self.echo_timeout_s
        while GPIO.input(self._echo_pin) == GPIO.LOW:
            if time.monotonic() > wait_high_deadline:
                # 无回波超时返回最大量程，防止返回 0 误触发近距障碍物
                self.last_timed_out = True
                self.consecutive_timeouts += 1
                return self._convert_unit(self.max_range_cm)
        t_start = time.monotonic()

        wait_low_deadline = t_start + self.echo_timeout_s
        while GPIO.input(self._echo_pin) == GPIO.HIGH:
            if time.monotonic() > wait_low_deadline:
                self.last_timed_out = True
                self.consecutive_timeouts += 1
                return self._convert_unit(self.max_range_cm)
        t_end = time.monotonic()

        self.last_timed_out = False
        self.consecutive_timeouts = 0
        distance_cm = max(0.0, min(self.max_range_cm, (t_end - t_start) * 34000.0 / 2.0))
        return self._convert_unit(distance_cm)

    def detection(self) -> float:
        """核心公开接口：获取滤波后的稳定距离数据。"""
        self.last_raw_distance = self._measure_raw()
        
        # 双重滤波串联
        median_res = self._median_filter.update(self.last_raw_distance)
        final_res = self._adaptive_lpf.update(median_res)
        
        return final_res


# ================================================================== #
# 工具函数与主程序
# ================================================================== #

def plot_comparison(samples):
    """可视化采样模式：还原了以前的日志打印格式。"""
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("Error: matplotlib not installed.")
        return

    # 实例化测试对象
    r_sensor = UltraObj(RIGHT_TRIG_PIN, RIGHT_ECHO_PIN, unit='cm')
    l_sensor = UltraObj(LEFT_TRIG_PIN, LEFT_ECHO_PIN, unit='cm')
    
    data = {"idx": [], "r_raw": [], "r_fil": [], "l_raw": [], "l_fil": []}

    print(f"Starting sample collection ({samples} times)...")
    for i in range(samples):
        # 获取滤波后的值
        f_r = r_sensor.detection()
        f_l = l_sensor.detection()
        
        # 获取原始值
        raw_r = r_sensor.last_raw_distance
        raw_l = l_sensor.last_raw_distance

        data["idx"].append(i)
        data["r_raw"].append(raw_r)
        data["r_fil"].append(f_r)
        data["l_raw"].append(raw_l)
        data["l_fil"].append(f_l)
        
        # --- 还原以前的日志格式 ---
        print(f"[{i+1}/{samples}] Right: {raw_r:.1f} -> {f_r:.1f} | Left: {raw_l:.1f} -> {f_l:.1f}")
        time.sleep(0.05)

    # 绘图逻辑
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    ax1.plot(data["idx"], data["r_raw"], 'r--', alpha=0.3, label='Raw')
    ax1.plot(data["idx"], data["r_fil"], 'r-', label='Filtered')
    ax1.set_title("Right Sensor (cm)"); ax1.legend(); ax1.grid(True)
    
    ax2.plot(data["idx"], data["l_raw"], 'b--', alpha=0.3, label='Raw')
    ax2.plot(data["idx"], data["l_fil"], 'b-', label='Filtered')
    ax2.set_title("Left Sensor (cm)"); ax2.legend(); ax2.grid(True)
    
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    try:
        if ENABLE_VISUALIZATION:
            plot_comparison(VISUALIZATION_SAMPLES)
        else:
            print("========================================")
            print(" Ultrasonic Driver Running (Ctrl+C to stop)")
            print(" Mode: Normal Continuous Reading")
            print("========================================")
            
            # 使用正确的参数顺序实例化：引脚, 引脚, 模式, 单位
            rUltra = UltraObj(RIGHT_TRIG_PIN, RIGHT_ECHO_PIN, mode=GPIO_MODE, unit='cm')
            lUltra = UltraObj(LEFT_TRIG_PIN, LEFT_ECHO_PIN, mode=GPIO_MODE, unit='cm')
            
            while True:
                dist_r = rUltra.detection()
                dist_l = lUltra.detection()
                if dist_l<=30:
                    print("发现障碍物")
                # 打印输出，支持动态单位显示
                print(f"Right: {dist_r:.2f} {rUltra.unit} \t Left: {dist_l:.2f} {lUltra.unit}")
                time.sleep(0.1)

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        GPIO.cleanup()
        print("GPIO Cleaned up.")
