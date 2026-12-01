#!/usr/bin/env python3
# coding: utf-8
#------------------------------------------------------------------------------------------------------#
#-----------------------------------------以下是RTRC4S蜂鸟底盘控制代码----------------------------------#
#---------------------------------------------更新日期：2026年5月--------------------------------------#
#------------------------------------------------------------------------------------------------------#
import argparse
import math
import os
import serial
import signal
import struct
import subprocess
import sys
import threading
import time

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_REAL_DIR = os.path.dirname(os.path.realpath(__file__))
for _p in (_THIS_DIR, _REAL_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import ros1_chassis_ipc
import shm_ipc

#全局退出标志
exit_flag = False

def signal_handler(sig, frame):
    global exit_flag
    print("\n正在退出程序...")
    exit_flag = True

#注册信号处理
signal.signal(signal.SIGINT, signal_handler)
if hasattr(signal, "SIGTERM"):
    signal.signal(signal.SIGTERM, signal_handler)

MMWR_PORT = "/dev/ttyTHS1"  #通讯串口名字
MMWR_BAUD_RATE = 115200    #通信速度
SCS_MODE_ACKERMAN = 0
SCS_MODE_4MATIC_DIFF = 1
SCS_MODE_4MATIC_SAME = 2
motor_data_pandn = b'\x00'
SCS_mode = ''
Headlight_off = b'\x00'
Headlight_on = b'\x01'
scs_mode = None

# 传动比
TRANS_RATIO = 6.287
# 轮胎半径-m
WHEEL_RADIUS = 0.033
# 占空比-安全限幅(浮点型)
MIN_DUTY = -0.2
MAX_DUTY = 0.2
# 电机-转速-安全限幅（整型）
MIN_RPM = 600
MAX_RPM = 2500
# 占空比控制/RPM控制
Duty_control = 0

# 编码器反馈换算配置（实车运行后请对照底盘打印核对并按需调整）
ENCODER_UNIT = "rpm"              # "rpm" 或 "rps"
ENCODER_APPLY_TRANS_RATIO = False # 若编码器在电机轴端请改为 True
ENCODER_USE_RPM_DIR = True        # 结合 RPM_dir(0正/1反) 为无符号 Encoder_rpm 添加正负号
TELEMETRY_PRINT_INTERVAL = 0.5    # 串口回帧表格打印间隔(s)，避免高频刷屏阻塞

TELEMETRY_FRAME_LEN = 55
FRAME_HEADER_BYTE = 0xFF
FRAME_ENDER_BYTE = 0xFE

#---------------------------------------------电机类-----------------------------------------------------#
class Motor:
    def __init__(self):
        self.motor = 0 if Duty_control == 0 else 0.0  # 安全初始值：启动时保持静止
        self.desired_rpm = 0.0           # 期望转速（由共享内存占空比转换得到）
        self.actual_rpm = 0.0             # 实际转速（来自串口反馈）
        self.last_error = 0.0              # 上一次误差，用于微分
        self.kp = 0.00008                   # 比例系数（需根据实际调试）
        self.kd = 0.00025                   # 微分系数
        self.ki = 0.001                     # 积分系数
        self.integral = 0.0
        self.integral_limit = 0.1           # 积分限幅，防止积分饱和
        self.lock = threading.Lock()        # 保护共享变量的锁
        self.timeout = 2.0                  # 指令心跳超时时间（秒）
        # 初始化为已超时状态，收到首条有效心跳指令前保持停车
        self.last_update_time = time.monotonic() - self.timeout - 1.0
        self.filtered_rpm = 0.0
        self.alpha = 0.2          # 滤波系数（0~1，越小越平滑）

    @staticmethod
    def _vel2duty(vel):
        rpm = vel * 60 * TRANS_RATIO / (2 * math.pi * WHEEL_RADIUS)   #线速度转换为电机转速
        duty = (abs(rpm) - 100) * 0.11 / 1200 + 0.01 if rpm > 0 else -((abs(rpm) - 100) * 0.11 / 1200 + 0.01)  #电机转速转化为电机占空比
        return duty   #返回电机值

    def update_actual_rpm(self, rpm):
        with self.lock:
            # 一阶低通滤波
            self.filtered_rpm = self.alpha * rpm + (1 - self.alpha) * self.filtered_rpm
            self.actual_rpm = self.filtered_rpm

    def writeDuty(self, duty):
        with self.lock:
            self.motor = float(duty)   #直接设置电机占空比
            self.last_update_time = time.monotonic()  #更新时间戳

    def writeRPM(self, rpm):
        with self.lock:
            self.motor = int(rpm)  #直接设置转速
            self.last_update_time = time.monotonic() #更新时间戳

    def writeVelocity(self, velocity):
        with self.lock:
            self.motor = Motor._vel2duty(velocity)  # 通过线速度设置电机，先转换为占空比再设置
            self.last_update_time = time.monotonic()   #更新时间戳

    def is_timed_out(self, now=None):
        current = time.monotonic() if now is None else now
        with self.lock:
            return (current - self.last_update_time) > self.timeout

    def check_timeout(self, now=None):
        current = time.monotonic() if now is None else now
        with self.lock:
            if (current - self.last_update_time) > self.timeout:
                self.motor = 0 if Duty_control == 0 else 0.0
                self.desired_rpm = 0.0
                return True
            return False

    def get_tx_motor(self, now=None):
        current = time.monotonic() if now is None else now
        with self.lock:
            if (current - self.last_update_time) > self.timeout:
                return 0 if Duty_control == 0 else 0.0
            return self.motor

    @staticmethod
    def _rpm2duty(rpm):
        if rpm == 0:
            return 0.0
        abs_rpm = abs(rpm)
        # 地面实测拟合：duty% = 0.005662 * rpm + 3.931
        duty_pct = 0.005662 * abs_rpm + 3.931
        duty = duty_pct / 100.0   # 转为小数
        return duty if rpm > 0 else -duty

    # PD 计算：更新输出占空比（不刷新外部指令时间戳）
    def compute_pd(self, now=None):
        current = time.monotonic() if now is None else now
        with self.lock:
            if (current - self.last_update_time) > self.timeout:
                self.desired_rpm = 0.0

            error = self.desired_rpm - self.actual_rpm

            # 前馈（可选，如果模型准确可以保留）
            feedforward = self._rpm2duty(self.desired_rpm)

            # --- PID 计算（位置式） ---
            p_term = self.kp * error
            self.integral += error
            if self.integral > self.integral_limit:
                self.integral = self.integral_limit
            elif self.integral < -self.integral_limit:
                self.integral = -self.integral_limit
            i_term = self.ki * self.integral
            d_term = self.kd * (error - self.last_error)
            self.last_error = error

            total_duty = feedforward + p_term + i_term + d_term
            total_duty = max(MIN_DUTY, min(MAX_DUTY, total_duty))

            if hasattr(self, 'last_duty'):
                change = total_duty - self.last_duty
                max_change = 0.05
                total_duty = self.last_duty + max(min(max_change, change), -max_change)
            self.last_duty = total_duty

            self.motor = total_duty
            return total_duty

    # 将占空比转换为期望转速并保存
    def set_desired_from_duty(self, duty, refresh_heartbeat=True):
        with self.lock:
            # 死区阈值：约 3.931% 对应的浮点值
            DEAD_ZONE_DUTY = 0.03931
            if abs(duty) <= DEAD_ZONE_DUTY:
                self.desired_rpm = 0.0
            else:
                abs_duty = abs(duty)
                abs_rpm = ((abs_duty - 0.01) * 1200 / 0.11) + 100
                self.desired_rpm = abs_rpm if duty >= 0 else -abs_rpm
            if refresh_heartbeat:
                self.last_update_time = time.monotonic()

    def apply_rpm_command(self, duty, refresh_heartbeat=True):
        """RPM 模式下根据占空比指令计算并限幅目标转速。"""
        self.set_desired_from_duty(duty, refresh_heartbeat=refresh_heartbeat)
        with self.lock:
            target_rpm = int(self.desired_rpm)
            if target_rpm != 0:
                sign = -1 if target_rpm < 0 else 1
                abs_rpm = max(MIN_RPM, min(MAX_RPM, abs(target_rpm)))
                target_rpm = sign * abs_rpm
            self.motor = target_rpm
            return target_rpm, self.desired_rpm, self.actual_rpm


# 舵机最小转向角度，角度制->弧度制
MIN_DELTA: float = math.radians(-20)
# 舵机最大转向角度，角度制->弧度制
MAX_DELTA: float = math.radians(20)
# detla转position的系数
COEFFICIENT: int = 1
# 舵机中间角度位置
CENTER_POSITION: int = 1500
# 舵机最小角度位置
MIN_POSITION: int = 800
# 舵机最大角度位置
MAX_POSITION: int = 2200


#----------------------------------------------舵机类------------------------------------------------------#
class Servo:
    def __init__(self):
        self.servo: int = CENTER_POSITION    #设置舵机初始值 (1500为置中数值)
        self.lock = threading.Lock()
        self._h_positionRange: float = (MAX_POSITION - MIN_POSITION) / 2
        self._h_deltaRange: float = (MAX_DELTA - MIN_DELTA) / 2

    def position_write(self, position):
        clamped = max(MIN_POSITION, min(MAX_POSITION, int(position)))
        with self.lock:
            self.servo = clamped     #限幅后设置舵机值

    def get_position(self):
        with self.lock:
            return self.servo

    def delta_write(self, delta):
        delta = max(MIN_DELTA, min(MAX_DELTA, delta))
        pos = int(COEFFICIENT * (delta / self._h_deltaRange * self._h_positionRange) + CENTER_POSITION)
        self.position_write(pos)

# 通信串口创建函数
def openMMWPort(port=MMWR_PORT, baudRate=MMWR_BAUD_RATE):
    try:
        uart = serial.Serial(port, baudRate, timeout=0)  # 尝试创建并打开串口连接
    except Exception as error:
        print("Failed to open serial port--uart error\n", error)  #打印错误
        sys.exit(1) #退出程序
    else:
        return uart  #返回串口类对象

#--------------------------------------向（蜂鸟底盘-stm32）下发送数据-----------------------------------------#
def build_control_packet(motor_value, scs_steering, scs_mode, Headlight):
    """构造 9 字节底盘控制协议帧。"""
    protocol_header = b'\xFF'
    protocol_ender = b'\xFE'
    if motor_value < 0:
        motor_value = -motor_value
        motor_data_pandn = b'\x01'       # 电机数据正负符号位（00为正数，01为负数）
    else:
        motor_data_pandn = b'\x00'

    motor_input = motor_data_deal(motor_value)
    steering_input = scs_data_deal(scs_steering)
    return protocol_header + motor_data_pandn + motor_input + steering_input + scs_mode + Headlight + protocol_ender


def send_data_import(uart, motor_value, scs_steering, scs_mode, Headlight, force=False):
    # 检查退出标志和串口状态
    if (exit_flag and not force) or not uart or not uart.is_open:
        return

    try:
        data_packet = build_control_packet(motor_value, scs_steering, scs_mode, Headlight)
        uart.write(data_packet)
    except Exception as exception_error:
        print("Error occurred while sending control packet:", exception_error)


#----------------------------------------------接收蜂鸟底盘的数据----------------------------------------------#
TURN_MODE_MAP = {0: '阿克曼转向', 1: '四轮异向', 2: '四轮同向'}
TURN_LIGHT_MAP = {0: '关闭', 1: '右转', 2: '左转'}
SWITCH_MAP = {0: '关闭', 1: '打开'}
RPM_DIR_MAP = {0: '正转', 1: '反转'}


def extract_frames(rx_buffer):
    """从字节流缓冲中提取完整的 55 字节回传帧（0xFF ... 0xFE）。"""
    frames = []
    while len(rx_buffer) >= TELEMETRY_FRAME_LEN:
        if rx_buffer[0] != FRAME_HEADER_BYTE:
            idx = rx_buffer.find(b'\xff')
            if idx == -1:
                rx_buffer.clear()
                break
            del rx_buffer[:idx]
            if len(rx_buffer) < TELEMETRY_FRAME_LEN:
                break

        if rx_buffer[TELEMETRY_FRAME_LEN - 1] == FRAME_ENDER_BYTE:
            frames.append(bytes(rx_buffer[:TELEMETRY_FRAME_LEN]))
            del rx_buffer[:TELEMETRY_FRAME_LEN]
        else:
            # 该 0xFF 并非合法帧头，丢弃首字节后继续同步
            del rx_buffer[0]
    return frames


def parse_telemetry_frame(frame):
    """解析 55 字节底盘回传帧。"""
    if len(frame) != TELEMETRY_FRAME_LEN or frame[0] != FRAME_HEADER_BYTE or frame[-1] != FRAME_ENDER_BYTE:
        raise ValueError("Invalid telemetry frame")

    payload = frame[1:-1]  # 53 字节载荷
    turn_mode, turn_light, head_light, tail_light, rpm_dir = struct.unpack('<BBBBB', payload[0:5])
    encoder_rpm, rpm, vesc_volt, temp_mos, temp_motor, current_motor, duty, current_input = struct.unpack(
        '<Hfffffff', payload[5:35]
    )
    sts1_volt, sts1_current, sts1_temp, sts1_pos, sts1_ts = struct.unpack('<fBbHb', payload[35:44])
    sts2_volt, sts2_current, sts2_temp, sts2_pos, sts2_ts = struct.unpack('<fBbHb', payload[44:53])

    return {
        "turn_mode": turn_mode,
        "turn_light": turn_light,
        "head_light": head_light,
        "tail_light": tail_light,
        "rpm_dir": rpm_dir,
        "encoder_rpm": encoder_rpm,
        "rpm": rpm,
        "vesc_volt": vesc_volt,
        "temp_mos": temp_mos,
        "temp_motor": temp_motor,
        "current_motor": current_motor,
        "duty": duty,
        "current_input": current_input,
        "sts1": (sts1_volt, sts1_current, sts1_temp, sts1_pos, sts1_ts),
        "sts2": (sts2_volt, sts2_current, sts2_temp, sts2_pos, sts2_ts),
    }


def compute_linear_velocity(encoder_raw, rpm_dir,
                            unit=ENCODER_UNIT,
                            apply_trans_ratio=None,
                            use_rpm_dir=ENCODER_USE_RPM_DIR,
                            wheel_radius=WHEEL_RADIUS,
                            trans_ratio=TRANS_RATIO):
    """根据配置的单位/传动比/方向标志换算带符号编码器值与线速度 (m/s)。"""
    if apply_trans_ratio is None:
        apply_trans_ratio = ENCODER_APPLY_TRANS_RATIO
    signed_raw = -int(encoder_raw) if (use_rpm_dir and rpm_dir == 1) else int(encoder_raw)
    rps = (signed_raw / 60.0) if str(unit).lower() == "rpm" else float(signed_raw)
    if apply_trans_ratio and trans_ratio > 0:
        rps /= trans_ratio
    linear_vel = rps * (2.0 * math.pi * wheel_radius)
    return signed_raw, linear_vel


def _print_telemetry_table(parsed, signed_enc, linear_vel):
    sts_turn_mode = TURN_MODE_MAP.get(parsed["turn_mode"], '转向模式0')
    turn_light_mode = TURN_LIGHT_MAP.get(parsed["turn_light"], '转向0')
    headlight_mode = SWITCH_MAP.get(parsed["head_light"], '头灯0')
    taillight_mode = SWITCH_MAP.get(parsed["tail_light"], '尾灯0')
    rpm_dir_mode = RPM_DIR_MAP.get(parsed["rpm_dir"], '正负0')

    status_header = f"{'转向模式':<8}: {sts_turn_mode}"
    status_info = (
        f"{'转向灯':<8}: {turn_light_mode:<6}"
        f"{'大灯':<6}: {headlight_mode:<6}"
        f"{'尾灯':<6}: {taillight_mode:<6}"
        f"{'电机旋转方向':<10}: {rpm_dir_mode}"
    )
    print("\n" + "=" * 50)
    print(status_header)
    print(status_info)

    motor_info = (
        f"\n{'电机电压':<8}: {parsed['vesc_volt']:<6.2f} V | "
        f"{'Mos温度':<10}: {parsed['temp_mos']:<8.2f} ℃ | "
        f"{'电机温度':<9}: {parsed['temp_motor']:<6.2f} ℃\n"
        f"{'电机电流':<8}: {parsed['current_motor']:<6.2f} A | "
        f"{'输入电流':<8}: {parsed['current_input']:<6.2f} A | "
        f"{'电机转速':<8}: {parsed['rpm']:<6.2f} RPM | "
        f"{'编码器原始':<8}: {signed_enc:<6d} ({ENCODER_UNIT}, v={linear_vel:.3f} m/s)\n"
        f"{'占空比':<9}: {parsed['duty'] * 100:<6.2f} % | "
    )
    print("-" * 50)
    print(motor_info)

    servo_template = "│ {:^7.2f} V │ {:^6.1f} mA │ {:^5}℃ │ {:^7} │ {:^7} │"
    for label, sts in ((' 前舵机数据 ', parsed["sts1"]), (' 后舵机数据 ', parsed["sts2"])):
        volt, cur, temp, pos, ts = sts
        print("\n" + "=" * 56)
        print(f"{label:^56}")
        print("┌───────────┬───────────┬────────┬─────────┬─────────┐")
        print("│  电压     │   电流    │  温度  │  位置   │ 微调值  │")
        print("├───────────┼───────────┼────────┼─────────┼─────────┤")
        print(servo_template.format(volt, cur * 6.5, temp, pos, ts + 1500))
        print("└───────────┴───────────┴────────┴─────────┴─────────┘")
    print("=" * 56)


def receive_data(uart, rx_buffer, motor_obj, feedback_channel=None, print_state=None, verbose=False,
                 telemetry_state=None, telemetry_lock=None):
    if exit_flag or not uart or not uart.is_open:
        return

    try:
        waiting = uart.in_waiting if hasattr(uart, "in_waiting") else 0
        if waiting <= 0:
            time.sleep(0.005)
            return

        chunk = uart.read(waiting)
        if not chunk:
            time.sleep(0.005)
            return
        rx_buffer.extend(chunk)

        frames = extract_frames(rx_buffer)
        if not frames:
            return

        now = time.monotonic()
        latest_parsed = None
        latest_signed_enc = 0
        latest_linear_vel = 0.0
        for frame in frames:
            parsed = parse_telemetry_frame(frame)
            motor_obj.update_actual_rpm(parsed["rpm"])
            signed_enc, linear_vel = compute_linear_velocity(parsed["encoder_rpm"], parsed["rpm_dir"])
            latest_parsed = parsed
            latest_signed_enc = signed_enc
            latest_linear_vel = linear_vel
            if verbose:
                _print_telemetry_table(parsed, signed_enc, linear_vel)

        if telemetry_state is not None and latest_parsed is not None:
            if telemetry_lock is not None:
                with telemetry_lock:
                    telemetry_state["linear_vel"] = float(latest_linear_vel)
                    telemetry_state["vesc_volt"] = float(latest_parsed["vesc_volt"])
                    telemetry_state["last_rx_ts"] = now
                    telemetry_state["stale_zero_sent"] = False
            else:
                telemetry_state["linear_vel"] = float(latest_linear_vel)
                telemetry_state["vesc_volt"] = float(latest_parsed["vesc_volt"])
                telemetry_state["last_rx_ts"] = now
                telemetry_state["stale_zero_sent"] = False

        if feedback_channel is not None and latest_parsed is not None:
            feedback_channel.write(
                latest_signed_enc,
                float(latest_parsed["rpm"]),
                float(latest_linear_vel),
                float(latest_parsed["vesc_volt"]),
                now,
            )

        if not verbose and latest_parsed is not None and TELEMETRY_PRINT_INTERVAL > 0.0:
            if print_state is None or (now - print_state["last_table_ts"] >= TELEMETRY_PRINT_INTERVAL):
                if print_state is not None:
                    print_state["last_table_ts"] = now
                _print_telemetry_table(latest_parsed, latest_signed_enc, latest_linear_vel)
    except Exception as e:
        if not exit_flag:
            print(f"接收数据出错: {e}")

# ------------------------------------电机限幅及数据转码----------------------------------#
def motor_data_deal(motor_value):
    if isinstance(motor_value, float): #占空比限幅[0, MAX_DUTY]（正负号已由符号位承载）
        abs_duty = abs(motor_value)
        abs_duty = min(abs_duty, max(abs(MIN_DUTY), abs(MAX_DUTY)))
        duty_int = int(round(abs_duty * 100))  # 四舍五入转整数百分比，避免浮点精度截断
        motor_input = duty_int.to_bytes(2, byteorder='little')
    elif isinstance(motor_value, int) and not isinstance(motor_value, bool):
        if motor_value == 0:
            motor_input = (0).to_bytes(2, byteorder='little')
        else:
            clamped_rpm = max(MIN_RPM, min(MAX_RPM, abs(motor_value)))
            motor_input = clamped_rpm.to_bytes(2, byteorder='little')
    else:
        raise ValueError(f"电机值数据类型有误: {motor_value!r}，应为浮点占空比或整型转速")
    return motor_input

# -----------------------------------舵机限幅保护及数据转码--------------------------------#
def scs_data_deal(scs_steering):
    if isinstance(scs_steering, int) and not isinstance(scs_steering, bool):
        clamped = max(MIN_POSITION, min(MAX_POSITION, scs_steering))
        return clamped.to_bytes(2, byteorder='little')
    raise ValueError(f"舵机值数据类型有误: {scs_steering!r}，应为[800, 2200]整型")

# -------------------------------------通信串口设置权限------------------------------------#
def set_serial_permission(device=MMWR_PORT):
    if os.path.exists(device) and os.access(device, os.R_OK | os.W_OK):
        return True

    # 先尝试免密 sudo（若配置了 NOPASSWD）；避免在源码中硬编码明文密码
    try:
        subprocess.run(["sudo", "-n", "chmod", "777", device], check=True)
        return True
    except (subprocess.CalledProcessError, FileNotFoundError):
        pass

    sudo_pass = os.environ.get("CHASSIS_SUDO_PASS")
    if sudo_pass:
        try:
            subprocess.run(
                ["sudo", "-S", "chmod", "777", device],
                input=(sudo_pass + "\n").encode("utf-8"),
                check=True,
            )
            return True
        except subprocess.CalledProcessError as e:
            print(f"❌ 设置串口权限失败: {e}")
    print(f"⚠️  当前用户对 {device} 无读写权限，请执行 `sudo chmod 777 {device}` 或将用户加入 dialout 组")
    return False


#------------------------------读取数据从共享内存 / ROS1----------------------------#
def _apply_control_values(servo_pos, float_val, cmd_state, motor_obj, servo_obj, verbose=False, now=None):
    """统一的电机与舵机目标写入逻辑（复用原版 RPM/PD 换算与限幅）。"""
    current = time.monotonic() if now is None else float(now)
    cmd_state["timeout_warned"] = False
    if abs(float_val) > 1e-4:
        cmd_state["had_active_motion"] = True

    if not (MIN_POSITION <= servo_pos <= MAX_POSITION):
        print(f"Received servo position out of range (clamped): {servo_pos}")
    servo_obj.position_write(servo_pos)

    if Duty_control == 0:
        target_rpm, desired, actual = motor_obj.apply_rpm_command(float_val, refresh_heartbeat=True)
        if now is not None:
            with motor_obj.lock:
                motor_obj.last_update_time = current
        last_print = cmd_state.get("last_rpm_print_ts", 0.0)
        if verbose or (target_rpm != cmd_state.get("last_printed_rpm")) or (current - last_print >= 0.5):
            cmd_state["last_rpm_print_ts"] = current
            cmd_state["last_printed_rpm"] = target_rpm
            print(f"[RPM Control] desired={desired:.1f} rpm, actual={actual:.1f} rpm, sent={target_rpm}")
    else:
        motor_obj.set_desired_from_duty(float_val, refresh_heartbeat=True)
        if now is not None:
            with motor_obj.lock:
                motor_obj.last_update_time = current


def process_shm_command(cmd_tuple, cmd_state, motor_obj, servo_obj, verbose=False):
    """处理一条来自 APS 共享内存的指令，仅当心跳 seq 变化时刷新超时计数。"""
    servo_pos, float_val, seq, _cmd_ts = cmd_tuple

    if seq == 0:
        if cmd_state["last_seq"] != 0:
            cmd_state["last_seq"] = 0
            servo_obj.position_write(CENTER_POSITION)
            if Duty_control == 0:
                motor_obj.apply_rpm_command(0.0, refresh_heartbeat=False)
            else:
                motor_obj.set_desired_from_duty(0.0, refresh_heartbeat=False)
        return False

    if seq == cmd_state["last_seq"]:
        return False

    cmd_state["last_seq"] = seq
    cmd_state["last_cmd_source"] = "shm"
    _apply_control_values(servo_pos, float_val, cmd_state, motor_obj, servo_obj, verbose=verbose)
    return True


def process_ros_command(cmd_tuple, cmd_state, motor_obj, servo_obj, verbose=False, now=None):
    """处理一条来自 ROS1 主控制话题 (/aps/chassis_cmd) 的指令，每次收到回调均刷新心跳。"""
    servo_pos, float_val, seq, _cmd_ts = cmd_tuple
    current = time.monotonic() if now is None else float(now)
    lock = cmd_state.get("_lock") if isinstance(cmd_state, dict) else None
    if lock is not None:
        lock.acquire()
    try:
        if seq == 0 and abs(float_val) <= 1e-6:
            cmd_state["last_seq"] = 0
            servo_obj.position_write(CENTER_POSITION)
            if Duty_control == 0:
                motor_obj.apply_rpm_command(0.0, refresh_heartbeat=False)
            else:
                motor_obj.set_desired_from_duty(0.0, refresh_heartbeat=False)
            return False

        cmd_state["last_seq"] = seq if seq != 0 else max(1, int(cmd_state.get("last_seq", 0)) + 1)
        cmd_state["last_aps_cmd_ts"] = current
        cmd_state["last_cmd_source"] = "aps_ros"
        _apply_control_values(
            servo_pos,
            float_val,
            cmd_state,
            motor_obj,
            servo_obj,
            verbose=verbose,
            now=current if now is not None else None,
        )
        return True
    finally:
        if lock is not None:
            lock.release()


def process_cmd_vel_command(linear_x,
                            angular_z,
                            cmd_state,
                            motor_obj,
                            servo_obj,
                            steer_sign=ros1_chassis_ipc.DEFAULT_STEER_SIGN,
                            verbose=False,
                            now=None):
    """处理 ROS1 标准 /cmd_vel (Twist) 指令；/aps/chassis_cmd 活跃期间自动让位。"""
    current = time.monotonic() if now is None else float(now)
    lock = cmd_state.get("_lock") if isinstance(cmd_state, dict) else None
    if lock is not None:
        lock.acquire()
    try:
        last_aps_ts = cmd_state.get("last_aps_cmd_ts")
        if last_aps_ts is not None and (current - float(last_aps_ts)) <= motor_obj.timeout:
            return False

        servo_pos, duty = ros1_chassis_ipc.twist_to_chassis_cmd(
            linear_x,
            angular_z,
            vel_to_duty_fn=Motor._vel2duty,
            center_pos=CENTER_POSITION,
            min_pos=MIN_POSITION,
            max_pos=MAX_POSITION,
            min_duty=MIN_DUTY,
            max_duty=MAX_DUTY,
            steer_sign=steer_sign,
        )
        cmd_state["last_cmd_source"] = "cmd_vel"
        _apply_control_values(
            servo_pos,
            duty,
            cmd_state,
            motor_obj,
            servo_obj,
            verbose=verbose,
            now=current if now is not None else None,
        )
        return True
    finally:
        if lock is not None:
            lock.release()


def Read_From_meminit(cmd_channel, cmd_state, motor_obj, servo_obj, verbose=False):
    try:
        cmd_tuple = cmd_channel.read()
        process_shm_command(cmd_tuple, cmd_state, motor_obj, servo_obj, verbose=verbose)
    except struct.error as e:
        print(f"Data unpack failed (check DATA_FORMAT consistency): {e}")
    except Exception as e:
        print(f"Unexpected error reading shm command: {e}")


#-------------------------------------------线程任务（一）------------------------------------------#
def thread_function_1(cmd_channel, cmd_state, motor_obj, servo_obj, verbose=False):
    while not exit_flag and not ros1_chassis_ipc.is_ros_shutdown():
        Read_From_meminit(cmd_channel, cmd_state, motor_obj, servo_obj, verbose=verbose)
        time.sleep(0.05)


#-------------------------------------------线程任务（二）-------------------------------------------#
def thread_function_2(uart, motor_obj, servo_obj, scs_mode_byte, cmd_state, verbose=False, tx_rate_hz=100.0):
    last_pd_print = 0.0
    tx_period = 1.0 / max(1.0, float(tx_rate_hz))
    while not exit_flag and not ros1_chassis_ipc.is_ros_shutdown():
        now = time.monotonic()
        if motor_obj.is_timed_out(now):
            lock = cmd_state.get("_lock") if isinstance(cmd_state, dict) else None
            if lock is not None:
                lock.acquire()
            try:
                has_cmd = (cmd_state.get("last_seq", 0) > 0) or (cmd_state.get("last_cmd_source") == "cmd_vel")
                if has_cmd and cmd_state.get("had_active_motion") and not cmd_state.get("timeout_warned"):
                    src_name = {
                        "shm": "共享内存",
                        "aps_ros": "ROS1(/aps/chassis_cmd)",
                        "cmd_vel": "ROS1(/cmd_vel)",
                    }.get(cmd_state.get("last_cmd_source"), "控制")
                    print(f"[安全保护] {src_name}控制指令超时，已自动停车并回正舵机")
                    cmd_state["timeout_warned"] = True
            finally:
                if lock is not None:
                    lock.release()
            tx_motor = 0 if Duty_control == 0 else 0.0
            tx_servo = CENTER_POSITION
        else:
            if Duty_control:
                tx_motor = motor_obj.compute_pd(now)
                if verbose or (now - last_pd_print >= 0.5):
                    last_pd_print = now
                    with motor_obj.lock:
                        print(f"[PD Control] desired={motor_obj.desired_rpm:.1f}, actual={motor_obj.actual_rpm:.1f}, duty={tx_motor:.3f}")
            else:
                tx_motor = motor_obj.get_tx_motor(now)
            tx_servo = servo_obj.get_position()

        send_data_import(uart, tx_motor, tx_servo, scs_mode=scs_mode_byte, Headlight=Headlight_off)
        time.sleep(tx_period)


#-------------------------------------------线程任务（三）------------------------------------------#
def thread_function_3(uart, motor_obj, feedback_channel, verbose=False,
                      telemetry_state=None, telemetry_lock=None):
    rx_buffer = bytearray()
    print_state = {"last_table_ts": 0.0}
    while not exit_flag and not ros1_chassis_ipc.is_ros_shutdown():
        receive_data(
            uart,
            rx_buffer,
            motor_obj,
            feedback_channel=feedback_channel,
            print_state=print_state,
            verbose=verbose,
            telemetry_state=telemetry_state,
            telemetry_lock=telemetry_lock,
        )


def parse_args(argv=None):
    clean_argv = ros1_chassis_ipc.strip_ros_args(argv)
    parser = argparse.ArgumentParser(description="RTRC4S 蜂鸟底盘控制程序")
    parser.add_argument("--comm", choices=["ros1", "shm"], default="ros1",
                        help="通信后端：ros1（默认）或 shm（回退旧共享内存）")
    parser.add_argument("--node-name", default="aps_chassis_control", help="ROS1 节点名称")
    parser.add_argument("--cmd-topic", default=ros1_chassis_ipc.DEFAULT_CMD_TOPIC,
                        help="ROS1 主控制指令话题 (Float64MultiArray)")
    parser.add_argument("--cmd-vel-topic", default=ros1_chassis_ipc.DEFAULT_CMD_VEL_TOPIC,
                        help="ROS1 标准速度控制兼容话题 (Twist)")
    parser.add_argument("--feedback-topic", default=ros1_chassis_ipc.DEFAULT_FEEDBACK_TOPIC,
                        help="ROS1 完整遥测反馈发布话题 (Float64MultiArray)")
    parser.add_argument("--odom-topic", default=ros1_chassis_ipc.DEFAULT_ODOM_TOPIC,
                        help="ROS1 标准里程计发布话题 (Odometry)")
    parser.add_argument("--no-tf", action="store_true", help="禁用 /tf (odom -> base_link) 发布")
    parser.add_argument("--steer-sign", type=int, default=ros1_chassis_ipc.DEFAULT_STEER_SIGN,
                        help="ROS 转向与里程计方向符号：默认 -1（servo>1500 为物理右转，ROS 左转为正）")
    parser.add_argument("--wheel-base", type=float, default=ros1_chassis_ipc.DEFAULT_WHEEL_BASE_M,
                        help="里程计运动学轴距 (m)")
    parser.add_argument("--tx-rate", type=float, default=100.0,
                        help="串口下行发送频率 (Hz)，原版默认 100Hz")
    parser.add_argument("--odom-rate", type=float, default=30.0,
                        help="ROS1 /odom 与 /tf 发布频率 (Hz)")
    parser.add_argument("--cmd-timeout", type=float, default=2.0,
                        help="控制心跳超时停车时间 (s)")
    parser.add_argument("--duty-control", type=int, choices=[0, 1], default=Duty_control,
                        help="底层电机发送模式：0=RPM 模式（默认），1=PD 占空比模式")
    parser.add_argument("--servo-center", type=int, default=CENTER_POSITION,
                        help="底盘机械直行舵机中位（默认 1500，实车建议与 APS --servo-center 保持一致）")
    parser.add_argument("--port", default=MMWR_PORT, help="串口设备路径")
    parser.add_argument("--baud", type=int, default=MMWR_BAUD_RATE, help="串口波特率")
    parser.add_argument("--apply-trans-ratio", action="store_true",
                        help="编码器反馈线速度除以传动比 TRANS_RATIO（编码器在电机轴端时启用）")
    parser.add_argument("--telemetry-print-interval", type=float, default=TELEMETRY_PRINT_INTERVAL,
                        help="串口遥测表格打印间隔(s)，0 表示静默表格（--verbose 时忽略）")
    parser.add_argument("--verbose", action="store_true", help="每帧打印详细遥测表格")
    return parser.parse_args(clean_argv)


#------------------------------------------主函数入口---------------------------------------------#
if __name__ == "__main__":
    raw_argv = list(sys.argv[1:])
    args = parse_args(raw_argv)
    comm_mode = args.comm
    rospy = None
    msgs = None

    if comm_mode == "ros1":
        rospy = ros1_chassis_ipc.ensure_ros_node(args.node_name)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "port", ("--port",), "~port", str)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "baud", ("--baud",), "~baud", int)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "apply_trans_ratio", ("--apply-trans-ratio",), "~apply_trans_ratio", bool
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "verbose", ("--verbose",), "~verbose", bool)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "cmd_topic", ("--cmd-topic",), "~cmd_topic", str)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "cmd_vel_topic", ("--cmd-vel-topic",), "~cmd_vel_topic", str)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "feedback_topic", ("--feedback-topic",), "~feedback_topic", str
        )
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "odom_topic", ("--odom-topic",), "~odom_topic", str)
        args.publish_tf = not args.no_tf
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "publish_tf", ("--no-tf",), "~publish_tf", bool)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "steer_sign", ("--steer-sign",), "~steer_sign", int)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "wheel_base", ("--wheel-base",), "~wheel_base", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "tx_rate", ("--tx-rate",), "~tx_rate", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "odom_rate", ("--odom-rate",), "~odom_rate", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "cmd_timeout", ("--cmd-timeout",), "~cmd_timeout", float)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "duty_control", ("--duty-control",), "~duty_control", int)
        ros1_chassis_ipc.resolve_ros_param(args, raw_argv, "servo_center", ("--servo-center",), "~servo_center", int)
        ros1_chassis_ipc.resolve_ros_param(
            args, raw_argv, "telemetry_print_interval",
            ("--telemetry-print-interval",), "~telemetry_print_interval", float
        )
        msgs = ros1_chassis_ipc.import_ros_msgs()
    else:
        args.publish_tf = not args.no_tf

    Duty_control = int(args.duty_control)
    CENTER_POSITION = max(MIN_POSITION, min(MAX_POSITION, int(args.servo_center)))
    TELEMETRY_PRINT_INTERVAL = max(0.0, float(args.telemetry_print_interval))
    if args.apply_trans_ratio:
        ENCODER_APPLY_TRANS_RATIO = True
    set_serial_permission(args.port)
    try:
        Uart = openMMWPort(port=args.port, baudRate=args.baud)
    except SystemExit:
        if comm_mode == "ros1":
            ros1_chassis_ipc.shutdown_ros_node("serial open failed")
        raise
    motorObj = Motor()
    motorObj.timeout = max(0.1, float(args.cmd_timeout))
    motorObj.last_update_time = time.monotonic() - motorObj.timeout - 1.0
    servoObj = Servo()

    cmd_state = {
        "_lock": threading.Lock(),
        "last_seq": 0,
        "timeout_warned": False,
        "had_active_motion": False,
        "last_rpm_print_ts": 0.0,
        "last_printed_rpm": None,
        "last_aps_cmd_ts": None,
        "last_cmd_source": None,
    }

    scs_mode = SCS_MODE_ACKERMAN
    scs_mode_map = {
        SCS_MODE_ACKERMAN: b'\x00',
        SCS_MODE_4MATIC_DIFF: b'\x01',
        SCS_MODE_4MATIC_SAME: b'\x02',
    }
    scs_mode_byte = scs_mode_map.get(scs_mode, b'\x00')

    thread1 = None
    thread2 = None
    thread3 = None
    feedback_channel = None
    odom_pub = None
    tf_pub = None
    cmd_sub = None
    cmd_vel_sub = None

    try:
        if comm_mode == "shm":
            cmd_channel = shm_ipc.create_cmd_channel()
            cmd_channel.init(reset=False)
            feedback_channel = shm_ipc.create_feedback_channel()
            feedback_channel.init(reset=True)

            thread1 = threading.Thread(
                target=thread_function_1,
                args=(cmd_channel, cmd_state, motorObj, servoObj, args.verbose),
                daemon=True,
            )
            thread2 = threading.Thread(
                target=thread_function_2,
                args=(Uart, motorObj, servoObj, scs_mode_byte, cmd_state, args.verbose, args.tx_rate),
                daemon=True,
            )
            thread3 = threading.Thread(
                target=thread_function_3,
                args=(Uart, motorObj, feedback_channel, args.verbose),
                daemon=True,
            )

            thread1.start()
            thread2.start()
            thread3.start()
            print("程序已启动 [SHM 模式]，按 Ctrl+C 退出...")

            while not exit_flag:
                time.sleep(0.1)
        else:
            feedback_channel = ros1_chassis_ipc.create_ros_feedback_publisher(topic=args.feedback_topic)
            feedback_channel.init(reset=True)
            odom_pub = rospy.Publisher(args.odom_topic, msgs["Odometry"], queue_size=10)
            if args.publish_tf and msgs["TFMessage"] is not None:
                tf_pub = rospy.Publisher(ros1_chassis_ipc.DEFAULT_TF_TOPIC, msgs["TFMessage"], queue_size=10)

            telemetry_lock = threading.Lock()
            telemetry_state = {"linear_vel": 0.0, "vesc_volt": 0.0, "last_rx_ts": 0.0, "stale_zero_sent": False}

            def _on_aps_cmd(msg):
                try:
                    cmd_tuple = ros1_chassis_ipc.unpack_cmd_array(getattr(msg, "data", None))
                except Exception as exc:
                    print(f"[警告] 收到无效控制指令 {args.cmd_topic}: {exc}")
                    return
                process_ros_command(cmd_tuple, cmd_state, motorObj, servoObj, verbose=args.verbose)

            def _on_cmd_vel(msg):
                try:
                    lx = float(msg.linear.x)
                    az = float(msg.angular.z)
                except Exception as exc:
                    print(f"[警告] 收到无效 /cmd_vel 消息: {exc}")
                    return
                process_cmd_vel_command(
                    lx,
                    az,
                    cmd_state,
                    motorObj,
                    servoObj,
                    steer_sign=args.steer_sign,
                    verbose=args.verbose,
                )

            cmd_sub = rospy.Subscriber(
                args.cmd_topic, msgs["Float64MultiArray"], _on_aps_cmd, queue_size=10
            )
            cmd_vel_sub = rospy.Subscriber(
                args.cmd_vel_topic, msgs["Twist"], _on_cmd_vel, queue_size=10
            )

            thread2 = threading.Thread(
                target=thread_function_2,
                args=(Uart, motorObj, servoObj, scs_mode_byte, cmd_state, args.verbose, args.tx_rate),
                daemon=True,
            )
            thread3 = threading.Thread(
                target=thread_function_3,
                args=(Uart, motorObj, feedback_channel, args.verbose, telemetry_state, telemetry_lock),
                daemon=True,
            )

            thread2.start()
            thread3.start()
            print(
                f"程序已启动 [ROS1 模式] | port={args.port}@{args.baud} | "
                f"sub=({args.cmd_topic}, {args.cmd_vel_topic}) | "
                f"pub=({args.feedback_topic}, {args.odom_topic}) | tx={args.tx_rate:.0f}Hz"
            )

            odom_integrator = ros1_chassis_ipc.OdometryIntegrator(
                wheel_base_m=args.wheel_base,
                center_pos=CENTER_POSITION,
                steer_sign=args.steer_sign,
            )
            odom_period = 1.0 / max(1.0, float(args.odom_rate))
            last_odom_ts = time.monotonic()

            while not exit_flag and not ros1_chassis_ipc.is_ros_shutdown():
                loop_start = time.monotonic()
                dt = max(0.0, loop_start - last_odom_ts)
                last_odom_ts = loop_start

                with telemetry_lock:
                    cur_vel = telemetry_state["linear_vel"]
                    cur_volt = telemetry_state.get("vesc_volt", 0.0)
                    last_rx_ts = telemetry_state["last_rx_ts"]
                    stale_zero_sent = telemetry_state.get("stale_zero_sent", False)
                if (loop_start - last_rx_ts) > 1.0:
                    cur_vel = 0.0
                    # 串口断连超 1.0s 时同步清零 /aps/chassis_feedback，避免 APS 持续积分断连前的旧速度
                    if last_rx_ts > 0.0 and not stale_zero_sent:
                        feedback_channel.write(0, 0.0, 0.0, float(cur_volt), loop_start)
                        with telemetry_lock:
                            telemetry_state["linear_vel"] = 0.0
                            telemetry_state["stale_zero_sent"] = True

                cur_servo = CENTER_POSITION if motorObj.is_timed_out(loop_start) else servoObj.get_position()
                x, y, theta, v, yaw_rate = odom_integrator.update(cur_vel, cur_servo, dt)

                stamp = rospy.Time.now()
                odom_msg = ros1_chassis_ipc.build_odometry_msg(
                    msgs["Odometry"], stamp, x, y, theta, v, yaw_rate
                )
                odom_pub.publish(odom_msg)
                if tf_pub is not None:
                    tf_msg = ros1_chassis_ipc.build_tf_msg(
                        msgs["TFMessage"], msgs["TransformStamped"], stamp, x, y, theta
                    )
                    if tf_msg is not None:
                        tf_pub.publish(tf_msg)

                elapsed = time.monotonic() - loop_start
                sleep_s = odom_period - elapsed
                if sleep_s > 0.0:
                    time.sleep(sleep_s)

    except KeyboardInterrupt:
        signal_handler(signal.SIGINT, None)
    finally:
        exit_flag = True
        if thread1 is not None:
            thread1.join(timeout=1.0)
        if thread2 is not None:
            thread2.join(timeout=1.0)
        if thread3 is not None:
            thread3.join(timeout=1.0)

        # 退出前强制发送零速与舵机回正帧
        if Uart and Uart.is_open:
            try:
                stop_motor = 0 if Duty_control == 0 else 0.0
                for _ in range(3):
                    send_data_import(
                        Uart,
                        stop_motor,
                        CENTER_POSITION,
                        scs_mode=scs_mode_byte,
                        Headlight=Headlight_off,
                        force=True,
                    )
                    time.sleep(0.01)
            finally:
                Uart.close()
                print("串口已关闭")

        for handle in (cmd_sub, cmd_vel_sub, odom_pub, tf_pub):
            if handle is not None:
                try:
                    handle.unregister()
                except Exception:
                    pass
        if feedback_channel is not None and hasattr(feedback_channel, "close"):
            try:
                feedback_channel.close()
            except Exception:
                pass
        if comm_mode == "ros1":
            ros1_chassis_ipc.shutdown_ros_node("chassis control exit")

        print("程序已退出")
        sys.exit(0)
