#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""APS 系统 ROS1 底盘通信适配模块（兼容 Python 3.6.9 / ROS Melodic）。

提供与 ``shm_ipc`` 对等的通道接口（``init`` / ``write`` / ``read`` / ``close``），
全部采用 ROS1 标准内置消息类型，无需编译自定义 ``.msg``：
1. APS / probe_servo -> 底盘主控制话题 : ``/aps/chassis_cmd`` (``std_msgs/Float64MultiArray``)
   data = [servo_pos, motor_duty, seq, timestamp]
2. 标准速度兼容控制话题               : ``/cmd_vel`` (``geometry_msgs/Twist``)
3. 底盘 -> APS 完整遥测反馈话题       : ``/aps/chassis_feedback`` (``std_msgs/Float64MultiArray``)
   data = [signed_encoder, motor_rpm, linear_vel, vesc_volt, timestamp]
4. 底盘 -> 标准里程与 TF 话题         : ``/odom`` (``nav_msgs/Odometry``) 与 ``/tf`` (``tf2_msgs/TFMessage``)

注意：为避免 ROS Melodic 下 Python 3 导入 C++ 绑定的 ``tf`` / ``tf2_ros`` / ``cv_bridge`` 触发
``PyInit__tf2`` 类崩溃，本模块仅导入纯 Python 消息定义，并在模块顶层延迟导入 ``rospy``，
确保 Windows 无 ROS1 环境下可直接导入并完成离线单元测试。
"""

import math
import os
import sys
import threading
import time

DEFAULT_SERVO_POSITION = 1500
SERVO_MIN = 800
SERVO_MAX = 2200
SERVO_HALF_RANGE = float(SERVO_MAX - SERVO_MIN) / 2.0  # 700.0
STEER_MAX_RAD = math.radians(20.0)

DEFAULT_CMD_TOPIC = "/aps/chassis_cmd"
DEFAULT_CMD_VEL_TOPIC = "/cmd_vel"
DEFAULT_FEEDBACK_TOPIC = "/aps/chassis_feedback"
DEFAULT_ODOM_TOPIC = "/odom"
DEFAULT_TF_TOPIC = "/tf"

DEFAULT_WHEEL_BASE_M = 0.25
# 实车确认：servo > 1500 为物理右转，servo < 1500 为物理左转；
# 而 ROS REP-103 约定角速度/转角左正右负，因此默认 steer_sign = -1。
DEFAULT_STEER_SIGN = -1
DEFAULT_CMD_TIMEOUT_S = 2.0
DEFAULT_ODOM_FRAME_ID = "odom"
DEFAULT_BASE_FRAME_ID = "base_link"


def clamp(value, low, high):
    """闭区间限幅辅助函数。"""
    if value < low:
        return low
    if value > high:
        return high
    return value


def _cast_bool(value):
    """稳健布尔值转换，正确处理字符串 ``'false'`` / ``'0'``。"""
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    text = str(value).strip().lower()
    if text in ("1", "true", "yes", "on", "y"):
        return True
    if text in ("0", "false", "no", "off", "n", ""):
        return False
    raise ValueError("无法解析布尔参数: %r" % (value,))


def import_rospy():
    """延迟导入 ``rospy``，缺失时给出明确的 ROS1 环境配置提示。"""
    try:
        import rospy
        return rospy
    except ImportError as exc:
        raise RuntimeError(
            "无法导入 rospy，请先执行 `source /opt/ros/melodic/setup.bash` "
            "（或确认当前 python3 环境已配置 ROS1 Python3 支持），"
            "若需离线回退旧通信方式请加 `--comm shm`: %s" % exc
        )


def import_ros_msgs():
    """延迟导入 ROS1 标准纯 Python 消息类，绝不导入 ``tf``/``tf2_ros``/``cv_bridge``。"""
    try:
        from std_msgs.msg import Float64MultiArray
        from geometry_msgs.msg import Twist, TransformStamped
        from nav_msgs.msg import Odometry
    except ImportError as exc:
        raise RuntimeError(
            "无法导入 ROS1 标准消息包 (std_msgs/geometry_msgs/nav_msgs)，"
            "请确认已 source ROS1 setup.bash: %s" % exc
        )

    try:
        from tf2_msgs.msg import TFMessage
    except ImportError:
        TFMessage = None

    return {
        "Float64MultiArray": Float64MultiArray,
        "Twist": Twist,
        "TransformStamped": TransformStamped,
        "Odometry": Odometry,
        "TFMessage": TFMessage,
    }


def wait_for_ros_master(rospy, timeout_s=5.0, clock=time.monotonic, sleeper=time.sleep):
    """等待 ROS1 Master (roscore) 可达，避免 roscore 启动瞬间因 ConnectionRefused 直接退出。"""
    if not hasattr(rospy, "get_master"):
        return True
    deadline = clock() + max(0.0, float(timeout_s))
    last_err = None
    while True:
        try:
            code, _msg, _val = rospy.get_master().getPid()
            if code == 1:
                return True
        except Exception as exc:
            last_err = exc
        if clock() >= deadline or is_ros_shutdown():
            break
        sleeper(min(0.2, max(0.0, deadline - clock())))
    master_uri = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")
    raise RuntimeError(
        "无法连接 ROS1 Master (%s)（roscore 未运行或未就绪，请先启动 roscore，或改用 `--comm shm` 回退）: %s"
        % (master_uri, last_err)
    )


def ensure_ros_node(node_name, anonymous=False, master_wait_s=5.0):
    """幂等初始化 ROS1 节点；使用 ``disable_signals=True`` 保留脚本自带停车信号处理。"""
    rospy = import_rospy()
    wait_for_ros_master(rospy, timeout_s=master_wait_s)
    if rospy.get_node_uri() is None:
        rospy.init_node(node_name, anonymous=anonymous, disable_signals=True)
    return rospy


def is_ros_shutdown():
    """安全查询 ROS1 是否已请求关闭；未加载 ``rospy`` 时返回 ``False``。"""
    rospy = sys.modules.get("rospy")
    if rospy is None:
        return False
    try:
        return bool(rospy.is_shutdown())
    except Exception:
        return False


def shutdown_ros_node(reason="normal exit"):
    """安全关闭当前已初始化的 ROS1 节点。"""
    rospy = sys.modules.get("rospy")
    if rospy is None:
        return
    try:
        if rospy.get_node_uri() is not None and not rospy.is_shutdown():
            rospy.signal_shutdown(reason)
    except Exception:
        pass


def strip_ros_args(argv=None):
    """过滤 ``roslaunch``/``rosrun`` 附加的 ``__name:=``/``_param:=``/topic remapping 参数。"""
    raw = list(sys.argv[1:] if argv is None else argv)
    cleaned = []
    for item in raw:
        text = str(item)
        if not text.startswith("-") and ":=" in text:
            continue
        cleaned.append(item)
    return cleaned


def _flag_was_passed(raw_argv, flag_names):
    """判断命令行中是否显式传入了给定选项之一。"""
    if not flag_names:
        return False
    for token in raw_argv:
        text = str(token)
        if text in flag_names:
            return True
        for flag in flag_names:
            if text.startswith(flag + "="):
                return True
    return False


def resolve_ros_param(args, raw_argv, attr, flag_names, ros_param_name, cast_fn=None):
    """按「显式 CLI 参数 > ROS 私有参数 ``~param`` > 默认值」解析参数并回写到 ``args``。"""
    current = getattr(args, attr)
    raw = list(sys.argv[1:] if raw_argv is None else raw_argv)
    if _flag_was_passed(raw, flag_names):
        return current

    rospy = import_rospy()
    sentinel = object()
    try:
        val = rospy.get_param(ros_param_name, sentinel)
    except TypeError:
        val = rospy.get_param(ros_param_name) if rospy.has_param(ros_param_name) else sentinel
    except KeyError:
        val = sentinel

    if val is sentinel or val is None:
        return current

    if cast_fn is bool:
        resolved = _cast_bool(val)
    elif cast_fn is not None:
        resolved = cast_fn(val)
    else:
        resolved = val
    setattr(args, attr, resolved)
    return resolved


def pack_cmd_array(servo_pos, motor_duty, seq, ts):
    """将底盘控制指令打包为 4 元浮点列表 ``[servo_pos, motor_duty, seq, ts]``。"""
    return [float(int(servo_pos)), float(motor_duty), float(int(seq)), float(ts)]


def unpack_cmd_array(data):
    """解包控制指令数组，兼容 4 元、3 元（补 ``ts=0.0``）与 2 元手工调试格式（补 ``seq=1, ts=0.0``）。"""
    if data is None:
        raise ValueError("控制指令数组为空")
    vals = list(data)
    if len(vals) < 2:
        raise ValueError("控制指令长度不足（至少需要 [servo_pos, duty]）: %r" % (vals,))

    servo_f = float(vals[0])
    duty_f = float(vals[1])
    seq_f = float(vals[2]) if len(vals) >= 3 else 1.0
    ts_f = float(vals[3]) if len(vals) >= 4 else 0.0

    for item in (servo_f, duty_f, seq_f, ts_f):
        if not math.isfinite(item):
            raise ValueError("控制指令包含非有限数值: %r" % (vals,))

    return int(round(servo_f)), duty_f, int(round(seq_f)), ts_f


def pack_feedback_array(signed_encoder, motor_rpm, linear_vel, vesc_volt, ts):
    """将底盘遥测反馈打包为 5 元浮点列表 ``[signed_encoder, motor_rpm, linear_vel, vesc_volt, ts]``。"""
    return [
        float(int(signed_encoder)),
        float(motor_rpm),
        float(linear_vel),
        float(vesc_volt),
        float(ts),
    ]


def unpack_feedback_array(data):
    """解包底盘遥测反馈数组；数据缺失或畸形时返回全零安全默认值。"""
    default = (0, 0.0, 0.0, 0.0, 0.0)
    if data is None:
        return default
    try:
        vals = list(data)
    except TypeError:
        return default
    if len(vals) < 4:
        return default
    try:
        enc_f = float(vals[0])
        rpm_f = float(vals[1])
        vel_f = float(vals[2])
        volt_f = float(vals[3])
        ts_f = float(vals[4]) if len(vals) >= 5 else 0.0
    except (TypeError, ValueError):
        return default

    for item in (enc_f, rpm_f, vel_f, volt_f, ts_f):
        if not math.isfinite(item):
            return default
    return int(round(enc_f)), rpm_f, vel_f, volt_f, ts_f


def twist_to_chassis_cmd(linear_x,
                         angular_z,
                         vel_to_duty_fn,
                         center_pos=DEFAULT_SERVO_POSITION,
                         min_pos=SERVO_MIN,
                         max_pos=SERVO_MAX,
                         min_duty=-0.2,
                         max_duty=0.2,
                         steer_sign=DEFAULT_STEER_SIGN):
    """将标准 ``Twist``（``linear.x`` m/s, ``angular.z`` rad）换算为 ``(servo_pos, duty)``。"""
    vx = float(linear_x)
    az = float(angular_z)
    if not math.isfinite(vx):
        vx = 0.0
    if not math.isfinite(az):
        az = 0.0

    if abs(vx) < 1e-4:
        duty = 0.0
    else:
        duty = float(vel_to_duty_fn(vx))
        duty = float(clamp(duty, float(min_duty), float(max_duty)))

    ang_to_servo = SERVO_HALF_RANGE / STEER_MAX_RAD
    raw_servo = float(center_pos) + float(steer_sign) * az * ang_to_servo
    servo_pos = int(clamp(int(round(raw_servo)), int(min_pos), int(max_pos)))
    return servo_pos, duty


class OdometryIntegrator(object):
    """基于阿克曼自行车模型的 2D 里程计积分器（输出坐标遵循 ROS REP-103 左正右负）。"""

    def __init__(self,
                 wheel_base_m=DEFAULT_WHEEL_BASE_M,
                 center_pos=DEFAULT_SERVO_POSITION,
                 steer_sign=DEFAULT_STEER_SIGN):
        self.wheel_base_m = float(wheel_base_m)
        self.center_pos = int(center_pos)
        self.steer_sign = int(steer_sign)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

    def update(self, linear_vel, servo_pos, dt):
        """按实测线速度与舵机位置推进一步位姿，返回 ``(x, y, theta, v, yaw_rate)``。"""
        v = float(linear_vel) if math.isfinite(float(linear_vel)) else 0.0
        step_dt = max(0.0, float(dt))
        delta = (float(servo_pos) - float(self.center_pos)) / SERVO_HALF_RANGE * STEER_MAX_RAD
        if self.wheel_base_m > 0.0:
            yaw_rate = float(self.steer_sign) * (v / self.wheel_base_m) * math.tan(delta)
        else:
            yaw_rate = 0.0

        if step_dt > 0.0:
            self.theta += yaw_rate * step_dt
            self.x += v * math.cos(self.theta) * step_dt
            self.y += v * math.sin(self.theta) * step_dt

        return self.x, self.y, self.theta, v, yaw_rate

    @staticmethod
    def yaw_to_quat_zw(theta):
        """将绕 Z 轴偏航角转换为单位四元数 ``(z, w)``，免除对 ``tf.transformations`` 的依赖。"""
        half = float(theta) * 0.5
        return math.sin(half), math.cos(half)


def build_odometry_msg(odom_cls,
                       stamp,
                       x,
                       y,
                       theta,
                       linear_vel,
                       yaw_rate,
                       frame_id=DEFAULT_ODOM_FRAME_ID,
                       child_frame_id=DEFAULT_BASE_FRAME_ID):
    """构造 ``nav_msgs/Odometry`` 消息。"""
    qz, qw = OdometryIntegrator.yaw_to_quat_zw(theta)
    msg = odom_cls()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.child_frame_id = child_frame_id
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.position.z = 0.0
    msg.pose.pose.orientation.x = 0.0
    msg.pose.pose.orientation.y = 0.0
    msg.pose.pose.orientation.z = qz
    msg.pose.pose.orientation.w = qw
    msg.twist.twist.linear.x = float(linear_vel)
    msg.twist.twist.linear.y = 0.0
    msg.twist.twist.linear.z = 0.0
    msg.twist.twist.angular.x = 0.0
    msg.twist.twist.angular.y = 0.0
    msg.twist.twist.angular.z = float(yaw_rate)
    return msg


def build_tf_msg(tf_msg_cls,
                 transform_stamped_cls,
                 stamp,
                 x,
                 y,
                 theta,
                 frame_id=DEFAULT_ODOM_FRAME_ID,
                 child_frame_id=DEFAULT_BASE_FRAME_ID):
    """构造 ``tf2_msgs/TFMessage``（若 ``tf2_msgs`` 不可用则返回 ``None``）。"""
    if tf_msg_cls is None or transform_stamped_cls is None:
        return None
    qz, qw = OdometryIntegrator.yaw_to_quat_zw(theta)
    t = transform_stamped_cls()
    t.header.stamp = stamp
    t.header.frame_id = frame_id
    t.child_frame_id = child_frame_id
    t.transform.translation.x = float(x)
    t.transform.translation.y = float(y)
    t.transform.translation.z = 0.0
    t.transform.rotation.x = 0.0
    t.transform.rotation.y = 0.0
    t.transform.rotation.z = qz
    t.transform.rotation.w = qw
    tm = tf_msg_cls()
    tm.transforms.append(t)
    return tm


class RosCmdPublisherChannel(object):
    """ROS1 控制指令发布通道（APS / probe_servo -> 底盘），接口对齐 ``ShmChannel``。"""

    def __init__(self,
                 topic=DEFAULT_CMD_TOPIC,
                 queue_size=10,
                 connect_wait_s=0.5,
                 clock=time.monotonic,
                 sleeper=time.sleep):
        self.topic = str(topic) if topic else DEFAULT_CMD_TOPIC
        self.queue_size = max(1, int(queue_size))
        self.connect_wait_s = max(0.0, float(connect_wait_s))
        self._clock = clock
        self._sleep = sleeper
        self.default = (DEFAULT_SERVO_POSITION, 0.0, 0, 0.0)
        self._last = self.default
        self._lock = threading.Lock()
        self._pub = None
        self._msg_cls = None

    def init(self, reset=False):
        """初始化 ROS1 发布者并等待订阅端短暂建连；``reset=True`` 时发布零速回正。"""
        rospy = import_rospy()
        msgs = import_ros_msgs()
        self._msg_cls = msgs["Float64MultiArray"]
        if self._pub is None:
            self._pub = rospy.Publisher(self.topic, self._msg_cls, queue_size=self.queue_size)
            if self.connect_wait_s > 0.0:
                deadline = self._clock() + self.connect_wait_s
                while self._clock() < deadline and not rospy.is_shutdown():
                    try:
                        if self._pub.get_num_connections() > 0:
                            break
                    except Exception:
                        break
                    self._sleep(min(0.05, max(0.0, deadline - self._clock())))
        if reset:
            self.write(DEFAULT_SERVO_POSITION, 0.0, 0, self._clock())

    def write(self, servo_pos, motor_duty, seq, ts):
        """发布一条控制指令消息并更新本地最近写入缓存。"""
        if self._pub is None or self._msg_cls is None:
            self.init(reset=False)
        record = (int(servo_pos), float(motor_duty), int(seq), float(ts))
        with self._lock:
            self._last = record
        msg = self._msg_cls(data=pack_cmd_array(*record))
        self._pub.publish(msg)

    def read(self):
        """返回本端最近一次写入的控制记录。"""
        with self._lock:
            return self._last

    def close(self):
        """注销发布者。"""
        if self._pub is not None:
            try:
                self._pub.unregister()
            except Exception:
                pass
            self._pub = None


class RosFeedbackSubscriberChannel(object):
    """ROS1 反馈订阅通道（底盘 -> APS / probe_servo），支持 ``feedback`` 与 ``odom`` 两类源。"""

    def __init__(self, topic=None, source="feedback", clock=time.monotonic):
        norm_source = str(source).strip().lower()
        if norm_source not in ("feedback", "odom"):
            raise ValueError("不支持的 ROS 反馈源类型: %s (应为 'feedback' 或 'odom')" % source)
        self.source = norm_source
        if topic:
            self.topic = str(topic)
        else:
            self.topic = DEFAULT_FEEDBACK_TOPIC if norm_source == "feedback" else DEFAULT_ODOM_TOPIC
        self._clock = clock
        self.default = (0, 0.0, 0.0, 0.0, 0.0)
        self._latest = self.default
        self._lock = threading.Lock()
        self._sub = None

    def _on_feedback_msg(self, msg):
        data = getattr(msg, "data", None)
        if data is None:
            return
        vals = list(data)
        if len(vals) < 4:
            return
        parsed = unpack_feedback_array(vals)
        # 仅在有效且有限的数据包时更新本地单调时钟戳，避免跨设备时钟偏移
        try:
            valid = all(math.isfinite(float(x)) for x in vals[:4])
        except (TypeError, ValueError):
            valid = False
        if not valid:
            return
        signed_enc, motor_rpm, linear_vel, vesc_volt, _orig_ts = parsed
        record = (signed_enc, motor_rpm, linear_vel, vesc_volt, float(self._clock()))
        with self._lock:
            self._latest = record

    def _on_odom_msg(self, msg):
        try:
            linear_vel = float(msg.twist.twist.linear.x)
        except Exception:
            return
        if not math.isfinite(linear_vel):
            return
        record = (0, 0.0, linear_vel, 0.0, float(self._clock()))
        with self._lock:
            self._latest = record

    def init(self, reset=False):
        """幂等创建 ROS1 订阅者；``reset=True`` 时先清空本地缓存。"""
        if reset:
            with self._lock:
                self._latest = self.default
        if self._sub is not None:
            return
        rospy = import_rospy()
        msgs = import_ros_msgs()
        if self.source == "feedback":
            self._sub = rospy.Subscriber(
                self.topic, msgs["Float64MultiArray"], self._on_feedback_msg, queue_size=10
            )
        else:
            self._sub = rospy.Subscriber(
                self.topic, msgs["Odometry"], self._on_odom_msg, queue_size=10
            )

    def read(self):
        """线程安全返回最新反馈 5 元组 ``(signed_enc, motor_rpm, linear_vel, vesc_volt, ts)``。"""
        with self._lock:
            return self._latest

    def close(self):
        """注销订阅者。"""
        if self._sub is not None:
            try:
                self._sub.unregister()
            except Exception:
                pass
            self._sub = None


class RosFeedbackPublisherChannel(object):
    """ROS1 反馈发布通道（供底盘控制节点发布 ``/aps/chassis_feedback``）。"""

    def __init__(self, topic=DEFAULT_FEEDBACK_TOPIC, queue_size=10):
        self.topic = str(topic) if topic else DEFAULT_FEEDBACK_TOPIC
        self.queue_size = max(1, int(queue_size))
        self.default = (0, 0.0, 0.0, 0.0, 0.0)
        self._last = self.default
        self._lock = threading.Lock()
        self._pub = None
        self._msg_cls = None

    def init(self, reset=False):
        """初始化反馈发布者；``reset=True`` 时发布一条全零初始状态。"""
        rospy = import_rospy()
        msgs = import_ros_msgs()
        self._msg_cls = msgs["Float64MultiArray"]
        if self._pub is None:
            self._pub = rospy.Publisher(self.topic, self._msg_cls, queue_size=self.queue_size)
        if reset:
            self.write(*self.default)

    def write(self, signed_encoder, motor_rpm, linear_vel, vesc_volt, ts):
        """发布一条完整底盘遥测反馈。"""
        if self._pub is None or self._msg_cls is None:
            self.init(reset=False)
        record = (
            int(signed_encoder),
            float(motor_rpm),
            float(linear_vel),
            float(vesc_volt),
            float(ts),
        )
        with self._lock:
            self._last = record
        msg = self._msg_cls(data=pack_feedback_array(*record))
        self._pub.publish(msg)

    def read(self):
        """返回本端最近一次发布的反馈记录。"""
        with self._lock:
            return self._last

    def close(self):
        """注销发布者。"""
        if self._pub is not None:
            try:
                self._pub.unregister()
            except Exception:
                pass
            self._pub = None


def create_ros_cmd_publisher(topic=DEFAULT_CMD_TOPIC,
                             queue_size=10,
                             connect_wait_s=0.5,
                             clock=time.monotonic,
                             sleeper=time.sleep):
    """创建 APS / 工具 -> 底盘 ROS1 控制指令发布通道。"""
    return RosCmdPublisherChannel(
        topic=topic,
        queue_size=queue_size,
        connect_wait_s=connect_wait_s,
        clock=clock,
        sleeper=sleeper,
    )


def create_ros_feedback_subscriber(topic=None, source="feedback", clock=time.monotonic):
    """创建底盘 -> APS / 工具 ROS1 状态反馈订阅通道。"""
    return RosFeedbackSubscriberChannel(topic=topic, source=source, clock=clock)


def create_ros_feedback_publisher(topic=DEFAULT_FEEDBACK_TOPIC, queue_size=10):
    """创建底盘 -> APS ROS1 状态反馈发布通道。"""
    return RosFeedbackPublisherChannel(topic=topic, queue_size=queue_size)
