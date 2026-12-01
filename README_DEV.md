# APS 自动泊车系统 · 开发者手册

面向改代码的人。操作步骤（怎么启动、怎么选泊车方式）看《车位识别APS泊车使用手册.pdf》，
这里只讲结构、协议、参数和标定。

---

## 1. 进程与数据流

三个业务进程必须同时运行（ROS1 模式下另需 `roscore`）：LKS → APS 沿用共享内存，**APS ↔ 底盘默认通过 ROS1 话题通信**（同时保留 `--comm shm` 应急回退）。

```text
摄像头 → LKS 车道线 ──(/dev/shm/aps_lks.dat)──┐
                                              ├─→ APS 泊车决策 ──(ROS1 /aps/chassis_cmd)──→ 底盘控制
双超声波 ─────────────────────────────────────┘                                                │
        ▲                                         (ROS1 /aps/chassis_feedback, /odom, /tf)     │
        └──────────────────────────────────────────────────────────────────────────────────────┤
                                                                                               │
                                                                                      串口 /dev/ttyTHS1
                                                                                               ▼
                                                                                      蜂鸟底盘 STM32
```

| 进程 | 文件 | 职责 | 周期 |
|---|---|---|---|
| `roscore` | ROS1 Master | 话题与参数协调（`COMM_MODE=ros1` 时由 `Makefile` 自动拉起） | 常驻 |
| LKS | `Python_4S_LKAS_20241119V1.py` | Hough 检线 → 舵角 → 写 `/dev/shm/aps_lks.dat` | 摄像头帧率 |
| APS | `Python_4S_APS_20260528V1.py` | 找车位、排动作、发布底盘控制话题并订阅反馈 | 50 ms (20 Hz) |
| 底盘 | `Python_4S_chassis_control_20251104V1.py` | ROS1 回调 → 串口帧；解析回帧发布反馈与 `/odom` + `/tf` | 10 ms 发 / 逐帧收 / 30 Hz 里程 |

启动顺序由 `Makefile` 保证：`roscore`（如需）→ LKS → 等 9 s → 底盘 → 等 4 s → APS。
前 9 秒是等摄像头曝光稳定，后 4 秒是等串口和舵机自检完成。不要缩短。

APS 启动后还有一道**启动门控**：视觉自检通过后，主线程阻塞等待终端输入 `go`，后台 `aps-start-gate-hold` 线程以 10 Hz 调 `hold_still()` 发 `[servo_center, 0, seq, ts]` 心跳；收到 `go` 并 `join` 后才进入泊车任务。`--no-start-gate`（ROS 参数 `~no_start_gate`）可跳过门控，仅用于 roslaunch/无人值守调试。

也可使用 `roslaunch`（纯 Python 标准消息，无需 `catkin_make` 编译自定义 `.msg`）：

```bash
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=$(pwd):$ROS_PACKAGE_PATH
roslaunch aps_auto_determination aps_ros1.launch
```

---

## 2. 通信协议（ROS1 主通道 + SHM 兼容通道）

### 2.1 ROS1 话题协议（默认 `--comm ros1`）

全部使用 ROS1 标准内置消息类型，避免 Melodic 下 Python 3 导入 C++ 绑定的 `tf`/`tf2_ros`/`cv_bridge` 引发 `PyInit__tf2` 崩溃。

| 话题 | 方向 | 消息类型 | 内容 / 约定 |
|---|---|---|---|
| `/aps/chassis_cmd` | APS / `probe_servo` → 底盘 | `std_msgs/Float64MultiArray` | `data = [servo_pos, motor_duty, seq, timestamp]`（兼容 2~4 元手工调试） |
| `/cmd_vel` | 外部调试/导航 → 底盘 | `geometry_msgs/Twist` | `linear.x`(m/s), `angular.z`(rad，左正右负)；仅当 `/aps/chassis_cmd` 超时后接管 |
| `/aps/chassis_feedback` | 底盘 → APS / `probe_servo` | `std_msgs/Float64MultiArray` | `data = [signed_encoder, motor_rpm, linear_vel, vesc_volt, timestamp]` |
| `/odom` | 底盘 → 外部 / APS(`--feedback-source odom`) | `nav_msgs/Odometry` | 30 Hz 阿克曼自行车模型里程计（`odom` → `base_link`） |
| `/tf` | 底盘 → RViz / 导航栈 | `tf2_msgs/TFMessage` | `odom` → `base_link` 变换（`--no-tf` 可关闭） |

**极性与心跳约定：**
- **舵机方向**：`servo < 1500`（如 `800`）为左打舵，`servo > 1500`（如 `2200`）为右打舵。为对齐 ROS REP-103 左正右负约定，`/cmd_vel` 换算与 `/odom` 积分默认 `steer_sign = -1`。
- **心跳看门狗**：底盘每收到 `/aps/chassis_cmd` 或生效的 `/cmd_vel` 回调即刷新 2.0 s（`--cmd-timeout`）超时计时器；`seq == 0` 且 `duty == 0` 仅执行零速回正不刷新心跳。APS 断联超过 2 秒，底盘自动零速回正（`--tx-rate` 默认 100 Hz，保持原版串口 RPM 下发协议）。
- **启动门控心跳**：等待 `go` 期间 `hold_still()` 持续发 `seq != 0, duty == 0`，既不会触发上述 2 s 超时，也持续刷新 `last_aps_cmd_ts`，使 `/cmd_vel` 无法接管；任务启动前心跳线程已 `join`。

### 2.2 共享内存通道（LKS 现用 & `--comm shm` 回退）

全部是定长结构体 + `flock`，**单写多读**。读失败返回安全默认值，调用方不需要判空。

| 文件 | 方向 | struct | 字段 | 用途 |
|---|---|---|---|---|
| `/dev/shm/aps_lks.dat` | LKS → APS | `=id` | `servo_pos`(800~2200), `timestamp` | **现行直道视觉舵角通道** |
| `/dev/shm/aps_lks_ext.dat` | LKS → APS | `=iifid` | `curve_servo`, `curve_valid`, `finish_y_ratio`, `finish_detected`, `timestamp` | **现行终点白线与弯道视觉扩展通道** |
| `/dev/shm/aps_cmd.dat` | APS → 底盘 | `=ifId` | `servo_pos`, `duty`, `seq`, `timestamp` | 仅 `--comm shm` 回退使用 |
| `/dev/shm/aps_feedback.dat` | 底盘 → APS | `=ifffd` | `signed_encoder`, `motor_rpm`, `linear_vel`, `vesc_volt`, `timestamp` | 仅 `--comm shm` 回退使用 |

---

## 3. 关键参数

### APS（`Python_4S_APS_20260528V1.py`）

| 常量 | 默认 | 含义 |
|---|---|---|
| `DEFAULT_DUTY` | 0.061 | 巡航基础占空比，底盘会换算成约 656 rpm |
| `DEFAULT_POSITION` | 1540 | 舵机机械直行中位（实车直行标定，可通过 `--servo-center` / `~servo_center` 覆盖） |
| `ULTRASONIC_THRESHOLD` | 42 cm | 判定为障碍物的上限（`--threshold` / `~threshold`，需高于两侧纸箱 25~37cm 且低于 50+cm 空车位与对侧墙） |
| `ULTRASONIC_MIN_VALID` | 5 cm | 低于此值视为无效读数（与 `SAFETY_STOP_CM` 对齐避免死带） |
| `SAFETY_STOP_CM` | 5 cm | **新增**：盲区内真实回波的硬停距离 |
| `DEBOUNCE_WINDOW_S` | 0.10 s | **新增**：状态确认时间窗，替代原来的"连续 2 帧" |
| `WARMUP_COUNT` | 5 | 巡航前静止预热丢弃的超声波读数数量 |
| `DEFAULT_MEDIAN_WINDOW` | 3 | 超声波驱动默认中值滤波窗（可通过 `--median-window` 调整） |
| `DEFAULT_STOP_WAIT_S` | 0.50 s | 每步起步前打舵与停稳等待时长（可通过 `--stop-wait` 调整） |
| `MIN_GAP_DURATION_S` | 0.50 s | 有效车位空档最小时长（窄缝跳过继续寻位） |
| `MIN_SLOT_LENGTH_CM` | 20 cm | 有效车位最小长度（存在有效速度反馈时生效） |
| `MAX_SEARCH_TIME_S` | 35 s | 巡航超时 |
| `MAX_SEARCH_DISTANCE_M` | 10 m | 巡航里程上限（注意第 6 节的速度换算问题） |
| `LKS_DUAL_MIN` / `MAX` / `DEFAULT_LKS_CENTER` | 1295 / 1765 / 1530 | 巡航视觉防偏与零点对称对齐：与 LKS `1530` 中位对齐消除直行右偏，`1060/2000` 丢线回正、经过空车位缺口禁内偏（`--lks-center`） |
| `CRUISE_STEER_GAIN` / `DEADBAND` / `MAX_OFFSET` | 0.75 / 10 / 200 | 巡航防摆头缩放、死区与对称最大偏舵限幅（`--cruise-steer-gain` / `--cruise-deadband` / `--cruise-max-offset`） |
| `CRUISE_SERVO_ALPHA` / `MAX_STEP` | 0.55 / 35 | 巡航舵机一阶低通与每周期(50ms)最大舵角步进（`--cruise-servo-alpha` / `--cruise-max-step`） |
| `POST_EXIT_STRAIGHT_HOLD_S` | 0.15 s | 泊出后刚切回巡航的短暂直行稳态窗，随后及时介入巡线回中（`--post-exit-straight-time`） |
| `STUCK_*` / `RECOVERY_PULSE_S` | — | **新增**：卡死检测与脱困脉冲参数 |
| `PARKING_LENGTH_THRESHOLD` | 55.0 cm | 垂直/水平车位长度分界阈值（可通过 `--length-threshold` 调整） |
| `PARKING_GAP_TIME_THRESHOLD_S` | 1.20 s | 无速度反馈时垂直/水平车位空档时长分界阈值（可通过 `--gap-time-threshold` 调整） |
| `VERTICAL_MIN_SLOT_LENGTH_CM` / `DURATION_S` | 25.0 cm / 0.55 s | 垂直车位最小长度/时长门槛（可通过 `--vertical-min-slot-length` / `--vertical-min-gap-time` 调整） |
| `SIDE_MIN_SLOT_LENGTH_CM` / `DURATION_S` | 45.0 cm / 1.05 s | 水平车位最小长度/时长门槛，跳过过渡夹缝（可通过 `--side-min-slot-length` / `--side-min-gap-time` 调整） |
| `MAX_SLOT_LENGTH_CM` / `MAX_GAP_DURATION_S` | 150.0 cm / 4.0 s | 有效车位空档上限，超过则重置为开阔路段，防止双侧自动探测时空旷对侧孤立物体误触发（`--max-slot-length` / `--max-gap-time`） |
| `INTER_SLOT_CRUISE_TIME_S` / `DISTANCE_M` | 0.8 s / 0.12 m | 第1车位泊出后进入第2车位探测前的短距过渡上限（`--inter-cruise-time` / `--inter-cruise-distance`） |
| `FINAL_CRUISE_TIME_S` | 3.0 s | 第2车位泊出后逼近终点白线的纯时间兜底上限（`--final-cruise-time`） |
| `SIDE_FIRST_TYPE_PRIOR` | 左先水平/右先垂直 | 官方赛道布局先验保护（默认开启，`--no-track-order-prior` 可关闭） |
| `NEAR_AVOID_CM` / `MAX_NEAR_ESCAPE_ATTEMPTS` | 12.0 cm / 2 次 | 巡航/终段侧向近距主动推离与极近障碍（<=5cm）短退脱困（`--near-avoid-cm` / `--max-near-escape`） |
| `FINISH_*` / `POST_FINISH_CURVE_*` / `CURVE_DUTY_OFFSET` | y>=0.78 / 0.50m / +0.012 | 终段越过白色终止实线 + 沿同侧弯道行驶 50cm（含大舵角补力与 `0.8s` 堵转断电保护） |
| `CENTER_ALIGN_*` | 38cm / 60cm / 1.5cm / 12 / ±70 | 垂直入库末步左右超声波自动居中参数（`--center-align-max-cm` / `--center-align-sum-max-cm` / `--center-align-max-offset` / `--no-center-align`） |

> 启动门控：`--no-start-gate`（ROS 参数 `~no_start_gate`）默认关闭，即默认必须输入 `go`；仅 roslaunch/无人值守调试用，比赛禁用。

### LKS（`Python_4S_LKAS_20241119V1.py`）

| 常量 | 默认 | 含义 |
|---|---|---|
| `SERVO_CENTER_TRIM` | 1530 | 视觉端的机械中位（比底盘 1500 高 30） |
| `ERR_RANGE` / `UART_UPPER` | 80 px / 2000 | 误差→舵机的线性映射端点 |
| `DEFAULT_MAX_ERROR_STEP` / `DEADBAND` / `ALPHA` | 8.0 px / 3.0 px / 0.45 | 实车巡线防摆头默认平滑参数（`--max-error-step` / `--error-deadband` / `--error-alpha`）；确认单边丢线时自动复位平滑器防拖尾左偏 |
| `DEFAULT_LANE_HALF_WIDTH_PX` | 85.0 px | 在线半宽自学习初始值：虚线断口或垂直泊出仅看到单侧车道线时按实时半宽估中继续拉回中线（`--lane-half-width` / `--no-single-lane-est`） |
| `DEFAULT_DETECT_MODE` | `auto` | 检测模式：`auto`（室外强光白帽+低饱和主检，缺失侧局部自适应 Canny 补缺）/ `white` / `canny`（`--detect-mode`） |
| `DEFAULT_TOPHAT_WIDTH` / `MIN_THRESH` / `WHITE_MAX_SAT` | 29 px / 10 / 110 | 水平白帽核宽、自适应门槛下限与 HSV 低饱和度上限（`--tophat-width` / `--tophat-min-thresh` / `--white-max-sat`），消除大面积直射反光与硬阴影边界 |
| `WHITE_HOF_THRESHOLD` / `MIN_LEN` / `MAX_GAP` | 18 / 10 / 30 | 白色虚线专用 Hough 参数（`--white-hof-threshold` / `--white-min-line-len` / `--white-max-line-gap`），防止短虚线段断检 |
| `DEFAULT_ROI_AE` / `--exposure` | `False` / 不覆盖 | 默认关闭硬件调曝；强日光导致路面像素大量饱和到 255 时可按需开启 `--roi-ae` 或手动 `--exposure` |
| `ENABLE_CLAHE` / `ENABLE_ADAPTIVE_CANNY` | True / True | ROI 局部对比度均衡与低对比度自适应 Canny 阈值 |
| `LOST_CONFIRM_FRAMES` | 5 | **新增**：同种丢线状态连续多少帧才认可 |

### 底盘与 ROS1 通信参数（`Python_4S_chassis_control_20251104V1.py` / `Python_4S_APS_20260528V1.py`）

| 参数（CLI / `~rosparam`） | 默认 | 含义 |
|---|---|---|
| `--comm` | `ros1` | 底盘通信后端：`ros1`（默认）或 `shm`（应急回退 `/dev/shm`） |
| `--cmd-topic` / `~cmd_topic` | `/aps/chassis_cmd` | APS → 底盘主控制话题（`Float64MultiArray`） |
| `--cmd-vel-topic` / `~cmd_vel_topic` | `/cmd_vel` | 标准速度兼容话题（`Twist`） |
| `--feedback-topic` / `~feedback_topic` | `/aps/chassis_feedback` | 底盘 → APS 完整遥测反馈话题（`Float64MultiArray`） |
| `--feedback-source` / `~feedback_source` | `feedback` | APS 反馈源：`feedback`（`/aps/chassis_feedback`）或 `odom`（`/odom`） |
| `--odom-topic` / `~odom_topic` | `/odom` | 底盘标准里程计发布话题（`Odometry`） |
| `--no-tf` / `~publish_tf` | 发布 (`/tf`) | 是否发布 `odom → base_link` TF 变换 |
| `--steer-sign` / `~steer_sign` | `-1` | ROS 左正右负转向极性与里程计偏航符号（实车 `servo>1500` 为右转） |
| `--wheel-base` / `~wheel_base` | `0.25` m | 底盘里程计运动学轴距 |
| `--tx-rate` / `~tx_rate` | `100.0` Hz | 串口下行发送频率（保持原版串口协议） |
| `--odom-rate` / `~odom_rate` | `30.0` Hz | `/odom` 与 `/tf` 发布频率 |
| `--cmd-timeout` / `~cmd_timeout` | `2.0` s | 控制指令看门狗超时时长，超时自动零速回正 |
| `--duty-control` / `~duty_control` | `0` | 底层串口模式：`0`=RPM 模式（默认），`1`=PD 占空比模式 |
| `--servo-center` / `~servo_center` | `1500`（`Makefile`/`launch` 透传 `1540`） | 底盘机械直行中位（统一超时回正与 `/odom` 零点） |
| `--telemetry-print-interval` / `~telemetry_print_interval` | `0.5` s（`Makefile`/`launch` 设为 `2.0` s） | 底盘串口遥测表格打印间隔，`0` 表示静默表格 |
| `--apply-trans-ratio` / `~apply_trans_ratio` | `False` | 编码器线速度除以 `TRANS_RATIO=6.287` |

命令行与 Makefile 启动示例（已移除人工选侧/定序参数，视觉就绪后直接全自动双侧探测并按实测顺序完成同侧垂直+水平泊车）：

```bash
# 1) 一键启动（默认 ROS1 模式，自动检测并启动 roscore）
make all

# 2) 应急回退旧共享内存模式
make all COMM_MODE=shm

# 3) 单节点手动覆盖示例
python3 Python_4S_LKAS_20241119V1.py --no-clahe --lost-frames 8 --center-trim 1530 --headless
python3 Python_4S_chassis_control_20251104V1.py --comm ros1 --steer-sign -1 --apply-trans-ratio
python3 Python_4S_APS_20260528V1.py --comm ros1 --final-cruise-time 3.0 --servo-center 1500 --vel-scale 1.0 --stop-wait 0.5 --median-window 3
python3 Python_4S_APS_20260528V1.py --comm ros1 --open-loop --max-slot-length 150 --max-gap-time 4.0   # 强制纯时间开环全自动双车位泊车
```

---

## 4. 两层滤波与迟滞，别搞混

- **信号层滤波**（超声波驱动内）：中值(3，可配) 去掉单帧尖峰 → 自适应低通抑制抖动。
  代价是约 100~150 ms 的跟随延迟，标定边界时要扣掉。
- **决策层迟滞**（APS 状态机）：条件连续满足 `DEBOUNCE_WINDOW_S` 才认。
  它解决的是"边界单帧抖动导致状态机来回跳"，与信号平滑是两件事。

LKS 那边同理：`LaneErrorStabilizer` 管"丢线要不要认"，`ErrorSmoother` 管"认了之后多快打过去"。

---

## 5. 标定流程

### 5.1 舵机与转向几何

```bash
make probe-servo PROBE_ARGS="--positions 800 1500 2200 --hold 3"
```

在车下用角度尺量轮胎实际转角，检查两件事：

1. `(pos - 1500) / 35` 这个换算（即 ±20° 对应 ±700）是否成立；
2. 800 和 2200 是否真的打到机械极限，若舵机在 2100 就到底，把 `MAX_POSITION` 改掉。

### 5.2 盲区与阈值

```bash
make probe-ultra PROBE_ARGS="--side right --csv right.csv"
```

贴墙缓慢靠近，记录读数开始失真的距离。若 12 cm 以下就开始乱跳，把
`ULTRASONIC_MIN_VALID` 提到 12；若地面反射频繁给 40~50 cm 的假空档，
把 `WARMUP_COUNT` 加大或降低安装高度。

### 5.3 视觉参数与室外强光排障

```bash
# 1) 实车顺手录一段室外强光测试视频，然后离线 A/B 对比新旧检测模式
make all LKAS_ARGS="--record-video logs/sunlight.mp4"
python3 tools/replay_lks.py logs/sunlight.mp4 --detect-mode canny
python3 tools/replay_lks.py logs/sunlight.mp4 --detect-mode auto

# 2) 若强日光导致路面高光截断(日志出现 ROI 过曝告警)，按需开启路面 ROI 自动压曝或固定低曝光
make all LKAS_ARGS="--roi-ae"
# 或手动指定低曝光（可用 v4l2-ctl --list-ctrls 查看摄像头支持范围）
make all LKAS_ARGS="--exposure 35 --tophat-min-thresh 8"
```

统计里"单边丢线比例"超过 20% 就先看 `ROI平均过曝占比`：
- 若**过曝占比偏高**：说明 CMOS 已把路面和白色虚线一起拉满到 `255`，应加 `--roi-ae` 或 `--exposure`，并在物理上微调镜头俯角避开天空/顶灯、加黑色卡纸遮光檐或旋转镜头前 CPL 偏振片；
- 若**过曝不高但白线偏淡**：下调 `--tophat-min-thresh`（如 `7~8`）或用 `--detect-mode white` 单独验证水平白帽虚线提取效果。

---

## 6. 已知限制（改之前先看这里）

1. **线速度换算少除减速比（默认未开启）。** `Motor._vel2duty()` 用了 `TRANS_RATIO=6.287`，
   而 `compute_linear_velocity()` 默认 `ENCODER_APPLY_TRANS_RATIO=False`。
   如果编码器读的是电机轴转速，反馈车速会偏大约 6.3 倍，导致 10 m 里程上限
   实际约 1.6 m 就触发、`parking_length_cm` 也放大约 6 倍。**实车核对后可用 `--apply-trans-ratio`
   或把 `ENCODER_APPLY_TRANS_RATIO` 置 True。**
2. **只有一档速度。** 底盘 `MIN_RPM=600` + 0.0393 占空比死区，任何非零小指令
   都会被抬到 600 rpm，低速蠕行不可控。
3. **步首停车等待。** `stop_wait_s=0.50`（可通过 `--stop-wait` 调整）在 `runModel` 每步开始及整套 `parking()` 结束时执行（步尾仅切零速不阻塞），兼顾舵机打到位与减少起步爬坡误差。
4. **车位长度仅做最小门槛防窄缝，未校验不同车型/模式上限。** `MIN_GAP_DURATION_S=0.50` / `MIN_SLOT_LENGTH_CM=20` 可过滤明显过窄缝隙，但仍需结合真实车位标定。
5. **闭环泊车依赖编码器速度标定。** `parking()` 在检测到有效车速反馈时默认启用 `distance + alpha` 闭环（并用 `max_time` 兜底），编码器无反馈或传 `--open-loop` 时自动降级为 `time` 开环；上车前建议用 1 米卷尺直行核对 `--vel-scale` 与 `--servo-center`。
6. **`Duty_control == 0` 其实是 RPM 模式**（1 才走 PD/占空比），命名与语义相反。
7. **超声波超时读数会被当成"空档"。** 驱动把无回波映射成 `max_range_cm`（400 cm），
   找车位时 400 > 30 就会被判为空车位。传感器被遮挡/线松时，可能把整段路当成车位。
   上层目前没有消费 `last_timed_out` 标志（只有极近障碍硬保护用它做排除）。

---

## 7. 离线测试与车端 ROS1 验证

### 7.1 离线单元测试（Windows / 无真车环境）

不需要车、不需要 Jetson、不需要安装 ROS1，Windows 上也能跑（用桩模块替换 `Jetson.GPIO` / `serial` / `cv2` / `rospy`）：

```bash
python -m unittest discover -s tests -v
```

当前 77 条：新增启动门 7 条全通过；另有 1 条既有失败 `test_wait_for_vision_keeps_zero_duty`（源码 `DEFAULT_POSITION=1500` vs 测试期望 1540，待确认，与启动门无关）。

覆盖：共享内存往返与损坏恢复、**ROS1 话题收发往返与 `/cmd_vel` 极性/优先级/超时保护、`/odom` + `/tf` 自行车模型积分、ROS 参数解析与禁用 `tf`/`tf2_ros`/`cv_bridge` 检查**、超声波超时映射、9B/55B 帧解析、心跳超时、左右双侧自动三段式探测（含单帧毛刺、窄夹缝过滤与超长空档防误触发重置）、四种泊车模式泊入与自动驶出（`exit_steps`）、无人工选侧的全自动同侧双车位状态机（先垂直后水平 / 先水平后垂直双顺序、沿赛道续行、结构化进度记录与严格完成校验）、时间窗去抖、双侧极近障碍硬停、卡死脱困、**启动门控（精确 go、非法/空输入拒绝、EOF 取消、等待期零速心跳、Ctrl+C 线程清理）**、LKAS 映射与丢线迟滞。

改完代码**先跑这一套**再上车。

### 7.2 车端 ROS1 联调验证步骤（Jetson Nano）

> **Melodic + Python 3.6.9 提醒**：车端需先 `source /opt/ros/melodic/setup.bash`，且确保 `python3` 可导入 `rospy` / `std_msgs` / `geometry_msgs` / `nav_msgs` / `tf2_msgs`；代码内严禁导入 `tf` / `tf2_ros` / `cv_bridge`。

1. **检查话题与反馈频率**（先起 `roscore` 与底盘节点）：
   ```bash
   source /opt/ros/melodic/setup.bash
   roscore &
   python3 Python_4S_chassis_control_20251104V1.py --comm ros1
   # 另一终端检查话题与频率：
   rostopic list
   rostopic hz /aps/chassis_feedback /odom
   rostopic echo -n 3 /aps/chassis_feedback
   ```
2. **架空车轮执行 `probe_servo` 自检**（验证舵机左右方向与 2 秒看门狗断联保护）：
   ```bash
   make probe-servo PROBE_ARGS="--positions 1500 800 1500 2200 1500 --hold 1.5"
   # 停止 probe_servo 后超过 2 秒，串口应自动切回 1500 中位 + 0 速
   ```
3. **测试标准 `/cmd_vel` 兼容通道与极性**（架空车轮，`+angular.z` 应左打舵）：
   ```bash
   rostopic pub -r 10 /cmd_vel geometry_msgs/Twist "linear: {x: 0.35}, angular: {z: 0.25}"
   ```
4. **整车全自动流程启动**：
   ```bash
   make all        # 默认 ROS1；如需退回旧通道：make all COMM_MODE=shm
   make status     # 确认 roscore / LKS / 底盘 / APS 均在运行
   ```

---

## 8. 调试工具一览

| 工具 | 用途 | 依赖 |
|---|---|---|
| `tools/probe_ultrasonic.py` | 左右超声波单点读数 | Jetson.GPIO |
| `tools/probe_servo.py` | 舵机扫角 / 电机点动（默认 ROS1，支持 `--comm shm`） | 底盘进程在跑 |
| `tools/replay_lks.py` | 视频回放跑视觉链路 | 只要有 cv2 |

三个工具都不写入生产视觉通道（`probe_servo` 会向底盘下发自检控制指令），
退出时都会下发零速回正。
