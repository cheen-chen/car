# APS 自动泊车系统（RTRC4S · Jetson Nano · ROS1）

> **一句话**：双超声波找车位、LKS 摄像头巡线、蜂鸟底盘执行，全自动完成**同侧「垂直 + 水平」两个车位**的泊入、驶出与续行，全程无需人工选侧、选顺序。

| 项目 | 内容 |
|---|---|
| 适用平台 | Jetson Nano（Ubuntu 18.04 + ROS1 Melodic + Python 3.6.9） |
| 代码快照 | 2026-11-29（APS 1894 行 / LKS 1004 行 / 底盘 1015 行） |
| 通信方式 | 默认 ROS1 话题；保留 `--comm shm` 共享内存应急回退 |
| 启动门控 | APS 启动后车辆保持静止，终端输入 `go` 才发车；`--no-start-gate` 仅供调试 |
| 离线测试 | `python -m unittest discover -s tests` → **77 个用例**（启动门 7 条全通过；1 条既有 1500/1540 失败待确认） |
| 本文定位 | 上手 + 参数 + **排错（第 8 章，泊车阶段为重点）** |
| 深度实现细节 | 见 [`README_DEV.md`](README_DEV.md)；现场操作演示见《车位识别APS泊车使用手册.pdf》 |

---

## 目录

1. [这是什么 / 不做什么](#1-这是什么--不做什么)
2. [快速开始](#2-快速开始)
3. [架构与数据流](#3-架构与数据流)
4. [泊车决策原理](#4-泊车决策原理)
5. [参数手册](#5-参数手册)
6. [标定流程](#6-标定流程)
7. [自检与测试](#7-自检与测试)
8. [**排错指南（重点：泊车阶段）**](#8-排错指南重点泊车阶段)
9. [已知限制与设计陷阱](#9-已知限制与设计陷阱)
10. [FAQ](#10-faq)
11. [修改指引](#11-修改指引)
12. [附录](#12-附录)

---

## 1. 这是什么 / 不做什么

### 1.1 一次完整任务

上电启动后，APS 先在终端等待输入 `go`，期间车辆保持静止；收到 `go` 后才**自动**完成下面 11 个阶段，中途不停车等指令：

```
① 巡航（LKS 巡线）→ ② 双侧超声波找第 1 个车位 → ③ 判定侧别 + 类型
   → ④ 泊入 → ⑤ 自动驶出 → ⑥ 沿赛道续行 1.5 s
   → ⑦ 同侧找第 2 个车位（类型必须互补）→ ⑧ 泊入 → ⑨ 自动驶出
   → ⑩ 沿赛道续行 3.0 s → ⑪ 严格校验后停车
```

最终结果：**同一侧**完成一次垂直泊车 + 一次水平（侧方）泊车，且两次都完成「泊入 → 驶出 → 续行」闭环。

### 1.2 能力清单

- 左右**双侧**超声波并行探测，自动判侧（无人工选左/右参数）
- 自动判类型：空档长度 ≥ 55 cm 判为水平车位，< 55 cm 判为垂直车位；无速度反馈时退回按空档时长（1.20 s）判定
- 四种泊车模式：`right_vertical` / `left_vertical` / `right_side` / `left_side`，左侧由右侧**严格镜像**生成
- 每个模式都带**自动驶出**序列（`exit_steps`），泊完不会把车锁死在车位里
- 闭环执行：有编码器速度反馈时按「位移 / 转角」闭环，`max_time` 兜底；无反馈自动降级为定时开环
- 三层安全：极近障碍硬停（5 cm）、卡死检测 + 反向脉冲脱困、巡航超时/超里程
- 底盘 2 s 心跳看门狗：APS 挂掉自动零速回正

### 1.3 明确不做的

| 不做 | 说明 |
|---|---|
| 路径规划 / 动态避障 | 泊车轨迹是**标定好的固定动作序列**，不是实时规划。遇到障碍只会硬停，不会绕 |
| 车位居中检测（视觉） | 只用左右超声波，垂直末步做一次 ±4.3° 的微调，没有视觉车位线识别 |
| 多层停车场 / 坡道 | 无 IMU、无坡度补偿；地面打滑会直接影响闭环精度 |
| 手动选模式 | 已移除人工选侧/定序入口，只能全自动；调试请用离线单测构造场景 |
| 倒车雷达式报警 | 超声波只做决策与硬停，不对外发布障碍物话题 |

---

## 2. 快速开始

### 2.1 硬件与依赖

| 项 | 要求 |
|---|---|
| 主控 | Jetson Nano，Ubuntu 18.04，ROS1 Melodic |
| 底盘 | 蜂鸟底盘 STM32，串口 `/dev/ttyTHS1` @ 115200 |
| 超声波 | 左右各一个 HC-SR04 类模块，BOARD 编码：左 TRIG 11 / ECHO 13，右 TRIG 31 / ECHO 33 |
| 摄像头 | USB 摄像头 `/dev/video0`，320×240 |
| Python | 3.6.9；`rospy` `std_msgs` `geometry_msgs` `nav_msgs` `tf2_msgs` `pyserial` `numpy` `opencv` `Jetson.GPIO` |

串口权限（每次重启后可能失效）：

```bash
sudo chmod 777 /dev/ttyTHS1
# 或长期方案：sudo usermod -aG dialout $USER
```

> **禁止**在代码里 `import tf` / `tf2_ros` / `cv_bridge`。Melodic 下 Python3 导入这三个 C++ 绑定会触发 `PyInit__tf2` 崩溃；本项目只用纯 Python 消息定义（`ros1_chassis_ipc.py` 已做隔离），单测里有一条用例专门守这个红线。

### 2.2 目录结构

```
antigravity-APS-auto-determination/
├── Python_4S_APS_20260528V1.py          # ★ APS 决策主控（状态机 / 探测 / 轨迹 / 安全）
├── Python_4S_LKAS_20241119V1.py         # ★ LKS 车道线检测（写 /dev/shm/aps_lks.dat）
├── Python_4S_chassis_control_20251104V1.py # ★ 底盘控制（串口 9B 下发 / 55B 回传解析）
├── Python_4S_Ultrasonic_202604v3.py     # 超声波驱动（中值 + 自适应低通 + 超时映射）
├── ros1_chassis_ipc.py                  # ROS1 通道封装（话题、消息、里程计、TF）
├── shm_ipc.py                           # 共享内存通道（mmap + flock）
├── Makefile                             # 一键启动 / 停止 / 状态 / 日志 / 自检
├── launch/aps_ros1.launch               # roslaunch 启动（纯 Python 消息，免 catkin_make）
├── tools/
│   ├── probe_servo.py                   # 舵机扫角 / 电机点动
│   ├── probe_ultrasonic.py              # 超声波单点采样（可存 CSV）
│   └── replay_lks.py                    # 视频回放跑视觉链路，离线调参
├── tests/test_aps_offline.py            # 70 个离线用例（桩替换 GPIO / serial / cv2 / rospy）
├── logs/                                # Makefile tee 出来的运行日志
├── pids/                                # 终端窗口 PID
├── README.md                            # 本文
├── README_DEV.md                        # 开发者手册（协议 / 参数 / 标定细节）
├── 车位识别APS泊车使用手册.pdf            # 现场操作手册
└── *.bak*                               # 历史备份，**不参与运行**，不要改它们
```

### 2.3 三种启动方式

#### 方式 A：`make all`（推荐，带桌面环境）

```bash
cd antigravity-APS-auto-determination
make all                       # 默认 ROS1，自动检测并拉起 roscore
make status                    # 四个进程状态
make logs                      # 尾部日志（roscore / 底盘 / APS）
make stop                      # SIGTERM 正常停止（会发停车帧）
```

启动时序由 Makefile 保证，**不要缩短**：

```
roscore（如需）→ LKS → sleep 9 s → 底盘 → sleep 4 s → APS
                  ↑ 等摄像头曝光稳定      ↑ 等串口 + 舵机自检
```

> `make all` 依赖 `gnome-terminal` 和 `wmctrl`，且需要 `DISPLAY`。SSH 无桌面环境下会失败，请用方式 B/C。

APS 启动后会在自己的终端停在 `[启动控制] 车辆保持静止，等待输入 go...`；输入 `go` 回车才开始，空行 / `Go` / `GO` / `go now` 都不会启动。

#### 方式 B：roslaunch

```bash
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=$(pwd):$ROS_PACKAGE_PATH
roslaunch aps_auto_determination aps_ros1.launch
```

注意：launch 默认 **不启动 LKS**（`launch_lks:=false`），因为视觉需要提前 9 s 起、等曝光稳定。要么先手动起 LKS，要么 `launch_lks:=true`（此时没有预热，前几秒视觉可能不稳）。

若 GPIO 需要 root：`roslaunch ... aps_prefix:="sudo -E"`。

> 启动门控需要可交互的 stdin。roslaunch 下若 stdin 不是 TTY，门控会读到 EOF 并**不启动任务**；调试时可加 `no_start_gate:=true` 跳过门控，比赛请改用方式 A/C。

#### 方式 C：三个终端手动起（最可控，排错首选）

```bash
# 终端 1：LKS
python3 Python_4S_LKAS_20241119V1.py --headless

# 终端 2：底盘（另开终端前先 source）
source /opt/ros/melodic/setup.bash
python3 Python_4S_chassis_control_20251104V1.py --comm ros1

# 终端 3：APS（出现 [启动控制] 后输入：go）
source /opt/ros/melodic/setup.bash
python3 Python_4S_APS_20260528V1.py --comm ros1
```

APS 终端出现 `[启动控制] ... 等待输入 go` 后，输入 `go` 回车才发车；车辆在此之前保持静止。

应急回退旧共享内存通道（三处都要加）：

```bash
make all COMM_MODE=shm
# 或手动：三个脚本都加 --comm shm
```

> **不要混跑**：`ros1` 与 `shm` 是两套独立通道，APS 用 ros1、底盘用 shm 时双方谁也收不到谁，表现为「车完全不动、日志一切正常」。

### 2.4 一次成功任务的日志长什么样

```text
APS 底盘通信已就绪 [ROS1 模式] | pub=/aps/chassis_cmd | sub=(feedback:/aps/chassis_feedback)
等待视觉程序启动...
视觉程序已启动，当前舵机角度: 1474
[启动控制] 车辆保持静止，等待输入 go 启动任务（仅小写 go 生效，Ctrl+C 取消）
go>
[启动控制] 收到 go，开始执行赛题任务
启动全自动双车位泊车任务（双侧自动判侧 + 不固定垂直/水平顺序）...
[任务状态] -> SEARCH_FIRST_SLOT
开始巡航探测车位（左右双侧超声波，模式: 第1车位双侧自动探测，门槛: 长度>=25.0cm / 时长>=0.55s，上限: 150.0cm / 4.00s）...
[预热过滤] 1/5  R=52.53 cm  L=51.80 cm
...
[左侧超声波] 检测到第1个障碍物边界 distance=17.23 cm，等待进入空车位
[左侧超声波] 已进入中间空车位区域 distance=49.99 cm
[左侧超声波] 检测到第2个障碍物边界 distance=13.45 cm，自动判定为左侧车位，准备泊车
[任务状态] -> RESOLVE_FIRST_SLOT
[自动判侧+第1车位确认] 目标侧别=左侧(left), 实测长度=71.7 cm, 空档耗时=3.47 s, 平均速度=0.206 m/s | 识别类型=side | 第1模式=左侧侧方停车 (left_side) | 同侧锁定第2模式=左侧垂直泊车 (left_vertical)
[任务状态] -> PARK_IN_FIRST_SLOT
>>> 执行泊车: 左侧侧方停车 (left_side) [里程+转角闭环]
---------- step 1 (pos=1500, duty=0.061) ----------
达到目标位移: 0.12m (累计=0.12m, 耗时=0.92s, 速度=0.187 m/s)
...
[任务进度] 第1车位 (left_side) 泊入+驶出+续行已完成 | 已完成=['side'] | 待完成=['vertical']
[任务状态] -> SEARCH_SECOND_SLOT
...
[任务状态] -> MISSION_COMPLETE
双车位泊车任务全部完成 | 自动识别侧别=left | 顺序=left_side -> left_vertical | 状态流转=... | 已停车
```

判断「跑通了」只看三点：APS 日志出现 `MISSION_COMPLETE` 与 `双车位泊车任务全部完成`，底盘终端最后出现 `desired=0.0 ... sent=0`。

### 2.5 停止

| 操作 | 效果 |
|---|---|
| `Ctrl+C`（APS 终端） | 捕获 `KeyboardInterrupt` → 零速回正 → 关闭 ROS 节点 |
| `make stop` | 发 `SIGTERM`，三个脚本各自走安全退出 |
| `make kill-all` | 发 `SIGKILL`，**来不及发停车帧**；且底盘看门狗随进程一起被杀，STM32 可能保持最后一条指令。仅在其他方式都失效时用，用完立即拍急停/断使能 |

> 等待 `go` 期间同样支持 `Ctrl+C` / `make stop`：门控在 `try` 内，会先停心跳线程，再走原有零速回正与退出流程。

> 正常流程不要直接断电：先停 APS，再停底盘，最后停 LKS。紧急情况（车辆失控、即将撞人）直接拍急停或断电，不要等软件。

### 2.6 哪些文件不要动 / 不要提交

| 文件 / 目录 | 说明 | 处理 |
|---|---|---|
| `*.bak`、`*.bak_20261117`、`Makefile.bak*` | 历史备份（`deadprog`/`min05`/`min10`/`print` 等实验版本） | 不参与运行，**不要改**，排错时别看错文件 |
| `__pycache__/` | Python 字节码缓存 | 可删，会自动重建 |
| `logs/` | Makefile `tee` 出来的运行日志 | 可清理，但排错时先保留现场 |
| `pids/` | 终端窗口 PID | `make clean` 会删 |
| `/dev/shm/aps_lks.dat`、`aps_cmd.dat`、`aps_feedback.dat` | 共享内存文件 | `make clean` 清理；异常残留会导致首帧舵角/时间戳是上次的 |

> 从旧版本升级后如果出现「首帧舵角/时间戳是上次的」，先 `make clean` 再启动（LKS 正常启动时会重置 `aps_lks.dat`，LKS 没起时才容易读到残留）。

---

## 3. 架构与数据流

### 3.1 进程与职责

| 进程 | 文件 | 职责 | 周期 |
|---|---|---|---|
| `roscore` | ROS1 Master | 话题协调；`COMM_MODE=ros1` 时由 Makefile 自动拉起 | 常驻 |
| LKS | `Python_4S_LKAS_20241119V1.py` | 白帽/Canny 检线 → 偏差 → 舵角 → 写 `/dev/shm/aps_lks.dat` | 摄像头帧率（未限速） |
| APS | `Python_4S_APS_20260528V1.py` | 读视觉 + 双超声 → 找车位 → 排动作 → 发 `/aps/chassis_cmd` | 50 ms（20 Hz） |
| 底盘 | `Python_4S_chassis_control_20251104V1.py` | 订阅指令 → 串口 9 字节帧；解析 55 字节回帧 → 发布反馈/里程计 | 100 Hz 发 / 逐帧收 / 30 Hz 里程 |

### 3.2 数据流

```text
[摄像头 320×240] ──▶ [LKS 车道线检测] ──/dev/shm/aps_lks.dat (servo,ts)──┐
                                                                         │
[左超声 GPIO 11/13] ─────────────────────────────────────────────────────┼──▶ [APS 决策主控]
[右超声 GPIO 31/33] ─────────────────────────────────────────────────────┘         │
                                                                                   │ /aps/chassis_cmd
                                                                                   │ [servo,duty,seq,ts]
                                                                                   ▼
                                                                            [底盘控制] ──9B 串口帧──▶ [蜂鸟 STM32]
                                                                                   ▲                    @/dev/ttyTHS1
                                                                                   │                    │
                                                                                   └──── 55B 回帧 ───────┘
                                                                                   │
                                                          /aps/chassis_feedback ──▶ [APS]
                                                          /odom + /tf (30 Hz) ────▶ 外部/RViz
```

### 3.3 通道清单

**ROS1 话题（默认）**

| 话题 | 方向 | 类型 | 内容 |
|---|---|---|---|
| `/aps/chassis_cmd` | APS → 底盘 | `std_msgs/Float64MultiArray` | `[servo_pos, motor_duty, seq, timestamp]`，兼容 2~4 元手工调试 |
| `/cmd_vel` | 外部 → 底盘 | `geometry_msgs/Twist` | `linear.x`(m/s)、`angular.z`(rad，左正右负)；仅当 `/aps/chassis_cmd` 静默 2 s 后接管 |
| `/aps/chassis_feedback` | 底盘 → APS | `std_msgs/Float64MultiArray` | `[signed_encoder, motor_rpm, linear_vel, vesc_volt, timestamp]` |
| `/odom` | 底盘 → 外部 | `nav_msgs/Odometry` | 30 Hz 阿克曼自行车模型积分 |
| `/tf` | 底盘 → RViz | `tf2_msgs/TFMessage` | `odom → base_link`，`--no-tf` 可关 |

**共享内存（LKS 现用 + `--comm shm` 回退）**

| 文件 | 方向 | struct | 字段 |
|---|---|---|---|
| `/dev/shm/aps_lks.dat` | LKS → APS | `=id` | `servo_pos`(800~2200), `timestamp` |
| `/dev/shm/aps_cmd.dat` | APS → 底盘 | `=ifId` | `servo_pos, duty, seq, timestamp` |
| `/dev/shm/aps_feedback.dat` | 底盘 → APS | `=ifffd` | `signed_encoder, motor_rpm, linear_vel, vesc_volt, timestamp` |

单写多读 + `flock`；读失败返回安全默认值，调用方不需判空。LKS 的时间戳用 `time.monotonic()`，APS 也在同一台机器上比较，跨机器部署会失效。

### 3.4 为什么启动顺序是 9 s + 4 s

| 等待 | 原因 | 缩短的后果 |
|---|---|---|
| LKS 后 9 s | USB 摄像头自动曝光收敛，前几秒画面过暗/过曝，白线检不出 | 起步就单边丢线，车往一边偏 |
| 底盘后 4 s | 串口打开 + 舵机自检 + 首帧回传 | 底盘可能还没开出串口，APS 前几秒的指令无人消费，表现为车不动、反馈时间戳不刷新 |

APS 自己还有一层保护：`wait_for_vision_startup()` 最多等 **15 s**（30 次 × 0.5 s）确认 `/dev/shm/aps_lks.dat` 时间戳在刷新；超时只打印 `警告：视觉程序可能未启动，继续执行...`，**不会阻止任务**。

视觉自检通过后、任务启动前还有一道**启动门控**：主线程阻塞在 `go>` 输入，后台 `aps-start-gate-hold` 线程以 10 Hz 调 `hold_still()` 发「零速 + 中位 + 递增 seq」心跳。这样既不让底盘 2 s 看门狗进入超时，也不给 `/cmd_vel` 留接管窗口；`go` 一到立即进入任务，不会再多等 15 s。

---

## 4. 泊车决策原理

> 理解这一章，第 8 章的排错才有依据：**绝大多数「泊歪了」不是代码 bug，而是探测门槛或标定与实际场地不匹配。**

### 4.1 三段式车位探测（每侧一个独立状态机）

```
SEEK_FIRST_OBSTACLE ──(5 < 距离 ≤ 42cm 且持续 0.1s)──▶ SEEK_SLOT_GAP
        ▲                                              │
        │                                   (距离 > 42cm 且持续 0.1s)
        │                                              ▼
        └──(空档 > 150cm 或 > 4s，视为开阔路段)── SEEK_SECOND_OBSTACLE
                                                       │
                                          (再次 ≤42cm 且持续 0.1s)
                                                       ▼
                                              校验空档长度/时长
                                              ├─ 过窄 → 回到 SEEK_SLOT_GAP（以当前障碍为新起点）
                                              └─ 合格 → 输出 slot_info，立即停车
```

关键点：

- `42 cm` 是 `--threshold` 默认值。它必须**大于纸箱到车的侧向距离（约 25~37 cm）**，又**小于空车位对侧墙（50 cm 以上）**。
- `0.1 s` 是时间窗去抖，不是「连续 2 帧」。循环频率变化时行为不变。
- 空档上限：有速度反馈时按**长度 150 cm**，无反馈时按**时长 4 s**。超过就 `空档过长重置`，防止空旷路段被误判成车位。
- 双侧同时满足时按确定性优先级选：**更早进入空档的一侧**；完全同帧则**障碍更近的一侧**。

### 4.2 类型判定

```python
if 平均速度 > 0.05 m/s and 估算长度 > 0:
    类型 = "side" if 长度 >= 55cm else "vertical"
else:
    类型 = "side" if 空档时长 >= 1.20s else "vertical"
```

估算长度 = 空档期间的平均车速 × 空档时长。**没有横向深度信息**，所以「长度」只是车沿赛道方向量到的开口宽度，不代表车位有多深。

### 4.3 双车位任务状态机

```
SEARCH_FIRST_SLOT → RESOLVE_FIRST_SLOT → PARK_IN_FIRST_SLOT → EXIT_FIRST_SLOT
→ CRUISE_AFTER_FIRST_SLOT → SEARCH_SECOND_SLOT → RESOLVE_SECOND_SLOT
→ PARK_IN_SECOND_SLOT → EXIT_SECOND_SLOT → CRUISE_AFTER_SECOND_SLOT
→ VERIFY_COMPLETION → MISSION_COMPLETE
```

要点：

1. 第 1 个车位决定**侧别**，之后全程锁定同侧（第 2 次寻位只信该侧 tracker，但**双侧超声仍然防撞**）。
2. 第 2 个车位的**类型强制互补**：第 1 个是垂直，第 2 个必须按水平执行；实测类型不符只打印提示，不改变模式。
3. 第 1 次寻位门槛用 `vertical` 的宽松值（25 cm / 0.55 s），因为此时还不知道类型；第 2 次寻位用**待完成类型**的门槛（如 `side` 用 45 cm / 1.05 s），用来跳过两个车位之间的过渡夹缝。
4. `VERIFY_COMPLETION` 是严格校验：2 条记录、类型不重复、每个类型 `detected/parked_in/exited/resumed_cruise` 全为真、每条记录的 `cruise_frames > 0`。少一项就抛 `ParkingMissionIncompleteError`。

### 4.4 泊车轨迹表（默认值，右侧）

> 左侧 = 右侧的**完全镜像**：`steer_offset` 取反、描述左右互换。`pos = servo_center + steer_offset`，默认 `servo_center=1540`。

**垂直泊车（`right_vertical`）— 车尾入库**

| 步 | 动作 | 舵角偏移 | 占空比 | 闭环目标 | 兜底时间 |
|---|---|---|---|---|---|
| 1 | 直行倒车回退 | 中位 | −0.071 | 0.46 m | 1.7 s |
| 2 | 左打舵前进（摆头） | −700 | +0.061 | 38° | 1.6 s |
| 3 | 右打舵倒车（入位） | +600 | −0.071 | 38° | 2.1 s |
| 4 | 回正倒车入库 | 中位 | −0.071 | 0.20 m + 超声居中 | 0.9 s |

**垂直驶出（`right_vertical` exit）**

| 步 | 动作 | 舵角偏移 | 占空比 | 闭环目标 |
|---|---|---|---|---|
| 1 | 直行前进至库口 | 中位 | +0.061 | 0.18 m |
| 2 | 右打舵前进斜出 | +600 | +0.061 | 36° |
| 3 | 左打舵倒车回正 | −700 | −0.071 | 38° |

**水平/侧方泊车（`right_side`）— 车头入库**

| 步 | 动作 | 舵角偏移 | 占空比 | 闭环目标 |
|---|---|---|---|---|
| 1 | 直行微调前移 | 中位 | +0.061 | 0.12 m |
| 2 | 右打舵倒车 | +700 | −0.061 | 32° |
| 3 | 回正倒车 | 中位 | −0.061 | 0.10 m |
| 4 | 左打舵倒车 | −700 | −0.061 | 25° |
| 5 | 右打舵前进（摆正车头） | +700 | +0.061 | 5° |

**水平驶出（`right_side` exit）**

| 步 | 动作 | 舵角偏移 | 占空比 | 闭环目标 |
|---|---|---|---|---|
| 1 | 直行倒车留出前距 | 中位 | −0.061 | 0.10 m |
| 2 | 左打舵前进驶出 | −700 | +0.061 | 30° |
| 3 | 回正前进脱库 | 中位 | +0.061 | 0.12 m |
| 4 | 右打舵前进回正入轨 | +700 | +0.061 | 30° |

> `alpha` 不是「舵角」，而是**累计航向变化量**：由实测车速与目标舵角积分得到（`ω = v·tan(δ)/L`，`L=0.25 m`）。所以同样的 `alpha`，在电量足、地面抓地好时转得多，在打滑或电压低时转得少。

### 4.5 闭环 / 开环怎么切换

```python
use_closed_loop = self.closed_loop and self._ever_moved
```

`_ever_moved` 只有在**曾经读到过 |v| > 0.05 m/s** 时才为真。因此：

| 情况 | 行为 | 日志特征 |
|---|---|---|
| 编码器正常 | 位移/转角闭环，`max_time = max(2.0, 步时×2.2)` 兜底 | `[里程+转角闭环]` + `达到目标位移/转角` |
| 编码器全程无速度 | 自动降级纯时间开环 | `[定时开环]` + `达到目标时间` |
| 显式 `--open-loop` | 强制纯时间开环 | 同上 |
| 中途编码器掉线 | 仍按闭环跑，速度=0 导致走满 `max_time` | `[闭环兜底超时]` |

### 4.6 安全保护分层

| 层 | 触发条件 | 行为 | 日志/异常 |
|---|---|---|---|
| 极近障碍硬停 | 有效回波 `0 < d ≤ 5 cm` 持续 0.1 s | 立即零速 + 回正，终止任务 | `[安全退出] X侧超声波检测到极近障碍 4.1 cm（硬停阈值 5.0 cm），已停车` → `SafetyStopError` |
| 卡死脱困 | 曾测到车速、指令非零、起步 0.6 s 后速度仍 < 0.02 m/s 持续 0.6 s | 反向脉冲 0.35 s 后重试；单步最多 2 次 | `[脱困] ... 第 1/2 次反向脉冲`；超限 → `ParkingStuckError` |
| 巡航超时 | 找车位 > 35 s 或 > 10 m | 零速停车 | `ParkingTimeoutError` |
| 底盘看门狗 | 2.0 s 收不到任何有效指令 | 零速 + 舵机回 1500 | 底盘侧 `[安全保护] ...控制指令超时，已自动停车并回正舵机` |

> 卡死检测的盲区：它**只信编码器**。轮子打滑空转时编码器有速度，检测不到「车没动」；反过来编码器线松了（恒 0）会让 `_ever_moved=False`，整套卡死检测直接关闭。

---

## 5. 参数手册

> 参数有三条生效路径，优先级：**命令行 > ROS 私有参数 `~param` > 代码默认值**。
> ⚠️ 只有 `__main__` 里显式 `resolve_ros_param` 的参数才支持 rosparam 覆盖，其余**只能走命令行**（见 5.4）。

### 5.1 APS 主控参数

| 参数 | 默认 | 含义 | 什么时候改 |
|---|---|---|---|
| `--comm` | `ros1` | 通信后端 `ros1`/`shm` | ROS 环境坏了应急 |
| `--duty` | 0.061 | 巡航/泊车基础占空比（底盘换算约 656 rpm） | 整体太快/太慢 |
| `--servo-center` | 1540 | 机械直行中位 | **直行跑偏第一嫌疑** |
| `--lks-center` | 1530 | 视觉端中位参考（与 LKS `--center-trim` 对齐） | 换摄像头/改 LKS 中位后 |
| `--vel-scale` | 1.0 | 编码器线速度比例 | 1 m 直行实测校正 |
| `--stop-wait` | 0.5 | 每步起步前停稳等待（s） | 舵机慢可加到 0.6~0.7 |
| `--median-window` | 3 | 超声波中值窗 | 单帧尖峰多可加到 5（延迟↑） |
| `--threshold` | 42.0 | 障碍判定上限（cm） | **找车位第一嫌疑** |
| `--min-valid` | 5.0 | 有效障碍下限（cm） | 近距离读数乱跳时与 `--safety-stop` 一起提高（两者保持相等，避免死带） |
| `--safety-stop` | 5.0 | 极近硬停距离（cm） | 不建议低于 5 |
| `--debounce` | 0.10 | 状态确认时间窗（s） | 边界抖动多可加到 0.15~0.2 |
| `--min-gap-time` | 0.5 | 空档基础最小时长（s） | 车速快导致窄车位被滤掉时降低 |
| `--min-slot-length` | 20.0 | 空档基础最小长度（cm） | 同上 |
| `--length-threshold` | 55.0 | 垂直/水平判定分界（cm） | 车位尺寸与默认不同 |
| `--gap-time-threshold` | 1.20 | 无速度反馈时的类型分界（s） | 开环调试时 |
| `--vertical-min-slot-length` | 25.0 | 垂直车位最小长度（cm） | 窄车位进不去/误判 |
| `--vertical-min-gap-time` | 0.55 | 垂直车位最小时长（s，仅开环） | 开环调试 |
| `--side-min-slot-length` | 45.0 | 水平车位最小长度（cm） | 跳过过渡夹缝 |
| `--side-min-gap-time` | 1.05 | 水平车位最小时长（s，仅开环） | 开环调试 |
| `--max-slot-length` | 150.0 | 空档上限（cm），0=禁用 | 大车位被当开阔路段时加大 |
| `--max-gap-time` | 4.0 | 空档上限（s，仅无速度反馈） | 同上 |
| `--max-search-time` | 35.0 | 找车位超时（s） | 场地长可加大 |
| `--max-search-distance` | 10.0 | 找车位里程上限（m） | 注意第 9.1 条速度换算 |
| `--inter-cruise-time` | 1.5 | 第 1 车位驶出后过渡巡航（s） | 第 2 车位寻位开始得太早/太晚时微调 |
| `--final-cruise-time` | 3.0 | 第 2 车位驶出后终段巡航（s） | 演示需要 |
| `--open-loop` | 关 | 强制纯时间开环 | 编码器故障应急 |
| `--no-cruise-guard` | 关 | 关闭巡航转向保护 | 不建议 |
| `--cruise-steer-gain` | 0.75 | 巡线纠偏缩放（0~1.5） | 摆头→调小 |
| `--cruise-deadband` | 10 | 巡航舵机死区 | 小幅来回打舵→加大 |
| `--cruise-max-offset` | 200 | 巡航单侧最大偏舵 | 弯道跟不上→加大 |
| `--cruise-servo-alpha` | 0.55 | 巡航舵机低通 | 摆头→调小 |
| `--cruise-max-step` | 35 | 每 50 ms 最大舵角步进 | 摆头→调小 |
| `--post-exit-straight-time` | 0.15 | 泊出后强制直行（s） | 泊出瞬间甩头→加大 |
| `--no-center-align` | 关 | 关闭垂直末步超声居中 | 末步来回摆→关掉 |
| `--no-start-gate` | 关（未传入） | 跳过启动门控，直接执行任务 | 仅 roslaunch/无人值守调试；**比赛禁用** |
| `--feedback-source` | `feedback` | 反馈源 `feedback`/`odom` | `/aps/chassis_feedback` 不通时用 `odom` |
| `--cmd-topic` / `--feedback-topic` | `/aps/chassis_cmd` / 自动 | 话题重映射 | 多车共存 |
| `--ros-connect-wait` | 1.0 | 建连等待（s） | 底盘启动慢可加到 2.0 |

### 5.2 底盘参数

| 参数 | 默认 | 含义 |
|---|---|---|
| `--port` / `--baud` | `/dev/ttyTHS1` / 115200 | 串口 |
| `--tx-rate` | 100.0 | 串口下发频率（Hz） |
| `--odom-rate` | 30.0 | `/odom`、`/tf` 频率 |
| `--cmd-timeout` | 2.0 | 心跳超时（s），超时零速回正 |
| `--duty-control` | 0 | **0=RPM 模式（默认），1=PD 占空比模式**（命名与直觉相反） |
| `--steer-sign` | −1 | ROS 左正右负 ↔ 实车 `servo>1500` 右转 |
| `--wheel-base` | 0.25 | 里程计轴距（m） |
| `--apply-trans-ratio` | 关 | 编码器线速度除以 6.287（编码器在电机轴端时才开） |
| `--no-tf` | 关 | 不发布 `/tf` |
| `--verbose` | 关 | 每帧打印 55 字节遥测表 |

### 5.3 LKS 参数

| 参数 | 默认 | 含义 |
|---|---|---|
| `--camera` | 0 | 摄像头编号 |
| `--headless` | 关 | 无 GUI（车端必开） |
| `--center-trim` | 1530 | 视觉直行中位 |
| `--detect-mode` | `auto` | `auto`/`white`/`canny` |
| `--tophat-width` | 29 | 白帽核宽（奇数，需大于线宽、小于光斑） |
| `--tophat-min-thresh` | 10 | 白帽门槛，淡白线可降到 7~8 |
| `--white-max-sat` | 110 | HSV 饱和度上限（滤彩色杂物） |
| `--white-hof-threshold` / `--white-min-line-len` / `--white-max-line-gap` | 18 / 10 / 30 | 白线专用 Hough |
| `--lost-frames` | 5 | 单边丢线确认帧数 |
| `--max-error-step` | 8.0 | 单帧最大偏差变化（px） |
| `--error-deadband` | 3.0 | 偏差死区（px） |
| `--error-alpha` | 0.45 | 偏差低通 |
| `--lane-half-width` | 85.0 | 单线估中初始半宽（px） |
| `--no-single-lane-est` | 关 | 关闭单线估中 |
| `--no-clahe` / `--no-adaptive-canny` | 关 | 关闭对应增强 |
| `--exposure` / `--brightness` / `--gain` / `--contrast` | 不覆盖 | 手动相机参数 |
| `--roi-ae` | 关 | 路面 ROI 自动压曝 |
| `--record-video` | 无 | 录制原始视频供 `replay_lks.py` 回放 |

### 5.4 哪些参数支持 rosparam

APS 只有以下参数会被 `~param` 覆盖（其余写了也没用）：

```
cmd_topic  feedback_topic  feedback_source  ros_connect_wait
duty  servo_center  vel_scale  stop_wait  median_window  open_loop
inter_cruise_time  final_cruise_time
cruise_steer_gain  cruise_deadband  cruise_max_offset  cruise_servo_alpha  cruise_max_step
post_exit_straight_time  lks_center  threshold
```

底盘支持：`port baud apply_trans_ratio verbose cmd_topic cmd_vel_topic feedback_topic odom_topic publish_tf steer_sign wheel_base tx_rate odom_rate cmd_timeout duty_control`。

**不支持 rosparam 的（只能命令行）**：`max-slot-length / max-gap-time / length-threshold / gap-time-threshold / vertical-* / side-* / min-gap-time / min-slot-length / safety-stop / min-valid / debounce / max-search-* / no-center-align / no-cruise-guard`。

> 这条踩过坑：在 launch 里加 `<param name="max_slot_length" .../>` 是**无效**的，因为代码没去读。

### 5.5 Makefile 变量

| 变量 | 默认 | 说明 |
|---|---|---|
| `COMM_MODE` | `ros1` | `ros1` / `shm` |
| `ROS_SETUP` | `/opt/ros/melodic/setup.bash` | 找不到时自动回退 noetic |
| `ROS_MASTER_URI` | `http://localhost:11311` | 多机部署改这里 |
| `LKAS_ARGS` / `CHASSIS_ARGS` / `APS_ARGS` | 空 | 追加给对应进程 |
| `PROBE_ARGS` | 空 | 给 `probe-ultra` / `probe-servo` |
| `VIDEO` / `REPLAY_ARGS` | 空 | 给 `make replay` |

示例：

```bash
make all APS_ARGS="--servo-center 1500 --vel-scale 1.0 --stop-wait 0.5"
make all LKAS_ARGS="--record-video logs/sunlight.mp4"
make probe-servo PROBE_ARGS="--positions 800 1500 2200 --hold 3"
```

---

## 6. 标定流程

> 顺序不能反：**中位 → 速度 → 舵角 → 车位门槛 → 轨迹**。前一项没标好，后面调什么都是玄学。

### 6.1 舵机机械中位（直行不偏）

```bash
make probe-servo PROBE_ARGS="--positions 1500 1520 1540 1560 --hold 2"
```

架空车轮看前轮是否正、落地直行 3 m 看跑偏方向：

- 往**左**偏 → 中位偏小 → 加大 `--servo-center`
- 往**右**偏 → 中位偏大 → 减小

> 系统里有三个中位：LKS `1530`、APS `1540`、底盘 `1500`（仅超时回正用）。**直行偏只调 APS `--servo-center`**；改 LKS 中位要同步改 `--lks-center`。

### 6.2 速度标定（1 m 卷尺）

让车**只直行不打舵**跑固定 3 s，同时读底盘里程计：

```bash
# 终端 1：落地直行（占空比 0.061，舵机保持中位）
make probe-servo PROBE_ARGS="--positions 1500 --duty 0.061 --hold 3"

# 终端 2：读里程计积分位移
rostopic echo -p /odom/pose/pose/position/x
```

```
vel_scale = 卷尺实测位移 D / odom 积分里程 X
```

例：实际走了 0.60 m，`/odom` 只积到 0.20 m → `--vel-scale 3.0`（编码器读数偏小 3 倍）。

> 注意 `--vel-scale` 只影响 APS 自己读反馈，不影响底盘发布的 `/odom`。所以拿 `/odom` 当参照物是干净的。
> 若差 6 倍左右，先看第 9.1 条（传动比），不要用 `--vel-scale 6.287` 硬凑。

### 6.3 舵角与转向几何

```bash
make probe-servo PROBE_ARGS="--positions 800 1500 2200 --hold 3"
```

用角度尺量轮胎：

1. `(pos − 1500) / 35` 是否等于实际角度（±700 对应 ±20°）；
2. 800/2200 是否真到机械极限（若 2100 就到底，改底盘 `MAX_POSITION`）。

### 6.4 超声波盲区与阈值

```bash
make probe-ultra PROBE_ARGS="--side right --csv right.csv"
```

| 观察 | 结论 | 调整 |
|---|---|---|
| 12 cm 以下读数乱跳 | 盲区偏大 | 两者一起调：`--min-valid 12` **且** `--safety-stop 12`（只调一个会在 5~12 cm 之间留死带） |
| 空车位里频繁读到 40~50 cm | 地面/对侧反射 | 加 `--threshold` 余量、调整安装高度/角度 |
| 纸箱读到 52 cm 而不是 30 cm | 车没贴边或探头偏 | 先改机械安装，再考虑 `--threshold` |
| 读数恒 400 cm | 无回波超时（线松/坏） | 查线；见 9.7 |

### 6.5 纸箱场地布置建议

| 车位类型 | 开口宽度（沿赛道） | 说明 |
|---|---|---|
| 垂直 | 25~55 cm | < 25 cm 会被 `vertical-min-slot-length` 滤掉 |
| 水平 | 55~150 cm | > 150 cm 会被 `max-slot-length` 当开阔路段 |
| 箱体到车侧 | 25~37 cm | 必须 < `--threshold 42` |
| 空车位对侧 | > 50 cm | 必须 > `--threshold`，否则对侧墙会被当障碍 |

---

## 7. 自检与测试

### 7.1 离线单测（无车、无 ROS、Windows 可跑）

```bash
python -m unittest discover -s tests -v
# 当前基线：Ran 77 tests（新增启动门 7 条通过）
# 另有 1 条既有失败：test_wait_for_vision_keeps_zero_duty
#   （源码 DEFAULT_POSITION=1500 vs 测试期望 1540，待确认，与启动门无关）
```

覆盖范围（挑重点）：

- 共享内存往返 / 文件损坏恢复 / 默认值
- ROS1 话题收发、`/cmd_vel` 极性/优先级/2 s 超时、`/odom` + `/tf` 自行车模型积分
- ROS 参数解析、`strip_ros_args`、**禁止导入 `tf`/`tf2_ros`/`cv_bridge`** 的红线检查
- 超声波超时映射 400 cm、中值窗抗尖峰
- 9 字节控制帧 / 55 字节回传帧解析、心跳超时
- 三段式探测：单帧毛刺、窄夹缝过滤、超长空档重置、双侧同帧仲裁
- 四种泊车模式泊入 + 四种驶出（开环 + 闭环）
- 双车位全自动：4 种侧别/顺序组合、过渡夹缝跳过、第 2 车位类型强制互补、严格完成校验
- 时间窗去抖、极近障碍硬停、卡死脱困、超声居中
- 启动门控：仅精确小写 `go`、空/非法输入拒绝、EOF 取消、等待期零速心跳、Ctrl+C 线程清理
- LKAS 映射、丢线迟滞、强光检测模式参数

**改完代码先跑这一套再上车。**

### 7.2 车端 ROS1 联调清单

```bash
# 1) 话题与频率
source /opt/ros/melodic/setup.bash
rostopic list
rostopic hz /aps/chassis_feedback /odom          # 期望 ~30 Hz
rostopic echo -n 3 /aps/chassis_feedback         # 5 元数组，vel 合理

# 2) 架空轮验舵机方向 + 看门狗
make probe-servo PROBE_ARGS="--positions 1500 800 1500 2200 1500 --hold 1.5"
# 停掉 probe 后 >2 s，串口应自动回 1500 + 零速

# 3) 标准 /cmd_vel 极性（+angular.z 应左打舵）
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist "linear: {x: 0.35}, angular: {z: 0.25}"

# 4) 整车
make all && make status
```

### 7.3 调试工具

| 工具 | 用途 | 依赖 |
|---|---|---|
| `tools/probe_ultrasonic.py` | 左右单点读数，CSV 采样，含 TIMEOUT 标记 | Jetson.GPIO |
| `tools/probe_servo.py` | 舵机扫角 / 电机点动 | 底盘进程在跑 |
| `tools/replay_lks.py` | 视频回放跑视觉链路，A/B 对比参数 | 只要 cv2 |

```bash
python3 tools/replay_lks.py logs/sunlight.mp4 --detect-mode auto --show
python3 tools/replay_lks.py logs/sunlight.mp4 --detect-mode canny --out logs/canny.mp4
```

三个工具都不写入生产视觉通道；`probe_servo` 会下发真实控制指令，退出时自动零速回正。

---

## 8. 排错指南（重点：泊车阶段）

> 排错总原则：**先分层，再定位，最后才动参数**。
> 分层顺序：`通信（话题/串口）→ 传感（超声/视觉）→ 决策（找位/判型）→ 执行（轨迹/底盘）`。
> 90% 的「泊车失败」在日志里已经写清楚了，只是没按顺序读。

### 8.0 30 秒定位：车停在哪一步

按顺序看最后几条日志：

```bash
grep -nE "任务状态|执行动作|---------- step|安全退出|脱困|警告" logs/aps.log | tail -20
```

| 最后看到 | 说明停在哪 | 跳到 |
|---|---|---|
| `开始巡航探测车位` 之后一直 `SEEK_FIRST_OBSTACLE` | 找不到第 1 个障碍 | [8.3](#83-找车位阶段巡航探测) |
| `空档过窄忽略` / `空档过长重置` 反复出现 | 车位门槛不匹配 | [8.3](#83-找车位阶段巡航探测) |
| `[安全退出] 巡航寻找车位超过最大时长` | 35 s 超时 | [8.3](#83-找车位阶段巡航探测) |
| `RESOLVE_FIRST_SLOT` 后报 `侧别无效` | 探测结果异常 | [8.3](#83-找车位阶段巡航探测) |
| `PARK_IN_FIRST_SLOT` + `---------- step N` | 泊入执行中 | [8.4](#84-泊入执行阶段核心) |
| `[安全退出] ... 极近障碍` | 硬停保护 | [8.4](#84-泊入执行阶段核心) |
| `EXIT_FIRST_SLOT` | 驶出中 | [8.5](#85-驶出阶段) |
| `CRUISE_AFTER_FIRST_SLOT` | 续行中 | [8.6](#86-双车位任务与续行) |
| `SEARCH_SECOND_SLOT` | 第 2 车位寻位 | [8.6](#86-双车位任务与续行) |
| `VERIFY_COMPLETION` 报 `未完成/重复/状态未闭环` | 完成校验失败 | [8.6](#86-双车位任务与续行) |

### 8.1 先做 5 分钟静态自检（不要直接上车跑）

```bash
make status                                   # 四个进程都在？
rostopic hz /aps/chassis_feedback             # ~30 Hz？
make probe-ultra PROBE_ARGS="--seconds 5"     # 左右读数稳定、无 TIMEOUT？
make probe-servo PROBE_ARGS="--positions 800 1500 2200 --hold 1"   # 方向对？
```

| 检查项 | 通过标准 | 不通过 |
|---|---|---|
| 进程 | roscore/LKS/底盘/APS 全 ✓ | 见 [8.2](#82-启动阶段) |
| 反馈频率 | 25~35 Hz，`vel` 有正负 | 见 [8.7](#87-底盘与通信) |
| 超声波 | 静止时抖动 < 2 cm，无连续 TIMEOUT | 见 [8.3](#83-找车位阶段巡航探测) |
| 舵机 | 800 左、1500 直、2200 右 | 见 [8.4](#84-泊入执行阶段核心) |
| 直行 | 3 m 偏移 < 10 cm | 见 [6.1](#61-舵机机械中位直行不偏) |

### 8.2 启动阶段

| 现象 | 日志/报错 | 原因 | 处置 |
|---|---|---|---|
| `make all` 一闪而过 | `gnome-terminal: not found` / 无 `DISPLAY` | 无桌面环境 | 用方式 B/C；或 `export DISPLAY=:0` |
| 卡在 `等待视觉程序启动...` 15 s | 最后 `警告：视觉程序可能未启动，继续执行...` | LKS 没起 / 共享内存没写 / 摄像头没开 | `ls -l /dev/shm/aps_lks.dat`；看 LKS 终端；`--camera` 换编号 |
| APS 停在 `[启动控制] ... 等待输入 go` | 车辆不动、无报错 | 启动门控生效，属正常 | 在 APS 终端输入 `go` 回车；空行 / `Go` / `go now` 都不会启动 |
| `[启动控制] 标准输入已关闭（EOF）` | 任务未启动 | roslaunch/nohup 下 stdin 不是 TTY | 改用方式 A/C；调试可加 `--no-start-gate` 或 `no_start_gate:=true` |
| `RuntimeError: 无法导入 rospy` | 直接退出 | 没 source ROS | `source /opt/ros/melodic/setup.bash` |
| `无法连接 ROS1 Master` | 直接退出 | roscore 没起/URI 不对 | 起 roscore；检查 `ROS_MASTER_URI` |
| `Failed to open serial port` | 底盘退出 | 串口被占用/权限/设备名错 | `sudo chmod 777 /dev/ttyTHS1`；`--port` |
| APS 起来了但车不动 | 无 `/aps/chassis_cmd` 订阅者 | 底盘没起 / 话题名不一致 | `rostopic info /aps/chassis_cmd` |
| 底盘日志 `[RPM Control] desired=656, actual=0` | 电机没转 | 急停/电池/模式 | 见 [8.4](#84-泊入执行阶段核心) |

### 8.3 找车位阶段（巡航探测）

#### 8.3.1 症状 → 处置速查

| 症状（日志特征） | 最可能原因 | 处置（从代价低到高） |
|---|---|---|
| 某侧一直 `SEEK_FIRST_OBSTACLE`，读数 50~60 cm | 纸箱离车太远，或 `--threshold 42` 太小 | ① 车贴边 25~37 cm；② 调 `--threshold`（不要 ≥ 50）；③ 检查探头角度 |
| 读到 400.00 cm 并反复 TIMEOUT | 探头无回波（线松/坏/被挡） | 查线、换探头；**此时整条路都会被当空位**，见 9.7 |
| 反复 `空档过窄忽略` | 门槛过高，或车速快导致时长不足 | 看日志里 `耗时/长度` 两个数：长度够但耗时不够 → 降 `--duty`（车速）或降 `--min-gap-time`；长度不够 → 降对应 `-min-slot-length` |
| 反复 `空档过长重置` | 车位 > 150 cm，或无速度反馈下 > 4 s | 加大 `--max-slot-length`；有编码器时确保 `vel` 不是 0 |
| 车位明明在右边，却判成左边 | 左侧对侧墙/杂物在 25~42 cm 内，且空档 25~150 cm | 提高 `--threshold` 反而更糟；应清理对侧、或让车更靠目标侧 |
| 停的位置偏前/偏后 | 第 2 障碍确认延迟；车速越快偏得越多 | 降 `--duty`；`--debounce` 不要设 0 |
| 两个车位之间的小夹缝被当成车位 | 第 1 次寻位门槛过松（25 cm） | 这是设计行为；第 2 次寻位会用互补类型门槛过滤。若第 1 个就被夹缝误触发，可**提高** `--vertical-min-slot-length`（要保证仍小于真实车位），或调整箱距 |
| `巡航寻找车位超过最大时长 35.0 s` | 场地太长 / 一直没找到 | 加大 `--max-search-time`；先确认 42 cm 阈值是否匹配 |
| `巡航行驶里程超过 10.0 m` | 里程换算偏大（见 9.1） | 先核 `--vel-scale` / `--apply-trans-ratio` |

#### 8.3.2 怎么读一行探测日志

```text
[双侧探测] R(SEEK_FIRST_OBSTACLE)=52.73cm L(SEEK_SLOT_GAP)=17.23cm vel=0.200 m/s raw=1616 servo=1555
             │        │                    │                  │              │          │
             │        │                    │                  │              │          └ 实际下发舵角（经保护/平滑后）
             │        │                    │                  │              └ LKS 原始输出
             │        │                    │                  └ 编码器车速（闭环/判型都用它）
             │        │                    └ 该侧状态
             │        └ 滤波后的距离（不是原始值）
             └ 左/右
```

三个状态：`SEEK_FIRST_OBSTACLE`（等第 1 个箱子）→ `SEEK_SLOT_GAP`（已过箱，等开口）→ `SEEK_SECOND_OBSTACLE`（在开口里，等第 2 个箱子）。

#### 8.3.3 判型不符合预期

```text
[自动判侧+第1车位确认] 目标侧别=左侧(left), 实测长度=71.7 cm, 空档耗时=3.47 s, 平均速度=0.206 m/s
                        | 识别类型=side | 第1模式=左侧侧方停车 (left_side) | 同侧锁定第2模式=左侧垂直泊车 (left_vertical)
```

- 长度 = 平均速度 × 空档耗时。日志里 `71.7 cm` 与 `0.206 × 3.47 ≈ 71.5` 对得上，说明测速链路正常。
- 若 `vel` 长期 0，会走时长分支（1.20 s 分界），此时**慢速通过一个垂直车位也可能被判成水平**（因为耗时长）。
- 修法：先把编码器修好（`vel` 正常），再谈 `--length-threshold`。不要用调阈值去掩盖测速故障。

### 8.4 泊入执行阶段（核心）

#### 8.4.1 一条完整的泊入日志

```text
>>> 执行泊车: 左侧侧方停车 (left_side) [里程+转角闭环]
    轨迹: 步骤1:舵1500前进(直行微调前移)0.12m(兜底0.9s) -> 步骤2:舵800倒车(左打舵倒车)32.0°(兜底1.35s) -> ...
    -> 执行动作: 直行微调前移 | 舵机=1500, 占空比=0.061, 目标位移=0.12m (兜底2.0s)

---------- step 1 (pos=1500, duty=0.061) ----------
达到目标位移: 0.12m (累计=0.12m, 耗时=0.92s, 速度=0.187 m/s)
```

四层信息，从上到下越来越细：

1. `[里程+转角闭环]` / `[定时开环]` —— 决定后面看「达到目标位移」还是「达到目标时间」
2. `轨迹: 步骤1...` —— 整段动作预览，能立刻看出舵角/方向对不对
3. `-> 执行动作: ...` —— 当前步的舵机、占空比、目标值、兜底时间
4. `---------- step N ----------` + `达到目标...` —— 实际执行结果

#### 8.4.2 先分流：车到底怎么不对

```text
泊入动作不对
├─ 完全不动 ──────────▶ 看底盘 [RPM Control] actual 是否=0
│                         ├─ actual=0 → 急停/电池/串口/轮子顶死（8.7）
│                         └─ actual≈desired 但车不动 → 打滑或机械卡死（8.4.3）
├─ 方向反 ────────────▶ probe_servo 单点验 800/1500/2200（6.1）
├─ 提前结束 ──────────▶ 「达到目标位移」但实际没走够 → vel_scale 偏大 / 打滑
├─ 走过头/每步超时 ───▶ 「[闭环兜底超时]」→ 编码器无速度 / vel_scale 偏小
├─ 车身斜/贴箱 ───────▶ 看 [超声居中] 与轨迹步 → 8.4.4
└─ 中途急停 ──────────▶ 「[安全退出] ... 极近障碍」→ 8.4.5
```

#### 8.4.3 症状 → 处置速查

| 症状 | 日志特征 | 原因 | 处置 |
|---|---|---|---|
| 车完全不动 | `[RPM Control] desired=656, actual=0, sent=656` 持续 | 急停按下 / 电池欠压 / 电机模式 / 轮子顶死 | 松急停、充电、查 `--duty-control`、看 `vesc_volt` |
| 车一动就窜 | `vel` 一帧从 0 跳到 0.3+ | `MIN_RPM=600` 抬升，低速不可控 | 这是硬件特性；降低 `--duty` 无效（低于死区直接 0），只能改轨迹时间/距离 |
| 走一半提前结束 | `达到目标位移` 但实际没走够 | `--vel-scale` 偏大 / 打滑空转 | 重新标 `vel_scale`；查地面 |
| 每步都走满兜底时间 | `[闭环兜底超时]` | 编码器无速度 / 速度偏小 / 顶住 | 看 `vel`；修编码器或 `--apply-trans-ratio` |
| 每步之间停 0.5 s | 正常 | `stop_wait` 设计 | 不要频繁调小，会影响打舵到位 |
| 舵机方向反（该左打右） | `轨迹` 里 `舵800倒车` 但车往右 | 中位/镜像/线序 | 先 `probe_servo` 单点确认；左右都反则查硬件 |
| 泊入压左箱 | 末步 `[超声居中] diff=+xx active=True` 但仍偏 | 初始位置偏 / 轨迹固定 / 地面滑 | 见 8.4.4 |
| 末步居中不生效 | `[超声居中] R=60.0cm L=48.0cm active=False` | 一侧 > 35 cm 或无回波 | 正常（车位比车宽太多）；调轨迹而非居中 |
| 末步来回摆 | `servo` 在几百毫秒内大幅来回 | `CENTER_ALIGN_KP=18` 偏大 / 读数抖动 | `--no-center-align` 先关掉，确认主轨迹 |
| `第 N 步连续 2 次脱困失败` | `[脱困] ... 第 1/2 次` → `[安全退出]` | 轮子顶箱 / 打滑 / 舵机打死 | 清障、降速、检查 `--stop-wait` |
| 泊入后车身斜 | 最后一步后仍偏 | `alpha` 目标与实际转角不符 | 重新标舵角（6.3）；微调该步 `alpha` |

#### 8.4.4 泊歪了怎么调（按顺序，不要跳）

1. **确认中位**：直行 3 m 偏移 < 10 cm，否则先调 `--servo-center`。
2. **确认测速**：日志里 `达到目标位移 0.46m` 时，卷尺量实际位移，误差应 < 5 cm。
3. **确认舵角**：`probe_servo` 量 800/2200 的实际轮角，误差 > 2° 就要改 `(pos-1500)/35` 的换算或机械限位。
4. **只调一个参数**：每次只改一步的一个量（`alpha` 或 `distance`），跑 3 次取平均。
5. **记录**：把「车位尺寸 + 改动 + 结果」写进 `logs/` 旁的笔记，否则下次又从头试。

常见方向性修正：

| 现象 | 改哪里 |
|---|---|
| 车尾进得太浅（车头露在外面） | 加大垂直第 1 步 `distance`（0.46 → 0.50）或第 3 步 `alpha` |
| 车尾撞后箱 | 减小垂直第 1 步 `distance` |
| 车身整体偏左 | 该步 `steer_offset` 往正方向（右）调 20~40；倒车步注意车尾跟随舵向，先小步试 |
| 侧方停完车头朝外 | 加大侧方第 5 步 `alpha`（5 → 8） |
| 侧方停完离路沿太远 | 加大第 2 步 `alpha`（32 → 35） |

> 轨迹常量在 `Python_4S_APS_20260528V1.py` 顶部的 `_RIGHT_*_STEPS`，左侧自动镜像，**不要改 `left_*`**（它没有独立常量）。

#### 8.4.5 硬停（SafetyStop）专项

```text
[安全退出] 左侧超声波检测到极近障碍 4.1 cm（硬停阈值 5.0 cm），已停车
```

含义：盲区内（≤ 5 cm）出现了**有效回波**，不是噪声，也不是超时。

| 场景 | 判断 | 处置 |
|---|---|---|
| 泊入过程中贴箱 | 正常保护，说明轨迹偏了 | 按 8.4.4 调轨迹 |
| 泊出后立刻触发 | 车没离开障碍就切巡航 | 加大 `--post-exit-straight-time` 或改驶出末步 |
| 巡航中偶发 | 探头扫到地面/草丛 | 查安装高度与角度；`--safety-stop` 不要低于 5 |
| 车停在原地也触发 | 探头前方真有东西，或探头坏 | 移开障碍；`probe-ultra` 单测 |

> 硬停是**不可恢复**的：触发即 `SafetyStopError`，任务终止，必须人工介入。

### 8.5 驶出阶段

| 症状 | 日志特征 | 原因 | 处置 |
|---|---|---|---|
| 驶出时蹭前车 | 第一步就 `[安全退出] 极近障碍` | 留的前距不够 | 加大 exit 第 1 步 `distance`（垂直 0.18 / 水平 0.10） |
| 驶出后车头朝墙 | 末步 `alpha` 不够 | 转角不足 | 加大 exit 末步 `alpha` |
| 驶出后压线 | `CRUISE_AFTER_...` 首帧 `raw` 偏离 1530 很多 | 视觉还没看到线 | 加大 `--post-exit-straight-time`（0.15 → 0.3） |
| 驶出后原地打转 | `servo` 打到 1295/1765 极限 | LKS 单边丢线 | 这是保护上限，正常；查视觉 |
| 驶出没完成就切巡航 | `[任务状态] -> CRUISE_AFTER_...` 但车还在车位里 | 闭环提前判定完成（打滑/速度虚高） | 加大该步 `distance/alpha` 或 `--stop-wait` |

### 8.6 双车位任务与续行

| 症状 | 日志 | 原因 | 处置 |
|---|---|---|---|
| 第 2 车位一直找不到 | `SEARCH_SECOND_SLOT` 循环 → 35 s 超时 | 同侧没有互补类型车位 / 门槛过严 | 看 `[左侧同侧]` 的距离序列；调 `side-min-slot-length` 或场地 |
| 第 2 车位找到但类型不符 | `[左侧第2车位提示] 实测判定为 vertical，... 按待完成类型执行 左侧侧方停车 (left_side)` | 正常提示，不是错误 | 无需处理；系统强制互补 |
| `第2车位侧别异常` | `期望同侧 right，实际 left` | 防御性校验，正常不会触发 | 若触发，查是否被外部改过 `target_side` |
| `任务未完成两次泊车，仅记录 1 次` | `VERIFY_COMPLETION` | 第 2 次没跑完 | 往上找第一次 `[安全退出]` |
| `任务未覆盖全部泊车类型` | 同上 | 类型记录缺失 | 查 `type_status` 日志 |
| `两次泊车类型重复` | 同上 | 逻辑异常 | 提 issue，附完整日志 |
| 续行时画龙 | `[左侧巡航] servo` 大幅摆动 | 巡航增益/死区不合适 | 调 `--cruise-steer-gain 0.6`、`--cruise-servo-alpha 0.4` |
| 续行时贴边 | `R/L` 一侧持续 < 10 cm | 视觉把车带偏 | 查中位与 LKS；缩短 `--inter-cruise-time` |

### 8.7 底盘与通信

| 现象 | 日志 | 原因 | 处置 |
|---|---|---|---|
| `/aps/chassis_feedback` 无数据 | `rostopic hz` 无输出 | 底盘没起 / 串口没开 / 话题名 | 查底盘终端；`rostopic info` |
| 反馈频率低 | < 20 Hz | 串口丢帧 / CPU 满载 | `top` 看负载；降低 `--tx-rate` 试试 |
| `[安全保护] ROS1(/aps/chassis_cmd)控制指令超时` | 底盘日志 | APS 崩了 / 话题不通 / 网络断 | 查 APS 进程；`rostopic hz /aps/chassis_cmd` 应 20 Hz |
| `/cmd_vel` 不生效 | 底盘无反应 | APS 在 2 s 内一直发指令，优先级更高 | 停掉 APS，等 2 s 再发 |
| `[警告] 收到无效控制指令` | 底盘日志 | 手工发的话题元素 < 2 或含 NaN | 至少发 `[servo, duty]` |
| 车往反方向走 | `--cmd_vel` 正 angular 右转 | `--steer-sign` 与实车不符 | 改 `--steer-sign`（默认 −1） |
| 里程计漂移 | `/odom` 越走越偏 | `--wheel-base` / `steer_sign` / 轮径 | 量轴距；直线跑 5 m 对比 |

### 8.8 视觉（LKS）

| 现象 | 日志 | 原因 | 处置 |
|---|---|---|---|
| `[警告] LKS 视觉舵角超过 2.0 s 未更新` | APS | LKS 崩了/没写共享内存 | 重启 LKS；`ls -l /dev/shm/aps_lks.dat` |
| 单边丢线比例 > 20% | LKS 统计 | 过曝/阴影/线太淡 | 看 `README_DEV.md` 5.3；`--roi-ae`、`--exposure`、`--tophat-min-thresh` |
| 车持续往左偏 | `raw` 长期 < 1500 | LKS 中位 1530 vs APS 1540 未对齐 | 统一 `--lks-center` / `--center-trim` |
| 一到空车位就内偏 | `servo` 突然打向车位侧 | 缺口处丢线 | `_apply_gap_guard` 已限制；确认没加 `--no-cruise-guard` |
| 视觉完全没用 | `raw` 恒 1500 | LKS 没起，读到默认值 | 正常降级；起 LKS |

### 8.9 案例复盘（来自本仓库 `logs/aps.log`，2026-11-27 18:18）

**现象**：第 1 个左侧水平车位泊入 + 驶出都成功，续行 1.5 s 后进入第 2 车位寻位，几帧后报硬停。

**关键日志**：

```text
[自动判侧+第1车位确认] ... 实测长度=71.7 cm, 空档耗时=3.47 s, 平均速度=0.206 m/s | 识别类型=side | 第1模式=左侧侧方停车 (left_side)
[任务进度] 第1车位 (left_side) 泊入+驶出+续行已完成 | 已完成=['side'] | 待完成=['vertical']
[任务状态] -> SEARCH_SECOND_SLOT
[左侧同侧] state=SEEK_FIRST_OBSTACLE R=129.66cm L=4.06cm vel=0.297 m/s raw=1432 servo=1428
[安全退出] 左侧超声波检测到极近障碍 4.1 cm（硬停阈值 5.0 cm），已停车
```

**读数解读**：

1. 第 1 车位判定链路完全正常（长度 71.7 ≈ 0.206 × 3.47），说明超声 + 测速都没问题。
2. 驶出后 `[左侧巡航]` 段 `raw` 多在 1392~1441（个别帧到 1590）、`servo` 在 1413~1517，整体判断为**持续左打舵**（< 1500 为左），车身一路向左靠。
3. 续行开始后约 0.3 s，左超声从 9.57 cm 掉到 3.66 cm（擦着箱子过），随后恢复到 50 cm 以上；进入寻位段又读到 4.06 cm，触发硬停。

**判断**：不是探测逻辑错，也不是硬停误触发——是**泊出后车身贴左箱太近，视觉又把车继续往左带**，最终进入 5 cm 盲区。

**处置顺序**：

1. 先查视觉中位：`raw` 长期 1390~1440 说明视觉在要求持续左打舵，核对 `--center-trim 1530` 与 `--lks-center 1530`，确认车停在车道中心时 `raw ≈ 1530`。
2. 再查驶出末步：`left_side` 驶出末步是「右打舵前进 30° 回正入轨」，若转角不足，车会斜着压向左侧箱体，可加大该步 `alpha`。
3. 加大 `--post-exit-straight-time`（0.15 → 0.25~0.3）：驶出后先直行一段再切巡线，避免刚出库就向左贴箱。
4. 若赛道本身窄、箱体紧贴车道，可缩短 `--inter-cruise-time`（1.5 → 1.0）减少窄道上的行驶距离。
5. 最后才考虑 `--safety-stop`——**不建议为了跑通而降低**，它是最后一道保护。

**这个案例的价值**：它同时演示了「正常链路」「保护生效」「如何用 raw/servo 判断车往哪偏」三件事。遇到类似问题，先按这三步读日志，再决定改哪里。

### 8.10 安全红线

1. **首次上车必须架空车轮**，确认舵机方向、电机正反转、急停有效。
2. 人不要站在车后、车位内、纸箱旁；泊车轨迹是开环的，不会避人。
3. 急停优先级最高：拍急停 > `Ctrl+C` > `make stop` > `make kill-all`。
4. `--safety-stop` 不要低于 5 cm，`--min-valid` 不要高于 `--safety-stop`（否则 5~min_valid 形成死带，近距离真障碍被忽略）。
5. `--threshold` 不要 ≥ 50 cm（空车位会被当障碍），也不要 ≤ 30 cm（25~37 cm 的纸箱会有一部分落在阈值外）。
6. 不要在 `ros1` 模式下混用 `--comm shm` 的节点。
7. 不要用 `kill -9` 停底盘；来不及发停车帧，只能等 2 s 看门狗。
8. 改完代码先跑单测，再架空轮，再落地。
9. 比赛**禁用** `--no-start-gate`；只有收到 `go` 才允许发车，等待期车辆必须保持静止。

---

## 9. 已知限制与设计陷阱

### 9.1 线速度换算可能差 6.3 倍

`Motor._vel2duty()` 用了 `TRANS_RATIO=6.287`，而 `compute_linear_velocity()` 默认 `ENCODER_APPLY_TRANS_RATIO=False`。

- 若编码器装在**电机轴端**：反馈速度会偏大约 6.3 倍 → 10 m 里程约 1.6 m 就触发、车位长度也放大 6 倍。
- 判断方法：直行 1 m，对比日志 `traveled`。差 6 倍就加 `--apply-trans-ratio`。
- 本仓库 11-27 的实车日志 `vel≈0.2 m/s`、位移与卷尺一致，说明**当前车默认值是对的，不要开这个开关**。

### 9.2 只有一档速度

底盘 `MIN_RPM=600` + 0.03931 占空比死区：任何非零小指令都会被抬到 600 rpm。**低速蠕行不可控**，想慢只能缩短动作时间，不能减小 duty。

### 9.3 每一步都有 0.5 s 停顿

`runModel` 每步开始都 `stopFlag=True`（等待 `--stop-wait`），整套 `parking()` 结束也等 0.5 s。一个 4 步动作约多 2 s。这是为了舵机打到位，不要为了「流畅」调成 0。

### 9.4 车位长度只是「开口宽度」

超声波只有单点测距，没有深度。`parking_length_cm` 是沿赛道方向的开口宽度，不是车位深度。所以「55 cm 分界」只是经验值，换车型/箱距就要重标。

### 9.5 闭环依赖编码器标定

`distance` / `alpha` 都由编码器速度积分。编码器坏 → 自动降级时间开环（能跑，但每次停的位置不一样）；编码器虚高 → 提前结束（停不到位）。

### 9.6 `Duty_control == 0` 是 RPM 模式

命名与语义相反：`0` = RPM 模式（默认），`1` = PD 占空比模式。改之前先确认。

### 9.7 超声波超时会被当成「空档」

驱动把无回波映射成 `max_range_cm = 400 cm`。400 > 42 → 判为空位。**探头线松/被挡时，整段路都可能被当成车位**。上层只在极近硬停与垂直末步居中判断时排除超时值，找车位阶段不区分「真的很远」和「看不见」。

→ 现场自检必须看 `probe-ultra` 的 `TIMEOUT` 标记。

### 9.8 三个中位值

| 位置 | 值 | 用途 |
|---|---|---|
| LKS `SERVO_CENTER_TRIM` | 1530 | 视觉输出零点 |
| APS `DEFAULT_POSITION` | 1540 | 机械直行中位（实际下发） |
| 底盘 `CENTER_POSITION` | 1500 | 仅心跳超时回正、`/cmd_vel` 中位 |

底盘超时回正到 1500 而不是 1540，会有约 1.1° 的偏差——停车状态无害，但别把它当直行基准。

### 9.9 巡航保护会丢弃大舵角

`LKS_DUAL_MIN/MAX = 1295/1765`，超出直接回中位。这是为了拦截「单边丢线满舵（1060/2000）」，代价是**真实急弯 > ±235 单位也会被丢掉**。赛道是直线场景，属有意取舍。

### 9.10 无法手动指定模式

已移除人工选侧/选顺序入口（单测 `test_no_manual_side_or_order_selection_entry` 守着）。想单独测某个模式，只能在单测里构造，或临时改 `execute_dual_parking`——不建议在车上改。

### 9.11 `make all` 依赖桌面

`gnome-terminal` + `wmctrl` + 固定窗口坐标，无头环境直接失败。CI/远程调试用 roslaunch 或手动三终端。

---

## 10. FAQ

**Q1：为什么车找到车位后不立即停，还要往前蹭一下？**
A：`checkParking` 在确认第 2 个障碍的**那一帧**就 `stopFlag=True`，但确认需要 0.1 s 去抖，加上 `stop_wait`，视觉上会多走几厘米。想更准就降 `--duty`。

**Q2：为什么第 1 个车位门槛是 25 cm，第 2 个是 45 cm？**
A：第 1 个还不知道类型，用最宽松的垂直门槛先抓住；抓到后判型。第 2 个已经知道要补哪种类型，用该类型的门槛过滤两车位之间的过渡夹缝。

**Q3：为什么左侧轨迹不用单独写？**
A：`_mirror_steps()` 把右侧的 `steer_offset` 取反、描述左右互换。改轨迹只改 `_RIGHT_*`。

**Q4：为什么 `alpha` 到了目标值，车却没转够？**
A：`alpha` 是按「目标舵角 + 实测车速」积分的**估计值**，不含舵机机械滞后与轮胎侧偏。实际转角通常略小于目标，尤其在电压低/地面滑时。

**Q5：能只泊一个车位吗？**
A：当前任务固化双车位，且 `verify_mission_completion` 会拒绝单泊（少于 2 条记录直接抛异常）。不建议用参数绕过；要单泊请改 `execute_dual_parking`，在第 1 个车位驶出后续行结束时返回，或另写一个只调 `checkParking()` + `parking()` 的入口。

**Q6：为什么倒车时舵机是 800（左），车却往右倒？**
A：倒车时车尾跟随转向方向。左打舵 + 倒车 → 车尾向左，车头向右摆。看轨迹表时注意 `duty_sign`。

**Q7：日志里 `servo` 和 `raw` 差很多，正常吗？**
A：正常。`raw` 是 LKS 原始输出，`servo` 经过中位对齐、防偏保护、死区、低通、步进限幅五道处理。

**Q8：能不能用 RViz 看？**
A：可以，底盘发布 `/odom` 和 `/tf`。但 APS 不发布车位/轨迹可视化，RViz 里只能看车的位置。

---

## 11. 修改指引

### 11.1 改泊车轨迹

文件：`Python_4S_APS_20260528V1.py` 顶部

```python
_RIGHT_VERTICAL_STEPS = [
    {"steer_offset": 0, "duty_sign": -1, "duty_offset": 0.01, "time": 1.7, "distance": 0.46, "desc": "直行倒车回退"},
    ...
]
```

| 字段 | 含义 | 注意 |
|---|---|---|
| `steer_offset` | 相对中位的舵角偏移，左负右正 | 超过 ±700 会被 `clamp_servo` 截断 |
| `duty_sign` / `duty_offset` | 占空比 = `sign × (duty + offset)` | 正前进、负倒车 |
| `time` | 开环时长 / 闭环兜底基准 | 闭环兜底 = `max(2.0, time×2.2)` |
| `distance` | 目标位移（m），有则走位移闭环 | 与 `alpha` 二选一 |
| `alpha` | 目标转角（°），有则走转角闭环 | 同上 |
| `center_align` | 该步启用左右超声居中 | 仅垂直末步用 |

改完必须：`python -m unittest discover -s tests` + 架空轮 + 低速实测。

### 11.2 加一种新泊车模式

1. 定义 `_RIGHT_XXX_STEPS` / `_RIGHT_XXX_EXIT_STEPS`
2. 在 `PARKING_CONFIG` 注册 `right_xxx` / `left_xxx`（左侧用 `_mirror_steps`）
3. 若要参与双车位任务，还要改 `PARKING_TYPES`、`classify_slot_type`、`_slot_filter_thresholds`、`verify_mission_completion`
4. 补单测（参考 `test_all_four_parking_modes_complete_and_stop`）

> 注意：`verify_mission_completion` 要求 `completed_types` 恰好等于 `PARKING_TYPES` 集合，加类型会连带改校验逻辑。

### 11.3 改通信

- 只改话题名：`--cmd-topic` / `--feedback-topic`，两端要一致
- 加新字段：改 `pack_*_array` / `unpack_*_array`，注意兼容 2~4 元手工调试格式
- 换消息类型：不建议。当前刻意只用标准消息，避免 Melodic + Python3 的 C++ 绑定崩溃

### 11.4 改视觉

见 `README_DEV.md` 5.3。调参优先级：`--detect-mode` → `--tophat-min-thresh` → `--exposure/--roi-ae` → `--lost-frames` → 平滑参数。

---

## 12. 附录

### 12.1 异常类型速查

| 异常 | 抛出点 | 含义 | 可恢复 |
|---|---|---|---|
| `ParkingTimeoutError` | `checkParking` | 35 s 或 10 m 未找到车位 | 人工重试 |
| `SafetyStopError` | `_check_near_obstacle` | ≤5 cm 有效回波 | 否，需移障 |
| `ParkingStuckError` | `runModel` | 单步 2 次脱困失败 | 人工 |
| `ParkingMissionIncompleteError` | `verify_mission_completion` / 阶段校验 | 任务未闭环 | 人工 |
| `KeyboardInterrupt` | 信号 | 人工中断 | — |

### 12.2 关键日志前缀

| 前缀 | 来源 | 用途 |
|---|---|---|
| `[启动控制]` | APS | 启动门控：等待 go / 拒绝非法输入 / EOF 取消 |
| `[任务状态] ->` | APS | 任务阶段流转 |
| `[双侧探测]` | APS | 双侧距离/状态/速度/舵角 |
| `[X侧同侧]` | APS | 第 2 车位锁定侧探测 |
| `[预热过滤]` | APS | 前 5 帧静止采样 |
| `[超声居中]` | APS | 垂直末步居中 |
| `[脱困]` | APS | 卡死反向脉冲 |
| `[安全退出]` | APS | 任务终止原因 |
| `[RPM Control]` | 底盘 | desired/actual/sent rpm |
| `[安全保护]` | 底盘 | 心跳超时 |
| `[警告] ... LKS` | APS | 视觉超时 |
| `[警告] 路面 ROI 过曝` | LKS | 强光 |

### 12.3 常用排查命令

```bash
# 任务流
grep -nE "任务状态|任务进度|自动判侧" logs/aps.log

# 泊车执行
grep -nE "执行泊车|执行动作|---------- step|达到目标|兜底超时|脱困" logs/aps.log

# 探测
grep -nE "双侧探测|同侧|空档过窄|空档过长|预热" logs/aps.log

# 异常
grep -nE "安全退出|警告|Traceback" logs/aps.log logs/chassis.log logs/lkas.log

# 话题
rostopic hz /aps/chassis_cmd /aps/chassis_feedback /odom
rostopic echo -n 1 /aps/chassis_cmd
```

### 12.4 术语

| 术语 | 含义 |
|---|---|
| 三段式探测 | 第 1 障碍 → 空档 → 第 2 障碍 |
| 垂直车位 | 开口 25~55 cm，车尾入库 |
| 水平/侧方车位 | 开口 55~150 cm，车头入库 |
| 闭环 | 按编码器位移/转角执行 |
| 开环 | 按固定时间执行 |
| 兜底时间 | 闭环的 `max_time` 保护 |
| 续行 | 泊出后沿赛道继续行驶，为下一个车位做准备 |
| 镜像 | 左侧轨迹由右侧取反生成 |

### 12.5 版本与文件

| 文件 | 行数 | 说明 |
|---|---|---|
| `Python_4S_APS_20260528V1.py` | 1894 | APS 主控（含启动门控） |
| `Python_4S_LKAS_20241119V1.py` | 1004 | LKS 视觉 |
| `Python_4S_chassis_control_20251104V1.py` | 1015 | 底盘 |
| `Python_4S_Ultrasonic_202604v3.py` | 250 | 超声波驱动 |
| `ros1_chassis_ipc.py` | 627 | ROS1 通道 |
| `shm_ipc.py` | 153 | 共享内存 |
| `tests/test_aps_offline.py` | 2630 | 77 个离线用例 |

> `*.bak*` 是历史备份（`bak_deadprog`、`bak_min05`、`bak_min10`、`bak_print` 等），不参与运行，排错时不要看错文件。

---

**最后更新**：2026-11-29 · 基于当前代码快照与 `logs/aps.log` 实车运行记录整理。
发现文档与代码不一致时，**以代码为准**，并请同步修订本文。
