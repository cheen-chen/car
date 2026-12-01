.PHONY: all stop kill-all clean status restart logs probe-ultra probe-servo replay

SHELL := /bin/bash

# =========================
# 通信与脚本配置
# 示例:
#   make all                                              # 默认 ROS1 模式
#   make all COMM_MODE=shm                                # 应急回退旧共享内存模式
#   make all APS_ARGS="--servo-center 1540 --vel-scale 1.0"
# =========================
COMM_MODE ?= ros1
ROS_SETUP ?= /opt/ros/melodic/setup.bash
ROS_MASTER_URI ?= http://localhost:11311

LKAS_SCRIPT := Python_4S_LKAS_20241119V1.py
CHASSIS_SCRIPT := Python_4S_chassis_control_20251104V1.py
APS_SCRIPT := Python_4S_APS_20260528V1.py

# 竞赛默认关闭 LKS GUI 并开启路面 ROI 自动压曝抗反光；现场如需预览画面可覆盖 LKAS_ARGS="--roi-ae"
LKAS_ARGS ?= --headless --roi-ae
# 与 APS 机械直行中位 1540 对齐，并放宽表格打印间隔至 2.0s 避免日志刷屏
CHASSIS_ARGS ?= --servo-center 1540 --telemetry-print-interval 2.0
# 配合默认机械中位 1540 开启对称满舵限幅(±660)，消除左侧泊出外摆浅、回正内扎的不对称问题
APS_ARGS ?= --symmetric-steer-clamp

# 调试工具参数，例如: make probe-ultra PROBE_ARGS="--side right --csv r.csv"
PROBE_ARGS ?=
VIDEO ?=
REPLAY_ARGS ?=

# =========================
# 目录
# =========================
LOG_DIR := logs
PID_DIR := pids

# =========================
# 默认目标
# =========================
all: prepare
	@if [ "$(COMM_MODE)" = "ros1" ]; then \
		ROS_ENV="$(ROS_SETUP)"; \
		if [ ! -f "$$ROS_ENV" ] && [ -f "/opt/ros/noetic/setup.bash" ]; then ROS_ENV="/opt/ros/noetic/setup.bash"; fi; \
		if bash -c "if [ -f \"$$ROS_ENV\" ]; then source \"$$ROS_ENV\"; fi; export ROS_MASTER_URI=\"$(ROS_MASTER_URI)\"; rostopic list >/dev/null 2>&1"; then \
			echo "检测到 ROS1 Master ($(ROS_MASTER_URI)) 已在运行，直接复用"; \
		else \
			echo "=============================="; \
			echo "启动 ROS1 roscore ($(ROS_MASTER_URI))..."; \
			echo "=============================="; \
			nohup bash -c "if [ -f \"$$ROS_ENV\" ]; then source \"$$ROS_ENV\"; fi; export ROS_MASTER_URI=\"$(ROS_MASTER_URI)\"; exec roscore" </dev/null > "$(LOG_DIR)/roscore.log" 2>&1 & \
			echo $$! > "$(PID_DIR)/roscore.pid"; \
			echo "等待 roscore 就绪（最多 10 秒）..."; \
			ready=0; \
			for i in $$(seq 1 20); do \
				if bash -c "if [ -f \"$$ROS_ENV\" ]; then source \"$$ROS_ENV\"; fi; export ROS_MASTER_URI=\"$(ROS_MASTER_URI)\"; rostopic list >/dev/null 2>&1"; then \
					ready=1; \
					break; \
				fi; \
				sleep 0.5; \
			done; \
			if [ "$$ready" -eq 1 ]; then \
				echo "✓ roscore 已就绪"; \
			else \
				echo "✗ roscore 未能在 10 秒内就绪，请检查 $(LOG_DIR)/roscore.log："; \
				tail -n 20 "$(LOG_DIR)/roscore.log" 2>/dev/null || true; \
				exit 1; \
			fi; \
		fi; \
	fi

	@echo "=============================="
	@echo "启动 LKS 车道线检测系统..."
	@echo "=============================="

	@gnome-terminal \
	--title="LKS-车道线检测系统" \
	--geometry=80x24+1600+0 \
	-- bash -c 'PYTHONUNBUFFERED=1 PYTHONIOENCODING=utf-8 python3 $(LKAS_SCRIPT) $(LKAS_ARGS) 2>&1 | tee -i "$(LOG_DIR)/lkas.log"; echo ""; echo "[日志已保存至 $(LOG_DIR)/lkas.log]"; read -r -p "按回车键关闭窗口..." _'

	@sleep 1
	@pgrep -f "^python3 $(LKAS_SCRIPT)" > $(PID_DIR)/lkas_terminal.pid 2>/dev/null || true

	@echo "等待9秒..."
	@sleep 9

	@echo "=============================="
	@echo "启动 底盘控制系统 ($(COMM_MODE))..."
	@echo "=============================="

	@gnome-terminal \
	--title="AEB-底盘控制系统" \
	--geometry=80x24+1600+500 \
	-- bash -c 'if [ "$(COMM_MODE)" = "ros1" ]; then if [ -f "$(ROS_SETUP)" ]; then source "$(ROS_SETUP)"; elif [ -f "/opt/ros/noetic/setup.bash" ]; then source "/opt/ros/noetic/setup.bash"; fi; export ROS_MASTER_URI="$(ROS_MASTER_URI)"; fi; PYTHONUNBUFFERED=1 PYTHONIOENCODING=utf-8 python3 $(CHASSIS_SCRIPT) --comm $(COMM_MODE) $(CHASSIS_ARGS) 2>&1 | tee -i "$(LOG_DIR)/chassis.log"; echo ""; echo "[日志已保存至 $(LOG_DIR)/chassis.log]"; read -r -p "按回车键关闭窗口..." _'

	@sleep 1
	@pgrep -f "^python3 $(CHASSIS_SCRIPT)" > $(PID_DIR)/chassis_terminal.pid 2>/dev/null || true

	@echo "等待4秒..."
	@sleep 4

	@echo "=============================="
	@echo "启动 APS 控制系统 ($(COMM_MODE))..."
	@echo "=============================="

	@gnome-terminal \
	--title="APS控制系统" \
	--geometry=80x24+1600+1000 \
	-- bash -c 'if [ "$(COMM_MODE)" = "ros1" ]; then if [ -f "$(ROS_SETUP)" ]; then source "$(ROS_SETUP)"; elif [ -f "/opt/ros/noetic/setup.bash" ]; then source "/opt/ros/noetic/setup.bash"; fi; export ROS_MASTER_URI="$(ROS_MASTER_URI)"; fi; PYTHONUNBUFFERED=1 PYTHONIOENCODING=utf-8 python3 $(APS_SCRIPT) --comm $(COMM_MODE) $(APS_ARGS) 2>&1 | tee -i "$(LOG_DIR)/aps.log"; echo ""; echo "[日志已保存至 $(LOG_DIR)/aps.log]"; read -r -p "按回车键关闭窗口..." _'

	@sleep 1
	@pgrep -f "^python3 $(APS_SCRIPT)" > $(PID_DIR)/aps_terminal.pid 2>/dev/null || true

	@echo ""
	@echo "=============================="
	@echo "所有系统启动完成 ($(COMM_MODE))"
	@echo "=============================="

# =========================
# 创建目录
# =========================
prepare:
	@mkdir -p $(LOG_DIR)
	@mkdir -p $(PID_DIR)

# =========================
# 停止系统（正常关闭）
# =========================
stop:
	@echo ""
	@echo "=============================="
	@echo "正在停止所有系统..."
	@echo "=============================="

	@pkill -15 -f "^python3 $(APS_SCRIPT)" 2>/dev/null || true
	@echo "APS系统停止完成"

	@pkill -15 -f "^python3 $(CHASSIS_SCRIPT)" 2>/dev/null || true
	@echo "底盘系统停止完成"

	@pkill -15 -f "^python3 $(LKAS_SCRIPT)" 2>/dev/null || true
	@echo "LKS系统停止完成"

	@if [ -f "$(PID_DIR)/roscore.pid" ]; then \
		kill -15 $$(cat "$(PID_DIR)/roscore.pid") 2>/dev/null || true; \
		rm -f "$(PID_DIR)/roscore.pid"; \
		echo "roscore已停止"; \
	fi

	@echo "正在关闭终端窗口..."
	@DISPLAY=:0 wmctrl -c "LKS-车道线检测系统" 2>/dev/null || true
	@DISPLAY=:0 wmctrl -c "AEB-底盘控制系统" 2>/dev/null || true
	@DISPLAY=:0 wmctrl -c "APS控制系统" 2>/dev/null || true
	@echo "终端窗口已关闭"

	@sleep 1

	@echo ""
	@echo "=============================="
	@echo "所有系统已停止"
	@echo "=============================="

# =========================
# 强制杀死系统
# =========================
kill-all:
	@echo ""
	@echo "=============================="
	@echo "强制杀死所有系统..."
	@echo "=============================="

	@pkill -9 -f "^python3 $(APS_SCRIPT)" 2>/dev/null || true
	@echo "APS系统已强制关闭"

	@pkill -9 -f "^python3 $(CHASSIS_SCRIPT)" 2>/dev/null || true
	@echo "底盘系统已强制关闭"

	@pkill -9 -f "^python3 $(LKAS_SCRIPT)" 2>/dev/null || true
	@echo "LKS系统已强制关闭"

	@if [ -f "$(PID_DIR)/roscore.pid" ]; then \
		kill -9 $$(cat "$(PID_DIR)/roscore.pid") 2>/dev/null || true; \
		rm -f "$(PID_DIR)/roscore.pid"; \
		echo "roscore已强制关闭"; \
	fi

	@sleep 1

	@echo ""
	@echo "=============================="
	@echo "所有系统已强制停止"
	@echo "=============================="

# =========================
# 查看状态
# =========================
status:
	@echo ""
	@echo "=============================="
	@echo "系统运行状态"
	@echo "=============================="

	@ROS_ENV="$(ROS_SETUP)"; \
	if [ ! -f "$$ROS_ENV" ] && [ -f "/opt/ros/noetic/setup.bash" ]; then ROS_ENV="/opt/ros/noetic/setup.bash"; fi; \
	if bash -c "if [ -f \"$$ROS_ENV\" ]; then source \"$$ROS_ENV\"; fi; export ROS_MASTER_URI=\"$(ROS_MASTER_URI)\"; rostopic list >/dev/null 2>&1"; then \
		echo "✓ ROS1 Master ($(ROS_MASTER_URI)): 运行中"; \
	else \
		echo "✗ ROS1 Master ($(ROS_MASTER_URI)): 未运行"; \
	fi

	@if pgrep -f "^python3 $(LKAS_SCRIPT)" >/dev/null; then \
		echo "✓ LKS系统: 运行中"; \
	else \
		echo "✗ LKS系统: 未运行"; \
	fi

	@if pgrep -f "^python3 $(CHASSIS_SCRIPT)" >/dev/null; then \
		echo "✓ 底盘系统: 运行中"; \
	else \
		echo "✗ 底盘系统: 未运行"; \
	fi

	@if pgrep -f "^python3 $(APS_SCRIPT)" >/dev/null; then \
		echo "✓ APS系统: 运行中"; \
	else \
		echo "✗ APS系统: 未运行"; \
	fi

# =========================
# 重启系统
# =========================
restart:
	@$(MAKE) stop
	@sleep 2
	@$(MAKE) all

# =========================
# 查看最近一次运行日志
# =========================
logs:
	@echo "=== roscore 日志 ($(LOG_DIR)/roscore.log) ==="
	@tail -n 30 "$(LOG_DIR)/roscore.log" 2>/dev/null || echo "暂无 roscore 日志"
	@echo ""
	@echo "=== 底盘日志 ($(LOG_DIR)/chassis.log) ==="
	@tail -n 40 "$(LOG_DIR)/chassis.log" 2>/dev/null || echo "暂无底盘日志"
	@echo ""
	@echo "=== APS 日志 ($(LOG_DIR)/aps.log) ==="
	@tail -n 60 "$(LOG_DIR)/aps.log" 2>/dev/null || echo "暂无 APS 日志"

# =========================
# 离线自检工具（不需要全系统启动）
# =========================
probe-ultra:
	@echo "超声波自检（Ctrl+C 退出）"
	@python3 tools/probe_ultrasonic.py $(PROBE_ARGS)

probe-servo:
	@echo "舵机/电机自检（需底盘进程已在运行，模式: $(COMM_MODE)）"
	@if [ "$(COMM_MODE)" = "ros1" ]; then \
		if [ -f "$(ROS_SETUP)" ]; then source "$(ROS_SETUP)"; \
		elif [ -f "/opt/ros/noetic/setup.bash" ]; then source "/opt/ros/noetic/setup.bash"; fi; \
	fi; \
	python3 tools/probe_servo.py --comm $(COMM_MODE) $(PROBE_ARGS)

replay:
	@if [ -z "$(VIDEO)" ]; then echo "用法: make replay VIDEO=path/to/run.mp4"; exit 1; fi
	@python3 tools/replay_lks.py $(VIDEO) $(REPLAY_ARGS)

# =========================
# 清理
# =========================
clean:
	@echo "清理PID和共享内存文件..."
	@rm -rf $(PID_DIR)
	@rm -f /dev/shm/aps_lks.dat /dev/shm/aps_lks_ext.dat /dev/shm/aps_cmd.dat /dev/shm/aps_feedback.dat
	@echo "清理完成"
