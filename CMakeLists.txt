cmake_minimum_required(VERSION 3.0.2)
project(aps_auto_determination)

find_package(catkin REQUIRED)

catkin_package()

# 所有节点均为 Python 3 脚本，源码平铺在包根目录
catkin_install_python(PROGRAMS
  Python_4S_chassis_control_20251104V1.py
  Python_4S_APS_20260528V1.py
  Python_4S_LKAS_20241119V1.py
  tools/probe_servo.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 公共通信与传感器驱动模块随节点同目录安装
install(FILES
  ros1_chassis_ipc.py
  shm_ipc.py
  Python_4S_Ultrasonic_202604v3.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  OPTIONAL
)
