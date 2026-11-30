# Yabo 九轴 IMU

- 接线使用 GPIO8 → SDA、GPIO9 → SCL、GND 共地。地址为 7 位 `0x23`，桥接使用 100 kHz，I²C 上拉接兼容的 3.3 V 逻辑电源，按模组规格供电。
- 在 `sensor-sdk/` 内将 `COMxx` 替换为实际串口后运行 `pio run -d web_bridge -t upload --upload-port COMxx`，再运行 `start_debugger.cmd`。选 Yabo IMU 页、实际串口、115200 后连接。无硬件时可选择模拟。
- 将 SDK 的 `include/robot_sensors.h` 和 `src/robot_sensors.c` 接入工程。配置 `robot_sensor_bus_t` 后调用 `robot_yabo_read(&bus, &sample)`。回调使用原始 7 位地址，每次收发以 STOP 结束，完整成功时返回 0。
- 输出加速度（m/s²）、角速度（rad/s）、磁力计原始计数、四元数（w/x/y/z）和欧拉角（roll/pitch/yaw，rad）。原始量和姿态分两次读。静止时加速度模长约 9.8 m/s²，沿安装轴分别旋转以确认方向。
