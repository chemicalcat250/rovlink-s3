# ROVLink S3 传感器 SDK

本目录提供独立的传感器 C 接口、ESP32-S3 台架示例，以及通过 Python 服务连接串口的浏览器调试器。以下命令以 `sensor-sdk/` 为工作目录。

## 模块说明

- [Yabo 九轴 IMU](debugger/imu/README.md)
- [WT-DP03 水深压力传感器](debugger/depth/README.md)
- [DYP-L08 超声波测距](debugger/ultrasonic/README.md)

## 网页调试器

安装 uv 和 Python 3.10 或更新版本，在 Windows 双击 `start_debugger.cmd`，或在任意平台执行以下命令。uv 会安装 pyserial，默认在浏览器打开 [本地调试台](http://127.0.0.1:8100/)。

```sh
cd debugger
uv run python server.py --open
```

在网页顶部选择 **Yabo IMU** 、**水深** 或 **超声波**，选择 ESP32 的实际串口，波特率保持 115200。切页后点连接，后端会自动断开上一页的串口。三个页面共用同一网页服务，每次连接一路。没有硬件时可选模拟。

Yabo 和水深使用 `web_bridge`，超声波使用 `ultrasonic_bridge` 或匹配电平的 USB 串口适配器。使用同一块板时，按当前调试的模块烧录对应桥接固件。烧录命令见各模块说明。`sensor-sdk/` 下的 PlatformIO 工程是 C 接口台架示例。水深页在 ESP32 桥接模式停用 UART 指令台，本机零点和曲线仍可用。停止服务按 Ctrl+C。

## 开始接线

| 模块 | I²C 7 位地址 | 数据 |
|---|---|---|
| Yabo 九轴 IMU | 0x23 | 加速度、角速度、磁力计原始值、四元数、欧拉角 |
| 水深压力传感器直连侧 | 0x76 | 绝对压力和温度，可换算水深 |

测试板是 ESP32-S3，GPIO8 接 SDA，GPIO9 接 SCL，两块模块与 ESP32 共地，示例使用 100 kHz。PCB 设计时确认两块模块的供电要求，I²C 上拉接兼容的 3.3 V 逻辑电源。带 UART 转接板的 WT-DP03 对外接口可能是串口，本包用于已经扫到 0x76 的直连侧。

## 先跑台架示例

用 PlatformIO 打开 `sensor-sdk/` 目录。运行 `pio run` 编译，运行 `pio device list` 确认串口。确认可以覆盖该板现有固件后，用 `pio run -t upload --upload-port COMxx` 烧录，再用 `pio device monitor -p COMxx -b 115200` 看输出。将 `COMxx` 替换为 `pio device list` 列出的实际串口。示例会分别打印三个模块的读数或状态码。超声波接 GPIO2（主控 TX）、GPIO1（主控 RX），接线电平详见模块说明。

## 接进控制程序

把 include/robot_sensors.h、src/robot_sensors.c 加入自己的工程。src/esp32_example.cpp 是 Arduino / PlatformIO 适配示例，已有主程序时可参考里面的收发回调和调用顺序。ESP-IDF 或其他框架改用项目自己的 I²C API 和延时函数。

- `robot_sensor_bus_t` 提供 write、read、delay_ms 和可选的上下文指针。收发回调仅在完整传输成功后返回 0，失败返回非 0。地址传入 7 位原值，底层 API 如需左移，应由回调处理。每次收发独立结束于 STOP。延时回调需实际等待至少指定毫秒数。
- `robot_yabo_read(&bus, &imu)` 周期读取 Yabo。加速度为 m/s²，角速度为 rad/s，磁力计为原始计数。欧拉角为 roll/pitch/yaw（rad），四元数为 w/x/y/z。原始量和姿态是两次读取，可能来自相邻更新。
- 声明 `robot_pressure_t pressure = {0};`，再调用 `robot_pressure_init(&bus, &pressure)`。这一步读取校准 PROM 并检验 CRC。上电或掉电恢复时执行，失败时稍后重试。
- 初始化成功后，每次用 `robot_pressure_read(&bus, &pressure, &sample)` 读取。输出温度 °C 和绝对压力 kPa。单次压力采集含至少 24 ms 转换等待，把它放到传感器采集任务里。
- `robot_depth_m(sample.pressure_kpa, surface_kpa, density_kg_m3)` 返回相对深度，单位 m，向下为正。下水前在水面静置，平均几次有效读数作为 surface_kpa。示例为演示取第一帧。淡水可先用 1000 kg/m³，海水可先用 1025 kg/m³。

- `robot_ultrasonic_read` 调用 UART 收发回调，校验 DYP-L08 标准四字节帧后输出 mm。无效、盲区或超量程读数不会写入输出。

读数成功才更新输出。状态码 0 表示成功，1 参数错误，2 总线收发失败，3 校验错误，4 水深未初始化，5 读数无效。共享 I²C 的调用应串行化。建议给有效样本加单调时间戳，失败时保留旧样本和旧时间戳，让控制循环判断数据是否过期。需要高频 IMU 时，可以后续把压力转换拆成发起转换和到时取数。

## 台架验收

1. 静止时加速度三轴合起来约 9.8 m/s²。按机器人的前、侧、竖直轴分别轻转，确认姿态方向与安装轴、正负号的对应关系。
2. 水深传感器在空气中读到约 101 kPa 是正常的。水面置零后，压力和相对深度应该随浸没深度上升。
3. 同时接入两块 I²C 设备，连续采样并检查错误计数和超时。水压补偿适用于 MS5837-02BA。更换探头型号时应核对料号、补偿公式与允许工作压力。
4. 将超声波探头对准量程内已知距离的目标，核对校验、距离和超量程状态。

水压补偿可对照 [Blue Robotics MS5837 实现](https://github.com/bluerobotics/BlueRobotics_MS5837_Library/blob/master/src/MS5837.cpp)。
