# WT-DP03 水深压力传感器

- I²C 直连侧接 GPIO8（SDA）、GPIO9（SCL）和 GND，7 位地址为 `0x76`。上拉接兼容的 3.3 V 逻辑电源，按模组规格供电。网页桥在直连水深模式使用 50 kHz。
- 在 `sensor-sdk/` 内将 `COMxx` 替换为实际串口后运行 `pio run -d web_bridge -t upload --upload-port COMxx`，再运行 `start_debugger.cmd`。选水深页、实际串口和 115200 后连接。带 UART 转接板的模组使用匹配电平的串口适配器，波特率按模组设置。也可选择模拟。
- C 接口用于 I²C 直连。加入 SDK 的头文件与 C 源文件，零初始化 `robot_pressure_t`，调用 `robot_pressure_init` 读取并校验 PROM，再调用 `robot_pressure_read`。采集等待至少 24 ms，与 IMU 共用 I²C 时串行调用。
- 读数为温度 °C 和绝对压力 kPa。在水面平均几次压力作为零点，用 `robot_depth_m` 换算相对水深（m，向下为正）。补偿按 MS5837-02BA 实现，更换型号时核对补偿公式和允许深度。
