# DYP-L08 超声波测距

ESP32-S3 实测方向为 **GPIO2（TX）→ 模组 RX，模组 TX → 电平转换 → GPIO1（RX）**。模组用 5 V 供电，与 ESP32 共地。UART 版为 TTL 5 V，使用适配 ESP32 3.3 V 逻辑的电平转换。带 A/B 的 RS485 版需匹配的 RS485 转接器。

## 网页调试

1. 使用 ESP32-S3 桥时，在 `sensor-sdk/` 内将 `COMxx` 替换为实际串口后运行 `pio run -d ultrasonic_bridge -t upload --upload-port COMxx`。也可使用匹配电平的 USB 串口适配器。
2. 运行 `start_debugger.cmd`，打开超声波页，选择实际串口、115200、UART 模式和字节触发后连接。触发字节是 `00`。网页提供曲线、原始帧、接收统计和模拟模式。
3. Modbus 设备在页面选 Modbus 模式，通过对应适配器查询寄存器。ESP32 桥固定使用 115200，模组改速率时应同步改桥的 `Serial1.begin`。

## C 接口

将 `include/robot_sensors.h` 和 `src/robot_sensors.c` 加入工程。C 接口支持标准四字节 UART 受控测距。

- 实现 `robot_ultrasonic_uart_t.exchange`，写入触发字节后在有界等待内读齐四字节，完整传输返回 0。调用 `robot_ultrasonic_read(&uart, blind_mm, range_mm, &distance_mm)`。已有串口收发时可直接调用 `robot_ultrasonic_decode`。
- 盲区和量程单位为 mm，按型号设置。台架示例用 50–8000 mm，L08B 盲区按手册为 80 mm。示例每 500 ms 或更久触发一次。
- 只有 `ROBOT_SENSOR_OK` 会更新距离。超时、校验错误和无效距离分别返回 `ROBOT_SENSOR_IO`、`ROBOT_SENSOR_CRC` 和 `ROBOT_SENSOR_DATA`。
