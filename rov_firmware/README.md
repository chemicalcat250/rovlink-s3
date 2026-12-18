# 水下机器人 ESP32-S3-N16R8 集成固件

固件控制三台推进器，并采集姿态、水压、水温、相对深度和超声距离。LoRa 与 RS485 共用同一套[串口协议](PROTOCOL.md)，可接入[手持遥控器 V2](../remote_controller/README.md)和[综合遥测测试页](../rov_web_tests/telemetry.html)。

**通信中断后，推进器会保持最后一次输出，控制权仍属于原链路。** 结束测试前发送 `MOVE,STOP`，收到 `OK,MOTION,STOP` 后再断开。若原链路已中断，可用另一条链路发出 `ESTOP` 并确认回包。

## 接线

下表列出本项目所用开发板的 GPIO 和物理脚号，LoRa 使用实机核对后的接线。收发方向以 ESP32-S3 为准。更换开发板时请按 GPIO 核对板上标注。

| 功能 | GPIO | 总表物理脚 | 参数 |
| --- | --- | --- | --- |
| M1 左侧水平推进器 | A 39，B 40 | 14，15 | 方向反转，20 kHz、8 位 PWM |
| M2 垂直推进器 | A 41，B 42 | 16，17 | 方向反转，20 kHz、8 位 PWM |
| M3 备用 | A 16，B 15 | 36，37 | GPIO 双低 |
| M4 右侧水平推进器 | A 7，B 6 | 38，39 | 20 kHz、8 位 PWM |
| RS485 模块 | TX0 44，RX0 43，EN 17 | 20，21，35 | 115200、8N1，UART0 的 RTS 控制 EN |
| LoRa 模块 | TX1 4，RX1 5 | 41，40 | 115200、8N1，透明传输 |
| DYP-L08 UART 受控版 | TX2 2，RX2 1 | 18，19 | 115200、8N1，5 V TTL 经电平转换 |
| Yabo IMU、WT-DP03 水压探头 | SDA 8，SCL 9 | 33，30 | 同一条 3.3 V I²C 总线，7 位地址分别为 `0x23`、`0x76` |
| 原生 USB | D− 19，D+ 20 | 3，4 | 烧录与诊断 |

- RS485 模块的方向按下表核对。若开发板板载 USB 转串口桥仍与 UART0 相连，要避免桥与 RS485 收发器同时驱动 GPIO44。
- 水压探头接 3.3 V 供电并共地，使用能在 I²C 上读到 `0x76` 的 WTMS5837-02BA 直连侧。软件开漏总线约 50 kHz，启用内部上拉。台架并联曾间歇掉线，共线验收时检查上拉、电平和上升沿。
- DYP-L08 用 5 V 供电并共地。探头 TX 经电平转换接主板 GPIO1，主板 GPIO2 经电平转换接探头 RX。固件每 500 ms 触发一次，当前量程设为 50–8000 mm。L08B 的最小距离按实物型号改为 80 mm。
- GPIO39～42、GPIO7 和 GPIO6 用于推进器 PWM。调试可用原生 USB，首次上电先断开推进器动力电源，确认各输出的启停和方向。上电复位期间由驱动器的硬件默认态保证静止。

### RS485 方向控制

V2 使用高电平发送、低电平接收的半双工模块。**先断电，分别接好本机模块 EN，再更新主板和遥控器固件。** 两根 EN 线彼此独立，不接到开发板复位脚。遥控器 V3.3 原版 PCB 上第 5 脚 EN 未布线，需补线。

商家提供的 MAX485 电路图中，模块 TXD 连芯片 RO（输出），RXD 连芯片 DI（输入）。两端实测通信的映射均为 **TX44 RX43**。正式遥控器若保存过引脚设置，请核对方向页。

| 接口 | 遥控器 V3.3 | 机器人主板（默认配置所需接法） |
| --- | --- | --- |
| ESP32 → 模块输入 RXD / DI | GPIO44 → TTL485 第 3 脚 | GPIO44 → RXD |
| ESP32 ← 模块输出 TXD / RO | GPIO43 ← TTL485 第 2 脚 | GPIO43 ← TXD |
| ESP32 → 本机模块 EN | GPIO6（插座第 39 脚）→ TTL485 第 5 脚 | GPIO17（CN3B，插座第 35 脚）→ EN |

两端各自与本机模块共地，差分线 A 接 A、B 接 B。按模块的信号方向核对 TXD 和 RXD 丝印。GPIO6 在机器人主板上用于 M4，GPIO17 在遥控器上用于 STOP，请区分两块板的引脚。

GPIO44 与板载串口桥共线。两板用原生 USB 调试，UART 插口留空。共用的 [Rs485Tx.h](../common/Rs485Tx.h) 在发送时开启 GPIO44 的 3 档驱动，确认 UART 发完且 EN 回低后释放输出。数字通信测试无法测出争用电流。

启动时保持 EN 为低。进入 [UART 半双工模式](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/uart.html)后，驱动在发送时拉高 EN，最后一位发完后拉低。主板在收到请求后先执行命令，回包前预留 2 ms 换向。若串口或方向控制初始化失败，主板禁用 RS485，LoRa 可独立使用。

保持推进器动力断开。主板原生 USB 启动日志应显示 `RS485 RX=43 TX=44 EN=17 HALF_DUPLEX`。遥控器选择 RS485 后应收到 `ACK,HELLO`。用逻辑分析仪检查两路 EN，空闲时都为低，请求时只有 GPIO6 为高，回复时只有 GPIO17 为高。

### 屏幕联调

在本目录用 `pio run -e rov-link-test` 构建台架版，遥控器配套 `rc-link-test`。保留仓库根目录的 `common` 文件夹。此环境不初始化推进器 PWM，保持八个电机引脚低，拒绝两路驱动命令。主板对 `LINK` 回复 `LINK,NONE,BENCH`，每秒通过原生 USB 打印请求、已交给 UART 的回复、帧错误计数。默认环境 `esp32-s3-n16r8` 仍是带电机控制的正式版。

### DX-LR22 模块配置

地面端用 USB 转 TTL 配置。转接器的信号用 3.3 V，TX/RX 交叉并共地，模块使用稳定的 5 V 供电。串口助手先用模块当前波特率，出厂为 9600、8N1。焊在主控上的模块可经 ESP32-S3 临时串口桥接草图配置。电脑经主板原生 USB 使用 115200，桥接的 UART1 按模块当前波特率打开，RX 为 GPIO5，TX 为 GPIO4。[厂商技术手册](https://www.szdx-smart.com/static/upload/2025/12/05/202512053821.pdf)

使用文本发送并追加 CRLF。逐条发送 `+++`、`AT+BAUD7` 和 `AT+RESET`。等 `Entry AT` 后写入波特率，等 `OK` 后重启。重启后模块的 UART 改用 115200、8N1。主控配置完成后烧回集成固件。[厂商串口应用指导](https://www.szdx-smart.com/static/upload/2025/12/11/202512113214.pdf)

LoRa 综合遥测可在重启前对两端写入 `AT+LEVEL4`、`AT+PACKET3` 和 `AT+DRSSI0`。两端继续使用已配对的相同信道和透明传输模式。LEVEL4 标称空口约 10.4 kbps，以网页显示的实收样本率判断实际表现。[厂商串口应用指导](https://www.szdx-smart.com/static/upload/2025/12/11/202512113214.pdf)

## 编译与烧录

目标为 ESP32-S3-N16R8，16 MB Quad Flash、8 MB Octal PSRAM。PlatformIO 使用 Espressif32 6.13.0、Arduino 2.0.17 及 16 MB 分区表。[乐鑫模组数据手册](https://documentation.espressif.com/esp32-s3-wroom-1_wroom-1u_datasheet_cn.pdf)

安装 PlatformIO Core，在仓库的 `rov_firmware/` 目录执行以下命令。将 `COMxx` 换成主板原生 USB 的实际串口。需要手动进入下载模式时，按住 BOOT，按一下复位，松开 BOOT。

```text
pio run
pio run -t upload --upload-port COMxx
```

## 联调

1. 分别经 RS485 和 LoRa 发送 `HELLO`、`STATUS`、`LINK`。上电应回 `LINK,NONE,READY`，三台推进器应为 `OFF`。
2. 测量 M3 A/B 保持低电平。低占空比逐台核对 M1 左侧、M4 右侧和 M2 垂直的实际推力方向，再核对 `MOVE,FWD,60`、`MOVE,UP,60`、`MOVE,MIX,60,20` 和 `MOVE,STOP`。
3. 让一端占用控制，另一端查询并发 `ESTOP`。确认输出停止，普通驱动命令返回 `ERR,ESTOP_ACTIVE`。执行 `RESET` 后确认输出仍为零，再从另一端发送驱动命令。
4. 静止时检查 IMU 的加速度模长接近 9.8 m/s²，并核对机器人安装轴。压力探头置于水面时发送 `ZERO,DEPTH`，等查询显示 `OK` 后验证深度随浸没距离增加。让 IMU 与水压探头同时运行，观察状态和样本年龄。
5. 用水下已知距离的目标验证超声距离。传感器 SDK 的台架记录只有收到校验正确的超量程回包，实际测距仍需在装机后验收。
6. 打开[综合遥测页](../rov_web_tests/telemetry.html)并开启连续读取。页面显示三类传感器的合并快照、每包字节数、实收样本率、跳过帧和坏包数量。固件以 30 Hz 整理快照，水压与超声沿用各自的采样周期。

本机测试通过替代串口、PWM 与传感器接口执行实际固件的命令循环。使用带 GCC 或 Clang 的 Python 环境运行 `python test/host/run.py`。混控、急停、控制权、分帧和数据快照由此验证，电气时序与水下数据由实板验证。

## 源码导读

- [BoardConfig.h](include/BoardConfig.h) 定义引脚与总线配置。[Motor.cpp](src/Motor.cpp) 驱动单个推进器，[MotionController.cpp](src/MotionController.cpp) 负责整机运动与混控。
- [Sensors.cpp](src/Sensors.cpp) 调度 IMU、水压探头和超声测距。压力转换分阶段进行，使 IMU 可在压力转换期访问共享总线。
- [robot_sensors.c](src/robot_sensors.c) 提供帧解码、水压补偿与相对深度换算。
