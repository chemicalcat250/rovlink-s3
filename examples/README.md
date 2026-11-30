# 独立台架示例

这些工程用于单独调试推进器或探头。整机使用 [ESP32-S3-N16R8 集成固件](../rov_firmware/README.md)及其[双链路网页调试台](../rov_web_tests/README.md)。以下目录均从仓库根目录起算。

| 示例 | 接线与串口 | 操作入口 |
| --- | --- | --- |
| [三推进器台架](motor-bench/README.md) | ESP32-S3-DevKitM-1。M1 垂直 GPIO39/40、M2 左侧 GPIO41/42、M3 右侧 GPIO16/15。主控 LoRa RX 为 GPIO4、TX 为 GPIO5，9600、8N1 | 用[配套控制页](motor-bench/index.html)连接地面端 LoRa 串口，发送 `HELLO`，预期回复 `ACK,HELLO`。主板 USB 调试输出为 115200 |
| [WT-DP03 水压探头](pressure/WT_DP03_Test/WT_DP03_Test.ino) | WTMS5837-02BA，3.3 V，SDA 接 GPIO8，SCL 接 GPIO9，I²C 地址 `0x76` | 串口 115200。将探头置于空气中，发送 `z` 记录参考压力，观察绝对压力、温度和相对水深。Arduino IDE 可直接打开草图 |
| [DYP-L08 超声探头](ultrasonic/src/main.cpp) | 受控 UART 版。主控 GPIO2 TX、GPIO1 RX，经电平转换交叉连接 5 V 探头，共地 | 串口 115200。程序周期性触发测距，打印原始字节及 `DISTANCE` 毫米值。`NO_RX` 表示未收到回复，`BAD_FRAME` 表示未找到有效帧 |

### 构建

安装 PlatformIO Core 后，在仓库根目录选择对应工程运行：

```sh
pio run -d examples/motor-bench
pio run -d examples/pressure
pio run -d examples/ultrasonic
```

压力与超声示例使用 ESP32-S3-DevKitC-1 的 8 MB Flash 默认配置。压力项目的 PlatformIO 和 Arduino IDE 共用同一份草图。板载 USB 转串口桥使用 UART 输出。若走原生 USB，按开发板接法开启 Arduino 的 **USB CDC On Boot**，或在对应 PlatformIO 环境添加 `build_flags = -DARDUINO_USB_CDC_ON_BOOT=1`。

### 两个电机网页的配套关系

在仓库根目录执行 `python -m http.server 8000 --bind 127.0.0.1 --directory examples`，用桌面 Chrome 或 Edge 访问以下地址。

- **三推进器台架**使用 [motor-bench](http://127.0.0.1:8000/motor-bench/)。首次核对引脚时断开推进器动力电源。断开串口前发送 `ESTOP` 并确认回包，再用 `STATUS` 确认三路均为 `OFF`。该台架在链路中断时保持上一次输出。
- **早期无线控制面板**使用 [legacy-radio-console](http://127.0.0.1:8000/legacy-radio-console/)。它面向另一版 9600 波特率固件，要求 `READY` 握手及 `STATE` 状态回报，发送空格分隔的 `RUN`、`STOP` 和 `BRAKE`。面板标示的三组引脚为 GPIO47/21、37/38、40/41。仓库只收录这版面板的[网页源码](legacy-radio-console/index.html)，其配套固件尚缺。
