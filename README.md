# ROVLink S3

ROVLink S3 包含水下机器人主板固件、手持遥控器和网页调试台。主板和遥控器均使用 ESP32-S3-N16R8。主板驱动左右水平推进器和一个垂直推进器，采集姿态、水压、水温、相对深度和超声距离。遥控器和网页调试台通过 RS485 或 LoRa 使用同一套命令，查看遥测并切换控制权。

## 先试网页模拟

安装 Node.js 后，在仓库根目录运行：

```sh
node rov_web_tests/serve.mjs
```

用桌面 Chrome 或 Edge 打开 <http://127.0.0.1:8765/>，点击 **进入模拟**。总览会显示传感器和推进器状态。打开「水下视图」可查看三维姿态并设置软件零点。在「通信管理」点击 **握手**，打开「原始串口」可看到 `ACK,HELLO`。点击 **运行测试** 可检查两条链路的控制权切换。[调试台说明](rov_web_tests/README.md)

## 连接 ESP32-S3 主板

1. 按[固件接线表](rov_firmware/README.md#接线)核对板型、传感器供电和推进器引脚。首次上电先断开推进器动力电源。
2. 安装 PlatformIO Core，从仓库根目录构建：

   ```sh
   pio run -d rov_firmware
   ```

3. 用原生 USB 接入主板。执行 `pio device list` 查到串口后，运行 `pio run -d rov_firmware -t upload --upload-port PORT`，将 `PORT` 替换为实际端口。
4. 在「总览」为 RS485 或 LoRa 选择串口，在「通信管理」发送 `HELLO` 和 `STATUS`。主固件使用 M1（左）、M2（垂直）、M4（右），M3 为备用。确认上电后各推进器均为 `OFF` 再做方向测试。

**通信中断后，主板保持最后的推进器输出。** 主动断开前发送 `MOVE,STOP`，等待 `OK,MOTION,STOP`。任一链路都可以发送 `ESTOP` 停车并锁定驱动。[控制权与急停协议](rov_firmware/PROTOCOL.md#系统与控制权)

## 接入手持遥控器 V2

**RS485 需要两端分别接 EN，并更新两块 ESP32-S3 的固件。** 断电后，将遥控器 GPIO6 接本机 TTL485 第 5 脚，机器人主板 GPIO17（CN3B）接本机模块 EN。两个 EN 独立控制，不能互连。原版遥控器 PCB 没有这条走线，见[两端接线和验证](rov_firmware/README.md#rs485-方向控制)。

从仓库根目录单独构建遥控器固件。

```sh
pio run -d remote_controller/firmware
```

V2 固件沿用 V3.3 PCB，暂不接入拨杆。按[遥控器说明](remote_controller/README.md)核对接线并烧录，首次联调保持推进器动力断开。开机直接进入信息页。长按 **FUNC** 2 秒在信息、摇杆测试和方向设置三页之间切换。摇杆测试页松开双杆、长按 **A** 2 秒校准中位。方向设置页还可交换遥控器 UART0 的 TX/RX 引脚。

若此前用网页控制，先在网页停车并确认控制权已释放。遥控器信息页待机时按 **B** 切换 RS-485 和 LoRa，按 **STOP** 按各项有效读数分别归零水深、测距和姿态。**每次开机默认高档，满杆可达 PWM 255。** 链路就绪、双杆回中后，短按 **FUNC** 可换档，按 **A** 启用。**控制中 A 或 B 停车退出，STOP 立即请求急停锁定。**

## 工程导航

| 入口 | 内容 |
| --- | --- |
| [集成固件](rov_firmware/README.md) | PlatformIO 工程、板卡接线、LoRa 配置和实机联调步骤 |
| [手持遥控器](remote_controller/README.md) | V3.3 PCB、装配手册、遥控器固件、摇杆校准、方向设置和双端联测 |
| [串口协议](rov_firmware/PROTOCOL.md) | 推进器命令、双链路仲裁、传感器单位、二进制遥测帧与 CRC |
| [网页调试台](rov_web_tests/README.md) | 总览操作台、三维水下姿态、历史曲线、CSV 导出和串口联调 |
| [传感器 SDK](sensor-sdk/README.md) | 便携 C 驱动、ESP32 桥接固件和 Python 调试器 |
| [台架示例](examples/README.md) | 独立电机台架、压力探头和超声探头测试，各示例附对应的接线与入口 |

## 主机测试

安装 Python 3 及本机 GCC/G++（也支持通过 `CC`、`CXX` 指定 Clang），从仓库根目录执行：

```sh
python rov_firmware/test/host/run.py
python remote_controller/firmware/test/host/run.py
```

第一条命令用模拟串口、PWM 和传感器快照测试主板命令循环，覆盖推进器混控、急停、双链路仲裁和遥测分帧。第二条测试遥控器输入和彩屏渲染，并直接链接本仓库的主板源码做双端联测。实机验收见[主板联调](rov_firmware/README.md#联调)和[遥控器台架验收](remote_controller/firmware/README.md#台架验收)。

本项目原创代码采用 [MIT 许可证](LICENSE)。
