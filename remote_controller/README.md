# ROVLink S3 手持遥控器 V3.3

遥控器使用 ESP32-S3-N16R8 和 1.44 英寸 ST7735 彩屏。左杆控制前后和转向，右杆控制升降。屏幕显示水深、水温、超声距离和三路推进器的设定输出。拨杆在 LoRa 和 RS-485 间切换，两条链路均使用 [ROVLink 串口协议](../rov_firmware/PROTOCOL.md)。

![遥控器彩屏上的摇杆校准、运行和急停锁定画面](firmware/lcd-preview.png)

| 要做的事 | 入口 |
| --- | --- |
| 装配和检查引脚 | [V3.3 装配与开发手册（PDF）](hardware/水下机器人遥控器装配与开发手册.pdf) · [PCB 工程](hardware/remote-controller-v3.3.epro2) · [固件引脚表](firmware/include/RemoteBoard.h) |
| 烧录、校准和自检 | [固件使用说明](firmware/README.md) · [离线自检](firmware/README.md#离线自检) |
| 配置无线通信 | [DX-LR22 模块配置](../rov_firmware/README.md#dx-lr22-模块配置) · [遥控器接线与串口](firmware/README.md#接线与串口) |
| 联调和排查故障 | [按键与灯态](firmware/README.md#操作速查) · [台架验收](firmware/README.md#台架验收) · [主板固件](../rov_firmware/README.md) |

## 从仓库根目录构建和测试

主板与遥控器各有独立的 PlatformIO 工程。以下命令分别构建遥控器、运行无需接板的主机测试。

```sh
pio run -d remote_controller/firmware
python remote_controller/firmware/test/host/run.py
```

测试需要 Python 3 和支持 C++17 的 GCC/G++ 或 Clang。脚本先测试输入和屏幕，再将遥控器逻辑与 [主板命令循环](../rov_firmware/src/main.cpp) 编译到同一程序中，通过模拟串口联测。只运行遥控器自身测试时加 `--unit`。

## 首次联调

1. **断开推进器动力电源**，保留主板逻辑供电。按[烧录说明](firmware/README.md#构建更新与测试)选中遥控器的原生 USB 端口。按屏幕提示逐轴校准，回中后按 **A** 保存。
2. 在离线自检页检查三个轴的方向、回中值、按键和链路拨杆。自检期间不发送任何主板命令。松开按键重启，进入正常通信模式。
3. 主板按链路分配控制权，避免网页和遥控器同时在同一链路发送指令。切换控制端前先停车，确认 `LINK,NONE,READY` 和 M1、M2、M4 均为 `OFF`。
4. 选择链路，等黄灯每秒短闪一次，双杆回中至少 0.4 秒后点按 **A** 启用。低速逐轴检查，按 **B** 请求停车并退出控制，按 **STOP** 请求急停锁定。

**失联后主板可能保持上次输出。** 断开通信前确认收到 `OK,MOTION,STOP`，再检查控制权和三路输出。若无法确认，使用另一条可用链路急停并核实结果，或现场切断推进器动力。
