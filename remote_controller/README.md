# ROVLink S3 手持遥控器 V2

V2 固件沿用 V3.3 PCB、ESP32-S3-N16R8 和 1.44 英寸 ST7735 彩屏。默认使用 RS-485，按 **B** 切换 LoRa。U4 拨杆可以不装。左杆控制前后和转向，右杆控制升降。两条链路均使用 [ROVLink 串口协议](../rov_firmware/PROTOCOL.md)。

![实机界面渲染预览，从左到右为信息、摇杆测试、方向设置](firmware/lcd-preview.png)

**长按 FUNC 2 秒**进入下一页，松开后才能再次翻页。面板从左至右为 STOP、B、FUNC、A。

| 页面 | STOP | B | A |
| --- | --- | --- | --- |
| 信息 · 已连接待机 | 逐项归零水深、超声距离和 IMU | 切换 RS-485 / LoRa | 双杆回中后启用 |
| 信息 · 控制中 | **急停锁定** | 停车并退出 | 停车并退出 |
| 摇杆测试 | 高亮计数 | 高亮计数 | 点按计数，松开双杆后长按 2 秒校准中位 |
| 方向设置 | 保留 | 依次选择 M1、M2、M4、RS485 | 切换所选电机方向或 UART0 TX/RX 映射并保存 |

未连接时也可以按 **B** 换链路。查看[软件归零规则](firmware/README.md#一键归零)和[水平双桨混控](firmware/README.md#水平双桨混控)。

| 要做的事 | 入口 |
| --- | --- |
| 装配和检查引脚 | [V3.3 装配与开发手册（PDF）](hardware/水下机器人遥控器装配与开发手册.pdf) · [PCB 工程](hardware/remote-controller-v3.3.epro2) · [固件引脚表](firmware/include/RemoteBoard.h) |
| 烧录、校准和测试 | [固件使用说明](firmware/README.md) · [摇杆测试](firmware/README.md#摇杆测试与中位校准) |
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

**V2 接线变更**。原版 V3.3 PCB 的 TTL485 第 5 脚 EN 未布线。断电后从开发板插座第 39 脚（GPIO6）补线到本机模块 EN。机器人主板的模块 EN 另接主板 GPIO17。两块板都要更新固件，见[接线和验证](../rov_firmware/README.md#rs485-方向控制)。

1. **断开推进器动力电源**，保留主板逻辑供电。按[烧录说明](firmware/README.md#构建更新与测试)选中遥控器的原生 USB 端口。开机直接进入信息页，沿用已保存的摇杆校准或默认值。
2. 在摇杆测试页检查三个轴和四个按键。若松手后显示偏移，长按 **A** 2 秒[校准中位](firmware/README.md#摇杆测试与中位校准)。长按 **FUNC** 2 秒进入方向设置页，按需[切换 RS485 的 TX/RX](firmware/README.md#切换-rs485-收发引脚)。再次长按 **FUNC** 回到信息页。
3. 主板按链路分配控制权，避免网页和遥控器同时在同一链路发送指令。切换控制端前先停车，确认 `LINK,NONE,READY` 和 M1、M2、M4 均为 `OFF`。
4. 选择链路，等黄灯每秒短闪一次。**每次开机默认高档，满杆可达 PWM 255。** 首次逐轴检查时，双杆回中，短按一次 **FUNC** 切到低档 80，再点按 **A** 启用。控制中按 **A** 或 **B** 请求停车并退出，需要急停时按 **STOP**。

**失联后主板可能保持上次输出。** 断开通信前确认收到 `OK,MOTION,STOP`，再检查控制权和三路输出。若无法确认，使用另一条可用链路急停并核实结果，或现场切断推进器动力。
