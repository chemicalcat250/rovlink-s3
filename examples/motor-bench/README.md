# 水下机器人控制系统技术说明

## 1. 系统概述

本系统采用 **ESP32-S3 + LoRa + 三电机推进器** 的控制结构，实现水下机器人的单电机控制、基础运动控制以及前进/转向混合控制。构建命令、接线及网页启动方式见[台架示例索引](../README.md)。[配套网页](index.html)

整体通信与控制链路如下：

```text
网页控制端
    │
    │ USB Serial
    ▼
LoRa A
    │
    │ LoRa 无线通信
    ▼
LoRa B
    │
    │ UART
    ▼
ESP32-S3
    │
    ├── Motor
    │     ├── M1 垂直电机
    │     ├── M2 左水平电机
    │     └── M3 右水平电机
    │
    └── MotionController
          ├── 前进
          ├── 后退
          ├── 左转
          ├── 右转
          ├── 上升
          ├── 下降
          └── 混合控制
```

系统主要分为四层：

```text
网页控制层
    ↓
串口 / LoRa 通信层
    ↓
main.cpp 指令解析层
    ↓
MotionController / Motor 控制层
```

---

# 2. 硬件配置

## 2.1 ESP32-S3

主控使用：

```text
ESP32-S3-DevKitM-1
```

USB 串口主要用于：

- 网页控制
- Serial Monitor 调试
- 查看 ESP32 返回信息

USB Serial：

```text
115200 baud
```

---

## 2.2 LoRa 串口

LoRa 使用 ESP32 的 `Serial1`：

| 功能 | GPIO |
|---|---:|
| 主控 RX（接模块 TX） | GPIO4 |
| 主控 TX（接模块 RX） | GPIO5 |
| 波特率 | 9600 |

通信格式：

```text
9600 baud
8N1
无流控
```

通信结构：

```text
电脑
 │
 │ USB
 ▼
USB-TTL
 │
 ▼
LoRa A
 ))) 无线 )))
LoRa B
 │
 │ UART
 ▼
ESP32-S3
```

---

# 3. 三个电机配置

当前系统使用三个有刷直流电机。

| 电机 | 用途 | IN1 | IN2 | PWM |
|---|---|---:|---:|---|
| M1 | 垂直推进 | GPIO39 | GPIO40 | CH0 / CH1 |
| M2 | 左水平推进 | GPIO41 | GPIO42 | CH2 / CH3 |
| M3 | 右水平推进 | GPIO16 | GPIO15 | CH4 / CH5 |

Motor 对象：

```cpp
Motor motorA(47, 21, 0, 1, true);
Motor motorB(37, 38, 2, 3, true);
Motor motorC(40, 41, 4, 5, false);
```

其中最后一个参数：

```cpp
invertDirection
```

用于修正不同电机安装方向造成的物理旋转方向差异。

当前实际方向约定为：

```text
Motor FORWARD → 电机顺时针
Motor REVERSE → 电机逆时针
```

---

# 4. Motor 底层控制层

`Motor` 是最底层的电机驱动类。

文件：

```text
Motor.h
Motor.cpp
```

主要负责：

- GPIO 初始化
- PWM 初始化
- 电机启动
- 电机停止
- 电机速度设置
- 电机方向设置
- 滑行停止
- 刹车停止

---

## 4.1 PWM

当前 Motor 使用 ESP32 LEDC 硬件 PWM：

```text
PWM frequency：20 kHz
PWM resolution：8 bit
```

速度范围：

```text
0 ~ 255
```

因此：

```text
0   = 停止
255 = 最大速度
```

---

## 4.2 Motor 基本状态

Motor 内部主要维护：

```text
speed
direction
enabled
stopMode
pwmReady
invertDirection
```

其中：

```text
speed
```

表示当前速度。

```text
direction
```

表示：

```text
FORWARD
REVERSE
```

```text
enabled
```

表示电机是否处于启动状态。

---

# 5. Motor 指令逻辑

单电机控制主要分为三个独立部分：

```text
速度
方向
启停
```

三者不是绑定关系。

例如：

```text
M2,SPD,100
```

只修改速度。

```text
M2,DIR,F
```

只修改方向。

```text
M2,ON
```

只负责启动。

```text
M2,OFF
```

只负责停止。

因此网页端可以分别控制：

```text
速度 ←→ 方向 ←→ ON/OFF
```

---

# 6. 单电机指令协议

网页发送到 ESP32 的单电机指令格式：

```text
M<电机号>,<操作>,<参数>
```

---

## 6.1 设置速度

```text
M1,SPD,100
M2,SPD,150
M3,SPD,200
```

含义：

```text
设置对应电机速度
```

速度范围：

```text
0 ~ 255
```

例如：

```text
M2,SPD,100
```

表示：

```text
M2 当前速度 = 100
```

如果电机正在运行，则速度会立即改变。

---

## 6.2 设置方向

顺时针：

```text
M2,DIR,F
```

逆时针：

```text
M2,DIR,R
```

其中：

```text
F = FORWARD
R = REVERSE
```

方向控制与 ON/OFF 分离。

也就是说：

```text
DIR,F
```

不是启动命令。

---

## 6.3 启动

```text
M2,ON
```

表示：

```text
使用当前保存的速度和方向启动 M2
```

例如当前：

```text
速度 = 120
方向 = F
```

执行：

```text
M2,ON
```

之后 M2 开始运行。

---

## 6.4 停止

```text
M2,OFF
```

表示：

```text
停止 M2
```

当前 Motor 默认采用滑行停止方式：

```text
COAST
```

---

# 7. Motor 方向改变的特殊逻辑

当前 `Motor::setDirection()` 在方向发生改变时，会先关闭当前输出，然后改变方向。

因此：

```text
电机运行
    ↓
DIR,F
    ↓
改变方向
```

不会直接瞬间反向，而是先停止输出。

因此网页端**不需要**在方向按钮后自动追加：

```text
ON
```

方向按钮只负责：

```text
改变方向
```

启动仍由：

```text
ON
```

负责。

---

# 8. MotionController 运动控制层

`MotionController` 建立在三个 `Motor` 对象之上。

主要作用不是直接操作 GPIO，而是把：

```text
前进
后退
左转
右转
上升
下降
```

转换成三个电机的速度和方向。

结构：

```text
MotionController
       │
       ├── Motor M1
       ├── Motor M2
       └── Motor M3
```

---

# 9. 三电机运动分工

当前安装方式：

```text
        前方

   M2          M3
 左水平      右水平

        M1
      垂直
```

因此：

```text
M1 → 上下运动
M2 + M3 → 水平运动
```

---

# 10. 基础运动指令

## 10.1 前进

```text
MOVE,FWD,100
```

控制：

```text
M2 = Forward 100
M3 = Forward 100
M1 = Stop
```

即：

```text
左轮 → 前进
右轮 → 前进
```

---

## 10.2 后退

```text
MOVE,BACK,100
```

控制：

```text
M2 = Reverse 100
M3 = Reverse 100
M1 = Stop
```

---

## 10.3 左转

```text
MOVE,LEFT,100,100
```

控制：

```text
M2 = Reverse 100
M3 = Forward 100
```

形成左右差速：

```text
左侧 ←
右侧 →
```

实现左转。

---

## 10.4 右转

```text
MOVE,RIGHT,100,100
```

控制：

```text
M2 = Forward 100
M3 = Reverse 100
```

形成相反方向的差速：

```text
左侧 →
右侧 ←
```

实现右转。

---

## 10.5 上升

```text
MOVE,UP,100
```

控制：

```text
M1 = 上升方向
速度 = 100
```

M2、M3 不参与。

---

## 10.6 下降

```text
MOVE,DOWN,100
```

控制：

```text
M1 = 下降方向
速度 = 100
```

M2、M3 不参与。

---

## 10.7 停止

```text
MOVE,STOP
```

停止运动控制使用的三个电机。

---

# 11. 混合控制

基础运动只能选择：

```text
前进
后退
左转
右转
```

混合控制则允许同时控制：

```text
前进速度
+
转向速度
```

指令：

```text
MOVE,MIX,100,30
```

其中：

```text
100 = forwardSpeed
30  = yawSpeed
```

MotionController 根据两个参数计算左右电机速度。

基本关系：

```text
leftSpeed  = forwardSpeed - yaw
rightSpeed = forwardSpeed + yaw
```

例如：

```text
前进 = 100
转向 = 30
```

得到：

```text
左电机 = 70
右电机 = 130
```

因此机器人在前进的同时发生转向。

---

# 12. 混合控制速度限制

混合控制最终速度不能超过：

```text
255
```

如果计算后的左右速度超过范围，MotionController 会进行比例缩放。

例如：

```text
forward = 200
yaw     = 100
```

理论计算：

```text
left  = 100
right = 300
```

由于：

```text
300 > 255
```

系统会进行比例缩放，避免超过最大速度。

---

# 13. 转向增益

混合控制中还可以使用：

```text
MIXCFG,<gain>
```

设置转向增益。

例如：

```text
MIXCFG,100
```

表示：

```text
yaw × 100%
```

如果：

```text
MIXCFG,50
```

则：

```text
实际转向量 = yaw × 50%
```

用于调整机器人转向灵敏度。

---

# 14. 网页控制逻辑

网页端主要分为三个控制区域：

```text
┌──────────────────────┐
│     单电机控制       │
├──────────────────────┤
│     运动控制         │
├──────────────────────┤
│     混合控制         │
└──────────────────────┘
```

---

# 15. 单电机网页控制

每个电机包含：

```text
速度滑块
顺时针
逆时针
ON
OFF
```

控制关系：

```text
速度滑块
    ↓
M1,SPD,x

顺时针
    ↓
M1,DIR,F

逆时针
    ↓
M1,DIR,R

ON
    ↓
M1,ON

OFF
    ↓
M1,OFF
```

---

## 15.1 实时调速

网页速度滑块不是只修改网页显示值。

电机运行过程中拖动滑块：

```text
滑块变化
    ↓
M1,SPD,x
    ↓
ESP32
    ↓
Motor.setSpeed()
    ↓
PWM立即改变
```

因此可以在电机运行过程中实时调速。

---

# 16. 网页速度发送节流

由于速度滑块可能在短时间内产生大量事件，因此网页端增加约：

```text
50 ms
```

的节流机制。

例如用户快速拖动：

```text
100
105
110
115
120
125
130
...
```

不会每一个变化都立即发送。

而是：

```text
保留最新值
    ↓
约50 ms发送一次
```

这样可以减少：

```text
网页
 ↓
USB Serial
 ↓
LoRa
```

产生的大量指令。

---

# 17. 滑块结束时补发最终值

在拖动过程中采用约 50 ms 节流。

拖动结束后，网页还会确保最终值被发送。

例如最终停在：

```text
157
```

则最终保证发送：

```text
M2,SPD,157
```

避免因为节流导致最后一个值没有真正发送出去。

---

# 18. 运动控制网页逻辑

运动控制同样将：

```text
方向
速度
ON/OFF
```

分开。

例如用户选择：

```text
前进
```

此时只是选择：

```text
FWD
```

并不会立即启动。

然后调整：

```text
速度 = 100
```

最后点击：

```text
ON
```

网页发送：

```text
MOVE,FWD,100
```

---

# 19. 运动控制实时调速

如果机器人已经处于运动状态：

```text
MOVE,FWD,100
```

此时用户把速度滑块改成：

```text
150
```

网页会实时发送：

```text
MOVE,FWD,150
```

因此：

```text
运动方向不变
速度实时改变
```

停止仍然由：

```text
MOVE,STOP
```

完成。

---

# 20. 混合控制网页逻辑

混合控制有两个主要参数：

```text
前进速度
转向速度
```

例如：

```text
前进速度 = 100
转向速度 = 30
```

网页发送：

```text
MOVE,MIX,100,30
```

运行过程中修改任意一个滑块：

```text
前进速度
        ↓
实时重新发送

转向速度
        ↓
实时重新发送
```

同样使用约：

```text
50 ms
```

节流。

---

# 21. ON / OFF 控制原则

当前系统采用：

```text
参数设置
    ↓
ON启动
    ↓
运行
    ↓
参数实时调整
    ↓
OFF停止
```

而不是：

```text
点击方向按钮 = 启动
```

因此：

### 单电机

```text
DIR → 改方向
SPD → 改速度
ON  → 启动
OFF → 停止
```

### 运动控制

```text
方向 → 选择运动
速度 → 设置速度
ON   → 启动运动
OFF  → 停止运动
```

### 混合控制

```text
前进速度 → 设置
转向速度 → 设置
ON       → 启动
OFF      → 停止
```

---

# 22. main.cpp 的作用

`main.cpp` 是系统的核心入口。

主要负责：

```text
1. 初始化 ESP32
2. 初始化 Serial
3. 初始化 LoRa Serial1
4. 创建 Motor 对象
5. 创建 MotionController
6. 接收 LoRa 指令
7. 解析指令
8. 调用 Motor / MotionController
9. 返回状态信息
```

整体关系：

```text
LoRa收到字符串
       ↓
    main.cpp
       ↓
 ┌─────┴─────┐
 ↓           ↓
Motor    MotionController
 ↓           ↓
电机       三电机运动
```

---

# 23. 当前主要指令协议总表

## 单电机

| 指令 | 功能 |
|---|---|
| `M1,SPD,100` | M1 设置速度 |
| `M2,SPD,150` | M2 设置速度 |
| `M3,SPD,200` | M3 设置速度 |
| `M1,DIR,F` | M1 顺时针 |
| `M1,DIR,R` | M1 逆时针 |
| `M1,ON` | M1 启动 |
| `M1,OFF` | M1 停止 |

---

## 基础运动

| 指令 | 功能 |
|---|---|
| `MOVE,FWD,100` | 前进 |
| `MOVE,BACK,100` | 后退 |
| `MOVE,LEFT,100,100` | 左转 |
| `MOVE,RIGHT,100,100` | 右转 |
| `MOVE,UP,100` | 上升 |
| `MOVE,DOWN,100` | 下降 |
| `MOVE,STOP` | 停止运动 |

---

## 混合控制

| 指令 | 功能 |
|---|---|
| `MOVE,MIX,100,30` | 前进100、转向30 |
| `MIXCFG,100` | 设置转向增益 |

---

## 系统控制

| 指令 | 功能 |
|---|---|
| `HELLO` | 通信测试 |
| `PING` | 连通性测试 |
| `STATUS` | 查询系统状态 |
| `ESTOP` | 急停 |
| `RESET` | 解除急停/恢复状态 |

---

# 24. STATUS 状态信息

系统状态信息主要包含：

```text
M1
M2
M3
ESTOP
```

典型结构：

```text
STATUS,M1,<ON/OFF>,<speed>,<F/R>;
M2,<ON/OFF>,<speed>,<F/R>;
M3,<ON/OFF>,<speed>,<F/R>;
ESTOP,<0/1>
```

例如：

```text
STATUS,M1,ON,100,F;M2,ON,150,F;M3,ON,150,F;ESTOP,0
```

可以用于网页端显示当前系统状态。

---

# 25. 急停

系统提供：

```text
ESTOP
```

用于紧急停止。

急停的优先级高于普通运动控制。

正常控制：

```text
MOVE,FWD,100
```

急停：

```text
ESTOP
```

之后应停止运动输出。

系统状态通过：

```text
STATUS
```

查看：

```text
ESTOP,1
```

表示当前处于急停状态。

---

# 26. 软件结构

项目文件按以下方式组织：

```text
motor-bench/
├── include/
│   ├── Motor.h
│   └── MotionController.h
├── src/
│   ├── main.cpp
│   ├── Motor.cpp
│   └── MotionController.cpp
├── platformio.ini
└── index.html
```

其中：

```text
Motor
```

负责：

```text
单个电机
```

```text
MotionController
```

负责：

```text
多个电机组成的运动
```

```text
main.cpp
```

负责：

```text
通信 + 指令解析 + 系统调度
```

网页负责：

```text
用户操作 + 指令发送 + 状态显示
```

---

# 27. 完整控制链路

以网页点击“前进”为例：

```text
网页
 │
 │ MOVE,FWD,100
 ▼
USB Serial
 │
 ▼
LoRa A
 │
 │ 无线
 ▼
LoRa B
 │
 ▼
ESP32 Serial1
 │
 ▼
main.cpp
 │
 ▼
MotionController::execute()
 │
 ├── M2 Forward 100
 └── M3 Forward 100
       │
       ▼
     Motor
       │
       ▼
     PWM
       │
       ▼
     电机
```

---

# 28. 实时调速链路

例如 M2 正在运行：

```text
M2 = 100
```

用户把网页滑块调整到：

```text
180
```

过程：

```text
网页滑块
   ↓
M2,SPD,180
   ↓
LoRa
   ↓
main.cpp
   ↓
Motor.setSpeed(180)
   ↓
LEDC PWM
   ↓
M2速度立即变化
```

整个过程中不需要重新点击 ON。

---

# 29. 当前系统控制原则总结

```text
单电机控制
├── SPD  → 实时改变速度
├── DIR  → 改变方向
├── ON   → 启动
└── OFF  → 停止

基础运动
├── FWD  → 前进
├── BACK → 后退
├── LEFT → 左转
├── RIGHT→ 右转
├── UP   → 上升
├── DOWN → 下降
└── STOP → 停止

混合控制
├── Forward Speed → 前进速度
├── Yaw Speed     → 转向速度
├── ON            → 启动
└── OFF           → 停止

通信
├── USB Serial
├── LoRa A
├── LoRa B
└── ESP32 Serial1

底层
├── Motor
├── PWM
└── GPIO
```

---

# 30. 系统当前版本特点

当前系统已经形成从：

```text
网页
 ↓
LoRa
 ↓
ESP32
 ↓
指令解析
 ↓
运动控制
 ↓
电机控制
```

的完整控制链路。

核心特点：

1. **三电机独立控制**
2. **单电机速度实时调节**
3. **方向与启停分离**
4. **前进、后退、左转、右转、上升、下降**
5. **前进 + 转向混合控制**
6. **运动过程中实时调速**
7. **网页滑块约 50 ms 节流**
8. **LoRa 无线控制**
9. **急停控制**
10. **STATUS 状态查询**
11. **Motor 与 MotionController 分层设计**

该结构后续可以继续扩展为更多高级运动控制，例如：

```text
速度闭环
姿态控制
深度控制
航向控制
自动定点
传感器融合
PID控制
```

而不需要改变现有的底层 `Motor` 基础结构。
