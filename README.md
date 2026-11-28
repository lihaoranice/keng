# keng

基于 STM32F407VET6 的四轮电机控制固件，包含四路电机 PWM、编码器测速、
闭环速度控制和 SSD1306 OLED 状态显示。

本文档同时面向：

- 嵌入式与电机控制开发人员
- 视觉、导航和上位机开发人员
- 负责整车接线、标定和联调的测试人员

> **当前状态（2026-11-29）**
>
> 四路电机闭环控制已经实现并通过 Debug/Release 编译验证。
>
> 当前固件**尚未实现 USART/蓝牙命令解析和遥测发送**。视觉与导航组现在
> 可以按照本文约定准备数据模型和协议，但不能直接向当前固件发送串口速度
> 命令。接入串口协议仍需要新增板端收发代码。

## 1. 系统概览

```text
视觉 / 导航上位机
        │
        │ 规划中的 USART 协议
        │ 目标轮速、停止、遥测
        ▼
STM32F407VET6
        │
        ├── Motor A：AT8236 + PWM + 编码器闭环
        ├── Motor B：AT8236 + PWM + 编码器闭环
        ├── Motor C：AT8236 + PWM + 软件正交编码器
        ├── Motor D：AT8236 + PWM + 编码器闭环
        └── SSD1306 OLED：显示 Motor A 实测/目标 RPM 和编码器状态
```

主控当前负责每个轮子的速度闭环。运动学分解、路径规划和视觉决策由上位机
或其他应用层完成，不在当前固件范围内。

## 2. 硬件配置

| 项目 | 配置 |
|---|---|
| MCU | STM32F407VET6，LQFP-100 |
| 主频 | 168 MHz |
| 电机驱动 | 4 × AT8236 |
| 电机控制方式 | 正负 PWM 油门 + 编码器闭环 |
| 调试与烧录 | J-Link，SWD |
| 本地显示 | 128 × 64 SSD1306，四线软件 SPI |
| 电机电源与逻辑参考 | 以整车原理图和实际接线为准 |

完整的板级引脚说明见 [引脚定义.md](./引脚定义.md)。

## 3. 电机编号和硬件映射

固件使用逻辑编号 `A`、`B`、`C`、`D`，不自动假设它们对应某个物理车轮。
装车前必须在整车接线表中记录实际位置，例如左前、左后、右前、右后。

| 电机 | IN1 / PWM | IN2 / PWM | PWM 定时器 | 编码器 |
|---|---|---|---|---|
| A | PB9 / TIM4_CH4 | PB8 / TIM4_CH3 | TIM4 | TIM2：PA15、PB3 |
| B | PE5 / TIM9_CH1 | PE6 / TIM9_CH2 | TIM9 | TIM3：PB4、PB5 |
| C | PE11 / TIM1_CH2 | PE9 / TIM1_CH1 | TIM1 | PB6、PB7 EXTI 软件四倍频 |
| D | PE14 / TIM1_CH4 | PE13 / TIM1_CH3 | TIM1 | TIM5：PA0、PA1 |

说明：

- 四路 PWM 频率均为 20 kHz。
- A、B、D 使用定时器硬件编码器接口。
- C 使用 PB6/PB7 双边沿中断进行软件四倍频，因为 TIM4 已用于 A 的 PWM，
  不能同时为 C 提供编码器计数。
- `J-Link` 只能使用 SWD；PA15、PB3、PB4 已释放给编码器，JTAG 必须关闭。

## 4. 控制架构

每个轮子拥有完全独立的状态：

```text
目标 RPM
   ↓
编码器增量
   ↓
RPM 换算与方向修正
   ↓
PID
   ↓
有符号 PWM 油门
   ↓
AT8236 正转、反转或停车
```

主要参数：

| 参数 | 当前值 |
|---|---:|
| 控制周期 | 10 ms |
| 编码器计数 | 3960 counts / 输出轴圈 |
| PID 初始参数 | Kp=0.10，Ki=0.10，Kd=0.0 |
| PID 输出限幅 | ±1.0 油门 |
| 上电目标速度 | 0 RPM |

速度定义：

```text
RPM = encoder_counts_per_second × 60 / 3960
```

正 RPM 表示该逻辑轮按已标定的前进方向旋转，负 RPM 表示反向旋转。最终正负
方向必须在车轮悬空时逐个测量和校正。

## 5. 固件内部接口

应用接口位于 `User/application.hh`：

```cpp
enum class MotorId : std::uint8_t {
    A,
    B,
    C,
    D
};

void set_wheel_rpm(MotorId motor, float rpm);
void stop_all_motors();
```

设置单个轮速：

```cpp
application::set_wheel_rpm(application::MotorId::A, 30.0f);
application::set_wheel_rpm(application::MotorId::B, 30.0f);
application::set_wheel_rpm(application::MotorId::C, 30.0f);
application::set_wheel_rpm(application::MotorId::D, 30.0f);
```

立即停止全部电机：

```cpp
application::stop_all_motors();
```

安全行为：

- 任意控制器初始化失败时，固件停止全部电机。
- 所有目标速度初始为零，烧录或复位后电机不会自动旋转。
- 目标为 0 RPM 时直接停止 PWM，不继续运行 PID。
- 当前没有自动通信超时停车，因为串口控制尚未实现。

## 6. 上位机通信硬件

板上有两个可用于上位机通信的串口位置：

| 接口 | 引脚 | 用途 |
|---|---|---|
| USART2 | PD5 = TX，PD6 = RX | 蓝牙串口 |
| USART3 | PD8 = TX，PD9 = RX | CH9102F USB 转串口 |

当前限制：

- CubeMX 尚未启用 USART2/USART3。
- `stm32f4xx_hal_conf.h` 当前没有启用 `HAL_UART_MODULE_ENABLED`。
- 固件尚未提供串口接收、命令解析、响应或周期遥测。
- 因此本文后面的协议是**建议集成契约**，不是已经实现的功能。

接入串口时建议优先使用 USART3 + CH9102F，便于视觉/导航主机通过 USB 直接
联调；使用蓝牙时再启用 USART2。

## 7. 建议的上位机协议

以下协议用于统一视觉、导航和固件团队的数据格式，实施时应新增独立串口模块，
不要在中断里直接执行 PID。

### 7.1 帧格式

所有多字节整数和浮点数使用小端序：

```text
+--------+--------+--------+--------+--------+--------+----------+--------+
| 0xAA55 | VER(1) | TYPE(1)| SEQ(1) | LEN(2) | PAYLOAD| CRC16(2) | ...    |
+--------+--------+--------+--------+--------+--------+----------+--------+
```

| 字段 | 长度 | 说明 |
|---|---:|---|
| 帧头 | 2 字节 | 固定 `0xAA 0x55` |
| VER | 1 字节 | 当前建议为 `1` |
| TYPE | 1 字节 | 命令或遥测类型 |
| SEQ | 1 字节 | 递增序号，用于丢帧检测 |
| LEN | 2 字节 | Payload 字节数，小端序 |
| PAYLOAD | LEN 字节 | 命令或状态数据 |
| CRC16 | 2 字节 | 对 VER 到 Payload 计算 CRC16-CCITT |

### 7.2 建议的消息类型

| TYPE | 方向 | 含义 |
|---|---|---|
| `0x01` | 上位机 → MCU | 设置四轮目标 RPM |
| `0x02` | 上位机 → MCU | 立即停止全部电机 |
| `0x03` | 上位机 → MCU | 带超时时间的四轮目标 RPM |
| `0x81` | MCU → 上位机 | 周期遥测 |
| `0x82` | MCU → 上位机 | 命令确认 |
| `0x83` | MCU → 上位机 | 错误报告 |

### 7.3 设置四轮速度

`TYPE=0x01` 的 Payload：

```c
struct SetWheelRpm {
    float rpm_a;
    float rpm_b;
    float rpm_c;
    float rpm_d;
};
```

Payload 长度为 16 字节。电机编号固定为：

```text
A = 0
B = 1
C = 2
D = 3
```

收到命令后建议：

1. 完整校验长度和 CRC。
2. 限制每个目标 RPM 到整车允许范围。
3. 更新四个控制器目标。
4. 返回 `ACK`。

### 7.4 周期遥测

建议以 20–50 Hz 返回 `TYPE=0x81`：

```c
struct Telemetry {
    uint32_t sequence;
    uint32_t tick_ms;
    float actual_rpm[4];
    float target_rpm[4];
    int32_t encoder_position[4];
    uint16_t status_bits;
};
```

`status_bits` 建议至少包含：

| 位 | 含义 |
|---:|---|
| 0 | 四轮控制器初始化完成 |
| 1 | A 编码器故障 |
| 2 | B 编码器故障 |
| 3 | C 编码器故障 |
| 4 | D 编码器故障 |
| 5 | 通信超时 |
| 6 | 收到紧急停止 |

这些状态位是协议设计建议；当前 OLED 只显示
`ENC READY` 或 `ENC ERROR`，尚未实现逐轮故障遥测。

## 8. 差速四驱的速度换算

视觉/导航通常输出车体线速度 `v` 和角速度 `ω`。若采用：

```text
车体坐标：+X 向前，+Y 向左，+Z 向上
角速度：绕 +Z 逆时针为正
```

普通差速四驱可按以下方式换算：

```text
v_left  = v - ω × track_width / 2
v_right = v + ω × track_width / 2

wheel_rpm = wheel_linear_speed × 60 / (2π × wheel_radius)
```

若确认：

```text
A、B = 左侧车轮
C、D = 右侧车轮
```

则：

```text
target_a_rpm = rpm(v_left)
target_b_rpm = rpm(v_left)
target_c_rpm = rpm(v_right)
target_d_rpm = rpm(v_right)
```

`wheel_radius` 和 `track_width` 必须根据整车实测值填写。仓库当前不提供这两个
机械参数，也不会在上位机发送 `v/ω` 后自动做运动学分解。

## 9. 构建与烧录

### 9.1 环境要求

- CMake
- Ninja
- Arm GNU Toolchain
- SEGGER J-Link

需要保证以下命令可在 PowerShell 中运行：

```powershell
cmake --version
ninja --version
arm-none-eabi-gcc --version
arm-none-eabi-objcopy --version
```

如果 `JLink.exe` 不在 `PATH`，可以使用默认安装位置：

```text
C:\Program Files\SEGGER\JLink\JLink.exe
```

### 9.2 只构建

```powershell
cd E:\keng\bigkeng
cmake --preset Debug
cmake --build --preset Debug
```

Release 构建：

```powershell
cmake --preset Release
cmake --build --preset Release
```

### 9.3 构建并烧录

```powershell
.\build_and_flash.ps1 -Configuration Debug
```

或者：

```powershell
.\build_and_flash.ps1 -Configuration Release
```

只有在终端输出以下信息时，才可以确认烧录完成：

```text
Build and flash completed
```

## 10. OLED 与调试

OLED 使用 PD11-PD14 软件四线 SPI：

| GPIO | OLED 信号 |
|---|---|
| PD11 | DC |
| PD12 | RES |
| PD13 | SDA / D1 |
| PD14 | SCL / D0 |

OLED 当前显示：

```text
MOTOR A RPM
RPM  XX.XX
TGT  XX.XX
ENC READY / ENC ERROR
```

如果 OLED 不亮：

1. 确认烧录的不是旧固件。
2. 确认 PD11-PD14 都配置为 GPIO 输出。
3. 检查 OLED 的 VCC、GND、DC、RES、SDA、SCL 接线。
4. 用 J-Link 读取 GPIOD `MODER`，PD11-PD14 对应位应全部为 `01`。

## 11. 装车与联调流程

1. 记录 A-D 与真实车轮位置的对应关系。
2. 将车轮悬空。
3. 逐个给 5%–10% 的低速目标，确认转向。
4. 手动转动每个轮子，确认编码器符号和计数变化。
5. 校正 A-D 的电机方向和编码器方向。
6. 单轮闭环测试到低目标 RPM。
7. 四轮同时低速运行，确认供电和编码器无丢步。
8. 再接入上位机的差速速度分配。
9. 最后进行地面低速导航测试。

严禁在动力电源开启且未固定车轮时直接烧录或随机设置目标速度。

## 12. 仓库结构

```text
Core/                 CubeMX 生成的启动、GPIO、定时器和中断代码
Drivers/              STM32F4 HAL 与 CMSIS
User/                 应用、PWM 驱动、编码器和 PID
cmake/                工具链与 CubeMX CMake 集成
docs/                 设计说明、计划和实施记录
lull-main/            GPIO、PWM、编码器等基础库
stm32/                早期 STM32 示例代码
bigkeng.ioc           STM32CubeMX 工程
build_and_flash.ps1   构建与 J-Link 烧录脚本
引脚定义.md            板级引脚和连接说明
```

关键代码：

| 文件 | 作用 |
|---|---|
| `User/application.cc` | 四电机初始化、循环更新和轮速入口 |
| `User/pwm_motor.hh` | 通用有符号 PWM 电机驱动 |
| `User/speed_controller.hh` | 通用编码器闭环控制器 |
| `User/soft_encoder_c.cc` | PB6/PB7 软件四倍频编码器 |
| `User/quadrature_decoder.hh` | 正交解码状态表 |
| `User/pid_controller.hh` | PID 实现 |
| `Core/Src/tim.c` | CubeMX 定时器配置 |
| `Core/Src/gpio.c` | CubeMX GPIO/EXTI 配置 |

## 13. Git 工作流

```powershell
git clone https://github.com/lihaoranice/keng.git
cd keng
cmake --preset Debug
cmake --build --preset Debug
```

提交修改：

```powershell
git status
git add .
git commit -m "描述本次修改"
git push
```

不要提交以下内容：

- `build/`
- `tmp/`
- IDE 用户缓存
- 含本机绝对路径的临时生成文件

## 14. 当前未实现功能

- USART/蓝牙命令接收与解析
- MCU 周期遥测
- 通信超时自动停车
- 底盘线速度/角速度指令
- 运动学分解
- 里程计和位姿发布
- 逐轮故障码上报
- OLED 四轮联合显示

视觉与导航组可以依据本 README 的第 7、8 节先完成上位机模型、数据帧和运动学
转换；这些功能需要下一次固件迭代增加串口模块后才能完成端到端联调。
