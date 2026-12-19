# keng

基于 STM32F407VET6 的 X 型四轮麦轮底盘固件，包含：

- 四路 AT8236 电机 PWM 与编码器闭环；
- 麦轮正/逆运动学；
- 编码器平移与 IMU 航向融合的局部里程计；
- USART3 车体速度控制与周期遥测；
- SSD1306 OLED 状态显示。

> **当前状态（2026-12-10）**
>
> 固件已实现 `CMD` 车体速度控制、`STOP`、`ORIGIN`、`STA` 遥测、
> 500 ms 通信超时停车、X 型麦轮运动学和局部位姿。
>
> 机械尺寸已配置为 `R=40 mm、Lx=60 mm、Ly=95 mm`。四轮编码器分辨率、
> PID 和最高转速仍须按实车继续标定。

## 1. 系统概览

```text
视觉 / 导航上位机
        │ USART3：CMD vx/vy/ωz、STOP、ORIGIN
        ▼
STM32F407VET6
        │
        ├── X 型麦轮逆运动学
        ├── A/B/C/D 独立速度 PID
        ├── 编码器实测 RPM
        ├── X 型麦轮正运动学
        ├── IMU 航向 + 编码器平移里程计
        └── USART3：STA 实际速度、四轮 RPM、x/y/yaw
```

控制板负责麦轮运动学、四轮速度闭环和局部里程计。路径规划、视觉定位和
任务决策由上位机负责。

## 2. 硬件

| 项目 | 配置 |
|---|---|
| MCU | STM32F407VET6，LQFP-100 |
| 主频 | 168 MHz |
| 电机驱动 | 4 × AT8236 |
| 编码器 | A/B/D 硬件编码器，C EXTI 软件四倍频 |
| 本地显示 | 128 × 64 SSD1306，四线软件 SPI |
| 上位机串口 | USART3 + CH9102F |
| 串口参数 | 115200，8 数据位，无校验，1 停止位 |
| 调试与烧录 | J-Link，SWD |

电机和编码器引脚见 [引脚定义.md](./引脚定义.md)。

## 3. 轮位与方向

| 逻辑轮 | 物理位置 | 电机 PWM | 编码器 |
|---|---|---|---|
| A | 左前 | PB8/PB9，TIM4 | TIM2，PA15/PB3 |
| B | 右前 | PE5/PE6，TIM9 | TIM3，PB4/PB5 |
| C | 右后 | PE11/PE9，TIM1 | PB6/PB7 软件编码器 |
| D | 左后 | PE13/PE14，TIM1 | TIM5，PA0/PA1 |

```text
A 左前    B 右前
D 左后    C 右后
```

每个逻辑轮的正 RPM 定义为驱动车辆沿车体 `+X` 方向前进。电机和编码器方向
不一致时必须通过 `MotorSign` 和 `EncoderSign` 标定，不能通过修改运动学公式
临时修正。

## 4. 坐标和运动学

坐标系采用右手系：

- `+X` 向前；
- `+Y` 向左；
- `+Z` 向上；
- 从车辆上方向下看，`yaw` 逆时针为正。

配置参数：

- `R`：车轮半径；
- `Lx`：质心到前/后轮轴的纵向半距；
- `Ly`：质心到左/右轮中心的横向半距；
- `K = Lx + Ly`。

### 4.1 逆运动学

输入 `vx/vy`（mm/s）和 `ωz`（rad/s），四轮角速度为：

```text
wa = (vx - vy - K * ωz) / R
wb = (vx + vy + K * ωz) / R
wc = (vx - vy + K * ωz) / R
wd = (vx + vy - K * ωz) / R
```

```text
rpm_i = wheel_angular_velocity_i * 60 / (2π)
```

方向检查：

- 前进：A/B/C/D 都为正；
- 向左横移：A/C 为负，B/D 为正；
- 逆时针旋转：A/D 为负，B/C 为正。

如果任一目标 RPM 超过该轮 `MaxWheelRpm`，四轮目标按相同比例缩放，避免改变
运动方向，并上报 `ERR:KINEMATICS_LIMIT`。四轮限速可以不同。

### 4.2 正运动学

```text
vx = (R / 4) * ( wa + wb + wc + wd)
vy = (R / 4) * (-wa + wb - wc + wd)
ωz = (R / (4 * K)) * (-wa + wb + wc - wd)
```

### 4.3 位姿

- 编码器正运动学提供车体实际 `vx/vy`；
- IMU 提供航向角速度；
- IMU 故障时回退到轮速计算的 `ωz`；
- 每 10 ms 将车体速度旋转到场地坐标并积分 `x/y`；
- `yaw` 使用 `0.1°` 单位，规范到 `-1800 < yaw <= 1800`。

这是局部里程计。轮子打滑、机械误差和 IMU 零偏会随时间积累，当前未接入视觉
或 UWB 绝对位置修正。

## 5. 配置与标定

参数集中在 `User/robot_config.hh`：

| 参数 | 当前值 | 说明 |
|---|---:|---|
| `wheel_radius_mm` | `40` | 轮半径 R，单位 mm |
| `half_wheelbase_mm` | `60` | 完整轴距 120 mm 的一半 |
| `half_track_width_mm` | `95` | 完整轮距 190 mm 的一半 |
| `MaxWheelRpm[4]` | A/B/C/D 均 `100` | 每轮独立安全上限 |
| `EncoderCountsPerOutputRevolution[4]` | A/B `1320`，C/D `3960` | 11 线霍尔、四倍频：A/B 30:1，C/D 90:1；高速运行前仍需整圈复核 |
| `PidGains[4]` | A/B `0.06, 0.03, 0`；C/D `0.15, 0.05, 0` | 高速电机与 90:1 低速电机分别整定 |
| `MaxLinearMmS` | `2000` | 串口线速度限幅 |
| `MaxYawDeciDegS` | `1800` | 180°/s，与上位机协议一致 |
| `MotorSign[4]` | `1,1,-1,-1` | 逻辑 RPM 到控制器目标方向，并用于把内部测速还原为逻辑方向 |
| `EncoderSign[4]` | `1,-1,-1,-1` | 编码器内部方向；按实车反馈标定 |
| `EnableEncoderStallProtection` | `false` | 作业联调模式关闭堵转锁存，轮子故障后不会锁死 |
| `BlockMotionDuringImuCalibration` | `false` | 上电后 IMU 标定未完成也允许响应运动命令 |
| `ImuYawAxis` | `2` | 默认使用陀螺仪 Z 轴 |
| `ImuYawSign` | `1` | 标定后修正航向正负 |

三个机械尺寸任一项为 0 时，固件拒绝所有非零运动命令。不得猜测尺寸后直接
上地测试。

当前四轮使用不同电机：

- A/B：驰名 `JGB37-520`，`DC12V 330RPM`，约 `30:1`；
- C/D：`JGB-520R80-12`，`90:1` 低速大扭矩减速电机。

因此编码器计数、PID 和限速均按轮独立配置。当前按 11 线霍尔四倍频计算：
A/B 为 `11 × 30 × 4 = 1320`，C/D 为 `11 × 90 × 4 = 3960`。正式高速运行
前仍应转动输出轴一整圈，核对实际计数和方向。

## 6. 串口协议

实现说明和上位机示例见 [上位机串口协议.md](./docs/上位机串口协议.md)。

### 6.1 运动命令

```text
CMD,<seq>,<vx>,<vy>,<wz>\n
```

| 字段 | 单位 | 范围 |
|---|---|---|
| `seq` | — | uint16，0 到 65535 |
| `vx` | mm/s | -2000 到 2000 |
| `vy` | mm/s | -2000 到 2000 |
| `wz` | 0.1°/s | -1800 到 1800 |

上位机每 100 ms 发送一次，停车时也必须发送零速度心跳：

```text
CMD,1285,0,0,0
```

### 6.2 停车和位姿

```text
STOP\n
ORIGIN,<seq>,<x>,<y>,<yaw>\n
```

`STOP` 立即停止四轮并刷新看门狗。兼容旧格式 `STOP,<seq>`。`ORIGIN` 是本
固件扩展，用于设置当前位姿并停止运动，例如：

```text
ORIGIN,1286,150,150,0
```

### 6.3 单电机台架测试

```text
MOTOR,<wheel>,<rpm>\n
```

- `wheel` 为 `A/B/C/D/ALL`；
- `rpm` 为 `-100` 到 `100`；
- 例如 `MOTOR,A,10` 只驱动 A 轮，`MOTOR,ALL,0` 立即停车；
- 绕过麦轮运动学和 `R/Lx/Ly` 标定，但仍经过单轮闭环、编码器堵转检测；
- 命令保持 2 秒，期间重复发送可续期；超过 2 秒自动停车并报告
  `CMD_TIMEOUT`；
- 收到 `STOP`、零速度 `MOTOR` 或正常 `CMD` 会退出测试模式。

### 6.4 状态遥测

```text
STA,<seq>,<x>,<y>,<yaw>,<v>[,VX:<vx>,VY:<vy>,WZ:<wz>]\n
```

- `x/y`：int32，mm；
- `yaw`：int16，0.1°；
- `v`：当前平移速度大小，mm/s；
- `VX/VY`：int16，mm/s；`WZ`：int16，0.1°/s；
- 固件还会附带 `ERR`、`T`、`RPM_A` 至 `RPM_D` 扩展字段，上位机可忽略；
- `v/VX/VY/WZ` 与参考固件一致，返回最近一条有效运动命令的速度；`x/y/yaw`
  来自本机里程计。

示例：

```text
STA,1285,150,150,0,300,VX:300,VY:0,WZ:0,ERR:NONE,T:12345,RPM_A:35,RPM_B:35,RPM_C:35,RPM_D:35
```

错误值：

| ERR | 处理 |
|---|---|
| `NONE` | 正常 |
| `CALIBRATION_REQUIRED` | 机械参数为零或 IMU 静止零偏尚未完成 |
| `KINEMATICS_LIMIT` | 请求速度被轮速上限等比缩放 |
| `IMU_ERROR` | IMU 不可用，航向回退为轮速角速度 |
| `CMD_TIMEOUT` | 超过 500 ms 未收到合法 CMD |
| `ENCODER_LOST` | 目标转速存在但编码器 300 ms 无变化 |

错误优先级：

```text
ENCODER_LOST > CMD_TIMEOUT > CALIBRATION_REQUIRED >
IMU_ERROR > KINEMATICS_LIMIT > NONE
```

## 7. 固件接口

```cpp
using BodyVelocity = chassis::Velocity;

void set_body_velocity(const BodyVelocity &velocity);
void stop_chassis();
void set_pose(int32_t x_mm, int32_t y_mm, int16_t yaw_deci_deg);
odometry::Pose pose();
BodyVelocity actual_body_velocity();

void set_wheel_rpm(MotorId motor, float rpm);
void stop_all_motors();
```

`set_body_velocity` 用于内部或台架调用；通过串口控制时，上位机按 100 ms
发送心跳，超过 500 ms 没有合法 `CMD` 后停车。序号会原样回传，不因上位机
重启而拒绝新的序号。

单轮台架测试还可使用固定 C 符号：

```c
int setspeed(uint8_t motor, float rpm);
```

- `motor`：`0=A、1=B、2=C、3=D`；
- `rpm`：有符号目标转速，限幅到当前轮速上限；
- 调用会先停止全部电机，只驱动指定单轮；
- `rpm=0` 表示全部停车；
- 返回 `1` 表示参数有效并已接受，`0` 表示电机索引无效、控制器未就绪或
  参数非法。

调试器调用示例：`setspeed(2, 10)` 表示只让 C 轮尝试 10 RPM。

## 8. 构建与烧录

环境要求：

- CMake；
- Ninja；
- Arm GNU Toolchain；
- SEGGER J-Link。

Debug：

```powershell
cd E:\keng\bigkeng
cmake --preset Debug
cmake --build --preset Debug
```

Release：

```powershell
cmake --preset Release
cmake --build --preset Release
```

构建并烧录：

```powershell
.\build_and_flash.ps1 -Configuration Debug
```

## 9. 主机侧测试

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug
ctest --test-dir build/tests -C Debug --output-on-failure
```

测试包括电机 PID、IMU/MPU-6050、OLED 格式、麦轮运动学、逐轮限幅、编码器
转速换算、里程计和串口协议。

## 10. OLED

OLED 使用 PD11-PD14 软件四线 SPI，显示：

```text
MOTORS RPM
A  XX.XX  B -XX.XX
C  XX.XX  D -XX.XX
GYRO deg/s
X  -XXX.X
Y   XXX.X
Z   XXX.X
ENC OK/ERR  IMU OK/ERR
```

## 11. 实车联调顺序

1. 测量并写入 `R/Lx/Ly`。
2. 车轮悬空，逐个确认正逻辑 RPM 的物理转向。
3. 手动转轮，确认 `EncoderSign` 得到正确的正逻辑速度。
4. 修正 `MotorSign` 和 `EncoderSign`。
5. 低轮速单轮闭环测试。
6. 发送纯前进命令，确认 A-D 目标与实际方向一致。
7. 分别检查左移、右移、顺时针和逆时针旋转。
8. 设置 `ORIGIN`，低速直线、横移和旋转，核对 STA 位姿。
9. 断开串口，确认 500 ms 后停车并报告 `CMD_TIMEOUT`。
10. 最后进行地面导航与视觉联调。

## 12. 主要文件

| 文件 | 作用 |
|---|---|
| `User/application.cc` | 主循环、命令、安全、遥测 |
| `User/mecanum_kinematics.*` | 麦轮正逆运动学 |
| `User/odometry.*` | 位姿积分 |
| `User/heading_estimator.*` | IMU 零偏和航向 |
| `User/serial_protocol.*` | ASCII 协议解析与格式化 |
| `User/uart_transport.*` | USART3 中断收发 |
| `User/robot_config.hh` | 机械尺寸、限幅和方向标定 |
| `Core/Src/usart.c` | USART3 硬件配置 |
| `tests/` | 主机侧自动化测试 |

## 13. 当前范围外

- 完整 EKF；
- 视觉或 UWB 绝对位置修正；
- 全局路径规划；
- 打滑后的概率位姿恢复；
- 磁力计航向；
- 在线下载标定参数。
