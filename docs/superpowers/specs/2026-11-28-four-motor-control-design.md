# Four Motor Control Design

## Goal

Implement closed-loop speed control for MOTORA, MOTORB, MOTORC, and
MOTORD while preserving the existing MOTORA public behavior. Each motor gets
an independent PWM output, encoder position, speed measurement, PID state,
target RPM, and direction correction.

The initial firmware must leave every motor stopped. No autonomous drive,
differential mixing, or remote-control behavior is included in this scope.

## Hardware Mapping

| Motor | IN1 / PWM | IN2 / PWM | Encoder |
|---|---|---|---|
| MOTORA | PB9 / TIM4_CH4 | PB8 / TIM4_CH3 | TIM2: PA15, PB3 |
| MOTORB | PE5 / TIM9_CH1 | PE6 / TIM9_CH2 | TIM3: PB4, PB5 |
| MOTORC | PE11 / TIM1_CH2 | PE9 / TIM1_CH1 | PB6, PB7 software decoder |
| MOTORD | PE14 / TIM1_CH4 | PE13 / TIM1_CH3 | TIM5: PA0, PA1 |

TIM4 remains in PWM mode for MOTORA. MOTORC cannot use TIM4 encoder mode
because TIM4 is simultaneously required for the MOTORA 20 kHz PWM output.

CubeMX must generate:

- TIM1 CH1 through CH4 in PWM mode.
- TIM4 CH3 and CH4 in PWM mode.
- TIM9 CH1 and CH2 in PWM mode.
- TIM2, TIM3, and TIM5 in encoder mode with TI1 and TI2 decoding.
- PB6 and PB7 as pull-up GPIO inputs with rising-and-falling EXTI interrupts.

TIM1, TIM4, and TIM9 use 20 kHz PWM. TIM2, TIM3, and TIM5 use prescaler 0 and
counter period 65535.

## Driver Architecture

Introduce a reusable compile-time PWM motor driver:

```cpp
template<
    hal::TimHandler Timer,
    std::uint32_t In1Channel,
    std::uint32_t In2Channel,
    bool DirectionInverted = false
>
class PwmMotor;
```

The driver provides:

```cpp
hal::Status init();
void set_throttle(float throttle);
void stop();
```

The driver clamps throttle to `[-1.0, 1.0]`, replaces NaN with zero, starts
both PWM channels during initialization, and stops both channels if startup
fails.

The channel convention is:

```text
positive throttle: IN1 emits PWM, IN2 is zero
negative throttle: IN1 is zero, IN2 emits PWM
zero throttle:     both inputs are zero
```

`DirectionInverted` swaps the logical IN1/IN2 outputs without changing the
caller-facing throttle sign.

The existing names remain source-compatible:

```cpp
using MotorA = PwmMotor<
    &htim4,
    hal::pwm::channel4,
    hal::pwm::channel3>;

using MotorB = PwmMotor<
    &htim9,
    hal::pwm::channel1,
    hal::pwm::channel2>;

using MotorC = PwmMotor<
    &htim1,
    hal::pwm::channel2,
    hal::pwm::channel1>;

using MotorD = PwmMotor<
    &htim1,
    hal::pwm::channel4,
    hal::pwm::channel3>;
```

## Speed Controller Architecture

Generalize the MOTORA controller to:

```cpp
template<class MotorT, hal::encoder::EncoderConcept EncoderT>
class SpeedController;
```

The controller depends only on the motor throttle interface and the lull
encoder concept. It owns its PID state and does not depend on a specific timer.

Preserve the existing public API and names with aliases:

```cpp
using MotorASpeedController =
    SpeedController<MotorA, hal::Encoder<&htim2>>;
using MotorBSpeedController =
    SpeedController<MotorB, hal::Encoder<&htim3>>;
using MotorCSpeedController =
    SpeedController<MotorC, SoftEncoderC>;
using MotorDSpeedController =
    SpeedController<MotorD, hal::Encoder<&htim5>>;
```

Each controller exposes:

```cpp
hal::Status init();
void set_gains(float kp, float ki, float kd);
void set_target_rpm(float target);
void set_encoder_inverted(bool inverted);
void update();
void stop();
float speed_rpm() const;
float target_rpm() const;
std::int32_t position() const;
bool initialized() const;
```

The sampling period remains 10 ms. Speed conversion remains:

```text
output RPM = encoder counts per second * 60 / 3960
```

The controller bypasses PID and stops the motor when the target is exactly
zero. PID output remains bounded to the existing throttle limit.

## MOTORC Software Encoder

Implement `SoftEncoderC` as a class satisfying
`hal::encoder::EncoderConcept`.

CubeMX configures PB6 and PB7 as pull-up rising-and-falling EXTI inputs.
The software encoder does not reconfigure those pins during normal operation.

`HAL_GPIO_EXTI_Callback()` handles only PB6 and PB7. On each edge:

1. Read both encoder phases from GPIOB.
2. Combine them into a two-bit quadrature state.
3. Compare the new state with the previous state.
4. Apply the standard 16-entry quadrature transition table.
5. Atomically update the signed software count.

The ISR performs only state capture and count updates. Speed conversion, PID,
and PWM updates remain in the main-loop controller path.

`SoftEncoderC::update()` copies the ISR count into its local snapshot with a
short critical section. It then exposes position and delta through the lull
encoder interface. `start()` enables counting; `stop()` disables further
counting while leaving the CubeMX GPIO configuration intact.

The software decoder uses four-edge decoding so MOTORC keeps the same
`3960 counts per output revolution` speed scale as the hardware encoders.

## Application Integration

`application.cc` creates four motor drivers and four speed controllers.

Initialization sequence:

1. Initialize the OLED.
2. Initialize A, B, C, and D controllers.
3. If any controller initialization fails, stop every successfully
   initialized motor and report failure.
4. Apply the initial gains `0.10`, `0.10`, and `0.0` to every controller.
5. Preserve MOTORA encoder inversion as `true`.
6. Leave B, C, and D encoder inversion as `false` until hardware direction is
   measured.
7. Set every target RPM to zero.

The application loop calls `update()` on all four controllers. The existing
OLED layout continues to display MOTORA measured and target RPM.

Provide these application-level operations:

```cpp
void set_wheel_rpm(MotorId motor, float rpm);
void stop_all_motors();
```

`MotorId` identifies A, B, C, or D. No wheel-speed mixing is performed.

## Error Handling

- An invalid motor identifier is rejected without changing any target.
- NaN motor targets are converted to zero before reaching the controller.
- Failure to start either PWM channel stops both channels and returns
  `hal::Status::Error`.
- Failure to initialize an encoder stops its associated motor.
- If any motor controller fails during application initialization, every
  motor is stopped.
- Uninitialized controllers ignore target changes and update calls.
- The system never spins a motor automatically after reset or flashing.

## Testing

Build verification:

- Configure and build both Debug and Release presets.
- Confirm no compile or link errors.

Static verification:

- Confirm each motor starts its correct IN1 and IN2 PWM channels.
- Confirm A, B, and D initialize TIM2, TIM3, and TIM5 encoder mode.
- Confirm MOTORC uses the PB6/PB7 software encoder.
- Confirm the EXTI interrupt handles both PB6 and PB7.
- Confirm all four controllers own separate target, speed, PID, and timestamp
  state.
- Confirm every initial target is zero.

Hardware verification:

- With wheels lifted, test each motor at a small target RPM.
- Confirm measured sign follows commanded sign.
- Independently correct motor and encoder inversion where necessary.
- Confirm PB6/PB7 count changes in both directions while manually rotating
  the MOTORC wheel.
- Stop all motors before connecting or disconnecting motors.

## Out of Scope

- Differential-drive mixing.
- Mecanum kinematics.
- Bluetooth or USB command handling.
- Autonomous navigation.
- Per-wheel tuning beyond the initial shared gains.
- Changes to the OLED layout.
