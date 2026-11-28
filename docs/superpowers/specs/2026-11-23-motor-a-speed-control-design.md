# Motor A Speed Control Design

## Goal

Add quadrature encoder feedback and closed-loop speed control for MOTORA with a
10 ms sampling period and the known 1:90 gear reduction.

## Timer Allocation

- TIM4: motor A PWM, already configured at 20 kHz.
- TIM2: motor A quadrature encoder in TI1+TI2 mode.
- SysTick/HAL_GetTick: 10 ms software control cadence.

No additional hardware timer is required.

## Modules

`User/pid_controller.hh` provides a reusable scalar PID controller with
proportional, integral and derivative terms, integral clamping, output
saturation, and derivative-on-error.

`User/motor_a_speed_controller.hh` and `.cc` combine:

- `hal::Encoder<&htim2>` for position and interval counts.
- `motor::MotorA` for signed PWM throttle.
- `control::PidController` for speed regulation.

## Speed Unit

The controller measures motor-shaft encoder counts per second:

```text
speed = encoder_delta * 1000 / elapsed_ms
```

This avoids depending on an unknown encoder pulses-per-revolution value.

The fixed gear reduction is:

```text
gear_reduction = 90
```

A conversion helper accepts motor encoder counts per revolution and computes
output-shaft RPM:

```text
output_rpm = counts_per_second * 60 / counts_per_motor_revolution / 90
```

## Interface

`MotorASpeedController` exposes:

- `init()`: start TIM2 encoder and initialize the motor at zero output.
- `set_gains(kp, ki, kd)`: configure PID gains.
- `set_target_counts_per_second(target)`: set signed motor-shaft speed.
- `set_encoder_inverted(bool)`: correct feedback polarity.
- `update()`: sample at most once every 10 ms and update PID.
- `stop()`: set target to zero and stop the motor.
- `speed_counts_per_second()` and `position()`: feedback accessors.
- `output_rpm(counts_per_motor_revolution)`: apply the 1:90 reduction.

## Safety

- The initial target speed is zero.
- PID output is clamped to +/-0.5 throttle.
- The integral term is clamped.
- A zero target bypasses PID and writes zero throttle.
- No run-away timeout is added until the encoder direction and PPR are verified
  on hardware.

## Application Integration

The application initializes the speed controller and keeps its target at zero.
`application::loop()` calls `update()` on every pass; the controller internally
limits control updates to 10 ms.

The OLED status line reports `ENC READY` or `ENC ERROR`.

## Verification

- Build the Release preset successfully.
- Flash through the existing J-Link script.
- Read TIM2 registers and confirm:
  - SMCR uses encoder mode TI1+TI2.
  - PSC is 0.
  - ARR is 65535.
  - Counter CR1 has CEN set.
- Confirm TIM4 CCR3 and CCR4 remain zero because the target speed is zero.
