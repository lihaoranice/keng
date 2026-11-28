# Motor A Driver Design

## Goal

Provide a dedicated C++20 driver for MOTORA through the AT8236 IN1/IN2 inputs
using lull's TIM4 PWM wrappers.

## Hardware Mapping

| Signal | MCU pin | Timer |
|---|---|---|
| IN1 | PB9 | TIM4_CH4 |
| IN2 | PB8 | TIM4_CH3 |

TIM4 is configured for internally clocked edge-aligned PWM at 20 kHz with an
initial compare value of zero on both channels.

## Interface

Create `User/motor_a.hh` and `User/motor_a.cc`.

```cpp
namespace motor
{
    class MotorA
    {
    public:
        hal::Status init();
        void set_throttle(float throttle);
        void stop();
    };
}
```

`init()` starts both PWM channels with zero duty. It returns `hal::Status` and
is safe to call once during application startup.

`set_throttle()` accepts a normalized signed value:

- `1.0`: maximum forward output
- `0.0`: coast with both inputs low
- `-1.0`: maximum reverse output

Values outside the range are clamped. A non-numeric value is treated as zero.

`stop()` sets both PWM compare values to zero, producing the same coast state as
`set_throttle(0.0f)`.

## Direction Convention

- Forward: IN1/PB9 receives PWM, IN2/PB8 remains low.
- Reverse: IN2/PB8 receives PWM, IN1/PB9 remains low.

The convention is logical rather than physical. If the installed motor rotates
opposite to the intended direction, swap the two channel assignments in the
driver.

## State and Failure Handling

The driver owns only the initialized flag. Both TIM4 channels are configured
with zero compare values before they are started.

If starting CH4 fails, `init()` returns that status without starting CH3. If
starting CH3 fails after CH4 started, the driver stops CH4 and returns the
failure status.

Calling `init()` again after successful initialization returns
`hal::Status::Error` without restarting the channels.

## Application Integration

`application::init()` creates one Motor A instance, initializes it, and sets
zero throttle. The existing OLED display and counter continue to run.

No automatic motor motion is introduced. Callers can enable rotation later with
`set_throttle()`.

## Build Integration

- Add `User/motor_a.cc` to the `bigkeng` executable.
- Keep C++20 and the existing lull linkage.

## Verification

- Build the Release preset successfully.
- Confirm `motor_a.cc` is compiled with C++20.
- Flash with the existing J-Link script.
- Read TIM4 registers through J-Link and confirm:
  - PSC is 83.
  - ARR is 49.
  - Both channel outputs are enabled.
  - CCR3 and CCR4 remain zero after startup.
