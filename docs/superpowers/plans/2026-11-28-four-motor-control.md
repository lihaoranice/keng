# Four Motor Control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add closed-loop MOTORB, MOTORC, and MOTORD control using the existing MOTORA behavior as the reference.

**Architecture:** Replace the concrete MOTORA driver with a reusable PWM motor template, generalize the speed controller over a motor type and an encoder implementing lull's `EncoderConcept`, add a PB6/PB7 software quadrature encoder for MOTORC, and instantiate all four controllers in the application.

**Tech Stack:** C++20, STM32F407 HAL, lull PWM/encoder wrappers, CMake, Ninja

---

### Task 1: Add the reusable PWM motor driver

**Files:**
- Create: `User/pwm_motor.hh`
- Modify: `User/motor_a.hh`
- Create: `User/motor_b.hh`
- Create: `User/motor_c.hh`
- Create: `User/motor_d.hh`
- Delete: `User/motor_a.cc`

- [x] **Step 1: Implement the common driver**

`PwmMotor` owns both timer channels and exposes `init()`, `set_throttle()`, and `stop()`. It starts both channels at zero throttle, rolls back the first channel if the second fails, clamps signed throttle, rejects NaN, and optionally swaps logical direction at compile time.

- [x] **Step 2: Define the four hardware bindings**

```cpp
using MotorA = PwmMotor<&htim4, hal::pwm::channel4, hal::pwm::channel3>;
using MotorB = PwmMotor<&htim9, hal::pwm::channel1, hal::pwm::channel2>;
using MotorC = PwmMotor<&htim1, hal::pwm::channel2, hal::pwm::channel1>;
using MotorD = PwmMotor<&htim1, hal::pwm::channel4, hal::pwm::channel3>;
```

- [x] **Step 3: Build-check the driver refactor**

Run:

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

Expected: compilation identifies any header or template integration issue before the controller refactor.

### Task 2: Generalize the speed controller

**Files:**
- Create: `User/speed_controller.hh`
- Modify: `User/motor_a_speed_controller.hh`
- Create: `User/motor_b_speed_controller.hh`
- Create: `User/motor_c_speed_controller.hh`
- Create: `User/motor_d_speed_controller.hh`
- Delete: `User/motor_a_speed_controller.cc`

- [x] **Step 1: Implement `SpeedController<MotorT, EncoderT>`**

Preserve the existing public API and behavior: 10 ms sampling, 3960 counts per output revolution, signed encoder inversion, PID gains, zero-target stop, and lull status handling.

- [x] **Step 2: Bind each controller to its own encoder**

```cpp
using MotorASpeedController = SpeedController<MotorA, hal::Encoder<&htim2>>;
using MotorBSpeedController = SpeedController<MotorB, hal::Encoder<&htim3>>;
using MotorCSpeedController = SpeedController<MotorC, SoftEncoderC>;
using MotorDSpeedController = SpeedController<MotorD, hal::Encoder<&htim5>>;
```

- [x] **Step 3: Build-check the controller templates**

Run:

```powershell
cmake --build --preset Debug
```

Expected: all four controller specializations compile with their distinct encoder types.

### Task 3: Add the MOTORC software quadrature encoder

**Files:**
- Create: `User/quadrature_decoder.hh`
- Create: `User/soft_encoder_c.hh`
- Create: `User/soft_encoder_c.cc`

- [x] **Step 1: Implement the pure quadrature transition function**

Use a constexpr 16-entry table indexed by `(previous_state << 2) | current_state`, where each state is `(A << 1) | B`. Forward transitions return `+1`, reverse transitions return `-1`, unchanged states and invalid two-bit jumps return `0`.

- [x] **Step 2: Add compile-time table assertions**

Assert the complete forward sequence `00 -> 01 -> 11 -> 10 -> 00` returns positive deltas and the reverse sequence returns negative deltas.

- [x] **Step 3: Implement `SoftEncoderC`**

`SoftEncoderC` satisfies `EncoderConcept`. Its EXTI callback reads PB6/PB7, advances the signed count, and does no PID or PWM work. `update()` copies the ISR count under a short PRIMASK critical section and calculates signed delta/position.

- [x] **Step 4: Build-check the software encoder**

Add `User/soft_encoder_c.cc` to the target sources, then run:

```powershell
cmake --build --preset Debug
```

Expected: the constexpr assertions and `EncoderConcept` conformance both compile.

### Task 4: Integrate all four motors in the application

**Files:**
- Modify: `User/application.hh`
- Modify: `User/application.cc`
- Modify: `CMakeLists.txt`

- [x] **Step 1: Add the wheel selection and safety API**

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

- [x] **Step 2: Instantiate and initialize A/B/C/D**

Create four motors and four independently typed speed controllers. If any controller fails initialization, stop all four motors. Apply gains `0.10, 0.10, 0.0`, preserve MOTORA encoder inversion, leave B/C/D non-inverted, and set all targets to zero.

- [x] **Step 3: Update all controllers**

Call `update()` for A, B, C, and D on every application loop. Keep the existing MOTORA OLED display unchanged.

- [x] **Step 4: Remove obsolete source entries**

Build only `application.cc`, `soft_encoder_c.cc`, and `ssd1306_spi.cc` from the user layer. The old concrete MOTORA `.cc` files are removed after their logic moves into headers.

### Task 5: Complete verification

**Files:**
- Inspect: `User/*.hh`
- Inspect: `User/*.cc`
- Inspect: `CMakeLists.txt`

- [x] **Step 1: Build Debug**

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

Expected: no warnings caused by the implementation and a successful `bigkeng.elf` link.

- [x] **Step 2: Build Release**

```powershell
cmake --preset Release
cmake --build --preset Release
```

Expected: no errors and a successful `bigkeng.elf` link.

- [x] **Step 3: Verify static behavior**

Confirm by source inspection that A/B/D bind TIM2/TIM3/TIM5 respectively, MOTORC binds `SoftEncoderC`, all initial RPM targets are zero, and no motor target is assigned automatically.

- [x] **Step 4: Report hardware calibration limits**

The build verifies software integration only. Motor and encoder inversion for B/C/D remains a hardware calibration item because the physical wheel orientation has not been measured.

No Git commit is possible because `E:\keng\bigkeng` is not a Git repository.
