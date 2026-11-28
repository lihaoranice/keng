# Motor A Driver Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Add a dedicated Motor A driver using lull PWM wrappers and initialize it at zero output.

**Architecture:** A small `motor::MotorA` class maps PB9/IN1 to TIM4_CH4 and PB8/IN2 to TIM4_CH3. A signed normalized throttle selects direction and duty, while initialization starts both channels at zero.

**Tech Stack:** C++20, lull PWM, STM32F407 TIM4, CMake, J-Link

---

### Task 1: Create the Motor A driver

**Files:**
- Create: `User/motor_a.hh`
- Create: `User/motor_a.cc`

- [x] **Step 1: Define the public interface**

Create `User/motor_a.hh`:

```cpp
#pragma once

#include "hal/interface.hh"

namespace motor
{
    class MotorA
    {
    public:
        hal::Status init();
        void set_throttle(float throttle);
        void stop();

    private:
        bool initialized_ = false;
    };
} // namespace motor
```

- [x] **Step 2: Implement PWM startup and signed throttle control**

Create `User/motor_a.cc`:

```cpp
#include "motor_a.hh"

#include "hal/pwm.hh"
#include "tim.h"

#include <algorithm>

namespace motor
{
    namespace
    {
        using In1 = hal::PWM<&htim4, hal::pwm::channel4>; // PB9
        using In2 = hal::PWM<&htim4, hal::pwm::channel3>; // PB8
    } // namespace

    hal::Status MotorA::init()
    {
        if (initialized_) return hal::Status::Error;

        stop();

        const auto in1_status = In1::template start<hal::Mode::Normal>();
        if (in1_status != hal::Status::Ready) return in1_status;

        const auto in2_status = In2::template start<hal::Mode::Normal>();
        if (in2_status != hal::Status::Ready) {
            In1::template stop<hal::Mode::Normal>();
            stop();
            return in2_status;
        }

        initialized_ = true;
        return hal::Status::Ready;
    }

    void MotorA::set_throttle(float throttle)
    {
        if (throttle != throttle) throttle = 0.0f;
        throttle = std::clamp(throttle, -1.0f, 1.0f);

        if (throttle > 0.0f) {
            In1::set_ratio(throttle);
            In2::set_ratio(0.0f);
        } else if (throttle < 0.0f) {
            In1::set_ratio(0.0f);
            In2::set_ratio(-throttle);
        } else {
            stop();
        }
    }

    void MotorA::stop()
    {
        In1::set_ratio(0.0f);
        In2::set_ratio(0.0f);
    }
} // namespace motor
```

### Task 2: Initialize the driver without moving the motor

**Files:**
- Modify: `User/application.cc`

- [x] **Step 1: Add the Motor A instance**

Add the include:

```cpp
#include "motor_a.hh"
```

Inside the anonymous namespace, add:

```cpp
    motor::MotorA motor_a;
```

- [x] **Step 2: Start TIM4 PWM channels at zero duty**

In `application::init()`, after `oled.init()`, add:

```cpp
        const auto motor_status = motor_a.init();
```

After drawing `SPI TEST OK`, add:

```cpp
        oled.draw_string(
            0,
            48,
            motor_status == hal::Status::Ready ? "MOTOR A READY" : "MOTOR A ERROR",
            true);
```

The Motor A driver is not given a nonzero throttle, so the motor remains
stopped.

### Task 3: Add the driver to CMake

**Files:**
- Modify: `CMakeLists.txt`

- [x] **Step 1: Compile the new source**

Change the executable sources to:

```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User/application.cc
    User/motor_a.cc
    User/ssd1306_spi.cc
)
```

### Task 4: Build, flash, and verify zero-output startup

**Files:**
- Output: `build/Release/bigkeng.hex`

- [x] **Step 1: Build and flash**

Run:

```powershell
.\build_and_flash.ps1
```

Expected: compilation succeeds, J-Link loads and verifies the HEX, resets, and
runs the firmware.

- [x] **Step 2: Read the live TIM4 registers**

Run:

```powershell
$jlink = 'C:\Program Files\SEGGER\JLink\JLink.exe'
@(
    'device STM32F407VE',
    'si SWD',
    'speed 4000',
    'connect',
    'halt',
    'mem32 0x40000800, 17',
    'go',
    'exit'
) | & $jlink -NoGui 1 -ExitOnError 1
```

Expected:

- `PSC` at `0x40000828` equals `0x00000053` (`83`).
- `ARR` at `0x4000082C` equals `0x00000031` (`49`).
- `CCER` at `0x40000820` has CH3 and CH4 enabled (`0x1100` mask).
- `CCR3` at `0x4000083C` and `CCR4` at `0x40000840` are zero.
- The target remains running after verification.
