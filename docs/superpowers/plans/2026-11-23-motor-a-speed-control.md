# Motor A Speed Control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Add TIM2 encoder feedback, a scalar PID, and 10 ms speed control for Motor A.

**Architecture:** A generic PID is composed with a Motor A speed controller that owns the lull hardware encoder wrapper and references the existing Motor A driver. The application keeps the target at zero but runs the control updater continuously.

**Tech Stack:** C++20, lull Encoder/PWM, STM32F407 TIM2/TIM4, CMake, J-Link

---

### Task 1: Add the PID controller

**Files:**
- Create: `User/pid_controller.hh`

- [x] **Step 1: Implement a bounded scalar PID**

Create a header-only C++20 PID with target, gains, integral limit, output limit,
`set_target()`, `reset()`, and `update(measurement, dt_seconds)`.

### Task 2: Add the Motor A speed controller

**Files:**
- Create: `User/motor_a_speed_controller.hh`
- Create: `User/motor_a_speed_controller.cc`

- [x] **Step 1: Initialize encoder and motor**

Bind `hal::Encoder<&htim2>` to Motor A's TIM2 encoder, initialize the encoder,
start it in normal polling mode, and initialize Motor A with zero output.

- [x] **Step 2: Add 10 ms sampling and PID output**

Call `encoder.update()` once per 10 ms, convert `encoder.delta()` to counts per
second, feed it into PID, and pass the bounded output to Motor A.

- [x] **Step 3: Add safety and units**

Provide zero-target coasting, feedback inversion, a 1:90 reduction constant,
and output-shaft RPM conversion.

### Task 3: Integrate the controller

**Files:**
- Modify: `User/application.cc`
- Modify: `CMakeLists.txt`

- [x] **Step 1: Initialize speed control**

Create a Motor A instance and speed-controller instance, initialize the
controller, configure conservative gains, keep target speed at zero, and show
`ENC READY` or `ENC ERROR` on the OLED.

- [x] **Step 2: Run control updates**

Call `speed_controller.update()` on every `application::loop()` pass before the
OLED's one-second update gate.

- [x] **Step 3: Add the new translation unit**

Add `User/motor_a_speed_controller.cc` to the executable sources.

### Task 4: Build, flash, and verify

**Files:**
- Output: `build/Release/bigkeng.hex`

- [x] **Step 1: Build and flash**

Run `.\build_and_flash.ps1`.

Expected: compile, link, program, verify, reset, and run successfully.

- [x] **Step 2: Read TIM2 and TIM4 registers**

Read `0x40000000, 17` and `0x40000800, 17` through J-Link.

Expected:

- TIM2 SMCR is encoder mode `TI1+TI2`.
- TIM2 PSC is 0 and ARR is 65535.
- TIM2 CR1 has CEN enabled.
- TIM4 CCR3 and CCR4 remain 0.
