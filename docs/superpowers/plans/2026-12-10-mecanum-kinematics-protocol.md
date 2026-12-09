# Mecanum Kinematics and Serial Protocol Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add X-type mecanum inverse/forward kinematics, encoder-plus-IMU odometry, and a USART3 command/telemetry protocol to the STM32F407 four-wheel controller.

**Architecture:** Pure C++ modules own kinematics, heading estimation, pose integration, and ASCII protocol parsing so they can be tested on the host without HAL. A thin USART3 transport handles interrupts and asynchronous transmission, while `application` applies commands, runs the existing four wheel controllers, detects safety faults, and publishes telemetry.

**Tech Stack:** C++20, STM32F407 HAL, CMSIS, USART3, I2C IMU drivers, CMake, Ninja, MSVC host tests

---

## File Structure

**Create:**

- `User/robot_config.hh` - mechanical dimensions, limits, and direction calibration.
- `User/mecanum_kinematics.hh` - pure mecanum data types and interfaces.
- `User/mecanum_kinematics.cc` - inverse/forward kinematics and saturation.
- `User/heading_estimator.hh` - IMU axis selection, zero-bias collection, and yaw integration.
- `User/heading_estimator.cc` - heading estimator implementation.
- `User/odometry.hh` - pose state and wheel-plus-heading odometry interface.
- `User/odometry.cc` - body-to-world velocity integration and yaw normalization.
- `User/serial_protocol.hh` - line receiver, command types, parser, and status formatter.
- `User/serial_protocol.cc` - ASCII parser and formatter implementation.
- `User/uart_transport.hh` - USART3 receive/transmit transport interface.
- `User/uart_transport.cc` - interrupt receive ring, asynchronous transmit buffer, and HAL callbacks.
- `Core/Inc/usart.h` - CubeMX-compatible USART3 declarations.
- `Core/Src/usart.c` - USART3 GPIO, clock, NVIC, and 115200 8N1 initialization.
- `tests/mecanum_kinematics_test.cc` - kinematics and saturation tests.
- `tests/odometry_test.cc` - heading and pose integration tests.
- `tests/serial_protocol_test.cc` - parser, line buffering, and formatter tests.

**Modify:**

- `Core/Inc/stm32f4xx_hal_conf.h` - enable the UART HAL module.
- `Core/Inc/stm32f4xx_it.h` - declare the USART3 IRQ handler.
- `Core/Src/main.c` - initialize USART3 before the application.
- `Core/Src/stm32f4xx_it.c` - dispatch `USART3_IRQHandler`.
- `CMakeLists.txt` - add the new source files.
- `cmake/stm32cubemx/CMakeLists.txt` - compile `usart.c` and `stm32f4xx_hal_uart.c`.
- `User/application.cc` - command handling, kinematics, odometry, safety, and telemetry.
- `User/application.hh` - expose body-velocity and pose-control entry points for tests and future code.
- `tests/CMakeLists.txt` - add the three new host-side test executables.
- `README.md` - replace differential-drive guidance with the implemented mecanum behavior.
- `docs/上位机串口协议.md` - publish the implemented `CMD/STA/STOP/ORIGIN` protocol.
- `bigkeng.ioc` - retain USART3 configuration when regenerated.

### Task 1: Pure Mecanum Kinematics

**Files:**

- Create: `User/robot_config.hh`
- Create: `User/mecanum_kinematics.hh`
- Create: `User/mecanum_kinematics.cc`
- Create: `tests/mecanum_kinematics_test.cc`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Write failing kinematics tests**

Create `tests/mecanum_kinematics_test.cc` with these cases:

```cpp
#include "mecanum_kinematics.hh"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    constexpr chassis::Config config{
        30.0f, 80.0f, 70.0f, 100.0f
    };

    bool near(float lhs, float rhs, float tolerance = 0.01f)
    {
        return std::fabs(lhs - rhs) <= tolerance;
    }

    void test_inverse_forward_round_trip()
    {
        const chassis::Velocity input{420.0f, -180.0f, 1.25f};
        bool saturated = true;
        const auto wheels = chassis::inverse(input, config, &saturated);
        assert(!saturated);

        const auto output = chassis::forward(wheels, config);
        assert(near(output.vx_mm_s, input.vx_mm_s));
        assert(near(output.vy_mm_s, input.vy_mm_s));
        assert(near(output.wz_rad_s, input.wz_rad_s));
    }

    void test_forward_has_equal_positive_wheels()
    {
        const auto wheels =
            chassis::inverse({300.0f, 0.0f, 0.0f}, config);
        assert(wheels.a_rpm > 0.0f);
        assert(near(wheels.a_rpm, wheels.b_rpm));
        assert(near(wheels.a_rpm, wheels.c_rpm));
        assert(near(wheels.a_rpm, wheels.d_rpm));
    }

    void test_left_strafe_wheel_signs()
    {
        const auto wheels =
            chassis::inverse({0.0f, 300.0f, 0.0f}, config);
        assert(wheels.a_rpm < 0.0f);
        assert(wheels.b_rpm > 0.0f);
        assert(wheels.c_rpm > 0.0f);
        assert(wheels.d_rpm < 0.0f);
    }

    void test_counter_clockwise_wheel_signs()
    {
        const auto wheels =
            chassis::inverse({0.0f, 0.0f, 1.0f}, config);
        assert(wheels.a_rpm < 0.0f);
        assert(wheels.b_rpm > 0.0f);
        assert(wheels.c_rpm < 0.0f);
        assert(wheels.d_rpm > 0.0f);
    }

    void test_saturation_preserves_ratios()
    {
        bool saturated = false;
        const auto wheels = chassis::inverse(
            {2000.0f, 1000.0f, 3.0f},
            config,
            &saturated);
        assert(saturated);

        const float maximum = std::fmax(
            std::fmax(std::fabs(wheels.a_rpm), std::fabs(wheels.b_rpm)),
            std::fmax(std::fabs(wheels.c_rpm), std::fabs(wheels.d_rpm)));
        assert(near(maximum, config.max_wheel_rpm, 0.001f));
    }

    void test_rejects_invalid_config()
    {
        chassis::Config invalid = config;
        invalid.wheel_radius_mm = 0.0f;
        assert(!chassis::valid_config(invalid));

        bool saturated = false;
        const auto wheels =
            chassis::inverse({100.0f, 0.0f, 0.0f}, invalid, &saturated);
        assert(near(wheels.a_rpm, 0.0f));
        assert(near(wheels.b_rpm, 0.0f));
        assert(near(wheels.c_rpm, 0.0f));
        assert(near(wheels.d_rpm, 0.0f));
    }
}

int main()
{
    test_inverse_forward_round_trip();
    test_forward_has_equal_positive_wheels();
    test_left_strafe_wheel_signs();
    test_counter_clockwise_wheel_signs();
    test_saturation_preserves_ratios();
    test_rejects_invalid_config();
    std::puts("mecanum kinematics tests passed");
    return 0;
}
```

- [ ] **Step 2: Add the failing test target**

Append to `tests/CMakeLists.txt`:

```cmake
add_executable(mecanum_kinematics_tests
    mecanum_kinematics_test.cc
    ../User/mecanum_kinematics.cc
)

target_include_directories(mecanum_kinematics_tests PRIVATE
    ../User
)

add_test(NAME mecanum_kinematics_tests COMMAND mecanum_kinematics_tests)
```

Run:

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug
```

Expected: configuration or compile fails because
`mecanum_kinematics.hh` does not exist.

- [ ] **Step 3: Implement configuration and kinematics**

Create `User/robot_config.hh`:

```cpp
#pragma once

#include "mecanum_kinematics.hh"

namespace robot
{
    inline constexpr chassis::Config Config{
        0.0f,      // wheel radius in mm; set after measurement
        0.0f,      // half wheelbase in mm; set after measurement
        0.0f,      // half track width in mm; set after measurement
        100.0f,    // commissioning wheel-speed limit
    };

    inline constexpr float MaxLinearMmS = 2000.0f;
    inline constexpr std::int16_t MaxYawDeciDegS = 3000;
    inline constexpr float MotorSign[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    inline constexpr float EncoderSign[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    inline constexpr std::uint8_t ImuYawAxis = 2;
    inline constexpr float ImuYawSign = 1.0f;
}
```

Create `User/mecanum_kinematics.hh` with:

```cpp
#pragma once

#include <cstdint>

namespace chassis
{
    struct Config {
        float wheel_radius_mm;
        float half_wheelbase_mm;
        float half_track_width_mm;
        float max_wheel_rpm;
    };

    struct Velocity {
        float vx_mm_s = 0.0f;
        float vy_mm_s = 0.0f;
        float wz_rad_s = 0.0f;
    };

    struct WheelRpm {
        float a_rpm = 0.0f;
        float b_rpm = 0.0f;
        float c_rpm = 0.0f;
        float d_rpm = 0.0f;
    };

    bool valid_config(const Config &config) noexcept;
    WheelRpm inverse(
        const Velocity &velocity,
        const Config &config,
        bool *saturated = nullptr) noexcept;
    Velocity forward(const WheelRpm &wheels, const Config &config) noexcept;
}
```

Create `User/mecanum_kinematics.cc`:

```cpp
#include "mecanum_kinematics.hh"

#include <algorithm>
#include <cmath>

namespace chassis
{
    namespace
    {
        constexpr float Pi = 3.14159265358979323846f;

        bool finite(const Velocity &value) noexcept
        {
            return std::isfinite(value.vx_mm_s) &&
                   std::isfinite(value.vy_mm_s) &&
                   std::isfinite(value.wz_rad_s);
        }

        float maximum_abs(const WheelRpm &wheels) noexcept
        {
            return std::max(
                {std::fabs(wheels.a_rpm),
                 std::fabs(wheels.b_rpm),
                 std::fabs(wheels.c_rpm),
                 std::fabs(wheels.d_rpm)});
        }
    }

    bool valid_config(const Config &config) noexcept
    {
        return std::isfinite(config.wheel_radius_mm) &&
               std::isfinite(config.half_wheelbase_mm) &&
               std::isfinite(config.half_track_width_mm) &&
               std::isfinite(config.max_wheel_rpm) &&
               config.wheel_radius_mm > 0.0f &&
               config.half_wheelbase_mm > 0.0f &&
               config.half_track_width_mm > 0.0f &&
               config.max_wheel_rpm > 0.0f;
    }

    WheelRpm inverse(
        const Velocity &velocity,
        const Config &config,
        bool *saturated) noexcept
    {
        if (saturated != nullptr) *saturated = false;
        if (!valid_config(config) || !finite(velocity)) return {};

        const float k =
            config.half_wheelbase_mm + config.half_track_width_mm;
        const float rpm_per_rad_s = 60.0f / (2.0f * Pi);
        WheelRpm wheels{
            (velocity.vx_mm_s - velocity.vy_mm_s -
             k * velocity.wz_rad_s) /
                config.wheel_radius_mm * rpm_per_rad_s,
            (velocity.vx_mm_s + velocity.vy_mm_s +
             k * velocity.wz_rad_s) /
                config.wheel_radius_mm * rpm_per_rad_s,
            (velocity.vx_mm_s + velocity.vy_mm_s -
             k * velocity.wz_rad_s) /
                config.wheel_radius_mm * rpm_per_rad_s,
            (velocity.vx_mm_s - velocity.vy_mm_s +
             k * velocity.wz_rad_s) /
                config.wheel_radius_mm * rpm_per_rad_s,
        };

        const float maximum = maximum_abs(wheels);
        if (maximum > config.max_wheel_rpm) {
            const float scale = config.max_wheel_rpm / maximum;
            wheels.a_rpm *= scale;
            wheels.b_rpm *= scale;
            wheels.c_rpm *= scale;
            wheels.d_rpm *= scale;
            if (saturated != nullptr) *saturated = true;
        }
        return wheels;
    }

    Velocity forward(const WheelRpm &wheels, const Config &config) noexcept
    {
        if (!valid_config(config)) return {};

        const float k =
            config.half_wheelbase_mm + config.half_track_width_mm;
        const float rad_s_per_rpm = 2.0f * Pi / 60.0f;
        const float wa = wheels.a_rpm * rad_s_per_rpm;
        const float wb = wheels.b_rpm * rad_s_per_rpm;
        const float wc = wheels.c_rpm * rad_s_per_rpm;
        const float wd = wheels.d_rpm * rad_s_per_rpm;

        return {
            config.wheel_radius_mm * 0.25f * (wa + wb + wc + wd),
            config.wheel_radius_mm * 0.25f * (-wa + wb + wc - wd),
            config.wheel_radius_mm / (4.0f * k) *
                (-wa + wb - wc + wd),
        };
    }
}
```

- [ ] **Step 4: Run the kinematics tests**

Run:

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug
ctest --test-dir build/tests -C Debug -R mecanum_kinematics_tests --output-on-failure
```

Expected: `100% tests passed`.

- [ ] **Step 5: Commit Task 1**

```powershell
git add User/robot_config.hh User/mecanum_kinematics.hh User/mecanum_kinematics.cc tests/mecanum_kinematics_test.cc tests/CMakeLists.txt
git commit -m "feat: add mecanum kinematics"
```

### Task 2: Heading and Odometry

**Files:**

- Create: `User/heading_estimator.hh`
- Create: `User/heading_estimator.cc`
- Create: `User/odometry.hh`
- Create: `User/odometry.cc`
- Create: `tests/odometry_test.cc`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Write failing heading and odometry tests**

Create `tests/odometry_test.cc`:

```cpp
#include "heading_estimator.hh"
#include "odometry.hh"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    constexpr chassis::Config config{
        30.0f, 80.0f, 70.0f, 100.0f
    };

    bool near(float lhs, float rhs, float tolerance = 0.05f)
    {
        return std::fabs(lhs - rhs) <= tolerance;
    }

    imu::Sample gyro_sample(float z_dps)
    {
        imu::Sample sample{};
        sample.gyro_dps.z = z_dps;
        return sample;
    }

    void test_heading_removes_z_bias()
    {
        heading::Estimator estimator(2, 1.0f, 20);
        for (int i = 0; i < 20; ++i) {
            estimator.add_bias_sample(gyro_sample(0.5f));
        }
        assert(estimator.bias_ready());
        estimator.update(gyro_sample(10.5f), 1.0f);
        assert(near(estimator.yaw_rad(), 10.0f * 3.14159265f / 180.0f));
    }

    void test_heading_normalizes_yaw()
    {
        heading::Estimator estimator(2, 1.0f, 1);
        estimator.add_bias_sample(gyro_sample(0.0f));
        estimator.update(gyro_sample(200.0f), 1.0f);
        assert(estimator.yaw_rad() >= -3.14159275f);
        assert(estimator.yaw_rad() <= 3.14159275f);
    }

    void test_odometry_straight_motion()
    {
        odometry::Estimator estimator(config);
        estimator.update({100.0f, 0.0f, 0.0f}, 0.0f, true, 1.0f);
        const auto pose = estimator.pose();
        assert(pose.x_mm == 100);
        assert(pose.y_mm == 0);
        assert(pose.yaw_deci_deg == 0);
    }

    void test_odometry_left_strafe()
    {
        odometry::Estimator estimator(config);
        estimator.update({0.0f, 100.0f, 0.0f}, 0.0f, true, 1.0f);
        const auto pose = estimator.pose();
        assert(pose.x_mm == 0);
        assert(pose.y_mm == 100);
    }

    void test_odometry_uses_gyro_and_falls_back_to_wheels()
    {
        odometry::Estimator estimator(config);
        estimator.update({0.0f, 0.0f, 1.0f}, 1.0f, true, 1.0f);
        assert(estimator.velocity().wz_rad_s == 1.0f);

        estimator.update({0.0f, 0.0f, -0.5f}, 1.0f, false, 1.0f);
        assert(estimator.velocity().wz_rad_s == -0.5f);
    }

    void test_origin_resets_all_pose_state()
    {
        odometry::Estimator estimator(config);
        estimator.update({100.0f, 20.0f, 0.1f}, 0.1f, true, 1.0f);
        estimator.set_pose({500, -300, 900});
        estimator.update({0.0f, 0.0f, 0.0f}, 0.0f, true, 1.0f);
        const auto pose = estimator.pose();
        assert(pose.x_mm == 500);
        assert(pose.y_mm == -300);
        assert(pose.yaw_deci_deg == 900);
    }
}

int main()
{
    test_heading_removes_z_bias();
    test_heading_normalizes_yaw();
    test_odometry_straight_motion();
    test_odometry_left_strafe();
    test_odometry_uses_gyro_and_falls_back_to_wheels();
    test_origin_resets_all_pose_state();
    std::puts("odometry tests passed");
    return 0;
}
```

- [ ] **Step 2: Add the failing test target**

Append:

```cmake
add_executable(odometry_tests
    odometry_test.cc
    ../User/heading_estimator.cc
    ../User/odometry.cc
)

target_include_directories(odometry_tests PRIVATE
    ../User
)

add_test(NAME odometry_tests COMMAND odometry_tests)
```

Run:

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug
```

Expected: compile fails because the heading and odometry headers do not exist.

- [ ] **Step 3: Implement heading estimator**

Create `User/heading_estimator.hh`:

```cpp
#pragma once

#include "icm20948.hh"

#include <cstddef>
#include <cstdint>

namespace heading
{
    class Estimator
    {
    public:
        Estimator(std::uint8_t axis, float sign, std::size_t required_samples);
        void add_bias_sample(const imu::Sample &sample) noexcept;
        void update(const imu::Sample &sample, float dt_seconds) noexcept;
        void reset() noexcept;
        bool bias_ready() const noexcept;
        float yaw_rad() const noexcept;
        float yaw_rate_rad_s() const noexcept;

    private:
        std::uint8_t axis_;
        float sign_;
        std::size_t required_samples_;
        std::size_t sample_count_ = 0;
        double bias_sum_dps_ = 0.0;
        float bias_dps_ = 0.0f;
        float yaw_rad_ = 0.0f;
        float yaw_rate_rad_s_ = 0.0f;
    };
}
```

Create `User/heading_estimator.cc` using a `select_axis()` helper for X/Y/Z,
averaging all calibration samples, subtracting the bias on update, multiplying by
`π/180`, and normalizing yaw to `[-π, π]`:

```cpp
#include "heading_estimator.hh"

#include <cmath>

namespace heading
{
    namespace
    {
        constexpr float Pi = 3.14159265358979323846f;

        float select_axis(
            const imu::Sample &sample,
            std::uint8_t axis) noexcept
        {
            if (axis == 0) return sample.gyro_dps.x;
            if (axis == 1) return sample.gyro_dps.y;
            return sample.gyro_dps.z;
        }

        float normalize_angle(float angle) noexcept
        {
            while (angle > Pi) angle -= 2.0f * Pi;
            while (angle <= -Pi) angle += 2.0f * Pi;
            return angle;
        }
    }

    Estimator::Estimator(
        std::uint8_t axis,
        float sign,
        std::size_t required_samples)
        : axis_(axis > 2 ? 2 : axis)
        , sign_(sign < 0.0f ? -1.0f : 1.0f)
        , required_samples_(required_samples == 0 ? 1 : required_samples)
    {
    }

    void Estimator::add_bias_sample(const imu::Sample &sample) noexcept
    {
        if (bias_ready()) return;
        bias_sum_dps_ += select_axis(sample, axis_);
        ++sample_count_;
        if (sample_count_ >= required_samples_) {
            bias_dps_ = static_cast<float>(
                bias_sum_dps_ / static_cast<double>(sample_count_));
        }
    }

    void Estimator::update(
        const imu::Sample &sample,
        float dt_seconds) noexcept
    {
        if (!bias_ready() || !std::isfinite(dt_seconds) ||
            dt_seconds <= 0.0f) {
            return;
        }
        const float rate_dps =
            sign_ * (select_axis(sample, axis_) - bias_dps_);
        yaw_rate_rad_s_ = rate_dps * Pi / 180.0f;
        yaw_rad_ = normalize_angle(
            yaw_rad_ + yaw_rate_rad_s_ * dt_seconds);
    }

    void Estimator::reset() noexcept
    {
        sample_count_ = 0;
        bias_sum_dps_ = 0.0;
        bias_dps_ = 0.0f;
        yaw_rad_ = 0.0f;
        yaw_rate_rad_s_ = 0.0f;
    }

    bool Estimator::bias_ready() const noexcept
    {
        return sample_count_ >= required_samples_;
    }

    float Estimator::yaw_rad() const noexcept
    {
        return yaw_rad_;
    }

    float Estimator::yaw_rate_rad_s() const noexcept
    {
        return yaw_rate_rad_s_;
    }
}
```

- [ ] **Step 4: Implement odometry**

Create `User/odometry.hh`:

```cpp
#pragma once

#include "mecanum_kinematics.hh"

#include <cstdint>

namespace odometry
{
    struct Pose {
        std::int32_t x_mm = 0;
        std::int32_t y_mm = 0;
        std::int16_t yaw_deci_deg = 0;
    };

    class Estimator
    {
    public:
        explicit Estimator(const chassis::Config &config);
        void update(
            const chassis::Velocity &wheel_velocity,
            float gyro_wz_rad_s,
            bool gyro_valid,
            float dt_seconds) noexcept;
        void set_pose(const Pose &pose) noexcept;
        void reset(float yaw_rad = 0.0f) noexcept;
        const Pose &pose() const noexcept;
        const chassis::Velocity &velocity() const noexcept;

    private:
        chassis::Config config_;
        Pose pose_{};
        chassis::Velocity velocity_{};
        float yaw_rad_ = 0.0f;
        double x_mm_ = 0.0;
        double y_mm_ = 0.0;
    };
}
```

Create `User/odometry.cc`. Use the chosen angular rate as `velocity_.wz_rad_s`,
integrate world velocities with the midpoint yaw, round coordinates to nearest
mm, and normalize `yaw_deci_deg` into `-1800 < yaw <= 1800`:

```cpp
#include "odometry.hh"

#include <cmath>

namespace odometry
{
    namespace
    {
        constexpr float Pi = 3.14159265358979323846f;

        float normalize_rad(float angle) noexcept
        {
            while (angle > Pi) angle -= 2.0f * Pi;
            while (angle <= -Pi) angle += 2.0f * Pi;
            return angle;
        }

        void normalize_pose(Pose &pose) noexcept
        {
            while (pose.yaw_deci_deg <= -1800) pose.yaw_deci_deg += 3600;
            while (pose.yaw_deci_deg > 1800) pose.yaw_deci_deg -= 3600;
        }
    }

    Estimator::Estimator(const chassis::Config &config)
        : config_(config)
    {
    }

    void Estimator::update(
        const chassis::Velocity &wheel_velocity,
        float gyro_wz_rad_s,
        bool gyro_valid,
        float dt_seconds) noexcept
    {
        if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0f) return;

        velocity_ = wheel_velocity;
        velocity_.wz_rad_s =
            gyro_valid && std::isfinite(gyro_wz_rad_s)
                ? gyro_wz_rad_s
                : wheel_velocity.wz_rad_s;

        const float mid_yaw =
            normalize_rad(yaw_rad_ + velocity_.wz_rad_s * dt_seconds * 0.5f);
        const float cos_yaw = std::cos(mid_yaw);
        const float sin_yaw = std::sin(mid_yaw);
        x_mm_ +=
            (velocity_.vx_mm_s * cos_yaw -
             velocity_.vy_mm_s * sin_yaw) *
            dt_seconds;
        y_mm_ +=
            (velocity_.vx_mm_s * sin_yaw +
             velocity_.vy_mm_s * cos_yaw) *
            dt_seconds;

        yaw_rad_ = normalize_rad(
            yaw_rad_ + velocity_.wz_rad_s * dt_seconds);
        pose_.x_mm = static_cast<std::int32_t>(std::llround(x_mm_));
        pose_.y_mm = static_cast<std::int32_t>(std::llround(y_mm_));
        pose_.yaw_deci_deg = static_cast<std::int16_t>(
            std::llround(yaw_rad_ * 1800.0f / Pi));
        normalize_pose(pose_);
    }

    void Estimator::set_pose(const Pose &pose) noexcept
    {
        pose_ = pose;
        normalize_pose(pose_);
        x_mm_ = pose_.x_mm;
        y_mm_ = pose_.y_mm;
        yaw_rad_ = pose_.yaw_deci_deg * Pi / 1800.0f;
        velocity_ = {};
    }

    void Estimator::reset(float yaw_rad) noexcept
    {
        set_pose({
            0,
            0,
            static_cast<std::int16_t>(std::llround(yaw_rad * 1800.0f / Pi)),
        });
    }

    const Pose &Estimator::pose() const noexcept
    {
        return pose_;
    }

    const chassis::Velocity &Estimator::velocity() const noexcept
    {
        return velocity_;
    }
}
```

- [ ] **Step 5: Run odometry tests**

Run:

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug
ctest --test-dir build/tests -C Debug -R odometry_tests --output-on-failure
```

Expected: `100% tests passed`.

- [ ] **Step 6: Commit Task 2**

```powershell
git add User/heading_estimator.hh User/heading_estimator.cc User/odometry.hh User/odometry.cc tests/odometry_test.cc tests/CMakeLists.txt
git commit -m "feat: add mecanum odometry"
```

### Task 3: ASCII Protocol Parser and Status Formatter

**Files:**

- Create: `User/serial_protocol.hh`
- Create: `User/serial_protocol.cc`
- Create: `tests/serial_protocol_test.cc`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Write failing protocol tests**

Create `tests/serial_protocol_test.cc` with:

```cpp
#include "serial_protocol.hh"

#include <array>
#include <cassert>
#include <cstring>
#include <cstdio>

namespace
{
    void test_parses_motion_command()
    {
        serial::Command command{};
        assert(serial::parse_command(
            "CMD,1285,500,-200,-150", command));
        assert(command.kind == serial::CommandKind::motion);
        assert(command.sequence == 1285);
        assert(command.vx_mm_s == 500);
        assert(command.vy_mm_s == -200);
        assert(command.wz_deci_deg_s == -150);
    }

    void test_parses_stop_and_origin()
    {
        serial::Command command{};
        assert(serial::parse_command("STOP,77", command));
        assert(command.kind == serial::CommandKind::stop);

        assert(serial::parse_command(
            "ORIGIN,78,150,-300,905", command));
        assert(command.kind == serial::CommandKind::origin);
        assert(command.x_mm == 150);
        assert(command.y_mm == -300);
        assert(command.yaw_deci_deg == 905);
    }

    void test_rejects_bad_ranges_and_fields()
    {
        serial::Command command{};
        assert(!serial::parse_command("CMD,1,2001,0,0", command));
        assert(!serial::parse_command("CMD,1,1,2", command));
        assert(!serial::parse_command("CMD,-1,0,0,0", command));
        assert(!serial::parse_command("ORIGIN,1,0,0,-1801", command));
        assert(!serial::parse_command("RUN,1,0,0", command));
    }

    void test_line_receiver_handles_crlf_and_oversize()
    {
        serial::LineReceiver receiver;
        std::array<char, serial::MaxLineLength> line{};
        std::size_t length = 0;

        for (const char *text = "CMD,1,0,0,0\r\n"; *text != '\0'; ++text) {
            if (receiver.push(
                    static_cast<std::uint8_t>(*text),
                    line.data(),
                    line.size(),
                    &length)) {
                line[length] = '\0';
            }
        }
        assert(std::strcmp(line.data(), "CMD,1,0,0,0") == 0);

        for (std::size_t i = 0; i < serial::MaxLineLength + 10; ++i) {
            receiver.push('X', line.data(), line.size(), &length);
        }
        assert(!receiver.push(
            '\n', line.data(), line.size(), &length));
    }

    void test_formats_status_with_optional_fields()
    {
        serial::Status status{};
        status.sequence = 1285;
        status.pose = {150, -200, 905};
        status.velocity = {300.0f, 20.0f, 0.1f};
        status.wheel_rpm = {34.0f, 35.0f, 36.0f, 37.0f};
        status.error = serial::ErrorCode::none;
        status.tick_ms = 12345;

        std::array<char, serial::MaxLineLength + 1> output{};
        const auto length = serial::format_status(
            status, output.data(), output.size());
        assert(length > 0);
        assert(std::strncmp(
            output.data(),
            "STA,1285,150,-200,905,300,20,6,34,35,36,37,ERR:NONE,T:12345\n",
            70) == 0);
    }
}

int main()
{
    test_parses_motion_command();
    test_parses_stop_and_origin();
    test_rejects_bad_ranges_and_fields();
    test_line_receiver_handles_crlf_and_oversize();
    test_formats_status_with_optional_fields();
    std::puts("serial protocol tests passed");
    return 0;
}
```

- [ ] **Step 2: Add the failing test target**

Append:

```cmake
add_executable(serial_protocol_tests
    serial_protocol_test.cc
    ../User/serial_protocol.cc
)

target_include_directories(serial_protocol_tests PRIVATE
    ../User
)

add_test(NAME serial_protocol_tests COMMAND serial_protocol_tests)
```

Run:

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug
```

Expected: compile fails because `serial_protocol.hh` does not exist.

- [ ] **Step 3: Implement protocol types and parser**

Create `User/serial_protocol.hh` with these exact public types:

```cpp
#pragma once

#include "odometry.hh"
#include "mecanum_kinematics.hh"

#include <cstddef>
#include <cstdint>

namespace serial
{
    inline constexpr std::size_t MaxLineLength = 192;

    enum class CommandKind : std::uint8_t {
        motion,
        stop,
        origin,
    };

    struct Command {
        CommandKind kind = CommandKind::stop;
        std::uint16_t sequence = 0;
        std::int16_t vx_mm_s = 0;
        std::int16_t vy_mm_s = 0;
        std::int16_t wz_deci_deg_s = 0;
        std::int32_t x_mm = 0;
        std::int32_t y_mm = 0;
        std::int16_t yaw_deci_deg = 0;
    };

    enum class ErrorCode : std::uint8_t {
        none,
        kinematics_limit,
        imu_error,
        command_timeout,
        encoder_lost,
        calibration_required,
    };

    struct Status {
        std::uint16_t sequence = 0;
        odometry::Pose pose{};
        chassis::Velocity velocity{};
        chassis::WheelRpm wheel_rpm{};
        ErrorCode error = ErrorCode::none;
        std::uint32_t tick_ms = 0;
    };

    class LineReceiver
    {
    public:
        bool push(
            std::uint8_t byte,
            char *line,
            std::size_t capacity,
            std::size_t *length) noexcept;
        void reset() noexcept;

    private:
        std::size_t length_ = 0;
        bool discarding_ = false;
        bool pending_cr_ = false;
    };

    bool parse_command(const char *line, Command &command) noexcept;
    std::size_t format_status(
        const Status &status,
        char *output,
        std::size_t capacity) noexcept;
    const char *error_name(ErrorCode error) noexcept;
}
```

Create `User/serial_protocol.cc`. Implement manual comma splitting and integer
range checks; do not use exceptions or dynamic allocation. `LineReceiver` must
return true on `\n`, remove one trailing `\r`, discard empty lines, and discard
all bytes through the next newline after the capacity is exceeded. `format_status`
uses integer rounding and must return zero if the output buffer is too small.

- [ ] **Step 4: Run protocol tests**

Run:

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug
ctest --test-dir build/tests -C Debug -R serial_protocol_tests --output-on-failure
```

Expected: `100% passed`.

- [ ] **Step 5: Commit Task 3**

```powershell
git add User/serial_protocol.hh User/serial_protocol.cc tests/serial_protocol_test.cc tests/CMakeLists.txt
git commit -m "feat: add chassis serial protocol codec"
```

### Task 4: USART3 and Interrupt Transport

**Files:**

- Create: `Core/Inc/usart.h`
- Create: `Core/Src/usart.c`
- Create: `User/uart_transport.hh`
- Create: `User/uart_transport.cc`
- Modify: `Core/Inc/stm32f4xx_hal_conf.h`
- Modify: `Core/Inc/stm32f4xx_it.h`
- Modify: `Core/Src/main.c`
- Modify: `Core/Src/stm32f4xx_it.c`
- Modify: `CMakeLists.txt`
- Modify: `cmake/stm32cubemx/CMakeLists.txt`

- [ ] **Step 1: Enable UART HAL**

In `Core/Inc/stm32f4xx_hal_conf.h`, replace:

```c
/* #define HAL_UART_MODULE_ENABLED */
```

with:

```c
#define HAL_UART_MODULE_ENABLED
```

In `cmake/stm32cubemx/CMakeLists.txt`, add:

```cmake
${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/usart.c
```

to `MX_Application_Src`, and add:

```cmake
${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
```

to `STM32_Drivers_Src`.

- [ ] **Step 2: Add USART3 hardware initialization**

Create `Core/Inc/usart.h`:

```c
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart3;

void MX_USART3_UART_Init(void);

#ifdef __cplusplus
}
#endif

#endif
```

Create `Core/Src/usart.c` with USART3 on PD8/PD9, `115200` baud, 8 data bits,
no parity, one stop bit, no flow control, GPIO alternate function `GPIO_AF7_USART3`,
and `HAL_NVIC_SetPriority(USART3_IRQn, 5, 0)` before enabling the IRQ.

- [ ] **Step 3: Add the IRQ and initialization call**

In `Core/Inc/stm32f4xx_it.h`, declare:

```c
void USART3_IRQHandler(void);
```

In `Core/Src/stm32f4xx_it.c`, add:

```c
void USART3_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart3);
}
```

In `Core/Src/main.c`, include `usart.h` and call `MX_USART3_UART_Init()` after
`MX_I2C2_Init()` and before `application_init()`.

- [ ] **Step 4: Implement interrupt transport**

Create `User/uart_transport.hh`:

```cpp
#pragma once

#include <cstddef>
#include <cstdint>

namespace uart_transport
{
    void init() noexcept;
    bool read(std::uint8_t &byte) noexcept;
    bool transmit(const char *data, std::size_t size) noexcept;
    void on_rx_byte(std::uint8_t byte) noexcept;
    void on_tx_complete() noexcept;
    std::uint32_t dropped_rx_bytes() noexcept;
}
```

Create `User/uart_transport.cc`:

```cpp
#include "uart_transport.hh"

#include "usart.h"

#include <algorithm>
#include <array>
#include <cstring>

namespace uart_transport
{
    namespace
    {
        constexpr std::size_t RxCapacity = 256;
        constexpr std::size_t TxCapacity = 192;
        std::array<std::uint8_t, RxCapacity> rx_buffer{};
        std::array<char, TxCapacity> tx_buffer{};
        volatile std::size_t rx_head = 0;
        volatile std::size_t rx_tail = 0;
        volatile std::uint32_t rx_dropped = 0;
        volatile bool tx_busy = false;
        std::uint8_t rx_byte = 0;

        void rearm_rx()
        {
            (void)HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
        }
    }

    void init() noexcept
    {
        rearm_rx();
    }

    bool read(std::uint8_t &byte) noexcept
    {
        if (rx_tail == rx_head) return false;
        byte = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) % RxCapacity;
        return true;
    }

    bool transmit(const char *data, std::size_t size) noexcept
    {
        if (tx_busy || data == nullptr || size > TxCapacity) return false;
        std::memcpy(tx_buffer.data(), data, size);
        tx_busy = true;
        if (HAL_UART_Transmit_IT(
                &huart3,
                reinterpret_cast<std::uint8_t *>(tx_buffer.data()),
                static_cast<std::uint16_t>(size)) != HAL_OK) {
            tx_busy = false;
            return false;
        }
        return true;
    }

    void on_rx_byte(std::uint8_t byte) noexcept
    {
        const std::size_t next = (rx_head + 1) % RxCapacity;
        if (next == rx_tail) {
            ++rx_dropped;
        } else {
            rx_buffer[rx_head] = byte;
            rx_head = next;
        }
    }

    void on_tx_complete() noexcept
    {
        tx_busy = false;
    }

    std::uint32_t dropped_rx_bytes() noexcept
    {
        return rx_dropped;
    }
}
```

Define HAL callbacks in the same `.cc`:

```cpp
extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART3) {
        uart_transport::on_rx_byte(
            *reinterpret_cast<std::uint8_t *>(uart->pRxBuffPtr));
        (void)HAL_UART_Receive_IT(uart, uart->pRxBuffPtr, 1);
    }
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART3) {
        uart_transport::on_tx_complete();
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART3) {
        (void)HAL_UART_Receive_IT(uart, uart->pRxBuffPtr, 1);
    }
}
```

- [ ] **Step 5: Add user sources to the firmware**

Append to `CMakeLists.txt` target sources:

```cmake
    User/heading_estimator.cc
    User/mecanum_kinematics.cc
    User/odometry.cc
    User/serial_protocol.cc
    User/uart_transport.cc
```

- [ ] **Step 6: Build the UART integration**

Run:

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

Expected: `bigkeng.elf` links successfully with USART3 symbols.

- [ ] **Step 7: Commit Task 4**

```powershell
git add Core/Inc/usart.h Core/Src/usart.c User/uart_transport.hh User/uart_transport.cc Core/Inc/stm32f4xx_hal_conf.h Core/Inc/stm32f4xx_it.h Core/Src/main.c Core/Src/stm32f4xx_it.c CMakeLists.txt cmake/stm32cubemx/CMakeLists.txt User/heading_estimator.cc User/heading_estimator.hh User/mecanum_kinematics.cc User/mecanum_kinematics.hh User/odometry.cc User/odometry.hh User/serial_protocol.cc User/serial_protocol.hh
git commit -m "feat: add USART3 transport"
```

### Task 5: Application Control, Safety, and Telemetry

**Files:**

- Modify: `User/application.hh`
- Modify: `User/application.cc`

- [ ] **Step 1: Extend the public application interface**

Add to `User/application.hh`:

```cpp
    struct BodyVelocity {
        float vx_mm_s = 0.0f;
        float vy_mm_s = 0.0f;
        float wz_rad_s = 0.0f;
    };

    void set_body_velocity(const BodyVelocity &velocity);
    void stop_chassis();
    void set_pose(std::int32_t x_mm, std::int32_t y_mm, std::int16_t yaw_deci_deg);
    odometry::Pose pose();
    BodyVelocity actual_body_velocity();
```

Include `odometry.hh` and keep the existing wheel-level API for bench testing.

- [ ] **Step 2: Add protocol and safety state**

In the anonymous namespace of `User/application.cc`, add:

```cpp
    serial::LineReceiver line_receiver;
    heading::Estimator heading_estimator(
        robot::ImuYawAxis,
        robot::ImuYawSign,
        50);
    odometry::Estimator odometry_estimator(robot::Config);
```

Also add state for:

- latest command sequence;
- last valid command tick;
- last control tick;
- last IMU heading-integration tick;
- current body target;
- `command_active`;
- `encoder_fault`;
- `calibration_required`;
- `kinematics_limited`;
- `imu_fault`;
- IMU bias sample count and start tick.

- [ ] **Step 3: Apply kinematics and update odometry every 10 ms**

At the start of `application::loop()`, update all four controllers. At a 10 ms
interval, perform:

```cpp
chassis::WheelRpm measured{
    speed_controller_a.speed_rpm() * robot::EncoderSign[0],
    speed_controller_b.speed_rpm() * robot::EncoderSign[1],
    speed_controller_c.speed_rpm() * robot::EncoderSign[2],
    speed_controller_d.speed_rpm() * robot::EncoderSign[3],
};
const auto wheel_velocity = chassis::forward(measured, robot::Config);
odometry_estimator.update(
    wheel_velocity,
    heading_estimator.yaw_rate_rad_s(),
    heading_estimator.bias_ready() && gyro_ready,
    dt_seconds);
```

`Heading::Estimator::update()` must be called once for every new IMU sample,
using the measured interval between IMU samples. Odometry consumes the latest
heading-estimator yaw rate and must not duplicate axis, sign, or bias logic.

- [ ] **Step 4: Process incoming commands**

Drain `uart_transport::read()` and feed each byte into `serial::LineReceiver`.
When a full line is produced:

- Parse using `serial::parse_command`.
- Reject a stale sequence using `static_cast<std::int16_t>(new-old) <= 0`.
- For `motion`, update the body target, command tick, sequence, and clear
  `command_timeout`.
- For `stop`, call `stop_chassis()`, record sequence, and leave `command_active`
  false.
- For `origin`, set the pose and establish a new sequence baseline.

Convert `wz_deci_deg_s` to rad/s before calling `chassis::inverse`.
Reject non-zero motion while `calibration_required` or `controls_ready_` is false.

- [ ] **Step 5: Implement timeout and encoder loss**

Every 10 ms:

```cpp
if (command_active && now - last_command_tick > 500) {
    command_active = false;
    command_timeout = true;
    stop_chassis();
}
```

For each wheel, if `std::fabs(target_rpm) > 5.0f` and
`std::fabs(measured_rpm) < 1.0f`, accumulate a per-wheel stall timer; otherwise
clear it. If any timer reaches 300 ms, set `encoder_fault`, call
`stop_chassis()`, and report `ERR:ENCODER_LOST`. Keep this fault latched until
reset.

- [ ] **Step 6: Calibrate IMU and apply the heading**

After IMU initialization, collect at least 50 samples over 1 second with motors
stopped. Feed each to `heading_estimator.add_bias_sample()`. On successful
completion:

- reset `heading_estimator` yaw to zero;
- reset odometry yaw to zero;
- use `heading_estimator.yaw_rad()` as the IMU heading source.

During calibration, motion remains prohibited. On IMU communication failure,
set `imu_fault`, continue with wheel-derived `ωz`, and permit motion.

- [ ] **Step 7: Publish status every 200 ms**

Build `serial::Status` from:

- current sequence;
- odometry pose;
- odometry actual velocity;
- four measured RPM;
- highest-priority active error;
- `HAL_GetTick()`.

Call `serial::format_status()` and `uart_transport::transmit()`. If TX is still
busy, skip that status frame rather than blocking the control loop.

Error priority is:

```text
ENCODER_LOST > CMD_TIMEOUT > CALIBRATION_REQUIRED >
IMU_ERROR > KINEMATICS_LIMIT > NONE
```

- [ ] **Step 8: Start UART receive**

At the end of `application::init()`, call `uart_transport::init()` and leave all
motor targets at zero. Never enable motion automatically.

- [ ] **Step 9: Build both firmware configurations**

Run:

```powershell
cmake --build --preset Debug --clean-first
cmake --build --preset Release --clean-first
```

Expected: both builds link `bigkeng.elf` and print FLASH/RAM usage.

- [ ] **Step 10: Commit Task 5**

```powershell
git add User/application.hh User/application.cc
git commit -m "feat: integrate mecanum control and telemetry"
```

### Task 6: Documentation and Full Verification

**Files:**

- Modify: `README.md`
- Modify: `docs/上位机串口协议.md`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Update the host protocol**

Replace differential `v + steer` examples with:

```text
CMD,<seq>,<vx>,<vy>,<wz>
STOP,<seq>
ORIGIN,<seq>,<x>,<y>,<yaw>
STA,<seq>,<x>,<y>,<yaw>,<vx>,<vy>,<wz>,<a>,<b>,<c>,<d>[,ERR:<name>][,T:<ms>]
```

Document units, ranges, sequence handling, 200 ms heartbeat, 500 ms timeout, and
the STM32-side inverse/forward kinematics.

- [ ] **Step 2: Update the README**

Replace section 8 with X-type mecanum formulas, the A-D corner mapping, pose
scope, calibration requirements, and the currently unmeasured mechanical values.
State that motors remain disabled while any mechanical dimension is zero.

- [ ] **Step 3: Keep host tests isolated from the ARM target**

Do not add host-only tests directly to the root ARM firmware target. The unified
host test entry remains `tests/CMakeLists.txt`, and all test executables are
registered there through CTest.

- [ ] **Step 4: Run the complete host test suite cleanly**

Run:

```powershell
cmake -S tests -B build/tests
cmake --build build/tests --config Debug --clean-first
ctest --test-dir build/tests -C Debug --output-on-failure
```

Expected: all existing and new tests pass.

- [ ] **Step 5: Run both firmware builds cleanly**

Run:

```powershell
cmake --build --preset Debug --clean-first
cmake --build --preset Release --clean-first
```

Expected: both builds succeed.

- [ ] **Step 6: Inspect final behavior**

Confirm from source and tests:

- all initial motion targets are zero;
- no UART callback performs kinematics or controls motors;
- every valid non-zero command requires a valid mechanical configuration;
- missing commands stop after 500 ms;
- motor and encoder sign calibration is applied exactly once;
- status cannot exceed 192 bytes;
- `ORIGIN` resets both floating and integer pose state.

- [ ] **Step 7: Commit documentation**

```powershell
git add README.md docs/上位机串口协议.md CMakeLists.txt cmake/stm32cubemx/CMakeLists.txt
git commit -m "docs: document mecanum serial control"
```

## Execution Notes

- The worktree already contains uncommitted I2C, IMU, OLED, and motor work. Preserve
  all existing changes and stage only files changed by the active task.
- Mechanical dimensions deliberately start at zero. The firmware must reject
  motion until the measured radius, `Lx`, and `Ly` are configured.
- Host tests compile with MSVC and must not include HAL headers.
- ARM firmware compilation is the integration check for HAL and interrupt code.
