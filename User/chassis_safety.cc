#include "chassis_safety.hh"

#include <cmath>

namespace safety
{
    namespace
    {
        constexpr float TargetThresholdRpm = 5.0f;
        constexpr float ActualThresholdRpm = 1.0f;
        constexpr float StallTimeoutMs = 300.0f;
    } // namespace

    bool command_timed_out(
        bool command_active,
        std::uint32_t now_ms,
        std::uint32_t last_command_ms,
        std::uint32_t timeout_ms) noexcept
    {
        return command_active &&
               static_cast<std::uint32_t>(now_ms - last_command_ms) >
                   timeout_ms;
    }

    void StallDetector::reset() noexcept
    {
        elapsed_ms_.fill(0.0f);
    }

    bool StallDetector::update(
        const chassis::WheelRpm &target,
        const chassis::WheelRpm &actual,
        float dt_ms) noexcept
    {
        if (!std::isfinite(dt_ms) || dt_ms <= 0.0f) return false;

        const std::array<float, 4> targets{
            target.a_rpm,
            target.b_rpm,
            target.c_rpm,
            target.d_rpm,
        };
        const std::array<float, 4> speeds{
            actual.a_rpm,
            actual.b_rpm,
            actual.c_rpm,
            actual.d_rpm,
        };

        bool stalled = false;
        for (std::size_t i = 0; i < elapsed_ms_.size(); ++i) {
            if (std::isfinite(targets[i]) &&
                std::isfinite(speeds[i]) &&
                std::fabs(targets[i]) > TargetThresholdRpm &&
                std::fabs(speeds[i]) < ActualThresholdRpm) {
                elapsed_ms_[i] += dt_ms;
                if (elapsed_ms_[i] >= StallTimeoutMs) stalled = true;
            } else {
                elapsed_ms_[i] = 0.0f;
            }
        }
        return stalled;
    }
} // namespace safety
