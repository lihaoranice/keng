#pragma once

#include "mecanum_kinematics.hh"

#include <array>
#include <cstdint>

namespace safety
{
    bool command_timed_out(
        bool command_active,
        std::uint32_t now_ms,
        std::uint32_t last_command_ms,
        std::uint32_t timeout_ms) noexcept;

    class StallDetector
    {
    public:
        void reset() noexcept;
        bool update(
            const chassis::WheelRpm &target,
            const chassis::WheelRpm &actual,
            float dt_ms) noexcept;

    private:
        std::array<float, 4> elapsed_ms_{};
    };
} // namespace safety
