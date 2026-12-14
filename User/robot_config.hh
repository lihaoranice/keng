#pragma once

#include "mecanum_kinematics.hh"

#include <cstdint>

namespace robot
{
    struct PidParameters {
        float kp;
        float ki;
        float kd;
    };

    // Four wheels use different motors. Replace each value with its measured
    // encoder counts per output-shaft revolution.
    inline constexpr float EncoderCountsPerOutputRevolution[4] = {
        3960.0f, // A: JGB37-520, measure and replace
        3960.0f, // B: JGB37-520, measure and replace
        3960.0f, // C: JGB37-520R90-12 (90:1), verify encoder lines
        3960.0f, // D: JGB37-520R90-12 (90:1), verify encoder lines
    };

    inline constexpr PidParameters PidGains[4] = {
        {0.10f, 0.10f, 0.0f},
        {0.10f, 0.10f, 0.0f},
        {0.10f, 0.10f, 0.0f},
        {0.10f, 0.10f, 0.0f},
    };

    inline constexpr chassis::WheelLimits MaxWheelRpm{
        100.0f,
        100.0f,
        100.0f,
        100.0f,
    };

    inline constexpr chassis::Config Config{
        0.0f,   // wheel radius in mm; set after measurement
        0.0f,   // half wheelbase in mm; set after measurement
        0.0f,   // half track width in mm; set after measurement
        MaxWheelRpm,
    };

    inline constexpr float MaxLinearMmS = 2000.0f;
    inline constexpr std::int16_t MaxYawDeciDegS = 1800;
    inline constexpr float MotorSign[4] = {1.0f, 1.0f, 1.0f, -1.0f};
    inline constexpr float EncoderSign[4] = {1.0f, -1.0f, 1.0f, -1.0f};
    inline constexpr std::uint8_t ImuYawAxis = 2;
    inline constexpr float ImuYawSign = 1.0f;
} // namespace robot
