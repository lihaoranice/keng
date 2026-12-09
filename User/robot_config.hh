#pragma once

#include "mecanum_kinematics.hh"

#include <cstdint>

namespace robot
{
    inline constexpr chassis::Config Config{
        0.0f,   // wheel radius in mm; set after measurement
        0.0f,   // half wheelbase in mm; set after measurement
        0.0f,   // half track width in mm; set after measurement
        100.0f, // commissioning wheel-speed limit
    };

    inline constexpr float MaxLinearMmS = 2000.0f;
    inline constexpr std::int16_t MaxYawDeciDegS = 3000;
    inline constexpr float MotorSign[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    inline constexpr float EncoderSign[4] = {-1.0f, 1.0f, 1.0f, 1.0f};
    inline constexpr std::uint8_t ImuYawAxis = 2;
    inline constexpr float ImuYawSign = 1.0f;
} // namespace robot
