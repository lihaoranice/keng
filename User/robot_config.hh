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

    // A/B: JGB37-520, 30:1 gearbox, 11-line Hall encoder, four-edge counting:
    //      11 * 30 * 4 = 1320 counts per output-shaft revolution.
    // C/D: JGB-520R80-12, 90:1 gearbox, 11-line Hall encoder, four-edge
    //      counting: 11 * 90 * 4 = 3960 counts per output-shaft revolution.
    // Confirm these values with a full-turn count before high-speed operation.
    inline constexpr float EncoderCountsPerOutputRevolution[4] = {
        1320.0f, // A: JGB37-520, 30:1
        1320.0f, // B: JGB37-520, 30:1
        3960.0f, // C: JGB-520R80-12, 90:1
        3960.0f, // D: JGB-520R80-12, 90:1
    };

    // Output-RPM gains differ because A/B are high-speed 330 RPM motors and
    // C/D are low-speed 90:1 geared motors. A/B use a softer response; C/D
    // need more startup duty and less integral windup.
    inline constexpr PidParameters PidGains[4] = {
        {0.06f, 0.03f, 0.0f}, // A: JGB37-520
        {0.06f, 0.03f, 0.0f}, // B: JGB37-520
        {0.15f, 0.05f, 0.0f}, // C: JGB-520R80-12
        {0.15f, 0.05f, 0.0f}, // D: JGB-520R80-12
    };

    inline constexpr chassis::WheelLimits MaxWheelRpm{
        100.0f,
        100.0f,
        100.0f,
        100.0f,
    };

    inline constexpr chassis::Config Config{
        40.0f,  // wheel radius: 4 cm
        60.0f,  // half wheelbase: 12 cm / 2
        95.0f,  // half track width: 19 cm / 2
        MaxWheelRpm,
    };

    inline constexpr float MaxLinearMmS = 2000.0f;
    inline constexpr std::int16_t MaxYawDeciDegS = 1800;
    // Bench/assignment mode: never latch a wheel fault or block motion while
    // the IMU is still collecting its startup bias.
    inline constexpr bool EnableEncoderStallProtection = false;
    inline constexpr bool BlockMotionDuringImuCalibration = false;
    inline constexpr float MotorSign[4] = {1.0f, 1.0f, -1.0f, -1.0f};
    inline constexpr float EncoderSign[4] = {1.0f, -1.0f, -1.0f, -1.0f};
    inline constexpr std::uint8_t ImuYawAxis = 2;
    inline constexpr float ImuYawSign = 1.0f;
} // namespace robot
