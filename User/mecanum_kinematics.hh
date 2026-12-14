#pragma once

namespace chassis
{
    struct WheelLimits {
        float a_rpm;
        float b_rpm;
        float c_rpm;
        float d_rpm;
    };

    struct Config {
        float wheel_radius_mm;
        float half_wheelbase_mm;
        float half_track_width_mm;
        WheelLimits wheel_limits;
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
} // namespace chassis
