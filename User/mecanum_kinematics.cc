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

        bool valid_limit(float limit) noexcept
        {
            return std::isfinite(limit) && limit > 0.0f;
        }
    } // namespace

    bool valid_config(const Config &config) noexcept
    {
        return std::isfinite(config.wheel_radius_mm) &&
               std::isfinite(config.half_wheelbase_mm) &&
               std::isfinite(config.half_track_width_mm) &&
               config.wheel_radius_mm > 0.0f &&
               config.half_wheelbase_mm > 0.0f &&
               config.half_track_width_mm > 0.0f &&
               valid_limit(config.wheel_limits.a_rpm) &&
               valid_limit(config.wheel_limits.b_rpm) &&
               valid_limit(config.wheel_limits.c_rpm) &&
               valid_limit(config.wheel_limits.d_rpm);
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
            (velocity.vx_mm_s - velocity.vy_mm_s +
             k * velocity.wz_rad_s) /
                config.wheel_radius_mm * rpm_per_rad_s,
            (velocity.vx_mm_s + velocity.vy_mm_s -
             k * velocity.wz_rad_s) /
                config.wheel_radius_mm * rpm_per_rad_s,
        };

        const auto limit_ratio = [](float value, float limit) {
            return std::fabs(value) > limit
                       ? limit / std::fabs(value)
                       : 1.0f;
        };
        const float scale = std::min(
            {1.0f,
             limit_ratio(wheels.a_rpm, config.wheel_limits.a_rpm),
             limit_ratio(wheels.b_rpm, config.wheel_limits.b_rpm),
             limit_ratio(wheels.c_rpm, config.wheel_limits.c_rpm),
             limit_ratio(wheels.d_rpm, config.wheel_limits.d_rpm)});
        if (scale < 1.0f) {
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
            config.wheel_radius_mm * 0.25f * (-wa + wb - wc + wd),
            config.wheel_radius_mm / (4.0f * k) *
                (-wa + wb + wc - wd),
        };
    }
} // namespace chassis
