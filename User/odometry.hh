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
} // namespace odometry
