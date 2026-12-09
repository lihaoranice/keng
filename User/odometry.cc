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

        bool finite(const chassis::Velocity &velocity) noexcept
        {
            return std::isfinite(velocity.vx_mm_s) &&
                   std::isfinite(velocity.vy_mm_s) &&
                   std::isfinite(velocity.wz_rad_s);
        }
    } // namespace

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
        if (!finite(wheel_velocity) ||
            !std::isfinite(dt_seconds) ||
            dt_seconds <= 0.0f) {
            return;
        }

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
} // namespace odometry
