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
    } // namespace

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

        const float value = select_axis(sample, axis_);
        if (!std::isfinite(value)) return;

        bias_sum_dps_ += value;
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
            yaw_rate_rad_s_ = 0.0f;
            return;
        }

        const float value = select_axis(sample, axis_);
        if (!std::isfinite(value)) {
            yaw_rate_rad_s_ = 0.0f;
            return;
        }

        const float rate_dps = sign_ * (value - bias_dps_);
        yaw_rate_rad_s_ = rate_dps * Pi / 180.0f;
        yaw_rad_ = normalize_angle(
            yaw_rad_ + yaw_rate_rad_s_ * dt_seconds);
    }

    void Estimator::reset() noexcept
    {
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

    float Estimator::bias_dps() const noexcept
    {
        return bias_dps_;
    }
} // namespace heading
