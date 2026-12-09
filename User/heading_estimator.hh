#pragma once

#include "icm20948.hh"

#include <cstddef>
#include <cstdint>

namespace heading
{
    class Estimator
    {
    public:
        Estimator(std::uint8_t axis, float sign, std::size_t required_samples);

        void add_bias_sample(const imu::Sample &sample) noexcept;
        void update(const imu::Sample &sample, float dt_seconds) noexcept;
        void reset() noexcept;

        bool bias_ready() const noexcept;
        float yaw_rad() const noexcept;
        float yaw_rate_rad_s() const noexcept;
        float bias_dps() const noexcept;

    private:
        std::uint8_t axis_;
        float sign_;
        std::size_t required_samples_;
        std::size_t sample_count_ = 0;
        double bias_sum_dps_ = 0.0;
        float bias_dps_ = 0.0f;
        float yaw_rad_ = 0.0f;
        float yaw_rate_rad_s_ = 0.0f;
    };
} // namespace heading
