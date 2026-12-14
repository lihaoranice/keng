#pragma once

#include "encoder_speed.hh"
#include "hal/encoder.hh"
#include "pid_controller.hh"

#include <cstdint>

namespace motor
{
    template<class MotorT, hal::encoder::EncoderConcept EncoderT>
    class SpeedController
    {
    public:
        static constexpr float DefaultCountsPerOutputRevolution = 3960.0f;
        static constexpr std::uint32_t SamplePeriodMs    = 10;

        explicit SpeedController(MotorT &motor)
            : motor_(motor)
        {
        }

        hal::Status init()
        {
            if (initialized_) return hal::Status::Error;

            auto status = motor_.init();
            if (status != hal::Status::Ready) return status;

            status = encoder_.init();
            if (status != hal::Status::Ready) {
                motor_.stop();
                return status;
            }

            status = encoder_.start();
            if (status != hal::Status::Ready) {
                motor_.stop();
                return status;
            }

            encoder_.set_position(0);
            counts_per_output_revolution_ =
                DefaultCountsPerOutputRevolution;
            target_rpm_ = 0.0f;
            speed_rpm_  = 0.0f;
            pid_.set_target(0.0f);
            motor_.stop();
            last_update_ms_ = HAL_GetTick();
            initialized_    = true;
            return hal::Status::Ready;
        }

        void set_counts_per_output_revolution(float counts) noexcept
        {
            if (!std::isfinite(counts) || counts <= 0.0f) return;
            counts_per_output_revolution_ = counts;
        }

        float counts_per_output_revolution() const noexcept
        {
            return counts_per_output_revolution_;
        }

        void set_gains(float kp, float ki, float kd)
        {
            const float rpm_per_count_per_second =
                counts_per_output_revolution_ / 60.0f;
            const float integral_limit_rpm =
                500.0f / rpm_per_count_per_second;
            pid_.configure({kp, ki, kd}, 1.0f, integral_limit_rpm);
        }

        void set_target_rpm(float target)
        {
            if (!initialized_) return;
            if (target != target) target = 0.0f;

            target_rpm_ = target;
            pid_.set_target(target_rpm_);

            if (target_rpm_ == 0.0f) {
                motor_.stop();
            }
        }

        void set_encoder_inverted(bool inverted)
        {
            encoder_inverted_ = inverted;
        }

        void update()
        {
            if (!initialized_) return;

            const std::uint32_t now = HAL_GetTick();
            const std::uint32_t elapsed_ms = now - last_update_ms_;
            if (elapsed_ms < SamplePeriodMs) return;

            encoder_.update();
            last_update_ms_ = now;

            float delta = static_cast<float>(encoder_.delta());
            if (encoder_inverted_) delta = -delta;

            speed_rpm_ = control::rpm_from_encoder_delta(
                delta,
                static_cast<float>(elapsed_ms),
                counts_per_output_revolution_);

            if (target_rpm_ == 0.0f) {
                motor_.stop();
                pid_.reset();
                return;
            }

            const float output = pid_.update(
                speed_rpm_,
                static_cast<float>(elapsed_ms) / 1000.0f);
            motor_.set_throttle(output);
        }

        void stop()
        {
            target_rpm_ = 0.0f;
            speed_rpm_  = 0.0f;
            pid_.set_target(0.0f);
            motor_.stop();
        }

        float speed_rpm() const
        {
            return speed_rpm_;
        }

        float target_rpm() const
        {
            return target_rpm_;
        }

        std::int32_t position() const
        {
            return encoder_.position();
        }

        bool initialized() const
        {
            return initialized_;
        }

    private:
        MotorT &motor_;
        EncoderT encoder_ {};
        control::PidController pid_;
        std::uint32_t last_update_ms_ = 0;
        float counts_per_output_revolution_ =
            DefaultCountsPerOutputRevolution;
        float speed_rpm_ = 0.0f;
        float target_rpm_ = 0.0f;
        bool initialized_ = false;
        bool encoder_inverted_ = false;
    };
} // namespace motor
