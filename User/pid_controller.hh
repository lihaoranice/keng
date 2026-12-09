#pragma once

#include <algorithm>

namespace control
{
    class PidController
    {
    public:
        struct Gains {
            float kp = 0.0f;
            float ki = 0.0f;
            float kd = 0.0f;
        };

        void configure(
            Gains gains,
            float output_limit = 0.5f,
            float integral_limit = 500.0f)
        {
            gains_.kp = std::max(0.0f, gains.kp);
            gains_.ki = std::max(0.0f, gains.ki);
            gains_.kd = std::max(0.0f, gains.kd);
            output_limit_ = std::max(0.0f, output_limit);
            integral_limit_ = std::max(0.0f, integral_limit);
            reset();
        }

        void set_target(float target)
        {
            const float sanitized_target = target == target ? target : 0.0f;
            if (sanitized_target == target_) return;

            target_ = sanitized_target;
            reset();
        }

        void reset()
        {
            integral_        = 0.0f;
            previous_error_  = 0.0f;
            output_          = 0.0f;
        }

        float update(float measurement, float dt_seconds)
        {
            if (dt_seconds <= 0.0f) return output_;
            if (measurement != measurement) return output_;

            const float error = target_ - measurement;
            integral_ += error * dt_seconds;
            integral_ = std::clamp(integral_, -integral_limit_, integral_limit_);

            const float derivative = (error - previous_error_) / dt_seconds;
            previous_error_       = error;

            const float unclamped = gains_.kp * error +
                                    gains_.ki * integral_ +
                                    gains_.kd * derivative;
            output_ = std::clamp(unclamped, -output_limit_, output_limit_);
            return output_;
        }

        float target() const
        { return target_; }

        float output() const
        { return output_; }

    private:
        Gains gains_             = {};
        float target_            = 0.0f;
        float integral_          = 0.0f;
        float previous_error_    = 0.0f;
        float output_            = 0.0f;
        float output_limit_      = 0.5f;
        float integral_limit_    = 500.0f;
    };
} // namespace control
