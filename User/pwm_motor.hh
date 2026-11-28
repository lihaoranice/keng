#pragma once

#include "hal/pwm.hh"

#include <algorithm>
#include <cstdint>

namespace motor
{
    template<
        hal::TimHandler Timer,
        std::uint32_t In1Channel,
        std::uint32_t In2Channel,
        bool DirectionInverted = false
    >
    class PwmMotor
    {
    public:
        hal::Status init()
        {
            if (initialized_) return hal::Status::Error;

            stop();

            const auto in1_status =
                In1::template start<hal::Mode::Normal>();
            if (in1_status != hal::Status::Ready) return in1_status;

            const auto in2_status =
                In2::template start<hal::Mode::Normal>();
            if (in2_status != hal::Status::Ready) {
                In1::template stop<hal::Mode::Normal>();
                stop();
                return in2_status;
            }

            initialized_ = true;
            return hal::Status::Ready;
        }

        void set_throttle(float throttle)
        {
            if (throttle != throttle) throttle = 0.0f;
            throttle = std::clamp(throttle, -1.0f, 1.0f);

            if (throttle > 0.0f) {
                drive_in1(throttle);
            } else if (throttle < 0.0f) {
                drive_in2(-throttle);
            } else {
                stop();
            }
        }

        void stop()
        {
            In1::set_ratio(0.0f);
            In2::set_ratio(0.0f);
        }

        bool initialized() const
        {
            return initialized_;
        }

    private:
        using In1 = hal::PWM<Timer, In1Channel>;
        using In2 = hal::PWM<Timer, In2Channel>;

        static void drive_in1(float throttle)
        {
            if constexpr (DirectionInverted) {
                In1::set_ratio(0.0f);
                In2::set_ratio(throttle);
            } else {
                In1::set_ratio(throttle);
                In2::set_ratio(0.0f);
            }
        }

        static void drive_in2(float throttle)
        {
            if constexpr (DirectionInverted) {
                In1::set_ratio(throttle);
                In2::set_ratio(0.0f);
            } else {
                In1::set_ratio(0.0f);
                In2::set_ratio(throttle);
            }
        }

        bool initialized_ = false;
    };
} // namespace motor
