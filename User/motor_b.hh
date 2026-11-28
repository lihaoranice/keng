#pragma once

#include "pwm_motor.hh"
#include "tim.h"

namespace motor
{
    using MotorB = PwmMotor<
        &htim9,
        hal::pwm::channel1,
        hal::pwm::channel2>;
} // namespace motor
