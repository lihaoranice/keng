#pragma once

#include "pwm_motor.hh"
#include "tim.h"

namespace motor
{
    using MotorC = PwmMotor<
        &htim1,
        hal::pwm::channel2,
        hal::pwm::channel1>;
} // namespace motor
