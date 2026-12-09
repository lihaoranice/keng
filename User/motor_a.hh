#pragma once

#include "pwm_motor.hh"
#include "tim.h"

namespace motor
{
    using MotorA = PwmMotor<
        &htim4,
        hal::pwm::channel3, // PB8 = IN1
        hal::pwm::channel4>; // PB9 = IN2
} // namespace motor
