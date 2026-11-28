#pragma once

#include "pwm_motor.hh"
#include "tim.h"

namespace motor
{
    using MotorA = PwmMotor<
        &htim4,
        hal::pwm::channel4,
        hal::pwm::channel3>;
} // namespace motor
