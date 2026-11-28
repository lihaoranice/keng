#pragma once

#include "hal/encoder.hh"
#include "motor_a.hh"
#include "speed_controller.hh"
#include "tim.h"

namespace motor
{
    using MotorASpeedController =
        SpeedController<MotorA, hal::Encoder<&htim2>>;
} // namespace motor
