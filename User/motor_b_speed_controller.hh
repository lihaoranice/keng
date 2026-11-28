#pragma once

#include "hal/encoder.hh"
#include "motor_b.hh"
#include "speed_controller.hh"
#include "tim.h"

namespace motor
{
    using MotorBSpeedController =
        SpeedController<MotorB, hal::Encoder<&htim3>>;
} // namespace motor
