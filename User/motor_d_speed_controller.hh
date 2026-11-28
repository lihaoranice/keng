#pragma once

#include "hal/encoder.hh"
#include "motor_d.hh"
#include "speed_controller.hh"
#include "tim.h"

namespace motor
{
    using MotorDSpeedController =
        SpeedController<MotorD, hal::Encoder<&htim5>>;
} // namespace motor
