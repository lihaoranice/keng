#pragma once

#include "motor_c.hh"
#include "soft_encoder_c.hh"
#include "speed_controller.hh"

namespace motor
{
    using MotorCSpeedController =
        SpeedController<MotorC, SoftEncoderC>;
} // namespace motor
