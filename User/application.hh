#pragma once

#ifdef __cplusplus
#include "icm20948.hh"
#include "mecanum_kinematics.hh"
#include "odometry.hh"

#include <cstdint>

namespace application
{
    using BodyVelocity = chassis::Velocity;

    enum class MotorId : std::uint8_t {
        A,
        B,
        C,
        D
    };

    void init();
    void loop();
    void set_body_velocity(const BodyVelocity &velocity);
    void stop_chassis();
    void set_pose(
        std::int32_t x_mm,
        std::int32_t y_mm,
        std::int16_t yaw_deci_deg);
    odometry::Pose pose();
    BodyVelocity actual_body_velocity();
    void set_wheel_rpm(MotorId motor, float rpm);
    void stop_all_motors();
    void imu_interrupt();
    bool imu_ready();
    const imu::Sample &imu_sample();
    const imu::RawSample &imu_raw_sample();
} // namespace application

extern "C"
{
#endif

void application_init(void);
void application_loop(void);

#ifdef __cplusplus
} // extern "C"
#endif
