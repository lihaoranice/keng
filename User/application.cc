#include "application.hh"

#include "chassis_safety.hh"
#include "hal/timer.hh"
#include "heading_estimator.hh"
#include "icm20948_hal_transport.hh"
#include "imu_detection.hh"
#include "motor_a_speed_controller.hh"
#include "motor_b_speed_controller.hh"
#include "motor_c_speed_controller.hh"
#include "motor_d_speed_controller.hh"
#include "mpu6050.hh"
#include "oled_format.hh"
#include "robot_config.hh"
#include "serial_protocol.hh"
#include "ssd1306_spi.hh"
#include "uart_transport.hh"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace
{
    using Oled = display::SSD1306Spi<
        hal::gpio::PD<11>,
        hal::gpio::PD<12>,
        hal::gpio::PD<13>,
        hal::gpio::PD<14>>;

    constexpr float Pi = 3.14159265358979323846f;
    constexpr std::uint32_t ImuSamplePeriodMs = 20;
    constexpr std::uint32_t ControlPeriodMs = 10;
    constexpr std::uint32_t DisplayRefreshMs = 200;
    constexpr std::uint32_t StatusPeriodMs = 100;
    constexpr std::uint32_t CommandTimeoutMs = 500;
    constexpr std::uint32_t MotorTestTimeoutMs = 2000;

    Oled oled;
    imu::Icm20948HalTransport imu_transport;
    imu::Icm20948 icm20948(imu_transport);
    imu::Mpu6050 mpu6050(imu_transport);
    motor::MotorA motor_a;
    motor::MotorB motor_b;
    motor::MotorC motor_c;
    motor::MotorD motor_d;
    motor::MotorASpeedController speed_controller_a(motor_a);
    motor::MotorBSpeedController speed_controller_b(motor_b);
    motor::MotorCSpeedController speed_controller_c(motor_c);
    motor::MotorDSpeedController speed_controller_d(motor_d);
    heading::Estimator heading_estimator(
        robot::ImuYawAxis,
        robot::ImuYawSign,
        50);
    odometry::Estimator odometry_estimator(robot::Config);
    serial::LineReceiver line_receiver;
    // RX bytes arrive across multiple loop() calls, so the partial line must
    // outlive one pass through the main loop.
    char serial_line[serial::MaxLineLength + 1]{};
    std::size_t serial_line_length = 0;

    std::uint32_t last_display_update = 0;
    std::uint32_t last_status_update = 0;
    std::uint32_t last_imu_update = 0;
    std::uint32_t last_control_update = 0;
    std::uint32_t last_command_update = 0;
    std::uint16_t last_command_sequence = 0;
    bool gyro_ready = false;
    bool controls_ready = false;
    bool command_active = false;
    bool motor_test_active = false;
    bool command_timeout = false;
    bool encoder_fault = false;
    bool imu_fault = false;
    bool kinematics_limited = false;
    imu::DeviceType imu_device = imu::DeviceType::unknown;
    chassis::Velocity body_target{};
    chassis::WheelRpm active_wheel_target{};
    std::uint8_t motor_test_mask = 0;
    float motor_test_rpm = 0.0f;
    std::uint32_t last_motor_test_update = 0;
    safety::StallDetector stall_detector;

    const imu::Sample &active_imu_sample()
    {
        return imu_device == imu::DeviceType::mpu6050
                   ? mpu6050.sample()
                   : icm20948.sample();
    }

    const imu::RawSample &active_imu_raw_sample()
    {
        return imu_device == imu::DeviceType::mpu6050
                   ? mpu6050.raw_sample()
                   : icm20948.raw_sample();
    }

    imu::UpdateStatus update_active_imu()
    {
        return imu_device == imu::DeviceType::mpu6050
                   ? mpu6050.update()
                   : icm20948.update();
    }

    bool finite_velocity(const chassis::Velocity &velocity)
    {
        return std::isfinite(velocity.vx_mm_s) &&
               std::isfinite(velocity.vy_mm_s) &&
               std::isfinite(velocity.wz_rad_s);
    }

    bool motion_configuration_ready()
    {
        return controls_ready &&
               chassis::valid_config(robot::Config) &&
               (!robot::EnableEncoderStallProtection || !encoder_fault) &&
               (!robot::BlockMotionDuringImuCalibration ||
                !(gyro_ready && !heading_estimator.bias_ready()));
    }

    float wheel_rpm_limit(std::uint8_t motor)
    {
        switch (motor) {
        case 0: return robot::MaxWheelRpm.a_rpm;
        case 1: return robot::MaxWheelRpm.b_rpm;
        case 2: return robot::MaxWheelRpm.c_rpm;
        default: return robot::MaxWheelRpm.d_rpm;
        }
    }

    void stop_controllers()
    {
        speed_controller_a.stop();
        speed_controller_b.stop();
        speed_controller_c.stop();
        speed_controller_d.stop();
    }

    void halt_motion()
    {
        command_active = false;
        motor_test_active = false;
        motor_test_mask = 0;
        motor_test_rpm = 0.0f;
        body_target = {};
        active_wheel_target = {};
        stall_detector.reset();
        stop_controllers();
    }

    void set_controller_targets(const chassis::WheelRpm &wheels)
    {
        speed_controller_a.set_target_rpm(
            wheels.a_rpm * robot::MotorSign[0]);
        speed_controller_b.set_target_rpm(
            wheels.b_rpm * robot::MotorSign[1]);
        speed_controller_c.set_target_rpm(
            wheels.c_rpm * robot::MotorSign[2]);
        speed_controller_d.set_target_rpm(
            wheels.d_rpm * robot::MotorSign[3]);
    }

    chassis::WheelRpm measured_wheel_rpm()
    {
        return {
            speed_controller_a.speed_rpm() * robot::MotorSign[0],
            speed_controller_b.speed_rpm() * robot::MotorSign[1],
            speed_controller_c.speed_rpm() * robot::MotorSign[2],
            speed_controller_d.speed_rpm() * robot::MotorSign[3],
        };
    }

    void remember_command(std::uint16_t sequence)
    {
        last_command_sequence = sequence;
    }

    void handle_command(const serial::Command &command, std::uint32_t now)
    {
        if (command.kind == serial::CommandKind::motor_test) {
            command_timeout = false;
            halt_motion();
            if (!controls_ready ||
                (robot::EnableEncoderStallProtection && encoder_fault) ||
                command.motor_rpm == 0) {
                return;
            }

            motor_test_active = true;
            motor_test_mask = command.motor_mask;
            motor_test_rpm = static_cast<float>(command.motor_rpm);
            last_motor_test_update = now;
            return;
        }

        if (command.kind == serial::CommandKind::stop) {
            if (command.sequence_present) {
                remember_command(command.sequence);
            }
            command_timeout = false;
            halt_motion();
            return;
        }

        if (command.kind == serial::CommandKind::origin) {
            remember_command(command.sequence);
            command_timeout = false;
            halt_motion();
            odometry_estimator.set_pose({
                command.x_mm,
                command.y_mm,
                command.yaw_deci_deg,
            });
            heading_estimator.reset();
            return;
        }

        remember_command(command.sequence);
        last_command_update = now;
        command_timeout = false;

        if (motor_test_active) {
            halt_motion();
        }

        if (!motion_configuration_ready()) {
            halt_motion();
            return;
        }

        body_target = {
            static_cast<float>(command.vx_mm_s),
            static_cast<float>(command.vy_mm_s),
            static_cast<float>(command.wz_deci_deg_s) *
                0.1f * Pi / 180.0f,
        };
        if (command.vx_mm_s == 0 &&
            command.vy_mm_s == 0 &&
            command.wz_deci_deg_s == 0) {
            halt_motion();
            return;
        }
        command_active = true;
    }

    void process_serial_input(std::uint32_t now)
    {
        std::uint8_t byte = 0;

        while (uart_transport::read(byte)) {
            if (!line_receiver.push(
                    byte,
                    serial_line,
                    serial::MaxLineLength,
                    &serial_line_length)) {
                continue;
            }

            serial_line[serial_line_length] = '\0';
            serial::Command command{};
            if (serial::parse_command(serial_line, command)) {
                handle_command(command, now);
            }
        }
    }

    void update_imu(std::uint32_t now)
    {
        if (!gyro_ready || now - last_imu_update < ImuSamplePeriodMs) return;

        const std::uint32_t elapsed_ms = now - last_imu_update;
        last_imu_update = now;
        if (update_active_imu() != imu::UpdateStatus::Ready) {
            gyro_ready = false;
            imu_fault = true;
            return;
        }

        if (!heading_estimator.bias_ready()) {
            heading_estimator.add_bias_sample(active_imu_sample());
            if (heading_estimator.bias_ready()) {
                heading_estimator.reset();
            }
            return;
        }

        heading_estimator.update(
            active_imu_sample(),
            static_cast<float>(elapsed_ms) / 1000.0f);
    }

    void update_stall_detection(
        const chassis::WheelRpm &measured,
        float dt_ms)
    {
        if (!robot::EnableEncoderStallProtection) return;

        if (!encoder_fault &&
            stall_detector.update(
                active_wheel_target,
                measured,
                dt_ms)) {
            encoder_fault = true;
            command_timeout = false;
            halt_motion();
        }
    }

    void update_control(std::uint32_t now)
    {
        if (now - last_control_update < ControlPeriodMs) return;

        const std::uint32_t elapsed_ms = now - last_control_update;
        last_control_update = now;

        if (safety::command_timed_out(
                command_active,
                now,
                last_command_update,
                CommandTimeoutMs)) {
            command_timeout = true;
            halt_motion();
        }

        if (safety::command_timed_out(
                motor_test_active,
                now,
                last_motor_test_update,
                MotorTestTimeoutMs)) {
            command_timeout = true;
            halt_motion();
        }

        if (command_active && !motion_configuration_ready()) {
            halt_motion();
        }

        if (motor_test_active) {
            active_wheel_target = {
                (motor_test_mask & 0x01U) != 0
                    ? std::clamp(motor_test_rpm, -robot::MaxWheelRpm.a_rpm,
                                 robot::MaxWheelRpm.a_rpm)
                    : 0.0f,
                (motor_test_mask & 0x02U) != 0
                    ? std::clamp(motor_test_rpm, -robot::MaxWheelRpm.b_rpm,
                                 robot::MaxWheelRpm.b_rpm)
                    : 0.0f,
                (motor_test_mask & 0x04U) != 0
                    ? std::clamp(motor_test_rpm, -robot::MaxWheelRpm.c_rpm,
                                 robot::MaxWheelRpm.c_rpm)
                    : 0.0f,
                (motor_test_mask & 0x08U) != 0
                    ? std::clamp(motor_test_rpm, -robot::MaxWheelRpm.d_rpm,
                                 robot::MaxWheelRpm.d_rpm)
                    : 0.0f,
            };
            kinematics_limited = false;
            set_controller_targets(active_wheel_target);
        } else if (command_active) {
            bool saturated = false;
            active_wheel_target = chassis::inverse(
                body_target,
                robot::Config,
                &saturated);
            kinematics_limited = saturated;
            set_controller_targets(active_wheel_target);
        } else {
            kinematics_limited = false;
        }

        speed_controller_a.update();
        speed_controller_b.update();
        speed_controller_c.update();
        speed_controller_d.update();

        const auto measured = measured_wheel_rpm();
        odometry_estimator.update(
            chassis::forward(measured, robot::Config),
            heading_estimator.yaw_rate_rad_s(),
            gyro_ready && heading_estimator.bias_ready(),
            static_cast<float>(elapsed_ms) / 1000.0f);

        update_stall_detection(
            measured,
            static_cast<float>(elapsed_ms));
    }

    serial::ErrorCode active_error()
    {
        if (robot::EnableEncoderStallProtection && encoder_fault) {
            return serial::ErrorCode::encoder_lost;
        }
        if (command_timeout) return serial::ErrorCode::command_timeout;
        if (!motor_test_active &&
            (!chassis::valid_config(robot::Config) ||
             (robot::BlockMotionDuringImuCalibration &&
              gyro_ready && !heading_estimator.bias_ready()))) {
            return serial::ErrorCode::calibration_required;
        }
        if (imu_fault) return serial::ErrorCode::imu_error;
        if (kinematics_limited) return serial::ErrorCode::kinematics_limit;
        return serial::ErrorCode::none;
    }

    void publish_status(std::uint32_t now)
    {
        if (now - last_status_update < StatusPeriodMs) return;
        last_status_update = now;

        serial::Status status{};
        status.sequence = last_command_sequence;
        status.pose = odometry_estimator.pose();
        status.velocity = body_target;
        status.wheel_rpm = measured_wheel_rpm();
        status.error = active_error();
        status.tick_ms = now;

        char output[serial::MaxLineLength + 1]{};
        const std::size_t length = serial::format_status(
            status,
            output,
            sizeof(output));
        if (length > 0) {
            (void)uart_transport::transmit(output, length);
        }
    }

    void draw_motor_pair(
        std::int16_t y,
        char left_label,
        float left_rpm,
        char right_label,
        float right_rpm)
    {
        char left_text[7]{};
        char right_text[7]{};
        display::format_rpm(left_rpm, left_text);
        display::format_rpm(right_rpm, right_text);

        const char left_label_text[] = {left_label, '\0'};
        const char right_label_text[] = {right_label, '\0'};
        oled.draw_string(0, y, left_label_text, true);
        oled.draw_string(6, y, left_text, true);
        oled.draw_string(54, y, right_label_text, true);
        oled.draw_string(60, y, right_text, true);
    }

    void draw_gyro_line(
        std::int16_t y,
        const char *label,
        float degrees_per_second)
    {
        char text[7]{};
        display::format_gyro(degrees_per_second, text);
        oled.draw_string(0, y, label, true);
        oled.draw_string(12, y, text, true);
    }

    void draw_display()
    {
        const imu::Sample &imu_data = active_imu_sample();
        const chassis::WheelRpm measured = measured_wheel_rpm();

        oled.clear();
        oled.draw_string(0, 0, "MOTORS RPM", true);
        draw_motor_pair(
            8,
            'A',
            measured.a_rpm,
            'B',
            measured.b_rpm);
        draw_motor_pair(
            16,
            'C',
            measured.c_rpm,
            'D',
            measured.d_rpm);

        oled.draw_string(0, 24, "GYRO deg/s", true);
        draw_gyro_line(32, "X", imu_data.gyro_dps.x);
        draw_gyro_line(40, "Y", imu_data.gyro_dps.y);
        draw_gyro_line(48, "Z", imu_data.gyro_dps.z);

        oled.draw_string(0, 56, controls_ready ? "ENC OK" : "ENC ERR", true);
        oled.draw_string(54, 56, gyro_ready ? "IMU OK" : "IMU ERR", true);
        oled.display();
    }
} // namespace

namespace application
{
    void init()
    {
        oled.init();
        const imu::DeviceDetection detection = imu::detect_device(imu_transport);
        imu_device = detection.device;

        auto init_status = imu::InitStatus::CommunicationError;
        if (detection.communicated) {
            if (imu_device == imu::DeviceType::mpu6050) {
                init_status = mpu6050.init();
            } else if (imu_device == imu::DeviceType::icm20948) {
                init_status = icm20948.init();
            } else {
                init_status = imu::InitStatus::UnexpectedDevice;
            }
        }
        gyro_ready = init_status == imu::InitStatus::Ready;
        imu_fault = !gyro_ready;

        const auto status_a = speed_controller_a.init();
        const auto status_b = speed_controller_b.init();
        const auto status_c = speed_controller_c.init();
        const auto status_d = speed_controller_d.init();
        controls_ready =
            status_a == hal::Status::Ready &&
            status_b == hal::Status::Ready &&
            status_c == hal::Status::Ready &&
            status_d == hal::Status::Ready;

        if (!controls_ready) {
            stop_all_motors();
        } else {
            speed_controller_a.set_counts_per_output_revolution(
                robot::EncoderCountsPerOutputRevolution[0]);
            speed_controller_b.set_counts_per_output_revolution(
                robot::EncoderCountsPerOutputRevolution[1]);
            speed_controller_c.set_counts_per_output_revolution(
                robot::EncoderCountsPerOutputRevolution[2]);
            speed_controller_d.set_counts_per_output_revolution(
                robot::EncoderCountsPerOutputRevolution[3]);

            speed_controller_a.set_gains(
                robot::PidGains[0].kp,
                robot::PidGains[0].ki,
                robot::PidGains[0].kd);
            speed_controller_b.set_gains(
                robot::PidGains[1].kp,
                robot::PidGains[1].ki,
                robot::PidGains[1].kd);
            speed_controller_c.set_gains(
                robot::PidGains[2].kp,
                robot::PidGains[2].ki,
                robot::PidGains[2].kd);
            speed_controller_d.set_gains(
                robot::PidGains[3].kp,
                robot::PidGains[3].ki,
                robot::PidGains[3].kd);

            speed_controller_a.set_encoder_inverted(
                robot::EncoderSign[0] < 0.0f);
            speed_controller_b.set_encoder_inverted(
                robot::EncoderSign[1] < 0.0f);
            speed_controller_c.set_encoder_inverted(
                robot::EncoderSign[2] < 0.0f);
            speed_controller_d.set_encoder_inverted(
                robot::EncoderSign[3] < 0.0f);

            speed_controller_a.set_target_rpm(0.0f);
            speed_controller_b.set_target_rpm(0.0f);
            speed_controller_c.set_target_rpm(0.0f);
            speed_controller_d.set_target_rpm(0.0f);
        }

        command_active = false;
        body_target = {};
        active_wheel_target = {};
        stall_detector.reset();
        line_receiver.reset();
        serial_line_length = 0;
        serial_line[0] = '\0';

        const std::uint32_t now = HAL_GetTick();
        last_display_update = now;
        last_status_update = now;
        last_imu_update = now;
        last_control_update = now;
        last_command_update = now;

        uart_transport::init();
        draw_display();
    }

    void loop()
    {
        process_serial_input(HAL_GetTick());

        const std::uint32_t now = HAL_GetTick();
        update_imu(now);
        update_control(now);

        if (now - last_display_update >= DisplayRefreshMs) {
            last_display_update = now;
            draw_display();
        }

        publish_status(now);
    }

    void set_body_velocity(const BodyVelocity &velocity)
    {
        if (!finite_velocity(velocity) || !motion_configuration_ready()) {
            halt_motion();
            return;
        }

        if (motor_test_active) {
            halt_motion();
        }

        const float max_yaw_rad_s =
            static_cast<float>(robot::MaxYawDeciDegS) *
            0.1f * Pi / 180.0f;
        body_target = {
            std::clamp(
                velocity.vx_mm_s,
                -robot::MaxLinearMmS,
                robot::MaxLinearMmS),
            std::clamp(
                velocity.vy_mm_s,
                -robot::MaxLinearMmS,
                robot::MaxLinearMmS),
            std::clamp(
                velocity.wz_rad_s,
                -max_yaw_rad_s,
                max_yaw_rad_s),
        };
        last_command_update = HAL_GetTick();
        command_timeout = false;
        command_active = true;
    }

    void stop_chassis()
    {
        command_timeout = false;
        halt_motion();
    }

    void set_pose(
        std::int32_t x_mm,
        std::int32_t y_mm,
        std::int16_t yaw_deci_deg)
    {
        odometry_estimator.set_pose({x_mm, y_mm, yaw_deci_deg});
        heading_estimator.reset();
    }

    odometry::Pose pose()
    {
        return odometry_estimator.pose();
    }

    BodyVelocity actual_body_velocity()
    {
        return odometry_estimator.velocity();
    }

    void set_wheel_rpm(MotorId motor, float rpm)
    {
        command_active = false;
        body_target = {};
        active_wheel_target = {};
        stall_detector.reset();
        switch (motor) {
        case MotorId::A:
            speed_controller_a.set_target_rpm(
                rpm * robot::MotorSign[0]);
            break;
        case MotorId::B:
            speed_controller_b.set_target_rpm(
                rpm * robot::MotorSign[1]);
            break;
        case MotorId::C:
            speed_controller_c.set_target_rpm(
                rpm * robot::MotorSign[2]);
            break;
        case MotorId::D:
            speed_controller_d.set_target_rpm(
                rpm * robot::MotorSign[3]);
            break;
        }
    }

    void stop_all_motors()
    {
        halt_motion();
    }

    void imu_interrupt()
    {
        if (imu_device == imu::DeviceType::icm20948) {
            icm20948.notify_data_ready();
        }
    }

    bool imu_ready()
    {
        return gyro_ready;
    }

    const imu::Sample &imu_sample()
    {
        return active_imu_sample();
    }

    const imu::RawSample &imu_raw_sample()
    {
        return active_imu_raw_sample();
    }
} // namespace application

extern "C"
{
    int setspeed(uint8_t motor, float rpm)
    {
        if (motor > static_cast<uint8_t>(application::MotorId::D) ||
            !controls_ready ||
            (robot::EnableEncoderStallProtection && encoder_fault) ||
            !std::isfinite(rpm)) {
            return 0;
        }

        const float limit = wheel_rpm_limit(motor);
        const float target =
            std::clamp(rpm, -limit, limit);

        application::stop_all_motors();
        command_timeout = false;
        kinematics_limited = false;
        if (target == 0.0f) return 1;

        application::set_wheel_rpm(
            static_cast<application::MotorId>(motor),
            target);
        return 1;
    }

    void application_init(void)
    {
        application::init();
    }

    void application_loop(void)
    {
        application::loop();
    }
} // extern "C"
