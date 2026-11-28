#include "application.hh"

#include "hal/timer.hh"
#include "motor_a_speed_controller.hh"
#include "motor_b_speed_controller.hh"
#include "motor_c_speed_controller.hh"
#include "motor_d_speed_controller.hh"
#include "ssd1306_spi.hh"

#include <cstdint>

namespace
{
    using Oled = display::SSD1306Spi<
        hal::gpio::PD<11>,
        hal::gpio::PD<12>,
        hal::gpio::PD<13>,
        hal::gpio::PD<14>>;

    Oled oled;
    motor::MotorA motor_a;
    motor::MotorB motor_b;
    motor::MotorC motor_c;
    motor::MotorD motor_d;
    motor::MotorASpeedController speed_controller_a(motor_a);
    motor::MotorBSpeedController speed_controller_b(motor_b);
    motor::MotorCSpeedController speed_controller_c(motor_c);
    motor::MotorDSpeedController speed_controller_d(motor_d);
    std::uint32_t last_rpm_update = 0;
    bool marker_on                = true;

    void format_rpm(float rpm, char (&text)[7])
    {
        if (rpm != rpm) rpm = 0.0f;

        const bool negative = rpm < 0.0f;
        if (negative) rpm = -rpm;
        if (rpm > 99.994f) rpm = 99.994f;

        const auto hundredths =
            static_cast<std::uint32_t>(rpm * 100.0f + 0.5f);
        const auto whole    = hundredths / 100;
        const auto fraction = hundredths % 100;

        text[0] = negative ? '-' : ' ';
        text[1] = static_cast<char>('0' + whole / 10);
        text[2] = static_cast<char>('0' + whole % 10);
        text[3] = '.';
        text[4] = static_cast<char>('0' + fraction / 10);
        text[5] = static_cast<char>('0' + fraction % 10);
        text[6] = '\0';
    }

    void draw_rpm_line(std::int16_t y, const char *label, float rpm)
    {
        char text[7];
        format_rpm(rpm, text);

        oled.fill_rect(0, y, 128, 8, false);
        oled.draw_string(0, y, label, true);
        oled.draw_string(24, y, text, true);
    }

    void draw_rpm_values()
    {
        draw_rpm_line(16, "RPM", speed_controller_a.speed_rpm());
        draw_rpm_line(32, "TGT", speed_controller_a.target_rpm());
        oled.draw_pixel(120, 48, marker_on);
        oled.display();
    }
} // namespace

namespace application
{
    void init()
    {
        oled.init();

        const auto status_a = speed_controller_a.init();
        const auto status_b = speed_controller_b.init();
        const auto status_c = speed_controller_c.init();
        const auto status_d = speed_controller_d.init();
        const bool controls_ready =
            status_a == hal::Status::Ready &&
            status_b == hal::Status::Ready &&
            status_c == hal::Status::Ready &&
            status_d == hal::Status::Ready;

        if (!controls_ready) {
            stop_all_motors();
        } else {
            speed_controller_a.set_gains(0.10f, 0.10f, 0.0f);
            speed_controller_b.set_gains(0.10f, 0.10f, 0.0f);
            speed_controller_c.set_gains(0.10f, 0.10f, 0.0f);
            speed_controller_d.set_gains(0.10f, 0.10f, 0.0f);

            speed_controller_a.set_encoder_inverted(true);
            speed_controller_b.set_encoder_inverted(false);
            speed_controller_c.set_encoder_inverted(false);
            speed_controller_d.set_encoder_inverted(false);

            speed_controller_a.set_target_rpm(0.0f);
            speed_controller_b.set_target_rpm(0.0f);
            speed_controller_c.set_target_rpm(0.0f);
            speed_controller_d.set_target_rpm(0.0f);
        }

        oled.draw_string(0, 0, "MOTOR A RPM", true);
        oled.draw_string(
            0,
            48,
            controls_ready ? "ENC READY" : "ENC ERROR",
            true);
        draw_rpm_values();

        last_rpm_update = HAL_GetTick();
    }

    void loop()
    {
        speed_controller_a.update();
        speed_controller_b.update();
        speed_controller_c.update();
        speed_controller_d.update();

        const auto now = HAL_GetTick();
        if (now - last_rpm_update < 200) return;

        last_rpm_update = now;
        marker_on = !marker_on;
        draw_rpm_values();
    }

    void set_wheel_rpm(MotorId motor, float rpm)
    {
        switch (motor) {
        case MotorId::A:
            speed_controller_a.set_target_rpm(rpm);
            break;
        case MotorId::B:
            speed_controller_b.set_target_rpm(rpm);
            break;
        case MotorId::C:
            speed_controller_c.set_target_rpm(rpm);
            break;
        case MotorId::D:
            speed_controller_d.set_target_rpm(rpm);
            break;
        }
    }

    void stop_all_motors()
    {
        speed_controller_a.stop();
        speed_controller_b.stop();
        speed_controller_c.stop();
        speed_controller_d.stop();
    }
} // namespace application

extern "C"
{
    void application_init(void)
    {
        application::init();
    }

    void application_loop(void)
    {
        application::loop();
    }
} // extern "C"
