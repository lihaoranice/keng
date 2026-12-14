#pragma once

#include "mecanum_kinematics.hh"
#include "odometry.hh"

#include <cstddef>
#include <cstdint>

namespace serial
{
    inline constexpr std::size_t MaxLineLength = 192;

    enum class CommandKind : std::uint8_t {
        motion,
        stop,
        origin,
        motor_test,
    };

    struct Command {
        CommandKind kind = CommandKind::stop;
        bool sequence_present = false;
        std::uint16_t sequence = 0;
        std::int16_t vx_mm_s = 0;
        std::int16_t vy_mm_s = 0;
        std::int16_t wz_deci_deg_s = 0;
        std::int32_t x_mm = 0;
        std::int32_t y_mm = 0;
        std::int16_t yaw_deci_deg = 0;
        std::uint8_t motor_mask = 0;
        std::int16_t motor_rpm = 0;
    };

    enum class ErrorCode : std::uint8_t {
        none,
        kinematics_limit,
        imu_error,
        command_timeout,
        encoder_lost,
        calibration_required,
    };

    struct Status {
        std::uint16_t sequence = 0;
        odometry::Pose pose{};
        chassis::Velocity velocity{};
        chassis::WheelRpm wheel_rpm{};
        ErrorCode error = ErrorCode::none;
        std::uint32_t tick_ms = 0;
    };

    class LineReceiver
    {
    public:
        bool push(
            std::uint8_t byte,
            char *line,
            std::size_t capacity,
            std::size_t *length) noexcept;
        void reset() noexcept;

    private:
        std::size_t length_ = 0;
        bool discarding_ = false;
    };

    bool parse_command(const char *line, Command &command) noexcept;

    std::size_t format_status(
        const Status &status,
        char *output,
        std::size_t capacity) noexcept;

    const char *error_name(ErrorCode error) noexcept;
} // namespace serial
