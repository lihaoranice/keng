#include "serial_protocol.hh"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string_view>

namespace serial
{
    namespace
    {
        constexpr std::size_t MaxCommandFields = 6;

        bool parse_unsigned(
            std::string_view text,
            std::uint32_t maximum,
            std::uint32_t &value) noexcept
        {
            if (text.empty()) return false;

            std::uint64_t result = 0;
            for (const char character : text) {
                if (character < '0' || character > '9') return false;
                result = result * 10U +
                         static_cast<std::uint64_t>(character - '0');
                if (result > maximum) return false;
            }

            value = static_cast<std::uint32_t>(result);
            return true;
        }

        bool parse_signed(
            std::string_view text,
            std::int64_t minimum,
            std::int64_t maximum,
            std::int64_t &value) noexcept
        {
            if (text.empty()) return false;

            bool negative = false;
            std::size_t index = 0;
            if (text[0] == '+' || text[0] == '-') {
                negative = text[0] == '-';
                index = 1;
            }
            if (index == text.size()) return false;

            std::uint64_t magnitude = 0;
            for (; index < text.size(); ++index) {
                const char character = text[index];
                if (character < '0' || character > '9') return false;
                magnitude = magnitude * 10U +
                            static_cast<std::uint64_t>(character - '0');
                if (magnitude > 2147483648ULL) return false;
            }

            const std::int64_t signed_value =
                negative
                    ? -static_cast<std::int64_t>(magnitude)
                    : static_cast<std::int64_t>(magnitude);
            if (signed_value < minimum || signed_value > maximum) {
                return false;
            }

            value = signed_value;
            return true;
        }

        bool split_fields(
            const char *line,
            std::string_view *fields,
            std::size_t capacity,
            std::size_t &count) noexcept
        {
            if (line == nullptr) return false;
            const std::size_t input_length = std::strlen(line);
            if (input_length == 0 || input_length > MaxLineLength) return false;

            const std::string_view input(line, input_length);
            count = 0;
            std::size_t begin = 0;
            for (std::size_t i = 0; i <= input.size(); ++i) {
                if (i != input.size() && input[i] != ',') continue;
                if (count == capacity) return false;
                fields[count++] = input.substr(begin, i - begin);
                if (fields[count - 1].empty()) return false;
                begin = i + 1;
            }
            return true;
        }

        std::int16_t rounded_i16(float value) noexcept
        {
            if (!std::isfinite(value)) return 0;
            const auto rounded = std::llround(value);
            if (rounded < INT16_MIN) return INT16_MIN;
            if (rounded > INT16_MAX) return INT16_MAX;
            return static_cast<std::int16_t>(rounded);
        }
    } // namespace

    bool LineReceiver::push(
        std::uint8_t byte,
        char *line,
        std::size_t capacity,
        std::size_t *length) noexcept
    {
        if (length != nullptr) *length = 0;
        if (line == nullptr || capacity == 0) return false;

        if (byte == '\r') return false;
        if (byte == '\n') {
            if (discarding_) {
                discarding_ = false;
                length_ = 0;
                return false;
            }
            if (length_ == 0) return false;
            if (length != nullptr) *length = length_;
            length_ = 0;
            return true;
        }

        if (discarding_) return false;
        if (length_ >= capacity) {
            discarding_ = true;
            length_ = 0;
            return false;
        }

        line[length_++] = static_cast<char>(byte);
        return false;
    }

    void LineReceiver::reset() noexcept
    {
        length_ = 0;
        discarding_ = false;
    }

    bool parse_command(const char *line, Command &command) noexcept
    {
        if (line != nullptr && std::strcmp(line, "STOP") == 0) {
            Command parsed{};
            parsed.kind = CommandKind::stop;
            parsed.sequence_present = false;
            command = parsed;
            return true;
        }

        std::string_view fields[MaxCommandFields]{};
        std::size_t field_count = 0;
        if (!split_fields(
                line,
                fields,
                MaxCommandFields,
                field_count)) {
            return false;
        }

        if (fields[0] == "MOTOR") {
            if (field_count != 3) return false;

            std::uint8_t mask = 0;
            if (fields[1] == "A") {
                mask = 0x01U;
            } else if (fields[1] == "B") {
                mask = 0x02U;
            } else if (fields[1] == "C") {
                mask = 0x04U;
            } else if (fields[1] == "D") {
                mask = 0x08U;
            } else if (fields[1] == "ALL") {
                mask = 0x0FU;
            } else {
                return false;
            }

            std::int64_t rpm = 0;
            if (!parse_signed(fields[2], -100, 100, rpm)) return false;

            Command parsed{};
            parsed.kind = CommandKind::motor_test;
            parsed.motor_mask = mask;
            parsed.motor_rpm = static_cast<std::int16_t>(rpm);
            command = parsed;
            return true;
        }

        std::uint32_t sequence = 0;
        if (!parse_unsigned(fields[1], UINT16_MAX, sequence)) return false;

        Command parsed{};
        parsed.sequence_present = true;
        parsed.sequence = static_cast<std::uint16_t>(sequence);

        if (fields[0] == "CMD") {
            if (field_count != 5) return false;

            std::int64_t vx = 0;
            std::int64_t vy = 0;
            std::int64_t wz = 0;
            if (!parse_signed(fields[2], -2000, 2000, vx) ||
                !parse_signed(fields[3], -2000, 2000, vy) ||
                !parse_signed(fields[4], -1800, 1800, wz)) {
                return false;
            }

            parsed.kind = CommandKind::motion;
            parsed.vx_mm_s = static_cast<std::int16_t>(vx);
            parsed.vy_mm_s = static_cast<std::int16_t>(vy);
            parsed.wz_deci_deg_s = static_cast<std::int16_t>(wz);
        } else if (fields[0] == "STOP") {
            if (field_count != 2) return false;
            parsed.kind = CommandKind::stop;
        } else if (fields[0] == "ORIGIN") {
            if (field_count != 5) return false;

            std::int64_t x = 0;
            std::int64_t y = 0;
            std::int64_t yaw = 0;
            if (!parse_signed(fields[2], INT32_MIN, INT32_MAX, x) ||
                !parse_signed(fields[3], INT32_MIN, INT32_MAX, y) ||
                !parse_signed(fields[4], -1800, 1800, yaw)) {
                return false;
            }

            parsed.kind = CommandKind::origin;
            parsed.x_mm = static_cast<std::int32_t>(x);
            parsed.y_mm = static_cast<std::int32_t>(y);
            parsed.yaw_deci_deg = static_cast<std::int16_t>(yaw);
        } else {
            return false;
        }

        command = parsed;
        return true;
    }

    std::size_t format_status(
        const Status &status,
        char *output,
        std::size_t capacity) noexcept
    {
        if (output == nullptr || capacity == 0) return 0;

        const auto vx = rounded_i16(status.velocity.vx_mm_s);
        const auto vy = rounded_i16(status.velocity.vy_mm_s);
        const auto wz = rounded_i16(
            status.velocity.wz_rad_s * 1800.0f / 3.14159265358979323846f);
        const auto speed = rounded_i16(std::hypot(
            status.velocity.vx_mm_s,
            status.velocity.vy_mm_s));
        const auto a = rounded_i16(status.wheel_rpm.a_rpm);
        const auto b = rounded_i16(status.wheel_rpm.b_rpm);
        const auto c = rounded_i16(status.wheel_rpm.c_rpm);
        const auto d = rounded_i16(status.wheel_rpm.d_rpm);

        const int written = std::snprintf(
            output,
            capacity,
            "STA,%u,%ld,%ld,%d,%d,VX:%d,VY:%d,WZ:%d,"
            "ERR:%s,T:%lu,RPM_A:%d,RPM_B:%d,RPM_C:%d,RPM_D:%d\r\n",
            static_cast<unsigned>(status.sequence),
            static_cast<long>(status.pose.x_mm),
            static_cast<long>(status.pose.y_mm),
            static_cast<int>(status.pose.yaw_deci_deg),
            static_cast<int>(speed),
            static_cast<int>(vx),
            static_cast<int>(vy),
            static_cast<int>(wz),
            error_name(status.error),
            static_cast<unsigned long>(status.tick_ms),
            static_cast<int>(a),
            static_cast<int>(b),
            static_cast<int>(c),
            static_cast<int>(d));

        if (written < 0 ||
            static_cast<std::size_t>(written) >= capacity ||
            static_cast<std::size_t>(written) > MaxLineLength) {
            return 0;
        }
        return static_cast<std::size_t>(written);
    }

    const char *error_name(ErrorCode error) noexcept
    {
        switch (error) {
        case ErrorCode::none:
            return "NONE";
        case ErrorCode::kinematics_limit:
            return "KINEMATICS_LIMIT";
        case ErrorCode::imu_error:
            return "IMU_ERROR";
        case ErrorCode::command_timeout:
            return "CMD_TIMEOUT";
        case ErrorCode::encoder_lost:
            return "ENCODER_LOST";
        case ErrorCode::calibration_required:
            return "CALIBRATION_REQUIRED";
        }
        return "NONE";
    }
} // namespace serial
