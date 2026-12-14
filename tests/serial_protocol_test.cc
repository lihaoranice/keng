#include "serial_protocol.hh"

#include <array>
#include <cassert>
#include <cstring>
#include <cstdio>

namespace
{
    void test_parses_motion_command()
    {
        serial::Command command{};
        assert(serial::parse_command(
            "CMD,1285,500,-200,-150",
            command));
        assert(command.kind == serial::CommandKind::motion);
        assert(command.sequence == 1285);
        assert(command.vx_mm_s == 500);
        assert(command.vy_mm_s == -200);
        assert(command.wz_deci_deg_s == -150);
    }

    void test_parses_stop_and_origin()
    {
        serial::Command command{};
        assert(serial::parse_command("STOP", command));
        assert(command.kind == serial::CommandKind::stop);
        assert(!command.sequence_present);

        assert(serial::parse_command("STOP,77", command));
        assert(command.kind == serial::CommandKind::stop);
        assert(command.sequence_present);
        assert(command.sequence == 77);

        assert(serial::parse_command(
            "ORIGIN,78,150,-300,905",
            command));
        assert(command.kind == serial::CommandKind::origin);
        assert(command.x_mm == 150);
        assert(command.y_mm == -300);
        assert(command.yaw_deci_deg == 905);
    }

    void test_parses_motor_test_command()
    {
        serial::Command command{};
        assert(serial::parse_command("MOTOR,A,10", command));
        assert(command.kind == serial::CommandKind::motor_test);
        assert(command.motor_mask == 0x01U);
        assert(command.motor_rpm == 10);

        assert(serial::parse_command("MOTOR,ALL,-100", command));
        assert(command.kind == serial::CommandKind::motor_test);
        assert(command.motor_mask == 0x0FU);
        assert(command.motor_rpm == -100);

        assert(serial::parse_command("MOTOR,C,0", command));
        assert(command.motor_mask == 0x04U);
        assert(command.motor_rpm == 0);
    }

    void test_rejects_bad_ranges_and_fields()
    {
        serial::Command command{};
        assert(!serial::parse_command("CMD,1,2001,0,0", command));
        assert(!serial::parse_command("CMD,1,1,2", command));
        assert(!serial::parse_command("CMD,-1,0,0,0", command));
        assert(!serial::parse_command("CMD,65536,0,0,0", command));
        assert(serial::parse_command("CMD,1,0,0,1800", command));
        assert(!serial::parse_command("CMD,1,0,0,1801", command));
        assert(!serial::parse_command("ORIGIN,1,0,0,-1801", command));
        assert(!serial::parse_command("RUN,1,0,0", command));
        assert(!serial::parse_command("CMD,1,0,0,0,extra", command));
        assert(!serial::parse_command("CMD,1,0,0, 0", command));
        assert(!serial::parse_command("MOTOR,E,10", command));
        assert(!serial::parse_command("MOTOR,a,10", command));
        assert(!serial::parse_command("MOTOR,A,101", command));
        assert(!serial::parse_command("MOTOR,A,-101", command));
        assert(!serial::parse_command("MOTOR,A", command));
    }

    void test_line_receiver_handles_crlf_and_oversize()
    {
        serial::LineReceiver receiver;
        std::array<char, serial::MaxLineLength + 1> line{};
        std::size_t length = 0;
        bool complete = false;

        for (const char *text = "CMD,1,0,0,0\r\n"; *text != '\0'; ++text) {
            complete = receiver.push(
                static_cast<std::uint8_t>(*text),
                line.data(),
                serial::MaxLineLength,
                &length);
        }
        assert(complete);
        line[length] = '\0';
        assert(std::strcmp(line.data(), "CMD,1,0,0,0") == 0);

        for (std::size_t i = 0; i <= serial::MaxLineLength; ++i) {
            assert(!receiver.push(
                'X',
                line.data(),
                serial::MaxLineLength,
                &length));
        }
        assert(!receiver.push(
            '\n',
            line.data(),
            serial::MaxLineLength,
            &length));

        for (const char *text = "STOP,2\n"; *text != '\0'; ++text) {
            complete = receiver.push(
                static_cast<std::uint8_t>(*text),
                line.data(),
                serial::MaxLineLength,
                &length);
        }
        assert(complete);
        line[length] = '\0';
        assert(std::strcmp(line.data(), "STOP,2") == 0);
    }

    void test_formats_status()
    {
        serial::Status status{};
        status.sequence = 1285;
        status.pose = {150, -200, 905};
        status.velocity = {
            300.0f,
            -40.0f,
            120.0f * 0.1f * 3.14159265358979323846f / 180.0f,
        };
        status.wheel_rpm = {34.0f, 35.0f, 36.0f, 37.0f};
        status.error = serial::ErrorCode::none;
        status.tick_ms = 12345;

        std::array<char, serial::MaxLineLength + 1> output{};
        const auto length = serial::format_status(
            status,
            output.data(),
            output.size());
        assert(length > 0);
        assert(std::strcmp(
            output.data(),
            "STA,1285,150,-200,905,303,VX:300,VY:-40,WZ:120,ERR:NONE,T:12345,"
            "RPM_A:34,RPM_B:35,RPM_C:36,RPM_D:37\r\n") == 0);
    }

    void test_status_format_rejects_small_buffer()
    {
        serial::Status status{};
        std::array<char, 8> output{};
        assert(serial::format_status(
            status,
            output.data(),
            output.size()) == 0);
    }
}

int main()
{
    test_parses_motion_command();
    test_parses_stop_and_origin();
    test_parses_motor_test_command();
    test_rejects_bad_ranges_and_fields();
    test_line_receiver_handles_crlf_and_oversize();
    test_formats_status();
    test_status_format_rejects_small_buffer();
    std::puts("serial protocol tests passed");
    return 0;
}
