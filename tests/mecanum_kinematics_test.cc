#include "mecanum_kinematics.hh"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    constexpr chassis::Config config{
        30.0f, 80.0f, 70.0f, {100.0f, 100.0f, 100.0f, 100.0f}
    };

    bool near(float lhs, float rhs, float tolerance = 0.01f)
    {
        return std::fabs(lhs - rhs) <= tolerance;
    }

    void test_inverse_forward_round_trip()
    {
        const chassis::Velocity input{120.0f, -40.0f, 0.35f};
        bool saturated = true;
        const auto wheels = chassis::inverse(input, config, &saturated);
        assert(!saturated);

        const auto output = chassis::forward(wheels, config);
        assert(near(output.vx_mm_s, input.vx_mm_s));
        assert(near(output.vy_mm_s, input.vy_mm_s));
        assert(near(output.wz_rad_s, input.wz_rad_s));
    }

    void test_forward_has_equal_positive_wheels()
    {
        const auto wheels =
            chassis::inverse({300.0f, 0.0f, 0.0f}, config);
        assert(wheels.a_rpm > 0.0f);
        assert(near(wheels.a_rpm, wheels.b_rpm));
        assert(near(wheels.a_rpm, wheels.c_rpm));
        assert(near(wheels.a_rpm, wheels.d_rpm));
    }

    void test_left_strafe_wheel_signs()
    {
        const auto wheels =
            chassis::inverse({0.0f, 300.0f, 0.0f}, config);
        assert(wheels.a_rpm < 0.0f);
        assert(wheels.b_rpm > 0.0f);
        assert(wheels.c_rpm < 0.0f);
        assert(wheels.d_rpm > 0.0f);
    }

    void test_counter_clockwise_wheel_signs()
    {
        const auto wheels =
            chassis::inverse({0.0f, 0.0f, 1.0f}, config);
        assert(wheels.a_rpm < 0.0f);
        assert(wheels.b_rpm > 0.0f);
        assert(wheels.c_rpm > 0.0f);
        assert(wheels.d_rpm < 0.0f);
    }

    void test_saturation_preserves_ratios()
    {
        bool saturated = false;
        const auto wheels = chassis::inverse(
            {2000.0f, 1000.0f, 3.0f},
            config,
            &saturated);
        assert(saturated);

        assert(std::fabs(wheels.a_rpm) <= 100.001f);
        assert(std::fabs(wheels.b_rpm) <= 100.001f);
        assert(std::fabs(wheels.c_rpm) <= 100.001f);
        assert(std::fabs(wheels.d_rpm) <= 100.001f);
        const float maximum = std::fmax(
            std::fmax(std::fabs(wheels.a_rpm), std::fabs(wheels.b_rpm)),
            std::fmax(std::fabs(wheels.c_rpm), std::fabs(wheels.d_rpm)));
        assert(near(maximum, 100.0f, 0.001f));
    }

    void test_saturation_uses_per_wheel_limits()
    {
        chassis::Config limited = config;
        limited.wheel_limits = {25.0f, 50.0f, 75.0f, 100.0f};

        bool saturated = false;
        const auto wheels = chassis::inverse(
            {0.0f, 0.0f, 1.0f},
            limited,
            &saturated);
        assert(saturated);
        assert(near(std::fabs(wheels.a_rpm), 25.0f, 0.001f));
        assert(near(std::fabs(wheels.b_rpm), 25.0f, 0.001f));
        assert(near(std::fabs(wheels.c_rpm), 25.0f, 0.001f));
        assert(near(std::fabs(wheels.d_rpm), 25.0f, 0.001f));
    }

    void test_rejects_invalid_config()
    {
        chassis::Config invalid = config;
        invalid.wheel_radius_mm = 0.0f;
        assert(!chassis::valid_config(invalid));

        bool saturated = false;
        const auto wheels =
            chassis::inverse({100.0f, 0.0f, 0.0f}, invalid, &saturated);
        assert(near(wheels.a_rpm, 0.0f));
        assert(near(wheels.b_rpm, 0.0f));
        assert(near(wheels.c_rpm, 0.0f));
        assert(near(wheels.d_rpm, 0.0f));
    }
} // namespace

int main()
{
    test_inverse_forward_round_trip();
    test_forward_has_equal_positive_wheels();
    test_left_strafe_wheel_signs();
    test_counter_clockwise_wheel_signs();
    test_saturation_preserves_ratios();
    test_saturation_uses_per_wheel_limits();
    test_rejects_invalid_config();
    std::puts("mecanum kinematics tests passed");
    return 0;
}
