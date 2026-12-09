#include "oled_format.hh"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{
    void test_formats_positive_rpm()
    {
        char text[7]{};
        display::format_rpm(12.34f, text);
        assert(std::strcmp(text, " 12.34") == 0);
    }

    void test_formats_negative_rpm()
    {
        char text[7]{};
        display::format_rpm(-12.34f, text);
        assert(std::strcmp(text, "-12.34") == 0);
    }

    void test_clamps_rpm_to_display_width()
    {
        char text[7]{};
        display::format_rpm(500.0f, text);
        assert(std::strcmp(text, " 99.99") == 0);

        display::format_rpm(-500.0f, text);
        assert(std::strcmp(text, "-99.99") == 0);
    }

    void test_formats_gyro_degrees_per_second()
    {
        char text[7]{};
        display::format_gyro(12.34f, text);
        assert(std::strcmp(text, "  12.3") == 0);

        display::format_gyro(-123.46f, text);
        assert(std::strcmp(text, "-123.5") == 0);
    }

    void test_clamps_gyro_to_display_width()
    {
        char text[7]{};
        display::format_gyro(5000.0f, text);
        assert(std::strcmp(text, " 999.9") == 0);

        display::format_gyro(-5000.0f, text);
        assert(std::strcmp(text, "-999.9") == 0);
    }

    void test_formats_non_finite_values_as_zero()
    {
        char rpm[7]{};
        const float nan = std::numeric_limits<float>::quiet_NaN();
        display::format_rpm(nan, rpm);
        assert(std::strcmp(rpm, " 00.00") == 0);

        char gyro[7]{};
        display::format_gyro(nan, gyro);
        assert(std::strcmp(gyro, "   0.0") == 0);
    }
}

int main()
{
    test_formats_positive_rpm();
    test_formats_negative_rpm();
    test_clamps_rpm_to_display_width();
    test_formats_gyro_degrees_per_second();
    test_clamps_gyro_to_display_width();
    test_formats_non_finite_values_as_zero();
    std::puts("oled format tests passed");
    return 0;
}
