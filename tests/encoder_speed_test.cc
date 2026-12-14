#include "encoder_speed.hh"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    bool near(float lhs, float rhs, float tolerance = 0.001f)
    {
        return std::fabs(lhs - rhs) <= tolerance;
    }

    void test_uses_per_wheel_counts_per_revolution()
    {
        assert(near(control::rpm_from_encoder_delta(3960.0f, 1000.0f, 3960.0f), 60.0f));
        assert(near(control::rpm_from_encoder_delta(1320.0f, 1000.0f, 1320.0f), 60.0f));
        assert(near(control::rpm_from_encoder_delta(1320.0f, 1000.0f, 3960.0f), 20.0f));
    }

    void test_handles_ten_millisecond_sample()
    {
        assert(near(control::rpm_from_encoder_delta(10.0f, 10.0f, 3960.0f), 15.1515f, 0.001f));
    }

    void test_rejects_invalid_inputs()
    {
        assert(near(control::rpm_from_encoder_delta(10.0f, 0.0f, 3960.0f), 0.0f));
        assert(near(control::rpm_from_encoder_delta(10.0f, 10.0f, 0.0f), 0.0f));
        assert(near(control::rpm_from_encoder_delta(NAN, 10.0f, 3960.0f), 0.0f));
    }
}

int main()
{
    test_uses_per_wheel_counts_per_revolution();
    test_handles_ten_millisecond_sample();
    test_rejects_invalid_inputs();
    std::puts("encoder speed tests passed");
    return 0;
}
