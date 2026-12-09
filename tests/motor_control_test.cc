#include "pid_controller.hh"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    void test_reapplying_same_target_preserves_integral()
    {
        control::PidController pid;
        pid.configure({0.0f, 1.0f, 0.0f}, 100.0f, 100.0f);
        pid.set_target(10.0f);

        assert(std::fabs(pid.update(0.0f, 1.0f) - 10.0f) < 0.001f);

        pid.set_target(10.0f);
        assert(std::fabs(pid.update(0.0f, 1.0f) - 20.0f) < 0.001f);
    }

    void test_changing_target_resets_integral()
    {
        control::PidController pid;
        pid.configure({0.0f, 1.0f, 0.0f}, 100.0f, 100.0f);
        pid.set_target(10.0f);
        assert(std::fabs(pid.update(0.0f, 1.0f) - 10.0f) < 0.001f);

        pid.set_target(5.0f);
        assert(std::fabs(pid.update(0.0f, 1.0f) - 5.0f) < 0.001f);
    }
}

int main()
{
    test_reapplying_same_target_preserves_integral();
    test_changing_target_resets_integral();
    std::puts("motor control tests passed");
    return 0;
}
