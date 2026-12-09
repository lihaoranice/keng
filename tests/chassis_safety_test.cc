#include "chassis_safety.hh"

#include <cassert>
#include <cstdint>
#include <cstdio>

namespace
{
    void test_command_timeout_and_wrap()
    {
        assert(!safety::command_timed_out(false, 1000, 0, 500));
        assert(!safety::command_timed_out(true, 500, 0, 500));
        assert(safety::command_timed_out(true, 501, 0, 500));

        constexpr std::uint32_t last = UINT32_MAX - 100U;
        constexpr std::uint32_t now = 400U;
        assert(safety::command_timed_out(true, now, last, 500));
    }

    void test_stall_requires_300_ms()
    {
        safety::StallDetector detector;
        const chassis::WheelRpm target{20.0f, 0.0f, 0.0f, 0.0f};
        const chassis::WheelRpm stopped{};

        assert(!detector.update(target, stopped, 200.0f));
        assert(!detector.update(target, stopped, 99.0f));
        assert(detector.update(target, stopped, 1.0f));
    }

    void test_motion_and_zero_target_clear_timer()
    {
        safety::StallDetector detector;
        const chassis::WheelRpm target{20.0f, 0.0f, 0.0f, 0.0f};
        const chassis::WheelRpm stopped{};
        const chassis::WheelRpm moving{2.0f, 0.0f, 0.0f, 0.0f};

        assert(!detector.update(target, stopped, 250.0f));
        assert(!detector.update(target, moving, 1.0f));
        assert(!detector.update(target, stopped, 100.0f));
    }
}

int main()
{
    test_command_timeout_and_wrap();
    test_stall_requires_300_ms();
    test_motion_and_zero_target_clear_timer();
    std::puts("chassis safety tests passed");
    return 0;
}
