#pragma once

#ifdef __cplusplus
#include <cstdint>

namespace application
{
    enum class MotorId : std::uint8_t {
        A,
        B,
        C,
        D
    };

    void init();
    void loop();
    void set_wheel_rpm(MotorId motor, float rpm);
    void stop_all_motors();
} // namespace application

extern "C"
{
#endif

void application_init(void);
void application_loop(void);

#ifdef __cplusplus
} // extern "C"
#endif
