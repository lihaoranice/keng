#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_RX_LINE_CAPACITY 20u

/* PWM applied to the driver, 0..ARR. */
typedef void (*MotorSetPwmCallback)(uint16_t pwm);
/* Direction pin pair: +1 forward, -1 reverse, 0 coast/brake. */
typedef void (*MotorSetDirectionCallback)(int8_t direction);
/* Steering: -1 left, +1 right, 0 straight. May be NULL on a differential car. */
typedef void (*MotorSetSteerCallback)(int8_t steer);
typedef void (*MotorSendTextCallback)(const char *text);

typedef struct {
    bool running;
    uint16_t run_pwm;
    uint16_t active_pwm;
    int8_t direction;
    int8_t steer;
    uint32_t command_timeout_ms;
    uint32_t last_valid_command_ms;
    uint32_t last_feedback_ms;
    int32_t ticks;
    char rx_line[MOTOR_RX_LINE_CAPACITY];
    uint8_t rx_length;
    bool rx_overflow;
    MotorSetPwmCallback set_pwm;
    MotorSetDirectionCallback set_direction;
    MotorSetSteerCallback set_steer;
    MotorSendTextCallback send_text;
} MotorControl;

/* Power-on state is always STOP. speed_pwm must match the timer ARR (e.g. 250/999).
 *
 * Accepted lines (ASCII, '\n' terminated):
 *   STOP           stop
 *   RUN            forward at speed_pwm (fifth-task compatibility)
 *   FWD,<pwm>      forward,  pwm 1..1000
 *   BACK,<pwm>     reverse
 *   LEFT,<pwm>     pivot left
 *   RIGHT,<pwm>    pivot right
 * Only a complete, valid line refreshes the watchdog.
 */
void MotorControl_Init(MotorControl *motor,
                       uint16_t speed_pwm,
                       uint32_t command_timeout_ms,
                       MotorSetPwmCallback set_pwm,
                       MotorSetDirectionCallback set_direction,
                       MotorSetSteerCallback set_steer,
                       MotorSendTextCallback send_text);

/* Feed every received UART byte. */
void MotorControl_FeedByte(MotorControl *motor, uint8_t byte, uint32_t now_ms);

/* Call continuously in the main loop. Sends STATE/ODOM feedback every 100 ms. */
void MotorControl_Update(MotorControl *motor, int measured_rpm, uint32_t now_ms);

/* Report the cumulative signed encoder count (used for on-board arrival). */
void MotorControl_SetTicks(MotorControl *motor, int32_t ticks);

/* Immediate local emergency stop. */
void MotorControl_Stop(MotorControl *motor);

#ifdef __cplusplus
}
#endif

#endif
