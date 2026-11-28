#include "motor_control.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MOTOR_FEEDBACK_PERIOD_MS 100u
#define MOTOR_MIN_PWM 1u
#define MOTOR_MAX_PWM 1000u

static void MotorControl_ApplyOutput(MotorControl *motor)
{
    if (motor->set_pwm != 0) {
        motor->set_pwm(motor->running ? motor->active_pwm : 0u);
    }
    if (motor->set_direction != 0) {
        motor->set_direction(motor->running ? motor->direction : (int8_t)0);
    }
    if (motor->set_steer != 0) {
        motor->set_steer(motor->running ? motor->steer : (int8_t)0);
    }
}

void MotorControl_Stop(MotorControl *motor)
{
    motor->running = false;
    motor->active_pwm = 0u;
    motor->direction = 0;
    motor->steer = 0;
    MotorControl_ApplyOutput(motor);
}

void MotorControl_Init(MotorControl *motor,
                       uint16_t speed_pwm,
                       uint32_t command_timeout_ms,
                       MotorSetPwmCallback set_pwm,
                       MotorSetDirectionCallback set_direction,
                       MotorSetSteerCallback set_steer,
                       MotorSendTextCallback send_text)
{
    memset(motor, 0, sizeof(*motor));
    motor->run_pwm = (speed_pwm == 0u) ? 250u : speed_pwm;
    motor->command_timeout_ms = (command_timeout_ms == 0u) ? 500u : command_timeout_ms;
    motor->set_pwm = set_pwm;
    motor->set_direction = set_direction;
    motor->set_steer = set_steer;
    motor->send_text = send_text;
    MotorControl_Stop(motor);
}

void MotorControl_SetTicks(MotorControl *motor, int32_t ticks)
{
    motor->ticks = ticks;
}

static void MotorControl_Drive(MotorControl *motor, int8_t direction, int8_t steer,
                               uint16_t pwm, uint32_t now_ms)
{
    motor->running = true;
    motor->active_pwm = pwm;
    motor->direction = direction;
    motor->steer = steer;
    motor->last_valid_command_ms = now_ms;
    MotorControl_ApplyOutput(motor);
}

/* "FWD,250" -> name "FWD", pwm 250. Returns false when the line is malformed. */
static bool MotorControl_SplitSpeed(const char *line, char *name, size_t name_size,
                                    uint16_t *pwm)
{
    const char *comma = strchr(line, ',');
    size_t length;
    long value;
    char *end = 0;

    if (comma == 0) {
        return false;
    }
    length = (size_t)(comma - line);
    if (length == 0u || length >= name_size) {
        return false;
    }
    memcpy(name, line, length);
    name[length] = '\0';

    value = strtol(comma + 1, &end, 10);
    if (end == comma + 1 || *end != '\0') {
        return false;
    }
    if (value < (long)MOTOR_MIN_PWM || value > (long)MOTOR_MAX_PWM) {
        return false;
    }
    *pwm = (uint16_t)value;
    return true;
}

static void MotorControl_ProcessLine(MotorControl *motor, uint32_t now_ms)
{
    char name[8];
    uint16_t pwm = 0u;
    bool is_pwm_command;

    if (motor->rx_overflow) {
        return;
    }

    if (strcmp(motor->rx_line, "STOP") == 0) {
        motor->last_valid_command_ms = now_ms;
        MotorControl_Stop(motor);
        return;
    }

    if (strcmp(motor->rx_line, "RUN") == 0) {
        MotorControl_Drive(motor, 1, 0, motor->run_pwm, now_ms);
        return;
    }

    is_pwm_command = MotorControl_SplitSpeed(motor->rx_line, name, sizeof(name), &pwm);
    if (!is_pwm_command) {
        return;
    }

    if (strcmp(name, "FWD") == 0) {
        MotorControl_Drive(motor, 1, 0, pwm, now_ms);
    } else if (strcmp(name, "BACK") == 0) {
        MotorControl_Drive(motor, -1, 0, pwm, now_ms);
    } else if (strcmp(name, "LEFT") == 0) {
        MotorControl_Drive(motor, 1, -1, pwm, now_ms);
    } else if (strcmp(name, "RIGHT") == 0) {
        MotorControl_Drive(motor, 1, 1, pwm, now_ms);
    }
}

void MotorControl_FeedByte(MotorControl *motor, uint8_t byte, uint32_t now_ms)
{
    if (byte == (uint8_t)'\r') {
        return;
    }

    if (byte == (uint8_t)'\n') {
        motor->rx_line[motor->rx_length] = '\0';
        MotorControl_ProcessLine(motor, now_ms);
        motor->rx_length = 0u;
        motor->rx_overflow = false;
        motor->rx_line[0] = '\0';
        return;
    }

    if (motor->rx_overflow) {
        return;
    }
    if (motor->rx_length >= (MOTOR_RX_LINE_CAPACITY - 1u)) {
        motor->rx_length = 0u;
        motor->rx_overflow = true;
        return;
    }

    motor->rx_line[motor->rx_length] = (char)byte;
    motor->rx_length++;
}

void MotorControl_Update(MotorControl *motor, int measured_rpm, uint32_t now_ms)
{
    char feedback[40];

    if (motor->running &&
        ((uint32_t)(now_ms - motor->last_valid_command_ms) > motor->command_timeout_ms)) {
        MotorControl_Stop(motor);
    }

    MotorControl_ApplyOutput(motor);
    if ((uint32_t)(now_ms - motor->last_feedback_ms) >= MOTOR_FEEDBACK_PERIOD_MS) {
        motor->last_feedback_ms = now_ms;
        if (motor->send_text != 0) {
            snprintf(feedback, sizeof(feedback), "STATE,%s,%d\r\n",
                     motor->running ? "RUN" : "STOP", measured_rpm);
            motor->send_text(feedback);
            snprintf(feedback, sizeof(feedback), "ODOM,%ld,%d\r\n",
                     (long)motor->ticks, measured_rpm);
            motor->send_text(feedback);
        }
    }
}
