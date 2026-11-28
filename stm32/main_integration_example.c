/*
 * Integration example for a CubeMX STM32 HAL project (not a board-specific main.c).
 * CubeMX: enable one UART (115200 8N1), one PWM timer (ARR=999), two direction
 * GPIOs (IN1/IN2 or DIR+STEP) and, if available, one steering servo/GPIO.
 * Add motor_control.c to Core/Src and motor_control.h to Core/Inc first.
 */

#include "main.h"
#include "motor_control.h"
#include <string.h>

extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim1;

static MotorControl g_motor;
static uint8_t g_rx_byte;

static void Board_SetMotorPwm(uint16_t pwm)
{
    /* Change TIM1/CH1 to the timer/channel connected to the driver PWM input. */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm);
}

static void Board_SetMotorDirection(int8_t direction)
{
    /* IN1/IN2 pair. Adapt the pins to your board; both low means coast. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, (direction > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, (direction < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Board_SetSteer(int8_t steer)
{
    /* Optional: a steering servo or a differential mix. Leave unused if not fitted. */
    (void)steer;
}

static void Board_SendText(const char *text)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), 20u);
}

static int Board_ReadRpm(void)
{
    /* Replace with the fourth-task encoder/PID measurement; zero is valid without one. */
    return 0;
}

static int32_t Board_ReadTicks(void)
{
    /* Signed cumulative encoder count. TIMx->CNT is an easy start for one wheel;
     * keep the sign consistent with the driving direction so that reversing
     * decreases the value. */
    return 0;
}

void App_MotorInit(void)
{
    /* Call after MX_GPIO_Init(), MX_TIM1_Init() and MX_USART1_UART_Init(). */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    MotorControl_Init(&g_motor, 250u, 500u,
                      Board_SetMotorPwm, Board_SetMotorDirection,
                      Board_SetSteer, Board_SendText);
    HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1u);
}

void App_MotorLoop(void)
{
    /* Call continuously from while(1), without a long blocking delay. */
    MotorControl_SetTicks(&g_motor, Board_ReadTicks());
    MotorControl_Update(&g_motor, Board_ReadRpm(), HAL_GetTick());
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        MotorControl_FeedByte(&g_motor, g_rx_byte, HAL_GetTick());
        HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1u);
    }
}

/*
 * If a user button emergency stop is desired, call MotorControl_Stop(&g_motor)
 * in the button callback. The 500 ms command watchdog stops the car whenever
 * the Raspberry Pi stops sending motion lines.
 */
