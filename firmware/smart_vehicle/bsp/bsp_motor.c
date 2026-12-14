#include "bsp_motor.h"
#include "tim.h"

static int16_t Motor_LimitPWM(int32_t pwm)
{
    if (pwm > MOTOR_PWM_MAX)
    {
        return MOTOR_PWM_MAX;
    }

    if (pwm < -MOTOR_PWM_MAX)
    {
        return -MOTOR_PWM_MAX;
    }

    return (int16_t)pwm;
}

static int16_t current_pwm_a = 0;
static int16_t current_pwm_b = 0;

/**
 * @brief 设置一路 AT8236。
 *
 * 官方程序采用慢衰减：
 *
 * 正方向：
 * IN1 = PWM
 * IN2 = 1
 *
 * 反方向：
 * IN1 = 1
 * IN2 = PWM
 *
 * 因为 TIM3 使用 PWM Mode 1：
 * CCR 越小，高电平持续时间越短。
 *
 * 官方采用：
 * CCR = 7200 - |pwm|
 *
 * 所以 pwm 越大，PWM 端低电平时间越长，
 * 电机两端有效压差越大。
 */
static void Motor_SetChannelPair(
    uint32_t channel_in1,
    uint32_t channel_in2,
    int16_t pwm
)
{
    uint16_t compare_pwm;

    pwm = Motor_LimitPWM(pwm);

    if (pwm == 0)
    {
        /*
         * IN1 = 1，IN2 = 1。
         *
         * 根据 AT8236 真值表，这是刹车状态，
         * 也与官方 Set_Pwm(0, 0) 的输出一致。
         */
        __HAL_TIM_SET_COMPARE(
            &htim3,
            channel_in1,
            MOTOR_PWM_PERIOD_COUNTS
        );

        __HAL_TIM_SET_COMPARE(
            &htim3,
            channel_in2,
            MOTOR_PWM_PERIOD_COUNTS
        );

        return;
    }

    compare_pwm =
        (uint16_t)(
            MOTOR_PWM_PERIOD_COUNTS -
            ((pwm > 0) ? pwm : -pwm)
        );

    if (pwm > 0)
    {
        /*
         * 与官方逻辑保持一致：
         *
         * IN2 = 1
         * IN1 = PWM
         */
        __HAL_TIM_SET_COMPARE(
            &htim3,
            channel_in1,
            compare_pwm
        );

        __HAL_TIM_SET_COMPARE(
            &htim3,
            channel_in2,
            MOTOR_PWM_PERIOD_COUNTS
        );
    }
    else
    {
        /*
         * IN1 = 1
         * IN2 = PWM
         */
        __HAL_TIM_SET_COMPARE(
            &htim3,
            channel_in1,
            MOTOR_PWM_PERIOD_COUNTS
        );

        __HAL_TIM_SET_COMPARE(
            &htim3,
            channel_in2,
            compare_pwm
        );
    }
}

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_1
    );

    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_2
    );

    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_3
    );

    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_4
    );

    Motor_StopAll();
}

void Motor_SetPWM(MotorId_t motor, int16_t pwm)
{
    switch (motor)
    {
        case MOTOR_A:
        {
            /*
             * PA6 -> TIM3_CH1 -> A路 IN1
             * PA7 -> TIM3_CH2 -> A路 IN2
             */
            Motor_SetChannelPair(
                TIM_CHANNEL_1,
                TIM_CHANNEL_2,
                -pwm
            );

            break;
        }

        case MOTOR_B:
        {
            /*
             * PB0 -> TIM3_CH3 -> B路 IN1
             * PB1 -> TIM3_CH4 -> B路 IN2
             */
            Motor_SetChannelPair(
                TIM_CHANNEL_3,
                TIM_CHANNEL_4,
                pwm
            );

            break;
        }

        default:
        {
            break;
        }
    }
}

void Motor_SetBothPWM(
    int16_t motor_a_pwm,
    int16_t motor_b_pwm
)
{
	current_pwm_a = motor_a_pwm;
    current_pwm_b = motor_b_pwm;

    Motor_SetPWM(
        MOTOR_A,
        motor_a_pwm
    );

    Motor_SetPWM(
        MOTOR_B,
        motor_b_pwm
    );
}

void Motor_Coast(MotorId_t motor)
{
    /*
     * AT8236：
     * IN1 = 0
     * IN2 = 0
     * 为滑行/休眠。
     */
    switch (motor)
    {
        case MOTOR_A:
        {
            __HAL_TIM_SET_COMPARE(
                &htim3,
                TIM_CHANNEL_1,
                0
            );

            __HAL_TIM_SET_COMPARE(
                &htim3,
                TIM_CHANNEL_2,
                0
            );

            break;
        }

        case MOTOR_B:
        {
            __HAL_TIM_SET_COMPARE(
                &htim3,
                TIM_CHANNEL_3,
                0
            );

            __HAL_TIM_SET_COMPARE(
                &htim3,
                TIM_CHANNEL_4,
                0
            );

            break;
        }

        default:
        {
            break;
        }
    }
}

void Motor_StopAll(void)
{
    /*
     * 这里延续官方 Set_Pwm(0,0) 的行为：
     * IN1 = IN2 = 1，即电气刹车。
     */
    Motor_SetBothPWM(0, 0);
}
int16_t Motor_GetCurrentPWM_A(void) { return current_pwm_a; }
int16_t Motor_GetCurrentPWM_B(void) { return current_pwm_b; }
