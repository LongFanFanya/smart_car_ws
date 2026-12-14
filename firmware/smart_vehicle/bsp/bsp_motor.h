#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 官方 TIM3 ARR = 7199。
 *
 * 为了兼容官方 Set_Pwm() 的写法：
 * Compare = 7200 表示整个周期保持高电平。
 */
#define MOTOR_PWM_PERIOD_COUNTS    7200
#define MOTOR_PWM_MAX              7199

typedef enum
{
    MOTOR_A = 0,
    MOTOR_B
} MotorId_t;

/**
 * @brief 启动 TIM3 四路 PWM，并将两个电机停止。
 */
void Motor_Init(void);

/**
 * @brief 设置单个电机 PWM。
 *
 * @param motor 电机编号。
 * @param pwm   范围 -7199~7199。
 *              正负号表示方向，绝对值表示驱动力。，正数表示向前走，负数表示向后走
 */
void Motor_SetPWM(MotorId_t motor, int16_t pwm);

/**
 * @brief 同时设置两个电机 PWM。
 */
void Motor_SetBothPWM(int16_t motor_a_pwm, int16_t motor_b_pwm);

/**
 * @brief 单个电机滑行停止。
 */
void Motor_Coast(MotorId_t motor);

/**
 * @brief 两个电机全部滑行停止。
 */
void Motor_StopAll(void);

//pwm回调函数
int16_t Motor_GetCurrentPWM_A(void);
int16_t Motor_GetCurrentPWM_B(void);

#ifdef __cplusplus
}
#endif

#endif
