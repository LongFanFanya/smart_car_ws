#ifndef __BSP_PID_H
#define __BSP_PID_H

#include "main.h"


/*
 * ============================================================
 * PID参数
 * ============================================================
 */

/* 电机速度PID */
extern float Kp_motor;
extern float Ki_motor;
extern float Kd_motor;


/* 航向/舵机PID */
extern float Kp_servo;
extern float Ki_servo;
extern float Kd_servo;


/*
 * ============================================================
 * 电机速度PID
 * ============================================================
 */

void setSpeed_byPID(
    float *errorA,
    float current_PWM_A,
    float *errorB,
    float current_PWM_B
);

float return_current_PWMA(void);
float return_current_PWMB(void);


/*
 * ============================================================
 * 航向PID
 *
 * errorAlpha：
 *     航向误差，单位rad
 *
 * targetAlpha：
 *     阿克曼运动学给出的基础前轮转角，单位rad
 *
 * 最终：
 *     alpha_cmd = targetAlpha + PID修正量
 * ============================================================
 */

void setAlpha_byPID(
    float *errorAlpha,
    float targetAlpha
);


/*
 * 开始一段新动作时清空航向PID状态
 *
 * alpha_init：
 *     当前希望舵机处于的基础角度
 */
void PID_ResetAlpha(
    float alpha_init
);


/*
 * 返回当前实际发送给舵机的角度
 */
float return_current_Alpha(void);


#endif
