#ifndef __BSP_SERVO_H
#define __BSP_SERVO_H

#include "main.h"
#include <stdint.h>


/*
 * ============================================================
 * 舵机硬件配置
 * ============================================================
 *
 * PA8 -> TIM1_CH1
 *
 * TIM1:
 * Prescaler = 71
 * Period    = 9999
 *
 * TIM1时钟 = 72MHz
 *
 * 72MHz / (71 + 1) = 1MHz
 *
 * 因此：
 *
 * 1个计数 = 1us
 *
 * CCR1 = 1500
 * 对应PWM高电平宽度1500us
 *
 * ============================================================
 */


/*
 * 舵机PWM范围
 *
 * 官方源码：
 * 中值 1500
 * 限幅 800~2200
 */
#define SERVO_PWM_MIN          800U
#define SERVO_PWM_CENTER      1500U
#define SERVO_PWM_MAX         2200U


/*
 * 官方右前轮转角限制
 *
 * 单位：rad
 */
#define SERVO_ANGLE_MIN       (-0.49f)
#define SERVO_ANGLE_MAX       ( 0.32f)


/*
 * 官方源码舵机比例系数
 *
 * 舵盘角度变化 -> PWM变化
 */
#define SERVO_RATIO            640.62f


/*
 * 舵机机械中位修正
 *
 * 默认先设为0
 *
 * 如果以后实测发现：
 *
 * 1500us并不能让前轮完全走直线，
 *
 * 可以直接修改这里，例如：
 *
 * #define SERVO_TRIM_US       (-8.0f)
 *
 * 表示整体PWM向下偏8us。
 */
#define SERVO_TRIM_US          0.0f


/*
 * ============================================================
 * 本项目统一的右前轮角度定义
 * ============================================================
 *
 * angle < 0：
 * 左转
 *
 * angle > 0：
 * 右转
 *
 * angle = 0：
 * 直行
 *
 * 单位：rad
 *
 * 注意：
 * 这里使用的是你当前项目自己的符号定义，
 * 不再使用官方文档中的转角正负定义。
 * ============================================================
 */


/**
 * @brief  舵机初始化
 *
 * 启动TIM1_CH1 PWM，并让舵机回到中位。
 */
void Servo_Init(void);


/**
 * @brief  直接设置舵机PWM脉宽
 *
 * @param pulse_us PWM高电平脉宽，单位us
 *
 * 输入会自动限制在：
 *
 * 800 ~ 2200 us
 */
void Servo_SetPulse(uint16_t pulse_us);


/**
 * @brief  舵机回中
 */
void Servo_Center(void);


/**
 * @brief  根据右前轮目标偏角控制舵机
 *
 * @param angleR_rad
 *
 * 右前轮目标偏角，单位rad
 *
 * 本项目定义：
 *
 * angleR_rad < 0 -> 左转
 * angleR_rad > 0 -> 右转
 * angleR_rad = 0 -> 直行
 */
void Servo_SetFrontWheelAngle(float angleR_rad);


/**
 * @brief  获取当前舵机PWM
 *
 * @return 当前PWM脉宽，单位us
 */
uint16_t Servo_GetPulse(void);


/**
 * @brief  获取当前右前轮目标偏角
 *
 * @return 当前目标偏角，单位rad
 */
float Servo_GetFrontWheelAngle(void);


#endif
