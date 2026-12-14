#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ENCODER_COUNTS_PER_WHEEL_REV    1560.0f
#define ENCODER_SAMPLE_FREQUENCY_HZ     200.0f
#define ENCODER_SAMPLE_PERIOD_S         0.005f

typedef enum
{
    ENCODER_A = 0,
    ENCODER_B
} EncoderId_t;

typedef struct
{
    int16_t delta_count;      /*!< 最近一个采样周期的脉冲增量 */
    float speed_mps;          /*!< 当前速度，单位 m/s */
    int32_t total_count;      /*!< 从上电开始的累计脉冲数 */
    float perimeter_m;        /*!< 该轮子的周长，单位 m */
} EncoderState_t;

extern EncoderState_t EncoderA;
extern EncoderState_t EncoderB;

/**
 * @brief 初始化编码器（TIM4、TIM8），并设置默认轮径
 */
void Encoder_Init(void);

/**
 * @brief 读取指定编码器的脉冲增量，并清零硬件计数器
 * @param encoder 编码器ID
 * @return 脉冲增量值
 */
int16_t Encoder_ReadDelta(EncoderId_t encoder);

/**
 * @brief 更新两个编码器的速度，必须每 5ms 调用一次
 */
void Encoder_UpdateSpeed(void);

/**
 * @brief 设置指定轮子的直径（单位：m）
 * @param encoder 编码器ID
 * @param diameter_m 轮子直径，单位米
 */
void Encoder_SetWheelDiameter(EncoderId_t encoder, float diameter_m);

/**
 * @brief 同时设置两个轮子的直径（单位：m）
 * @param diameter_m 轮子直径，单位米
 */
void Encoder_SetBothWheelDiameter(float diameter_m);

/**
 * @brief 清空所有编码器状态
 */
void Encoder_ResetAll(void);

/**
 * @brief 获取指定编码器的当前线速度
 * @param encoder 编码器ID
 * @return 线速度，单位 m/s
 */
float Encoder_GetSpeed(EncoderId_t encoder);

/**
 * @brief 获取指定编码器的当前转速
 * @param encoder 编码器ID
 * @return 转速，单位 RPM
 */
float Encoder_GetRPM(EncoderId_t encoder);

/**
 * @brief 获取指定编码器的累计脉冲数
 * @param encoder 编码器ID
 * @return 累计脉冲数
 */
int32_t Encoder_GetTotalCount(EncoderId_t encoder);

/**
 * @brief 获取指定编码器的最近一次脉冲增量
 * @param encoder 编码器ID
 * @return 脉冲增量
 */
int16_t Encoder_GetDeltaCount(EncoderId_t encoder);

/**
 * @brief 获取指定轮子的累计行驶距离
 * @param encoder 编码器ID
 * @return 行驶距离，单位 m
 */
float Encoder_GetTotalDistance(EncoderId_t encoder);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ENCODER_H */
