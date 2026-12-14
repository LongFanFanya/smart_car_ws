#include "bsp_encoder.h"
#include "tim.h"

#define PI_F    3.14159265358979323846f

/*
 * 默认轮径：85 mm（2025年由 65mm 换成 85mm），
 * 后续应以游标卡尺/实际滚动距离标定的结果为准。
 *
 * 注意：main.c 中会再用 WHEEL_DIAMETER_M 覆盖一次，
 *       两处必须保持一致。
 */
#define DEFAULT_WHEEL_DIAMETER_M    0.085f

/*
 * 方向修正：
 * Encoder A 保持原符号；
 * Encoder B 取负号。
 * 使得小车物理向前时，两路轮速都为正。
 */
#define ENCODER_A_DIRECTION    1
#define ENCODER_B_DIRECTION   -1

EncoderState_t EncoderA;
EncoderState_t EncoderB;

/* 将脉冲增量转换为速度（m/s） */
static float Encoder_CountToSpeed(int16_t delta_count, float perimeter_m)
{
    return ((float)delta_count * ENCODER_SAMPLE_FREQUENCY_HZ * perimeter_m)
           / ENCODER_COUNTS_PER_WHEEL_REV;
}

void Encoder_Init(void)
{
    /*
     * A路电机接口 CN3：PB6、PB7 -> TIM4
     */
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    /*
     * B路电机接口 CN2：PC6、PC7 -> TIM8
     */
    HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);

    /* 设置默认轮径（周长） */
    EncoderA.perimeter_m = DEFAULT_WHEEL_DIAMETER_M * PI_F;
    EncoderB.perimeter_m = DEFAULT_WHEEL_DIAMETER_M * PI_F;

    Encoder_ResetAll();
}

int16_t Encoder_ReadDelta(EncoderId_t encoder)
{
    int16_t count;

    switch (encoder)
    {
        case ENCODER_A:
            count = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
            __HAL_TIM_SET_COUNTER(&htim4, 0);
            return count;

        case ENCODER_B:
            count = (int16_t)__HAL_TIM_GET_COUNTER(&htim8);
            __HAL_TIM_SET_COUNTER(&htim8, 0);
            return count;

        default:
            return 0;
    }
}

void Encoder_UpdateSpeed(void)
{
    int16_t raw_a, raw_b;

    raw_a = Encoder_ReadDelta(ENCODER_A);
    raw_b = Encoder_ReadDelta(ENCODER_B);

    /* 方向修正 */
    EncoderA.delta_count = (int16_t)(ENCODER_A_DIRECTION * raw_a);
    EncoderB.delta_count = (int16_t)(ENCODER_B_DIRECTION * raw_b);

    /* 累计脉冲 */
    EncoderA.total_count += EncoderA.delta_count;
    EncoderB.total_count += EncoderB.delta_count;

    /* 计算速度（使用各自的周长） */
    EncoderA.speed_mps = Encoder_CountToSpeed(EncoderA.delta_count, EncoderA.perimeter_m);
    EncoderB.speed_mps = Encoder_CountToSpeed(EncoderB.delta_count, EncoderB.perimeter_m);
}

/* 设置指定轮子的直径（单位：m） */
void Encoder_SetWheelDiameter(EncoderId_t encoder, float diameter_m)
{
    if (diameter_m <= 0.0f)
        return;

    switch (encoder)
    {
        case ENCODER_A:
            EncoderA.perimeter_m = diameter_m * PI_F;
            break;
        case ENCODER_B:
            EncoderB.perimeter_m = diameter_m * PI_F;
            break;
        default:
            break;
    }
}

/* 同时设置两个轮子的直径（单位：m） */
void Encoder_SetBothWheelDiameter(float diameter_m)
{
    Encoder_SetWheelDiameter(ENCODER_A, diameter_m);
    Encoder_SetWheelDiameter(ENCODER_B, diameter_m);
}

void Encoder_ResetAll(void)
{
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __HAL_TIM_SET_COUNTER(&htim8, 0);

    EncoderA.delta_count = 0;
    EncoderA.speed_mps = 0.0f;
    EncoderA.total_count = 0;

    EncoderB.delta_count = 0;
    EncoderB.speed_mps = 0.0f;
    EncoderB.total_count = 0;
}

/* ===================== Get 接口实现 ===================== */

float Encoder_GetSpeed(EncoderId_t encoder)
{
    switch (encoder)
    {
        case ENCODER_A: return EncoderA.speed_mps;
        case ENCODER_B: return EncoderB.speed_mps;
        default: return 0.0f;
    }
}

float Encoder_GetRPM(EncoderId_t encoder)
{
    float speed_mps = Encoder_GetSpeed(encoder);
    float perimeter_m;

    switch (encoder)
    {
        case ENCODER_A: perimeter_m = EncoderA.perimeter_m; break;
        case ENCODER_B: perimeter_m = EncoderB.perimeter_m; break;
        default: return 0.0f;
    }

    if (perimeter_m <= 0.0f)
        return 0.0f;

    return (speed_mps / perimeter_m) * 60.0f;
}

int32_t Encoder_GetTotalCount(EncoderId_t encoder)
{
    switch (encoder)
    {
        case ENCODER_A: return EncoderA.total_count;
        case ENCODER_B: return EncoderB.total_count;
        default: return 0;
    }
}

int16_t Encoder_GetDeltaCount(EncoderId_t encoder)
{
    switch (encoder)
    {
        case ENCODER_A: return EncoderA.delta_count;
        case ENCODER_B: return EncoderB.delta_count;
        default: return 0;
    }
}

float Encoder_GetTotalDistance(EncoderId_t encoder)
{
    int32_t total_count = Encoder_GetTotalCount(encoder);
    float perimeter_m;

    switch (encoder)
    {
        case ENCODER_A: perimeter_m = EncoderA.perimeter_m; break;
        case ENCODER_B: perimeter_m = EncoderB.perimeter_m; break;
        default: return 0.0f;
    }

    float revolutions = (float)total_count / ENCODER_COUNTS_PER_WHEEL_REV;
    return revolutions * perimeter_m;
}
