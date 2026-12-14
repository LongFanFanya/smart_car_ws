#include "bsp_servo.h"
#include "tim.h"


/*
 * 当前舵机PWM值
 *
 * 单位：us
 */
static uint16_t servo_current_pulse = SERVO_PWM_CENTER;


/*
 * 当前右前轮目标角
 *
 * 单位：rad
 *
 * 本项目：
 * <0 左转
 * >0 右转
 */
static float servo_current_angle = 0.0f;


/**
 * @brief 舵机PWM限幅
 */
static uint16_t Servo_LimitPulse(uint16_t pulse)
{
    if (pulse < SERVO_PWM_MIN)
    {
        pulse = SERVO_PWM_MIN;
    }

    if (pulse > SERVO_PWM_MAX)
    {
        pulse = SERVO_PWM_MAX;
    }

    return pulse;
}


/**
 * @brief 舵机PWM浮点限幅
 *
 * 在float转换为uint16_t之前进行限幅，
 * 防止出现负数转换成无符号整数的问题。
 */
static float Servo_LimitPulseFloat(float pulse)
{
    if (pulse < (float)SERVO_PWM_MIN)
    {
        pulse = (float)SERVO_PWM_MIN;
    }

    if (pulse > (float)SERVO_PWM_MAX)
    {
        pulse = (float)SERVO_PWM_MAX;
    }

    return pulse;
}


/**
 * @brief 右前轮转角限幅
 *
 * 官方模型适用范围：
 *
 * -0.49 rad ~ +0.32 rad
 */
static float Servo_LimitAngle(float angle)
{
    if (angle < SERVO_ANGLE_MIN)
    {
        angle = SERVO_ANGLE_MIN;
    }

    if (angle > SERVO_ANGLE_MAX)
    {
        angle = SERVO_ANGLE_MAX;
    }

    return angle;
}


/**
 * @brief 舵机初始化
 */
void Servo_Init(void)
{
    /*
     * PA8
     * TIM1_CH1
     */
    HAL_TIM_PWM_Start(
        &htim1,
        TIM_CHANNEL_1
    );


    /*
     * 上电回中
     */
    Servo_Center();
}


/**
 * @brief 直接设置PWM脉宽
 */
void Servo_SetPulse(uint16_t pulse_us)
{
    /*
     * PWM限幅
     */
    pulse_us =
        Servo_LimitPulse(pulse_us);


    /*
     * 保存当前PWM
     */
    servo_current_pulse =
        pulse_us;


    /*
     * TIM1计数频率为1MHz
     *
     * 因此：
     *
     * CCR1 = 1500
     *
     * 就对应：
     *
     * 1500us高电平
     */
    __HAL_TIM_SET_COMPARE(
        &htim1,
        TIM_CHANNEL_1,
        pulse_us
    );
}


/**
 * @brief 舵机回中
 */
void Servo_Center(void)
{
    servo_current_angle = 0.0f;

    Servo_SetPulse(
        (uint16_t)(
            (float)SERVO_PWM_CENTER
            + SERVO_TRIM_US
        )
    );
}


/**
 * @brief
 *
 * 根据右前轮目标偏角控制舵机
 *
 * ------------------------------------------------------------
 *
 * 官方拟合：
 *
 * AngleServo =
 *
 * -0.628 * AngleR^3
 * +1.269 * AngleR^2
 * -1.772 * AngleR
 * +1.573
 *
 * ------------------------------------------------------------
 *
 * 原官方PWM映射：
 *
 * PWM =
 *
 * 1500
 * +(AngleServo - 1.572) * 640.62
 *
 * ------------------------------------------------------------
 *
 * 本车经过实际测试发现：
 *
 * 舵机实际机械安装方向与上述PWM变化方向相反。
 *
 * 因此本项目修改为：
 *
 * PWM =
 *
 * 1500
 * -(AngleServo - 1.572) * 640.62
 *
 * ------------------------------------------------------------
 *
 * 最终实现：
 *
 * AngleR < 0 -> 左转
 *
 * AngleR > 0 -> 右转
 *
 * ------------------------------------------------------------
 */
void Servo_SetFrontWheelAngle(float angleR_rad)
{
    float angleR;
    float angleServo;
    float servoPWM;


    /*
     * ========================================================
     * 1. 右前轮目标转角限幅
     * ========================================================
     */
    angleR =
        Servo_LimitAngle(angleR_rad);


    /*
     * 保存实际使用的目标角
     *
     * 注意：
     * 保存的是限幅之后的角度
     */
    servo_current_angle =
        angleR;


    /*
     * ========================================================
     * 2. 官方拟合模型
     *
     * 右前轮转角 AngleR
     *
     *       ↓
     *
     * 舵盘偏角 AngleServo
     * ========================================================
     */
    angleServo =
          -0.628f * angleR * angleR * angleR
          +1.269f * angleR * angleR
          -1.772f * angleR
          +1.573f;


    /*
     * ========================================================
     * 3. 舵盘偏角 -> PWM
     * ========================================================
     *
     * 注意这里使用减号：
     *
     *      -
     *
     * 而不是官方源码中的：
     *
     *      +
     *
     * 原因：
     *
     * 本车实际舵机安装方向与官方映射方向相反。
     *
     * 这样保证：
     *
     * angleR < 0 -> 左转
     *
     * angleR > 0 -> 右转
     */
    servoPWM =
        (float)SERVO_PWM_CENTER

        - (angleServo - 1.572f)
          * SERVO_RATIO

        + SERVO_TRIM_US;


    /*
     * ========================================================
     * 4. PWM限幅
     * ========================================================
     */
    servoPWM =
        Servo_LimitPulseFloat(
            servoPWM
        );


    /*
     * ========================================================
     * 5. 输出PWM
     * ========================================================
     */
    Servo_SetPulse(
        (uint16_t)servoPWM
    );
}


/**
 * @brief 获取当前PWM
 */
uint16_t Servo_GetPulse(void)
{
    return servo_current_pulse;
}


/**
 * @brief 获取当前右前轮目标偏角
 */
float Servo_GetFrontWheelAngle(void)
{
    return servo_current_angle;
}
