#include "bsp_PID.h"

#include "bsp_motor.h"
#include "bsp_servo.h"


/*
 * ============================================================
 * 常量
 * ============================================================
 */

#define PID_TS              0.005f

/*
 * 当前先限制前轮转角 ±0.32 rad
 *
 * 约 ±18.3°
 */
#define ALPHA_LIMIT         0.32f


/*
 * ============================================================
 * 速度误差(m/s) -> PWM增量 的比例系数
 *
 * 取 65mm 轮径下的实测斜率 6641.4292 / 6629.5412。
 * 换成 85mm 轮径后，被控对象增益下降，这里按 65/85 同步缩放，
 * 以保证闭环环路增益与原来一致：
 *
 *     A: 6641.4292 * 65 / 85 = 5078.7400
 *     B: 6629.5412 * 65 / 85 = 5069.6492
 *
 * 注意：必须与 main.c 中的 MOTOR_FF_K_A / MOTOR_FF_K_B 一致。
 * ============================================================
 */

#define DETA_PWM_GAIN_A     5078.7400f
#define DETA_PWM_GAIN_B     5069.6492f


/*
 * ============================================================
 * 电机PID参数
 *
 * 保留你已经实测过的参数
 * ============================================================
 */

float Kp_motor = 0.5f;
float Ki_motor = 200.0f;
float Kd_motor = 0.0005f;


/*
 * ============================================================
 * 航向PID参数
 *
 * 第一轮调试强烈建议：
 *
 * Ki = 0
 * Kd = 0
 *
 * 先只调Kp。
 * ============================================================
 */

float Kp_servo = 0.5f;
float Ki_servo = 0.0f;
float Kd_servo = 0.0f;


/*
 * ============================================================
 * 电机PID内部输出
 * ============================================================
 */

static float current_PWMA = 0.0f;
static float current_PWMB = 0.0f;


/*
 * ============================================================
 * 航向PID内部状态
 * ============================================================
 */

static float current_Alpha = 0.0f;

static float alpha_integral = 0.0f;


/*
 * ============================================================
 * 电机速度增量式PID
 * ============================================================
 */

void setSpeed_byPID(
    float *errorA,
    float current_PWM_A,
    float *errorB,
    float current_PWM_B
)
{
    float e_k_A;
    float e_k_1_A;
    float e_k_2_A;

    float e_k_B;
    float e_k_1_B;
    float e_k_2_B;

    float detaU_A;
    float detaU_B;

    float detaPWM_A;
    float detaPWM_B;


    /*
     * A路误差
     */
    e_k_A   = errorA[0];
    e_k_1_A = errorA[1];
    e_k_2_A = errorA[2];


    /*
     * B路误差
     */
    e_k_B   = errorB[0];
    e_k_1_B = errorB[1];
    e_k_2_B = errorB[2];


    /*
     * ========================================================
     * 增量式PID
     * ========================================================
     */

    detaU_A =
        Kp_motor *
        (e_k_A - e_k_1_A)

        +

        (Ki_motor * PID_TS) *
        e_k_A

        +

        (Kd_motor / PID_TS) *
        (
            e_k_A
            - 2.0f * e_k_1_A
            + e_k_2_A
        );


    detaU_B =
        Kp_motor *
        (e_k_B - e_k_1_B)

        +

        (Ki_motor * PID_TS) *
        e_k_B

        +

        (Kd_motor / PID_TS) *
        (
            e_k_B
            - 2.0f * e_k_1_B
            + e_k_2_B
        );


    /*
     * ========================================================
     * 速度增量 -> PWM增量
     *
     * 使用你的实测线性模型斜率
     * ========================================================
     */

    detaPWM_A =
        detaU_A *
        DETA_PWM_GAIN_A;


    detaPWM_B =
        detaU_B *
        DETA_PWM_GAIN_B;


    /*
     * ========================================================
     * 增量式PID：
     *
     * 新控制量
     * =
     * 旧控制量
     * +
     * 控制增量
     * ========================================================
     */

    current_PWMA =
        current_PWM_A
        +
        detaPWM_A;


    current_PWMB =
        current_PWM_B
        +
        detaPWM_B;


    /*
     * ========================================================
     * PWM限幅
     * ========================================================
     */

    if (current_PWMA > 7199.0f)
    {
        current_PWMA = 7199.0f;
    }

    if (current_PWMA < -7199.0f)
    {
        current_PWMA = -7199.0f;
    }


    if (current_PWMB > 7199.0f)
    {
        current_PWMB = 7199.0f;
    }

    if (current_PWMB < -7199.0f)
    {
        current_PWMB = -7199.0f;
    }


    /*
     * 输出
     */
    Motor_SetBothPWM(
        current_PWMA,
        current_PWMB
    );
}


/*
 * ============================================================
 * 航向位置式PID
 *
 * 注意：
 *
 * 这里不是：
 *
 *     当前yaw + PID
 *
 * 而是：
 *
 *     阿克曼基础转角 + PID航向修正
 *
 * alpha_cmd
 * =
 * alpha_ackermann
 * +
 * alpha_correction
 * ============================================================
 */

void setAlpha_byPID(
    float *errorAlpha,
    float targetAlpha
)
{
    float e_k;
    float e_k_1;

    float derivative;

    float alpha_correction;


    e_k =
        errorAlpha[0];

    e_k_1 =
        errorAlpha[1];


    /*
     * ========================================================
     * 积分
     * ========================================================
     */

    alpha_integral +=
        e_k *
        PID_TS;


    /*
     * 简单积分限幅
     *
     * 防止以后开启Ki后积分无限累积
     * ========================================================
     */

    if (alpha_integral > 0.5f)
    {
        alpha_integral = 0.5f;
    }

    if (alpha_integral < -0.5f)
    {
        alpha_integral = -0.5f;
    }


    /*
     * ========================================================
     * 微分
     * ========================================================
     */

    derivative =
        (e_k - e_k_1)
        /
        PID_TS;


    /*
     * ========================================================
     * PID输出
     *
     * 单位：rad
     * ========================================================
     */

    alpha_correction =
        Kp_servo * e_k

        +

        Ki_servo *
        alpha_integral

        +

        Kd_servo *
        derivative;


    /*
     * ========================================================
     * 阿克曼前馈
     * +
     * 航向反馈
     * ========================================================
     */

    current_Alpha =
        targetAlpha
        +
        alpha_correction;


    /*
     * ========================================================
     * 前轮角度限幅
     * ========================================================
     */

    if (current_Alpha > ALPHA_LIMIT)
    {
        current_Alpha =
            ALPHA_LIMIT;
    }


    if (current_Alpha < -ALPHA_LIMIT)
    {
        current_Alpha =
            -ALPHA_LIMIT;
    }


    /*
     * ========================================================
     * 最终输出给舵机
     * ========================================================
     */

    Servo_SetFrontWheelAngle(
        current_Alpha
    );
}


/*
 * ============================================================
 * 重置航向PID
 * ============================================================
 */

void PID_ResetAlpha(
    float alpha_init
)
{
    alpha_integral =
        0.0f;

    current_Alpha =
        alpha_init;
}


/*
 * ============================================================
 * Getters
 * ============================================================
 */

float return_current_PWMA(void)
{
    return current_PWMA;
}


float return_current_PWMB(void)
{
    return current_PWMB;
}


float return_current_Alpha(void)
{
    return current_Alpha;
}
