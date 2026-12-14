#include "bsp_mpu6050.h"

#include <math.h>


/*
 * ============================================================
 * MPU6050地址
 * ============================================================
 */

#define MPU6050_ADDRESS          0xD0


/*
 * ============================================================
 * MPU6050寄存器
 * ============================================================
 */

#define MPU6050_SMPLRT_DIV       0x19
#define MPU6050_CONFIG           0x1A
#define MPU6050_GYRO_CONFIG      0x1B
#define MPU6050_ACCEL_CONFIG     0x1C

#define MPU6050_ACCEL_XOUT_H     0x3B

#define MPU6050_PWR_MGMT_1       0x6B
#define MPU6050_PWR_MGMT_2       0x6C

#define MPU6050_WHO_AM_I         0x75


/*
 * ============================================================
 * PB14 / PB15
 * ============================================================
 */

#define MPU_SCL_GPIO_PORT        GPIOB
#define MPU_SCL_PIN              GPIO_PIN_14

#define MPU_SDA_GPIO_PORT        GPIOB
#define MPU_SDA_PIN              GPIO_PIN_15


/*
 * ============================================================
 * 数据比例
 *
 * 本版配置：
 *
 * Gyro ±2000 deg/s
 * => 16.4 LSB/(deg/s)
 *
 * Accel ±16g
 * => 2048 LSB/g
 *
 * 保持与你上传的简单例程一致。
 * ============================================================
 */

#define MPU_GYRO_SCALE           16.4f
#define MPU_ACCEL_SCALE          2048.0f

#define GRAVITY                  9.80665f

#define RAD_TO_DEG               57.2957795f


/*
 * ============================================================
 * 数据
 * ============================================================
 */

static BSP_MPU6050_Data_t mpu_data;


/*
 * 陀螺仪零偏
 */
static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;


/*
 * 上一次更新时间
 */
static uint32_t last_update_time = 0;


/*
 * ============================================================
 * 微秒延时
 *
 * 使用Cortex-M3 DWT。
 * 不占用TIM，也不修改HAL SysTick。
 * ============================================================
 */

static void MPU_DelayUs(uint32_t us)
{
    uint32_t start;
    uint32_t ticks;


    CoreDebug->DEMCR |=
        CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CTRL |=
        DWT_CTRL_CYCCNTENA_Msk;


    ticks =
        (SystemCoreClock / 1000000U)
        *
        us;


    start =
        DWT->CYCCNT;


    while ((uint32_t)(
        DWT->CYCCNT - start
    ) < ticks)
    {
    }
}


/*
 * ============================================================
 * 软件I2C GPIO
 * ============================================================
 */

static void MyI2C_W_SCL(
    uint8_t value
)
{
    HAL_GPIO_WritePin(
        MPU_SCL_GPIO_PORT,
        MPU_SCL_PIN,
        value ?
            GPIO_PIN_SET :
            GPIO_PIN_RESET
    );

    MPU_DelayUs(5);
}


static void MyI2C_W_SDA(
    uint8_t value
)
{
    HAL_GPIO_WritePin(
        MPU_SDA_GPIO_PORT,
        MPU_SDA_PIN,
        value ?
            GPIO_PIN_SET :
            GPIO_PIN_RESET
    );

    MPU_DelayUs(5);
}


static uint8_t MyI2C_R_SDA(void)
{
    uint8_t value;

    value =
        (HAL_GPIO_ReadPin(
            MPU_SDA_GPIO_PORT,
            MPU_SDA_PIN
        ) == GPIO_PIN_SET);

    MPU_DelayUs(5);

    return value;
}


/*
 * ============================================================
 * I2C START
 * ============================================================
 */

static void MyI2C_Start(void)
{
    MyI2C_W_SDA(1);
    MyI2C_W_SCL(1);

    MyI2C_W_SDA(0);
    MyI2C_W_SCL(0);
}


/*
 * ============================================================
 * I2C STOP
 * ============================================================
 */

static void MyI2C_Stop(void)
{
    MyI2C_W_SDA(0);

    MyI2C_W_SCL(1);

    MyI2C_W_SDA(1);
}


/*
 * ============================================================
 * 发送1Byte
 * ============================================================
 */

static void MyI2C_SendByte(
    uint8_t byte
)
{
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        MyI2C_W_SDA(
            !!(
                byte &
                (0x80U >> i)
            )
        );

        MyI2C_W_SCL(1);
        MyI2C_W_SCL(0);
    }
}


/*
 * ============================================================
 * 接收1Byte
 * ============================================================
 */

static uint8_t MyI2C_ReceiveByte(void)
{
    uint8_t i;
    uint8_t byte = 0;


    /*
     * 开漏输出写1
     * 相当于释放SDA
     */
    MyI2C_W_SDA(1);


    for (i = 0; i < 8; i++)
    {
        MyI2C_W_SCL(1);


        if (MyI2C_R_SDA())
        {
            byte |=
                (0x80U >> i);
        }


        MyI2C_W_SCL(0);
    }


    return byte;
}


/*
 * ============================================================
 * 发送ACK/NACK
 *
 * 0 = ACK
 * 1 = NACK
 * ============================================================
 */

static void MyI2C_SendAck(
    uint8_t ack
)
{
    MyI2C_W_SDA(ack);

    MyI2C_W_SCL(1);

    MyI2C_W_SCL(0);
}


/*
 * ============================================================
 * 接收ACK
 * ============================================================
 */

static uint8_t MyI2C_ReceiveAck(void)
{
    uint8_t ack;


    MyI2C_W_SDA(1);

    MyI2C_W_SCL(1);

    ack =
        MyI2C_R_SDA();

    MyI2C_W_SCL(0);


    return ack;
}


/*
 * ============================================================
 * 写寄存器
 * ============================================================
 */

static uint8_t MPU6050_WriteReg(
    uint8_t reg,
    uint8_t data
)
{
    MyI2C_Start();


    MyI2C_SendByte(
        MPU6050_ADDRESS
    );

    if (MyI2C_ReceiveAck())
    {
        MyI2C_Stop();

        return 1;
    }


    MyI2C_SendByte(reg);

    if (MyI2C_ReceiveAck())
    {
        MyI2C_Stop();

        return 1;
    }


    MyI2C_SendByte(data);

    if (MyI2C_ReceiveAck())
    {
        MyI2C_Stop();

        return 1;
    }


    MyI2C_Stop();


    return 0;
}


/*
 * ============================================================
 * 连续读取多个寄存器
 *
 * 比原例程逐寄存器读取更快，
 * 但原理完全一样。
 * ============================================================
 */

static uint8_t MPU6050_ReadBytes(
    uint8_t reg,
    uint8_t *data,
    uint8_t length
)
{
    uint8_t i;


    MyI2C_Start();


    MyI2C_SendByte(
        MPU6050_ADDRESS
    );

    if (MyI2C_ReceiveAck())
    {
        MyI2C_Stop();

        return 1;
    }


    MyI2C_SendByte(reg);

    if (MyI2C_ReceiveAck())
    {
        MyI2C_Stop();

        return 1;
    }


    /*
     * Repeat Start
     */
    MyI2C_Start();


    MyI2C_SendByte(
        MPU6050_ADDRESS |
        0x01
    );

    if (MyI2C_ReceiveAck())
    {
        MyI2C_Stop();

        return 1;
    }


    for (i = 0; i < length; i++)
    {
        data[i] =
            MyI2C_ReceiveByte();


        if (i < length - 1)
        {
            /*
             * 还有数据
             */
            MyI2C_SendAck(0);
        }
        else
        {
            /*
             * 最后一个Byte
             */
            MyI2C_SendAck(1);
        }
    }


    MyI2C_Stop();


    return 0;
}


/*
 * ============================================================
 * 读单寄存器
 * ============================================================
 */

static uint8_t MPU6050_ReadReg(
    uint8_t reg
)
{
    uint8_t data = 0;

    MPU6050_ReadBytes(
        reg,
        &data,
        1
    );

    return data;
}


/*
 * ============================================================
 * 读取原始六轴
 * ============================================================
 */

static uint8_t MPU6050_ReadRaw(void)
{
    uint8_t data[14];


    /*
     * 从0x3B开始连续读14字节：
     *
     * AccX
     * AccY
     * AccZ
     * Temp
     * GyroX
     * GyroY
     * GyroZ
     */
    if (MPU6050_ReadBytes(
            MPU6050_ACCEL_XOUT_H,
            data,
            14) != 0)
    {
        return 1;
    }


    mpu_data.accel_raw_x =
        (int16_t)(
            ((uint16_t)data[0] << 8)
            |
            data[1]
        );


    mpu_data.accel_raw_y =
        (int16_t)(
            ((uint16_t)data[2] << 8)
            |
            data[3]
        );


    mpu_data.accel_raw_z =
        (int16_t)(
            ((uint16_t)data[4] << 8)
            |
            data[5]
        );


    mpu_data.gyro_raw_x =
        (int16_t)(
            ((uint16_t)data[8] << 8)
            |
            data[9]
        );


    mpu_data.gyro_raw_y =
        (int16_t)(
            ((uint16_t)data[10] << 8)
            |
            data[11]
        );


    mpu_data.gyro_raw_z =
        (int16_t)(
            ((uint16_t)data[12] << 8)
            |
            data[13]
        );


    return 0;
}


/*
 * ============================================================
 * 陀螺仪零偏校准
 *
 * 上电时保持小车静止约1秒。
 * ============================================================
 */

static void MPU6050_CalibrateGyro(void)
{
    uint16_t i;

    int32_t sum_x = 0;
    int32_t sum_y = 0;
    int32_t sum_z = 0;


    HAL_Delay(100);


    for (i = 0; i < 200; i++)
    {
        MPU6050_ReadRaw();


        sum_x +=
            mpu_data.gyro_raw_x;

        sum_y +=
            mpu_data.gyro_raw_y;

        sum_z +=
            mpu_data.gyro_raw_z;


        HAL_Delay(5);
    }


    gyro_bias_x =
        ((float)sum_x / 200.0f)
        /
        MPU_GYRO_SCALE;


    gyro_bias_y =
        ((float)sum_y / 200.0f)
        /
        MPU_GYRO_SCALE;


    gyro_bias_z =
        ((float)sum_z / 200.0f)
        /
        MPU_GYRO_SCALE;
}


/*
 * ============================================================
 * 初始化
 * ============================================================
 */

uint8_t BSP_MPU6050_Init(void)
{
    uint8_t id;


    /*
     * CubeMX已经配置GPIO。
     *
     * 开漏写1 = 释放总线
     */
    MyI2C_W_SCL(1);
    MyI2C_W_SDA(1);


    HAL_Delay(50);


    /*
     * WHO_AM_I
     */
    id =
        MPU6050_ReadReg(
            MPU6050_WHO_AM_I
        );


    if (id != 0x68)
    {
        return 1;
    }


    /*
     * 与你上传的简单例程保持一致
     */

    MPU6050_WriteReg(
        MPU6050_PWR_MGMT_1,
        0x01
    );


    MPU6050_WriteReg(
        MPU6050_PWR_MGMT_2,
        0x00
    );


    MPU6050_WriteReg(
        MPU6050_SMPLRT_DIV,
        0x09
    );


    MPU6050_WriteReg(
        MPU6050_CONFIG,
        0x06
    );


    /*
     * ±2000 degree/s
     */
    MPU6050_WriteReg(
        MPU6050_GYRO_CONFIG,
        0x18
    );


    /*
     * ±16g
     */
    MPU6050_WriteReg(
        MPU6050_ACCEL_CONFIG,
        0x18
    );


    HAL_Delay(100);


    /*
     * 校准陀螺仪零偏
     *
     * 这段时间必须保持车静止。
     */
    MPU6050_CalibrateGyro();


    mpu_data.roll = 0.0f;
    mpu_data.pitch = 0.0f;
    mpu_data.yaw = 0.0f;


    last_update_time =
        HAL_GetTick();


    return 0;
}


/*
 * ============================================================
 * 更新
 * ============================================================
 */

void BSP_MPU6050_Update(void)
{
    uint32_t now;

    float dt;

    float ax;
    float ay;
    float az;


    if (MPU6050_ReadRaw() != 0)
    {
        return;
    }


    /*
     * ========================================================
     * 原始加速度 -> m/s²
     * ========================================================
     */

    mpu_data.accel_x =
        ((float)mpu_data.accel_raw_x /
         MPU_ACCEL_SCALE)
        *
        GRAVITY;


    mpu_data.accel_y =
        ((float)mpu_data.accel_raw_y /
         MPU_ACCEL_SCALE)
        *
        GRAVITY;


    mpu_data.accel_z =
        ((float)mpu_data.accel_raw_z /
         MPU_ACCEL_SCALE)
        *
        GRAVITY;


    /*
     * ========================================================
     * 原始陀螺仪 -> deg/s
     * ========================================================
     */

    mpu_data.gyro_x =
        ((float)mpu_data.gyro_raw_x /
         MPU_GYRO_SCALE)
        -
        gyro_bias_x;


    mpu_data.gyro_y =
        ((float)mpu_data.gyro_raw_y /
         MPU_GYRO_SCALE)
        -
        gyro_bias_y;


    mpu_data.gyro_z =
        ((float)mpu_data.gyro_raw_z /
         MPU_GYRO_SCALE)
        -
        gyro_bias_z;


    /*
     * ========================================================
     * Roll / Pitch
     *
     * 简单重力方向解算
     * ========================================================
     */

    ax = mpu_data.accel_x;
    ay = mpu_data.accel_y;
    az = mpu_data.accel_z;


    mpu_data.roll =
        atan2f(
            ay,
            az
        )
        *
        RAD_TO_DEG;


    mpu_data.pitch =
        atan2f(
            -ax,
            sqrtf(
                ay * ay +
                az * az
            )
        )
        *
        RAD_TO_DEG;


    /*
     * ========================================================
     * Yaw
     *
     * Z轴角速度积分
     *
     * 是相对航向，不是指南针航向。
     * ========================================================
     */

    now =
        HAL_GetTick();


    dt =
        (float)(
            now -
            last_update_time
        )
        /
        1000.0f;


    last_update_time =
        now;


    /*
     * 防止调试暂停等情况产生巨大dt
     */
    if ((dt > 0.0f) &&
        (dt < 0.1f))
    {
        mpu_data.yaw +=
            mpu_data.gyro_z
            *
            dt;
    }


    /*
     * 保持 -180 ~ +180 degree
     */

    if (mpu_data.yaw > 180.0f)
    {
        mpu_data.yaw -=
            360.0f;
    }

    if (mpu_data.yaw < -180.0f)
    {
        mpu_data.yaw +=
            360.0f;
    }
}


/*
 * ============================================================
 * Getters
 * ============================================================
 */

const BSP_MPU6050_Data_t *
BSP_MPU6050_GetData(void)
{
    return &mpu_data;
}


float BSP_MPU6050_GetAccelX(void)
{
    return mpu_data.accel_x;
}


float BSP_MPU6050_GetAccelY(void)
{
    return mpu_data.accel_y;
}


float BSP_MPU6050_GetAccelZ(void)
{
    return mpu_data.accel_z;
}


float BSP_MPU6050_GetGyroX(void)
{
    return mpu_data.gyro_x;
}


float BSP_MPU6050_GetGyroY(void)
{
    return mpu_data.gyro_y;
}


float BSP_MPU6050_GetGyroZ(void)
{
    return mpu_data.gyro_z;
}


float BSP_MPU6050_GetRoll(void)
{
    return mpu_data.roll;
}


float BSP_MPU6050_GetPitch(void)
{
    return mpu_data.pitch;
}


float BSP_MPU6050_GetYaw(void)
{
    return -mpu_data.yaw;
}
