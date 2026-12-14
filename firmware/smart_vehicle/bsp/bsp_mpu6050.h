#ifndef __BSP_MPU6050_H
#define __BSP_MPU6050_H

#include "main.h"
#include <stdint.h>


typedef struct
{
    /*
     * 原始数据
     */
    int16_t accel_raw_x;
    int16_t accel_raw_y;
    int16_t accel_raw_z;

    int16_t gyro_raw_x;
    int16_t gyro_raw_y;
    int16_t gyro_raw_z;


    /*
     * 加速度
     * 单位：m/s^2
     */
    float accel_x;
    float accel_y;
    float accel_z;


    /*
     * 角速度
     * 单位：deg/s
     */
    float gyro_x;
    float gyro_y;
    float gyro_z;


    /*
     * 姿态角
     *
     * roll/pitch：
     * 由加速度计算
     *
     * yaw：
     * 由Z轴陀螺仪积分
     */
    float roll;
    float pitch;
    float yaw;

} BSP_MPU6050_Data_t;


/*
 * 0：成功
 * 1：WHO_AM_I错误
 */
uint8_t BSP_MPU6050_Init(void);


/*
 * 更新一次数据
 */
void BSP_MPU6050_Update(void);


/*
 * 获取完整数据
 */
const BSP_MPU6050_Data_t *
BSP_MPU6050_GetData(void);


/*
 * 获取三个加速度
 */
float BSP_MPU6050_GetAccelX(void);
float BSP_MPU6050_GetAccelY(void);
float BSP_MPU6050_GetAccelZ(void);


/*
 * 获取姿态角
 */
float BSP_MPU6050_GetRoll(void);
float BSP_MPU6050_GetPitch(void);
float BSP_MPU6050_GetYaw(void);


/*
 * 获取陀螺仪角速度
 */
float BSP_MPU6050_GetGyroX(void);
float BSP_MPU6050_GetGyroY(void);
float BSP_MPU6050_GetGyroZ(void);


#endif
