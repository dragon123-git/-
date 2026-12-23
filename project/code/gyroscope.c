/**
 ******************************************************************************
 * @file    gyroscope.c
 * @brief   IMU660RB 六轴数据采集模块（基于逐飞 zf_device_imu660rb 库）
 * @target  CYT4BB7（英飞凌 Traveo T2G，逐飞开源库）
 ******************************************************************************
 */

#include "gyroscope.h"
#include "zf_device_imu660rb.h"   /* 逐飞 IMU660RB 驱动：变量、换算、init */

IMU_t imu;   /* 全局 IMU 数据，其他文件通过 extern imu 读取 */

uint8_t gyroscope_init(void)
{
    /* 数据结构体清零 */
    imu.gyro_dps[0]  = imu.gyro_dps[1]  = imu.gyro_dps[2]  = 0.0f;
    imu.accel_g[0]   = imu.accel_g[1]   = imu.accel_g[2]   = 0.0f;
    imu.gyro_raw[0]  = imu.gyro_raw[1]  = imu.gyro_raw[2]  = 0;
    imu.accel_raw[0] = imu.accel_raw[1] = imu.accel_raw[2] = 0;
    imu.gyro_bias[0] = imu.gyro_bias[1] = imu.gyro_bias[2] = 0;
    imu.calibrated   = 0;

    /* 底层初始化：自检、配置量程/速率/滤波，返回 0 成功，1 失败 */
    return imu660rb_init();
}

void gyroscope_calibrate(void)
{
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    uint16_t i;

    /* 车身水平静止，连续采样陀螺原始值，求均值作为零偏。
     * 加速度不参与校准（要保留重力分量）。 */
    for (i = 0U; i < GYRO_CALIB_SAMPLES; i++)
    {
        imu660rb_get_gyro();                 /* 刷新陀螺三轴原始值 */
        sum_x += imu660rb_gyro_x;
        sum_y += imu660rb_gyro_y;
        sum_z += imu660rb_gyro_z;
        /* 若要匹配芯片输出速率，可在此加 system_delay_ms(5) 之类短时延时 */
    }

    imu.gyro_bias[0] = (int16_t)(sum_x / (int32_t)GYRO_CALIB_SAMPLES);
    imu.gyro_bias[1] = (int16_t)(sum_y / (int32_t)GYRO_CALIB_SAMPLES);
    imu.gyro_bias[2] = (int16_t)(sum_z / (int32_t)GYRO_CALIB_SAMPLES);
    imu.calibrated   = 1;
}

void gyroscope_update(void)
{
    int32_t gx, gy, gz;

    /* 1. 从芯片读取一帧原始数据（库函数结果写入全局变量） */
    imu660rb_get_gyro();
    imu660rb_get_acc();

    /* 2. 保存原始寄存器值，方便上位机调试查看 */
    imu.gyro_raw[0]  = imu660rb_gyro_x;
    imu.gyro_raw[1]  = imu660rb_gyro_y;
    imu.gyro_raw[2]  = imu660rb_gyro_z;
    imu.accel_raw[0] = imu660rb_acc_x;
    imu.accel_raw[1] = imu660rb_acc_y;
    imu.accel_raw[2] = imu660rb_acc_z;

    /* 3. 陀螺仪：先扣零偏（int32 中间量防溢出），再交库函数换算成 °/s。
     *    未校准时 bias 为 0，等于不扣除。
     *    gyro_dps[1] 为 Y 轴俯仰角速度（直立环 D 项用）；
     *    gyro_dps[2] 为 Z 轴偏航角速度（转向内环用）。 */
    gx = (int32_t)imu660rb_gyro_x - (int32_t)imu.gyro_bias[0];
    gy = (int32_t)imu660rb_gyro_y - (int32_t)imu.gyro_bias[1];
    gz = (int32_t)imu660rb_gyro_z - (int32_t)imu.gyro_bias[2];

    imu.gyro_dps[0] = imu660rb_gyro_transition((int16_t)gx);
    imu.gyro_dps[1] = imu660rb_gyro_transition((int16_t)gy);
    imu.gyro_dps[2] = imu660rb_gyro_transition((int16_t)gz);

    /* 4. 加速度计：直接交库函数换算成 g（保留重力分量，不扣零偏）。 */
    imu.accel_g[0] = imu660rb_acc_transition(imu660rb_acc_x);
    imu.accel_g[1] = imu660rb_acc_transition(imu660rb_acc_y);
    imu.accel_g[2] = imu660rb_acc_transition(imu660rb_acc_z);
}
