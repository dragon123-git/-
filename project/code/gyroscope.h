
#ifndef GYROSCOPE_H
#define GYROSCOPE_H

#include <stdint.h>

/* 静止校准采样次数（车平放不动时采集这么多帧求陀螺零偏） */
#define GYRO_CALIB_SAMPLES    500U

/**
 * @brief IMU 数据结构体
 */
typedef struct
{
    int16_t  gyro_raw[3];   /* X / Y / Z 陀螺原始寄存器值               */
    int16_t  accel_raw[3];   /* X / Y / Z 加速度原始寄存器值             */

    float    gyro_dps[3];   /* 三轴角速度，单位 °/s（dps）              */
    float    accel_g[3];    /* 三轴加速度，单位 g                       */

    int16_t  gyro_bias[3];  /* 陀螺零偏（静止原始均值，运行时扣除）     */
    uint8_t  calibrated;    /* 是否已完成零偏校准：1 是，0 否           */
} IMU_t;

extern IMU_t imu;

/**
 * @brief  初始化 IMU660RB（底层调用 imu660rb_init）
 * @return 0 成功；非 0 失败（自检未通过 / 芯片无响应）
 */
uint8_t gyroscope_init(void);

/**
 * @brief  静止状态下采集样本，计算并保存陀螺仪零偏
 * @note   调用时车身必须水平平放、保持不动；采样 GYRO_CALIB_SAMPLES 次。
 *         加速度计不扣零偏（保留 1g 重力分量供后续姿态解算）。
 */
void gyroscope_calibrate(void);

/**
 * @brief  读一帧数据：原始值 -> 扣陀螺零偏 -> 换算物理量
 * @note   放在固定周期里调用（建议 1~5 ms），与控制周期对齐。
 */
void gyroscope_update(void);

#endif


