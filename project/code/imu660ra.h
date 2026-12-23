#ifndef _IMU660RA_H_
#define _IMU660RA_H_

#include "zf_common_headfile.h"


typedef struct {
    int16  raw_a[3];     // 原始加速度读数
    int16  raw_g[3];    // 原始角速度读数
    float  later_a[3];       // 换算后的加速度，单位 g
    float  later_g[3];    // 换算后的角速度，单位 °/s（已去零偏）
    float  angle;          // 融合后的侧倾角，单位 °
    uint8  lingpian_flage;      // 零偏是否校准完成：1 是 / 0 否
} imu660ra_t;



extern imu660ra_t imu660ra;

/* 
    互补滤波系数 K：陀螺仪在融合中的权重，取值 0.96 ~ 0.98
     K 越大越信任陀螺仪：角度更跟手、噪声小，但长时间会有累积漂移
     K 越小越信任加速度计：漂移小，但角度更容易受振动影响
*/
#define imu_lvbo_k            (0.97f)           


// 零偏校准采样帧数：静止时连续采集这么多帧陀螺数据求平均，帧数越多零偏越准、校准耗时越长
#define imu_sample      (512)


// 侧倾轴选择（平衡车直立环关心的那根旋转轴）
//   0 = X 轴，1 = Y 轴，2 = Z 轴
//   默认按 BMI270 的 X 轴为车模侧倾轴；上车后若角度/角速度方向相反
#define imu_gyro_AXIS          (0)






















#endif
