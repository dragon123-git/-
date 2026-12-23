#include "imu660ra.h"


#define hudu_to_du   1/3.1415926*180    
imu660ra_t imu660ra;    //分配结构体中的对象
static float gyro_lingpian[3]={0.0f,0.0f,0.0f};



//IMU660RA_CS(0)----开启SPL通信
//IMU660RA_CS(1)----结束SPL通信
/* 
   
   向寄存器写值  写入1个字节
   reg--------寄存器地址
   data-------写入的值
   示例 imu660ra_write_register(IMU660RA_PWR_CONF, 0x00);   // 关闭高级省电模式
*/
static void imu660ra_write_register(uint8 reg, uint8 data)
{
    IMU660RA_CS(0);
    spi_write_8bit_register(IMU660RA_SPI, reg | IMU660RA_SPI_W, data);
    IMU660RA_CS(1);
}




/*

 向寄存器写值  写入len个字节
   reg--------寄存器地址
   data-------写入的值
   示例 imu660ra_write_registers(IMU660RA_INIT_DATA, imu660ra_config_file, sizeof(imu660ra_config_file)
*/
static void imu660ra_write_registers(uint8 reg, const uint8 *data, uint32 len)
{
    IMU660RA_CS(0);
    spi_write_8bit_registers(IMU660RA_SPI, reg | IMU660RA_SPI_W, data, len);
    IMU660RA_CS(1);
}


/*
   单寄存器读取函数

*/
static uint8 imu660ra_read_register(uint8 reg)
{
    uint8 data[2];                            //用于存放读取的数据
    IMU660RA_CS(0);
    spi_read_8bit_registers(IMU660RA_SPI, reg | IMU660RA_SPI_R, data, 2);
    IMU660RA_CS(1);
    return data[1];                           //主机发送：地址 + 读标志
                                              //从机返回：第1字节 = dummy（无效/地址回显）   第2字节 = 真正的寄存器数据
                           
}




/*
   读多个寄存器函数
   temp_data-----存放读取的数据
   temp_data[0]：dummy 字节，丢弃。
   temp_data[1] ~ temp_data[len]：len 个真正有效的寄存器数据。
*/
static void imu660ra_read_registers(uint8 reg, uint8 *data, uint32 len)
{
    uint8 temp_data[8];
    IMU660RA_CS(0);
    spi_read_8bit_registers(IMU660RA_SPI, reg | IMU660RA_SPI_R, temp_data, len + 1);
    IMU660RA_CS(1);
    for(int i = 0; i < len; i ++)
    {
        *(data ++) = temp_data[i + 1];
    }
}


/*
   初始化imu
   返回参数0-----成功       1-----自检失败
*/
uint8 imu_init(void)
{
    if(imu660ra_init())
    {
        return 1;
    }

    //初始化数据
    imu660ra.lingpian_flage=0;
    imu660ra.angle=0.0;
    for(uint8 i=0;i<3;i++)
    {
        imu660ra.raw_a[i]=0.0f;
        imu660ra.raw_g[i]=0.0f;
        imu660ra.later_a[i]=0.0f;
        imu660ra.later_g[i]=0.0f;


    }

}





//静止状态下采集零偏
// 返回值：0=成功，-1=参数无效，-2=静止检测失败(抖动过大)，-3=采样超时/数据无效
int8 balance_imu_calibrate(uint16 samples)
{
    int32 sum_gyro[3] = {0, 0, 0};
    int32 sum_sq[3]   = {0, 0, 0};   // 平方和，用于方差
    int16 gx, gy, gz;
    int16 g_min[3] = {  32767,  32767,  32767};
    int16 g_max[3] = { -32768, -32768, -32768};
    uint16 valid_count = 0;

    if(samples == 0)
    {
        samples = imu_sample;   // 默认采样帧数
    }
    // 上限保护：防止 int32 累加溢出（32767 * samples < 2^31）
    if(samples > 65535)   // 用 uint16 时已隐含，但显式保护
    {
        samples = 65535;
    }

    for(uint16 i = 0; i < samples; i ++)
    {
        imu660ra_get_gyro();
        gx = imu660ra_gyro_x;
        gy = imu660ra_gyro_y;
        gz = imu660ra_gyro_z;

        // 记录峰峰值，用于静止检测
        if(gx < g_min[0]) g_min[0] = gx;
        if(gx > g_max[0]) g_max[0] = gx;
        if(gy < g_min[1]) g_min[1] = gy;
        if(gy > g_max[1]) g_max[1] = gy;
        if(gz < g_min[2]) g_min[2] = gz;
        if(gz > g_max[2]) g_max[2] = gz;

        sum_gyro[0] += gx;
        sum_gyro[1] += gy;
        sum_gyro[2] += gz;

        valid_count ++;
        system_delay_ms(1);
    }

    // 静止检测：任一轴峰峰值超过阈值，说明车在动
    if((g_max[0] - g_min[0]) > BALANCE_IMU_CALIB_PEAK_LIMIT ||
       (g_max[1] - g_min[1]) > BALANCE_IMU_CALIB_PEAK_LIMIT ||
       (g_max[2] - g_min[2]) > BALANCE_IMU_CALIB_PEAK_LIMIT)
    {
        return -2;   // 抖动过大，校准失败
    }

    gyro_offset[0] = (float)sum_gyro[0] / (float)valid_count;
    gyro_offset[1] = (float)sum_gyro[1] / (float)valid_count;
    gyro_offset[2] = (float)sum_gyro[2] / (float)valid_count;

    balance_imu.calibrated = 1;
    return 0;
}