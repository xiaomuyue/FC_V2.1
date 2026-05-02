
#ifndef CODE_CJMCU_008_H_
#define CODE_CJMCU_008_H_

#include "zf_common_typedef.h"


// 软件I2C配置
#define HSCDTD008A_SOFT_IIC_DELAY       (59)                
#define HSCDTD008A_SCL_PIN              (P14_4)          
#define HSCDTD008A_SDA_PIN              (P14_5)           


// 设备地址（数据手册固定7位地址：0001100 → 0x0C，左移1位后为0x18）
#define HSCDTD008A_DEV_ADDR             (0x0C << 1)         // I2C从机地址（读写位自动拼接）
#define HSCDTD008A_TIMEOUT_COUNT        (0x00FF)            // 通信超时计数


#define HSCDTD008A_REG_WIA              (0x0F)              // 设备ID寄存器（默认值0x49）
#define HSCDTD008A_REG_STB              (0x0C)              // 自检响应寄存器（默认值0x55）
#define HSCDTD008A_REG_STAT             (0x18)              // 状态寄存器（DRDY等标志）
#define HSCDTD008A_STAT_DRDY_MASK       (0x40)              // STAT[6]: new data ready
#define HSCDTD008A_STAT_DOR_MASK        (0x20)              // STAT[5]: data overrun
#define HSCDTD008A_STAT_FFU_MASK        (0x04)              // STAT[2]: FIFO full flag
#define HSCDTD008A_REG_OUTX_LSB         (0x10)              // X轴地磁数据低8位
#define HSCDTD008A_REG_OUTX_MSB         (0x11)              // X轴地磁数据高8位
#define HSCDTD008A_REG_OUTY_LSB         (0x12)              // Y轴地磁数据低8位
#define HSCDTD008A_REG_OUTY_MSB         (0x13)              // Y轴地磁数据高8位
#define HSCDTD008A_REG_OUTZ_LSB         (0x14)              // Z轴地磁数据低8位
#define HSCDTD008A_REG_OUTZ_MSB         (0x15)              // Z轴地磁数据高8位
#define HSCDTD008A_REG_CTRL1            (0x1B)              // 控制寄存器1（电源模式、采样率）
#define HSCDTD008A_REG_CTRL2            (0x1C)              // 控制寄存器2（DRDY、FIFO配置）
#define HSCDTD008A_REG_CTRL3            (0x1D)              // 控制寄存器3（复位、自检、校准）
#define HSCDTD008A_REG_CTRL4            (0x1E)              // 控制寄存器4（数据精度）
#define HSCDTD008A_REG_TEMP             (0x31)              // 温度数据寄存器
#define HSCDTD008A_REG_OFFX_LSB         (0x20)              // X轴偏移补偿低8位
#define HSCDTD008A_REG_OFFX_MSB         (0x21)              // X轴偏移补偿高8位
#define HSCDTD008A_REG_OFFY_LSB         (0x22)              // Y轴偏移补偿低8位
#define HSCDTD008A_REG_OFFY_MSB         (0x23)              // Y轴偏移补偿高8位
#define HSCDTD008A_REG_OFFZ_LSB         (0x24)              // Z轴偏移补偿低8位
#define HSCDTD008A_REG_OFFZ_MSB         (0x25)              // Z轴偏移补偿高8位


typedef enum {
    HSCDTD008A_RES_14BIT = 0,          // 14位有符号（-8192~+8191）
    HSCDTD008A_RES_15BIT = 1           // 15位有符号（-16384~+16383）
} hscdtd008a_resolution_enum;


typedef enum {
    HSCDTD008A_ODR_0P5HZ = 0x00,       // 0.5Hz
    HSCDTD008A_ODR_10HZ  = 0x01,       // 10Hz
    HSCDTD008A_ODR_20HZ  = 0x02,       // 20Hz
    HSCDTD008A_ODR_100HZ = 0x03        // 100Hz
} hscdtd008a_odr_enum;


#define HSCDTD008A_RES_DEFAULT          (HSCDTD008A_RES_14BIT)
#define HSCDTD008A_ODR_DEFAULT          (HSCDTD008A_ODR_20HZ)
#define HSCDTD008A_SENSITIVITY          (0.150f)           

// 全局变量声明
extern int16 hscdtd008a_mag_x;         // X轴地磁原始数据
extern int16 hscdtd008a_mag_y;         // Y轴地磁原始数据
extern int16 hscdtd008a_mag_z;         // Z轴地磁原始数据
extern int16 hscdtd008a_temp;          // 温度原始数据（单位：℃）
extern float hscdtd008a_mag_x_uT;      // X轴地磁物理值（单位：μT）
extern float hscdtd008a_mag_y_uT;      // Y轴地磁物理值（单位：μT）
extern float hscdtd008a_mag_z_uT;      // Z轴地磁物理值（单位：μT）
extern float hscdtd008a_temp_c;        // 温度物理值（单位：℃）

// 基础函数声明
uint8 hscdtd008a_init(void);                    // 初始化传感器
uint8 hscdtd008a_get_mag(void);                 // 获取三轴地磁数据
void hscdtd008a_get_temp(void);                // 获取温度数据
uint8 hscdtd008a_self_test(void);              // 传感器自检
void hscdtd008a_offset_calibrate(void);         // 偏移校准（Force模式下）

// 拓展函数宏定义（物理值转换）
#define hscdtd008a_mag_transition(mag_val)  ((float)(mag_val) * HSCDTD008A_SENSITIVITY)
#define hscdtd008a_temp_transition(temp_val) ((float)(temp_val))  

#endif /* CODE_CJMCU_008_H_ */
