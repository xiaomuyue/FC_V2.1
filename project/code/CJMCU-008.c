#include "zf_common_debug.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "zf_driver_soft_iic.h"
#include "zf_device_config.h"
#include "CJMCU-008.h"


// 全局变量定义
int16 hscdtd008a_mag_x = 0;
int16 hscdtd008a_mag_y = 0;
int16 hscdtd008a_mag_z = 0;
int16 hscdtd008a_temp = 0;
float hscdtd008a_mag_x_uT = 0.0f;
float hscdtd008a_mag_y_uT = 0.0f;
float hscdtd008a_mag_z_uT = 0.0f;
float hscdtd008a_temp_c = 0.0f;


// 软件I2C句柄
static soft_iic_info_struct hscdtd008a_iic_struct;

// 软件I2C读写宏定义
#define hscdtd008a_write_reg(reg, data)    soft_iic_write_8bit_register(&hscdtd008a_iic_struct, reg, data)
#define hscdtd008a_read_reg(reg)           soft_iic_read_8bit_register(&hscdtd008a_iic_struct, reg)
#define hscdtd008a_read_regs(reg, buf, len) soft_iic_read_8bit_registers(&hscdtd008a_iic_struct, reg, buf, len)

static uint8 hscdtd008a_mag_data_valid(uint8 stat)
{
    if(0u == (stat & HSCDTD008A_STAT_DRDY_MASK))
    {
        return 0u;
    }

    // DOR/FFU are not treated as fatal here; the current OUT registers still hold the newest sample.
    // Keep only the DRDY gate in the helper so hscdtd008a_get_mag can drain and use the sample.



    return 1u;
}


static uint8 hscdtd008a_self_check(void)
{
    uint8 dev_id = 0;
    uint16 timeout = 0;
    do {
        if (HSCDTD008A_TIMEOUT_COUNT < timeout++) {
            zf_log(0, "HSCDTD008A self check timeout.");
            return 1; 
        }
        dev_id = hscdtd008a_read_reg(HSCDTD008A_REG_WIA);
        system_delay_ms(1);
    } while (dev_id != 0x49); // 设备ID固定为0x49（数据手册定义）
    return 0; // 自检成功
}

/**
 * @brief 初始化HSCDTD008A传感器
 * @return uint8：0=成功，1=失败
 */
uint8 hscdtd008a_init(void)
{
    uint8 return_state = 0;
    system_delay_ms(20); // 等待传感器上电稳定


    // 初始化软件I2C
    soft_iic_init(&hscdtd008a_iic_struct, HSCDTD008A_DEV_ADDR >> 1,
                  HSCDTD008A_SOFT_IIC_DELAY, HSCDTD008A_SCL_PIN, HSCDTD008A_SDA_PIN);


    do {
        
        if (hscdtd008a_self_check()) {
            zf_log(0, "HSCDTD008A self check error.");
            return_state = 1;
            break;
        }

        
        hscdtd008a_write_reg(HSCDTD008A_REG_CTRL3, 0x80); 
        system_delay_ms(5); 

        
        uint8 ctrl1_val = 0x80; 
        ctrl1_val |= (HSCDTD008A_ODR_DEFAULT << 3); 
        ctrl1_val |= 0x00; 
        hscdtd008a_write_reg(HSCDTD008A_REG_CTRL1, ctrl1_val);


        hscdtd008a_write_reg(HSCDTD008A_REG_CTRL2, 0x0C); 

        
        uint8 ctrl4_val = 0x00;
        ctrl4_val |= (HSCDTD008A_RES_DEFAULT << 4); 
        hscdtd008a_write_reg(HSCDTD008A_REG_CTRL4, ctrl4_val);

      
        uint8 stat = hscdtd008a_read_reg(HSCDTD008A_REG_STAT);
        if ((stat & 0x40) != 0) { 
            zf_log(0, "HSCDTD008A init config error.");
            return_state = 1;
            break;
        }

        system_delay_ms(10);
    
    } while (0);

    return return_state;
}

/**
 * @brief Get magnetic xyz sample and validate status/data frame
 * @return uint8: 1 = valid fresh sample, 0 = invalid or stale sample
 */
uint8 hscdtd008a_get_mag(void)
{
    uint8 stat = 0;
    uint8 buf[6] = {0};

    stat = hscdtd008a_read_reg(HSCDTD008A_REG_STAT);
    if(!hscdtd008a_mag_data_valid(stat))
    {
        if(0u != (stat & (HSCDTD008A_STAT_DOR_MASK | HSCDTD008A_STAT_FFU_MASK)))
        {
            hscdtd008a_read_regs(HSCDTD008A_REG_OUTX_LSB, buf, 6);
        }
        return 0u;
    }

    hscdtd008a_read_regs(HSCDTD008A_REG_OUTX_LSB, buf, 6);

    hscdtd008a_mag_x = (int16)(((uint16)buf[1] << 8) | buf[0]);
    hscdtd008a_mag_y = (int16)(((uint16)buf[3] << 8) | buf[2]);
    hscdtd008a_mag_z = (int16)(((uint16)buf[5] << 8) | buf[4]);

    if((0 == hscdtd008a_mag_x) && (0 == hscdtd008a_mag_y) && (0 == hscdtd008a_mag_z))
    {
        return 0u;
    }

    hscdtd008a_mag_x_uT = hscdtd008a_mag_transition(hscdtd008a_mag_x);
    hscdtd008a_mag_y_uT = hscdtd008a_mag_transition(hscdtd008a_mag_y);
    hscdtd008a_mag_z_uT = hscdtd008a_mag_transition(hscdtd008a_mag_z);
    return 1u;
}

/**
 * @brief 获取温度数据（原始值+物理值）
 */
void hscdtd008a_get_temp(void)
{

    hscdtd008a_write_reg(HSCDTD008A_REG_CTRL1, 0x81); 
    hscdtd008a_write_reg(HSCDTD008A_REG_CTRL3, 0x02); 
    system_delay_ms(1); 

    hscdtd008a_temp = (int16)hscdtd008a_read_reg(HSCDTD008A_REG_TEMP);
    hscdtd008a_temp_c = hscdtd008a_temp_transition(hscdtd008a_temp);

    
    hscdtd008a_write_reg(HSCDTD008A_REG_CTRL1, 0x80); 
}

/**
 * @brief 传感器自检（外部调用）
 * @return uint8：0=成功，1=失败
 */
uint8 hscdtd008a_self_test(void)
{
    uint8 stb_val = 0;
  
    hscdtd008a_write_reg(HSCDTD008A_REG_CTRL3, 0x10); 
    system_delay_ms(1);
  
    stb_val = hscdtd008a_read_reg(HSCDTD008A_REG_STB);
    if (stb_val != 0xAA) {
        zf_log(0, "HSCDTD008A self test failed.");
        return 1;
    }

    stb_val = hscdtd008a_read_reg(HSCDTD008A_REG_STB);
    return (stb_val == 0x55) ? 0 : 1;
}

/**
 * @brief 偏移校准（Force模式下自动校准）
 */
void hscdtd008a_offset_calibrate(void)
{

    hscdtd008a_write_reg(HSCDTD008A_REG_CTRL1, 0x81); 
    system_delay_ms(1);

    hscdtd008a_write_reg(HSCDTD008A_REG_CTRL3, 0x01);
    system_delay_ms(5); 

    hscdtd008a_write_reg(HSCDTD008A_REG_CTRL1, 0x80);
    zf_log(0, "HSCDTD008A offset calibrate done.");
}
