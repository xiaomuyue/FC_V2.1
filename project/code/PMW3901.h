#ifndef CODE_PMW3901_H_
#define CODE_PMW3901_H_

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"

// 0: disable optical flow, 1: enable optical flow
#define USE_PMW3901                          (1)

// PMW3901 hardware configuration
#define PMW3901_SPI_SPEED                    (4 * 1000 * 1000)
#define PMW3901_SPI_MODE                     (SPI_MODE3)
#define PMW3901_SPI_INDEX                    (SPI_0)
#define PMW3901_SPI_SCK_PIN                  (SPI0_CLK_P02_2)
#define PMW3901_SPI_MOSI_PIN                 (SPI0_MOSI_P02_1)
#define PMW3901_SPI_MISO_PIN                 (SPI0_MISO_P02_0)
#define PMW3901_CS_PIN                       (P02_4)
#define PMW3901_CS(x)                        ((x) ? (gpio_high(PMW3901_CS_PIN)) : (gpio_low(PMW3901_CS_PIN)))

#define PMW3901_TIMEOUT_COUNT                (0x00FF)

// PMW3901 registers
#define PMW3901_REG_PRODUCT_ID               (0x00)
#define PMW3901_REG_REVISION_ID              (0x01)
#define PMW3901_REG_MOTION                   (0x02)
#define PMW3901_REG_DELTA_X_L                (0x03)
#define PMW3901_REG_DELTA_X_H                (0x04)
#define PMW3901_REG_DELTA_Y_L                (0x05)
#define PMW3901_REG_DELTA_Y_H                (0x06)
#define PMW3901_REG_SQUAL                    (0x07)
#define PMW3901_REG_RAW_DATA_SUM             (0x08)
#define PMW3901_REG_MAX_RAW_DATA             (0x09)
#define PMW3901_REG_MIN_RAW_DATA             (0x0A)
#define PMW3901_REG_SHUTTER_LOWER            (0x0B)
#define PMW3901_REG_SHUTTER_UPPER            (0x0C)
#define PMW3901_REG_OBSERVATION              (0x15)
#define PMW3901_REG_MOTION_BURST             (0x16)
#define PMW3901_REG_POWER_UP_RESET           (0x3A)
#define PMW3901_REG_SHUTDOWN                 (0x3B)
#define PMW3901_REG_RAWDATA_GRAB             (0x58)
#define PMW3901_REG_RAWDATA_GRAB_STATUS      (0x59)
#define PMW3901_REG_ORIENTATION              (0x5B)
#define PMW3901_REG_INVERSE_PRODUCT_ID       (0x5F)

#define PMW3901_CHIP_ID                      (0x49)
#define PMW3901_INVERSE_CHIP_ID              (0xB6)

extern int16 pmw3901_delta_x;
extern int16 pmw3901_delta_y;
extern uint8 pmw3901_motion;
extern uint8 pmw3901_squal;

uint8 pmw3901_init(void);
void  pmw3901_get_motion(void);
void  pmw3901_set_led_state(uint8 led_on);
void  pmw3901_app_init(void);
void  pmw3901_xy_hold_task_2ms(void);
void  pmw3901_get_status(uint8 *squal, uint8 *ready);

#endif
