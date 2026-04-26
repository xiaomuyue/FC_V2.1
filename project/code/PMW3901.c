#include "zf_common_headfile.h"

#define PMW3901_REG_PAGE                     (0x7F)
#define PMW3901_DEG_TO_RAD                   (0.0174532925f)
#define PMW3901_MOTION_VALID_MASK            (0x80u)
#define PMW3901_HOLD_DECIMATION              (5u)
#define PMW3901_HOLD_MIN_SQUAL               (20u)

int16 pmw3901_delta_x = 0;
int16 pmw3901_delta_y = 0;
uint8 pmw3901_motion = 0;
uint8 pmw3901_squal = 0;
static int32 pmw3901_hold_accum_x = 0;
static int32 pmw3901_hold_accum_y = 0;
static uint32 pmw3901_hold_squal_sum = 0;
static uint8 pmw3901_hold_decimation_count = 0;
static uint8 pmw3901_hold_valid_samples = 0;

// PMW3901 performance optimization register table (official sequence)
static const uint8 pmw3901_init_reg_stage1[][2] =
{
    {0x7F, 0x00}, {0x61, 0xAD}, {0x7F, 0x03}, {0x40, 0x00},
    {0x7F, 0x05}, {0x41, 0xB3}, {0x43, 0xF1}, {0x45, 0x14},
    {0x5B, 0x32}, {0x5F, 0x34}, {0x7B, 0x08}, {0x7F, 0x06},
    {0x44, 0x1B}, {0x40, 0xBF}, {0x4E, 0x3F}, {0x7F, 0x08},
    {0x65, 0x20}, {0x6A, 0x18}, {0x7F, 0x09}, {0x4F, 0xAF},
    {0x5F, 0x40}, {0x48, 0x80}, {0x49, 0x80}, {0x57, 0x77},
    {0x60, 0x78}, {0x61, 0x78}, {0x62, 0x08}, {0x63, 0x50},
    {0x7F, 0x0A}, {0x45, 0x60}, {0x7F, 0x00}, {0x4D, 0x11},
    {0x55, 0x80}, {0x74, 0x1F}, {0x75, 0x1F}, {0x4A, 0x78},
    {0x4B, 0x78}, {0x44, 0x08}, {0x45, 0x50}, {0x64, 0xFF},
    {0x65, 0x1F}, {0x7F, 0x14}, {0x65, 0x60}, {0x66, 0x08},
    {0x63, 0x78}, {0x7F, 0x15}, {0x48, 0x58}, {0x7F, 0x07},
    {0x41, 0x0D}, {0x43, 0x14}, {0x4B, 0x0E}, {0x45, 0x0F},
    {0x44, 0x42}, {0x4C, 0x80}, {0x7F, 0x10}, {0x5B, 0x02},
    {0x7F, 0x07}, {0x40, 0x41}, {0x70, 0x00},
};

static const uint8 pmw3901_init_reg_stage2[][2] =
{
    {0x32, 0x44}, {0x7F, 0x07}, {0x40, 0x40}, {0x7F, 0x06},
    {0x62, 0xF0}, {0x63, 0x00}, {0x7F, 0x0D}, {0x48, 0xC0},
    {0x6F, 0xD5}, {0x7F, 0x00}, {0x5B, 0xA0}, {0x4E, 0xA8},
    {0x5A, 0x50}, {0x40, 0x80},
};

static void pmw3901_write_register(uint8 reg, uint8 value)
{
    PMW3901_CS(0);
    system_delay_us(50);
    spi_write_8bit(PMW3901_SPI_INDEX, reg | 0x80);
    spi_write_8bit(PMW3901_SPI_INDEX, value);
    system_delay_us(50);
    PMW3901_CS(1);
    system_delay_us(200);
}

static uint8 pmw3901_read_register(uint8 reg)
{
    uint8 value = 0;

    PMW3901_CS(0);
    system_delay_us(50);
    spi_write_8bit(PMW3901_SPI_INDEX, reg & 0x7F);
    system_delay_us(50);
    value = spi_read_8bit(PMW3901_SPI_INDEX);
    system_delay_us(100);
    PMW3901_CS(1);
    system_delay_us(200);

    return value;
}

static void pmw3901_write_register_table(const uint8 reg_val[][2], uint32 len)
{
    uint32 i = 0;
    for(i = 0; i < len; i++)
    {
        pmw3901_write_register(reg_val[i][0], reg_val[i][1]);
    }
}

static void pmw3901_init_registers(void)
{
    pmw3901_write_register_table(pmw3901_init_reg_stage1, sizeof(pmw3901_init_reg_stage1) / sizeof(pmw3901_init_reg_stage1[0]));
    system_delay_ms(100);
    pmw3901_write_register_table(pmw3901_init_reg_stage2, sizeof(pmw3901_init_reg_stage2) / sizeof(pmw3901_init_reg_stage2[0]));
}

static uint8 pmw3901_get_chip_id(void)
{
    return pmw3901_read_register(PMW3901_REG_PRODUCT_ID);
}

static uint8 pmw3901_get_inverse_chip_id(void)
{
    return pmw3901_read_register(PMW3901_REG_INVERSE_PRODUCT_ID);
}

static void pmw3901_clear_motion_registers_once(void)
{
    (void)pmw3901_read_register(PMW3901_REG_MOTION);
    (void)pmw3901_read_register(PMW3901_REG_DELTA_X_L);
    (void)pmw3901_read_register(PMW3901_REG_DELTA_X_H);
    (void)pmw3901_read_register(PMW3901_REG_DELTA_Y_L);
    (void)pmw3901_read_register(PMW3901_REG_DELTA_Y_H);
}

uint8 pmw3901_init(void)
{
    uint8 chip_id = 0;
    uint8 inverse_chip_id = 0;

    system_delay_ms(20);
    spi_init(PMW3901_SPI_INDEX,
             PMW3901_SPI_MODE,
             PMW3901_SPI_SPEED,
             PMW3901_SPI_SCK_PIN,
             PMW3901_SPI_MOSI_PIN,
             PMW3901_SPI_MISO_PIN,
             SPI_CS_NULL);
    gpio_init(PMW3901_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    // Reset SPI bus state before PMW3901 power-up reset
    PMW3901_CS(1);
    system_delay_ms(1);
    PMW3901_CS(0);
    system_delay_ms(1);
    PMW3901_CS(1);
    system_delay_ms(1);

    pmw3901_write_register(PMW3901_REG_POWER_UP_RESET, 0x5A);
    system_delay_ms(5);

    chip_id = pmw3901_get_chip_id();
    inverse_chip_id = pmw3901_get_inverse_chip_id();
    if((PMW3901_CHIP_ID != chip_id) || (PMW3901_INVERSE_CHIP_ID != inverse_chip_id))
    {
        zf_log(0, "pmw3901 self check error.");
        return 1;
    }

    pmw3901_clear_motion_registers_once();
    system_delay_ms(1);

    pmw3901_init_registers();

    pmw3901_delta_x = 0;
    pmw3901_delta_y = 0;
    pmw3901_motion = 0;
    pmw3901_squal = 0;
    pmw3901_hold_accum_x = 0;
    pmw3901_hold_accum_y = 0;
    pmw3901_hold_squal_sum = 0;
    pmw3901_hold_decimation_count = 0;
    pmw3901_hold_valid_samples = 0;

    return 0;
}

void pmw3901_get_motion(void)
{
    uint8 dx_l = 0;
    uint8 dx_h = 0;
    uint8 dy_l = 0;
    uint8 dy_h = 0;

    pmw3901_motion = pmw3901_read_register(PMW3901_REG_MOTION);
    dx_l = pmw3901_read_register(PMW3901_REG_DELTA_X_L);
    dx_h = pmw3901_read_register(PMW3901_REG_DELTA_X_H);
    dy_l = pmw3901_read_register(PMW3901_REG_DELTA_Y_L);
    dy_h = pmw3901_read_register(PMW3901_REG_DELTA_Y_H);
    pmw3901_squal = pmw3901_read_register(PMW3901_REG_SQUAL);

    pmw3901_delta_x = (int16)(((uint16)dx_h << 8) | dx_l);
    pmw3901_delta_y = (int16)(((uint16)dy_h << 8) | dy_l);
}

void pmw3901_set_led_state(uint8 led_on)
{
    system_delay_ms(200);
    pmw3901_write_register(PMW3901_REG_PAGE, 0x14);
    pmw3901_write_register(0x6F, led_on ? 0x1C : 0x00);
    pmw3901_write_register(PMW3901_REG_PAGE, 0x00);
}

void pmw3901_app_init(void)
{
#if USE_PMW3901
    pmw3901_ready = (0 == pmw3901_init());
    if(pmw3901_ready)
    {
        pmw3901_set_led_state(1);
    }
    else
    {
        zf_log(0, "PMW3901 init failed.");
    }
#else
    pmw3901_ready = 0;
#endif
}

void pmw3901_xy_hold_task_2ms(void)
{
#if USE_PMW3901
    XY_Hold_Snapshot_t snapshot = {0};
    uint32 primask = 0;

    if(pmw3901_ready)
    {
        pmw3901_get_motion();

        if((0u != (pmw3901_motion & PMW3901_MOTION_VALID_MASK)) &&
           (pmw3901_squal >= PMW3901_HOLD_MIN_SQUAL))
        {
            pmw3901_hold_accum_x += pmw3901_delta_x;
            pmw3901_hold_accum_y += pmw3901_delta_y;
            pmw3901_hold_squal_sum += pmw3901_squal;
            if(pmw3901_hold_valid_samples < 255u)
            {
                pmw3901_hold_valid_samples++;
            }
        }
    }

    // Aggregate five 2ms optical-flow samples before updating the hover controller.
    if(++pmw3901_hold_decimation_count < PMW3901_HOLD_DECIMATION)
    {
        return;
    }

    primask = interrupt_global_disable();
    snapshot.roll_rad = (float)roll * PMW3901_DEG_TO_RAD;
    snapshot.pitch_rad = (float)pitch * PMW3901_DEG_TO_RAD;
    snapshot.yaw_rad = (float)yaw * PMW3901_DEG_TO_RAD;
    snapshot.altitude_mm = flow_height_mm;
    snapshot.delta_x = (int16)pmw3901_hold_accum_x;
    snapshot.delta_y = (int16)pmw3901_hold_accum_y;
    snapshot.squal = (pmw3901_hold_valid_samples > 0u)
                   ? (uint8)(pmw3901_hold_squal_sum / (uint32)pmw3901_hold_valid_samples)
                   : 0u;
    snapshot.valid_samples = pmw3901_hold_valid_samples;
    snapshot.ready = pmw3901_ready;
    snapshot.enable_hold = SF2 ? 1u : 0u;
    interrupt_global_enable(primask);

    pmw3901_hold_accum_x = 0;
    pmw3901_hold_accum_y = 0;
    pmw3901_hold_squal_sum = 0;
    pmw3901_hold_decimation_count = 0;
    pmw3901_hold_valid_samples = 0;

    XY_Hold_Update_5ms(&snapshot);
#endif
}

void pmw3901_get_status(uint8 *squal, uint8 *ready)
{
    uint32 primask = interrupt_global_disable();

    if(NULL != squal)
    {
        *squal = pmw3901_squal;
    }

    if(NULL != ready)
    {
        *ready = pmw3901_ready;
    }

    interrupt_global_enable(primask);
}

