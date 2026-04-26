#include "zf_common_headfile.h"
//======================================================================660陀螺仪姿态解算================================================
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
#define DEG_TO_RAD                     (0.0174532925f)
#define RAD_TO_DEG                     (57.2957795f)
#define M_PI                           (3.141592653589793f)
#define GYRO_SCALE                     (1.0f / 16.4f)
#define ACC_SCALE                      (1.0f / 4096.0f)
#define FUSION_GYRO_LPF_ALPHA          (0.28f)
#define MAHONY_KP                      (2.0f)
#define GYRO_BIAS_STARTUP_SAMPLES      (600u)
#define GYRO_BIAS_STATIC_RATE_DPS      (10.0f)
#define GYRO_BIAS_TRACK_ALPHA          (0.003f)
#define ACC_TRUST_NORM_GOOD_G          (0.05f)
#define ACC_TRUST_NORM_BAD_G           (0.20f)
#define ACC_TRUST_RATE_GOOD_DPS        (25.0f)
#define ACC_TRUST_RATE_BAD_DPS         (120.0f)
#define YAW_MAG_CORRECTION_GAIN        (0.02f)
#define YAW_MAG_TILT_GOOD_DEG          (20.0f)
#define YAW_MAG_TILT_BAD_DEG           (45.0f)
#define YAW_MAG_NORM_GOOD_RATIO        (0.10f)
#define YAW_MAG_NORM_BAD_RATIO         (0.35f)
#define YAW_MAG_ERR_GOOD_DEG           (12.0f)
#define YAW_MAG_ERR_BAD_DEG            (35.0f)
#define YAW_MAG_GYRO_Z_GOOD_DPS        (25.0f)
#define YAW_MAG_GYRO_Z_BAD_DPS         (120.0f)

//======================================================================蜂鸣器================================================
#define BUZZER_PWM_CHANNEL             (TCPWM_CH29_P19_4)
#define BUZZER_PWM_FREQ_HZ             (4000u)
#define BUZZER_PWM_DUTY_ON             (PWM_DUTY_MAX / 2u)
#define BUZZER_TASK_PERIOD_MS          (10u)
#define BUZZER_BLINK_2HZ_HALF_PERIOD_TICKS  (25u)
#define BUZZER_BLINK_1HZ_HALF_PERIOD_TICKS  (50u)
#define BUZZER_BLINK_2HZ_PERIOD_TICKS       (BUZZER_BLINK_2HZ_HALF_PERIOD_TICKS * 2u)
#define BUZZER_BLINK_1HZ_PERIOD_TICKS       (BUZZER_BLINK_1HZ_HALF_PERIOD_TICKS * 2u)

static float fusion_gyro_x_rad_s = 0.0f;
static float fusion_gyro_y_rad_s = 0.0f;
static float fusion_gyro_z_rad_s = 0.0f;
static float gyro_bias_sum_x_dps = 0.0f;
static float gyro_bias_sum_y_dps = 0.0f;
static float gyro_bias_sum_z_dps = 0.0f;
static uint16 gyro_bias_sample_count = 0;
static uint8 gyro_bias_inited = 0;
static float yaw_zero = 0.0f;
static uint8 yaw_zero_inited = 0;
static float yaw_mag_offset = 0.0f;
static float mag_norm_ref = 0.0f;

volatile float adjust_pictch =  -1.87f;
volatile float adjust_roll = 0.17f;
volatile float yaw = 0.0f;
volatile float pitch = 0.0f;
volatile float roll = 0.0f;
volatile float acc_norm_g = 1.0f;
volatile float acc_trust = 0.0f;
volatile float gyro_raw_x_dps = 0.0f;
volatile float gyro_raw_y_dps = 0.0f;
volatile float gyro_raw_z_dps = 0.0f;
volatile float gyro_bias_x_dps = 0.0f;
volatile float gyro_bias_y_dps = 0.0f;
volatile float gyro_bias_z_dps = 0.0f;
volatile float gyro_ctrl_x_dps = 0.0f;
volatile float gyro_ctrl_y_dps = 0.0f;
volatile float gyro_ctrl_z_dps = 0.0f;
volatile float yaw_mag_deg = 0.0f;
volatile float yaw_err_deg = 0.0f;
volatile uint8 vofa_view_mode ;
static volatile buzzer_mode_enum buzzer_mode = BUZZER_MODE_OFF;
static uint16 buzzer_tick_count = 0u;

static float wrap_pi(float angle);
static float clamp01(float value);
static float trust_from_error(float value, float good_threshold, float bad_threshold);
static float quaternion_yaw(void);
static uint8 gyro_is_stationary(float gx_dps, float gy_dps, float gz_dps, float acc_norm);
static void update_gyro_bias(float gx_dps, float gy_dps, float gz_dps, float acc_norm);
static void yaw_publish(void);
static uint8 vofa_dip_switch_read_value(void);
static void buzzer_write(uint8 output_enable);

//MagHardIron_t mag_offset = {-1596.0f, -84.5f, -1480.0f}; // 整机 hard iron 标定参数（whole-airframe calibration），更换机体或磁力计安装位置后需要重新标定
//MagSoftIron_t mag_scale  = {0.971f, 1.013f, 1.015f};    // 整机 soft iron 标定参数（whole-airframe calibration），更换机体或磁力计安装位置后需要重新标定


// MagHardIron_t mag_offset = {-1530.0f, -74.0f, -115.5f};
// MagSoftIron_t mag_scale  = {1.029f, 0.960f, 1.013f};


MagHardIron_t mag_offset = {-1531.0f, -62.5f, -22.0f};
MagSoftIron_t mag_scale  = {0.991f, 0.966f, 1.045f};


// MagHardIron_t mag_offset = {-1413.0f, -138.0f, -237.5f};
// MagSoftIron_t mag_scale  = {1.151f, 0.857f, 1.037f};


static float wrap_pi(float angle)
{
    while(angle > M_PI)
    {
        angle -= 2.0f * M_PI;
    }
    while(angle < -M_PI)
    {
        angle += 2.0f * M_PI;
    }
    return angle;
}

static float clamp01(float value)
{
    if(value < 0.0f)
    {
        return 0.0f;
    }
    if(value > 1.0f)
    {
        return 1.0f;
    }
    return value;
}

static float trust_from_error(float value, float good_threshold, float bad_threshold)
{
    if(value <= good_threshold)
    {
        return 1.0f;
    }
    if(value >= bad_threshold)
    {
        return 0.0f;
    }
    return clamp01((bad_threshold - value) / (bad_threshold - good_threshold));
}

static float quaternion_yaw(void)
{
    return atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

static uint8 gyro_is_stationary(float gx_dps, float gy_dps, float gz_dps, float acc_norm)
{
    float acc_err = fabsf(acc_norm - 1.0f);
    return ((fabsf(gx_dps) < GYRO_BIAS_STATIC_RATE_DPS) &&
            (fabsf(gy_dps) < GYRO_BIAS_STATIC_RATE_DPS) &&
            (fabsf(gz_dps) < GYRO_BIAS_STATIC_RATE_DPS) &&
            (acc_err < ACC_TRUST_NORM_GOOD_G));
}

static void update_gyro_bias(float gx_dps, float gy_dps, float gz_dps, float acc_norm)
{
    if(!gyro_is_stationary(gx_dps, gy_dps, gz_dps, acc_norm))
    {
        if(!gyro_bias_inited)
        {
            gyro_bias_sum_x_dps = 0.0f;
            gyro_bias_sum_y_dps = 0.0f;
            gyro_bias_sum_z_dps = 0.0f;
            gyro_bias_sample_count = 0;
        }
        return;
    }

    if(!gyro_bias_inited)
    {
        gyro_bias_sum_x_dps += gx_dps;
        gyro_bias_sum_y_dps += gy_dps;
        gyro_bias_sum_z_dps += gz_dps;
        gyro_bias_sample_count++;
        if(gyro_bias_sample_count >= GYRO_BIAS_STARTUP_SAMPLES)
        {
            gyro_bias_x_dps = gyro_bias_sum_x_dps / (float)gyro_bias_sample_count;
            gyro_bias_y_dps = gyro_bias_sum_y_dps / (float)gyro_bias_sample_count;
            gyro_bias_z_dps = gyro_bias_sum_z_dps / (float)gyro_bias_sample_count;
            gyro_bias_inited = 1;
        }
        return;
    }

    gyro_bias_x_dps += GYRO_BIAS_TRACK_ALPHA * (gx_dps - gyro_bias_x_dps);
    gyro_bias_y_dps += GYRO_BIAS_TRACK_ALPHA * (gy_dps - gyro_bias_y_dps);
    gyro_bias_z_dps += GYRO_BIAS_TRACK_ALPHA * (gz_dps - gyro_bias_z_dps);
}

static void yaw_publish(void)
{
    float fused_yaw = wrap_pi(quaternion_yaw() + yaw_mag_offset);

    if(!yaw_zero_inited)
    {
        yaw = 0.0f;
        return;
    }

    yaw = wrap_pi(fused_yaw - yaw_zero) * RAD_TO_DEG;
}

static uint8 vofa_dip_switch_read_value(void)
{
    uint8 dip_value = 0u;

    dip_value |= (0u == gpio_get_level(P21_5)) ? 0x1u : 0u;
    dip_value |= (0u == gpio_get_level(P21_6)) ? 0x2u : 0u;
    dip_value |= (0u == gpio_get_level(P23_1)) ? 0x4u : 0u;
    dip_value |= (0u == gpio_get_level(P23_3)) ? 0x8u : 0u;

    return dip_value;
}

static void buzzer_write(uint8 output_enable)
{
    pwm_set_duty(BUZZER_PWM_CHANNEL, output_enable ? BUZZER_PWM_DUTY_ON : 0u);
}

void vofa_dip_switch_init(void)
{
    gpio_init(P21_5, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_set_dir(P21_5, GPI, GPI_PULL_UP);
    gpio_init(P21_6, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_set_dir(P21_6, GPI, GPI_PULL_UP);
    gpio_init(P23_1, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_set_dir(P23_1, GPI, GPI_PULL_UP);
    gpio_init(P23_3, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_set_dir(P23_3, GPI, GPI_PULL_UP);

    vofa_view_mode_refresh_from_dip();
}

void vofa_view_mode_refresh_from_dip(void)
{
    uint8 dip_value = vofa_dip_switch_read_value();

    /* DIP bit order: bit0=P21_5, bit1=P21_6, bit2=P23_1, bit3=P23_3.
     * Active-low input: switch ON/grounded means that bit is 1.
     * Mapping:
     *   0000 -> VOFA_VIEW_ATTITUDE_CTRL
     *   0001 -> VOFA_VIEW_ALT_FLOW
     *   0010 -> VOFA_VIEW_GYRO_MOTOR
     *   0011 -> VOFA_VIEW_GYRO_RATE
     *   0100 -> VOFA_VIEW_MAG_DIAG
     *   0101 -> VOFA_VIEW_XY_ATT_TUNE
     *   0110 -> VOFA_VIEW_MAG_CAL
     *   0111 -> VOFA_VIEW_CAM_TRACK
     *   1000 -> VOFA_VIEW_CAR_UART
     *   other -> VOFA_VIEW_ATTITUDE_CTRL
     */
    switch(dip_value)
    {
        case 0x0u:
            vofa_view_mode = VOFA_VIEW_ATTITUDE_CTRL;   /* 0000 */
            break;
        case 0x1u:
            vofa_view_mode = VOFA_VIEW_ALT_FLOW;        /* 0001 */
            break;
        case 0x2u:
            vofa_view_mode = VOFA_VIEW_GYRO_MOTOR;      /* 0010 */
            break;
        case 0x3u:
            vofa_view_mode = VOFA_VIEW_GYRO_RATE;       /* 0011 */
            break;
        case 0x4u:
            vofa_view_mode = VOFA_VIEW_MAG_DIAG;        /* 0100 */
            break;
        case 0x5u:
            vofa_view_mode = VOFA_VIEW_XY_ATT_TUNE;     /* 0101 */
            break;
        case 0x6u:
            vofa_view_mode = VOFA_VIEW_MAG_CAL;         /* 0110 */
            break;
        case 0x7u:
            vofa_view_mode = VOFA_VIEW_CAM_TRACK;       /* 0111 */
            break;
        case 0x8u:
            vofa_view_mode = VOFA_VIEW_CAR_UART;        /* 1000 */
            break;
        default:
            vofa_view_mode = VOFA_VIEW_ATTITUDE_CTRL;   /* 1001~1111 */
            break;
    }
}

void buzzer_init(void)
{
    pwm_init(BUZZER_PWM_CHANNEL, BUZZER_PWM_FREQ_HZ, 0u);
    buzzer_mode = BUZZER_MODE_OFF;
    buzzer_tick_count = 0u;
    buzzer_write(0u);
}

void buzzer_set_mode(buzzer_mode_enum mode)
{
    buzzer_mode_enum next_mode = BUZZER_MODE_OFF;
    uint32 primask = 0u;

    switch(mode)
    {
        case BUZZER_MODE_ON:
            next_mode = BUZZER_MODE_ON;
            break;
        case BUZZER_MODE_BLINK_2HZ:
            next_mode = BUZZER_MODE_BLINK_2HZ;
            break;
        case BUZZER_MODE_BLINK_1HZ:
            next_mode = BUZZER_MODE_BLINK_1HZ;
            break;
        default:
            next_mode = BUZZER_MODE_OFF;
            break;
    }

    primask = interrupt_global_disable();
    if(next_mode != buzzer_mode)
    {
        buzzer_mode = next_mode;
        buzzer_tick_count = 0u;
        interrupt_global_enable(primask);
        buzzer_write((BUZZER_MODE_OFF == next_mode) ? 0u : 1u);
        return;
    }
    interrupt_global_enable(primask);
}

void buzzer_task_10ms(void)
{
    buzzer_mode_enum current_mode = BUZZER_MODE_OFF;
    uint16 current_tick = 0u;
    uint16 period_ticks = 0u;
    uint8 output_enable = 0u;
    uint32 primask = interrupt_global_disable();

    current_mode = buzzer_mode;
    current_tick = buzzer_tick_count;

    switch(current_mode)
    {
        case BUZZER_MODE_ON:
            buzzer_tick_count = 0u;
            output_enable = 1u;
            break;
        case BUZZER_MODE_BLINK_2HZ:
            current_tick++;
            period_ticks = BUZZER_BLINK_2HZ_PERIOD_TICKS;
            if(current_tick >= period_ticks)
            {
                current_tick = 0u;
            }
            buzzer_tick_count = current_tick;
            output_enable = (current_tick < BUZZER_BLINK_2HZ_HALF_PERIOD_TICKS) ? 1u : 0u;
            break;
        case BUZZER_MODE_BLINK_1HZ:
            current_tick++;
            period_ticks = BUZZER_BLINK_1HZ_PERIOD_TICKS;
            if(current_tick >= period_ticks)
            {
                current_tick = 0u;
            }
            buzzer_tick_count = current_tick;
            output_enable = (current_tick < BUZZER_BLINK_1HZ_HALF_PERIOD_TICKS) ? 1u : 0u;
            break;
        default:
            buzzer_mode = BUZZER_MODE_OFF;
            buzzer_tick_count = 0u;
            output_enable = 0u;
            break;
    }

    interrupt_global_enable(primask);
    buzzer_write(output_enable);
}

void imu660ra_update(int16 gx, int16 gy, int16 gz,
                     int16 ax, int16 ay, int16 az)
{
    float wx = 0.0f;
    float wy = 0.0f;
    float wz = 0.0f;
    float axf = ax * ACC_SCALE;
    float ayf = ay * ACC_SCALE;
    float azf = az * ACC_SCALE;
    float vx = 0.0f;
    float vy = 0.0f;
    float vz = 0.0f;
    float ex = 0.0f;
    float ey = 0.0f;
    float ez = 0.0f;
    float norm = 0.0f;
    float norm_trust = 0.0f;
    float rate_trust = 0.0f;
    float gyro_rate_abs = 0.0f;

    gyro_raw_x_dps = gx * GYRO_SCALE;
    gyro_raw_y_dps = gy * GYRO_SCALE;
    gyro_raw_z_dps = gz * GYRO_SCALE;
    acc_norm_g = sqrtf(axf * axf + ayf * ayf + azf * azf);

    update_gyro_bias(gyro_raw_x_dps, gyro_raw_y_dps, gyro_raw_z_dps, acc_norm_g);

    gyro_ctrl_x_dps = gyro_raw_x_dps - gyro_bias_x_dps;
    gyro_ctrl_y_dps = gyro_raw_y_dps - gyro_bias_y_dps;
    gyro_ctrl_z_dps = gyro_raw_z_dps - gyro_bias_z_dps;

    wx = gyro_ctrl_x_dps * DEG_TO_RAD;
    wy = gyro_ctrl_y_dps * DEG_TO_RAD;
    wz = gyro_ctrl_z_dps * DEG_TO_RAD;

    fusion_gyro_x_rad_s += FUSION_GYRO_LPF_ALPHA * (wx - fusion_gyro_x_rad_s);
    fusion_gyro_y_rad_s += FUSION_GYRO_LPF_ALPHA * (wy - fusion_gyro_y_rad_s);
    fusion_gyro_z_rad_s += FUSION_GYRO_LPF_ALPHA * (wz - fusion_gyro_z_rad_s);

    wx = fusion_gyro_x_rad_s;
    wy = fusion_gyro_y_rad_s;
    wz = fusion_gyro_z_rad_s;

    gyro_rate_abs = fabsf(gyro_ctrl_x_dps);
    if(fabsf(gyro_ctrl_y_dps) > gyro_rate_abs)
    {
        gyro_rate_abs = fabsf(gyro_ctrl_y_dps);
    }
    if(fabsf(gyro_ctrl_z_dps) > gyro_rate_abs)
    {
        gyro_rate_abs = fabsf(gyro_ctrl_z_dps);
    }

    norm_trust = trust_from_error(fabsf(acc_norm_g - 1.0f), ACC_TRUST_NORM_GOOD_G, ACC_TRUST_NORM_BAD_G);
    rate_trust = trust_from_error(gyro_rate_abs, ACC_TRUST_RATE_GOOD_DPS, ACC_TRUST_RATE_BAD_DPS);
    acc_trust = norm_trust * rate_trust;

    if(acc_norm_g > 0.1f)
    {
        axf /= acc_norm_g;
        ayf /= acc_norm_g;
        azf /= acc_norm_g;
        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        ex = ayf * vz - azf * vy;
        ey = azf * vx - axf * vz;
        ez = axf * vy - ayf * vx;
        wx += (MAHONY_KP * acc_trust) * ex;
        wy += (MAHONY_KP * acc_trust) * ey;
        wz += (MAHONY_KP * acc_trust) * ez;
    }
    else
    {
        acc_trust = 0.0f;
    }

    q0 += (-q1 * wx - q2 * wy - q3 * wz) * 0.5f * CONTROL_LOOP_PERIOD_S;
    q1 += ( q0 * wx + q2 * wz - q3 * wy) * 0.5f * CONTROL_LOOP_PERIOD_S;
    q2 += ( q0 * wy - q1 * wz + q3 * wx) * 0.5f * CONTROL_LOOP_PERIOD_S;
    q3 += ( q0 * wz + q1 * wy - q2 * wx) * 0.5f * CONTROL_LOOP_PERIOD_S;

    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if(norm > 0.0f)
    {
        q0 /= norm;
        q1 /= norm;
        q2 /= norm;
        q3 /= norm;
    }

    
    // roll  = (atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG) + adjust_roll - X_get_V;
    // pitch = (asinf(2.0f * (q0 * q2 - q3 * q1)) * RAD_TO_DEG) - adjust_pictch - Y_get_V;

    roll  = (atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG) + adjust_roll - Y_get_P ;
    pitch = (asinf(2.0f * (q0 * q2 - q3 * q1)) * RAD_TO_DEG) +  adjust_pictch  - X_get_P;

    yaw_gyro_update(wz);
}

void yaw_gyro_update(float gyro_z_rad_s)
{
    (void)gyro_z_rad_s;
    if(!yaw_zero_inited)
    {
        yaw = 0.0f;
        return;
    }

    yaw = wrap_pi(quaternion_yaw() + yaw_mag_offset - yaw_zero) * RAD_TO_DEG;
}

void mag_apply_calibration(float *mx, float *my, float *mz)
{
    *mx -= mag_offset.offset_x;
    *my -= mag_offset.offset_y;
    *mz -= mag_offset.offset_z;
    *mx *= mag_scale.scale_x;
    *my *= mag_scale.scale_y;
    *mz *= mag_scale.scale_z;
}

void get_yaw_from_mag_imu(int16 mx, int16 my, int16 mz,
                          float roll_deg, float pitch_deg)
{
    float mx_f = (float)mx;
    float my_f = (float)my;
    float mz_f = (float)mz;
    float roll_r = 0.0f;
    float pitch_r = 0.0f;
    float mx_h = 0.0f;
    float my_h = 0.0f;
    float yaw_mag = 0.0f;
    float fused_yaw = wrap_pi(quaternion_yaw() + yaw_mag_offset);
    float err = 0.0f;
    float mag_norm = 0.0f;
    float tilt_deg = 0.0f;
    float tilt_trust = 0.0f;
    float norm_trust = 0.0f;
    float mag_trust = 0.0f;
    float innovation_trust = 0.0f;
    float gyro_trust = 0.0f;
    float mag_correction_trust = 0.0f;

    mag_apply_calibration(&mx_f, &my_f, &mz_f);
    mag_norm = sqrtf(mx_f * mx_f + my_f * my_f + mz_f * mz_f);
    if((mag_norm_ref <= 0.0f) && (mag_norm > 0.0f))
    {
        mag_norm_ref = mag_norm;
    }

    roll_r = roll_deg * DEG_TO_RAD;
    pitch_r = pitch_deg * DEG_TO_RAD;
    mx_h = mx_f * cosf(pitch_r) + mz_f * sinf(pitch_r);
    my_h = mx_f * sinf(roll_r) * sinf(pitch_r)
         + my_f * cosf(roll_r)
         - mz_f * sinf(roll_r) * cosf(pitch_r);
    yaw_mag = wrap_pi(atan2f(-my_h, mx_h));

    tilt_deg = fabsf(roll_deg);
    if(fabsf(pitch_deg) > tilt_deg)
    {
        tilt_deg = fabsf(pitch_deg);
    }
    tilt_trust = trust_from_error(tilt_deg, YAW_MAG_TILT_GOOD_DEG, YAW_MAG_TILT_BAD_DEG);
    norm_trust = trust_from_error(fabsf((mag_norm_ref > 0.0f) ? ((mag_norm - mag_norm_ref) / mag_norm_ref) : 0.0f),
                                  YAW_MAG_NORM_GOOD_RATIO,
                                  YAW_MAG_NORM_BAD_RATIO);
    mag_trust = tilt_trust * norm_trust;

    if(!yaw_zero_inited)
    {
        yaw_mag_offset = wrap_pi(yaw_mag - quaternion_yaw());
        yaw_zero = wrap_pi(quaternion_yaw() + yaw_mag_offset);
        yaw_zero_inited = 1;
        yaw_mag_deg = 0.0f;
        yaw_err_deg = 0.0f;
    }
    else
    {
        err = wrap_pi(yaw_mag - fused_yaw);
        yaw_err_deg = err * RAD_TO_DEG;
        innovation_trust = trust_from_error(fabsf(yaw_err_deg),
                                            YAW_MAG_ERR_GOOD_DEG,
                                            YAW_MAG_ERR_BAD_DEG);
        gyro_trust = trust_from_error(fabsf(gyro_ctrl_z_dps),
                                      YAW_MAG_GYRO_Z_GOOD_DPS,
                                      YAW_MAG_GYRO_Z_BAD_DPS);
        mag_correction_trust = mag_trust * innovation_trust * gyro_trust;
        if(mag_correction_trust > 0.0f)
        {
            yaw_mag_offset = wrap_pi(yaw_mag_offset + (YAW_MAG_CORRECTION_GAIN * mag_correction_trust) * err);
        }
        yaw_mag_deg = wrap_pi(yaw_mag - yaw_zero) * RAD_TO_DEG;
    }

    yaw_publish();
}
//======================================================================660陀螺仪姿态解算================================================
 
 
//======================================================================无线调参================================================
 
uint8 uart_get_data[64];                                                 // 串口接收环形缓冲区
uint8 fifo_get_data[64];                                                // FIFO读出缓存
uint8  get_data = 0;                                                  // 单字节接收临时变量
uint32 fifo_data_count = 0;                                         // FIFO当前可读字节数
fifo_struct uart_data_fifo;
volatile bool SF0 = 0;
volatile bool SF1 = 0;
volatile bool SF2 = 0;
volatile bool SF4 = 0;
volatile uint16 g_task_motor_ctrl_cnt = 0;
volatile uint16 g_task_wireless_cnt = 0;
volatile uint16 g_task_vofa_cnt = 0;
volatile uint16 g_task_display_cnt = 0;
volatile uint16 g_task_mag_cnt = 0;
volatile uint16 g_task_tof_cnt = 0;
volatile uint16 g_task_xy_hold_cnt = 0;
volatile uint16 g_task_cam_track_cnt = 0;
#define WIRELESS_FRAME_MAX_LEN        (64u)
#define WIRELESS_GAIN_MAX             (500.0f)
#define WIRELESS_TRIM_LIMIT_DEG       (45.0f)
#define WIRELESS_YAW_SETPOINT_LIMIT_DEG (180.0f)
#define WIRELESS_BASE_THROTTLE_MIN    (3000)
#define WIRELESS_BASE_THROTTLE_MAX    (8000)
static uint8 wireless_build_frame[WIRELESS_FRAME_MAX_LEN] = {0};
static uint8 wireless_latest_frame[WIRELESS_FRAME_MAX_LEN] = {0};
static uint8 wireless_build_len = 0;
static uint8 wireless_latest_len = 0;
static volatile uint8 wireless_frame_ready = 0;
static float wireless_clampf(float value, float min_value, float max_value)
{
    if(value < min_value)
    {
        return min_value;
    }
    if(value > max_value)
    {
        return max_value;
    }
    return value;
}
static int16 wireless_clamp_i16(int16 value, int16 min_value, int16 max_value)
{
    if(value < min_value)
    {
        return min_value;
    }
    if(value > max_value)
    {
        return max_value;
    }
    return value;
}
#define WIRELESS_PARAM_FLASH_PAGE     (FLASH_PAGE_NUM - 1u)
#define WIRELESS_PARAM_MAGIC          (0x5750524Du)
#define WIRELESS_PARAM_VERSION        (3u)

typedef struct
{
    uint32 magic;
    uint32 version;
    float pitch_vel_kp;
    float pitch_vel_ki;
    float pitch_vel_kd;
    float roll_vel_kp;
    float roll_vel_ki;
    float roll_vel_kd;
    float yaw_vel_kp;
    float yaw_vel_ki;
    float yaw_vel_kd;
    float yaw_angle_kp;
    float yaw_angle_ki;
    float yaw_angle_kd;
    float roll_angle_kp;
    float roll_angle_ki;
    float roll_angle_kd;
    float pitch_angle_kp;
    float pitch_angle_ki;
    float pitch_angle_kd;
    float adjust_pitch;
    float adjust_roll;
    int32 base_throttle;
    float height_kp;
    float height_ki;
    float height_kd;
    float x_pos_kp;
    float y_pos_kp;
    float x_vel_kp;
    float x_vel_ki;
    float x_vel_kd;
    float y_vel_kp;
    float y_vel_ki;
    float y_vel_kd;
    float x_err2_kp;
    float x_err2_ki;
    float x_err2_kd;
    float y_err2_kp;
    float y_err2_ki;
    float y_err2_kd;
    uint32 checksum;
} wireless_param_store_t;

typedef char wireless_param_store_align_check[(0u == (sizeof(wireless_param_store_t) % sizeof(uint32))) ? 1 : -1];
typedef char wireless_param_store_size_check[(sizeof(wireless_param_store_t) <= FLASH_PAGE_SIZE) ? 1 : -1];

#define WIRELESS_PARAM_STORE_WORDS    ((uint32)(sizeof(wireless_param_store_t) / sizeof(uint32)))

static uint8 wireless_param_flash_ready = 0;

static void wireless_param_flash_init(void)
{
    if(!wireless_param_flash_ready)
    {
        flash_init();
        wireless_param_flash_ready = 1u;
    }
}

static uint32 wireless_param_checksum(const wireless_param_store_t *param)
{
    const uint32 *words = (const uint32 *)param;
    uint32 checksum = 0x13572468u;
    uint32 index = 0;
    for(index = 0; index < (WIRELESS_PARAM_STORE_WORDS - 1u); index++)
    {
        checksum ^= words[index] + 0x9E3779B9u + (checksum << 6) + (checksum >> 2);
    }
    return checksum;
}

static void wireless_param_capture(wireless_param_store_t *param)
{
    memset(param, 0, sizeof(*param));
    param->magic = WIRELESS_PARAM_MAGIC;
    param->version = WIRELESS_PARAM_VERSION;
    param->pitch_vel_kp = Pitch_Vel_PID.Kp;
    param->pitch_vel_ki = Pitch_Vel_PID.Ki;
    param->pitch_vel_kd = Pitch_Vel_PID.Kd;
    param->roll_vel_kp = Roll_Vel_PID.Kp;
    param->roll_vel_ki = Roll_Vel_PID.Ki;
    param->roll_vel_kd = Roll_Vel_PID.Kd;
    param->yaw_vel_kp = Yaw_Vel_PID.Kp;
    param->yaw_vel_ki = Yaw_Vel_PID.Ki;
    param->yaw_vel_kd = Yaw_Vel_PID.Kd;
    param->yaw_angle_kp = Yaw_Angle_PID.Kp;
    param->yaw_angle_ki = Yaw_Angle_PID.Ki;
    param->yaw_angle_kd = Yaw_Angle_PID.Kd;
    param->roll_angle_kp = Roll_Angle_PID.Kp;
    param->roll_angle_ki = Roll_Angle_PID.Ki;
    param->roll_angle_kd = Roll_Angle_PID.Kd;
    param->pitch_angle_kp = Pitch_Angle_PID.Kp;
    param->pitch_angle_ki = Pitch_Angle_PID.Ki;
    param->pitch_angle_kd = Pitch_Angle_PID.Kd;
    param->adjust_pitch = adjust_pictch;
    param->adjust_roll = adjust_roll;
    param->base_throttle = (int32)Base_throttle;
    param->height_kp = Throttle_PID.Kp;
    param->height_ki = Throttle_PID.Ki;
    param->height_kd = Throttle_PID.Kd;
    param->x_pos_kp = X_Pos_PID.Kp;
    param->y_pos_kp = Y_Pos_PID.Kp;
    param->x_vel_kp = X_Vel_PID.Kp;
    param->x_vel_ki = X_Vel_PID.Ki;
    param->x_vel_kd = X_Vel_PID.Kd;
    param->y_vel_kp = Y_Vel_PID.Kp;
    param->y_vel_ki = Y_Vel_PID.Ki;
    param->y_vel_kd = Y_Vel_PID.Kd;
    param->x_err2_kp = X_ERR_2_PID.Kp;
    param->x_err2_ki = X_ERR_2_PID.Ki;
    param->x_err2_kd = X_ERR_2_PID.Kd;
    param->y_err2_kp = Y_ERR_2_PID.Kp;
    param->y_err2_ki = Y_ERR_2_PID.Ki;
    param->y_err2_kd = Y_ERR_2_PID.Kd;
    param->checksum = wireless_param_checksum(param);
}

static void wireless_param_apply(const wireless_param_store_t *param)
{
    Pitch_Vel_PID.Kp = wireless_clampf(param->pitch_vel_kp, 0.0f, WIRELESS_GAIN_MAX);
    Pitch_Vel_PID.Ki = wireless_clampf(param->pitch_vel_ki, 0.0f, WIRELESS_GAIN_MAX);
    Pitch_Vel_PID.Kd = wireless_clampf(param->pitch_vel_kd, 0.0f, WIRELESS_GAIN_MAX);
    Roll_Vel_PID.Kp = wireless_clampf(param->roll_vel_kp, 0.0f, WIRELESS_GAIN_MAX);
    Roll_Vel_PID.Ki = wireless_clampf(param->roll_vel_ki, 0.0f, WIRELESS_GAIN_MAX);
    Roll_Vel_PID.Kd = wireless_clampf(param->roll_vel_kd, 0.0f, WIRELESS_GAIN_MAX);
    Yaw_Vel_PID.Kp = wireless_clampf(param->yaw_vel_kp, 0.0f, WIRELESS_GAIN_MAX);
    Yaw_Vel_PID.Ki = wireless_clampf(param->yaw_vel_ki, 0.0f, WIRELESS_GAIN_MAX);
    Yaw_Vel_PID.Kd = wireless_clampf(param->yaw_vel_kd, 0.0f, WIRELESS_GAIN_MAX);
    Yaw_Angle_PID.Kp = wireless_clampf(param->yaw_angle_kp, 0.0f, WIRELESS_GAIN_MAX);
    Yaw_Angle_PID.Ki = wireless_clampf(param->yaw_angle_ki, 0.0f, WIRELESS_GAIN_MAX);
    Yaw_Angle_PID.Kd = wireless_clampf(param->yaw_angle_kd, 0.0f, WIRELESS_GAIN_MAX);
    Roll_Angle_PID.Kp = wireless_clampf(param->roll_angle_kp, 0.0f, WIRELESS_GAIN_MAX);
    Roll_Angle_PID.Ki = wireless_clampf(param->roll_angle_ki, 0.0f, WIRELESS_GAIN_MAX);
    Roll_Angle_PID.Kd = wireless_clampf(param->roll_angle_kd, 0.0f, WIRELESS_GAIN_MAX);
    Pitch_Angle_PID.Kp = wireless_clampf(param->pitch_angle_kp, 0.0f, WIRELESS_GAIN_MAX);
    Pitch_Angle_PID.Ki = wireless_clampf(param->pitch_angle_ki, 0.0f, WIRELESS_GAIN_MAX);
    Pitch_Angle_PID.Kd = wireless_clampf(param->pitch_angle_kd, 0.0f, WIRELESS_GAIN_MAX);
    adjust_pictch = wireless_clampf(param->adjust_pitch, -WIRELESS_TRIM_LIMIT_DEG, WIRELESS_TRIM_LIMIT_DEG);
    adjust_roll = wireless_clampf(param->adjust_roll, -WIRELESS_TRIM_LIMIT_DEG, WIRELESS_TRIM_LIMIT_DEG);
    Base_throttle = wireless_clamp_i16((int16)param->base_throttle,
                                       WIRELESS_BASE_THROTTLE_MIN,
                                       WIRELESS_BASE_THROTTLE_MAX);
    Throttle_PID.Kp = wireless_clampf(param->height_kp, 0.0f, WIRELESS_GAIN_MAX);
    Throttle_PID.Ki = wireless_clampf(param->height_ki, 0.0f, WIRELESS_GAIN_MAX);
    Throttle_PID.Kd = wireless_clampf(param->height_kd, 0.0f, WIRELESS_GAIN_MAX);
    X_Pos_PID.Kp = wireless_clampf(param->x_pos_kp, 0.0f, WIRELESS_GAIN_MAX);
    Y_Pos_PID.Kp = wireless_clampf(param->y_pos_kp, 0.0f, WIRELESS_GAIN_MAX);
    X_Vel_PID.Kp = wireless_clampf(param->x_vel_kp, 0.0f, WIRELESS_GAIN_MAX);
    X_Vel_PID.Ki = wireless_clampf(param->x_vel_ki, 0.0f, WIRELESS_GAIN_MAX);
    X_Vel_PID.Kd = wireless_clampf(param->x_vel_kd, 0.0f, WIRELESS_GAIN_MAX);
    Y_Vel_PID.Kp = wireless_clampf(param->y_vel_kp, 0.0f, WIRELESS_GAIN_MAX);
    Y_Vel_PID.Ki = wireless_clampf(param->y_vel_ki, 0.0f, WIRELESS_GAIN_MAX);
    Y_Vel_PID.Kd = wireless_clampf(param->y_vel_kd, 0.0f, WIRELESS_GAIN_MAX);
    X_ERR_2_PID.Kp = wireless_clampf(param->x_err2_kp, 0.0f, WIRELESS_GAIN_MAX);
    X_ERR_2_PID.Ki = wireless_clampf(param->x_err2_ki, 0.0f, WIRELESS_GAIN_MAX);
    X_ERR_2_PID.Kd = wireless_clampf(param->x_err2_kd, 0.0f, WIRELESS_GAIN_MAX);
    Y_ERR_2_PID.Kp = wireless_clampf(param->y_err2_kp, 0.0f, WIRELESS_GAIN_MAX);
    Y_ERR_2_PID.Ki = wireless_clampf(param->y_err2_ki, 0.0f, WIRELESS_GAIN_MAX);
    Y_ERR_2_PID.Kd = wireless_clampf(param->y_err2_kd, 0.0f, WIRELESS_GAIN_MAX);
}

static uint8 wireless_param_store_valid(const wireless_param_store_t *param)
{
    if((WIRELESS_PARAM_MAGIC != param->magic) ||
       (WIRELESS_PARAM_VERSION != param->version))
    {
        return 0;
    }
    return (param->checksum == wireless_param_checksum(param)) ? 1u : 0u;
}

static uint8 wireless_param_save(void)
{
    wireless_param_store_t param = {0};
    wireless_param_capture(&param);
    wireless_param_flash_init();
    memset(flash_union_buffer, 0xFF, sizeof(flash_union_buffer));
    memcpy(flash_union_buffer, &param, sizeof(param));
    flash_write_page_from_buffer(0, WIRELESS_PARAM_FLASH_PAGE, WIRELESS_PARAM_STORE_WORDS);
    return 1u;
}

void wireless_param_load(void)
{
    wireless_param_store_t param = {0};
    wireless_param_flash_init();
    if(0 == flash_check(0, WIRELESS_PARAM_FLASH_PAGE))
    {
        return;
    }
    flash_read_page_to_buffer(0, WIRELESS_PARAM_FLASH_PAGE, WIRELESS_PARAM_STORE_WORDS);
    memcpy(&param, flash_union_buffer, sizeof(param));
    if(!wireless_param_store_valid(&param))
    {
        return;
    }
    wireless_param_apply(&param);
}

static void wireless_store_byte(uint8 byte)
{
    uint8 i = 0;
    if(('\r' == byte) || ('\n' == byte))
    {
        return;
    }
    if(wireless_build_len >= (WIRELESS_FRAME_MAX_LEN - 1u))
    {
        wireless_build_len = 0;
    }
    wireless_build_frame[wireless_build_len++] = byte;
    if('!' == byte)
    {
        for(i = 0; i < wireless_build_len; i++)
        {
            wireless_latest_frame[i] = wireless_build_frame[i];
        }
        wireless_latest_frame[wireless_build_len] = 0;
        wireless_latest_len = wireless_build_len;
        wireless_frame_ready = 1;
        wireless_build_len = 0;
    }
}
static uint8 wireless_consume_frame(uint8 *frame, uint8 *frame_len)
{
    uint8 i = 0;
    uint8 local_len = 0;
    uint8 has_frame = 0;
    uint32 primask = interrupt_global_disable();
    if(wireless_frame_ready)
    {
        local_len = wireless_latest_len;
        for(i = 0; i < local_len; i++)
        {
            frame[i] = wireless_latest_frame[i];
        }
        frame[local_len] = 0;
        wireless_frame_ready = 0;
        has_frame = 1;
    }
    interrupt_global_enable(primask);
    if(has_frame && (NULL != frame_len))
    {
        *frame_len = local_len;
    }
    return has_frame;
}
static uint8 wireless_parse_frame_value(const uint8 *frame, uint8 frame_len, float *value)
{
    char number_buf[24] = {0};
    uint8 index = 0;
    uint8 number_len = 0;
    uint8 dot_seen = 0;
    uint8 digit_seen = 0;
    if((NULL == frame) || (NULL == value))
    {
        return 0;
    }
    if((frame_len < 5u) || ('=' != frame[2]) || ('!' != frame[frame_len - 1u]))
    {
        return 0;
    }
    for(index = 3; index < (frame_len - 1u); index++)
    {
        uint8 ch = frame[index];
        if((0u == number_len) && (('-' == ch) || ('+' == ch)))
        {
            number_buf[number_len++] = (char)ch;
            continue;
        }
        if('.' == ch)
        {
            if(dot_seen)
            {
                return 0;
            }
            dot_seen = 1;
            number_buf[number_len++] = (char)ch;
            continue;
        }
        if((ch < '0') || (ch > '9'))
        {
            return 0;
        }
        if(number_len >= (sizeof(number_buf) - 1u))
        {
            return 0;
        }
        digit_seen = 1;
        number_buf[number_len++] = (char)ch;
    }
    if(!digit_seen)
    {
        return 0;
    }
    *value = (float)func_str_to_double(number_buf);
    return 1;
}
void Init_uart(void)
{
      fifo_init(&uart_data_fifo, FIFO_DATA_8BIT, uart_get_data, 64); // 初始化接收FIFO
     uart_rx_interrupt(WIRELESS_UART_INDEX, 1);                   // 开启无线串口接收中断
}
 
void WIRELESS_UART_Send(void)
{
    fifo_data_count = fifo_used(&uart_data_fifo);                           // 查询FIFO可读长度
            if(fifo_data_count != 0)                                                // 有新数据则转发
            {
                fifo_read_buffer(&uart_data_fifo, fifo_get_data, &fifo_data_count, FIFO_READ_AND_CLEAN);    // 读出并清空FIFO
                uart_write_string(WIRELESS_UART_INDEX, "\r\nUART get data:");                // 打印调试前缀
                uart_write_buffer(WIRELESS_UART_INDEX, fifo_get_data, fifo_data_count);      // 回传收到的数据
            }
}
 
void uart_rx_interrupt_handler (void)
{
    if(uart_query_byte(WIRELESS_UART_INDEX, &get_data))
    {
        fifo_write_buffer(&uart_data_fifo, &get_data, 1);
        wireless_store_byte(get_data);
    }
}
/**
 * @brief 无线串口参数调整函数
 *        根据两字节命令头和解析数值，在线修改对应控制参数
 */
void WIRELESS_UART_Adjust(void)
{
    uint8 frame[WIRELESS_FRAME_MAX_LEN] = {0};
    uint8 frame_len = 0;
    float data_Get = 0.0f;
    if(!wireless_consume_frame(frame, &frame_len))
    {
        return;
    }
    if(!wireless_parse_frame_value(frame, frame_len, &data_Get))
    {
        return;
    }
    if(frame[0] == 'S' && frame[1] == '0')
    {
        SF0 = (data_Get != 0.0f);
    }
    else if(frame[0] == 'S' && frame[1] == '1')
    {
        SF1 = (data_Get != 0.0f);
    }
    else if(frame[0] == 'S' && frame[1] == '2')
    {
        SF2 = (data_Get != 0.0f);
    }
    else if(frame[0] == 'S' && frame[1] == '4')
    {
        SF4 = (data_Get != 0.0f);
    }
    else if(frame[0] == 'S' && frame[1] == 'V')
    {
        if(1.0f == data_Get)
        {
            wireless_param_save();
        }
    }
    else if(frame[0] == 'T' && frame[1] == 'v')
    {
        vofa_view_mode = (uint8)wireless_clamp_i16((int16)data_Get,
                                                   VOFA_VIEW_ATTITUDE_CTRL,
                                                   VOFA_VIEW_CAR_UART);
    }
    else if(frame[0] == 'P' && frame[1] == 'p')
    {
        Pitch_Vel_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'P' && frame[1] == 'i')
    {
        Pitch_Vel_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'P' && frame[1] == 'd')
    {
        Pitch_Vel_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'R' && frame[1] == 'p')
    {
        Roll_Vel_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'R' && frame[1] == 'i')
    {
        Roll_Vel_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'R' && frame[1] == 'd')
    {
        Roll_Vel_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'Y' && frame[1] == 'p')
    {
        Yaw_Vel_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'Y' && frame[1] == 'i')
    {
        Yaw_Vel_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'Y' && frame[1] == 'd')
    {
        Yaw_Vel_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'C' && frame[1] == 'p')
    {
        Yaw_Angle_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'C' && frame[1] == 'i')
    {
        Yaw_Angle_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'C' && frame[1] == 'd')
    {
        Yaw_Angle_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'A' && frame[1] == 'p')
    {
        Roll_Angle_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'A' && frame[1] == 'i')
    {
        Roll_Angle_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'A' && frame[1] == 'd')
    {
        Roll_Angle_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'B' && frame[1] == 'p')
    {
        Pitch_Angle_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'B' && frame[1] == 'i')
    {
        Pitch_Angle_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'B' && frame[1] == 'd')
    {
        Pitch_Angle_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }


    else if(frame[0] == 'H' && frame[1] == 'p')
    {
        Throttle_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'H' && frame[1] == 'i')
    {
        Throttle_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'H' && frame[1] == 'd')
    {
        Throttle_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    
    else if(frame[0] == 'L' && frame[1] == 'x')
    {
        X_Pos_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'L' && frame[1] == 'y')
    {
        Y_Pos_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'V' && frame[1] == 'x')
    {
        X_Vel_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'I' && frame[1] == 'x')
    {
        X_Vel_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'D' && frame[1] == 'x')
    {
        X_Vel_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'V' && frame[1] == 'y')
    {
        Y_Vel_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'I' && frame[1] == 'y')
    {
        Y_Vel_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'D' && frame[1] == 'y')
    {
        Y_Vel_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    // X_ERR_2_PID tuning: Xp/Xi/Xd
    else if(frame[0] == 'X' && frame[1] == 'p')
    {
        X_ERR_2_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'X' && frame[1] == 'i')
    {
        X_ERR_2_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'X' && frame[1] == 'd')
    {
        X_ERR_2_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    // Y_ERR_2_PID tuning: Zp/Zi/Zd
    else if(frame[0] == 'Z' && frame[1] == 'p')
    {
        Y_ERR_2_PID.Kp = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'Z' && frame[1] == 'i')
    {
        Y_ERR_2_PID.Ki = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'Z' && frame[1] == 'd')
    {
        Y_ERR_2_PID.Kd = wireless_clampf(data_Get, 0.0f, WIRELESS_GAIN_MAX);
    }
    else if(frame[0] == 'Q' && frame[1] == 's')
    {
        pitch_setpoint = wireless_clampf(data_Get, -WIRELESS_TRIM_LIMIT_DEG, WIRELESS_TRIM_LIMIT_DEG);
    }
    else if(frame[0] == 'R' && frame[1] == 's')
    {
        roll_setpoint = wireless_clampf(data_Get, -WIRELESS_TRIM_LIMIT_DEG, WIRELESS_TRIM_LIMIT_DEG);
    }
    else if(frame[0] == 'Y' && frame[1] == 's')
    {
        yaw_setpoint = wireless_clampf(data_Get,
                                       -WIRELESS_YAW_SETPOINT_LIMIT_DEG,
                                       WIRELESS_YAW_SETPOINT_LIMIT_DEG);
    }
    else if(frame[0] == 'P' && frame[1] == 'A')
    {
        adjust_pictch = wireless_clampf(data_Get, -WIRELESS_TRIM_LIMIT_DEG, WIRELESS_TRIM_LIMIT_DEG);
    }
    else if(frame[0] == 'R' && frame[1] == 'A')
    {
        adjust_roll = wireless_clampf(data_Get, -WIRELESS_TRIM_LIMIT_DEG, WIRELESS_TRIM_LIMIT_DEG);
    }
    else if(frame[0] == 'B' && frame[1] == 't')
    {
        Base_throttle = wireless_clamp_i16((int16)(data_Get * 10.0f),
                                           WIRELESS_BASE_THROTTLE_MIN,
                                           WIRELESS_BASE_THROTTLE_MAX);
    }
}
//======================================================================无线调参================================================
 
