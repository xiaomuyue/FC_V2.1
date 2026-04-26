#ifndef _MYfunction_h_
#define _MYfunction_h_

#include "zf_common_typedef.h"

#define CONTROL_LOOP_PERIOD_MS    (2u)
#define CONTROL_LOOP_PERIOD_S     (0.002f)
#define ALTITUDE_HOLD_TARGET_MM   (1300)

//======================================================================660陀螺仪磁力计解算================================================
extern volatile float yaw;    // 偏航角
extern volatile float pitch;  // 俯仰角
extern volatile float roll;   // 横滚角
extern volatile float adjust_pictch;
extern volatile float adjust_roll;
extern volatile float acc_norm_g;
extern volatile float acc_trust;
extern volatile float gyro_raw_x_dps;
extern volatile float gyro_raw_y_dps;
extern volatile float gyro_raw_z_dps;
extern volatile float gyro_bias_x_dps;
extern volatile float gyro_bias_y_dps;
extern volatile float gyro_bias_z_dps;
extern volatile float gyro_ctrl_x_dps;
extern volatile float gyro_ctrl_y_dps;
extern volatile float gyro_ctrl_z_dps;
extern volatile float yaw_mag_deg;
extern volatile float yaw_err_deg;

typedef enum
{
    VOFA_VIEW_ATTITUDE_CTRL = 0,
    VOFA_VIEW_ALT_FLOW,
    VOFA_VIEW_GYRO_MOTOR,
    VOFA_VIEW_GYRO_RATE,
    VOFA_VIEW_MAG_DIAG,
    VOFA_VIEW_XY_ATT_TUNE,
    VOFA_VIEW_MAG_CAL,
    VOFA_VIEW_CAM_TRACK,
    VOFA_VIEW_CAR_UART,
} vofa_view_mode_enum;

extern volatile uint8 vofa_view_mode;
void vofa_dip_switch_init(void);
void vofa_view_mode_refresh_from_dip(void);

typedef enum
{
    BUZZER_MODE_OFF = 0,
    BUZZER_MODE_ON,
    BUZZER_MODE_BLINK_2HZ,
    BUZZER_MODE_BLINK_1HZ,
} buzzer_mode_enum;

void buzzer_init(void);
void buzzer_set_mode(buzzer_mode_enum mode);
void buzzer_task_10ms(void);

typedef struct
{
    float offset_x;
    float offset_y;
    float offset_z;
} MagHardIron_t;

typedef struct
{
    float scale_x;
    float scale_y;
    float scale_z;
} MagSoftIron_t;

void imu660ra_update(int16 gyro_x, int16 gyro_y, int16 gyro_z,int16 acc_x, int16 acc_y, int16 acc_z);
void yaw_gyro_update(float gyro_z_rad_s);

//void get_yaw_from_mag_imu(int16_t mx, int16_t my, int16_t mz,int16_t ax, int16_t ay, int16_t az);
void get_yaw_from_mag_imu(int16 mx, int16 my, int16 mz,float roll_deg, float pitch_deg);
//======================================================================660陀螺仪磁力计解算================================================

//======================================================================无线调参================================================
extern volatile bool  SF0;
extern volatile bool  SF1;
extern volatile bool  SF2;
extern volatile bool  SF4;
void Init_uart(void);
void uart_rx_interrupt_handler (void);
void WIRELESS_UART_Send(void);
void WIRELESS_UART_Adjust(void);
void wireless_param_load(void);

extern volatile uint16 g_task_motor_ctrl_cnt;
extern volatile uint16 g_task_wireless_cnt;
extern volatile uint16 g_task_vofa_cnt;
extern volatile uint16 g_task_display_cnt;
extern volatile uint16 g_task_mag_cnt;
extern volatile uint16 g_task_tof_cnt;
extern volatile uint16 g_task_xy_hold_cnt;
extern volatile uint16 g_task_cam_track_cnt;
//======================================================================无线调参================================================

#endif
