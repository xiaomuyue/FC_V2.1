
#ifndef CODE_PID_CONTROL_H_
#define CODE_PID_CONTROL_H_

#include "zf_common_headfile.h"

#define DIR_B_LEFT    (-1) //
#define DIR_F_RIGHT   (-1)
#define DIR_B_RIGHT   (+1)//
#define DIR_F_LEFT    (+1)

extern int16 F_left_control ;
extern int16 F_right_control ;
extern int16 B_left_control ;
extern int16 B_right_control ;

extern volatile int16 Base_throttle ; 
extern volatile int16 throttle_out;
extern volatile int16 altitude_setpoint_mm;
extern volatile int16 altitude_meas_mm;
extern volatile int16 flow_height_mm;

extern volatile float roll_rate_ref ;
extern volatile float pitch_rate_ref ;
extern volatile float pitch_out   ;
extern volatile float roll_out ;
extern volatile float yaw_out ;

extern volatile float pitch_setpoint ;
extern volatile float roll_setpoint ;
extern volatile float yaw_setpoint ;
extern volatile float yaw_rate_ref ;

extern volatile float gyro_x_f ;
extern volatile float gyro_y_f ;
extern volatile float gyro_z_f ;
extern volatile uint8 pmw3901_ready;
extern volatile uint8 flight_fsm_state;
extern volatile uint8 search_sub_state;
extern volatile float track_vx_cmd_dbg;
extern volatile float track_vy_cmd_dbg;
extern volatile float center_vx_cmd_dbg;
extern volatile float center_vy_cmd_dbg;
extern volatile float uart_world_x_m_dbg;
extern volatile float uart_world_y_m_dbg;
extern volatile uint8 uart_world_coord_valid_dbg;


typedef struct {
    float alpha;
    float out;
} LPF_TypeDef; // 一阶低通滤波器
typedef struct
{
    float fc;     // 截止频率
    float dt;

    float alpha;

    float y1;     // 第一级输出
    float y2;     // 第二级输出
} LPF2_t;

extern LPF_TypeDef gyro_x_lpf;
extern LPF_TypeDef gyro_y_lpf;
extern LPF_TypeDef gyro_z_lpf;

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float setpoint;   // 目标值
    float feedback;   // 反馈值
    float error;      // 当前误差
    float error_prev; // 上一次误差
    float integral;   // 积分项
    float derivative; // 微分项
    float derivative_filtered; // 滤波后的微分项
    float output;     // 输出值
    float output_limit; // 输出限幅
    float integral_limit; // 积分限幅（防止积分饱和）
    float dt; // 控制周期
    float last_feedback; // 上一次反馈值
} PID_TypeDef;
typedef enum
{
    FLIGHT_FSM_INIT_HOLD = 0,
    FLIGHT_FSM_TARGET_TRACK,
    FLIGHT_FSM_SEARCH_LIGHT,
    FLIGHT_FSM_STOP_HOLD,
} Flight_Fsm_State_t;
typedef enum
{
    SEARCH_SUB_RETURN_CENTER = 0,
    SEARCH_SUB_SPIN_SEARCH,
} Search_Sub_State_t;
// ===== 位置保持状态 =====
typedef struct
{
    float forward_accel_mps2;    // body-forward accel (m/s^2)
    float right_accel_mps2;      // body-right accel (m/s^2)

    float forward_vel_mps;       // body-forward velocity (m/s)
    float right_vel_mps;         // body-right velocity (m/s)
    float world_x_m;             // anchored world-frame X displacement (m)
    float world_y_m;             // anchored world-frame Y displacement (m)

    float forward_vel_prev_mps;
    float right_vel_prev_mps;
} XY_State_t;
typedef struct
{
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    int16 altitude_mm;
    int16 delta_x;
    int16 delta_y;
    uint8 squal;
    uint8 valid_samples;
    uint8 ready;
    uint8 enable_hold;
} XY_Hold_Snapshot_t;
extern PID_TypeDef X_Pos_PID;
extern PID_TypeDef Y_Pos_PID;
extern PID_TypeDef X_Vel_PID;
extern PID_TypeDef Y_Vel_PID;
extern PID_TypeDef X_ERR_2_PID;
extern PID_TypeDef Y_ERR_2_PID;

extern XY_State_t xy_state;

void XY_Hold_Update_5ms(const XY_Hold_Snapshot_t *snapshot);
void XY_Hold_Reset(void);
extern PID_TypeDef Roll_Angle_PID ;
extern PID_TypeDef Pitch_Angle_PID ;
extern PID_TypeDef Yaw_Angle_PID ;

extern PID_TypeDef Roll_Vel_PID ;
extern PID_TypeDef Pitch_Vel_PID ;
extern PID_TypeDef Yaw_Vel_PID ;
extern PID_TypeDef Throttle_PID ;

extern float X_get_V ;
extern float Y_get_V  ;
extern float error_x ;
extern float error_y ;
extern float X_get_P ;
extern float Y_get_P ;

void control_PID_Init (void);

void PID_Reset(PID_TypeDef *pid);
float PID_Get(PID_TypeDef *pid, float ref, float fdb);
float LPF_Update(LPF_TypeDef *lpf, float input);
void Gyro_Filter_Reset(void);
void Gyro_Filter_Update(float gx, float gy, float gz);
float yaw_rate_reference_update(float yaw_target_deg, float yaw_deg);
void Motor_Control_Update(void);
void Altitude_Hold_Update(void);



#endif




