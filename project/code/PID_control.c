#include "zf_common_headfile.h"
#define MOTOR_MIN 3000
#define MOTOR_MAX 8000
#define LIMIT(x,min,max) \
    do { if ((x) < (min)) (x) = (min); \
         else if ((x) > (max)) (x) = (max); } while(0)
#define FLOW_LOOP_DT                 (0.010f)
#define FLOW_WINDOW_SAMPLE_COUNT     (5u)
#define FLOW_DEG_TO_RAD              (0.0174532925f)
#define FLOW_MIN_SQUAL               (20)
#define FLOW_MIN_ALT_MM              (80)
#define FLOW_MAX_ALT_MM              (3000)
#define FLOW_MISS_MAX_COUNT          (8)
#define FLOW_RAD_PER_COUNT           (0.0020f)
#define FLOW_DELTA_DEADBAND_COUNTS   (2)
#define FLOW_VEL_MEAS_LPF_ALPHA      (0.09f)
#define FLOW_VEL_REF_LPF_ALPHA       (0.12f)
#define FLOW_VEL_DAMP_NO_MEAS        (0.66f)
#define FLOW_POS_LIMIT_M             (3.0f)
#define FLOW_CMD_LIMIT_DEG           (8.5f)
#define FLOW_CMD_SLEW_STEP_DEG       (0.45f)
#define FLOW_TILT_RESET_DEG          (35.0f)
#define FLOW_TILT_RESET_RAD          (FLOW_TILT_RESET_DEG * FLOW_DEG_TO_RAD)
#define TRACK_NEAR_X_ENTER_V_MPS    (0.25f)
#define TRACK_NEAR_X_EXIT_V_MPS     (0.40f)
#define TRACK_NEAR_Y_ENTER_V_MPS    (0.25f)
#define TRACK_NEAR_Y_EXIT_V_MPS     (0.40f)
#define SEARCH_CENTER_X_M           (3.0f)
#define SEARCH_CENTER_Y_M           (0.0f)
#define SEARCH_CENTER_ENTER_ERR_M   (0.20f)
#define SEARCH_CENTER_EXIT_ERR_M    (0.35f)
#define INIT_HOLD_TIMEOUT_TICKS     (500u)
#define YAW_CAR_ALIGN_CENTER_DEG    (90.0f)
// 视觉链路当前输出的车头角与机体同向目标相差 180 度，这里在控制侧补偿回来。
#define YAW_CAR_ALIGN_HEADING_OFFSET_DEG (180.0f)
// 对齐环路带宽要明显低于偏航 PID 与车头滤波的带宽，避免在车方向附近震荡。
#define YAW_CAR_ALIGN_GAIN          (0.020f)
// 单步对齐速率上限：0.30°/10ms ≈ 30°/s，配合较低增益避免冲过对齐目标。
#define YAW_CAR_ALIGN_STEP_LIMIT_DEG (0.30f)
// 软死区抑制 int16 量化噪声引起的小幅抖动；±1.5° 内不再修正 yaw_setpoint。
#define YAW_CAR_ALIGN_DEADBAND_DEG   (1.5f)
#define TRACK_VX_PIXEL_TO_VEL_GAIN  (0.035f)
#define TRACK_VY_PIXEL_TO_VEL_GAIN  (0.055f)
// 限幅必须 ≥ 期望最大车速，否则飞机被硬封顶在该值，永远追不上更快的车。
#define TRACK_CMD_LIMIT_MPS         (3.5f)
// 像素误差积分增益：补偿"匀速车造成的稳态尾随像素误差"。Ki/Kp ≈ 0.10 给慢慢消除尾随。
// 数值偏小是为了"在车上方"零误差工况下，I 不会把检测噪声慢慢累积成姿态偏置。
#define TRACK_VX_PIXEL_INT_GAIN     (0.004f)
#define TRACK_VY_PIXEL_INT_GAIN     (0.006f)
// I 项最大贡献：限制 I 单独输出的速度，避免大误差/失联引起的积分饱和过冲。
#define TRACK_INT_LIMIT_MPS         (0.4f)
// 视觉失联时积分衰减系数：每 10ms 保留 90%，约 0.1 秒时间常数，避免重新看到车后留过期偏置。
#define TRACK_INT_DECAY             (0.90f)
// 像素误差软死区：相机检测有 ±2-5 px 抖动，零误差附近会被高增益放大成姿态高频抖。
// 死区内 eff_error = 0；超出后用 (error - 死区) 做比例，保证大误差段连续可微、跟车响应不变。
#define TRACK_PIXEL_DEADBAND_X      (4.0f)
#define TRACK_PIXEL_DEADBAND_Y      (3.0f)
// PMW3901安装方向映射：默认 body_forward <- delta_y, body_right <- delta_x
#define FLOW_FWD_SIGN                (+1.0f)
#define FLOW_RIGHT_SIGN              (+1.0f)
// 位置环输出映射到姿态设定的符号，如方向不对可在此处调整
#define FLOW_PITCH_SIGN              (-1.0f)
#define FLOW_ROLL_SIGN               (+1.0f)
#define GYRO_MEDIAN3_ENABLE          (1)
#define GYRO_LPF_ALPHA_SLOW          (0.15f)
#define GYRO_LPF_ALPHA_FAST          (0.72f)
#define GYRO_LPF_FAST_ERR_TH         (35.0f)
#define GYRO_NOTCH_ENABLE            (1)
#define GYRO_NOTCH_CENTER_HZ         (70.0f)
#define GYRO_NOTCH_Q                 (4.0f)
#define PID_D_LPF_ALPHA              (0.70f)
#define YAW_HOLD_RATE_LIMIT_DPS      (90.0f)
#define TOF_MISS_FAULT_COUNT         (5u)
  
int16 F_left_control = 0 ;
int16 F_right_control = 0 ;
int16 B_left_control  = 0;
int16 B_right_control =  0;

volatile int16 Base_throttle =6100;
int16 Base_T = 5700;
volatile int16 throttle_out = 0;
volatile int16 altitude_setpoint_mm = ALTITUDE_HOLD_TARGET_MM;
volatile int16 altitude_meas_mm = ALTITUDE_HOLD_TARGET_MM;
volatile int16 flow_height_mm = 0;
volatile float roll_rate_ref = 0.0f;
volatile float pitch_rate_ref = 0.0f;
volatile float pitch_out = 0.0f;
volatile float roll_out = 0.0f;
volatile float yaw_out = 0.0f;
volatile float pitch_setpoint = 0.0f;
volatile float roll_setpoint = 0.0f;
volatile float yaw_setpoint = 0.0f;
volatile float yaw_rate_ref = 0.0f;
volatile float yaw_hold_target = 0.0f;
 volatile float gyro_x_f = 0.0f;
 volatile float gyro_y_f = 0.0f;
 volatile float gyro_z_f = 0.0f;
PID_TypeDef Roll_Angle_PID ;
PID_TypeDef Pitch_Angle_PID ;
PID_TypeDef Yaw_Angle_PID ;
PID_TypeDef Roll_Vel_PID ;
PID_TypeDef Pitch_Vel_PID ;
PID_TypeDef Yaw_Vel_PID ;
PID_TypeDef Throttle_PID ;
PID_TypeDef X_Pos_PID ;
PID_TypeDef Y_Pos_PID ;
PID_TypeDef X_Vel_PID ;
PID_TypeDef Y_Vel_PID ;
PID_TypeDef X_ERR_2_PID ;
PID_TypeDef Y_ERR_2_PID ;
XY_State_t xy_state;
volatile uint8 pmw3901_ready = 0;
volatile uint8 flight_fsm_state = FLIGHT_FSM_INIT_HOLD;
volatile uint8 search_sub_state = SEARCH_SUB_RETURN_CENTER;
volatile float track_vx_cmd_dbg = 0.0f;
volatile float track_vy_cmd_dbg = 0.0f;
volatile float center_vx_cmd_dbg = 0.0f;
volatile float center_vy_cmd_dbg = 0.0f;
volatile float uart_world_x_m_dbg = 0.0f;
volatile float uart_world_y_m_dbg = 0.0f;
volatile uint8 uart_world_coord_valid_dbg = 0u;
static uint8 target_track_near_light = 0u;
// 跟车 P-I 控制器的像素误差积分器（单位：px·s），P 部分仍由 TRACK_V*_PIXEL_TO_VEL_GAIN 直接乘像素误差。
static float track_err_x_int = 0.0f;
static float track_err_y_int = 0.0f;
static float yaw_wrap_error_deg(float target_deg, float current_deg);
static float PID_Get_Yaw_Angle(PID_TypeDef *pid, float ref_deg, float fdb_deg);
static int16 flow_deadzone_i16(int16 value, int16 threshold);
static float flow_slew_limit(float target, float current, float step_limit);
typedef struct
{
    float track_vx_cmd;
    float track_vy_cmd;
    float world_yaw_rad;
    uint8 vision_ok;
    uint8 car_vision_ok;
    uint8 near_light_enter;
    uint8 near_light_exit;
    uint8 center_enter;
    uint8 center_exit;
} XY_Flight_Fsm_Input_t;
typedef struct
{
    float x_get_v;
    float y_get_v;
    buzzer_mode_enum target_buzzer_mode;
} XY_Flight_Fsm_Output_t;
static void xy_flight_fsm_update(const XY_Flight_Fsm_Input_t *fsm_input,
                                 XY_Flight_Fsm_Output_t *fsm_output);
void PID_Reset(PID_TypeDef *pid)
{
    pid->error = 0;
    pid->error_prev = 0;
    pid->integral = 0;
    pid->derivative = 0;
    pid->derivative_filtered = 0;
    pid->output = 0;
}
static void PID_Reset_init(void){
  PID_Reset(&Roll_Angle_PID);
  PID_Reset(&Pitch_Angle_PID);
  PID_Reset(&Yaw_Angle_PID);
  PID_Reset(&Roll_Vel_PID);
  PID_Reset(&Pitch_Vel_PID);
  PID_Reset(&Yaw_Vel_PID);
  PID_Reset(&Throttle_PID);
  PID_Reset(&X_Pos_PID);
  PID_Reset(&Y_Pos_PID);
  PID_Reset(&X_Vel_PID);
  PID_Reset(&Y_Vel_PID);
  PID_Reset(&X_ERR_2_PID);
  PID_Reset(&Y_ERR_2_PID);
}
void control_PID_Init (){
  
    PID_Reset_init();
    Roll_Angle_PID.dt  = CONTROL_LOOP_PERIOD_S;
    Pitch_Angle_PID.dt = CONTROL_LOOP_PERIOD_S;
    Yaw_Angle_PID.dt   = CONTROL_LOOP_PERIOD_S;
    Roll_Vel_PID.dt  = CONTROL_LOOP_PERIOD_S;
    Pitch_Vel_PID.dt = CONTROL_LOOP_PERIOD_S;
    Yaw_Vel_PID.dt   = CONTROL_LOOP_PERIOD_S;
    X_ERR_2_PID.dt = CONTROL_LOOP_PERIOD_S;
    Y_ERR_2_PID.dt = CONTROL_LOOP_PERIOD_S;
    // ===== Roll Angle =====
    Roll_Angle_PID.Kp = 12.5f;
    Roll_Angle_PID.Ki = 0.0f;
    Roll_Angle_PID.Kd = 0.045f;
    Roll_Angle_PID.output_limit = 1500.0f;
    Roll_Angle_PID.integral_limit = 0.0f;
    // ===== Roll Rate =====
    Roll_Vel_PID.Kp = 9.8f;
    Roll_Vel_PID.Ki = 0.02f;     
    Roll_Vel_PID.Kd = 0.42f;
    Roll_Vel_PID.output_limit = 2000.0f;
    Roll_Vel_PID.integral_limit = 300.0f;
    // ===== Pitch Angle =====
    Pitch_Angle_PID.Kp = 12.5f;
    Pitch_Angle_PID.Ki = 0.00f;
    Pitch_Angle_PID.Kd = 0.045f;
    Pitch_Angle_PID.output_limit = 1500.0f;
    Pitch_Angle_PID.integral_limit = 0.0f;
    // ===== Pitch Rate =====
    Pitch_Vel_PID.Kp = 9.8f;
    Pitch_Vel_PID.Ki = 0.02f;
    Pitch_Vel_PID.Kd = 0.42f;
    Pitch_Vel_PID.output_limit = 2000.0f;
    Pitch_Vel_PID.integral_limit = 300.0f;
    // ===== Yaw Rate =====
    Yaw_Vel_PID.Kp = 5.15f;
    Yaw_Vel_PID.Ki = 0.0f;
    Yaw_Vel_PID.Kd = 0.396f;
    Yaw_Vel_PID.output_limit = 1000.0f;
    Yaw_Vel_PID.integral_limit = 200.0f;
    // ===== Yaw Angle Hold =====
    Yaw_Angle_PID.Kp = 28.984f;
    Yaw_Angle_PID.Ki = 8.06f;
    Yaw_Angle_PID.Kd = 0.0f;
    Yaw_Angle_PID.output_limit = YAW_HOLD_RATE_LIMIT_DPS;
    Yaw_Angle_PID.integral_limit = 45.0f;
    yaw_rate_ref = 0.0f;
    yaw_hold_target = 0.0f;

    Throttle_PID.dt = 0.01f;  // 油门高度环周期 10ms (100Hz)
    Throttle_PID.Kp = 3.5f;
    Throttle_PID.Ki = 0.0f;
    Throttle_PID.Kd = 0.8409f;
    Throttle_PID.output_limit = 2000.0f;
    Throttle_PID.integral_limit = 300.0f;

    X_ERR_2_PID.Kp = 0.05f;
    X_ERR_2_PID.Ki = 0.0f;
    X_ERR_2_PID.Kd = 0.05f;
    X_ERR_2_PID.output_limit = 10.0f;
    X_ERR_2_PID.integral_limit = 10.0f;

    Y_ERR_2_PID.Kp = 0.05f;
    Y_ERR_2_PID.Ki = 0.0f;
    Y_ERR_2_PID.Kd = 0.05f;
    Y_ERR_2_PID.output_limit = 0.0f;
    Y_ERR_2_PID.integral_limit = 10.0f;
    

    X_Pos_PID.dt = FLOW_LOOP_DT;
    Y_Pos_PID.dt = FLOW_LOOP_DT;
    X_Vel_PID.dt = FLOW_LOOP_DT;
    Y_Vel_PID.dt = FLOW_LOOP_DT;
    X_Pos_PID.Kp = 0.5f;
    X_Pos_PID.Ki = 0.0f;
    X_Pos_PID.Kd = 0.0f;
    X_Pos_PID.output_limit = 0.8f;
    X_Pos_PID.integral_limit = 0.3f;
    Y_Pos_PID.Kp = 0.5f;
    Y_Pos_PID.Ki = 0.0f;
    Y_Pos_PID.Kd = 0.0f;
    Y_Pos_PID.output_limit = 0.8f;
    Y_Pos_PID.integral_limit = 0.3f;
    X_Vel_PID.Kp = 0.7f;
    X_Vel_PID.Ki = 0.06f;
    X_Vel_PID.Kd = 0.1f;
    X_Vel_PID.output_limit = FLOW_CMD_LIMIT_DEG;
    X_Vel_PID.integral_limit = 1.5f;
    Y_Vel_PID.Kp = 0.7f;
    Y_Vel_PID.Ki = 0.06f;
    Y_Vel_PID.Kd = 0.1f;
    Y_Vel_PID.output_limit = FLOW_CMD_LIMIT_DEG;
    Y_Vel_PID.integral_limit = 1.5f;
    XY_Hold_Reset();
    Gyro_Filter_Reset();
}
float LPF_Update(LPF_TypeDef *lpf, float input)
{
    lpf->out += lpf->alpha * (input - lpf->out);
    return lpf->out;
}
LPF_TypeDef gyro_x_lpf = { .alpha = GYRO_LPF_ALPHA_SLOW };
LPF_TypeDef gyro_y_lpf = { .alpha = GYRO_LPF_ALPHA_SLOW };
LPF_TypeDef gyro_z_lpf = { .alpha = GYRO_LPF_ALPHA_SLOW };
static LPF_TypeDef flow_vx_meas_lpf = { .alpha = FLOW_VEL_MEAS_LPF_ALPHA };
static LPF_TypeDef flow_vy_meas_lpf = { .alpha = FLOW_VEL_MEAS_LPF_ALPHA };
static LPF_TypeDef flow_vx_ref_lpf = { .alpha = FLOW_VEL_REF_LPF_ALPHA };
static LPF_TypeDef flow_vy_ref_lpf = { .alpha = FLOW_VEL_REF_LPF_ALPHA };
typedef struct
{
    float v0;
    float v1;
    float v2;
    uint8 inited;
} Median3_Filter_t;
static Median3_Filter_t gyro_x_med = {0};
static Median3_Filter_t gyro_y_med = {0};
static Median3_Filter_t gyro_z_med = {0};
typedef struct
{
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float x1;
    float x2;
    float y1;
    float y2;
} Notch_Filter_t;
static Notch_Filter_t gyro_x_notch = {0};
static Notch_Filter_t gyro_y_notch = {0};
static float median3_select(float a, float b, float c)
{
    if(a > b)
    {
        float t = a; a = b; b = t;
    }
    if(b > c)
    {
        float t = b; b = c; c = t;
    }
    if(a > b)
    {
        float t = a; a = b; b = t;
    }
    return b;
}
static float median3_update(Median3_Filter_t *f, float input)
{
    if(!f->inited)
    {
        f->v0 = input;
        f->v1 = input;
        f->v2 = input;
        f->inited = 1;
        return input;
    }
    f->v2 = f->v1;
    f->v1 = f->v0;
    f->v0 = input;
    return median3_select(f->v0, f->v1, f->v2);
}
static void notch_filter_init(Notch_Filter_t *filter, float center_hz, float q_factor)
{
    float omega = 0.0f;
    float alpha = 0.0f;
    float cos_omega = 0.0f;
    float a0 = 0.0f;
    float sample_hz = 1.0f / CONTROL_LOOP_PERIOD_S;

    if(NULL == filter)
    {
        return;
    }

    filter->x1 = 0.0f;
    filter->x2 = 0.0f;
    filter->y1 = 0.0f;
    filter->y2 = 0.0f;

    if((center_hz <= 0.0f) || (center_hz >= (0.45f * sample_hz)))
    {
        filter->b0 = 1.0f;
        filter->b1 = 0.0f;
        filter->b2 = 0.0f;
        filter->a1 = 0.0f;
        filter->a2 = 0.0f;
        return;
    }

    if(q_factor < 0.1f)
    {
        q_factor = 0.1f;
    }

    omega = 6.2831853072f * center_hz / sample_hz;
    alpha = sinf(omega) / (2.0f * q_factor);
    cos_omega = cosf(omega);
    a0 = 1.0f + alpha;

    filter->b0 = 1.0f / a0;
    filter->b1 = (-2.0f * cos_omega) / a0;
    filter->b2 = 1.0f / a0;
    filter->a1 = (-2.0f * cos_omega) / a0;
    filter->a2 = (1.0f - alpha) / a0;
}
static float notch_filter_update(Notch_Filter_t *filter, float input)
{
    float output = 0.0f;

    if(NULL == filter)
    {
        return input;
    }

    output = filter->b0 * input
           + filter->b1 * filter->x1
           + filter->b2 * filter->x2
           - filter->a1 * filter->y1
           - filter->a2 * filter->y2;

    filter->x2 = filter->x1;
    filter->x1 = input;
    filter->y2 = filter->y1;
    filter->y1 = output;

    return output;
}
static float gyro_adaptive_lpf(LPF_TypeDef *lpf, float input)
{
    float alpha = lpf->alpha;
    float err = fabsf(input - lpf->out);
    if(err > GYRO_LPF_FAST_ERR_TH)
    {
        alpha = GYRO_LPF_ALPHA_FAST;
    }
    lpf->out += alpha * (input - lpf->out);
    return lpf->out;
}
void Gyro_Filter_Reset(void)
{
    gyro_x_med.inited = 0;
    gyro_y_med.inited = 0;
    gyro_z_med.inited = 0;
    notch_filter_init(&gyro_x_notch, GYRO_NOTCH_CENTER_HZ, GYRO_NOTCH_Q);
    notch_filter_init(&gyro_y_notch, GYRO_NOTCH_CENTER_HZ, GYRO_NOTCH_Q);
    gyro_x_lpf.out = 0.0f;
    gyro_y_lpf.out = 0.0f;
    gyro_z_lpf.out = 0.0f;
    gyro_x_f = 0.0f;
    gyro_y_f = 0.0f;
    gyro_z_f = 0.0f;
}
void Gyro_Filter_Update(float gx, float gy, float gz)
{
#if GYRO_MEDIAN3_ENABLE
    gx = median3_update(&gyro_x_med, gx);
    gy = median3_update(&gyro_y_med, gy);
    gz = median3_update(&gyro_z_med, gz);
#endif
#if GYRO_NOTCH_ENABLE
    gx = notch_filter_update(&gyro_x_notch, gx);
    gy = notch_filter_update(&gyro_y_notch, gy);
#endif
    gyro_x_f = gyro_adaptive_lpf(&gyro_x_lpf, gx);
    gyro_y_f = gyro_adaptive_lpf(&gyro_y_lpf, gy);
    gyro_z_f = gyro_adaptive_lpf(&gyro_z_lpf, gz);
}
float PID_Get(PID_TypeDef *pid, float ref, float fdb)
{
    float dt;
    float delta_feedback;
    pid->setpoint = ref;
    pid->feedback = fdb;
    dt = (pid->dt > 0.0f) ? pid->dt : 0.001f;
    pid->error = pid->setpoint - pid->feedback;
    pid->integral += pid->error * dt;
    if (pid->integral > pid->integral_limit)
        pid->integral = pid->integral_limit;
    else if (pid->integral < -pid->integral_limit)
        pid->integral = -pid->integral_limit;
    // 仅在电机禁用时复位积分项，避免飞行中积分突变
    if((pid != &Throttle_PID) && (!SF0))
        pid->integral=0;
    
 
    delta_feedback = pid->feedback - pid->last_feedback;
    pid->derivative = -(delta_feedback / dt);
    // D项低通滤波，减少高频噪声
    pid->derivative_filtered = PID_D_LPF_ALPHA * pid->derivative + (1.0f - PID_D_LPF_ALPHA) * pid->derivative_filtered;
    pid->last_feedback = pid->feedback; //    pid->derivative = (pid->error - pid->error_prev) / pid->dt;
    pid->output =
        pid->Kp * pid->error +
        pid->Ki * pid->integral +
        pid->Kd * pid->derivative_filtered;
    if (pid->output > pid->output_limit)
        pid->output = pid->output_limit;
    else if (pid->output < -pid->output_limit)
        pid->output = -pid->output_limit;
    return pid->output;
}
static float yaw_wrap_error_deg(float target_deg, float current_deg)
{
    float error = target_deg - current_deg;
    while(error > 180.0f)
    {
        error -= 360.0f;
    }
    while(error < -180.0f)
    {
        error += 360.0f;
    }
    return error;
}
static float PID_Get_Yaw_Angle(PID_TypeDef *pid, float ref_deg, float fdb_deg)
{
    float dt;
    float delta_feedback;
    pid->setpoint = ref_deg;
    pid->feedback = fdb_deg;
    dt = (pid->dt > 0.0f) ? pid->dt : CONTROL_LOOP_PERIOD_S;
    pid->error = yaw_wrap_error_deg(pid->setpoint, pid->feedback);
    pid->integral += pid->error * dt;
    if(pid->integral > pid->integral_limit)
        pid->integral = pid->integral_limit;
    else if(pid->integral < -pid->integral_limit)
        pid->integral = -pid->integral_limit;
    if((pid != &Throttle_PID) && (!SF0))
        pid->integral = 0.0f;
    delta_feedback = yaw_wrap_error_deg(pid->feedback, pid->last_feedback);
    pid->derivative = -(delta_feedback / dt);
    pid->derivative_filtered = PID_D_LPF_ALPHA * pid->derivative + (1.0f - PID_D_LPF_ALPHA) * pid->derivative_filtered;
    pid->last_feedback = pid->feedback;
    pid->output =
        pid->Kp * pid->error +
        pid->Ki * pid->integral +
        pid->Kd * pid->derivative_filtered;
    if(pid->output > pid->output_limit)
        pid->output = pid->output_limit;
    else if(pid->output < -pid->output_limit)
        pid->output = -pid->output_limit;
    return pid->output;
}
float yaw_rate_reference_update(float yaw_target_deg, float yaw_deg)
{
    yaw_hold_target = yaw_target_deg;

    if(!SF0)
    {
        yaw_rate_ref = 0.0f;
        PID_Reset(&Yaw_Angle_PID);
        Yaw_Angle_PID.last_feedback = yaw_deg;
        return yaw_rate_ref;
    }

    yaw_rate_ref = PID_Get_Yaw_Angle(&Yaw_Angle_PID, yaw_hold_target, yaw_deg);
    return yaw_rate_ref;
}
static float flow_limitf(float value, float min_value, float max_value)
{
    if(value < min_value) return min_value;
    if(value > max_value) return max_value;
    return value;
}
static int16 flow_deadzone_i16(int16 value, int16 threshold)
{
    if((value > -threshold) && (value < threshold))
    {
        return 0;
    }
    return value;
}
static float flow_slew_limit(float target, float current, float step_limit)
{
    float delta = target - current;

    if(delta > step_limit)
    {
        delta = step_limit;
    }
    else if(delta < -step_limit)
    {
        delta = -step_limit;
    }

    return current + delta;
}
static void rotate_body_to_world_vector(float forward_component,
                                        float right_component,
                                        float world_yaw_rad,
                                        float *world_x_component,
                                        float *world_y_component)
{
    float cos_world_yaw = 0.0f;
    float sin_world_yaw = 0.0f;
    if((NULL == world_x_component) || (NULL == world_y_component))
    {
        return;
    }
    cos_world_yaw = cosf(world_yaw_rad);
    sin_world_yaw = sinf(world_yaw_rad);
    *world_x_component = cos_world_yaw * forward_component - sin_world_yaw * right_component;
    *world_y_component = sin_world_yaw * forward_component + cos_world_yaw * right_component;
}
static void altitude_hold_sensor_fault_reset(uint8 *hold_latched,
                                             uint8 *dl1b_lpf_inited,
                                             uint8 *dl1b_valid_inited,
                                             float feedback_hint_mm)
{
    if(NULL != hold_latched)
    {
        *hold_latched = 0;
    }
    if(NULL != dl1b_lpf_inited)
    {
        *dl1b_lpf_inited = 0;
    }
    if(NULL != dl1b_valid_inited)
    {
        *dl1b_valid_inited = 0;
    }
    throttle_out = 0;
    flow_height_mm = 0;
    PID_Reset(&Throttle_PID);
    Throttle_PID.last_feedback = feedback_hint_mm;
}
void XY_Hold_Reset(void)
{
    xy_state.forward_accel_mps2 = 0.0f;
    xy_state.right_accel_mps2 = 0.0f;
    xy_state.forward_vel_mps = 0.0f;
    xy_state.right_vel_mps = 0.0f;
    xy_state.world_x_m = 0.0f;
    xy_state.world_y_m = 0.0f;
    xy_state.forward_vel_prev_mps = 0.0f;
    xy_state.right_vel_prev_mps = 0.0f;
    flow_vx_meas_lpf.out = 0.0f;
    flow_vy_meas_lpf.out = 0.0f;
    flow_vx_ref_lpf.out = 0.0f;
    flow_vy_ref_lpf.out = 0.0f;
    PID_Reset(&X_Pos_PID);
    PID_Reset(&Y_Pos_PID);
    PID_Reset(&X_Vel_PID);
    PID_Reset(&Y_Vel_PID);
    X_Pos_PID.last_feedback = 0.0f;
    Y_Pos_PID.last_feedback = 0.0f;
    X_Vel_PID.last_feedback = 0.0f;
    Y_Vel_PID.last_feedback = 0.0f;
    flight_fsm_state = FLIGHT_FSM_INIT_HOLD;
    search_sub_state = SEARCH_SUB_RETURN_CENTER;
    target_track_near_light = 0u;
    track_err_x_int = 0.0f;
    track_err_y_int = 0.0f;
    track_vx_cmd_dbg = 0.0f;
    track_vy_cmd_dbg = 0.0f;
    center_vx_cmd_dbg = 0.0f;
    center_vy_cmd_dbg = 0.0f;
    pitch_setpoint = 0.0f;
    roll_setpoint = 0.0f;
}

float X_get_V =0;
float Y_get_V =0;
float X_get_P =0;
float Y_get_P =0;

#define VEL_2_S_alpha  1.0f
// Path B（速度→姿态反馈注入）阻尼系数；与 X_Vel_PID/Y_Vel_PID 形成第二条速度阻尼路径，
// 数值过大会和 Path A（角度环 + 速度环）打架，导致 1-3 Hz 低频摆动 + 慢漂移。
// 调小到 0.1 让 Path B 仅做轻微阻尼贡献，主导权回到标准级联控制。
#define VEL_2_PITCH_DAMP_GAIN   (0.1f)
#define VEL_2_ROLL_DAMP_GAIN    (0.1f)
// 注入到角度反馈的最大幅值，与角度 trim 同量级即可，避免角度环被速度阻尼"绑架"。
#define VEL_2_DAMP_LIMIT_DEG    (1.0f)

float error_x =  0;
float error_y = 0;
static void xy_flight_fsm_update(const XY_Flight_Fsm_Input_t *fsm_input,
                                 XY_Flight_Fsm_Output_t *fsm_output)
{
    static uint16 init_hold_ticks = 0u;

    if((NULL == fsm_input) || (NULL == fsm_output))
    {
        return;
    }

    fsm_output->x_get_v = 0.0f;
    fsm_output->y_get_v = 0.0f;
    fsm_output->target_buzzer_mode = fsm_input->car_vision_ok ? BUZZER_MODE_OFF : BUZZER_MODE_BLINK_2HZ;
    center_vx_cmd_dbg = 0.0f;
    center_vy_cmd_dbg = 0.0f;

    switch(flight_fsm_state)
    {
        case FLIGHT_FSM_INIT_HOLD:
        {
            if(fsm_input->vision_ok)
            {
                target_track_near_light = fsm_input->near_light_enter ? 1u : 0u;
                flight_fsm_state = FLIGHT_FSM_TARGET_TRACK;
                init_hold_ticks = 0u;
            }
            else
            {
                if(init_hold_ticks < INIT_HOLD_TIMEOUT_TICKS)
                {
                    init_hold_ticks++;
                }
                if(init_hold_ticks >= INIT_HOLD_TIMEOUT_TICKS)
                {
                    flight_fsm_state = FLIGHT_FSM_SEARCH_LIGHT;
                    search_sub_state = SEARCH_SUB_SPIN_SEARCH;
                    init_hold_ticks = 0u;
                }
            }
        } break;

        case FLIGHT_FSM_TARGET_TRACK:
        {
            init_hold_ticks = 0u;
            if(!fsm_input->vision_ok)
            {
                target_track_near_light = 0u;
                flight_fsm_state = FLIGHT_FSM_SEARCH_LIGHT;
                search_sub_state = SEARCH_SUB_SPIN_SEARCH;
            }
            else
            {
                if(target_track_near_light)
                {
                    if(fsm_input->near_light_exit)
                    {
                        target_track_near_light = 0u;
                    }
                }
                else
                {
                    if(fsm_input->near_light_enter)
                    {
                        target_track_near_light = 1u;
                    }
                }
            }
        } break;

        case FLIGHT_FSM_SEARCH_LIGHT:
        {
            init_hold_ticks = 0u;
            if(fsm_input->vision_ok)
            {
                target_track_near_light = fsm_input->near_light_enter ? 1u : 0u;
                flight_fsm_state = FLIGHT_FSM_TARGET_TRACK;
                search_sub_state = SEARCH_SUB_RETURN_CENTER;
                break;
            }

            if(SF4)
            {
                flight_fsm_state = FLIGHT_FSM_STOP_HOLD;
                search_sub_state = SEARCH_SUB_RETURN_CENTER;
                break;
            }

            search_sub_state = SEARCH_SUB_SPIN_SEARCH;
        } break;

        case FLIGHT_FSM_STOP_HOLD:
        {
            init_hold_ticks = 0u;
            if(!SF4)
            {
                target_track_near_light = 0u;
                flight_fsm_state = FLIGHT_FSM_INIT_HOLD;
            }
        } break;

        default:
        {
            flight_fsm_state = FLIGHT_FSM_INIT_HOLD;
            search_sub_state = SEARCH_SUB_RETURN_CENTER;
            target_track_near_light = 0u;
            init_hold_ticks = 0u;
        } break;
    }

    if((FLIGHT_FSM_STOP_HOLD != flight_fsm_state) && fsm_input->car_vision_ok)
    {
        fsm_output->x_get_v = fsm_input->track_vx_cmd;
        fsm_output->y_get_v = fsm_input->track_vy_cmd;
    }
}
void XY_Hold_Update_5ms(const XY_Hold_Snapshot_t *snapshot)
{
    static uint8 hold_latched = 0;
    static uint8 yaw_anchor_inited = 0;
    static float yaw_anchor_rad = 0.0f;
    static uint16 flow_miss_count = 0;
    const CamTrackCtrl_t *cam_ctrl = camera_track_get_ctrl();
    XY_Flight_Fsm_Input_t fsm_input = {0};
    XY_Flight_Fsm_Output_t fsm_output = {0};
    int16 delta_x_counts = 0;
    int16 delta_y_counts = 0;
    int16 center_x = CAM_IMG_CENTER_X;
    int16 center_y = CAM_IMG_CENTER_Y;
    int16 x = center_x;
    int16 y = center_y;
    float altitude_m = 0.0f;
    float flow_dt_s = FLOW_LOOP_DT;
    float scale_m_per_count = 0.0f;
    float body_forward_m = 0.0f;
    float body_right_m = 0.0f;
    float vx_meas = 0.0f;
    float vy_meas = 0.0f;
    float vx_ref = 0.0f;
    float vy_ref = 0.0f;
    float pitch_cmd = 0.0f;
    float roll_cmd = 0.0f;
    float world_yaw_rad = 0.0f;
    float world_x_delta_m = 0.0f;
    float world_y_delta_m = 0.0f;
    float track_vx_cmd = 0.0f;
    float track_vy_cmd = 0.0f;
    float yaw_align_err = 0.0f;
    float yaw_align_step = 0.0f;
    uint8 flow_valid = 0;
    uint8 vision_ok = 0u;
    uint8 car_vision_ok = 0u;
    uint8 near_light_enter = 0u;
    uint8 near_light_exit = 0u;
    buzzer_mode_enum target_buzzer_mode = BUZZER_MODE_OFF;
    buzzer_mode_enum hold_buzzer_mode = BUZZER_MODE_OFF;

    if((NULL == snapshot) || (!snapshot->enable_hold) || (!snapshot->ready))
    {
        if(hold_latched)
        {
            hold_latched = 0;
            yaw_anchor_inited = 0;
            yaw_anchor_rad = 0.0f;
            flow_miss_count = 0;
            XY_Hold_Reset();
        }
        return;
    }
    if((fabsf(snapshot->roll_rad) > FLOW_TILT_RESET_RAD) ||
       (fabsf(snapshot->pitch_rad) > FLOW_TILT_RESET_RAD))
    {
        hold_latched = 0;
        yaw_anchor_inited = 0;
        yaw_anchor_rad = 0.0f;
        flow_miss_count = 0;
        XY_Hold_Reset();
        return;
    }
    if(!hold_latched)
    {
        hold_latched = 1;
        yaw_anchor_inited = 0;
        yaw_anchor_rad = 0.0f;
        flow_miss_count = 0;
        XY_Hold_Reset();
    }
    if(!yaw_anchor_inited)
    {
        yaw_anchor_rad = snapshot->yaw_rad;
        yaw_anchor_inited = 1u;
    }
    world_yaw_rad = snapshot->yaw_rad - yaw_anchor_rad;
    while(world_yaw_rad > 3.1415926536f)
    {
        world_yaw_rad -= 6.2831853072f;
    }
    while(world_yaw_rad < -3.1415926536f)
    {
        world_yaw_rad += 6.2831853072f;
    }
    if((snapshot->valid_samples > 0u) &&
       (snapshot->squal >= FLOW_MIN_SQUAL) &&
       (snapshot->altitude_mm > FLOW_MIN_ALT_MM) &&
       (snapshot->altitude_mm < FLOW_MAX_ALT_MM))
    {
        flow_dt_s = FLOW_LOOP_DT * ((float)snapshot->valid_samples / (float)FLOW_WINDOW_SAMPLE_COUNT);
        if(flow_dt_s < CONTROL_LOOP_PERIOD_S)
        {
            flow_dt_s = CONTROL_LOOP_PERIOD_S;
        }
        delta_x_counts = flow_deadzone_i16(snapshot->delta_x, FLOW_DELTA_DEADBAND_COUNTS);
        delta_y_counts = flow_deadzone_i16(snapshot->delta_y, FLOW_DELTA_DEADBAND_COUNTS);
        altitude_m = ((float)snapshot->altitude_mm) * 0.001f;
        scale_m_per_count = altitude_m * FLOW_RAD_PER_COUNT;
        body_forward_m = FLOW_FWD_SIGN * ((float)delta_y_counts) * scale_m_per_count;
        body_right_m = FLOW_RIGHT_SIGN * ((float)delta_x_counts) * scale_m_per_count;
        vx_meas = body_forward_m / flow_dt_s;
        vy_meas = body_right_m / flow_dt_s;
        xy_state.forward_vel_mps = LPF_Update(&flow_vx_meas_lpf, vx_meas);
        xy_state.right_vel_mps = LPF_Update(&flow_vy_meas_lpf, vy_meas);
        rotate_body_to_world_vector(body_forward_m,
                                    body_right_m,
                                    world_yaw_rad,
                                    &world_x_delta_m,
                                    &world_y_delta_m);
        xy_state.world_x_m -= world_x_delta_m;
        xy_state.world_y_m += world_y_delta_m;
        xy_state.world_x_m = flow_limitf(xy_state.world_x_m, -FLOW_POS_LIMIT_M, FLOW_POS_LIMIT_M);
        xy_state.world_y_m = flow_limitf(xy_state.world_y_m, -FLOW_POS_LIMIT_M, FLOW_POS_LIMIT_M);
        xy_state.forward_accel_mps2 = (vx_meas - xy_state.forward_vel_prev_mps) / flow_dt_s;
        xy_state.right_accel_mps2 = (vy_meas - xy_state.right_vel_prev_mps) / flow_dt_s;
        xy_state.forward_vel_prev_mps = vx_meas;
        xy_state.right_vel_prev_mps = vy_meas;
        flow_miss_count = 0;
        flow_valid = 1;
    }
    else
    {
        xy_state.forward_vel_mps *= FLOW_VEL_DAMP_NO_MEAS;
        xy_state.right_vel_mps *= FLOW_VEL_DAMP_NO_MEAS;
        flow_vx_meas_lpf.out = xy_state.forward_vel_mps;
        flow_vy_meas_lpf.out = xy_state.right_vel_mps;
        if(flow_miss_count < 65535)
        {
            flow_miss_count++;
        }
    }
    if((!flow_valid) && (flow_miss_count > FLOW_MISS_MAX_COUNT))
    {
        hold_latched = 0;
        XY_Hold_Reset();
        return;
    }

    if((NULL != cam_ctrl) &&
       (cam_ctrl->state == CAM_TRACK_TRACKING) &&
       (cam_ctrl->target_valid != 0u))
    {
        vision_ok = 1u;
    }
    if((NULL != cam_ctrl) && (cam_ctrl->car_valid != 0u))
    {
        car_vision_ok = 1u;
        x = cam_ctrl->car_cx;
        y = cam_ctrl->car_cy;
        yaw_align_err = yaw_wrap_error_deg((float)cam_ctrl->car_heading_deg
                                           + YAW_CAR_ALIGN_HEADING_OFFSET_DEG,
                                           YAW_CAR_ALIGN_CENTER_DEG);
        // 软死区：±YAW_CAR_ALIGN_DEADBAND_DEG 内不修正 yaw_setpoint，超出后只用越界部分做比例。
        if(yaw_align_err > YAW_CAR_ALIGN_DEADBAND_DEG)
        {
            yaw_align_err -= YAW_CAR_ALIGN_DEADBAND_DEG;
        }
        else if(yaw_align_err < -YAW_CAR_ALIGN_DEADBAND_DEG)
        {
            yaw_align_err += YAW_CAR_ALIGN_DEADBAND_DEG;
        }
        else
        {
            yaw_align_err = 0.0f;
        }
        yaw_align_step = flow_limitf(yaw_align_err * YAW_CAR_ALIGN_GAIN,
                                     -YAW_CAR_ALIGN_STEP_LIMIT_DEG,
                                     YAW_CAR_ALIGN_STEP_LIMIT_DEG);
        yaw_setpoint = yaw_wrap_error_deg(yaw_setpoint + yaw_align_step, 0.0f);
    }

    error_x = center_x - x;
    error_y = center_y - y;

    // 软死区：±TRACK_PIXEL_DEADBAND 内的小误差视为 0（不进 P 也不进 I）；
    // 外侧用 (error - 死区) 当有效误差，保证大误差段比例响应跟原来一样、连续可微。
    {
        float eff_x = error_x;
        float eff_y = error_y;
        if(eff_x >  TRACK_PIXEL_DEADBAND_X)      eff_x -= TRACK_PIXEL_DEADBAND_X;
        else if(eff_x < -TRACK_PIXEL_DEADBAND_X) eff_x += TRACK_PIXEL_DEADBAND_X;
        else                                     eff_x  = 0.0f;
        if(eff_y >  TRACK_PIXEL_DEADBAND_Y)      eff_y -= TRACK_PIXEL_DEADBAND_Y;
        else if(eff_y < -TRACK_PIXEL_DEADBAND_Y) eff_y += TRACK_PIXEL_DEADBAND_Y;
        else                                     eff_y  = 0.0f;

        if(car_vision_ok)
        {
            // 看到车：累积有效像素误差积分，用于抵消"匀速车造成的稳态尾随像素误差"。
            // 注意是 eff_x/eff_y 而不是原始 error，让积分器在死区内冻结而不是慢慢累计噪声。
            track_err_x_int += eff_x * FLOW_LOOP_DT;
            track_err_y_int += eff_y * FLOW_LOOP_DT;
            {
                // 把积分本身限幅，使 I 项最大贡献等于 TRACK_INT_LIMIT_MPS，避免突发大误差/失联导致积分饱和过冲。
                const float ix_max = TRACK_INT_LIMIT_MPS / TRACK_VX_PIXEL_INT_GAIN;
                const float iy_max = TRACK_INT_LIMIT_MPS / TRACK_VY_PIXEL_INT_GAIN;
                LIMIT(track_err_x_int, -ix_max, ix_max);
                LIMIT(track_err_y_int, -iy_max, iy_max);
            }
        }
        else
        {
            // 失联时让积分按 TRACK_INT_DECAY 系数缓慢衰减；不立即清零是为了短暂遮挡后能快速续上。
            track_err_x_int *= TRACK_INT_DECAY;
            track_err_y_int *= TRACK_INT_DECAY;
        }

        track_vx_cmd = -TRACK_VX_PIXEL_TO_VEL_GAIN * eff_x
                     - TRACK_VX_PIXEL_INT_GAIN * track_err_x_int;
        track_vy_cmd = -TRACK_VY_PIXEL_TO_VEL_GAIN * eff_y
                     - TRACK_VY_PIXEL_INT_GAIN * track_err_y_int;
    }
    LIMIT((track_vx_cmd),  -TRACK_CMD_LIMIT_MPS, +TRACK_CMD_LIMIT_MPS);
    LIMIT((track_vy_cmd),  -TRACK_CMD_LIMIT_MPS, +TRACK_CMD_LIMIT_MPS);
    track_vx_cmd_dbg = track_vx_cmd;
    track_vy_cmd_dbg = track_vy_cmd;
    near_light_enter = ((fabsf(track_vx_cmd) <= TRACK_NEAR_X_ENTER_V_MPS) &&
                        (fabsf(track_vy_cmd) <= TRACK_NEAR_Y_ENTER_V_MPS));
    near_light_exit = ((fabsf(track_vx_cmd) >= TRACK_NEAR_X_EXIT_V_MPS) ||
                       (fabsf(track_vy_cmd) >= TRACK_NEAR_Y_EXIT_V_MPS));

    fsm_input.track_vx_cmd = track_vx_cmd;
    fsm_input.track_vy_cmd = track_vy_cmd;
    fsm_input.world_yaw_rad = world_yaw_rad;
    fsm_input.vision_ok = vision_ok;
    fsm_input.car_vision_ok = car_vision_ok;
    fsm_input.near_light_enter = near_light_enter;
    fsm_input.near_light_exit = near_light_exit;
    xy_flight_fsm_update(&fsm_input, &fsm_output);
    X_get_V = fsm_output.x_get_v;
    Y_get_V = fsm_output.y_get_v;

    X_get_P = 0.0f;
    if(X_get_V == 0.0f)
    {
        X_get_P = VEL_2_PITCH_DAMP_GAIN * xy_state.forward_vel_mps;
        LIMIT((X_get_P),  -VEL_2_DAMP_LIMIT_DEG, +VEL_2_DAMP_LIMIT_DEG);
    }

    Y_get_P = 0.0f;
    if(Y_get_V == 0.0f)
    {
        Y_get_P = VEL_2_ROLL_DAMP_GAIN * xy_state.right_vel_mps;
        LIMIT((Y_get_P),  -VEL_2_DAMP_LIMIT_DEG, +VEL_2_DAMP_LIMIT_DEG);
    }

    target_buzzer_mode = fsm_output.target_buzzer_mode;
    if((X_get_P != 0.0f) && (Y_get_P != 0.0f))
    {
        hold_buzzer_mode = BUZZER_MODE_BLINK_2HZ;
    }
    else
    {
        hold_buzzer_mode = BUZZER_MODE_OFF;
    }
    buzzer_set_mode((FLIGHT_FSM_TARGET_TRACK == flight_fsm_state) ? target_buzzer_mode : hold_buzzer_mode);
        
    vx_ref = Y_get_V;
    vy_ref = X_get_V;
    vx_ref = LPF_Update(&flow_vx_ref_lpf, vx_ref);
    vy_ref = LPF_Update(&flow_vy_ref_lpf, vy_ref);
    pitch_cmd = FLOW_PITCH_SIGN * PID_Get(&X_Vel_PID, vx_ref, xy_state.forward_vel_mps);
    roll_cmd = FLOW_ROLL_SIGN * PID_Get(&Y_Vel_PID, vy_ref, xy_state.right_vel_mps);
    pitch_setpoint = flow_slew_limit(flow_limitf(pitch_cmd, -FLOW_CMD_LIMIT_DEG, FLOW_CMD_LIMIT_DEG),
                                     pitch_setpoint,
                                     FLOW_CMD_SLEW_STEP_DEG);
    roll_setpoint = flow_slew_limit(flow_limitf(roll_cmd, -FLOW_CMD_LIMIT_DEG, FLOW_CMD_LIMIT_DEG),
                                    roll_setpoint,
                                    FLOW_CMD_SLEW_STEP_DEG);
}
void Altitude_Hold_Update(void)
{
    static float dl1b_distance_lpf = 0.0f;
    static uint8 dl1b_lpf_inited = 0;
    static uint8 altitude_hold_latched = 0;
    static uint8 dl1b_valid_inited = 0;
    static int16 dl1b_last_valid_mm = 0;
    static uint16 tof_miss_count = 0;
    float distance_mm;
    float height_comp_mm;
    float cos_roll;
    float cos_pitch;
    float pid_out;
    int16 raw_distance_mm;
    int32 raw_jump_mm;
    if(!dl1b_finsh_flag)
    {
        if(tof_miss_count < 65535u)
        {
            tof_miss_count++;
        }
        if(tof_miss_count >= TOF_MISS_FAULT_COUNT)
        {
            altitude_hold_sensor_fault_reset(&altitude_hold_latched,
                                             &dl1b_lpf_inited,
                                             &dl1b_valid_inited,
                                             (float)altitude_meas_mm);
        }
        return;
    }
    tof_miss_count = 0;
    raw_distance_mm = (int16)dl1b_distance_mm;
    if((raw_distance_mm < 50) || (raw_distance_mm > 3000))
    {
        altitude_meas_mm = raw_distance_mm;
        altitude_hold_sensor_fault_reset(&altitude_hold_latched,
                                         &dl1b_lpf_inited,
                                         &dl1b_valid_inited,
                                         (float)raw_distance_mm);
        return;
    }
    if(dl1b_valid_inited)
    {
        raw_jump_mm = (int32)raw_distance_mm - (int32)dl1b_last_valid_mm;
        if(raw_jump_mm < 0) raw_jump_mm = -raw_jump_mm;
        // Reject impossible single-frame jumps at 20ms sample interval.
        if(raw_jump_mm > 250)
        {
            raw_distance_mm = dl1b_last_valid_mm;
        }
    }
    dl1b_last_valid_mm = raw_distance_mm;
    dl1b_valid_inited = 1;
    altitude_meas_mm = raw_distance_mm;
    distance_mm = (float)raw_distance_mm;
    if(!dl1b_lpf_inited)
    {
        dl1b_distance_lpf = distance_mm;
        dl1b_lpf_inited = 1;
    }
    else
    {
        dl1b_distance_lpf += 0.25f * (distance_mm - dl1b_distance_lpf);
    }
    cos_roll = cosf(((float)roll) * 0.0174532925f);
    cos_pitch = cosf(((float)pitch) * 0.0174532925f);
    if(cos_roll < 0.0f)  cos_roll = 0.0f;
    if(cos_pitch < 0.0f) cos_pitch = 0.0f;
    height_comp_mm = dl1b_distance_lpf * cos_roll * cos_pitch;
    flow_height_mm = (int16)height_comp_mm;
    if((!SF0) || (!SF1))
    {
        altitude_hold_sensor_fault_reset(&altitude_hold_latched,
                                         &dl1b_lpf_inited,
                                         &dl1b_valid_inited,
                                         height_comp_mm);
        return;
    }
    if(!altitude_hold_latched)
    {
        altitude_hold_latched = 1;
        PID_Reset(&Throttle_PID);
        Throttle_PID.last_feedback = height_comp_mm;
    }
    altitude_setpoint_mm = ALTITUDE_HOLD_TARGET_MM;
    pid_out = PID_Get(&Throttle_PID, (float)altitude_setpoint_mm, height_comp_mm);
    if((Throttle_PID.error < 15.0f) && (Throttle_PID.error > -15.0f))
    {
        if((pid_out < 20.0f) && (pid_out > -20.0f))
        {
            pid_out = 0.0f;
        }
    }
    throttle_out = (int16)pid_out;
}
void Motor_Control_Update()
{
    //Base_T = Base_throttle;
    Base_T= Base_throttle + throttle_out;
//   int16 temp1 =(int16)(Base_throttle + pitch_out + roll_out - yaw_out );
//   int16 temp2 =(int16)(Base_throttle + pitch_out - roll_out + yaw_out);
//   int16 temp3 =(int16)(Base_throttle - pitch_out - roll_out - yaw_out );
//   int16 temp4 =(int16)(Base_throttle - pitch_out + roll_out + yaw_out );
  int16 temp1 =(int16)(Base_T - pitch_out + roll_out + yaw_out );
  int16 temp2 =(int16)(Base_T - pitch_out - roll_out - yaw_out);
  int16 temp3 =(int16)(Base_T + pitch_out + roll_out - yaw_out );
  int16 temp4 =(int16)(Base_T + pitch_out - roll_out + yaw_out );
    // 电机饱和处理：先检测是否有电机超出范围
    int16 max_motor = temp1;
    if(temp2 > max_motor) max_motor = temp2;
    if(temp3 > max_motor) max_motor = temp3;
    if(temp4 > max_motor) max_motor = temp4;
    int16 min_motor = temp1;
    if(temp2 < min_motor) min_motor = temp2;
    if(temp3 < min_motor) min_motor = temp3;
    if(temp4 < min_motor) min_motor = temp4;
    // 若有电机超过上限，则整体下移四路输出
    if(max_motor > MOTOR_MAX)
    {
        int16 offset = max_motor - MOTOR_MAX;
        temp1 -= offset;
        temp2 -= offset;
        temp3 -= offset;
        temp4 -= offset;
    }
    // 若有电机低于下限，则整体上移四路输出
    else if(min_motor < MOTOR_MIN)
    {
        int16 offset = MOTOR_MIN - min_motor;
        temp1 += offset;
        temp2 += offset;
        temp3 += offset;
        temp4 += offset;
    }
    // 最终限幅保护
    LIMIT((temp1),  MOTOR_MIN, MOTOR_MAX);
    LIMIT((temp2),  MOTOR_MIN, MOTOR_MAX);
    LIMIT((temp3),  MOTOR_MIN, MOTOR_MAX);
    LIMIT((temp4),  MOTOR_MIN, MOTOR_MAX);


 F_left_control  = (int16)(1.0f * (float)temp1 * DIR_F_LEFT);
 F_right_control = (int16)(1.0f * (float)temp2 * DIR_F_RIGHT);
 B_left_control  = (int16)(1.0f * (float)temp3 * DIR_B_LEFT);
 B_right_control = (int16)(1.0f * (float)temp4 * DIR_B_RIGHT);


 if (SF0 == 1.0f){
    // small_driver_set_duty((int16)B_right_control, (int16)F_right_control,
    //                       (int16)B_left_control, (int16)F_left_control);

    small_driver_set_duty((int16)F_right_control, (int16)B_right_control,
                          (int16)F_left_control, (int16)B_left_control);
}
else {
       small_driver_set_duty(0,0,0,0);
}
}
