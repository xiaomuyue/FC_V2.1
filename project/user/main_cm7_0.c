#include "zf_common_headfile.h"
#include "camera_track.h"
#include "camera_track_S_core.h"

#define TASK_CATCHUP_CTRL_MAX   (3u)
#define IPS200switch            (0)
#define FLOAT_FRAME_TAG_TOLERANCE  (0.5f)
#define AIR_TO_CAR_HEAD_TAG        (3101.0f)
#define AIR_TO_CAR_TAIL_TAG        (3102.0f)
#define CAR_TO_AIR_HEAD_TAG        (4101.0f)
#define CAR_TO_AIR_TAIL_TAG        (4102.0f)
#define AIR_TO_CAR_PAYLOAD_COUNT    (8u)
#define CAR_TO_AIR_PAYLOAD_COUNT    (4u)
#define LIGHT_UART_PAYLOAD_COUNT     (3u)
#define AIR_CAR_UART_TIMEOUT_TICKS  (5u)

#pragma location = FLIGHT_SHARED_MEM_ADDR
__no_init FlightSharedData_t flight_shared_data;

typedef struct
{
    float rx_head;
    float rx_world_x;
    float rx_world_y;
    float rx_tail;
    uint8 rx_valid;
    uint8 awaiting_response;
    uint8 timeout_ticks;
} air_car_uart_state_t;

typedef struct
{
    float values[UART_RECEIVER_2_MAX_FLOAT_COUNT];
    float rx_light_x;
    float rx_light_y;
    float heading_rad;
    uint8 count;
    uint8 rx_valid;
    uint32 success_count;
    uint32 error_count;
} light_uart_state_t;

static air_car_uart_state_t air_car_uart_state;
static light_uart_state_t light_uart_state;

static uint16 task_take_all(volatile uint16 *task_cnt)
{
    uint16 pending = 0;
    uint32 primask = interrupt_global_disable();
    pending = *task_cnt;
    *task_cnt = 0;
    interrupt_global_enable(primask);
    return pending;
}

static void snapshot_attitude(float *yaw_deg, float *pitch_deg, float *roll_deg)
{
    uint32 primask = interrupt_global_disable();
    *yaw_deg = (float)yaw;
    *pitch_deg = (float)pitch;
    *roll_deg = (float)roll;
    interrupt_global_enable(primask);
}

static void publish_flight_shared_data(void)
{
    uint32 primask = interrupt_global_disable();

    flight_shared_data.flight_fsm_state = flight_fsm_state;
    flight_shared_data.world_x_m = xy_state.world_x_m;
    flight_shared_data.world_y_m = xy_state.world_y_m;

    interrupt_global_enable(primask);
    SCB_CleanInvalidateDCache_by_Addr(&flight_shared_data, sizeof(flight_shared_data));
}

static uint8 float_tag_match(float actual, float expected)
{
    return (fabsf(actual - expected) <= FLOAT_FRAME_TAG_TOLERANCE) ? 1u : 0u;
}

static void plane_car_uart_send_request(void)
{
    const CamTrackCtrl_t *cam_ctrl = camera_track_get_ctrl();
    float tx_payload[AIR_TO_CAR_PAYLOAD_COUNT] = {
        AIR_TO_CAR_HEAD_TAG,
        (float)flight_fsm_state,
        (float)cam_ctrl->target_cx,
        (float)cam_ctrl->target_cy,
        light_uart_state.rx_light_x,   // 车灯X坐标：由串口2接收识别模块发送的数据。
        light_uart_state.rx_light_y,   // 车灯Y坐标：由串口2接收识别模块发送的数据。
        0.0f,
        AIR_TO_CAR_TAIL_TAG
    };

    UART_sender_send_floats(tx_payload, AIR_TO_CAR_PAYLOAD_COUNT);
}

static void plane_car_uart_poll_response(void)
{
    UART_receiver_task();

    if(UART_receiver_frame_ready)
    {
        if((UART_receiver_count >= CAR_TO_AIR_PAYLOAD_COUNT) &&
           float_tag_match(UART_receiver_values[0], CAR_TO_AIR_HEAD_TAG) &&
           float_tag_match(UART_receiver_values[3], CAR_TO_AIR_TAIL_TAG))
        {
            air_car_uart_state.rx_head = UART_receiver_values[0];
            air_car_uart_state.rx_world_x = UART_receiver_values[1];
            air_car_uart_state.rx_world_y = UART_receiver_values[2];
            air_car_uart_state.rx_tail = UART_receiver_values[3];
            air_car_uart_state.rx_valid = 1u;
            uart_world_x_m_dbg = air_car_uart_state.rx_world_x;
            uart_world_y_m_dbg = air_car_uart_state.rx_world_y;
            uart_world_coord_valid_dbg = 1u;
            air_car_uart_state.awaiting_response = 0u;
            air_car_uart_state.timeout_ticks = 0u;
        }
        else
        {
            air_car_uart_state.rx_valid = 0u;
            uart_world_coord_valid_dbg = 0u;
        }

        UART_receiver_clear_flag();
    }
}

static void light_uart_poll_response(void)
{
    uint8 index = 0;

    UART_receiver_task_2();

    if(UART_receiver_2_frame_ready)
    {
        light_uart_state.count = UART_receiver_2_count;
        for(index = 0; index < UART_receiver_2_count; index++)
        {
            light_uart_state.values[index] = UART_receiver_2_values[index];
        }

        // UART2 light frame: values[0]=x, values[1]=y, values[2]=heading_rad.
        if(UART_receiver_2_count >= LIGHT_UART_PAYLOAD_COUNT)
        {
            light_uart_state.rx_light_x = UART_receiver_2_values[0];
            light_uart_state.rx_light_y = UART_receiver_2_values[1];
            light_uart_state.heading_rad = UART_receiver_2_values[2];
            light_uart_state.rx_valid = 1u;
        }
        else
        {
            // Not enough floats for a complete x/y/heading_rad frame.
            light_uart_state.rx_valid = 0u;
        }

        light_uart_state.success_count = UART_receiver_2_success_count;
        light_uart_state.error_count = UART_receiver_2_error_count;

        UART_receiver_clear_flag_2();
    }
}

static void plane_car_uart_tick_10ms(void)
{
    if(air_car_uart_state.awaiting_response)
    {
        if(air_car_uart_state.timeout_ticks < AIR_CAR_UART_TIMEOUT_TICKS)
        {
            air_car_uart_state.timeout_ticks++;
        }
        else
        {
            air_car_uart_state.awaiting_response = 0u;
            air_car_uart_state.timeout_ticks = 0u;
            air_car_uart_state.rx_valid = 0u;
            uart_world_coord_valid_dbg = 0u;
        }
    }

    if(!air_car_uart_state.awaiting_response)
    {
        plane_car_uart_send_request();
        air_car_uart_state.awaiting_response = 1u;
        air_car_uart_state.timeout_ticks = 0u;
    }
}

int main(void)
{
    uint16 pending = 0;
    uint8 mag_sensor_ready = 0u;
    uint8 mag_cal_sample_ok = 0u;
    float mag_cal_norm_uT = 0.0f;
    uint32 mag_cal_sample_seq = 0u;

    clock_init(SYSTEM_CLOCK_250M);      // 系统时钟初始化(使用250M主频)
   // debug_init();                       // 调试串口初始化

    // ========================= TOF测距初始化 =========================
    dl1b_init();

    // ========================= 屏幕显示初始化 =========================
#if IPS200switch
    ips200_set_dir(IPS200_PORTAIT);
    ips200_set_color(RGB565_BLACK, RGB565_WHITE);
    ips200_init(IPS200_TYPE_SPI);
#endif

    // ========================= IMU磁力计初始化 =========================
    imu660ra_init();
    mag_sensor_ready = (0u == hscdtd008a_init()) ? 1u : 0u;
    if(!mag_sensor_ready)
    {
        zf_log(0, "HSCDTD008A init failed, magnetic yaw correction disabled.");
    }

    // ========================= PMW3901光流传感器初始化 =========================
    pmw3901_app_init();

    // ========================= 通信外设初始化 =========================
    wireless_uart_init();
    Init_uart();
    vofa_dip_switch_init();
    buzzer_init();
    memset(&air_car_uart_state, 0, sizeof(air_car_uart_state));
    UART_receiver_init();
    memset(&light_uart_state, 0, sizeof(light_uart_state));
    UART_receiver_init_2();

    // ========================= 定时器初始化 =========================
    pit_ms_init(PIT_CH0, CONTROL_LOOP_PERIOD_MS);
    pit_ms_init(PIT_CH2, 10);
    pit_ms_init(PIT_CH10, 10);
    pit_ms_init(PIT_CH11, 10);
#if USE_CAMERA_TRACK
    pit_ms_init(PIT_CH13, 50);
#endif
#if IPS200switch
    pit_ms_init(PIT_CH12, 50);
#endif

    // ========================= 小驱动串口设备ID初始化 =========================
    small_driver_uart_init();

    control_PID_Init();
    wireless_param_load();
#if USE_CAMERA_TRACK
    camera_track_init();
#endif

    while(true)
    {
        float yaw_deg = 0.0f;
        float pitch_deg = 0.0f;
        float roll_deg = 0.0f;
        uint8 flow_squal = 0u;
        uint8 flow_ready = 0u;

        plane_car_uart_poll_response();
        light_uart_poll_response();
   
#if USE_PMW3901
        pending = task_take_all(&g_task_xy_hold_cnt);
        if(pending > TASK_CATCHUP_CTRL_MAX)
        {
            pending = TASK_CATCHUP_CTRL_MAX;
        }
        while(pending--)
        {
            pmw3901_xy_hold_task_2ms();
        }
#else
        (void)task_take_all(&g_task_xy_hold_cnt);
#endif

        pending = task_take_all(&g_task_wireless_cnt);
        if(pending)
        {
            while(pending--)
            {
                buzzer_task_10ms();
            }
            WIRELESS_UART_Send();
            WIRELESS_UART_Adjust();
            plane_car_uart_tick_10ms();
        }

        pending = task_take_all(&g_task_mag_cnt);
        if(pending)
        {
            snapshot_attitude(&yaw_deg, &pitch_deg, &roll_deg);
            if(mag_sensor_ready && hscdtd008a_get_mag())
            {
                mag_cal_sample_ok = 1u;
                mag_cal_norm_uT = sqrtf(hscdtd008a_mag_x_uT * hscdtd008a_mag_x_uT +
                                        hscdtd008a_mag_y_uT * hscdtd008a_mag_y_uT +
                                        hscdtd008a_mag_z_uT * hscdtd008a_mag_z_uT);
                mag_cal_sample_seq++;
                get_yaw_from_mag_imu(hscdtd008a_mag_x, hscdtd008a_mag_y, hscdtd008a_mag_z, roll_deg, pitch_deg);
            }
            else
            {
                mag_cal_sample_ok = 0u;
            }
        }

        pending = task_take_all(&g_task_tof_cnt);
        if(pending)
        {
            dl1b_get_distance();
            Altitude_Hold_Update();
        }

#if USE_CAMERA_TRACK
        pending = task_take_all(&g_task_cam_track_cnt);
        if(pending)
        {
            camera_track_update();
            publish_flight_shared_data();
        }
#else
        (void)task_take_all(&g_task_cam_track_cnt);
#endif

        pending = task_take_all(&g_task_motor_ctrl_cnt);
        if(pending > TASK_CATCHUP_CTRL_MAX)
        {
            pending = TASK_CATCHUP_CTRL_MAX;
        }
        while(pending--)
        {
            Motor_Control_Update();
        }

#if IPS200switch
        {
            float world_x_cm = 0.0f;
            float world_y_cm = 0.0f;
            float pitch_sp = 0.0f;
            float roll_sp = 0.0f;
            pending = task_take_all(&g_task_display_cnt);
            if(pending)
            {
                uint32 primask = interrupt_global_disable();
                uint8 flow_hold_enable = 0u;

                flow_hold_enable = (SF2 != 0.0f) ? 1u : 0u;
                world_x_cm = xy_state.world_x_m * 100.0f;
                world_y_cm = xy_state.world_y_m * 100.0f;
                pitch_sp = (float)pitch_setpoint;
                roll_sp = (float)roll_setpoint;
                interrupt_global_enable(primask);
                pmw3901_get_status(&flow_squal, &flow_ready);

                ips200_show_string(0,0, "H(mm):");
                ips200_show_int(56,0, altitude_meas_mm, 4);

                ips200_show_string(0,30, "X(cm):");
                ips200_show_int(56,30, (int32)world_x_cm, 5);

                ips200_show_string(0,60, "Y(cm):");
                ips200_show_int(56,60, (int32)world_y_cm, 5);

                ips200_show_string(0,90, "pitch_sp:");
                ips200_show_float(48,90, pitch_sp, 2, 1);
                ips200_show_string(120,90, "roll_sp:");
                ips200_show_float(168,90, roll_sp, 2, 1);

                ips200_show_string(0,120, "SQ:");
                ips200_show_int(56,120, flow_squal, 3);
                ips200_show_string(120,120, "OF:");
                ips200_show_int(152,120, flow_ready, 1);

                ips200_show_string(0,150, "INIT:");
                ips200_show_string(48,150, flow_ready ? "OK  " : "FAIL");
                ips200_show_string(120,150, "HOLD:");
                ips200_show_string(168,150, flow_hold_enable ? "ON " : "OFF");
            }
        }
#else
        (void)task_take_all(&g_task_display_cnt);
#endif

        pending = task_take_all(&g_task_vofa_cnt);
        if(pending)
        {
            uint32 primask = interrupt_global_disable();
            yaw_deg = (float)yaw;
            pitch_deg = (float)pitch;
            roll_deg = (float)roll;
            interrupt_global_enable(primask);
            pmw3901_get_status(&flow_squal, &flow_ready);

            //=========================================================vofa+=======================================//
            // VOFA DIP map: 0000 attitude, 0001    , 0010 gyro_motor,
            // 0011 gyro_rate, 0100 mag_diag, 0101 xy_att_tune,
            // 0110 mag_cal, 0111 cam_track, 1000 car_uart.
            vofa_view_mode_refresh_from_dip();
            switch(vofa_view_mode)
            {
                case VOFA_VIEW_ATTITUDE_CTRL:
                {
                    JustFloat_Test_nine(yaw_deg,
                                        pitch_deg,
                                        roll_deg,
                                        (float)roll_rate_ref,
                                        (float)gyro_x_f,
                                        (float)pitch_rate_ref,
                                        (float)gyro_y_f,
                                        (float)roll_out,
                                        (float)pitch_out);
                } break;
                case VOFA_VIEW_ALT_FLOW:
                default:
                {
                    JustFloat_Test_eight((float)altitude_setpoint_mm,
                                         (float)dl1b_distance_mm,
                                         (float)flow_height_mm,
                                         (float)throttle_out,
                                         xy_state.world_x_m,
                                         xy_state.world_y_m,
                                         (float)flow_squal,
                                         (float)flow_ready);
                } break;
                case VOFA_VIEW_GYRO_MOTOR:
                {
                    JustFloat_Test_eight(gyro_raw_x_dps,
                                         gyro_raw_y_dps,
                                         gyro_ctrl_x_dps,
                                         gyro_ctrl_y_dps,
                                         (float)F_left_control,
                                         (float)F_right_control,
                                         (float)B_left_control,
                                         (float)B_right_control);
                } break;
                case VOFA_VIEW_GYRO_RATE:
                {
                    JustFloat_Test_eight((float)motor_value.receive_speed_data[0],
                                         (float)motor_value.receive_speed_data[1],
                                         (float)motor_value.receive_speed_data[2],
                                         (float)motor_value.receive_speed_data[3],
                                         (float)F_left_control,
                                         (float)F_right_control,
                                         (float)B_left_control,
                                         (float)B_right_control);
                } break;
                case VOFA_VIEW_MAG_DIAG:
                {
                    JustFloat_Test_eight((float)hscdtd008a_mag_x,
                                         (float)hscdtd008a_mag_y,
                                         (float)hscdtd008a_mag_z,
                                         yaw_mag_deg,
                                         yaw_err_deg,
                                         yaw_deg,
                                         gyro_raw_z_dps,
                                         gyro_ctrl_z_dps);
                } break;
                case VOFA_VIEW_XY_ATT_TUNE:
                {
                    JustFloat_Test_nine(xy_state.world_x_m,
                                        xy_state.world_y_m,
                                        (float)pitch_setpoint,
                                        pitch_deg,
                                        (float)roll_setpoint,
                                        roll_deg,
                                        xy_state.forward_vel_mps,
                                        xy_state.right_vel_mps,
                                        (float)flow_squal);
                } break;
                case VOFA_VIEW_MAG_CAL:
                {
                    JustFloat_Test_nine((float)hscdtd008a_mag_x,
                                        (float)hscdtd008a_mag_y,
                                        (float)hscdtd008a_mag_z,
                                        roll_deg,
                                        pitch_deg,
                                        yaw_deg,
                                        (float)mag_cal_sample_ok,
                                        mag_cal_norm_uT,
                                        (float)mag_cal_sample_seq);
                } break;
                case VOFA_VIEW_CAM_TRACK:
                {
                    SCB_CleanInvalidateDCache_by_Addr(&cam_shared_data, sizeof(cam_shared_data));
                    // VOFA显示：第3、4路显示串口2收到的车灯X/Y坐标，第5路显示heading_rad。
                    // 第6、7路保留X_get_P/Y_get_P，用来观察原来的信标相关数据。
                    JustFloat_Test_eight((float)cam_shared_data.target_cx,
                                         (float)cam_shared_data.target_cy,
                                         light_uart_state.rx_light_x,
                                         light_uart_state.rx_light_y,
                                         light_uart_state.heading_rad,
                                         (float)X_get_P,
                                         (float)Y_get_P,
                                         (float)cam_shared_data.detect_running);
                } break;
                case VOFA_VIEW_CAR_UART:
                {
                    SCB_CleanInvalidateDCache_by_Addr(&cam_shared_data, sizeof(cam_shared_data));
                    JustFloat_Test_eight((float)cam_shared_data.car_cx,
                                         (float)cam_shared_data.car_cy,
                                         (float)cam_shared_data.car_heading_deg,
                                         (float)cam_shared_data.car_valid,
                                         (float)cam_shared_data.target_cx,
                                         (float)cam_shared_data.target_cy,
                                         air_car_uart_state.rx_world_x,
                                         air_car_uart_state.rx_world_y);
                } break;
            }
            //=========================================================vofa+=======================================//
        }
    }
}
