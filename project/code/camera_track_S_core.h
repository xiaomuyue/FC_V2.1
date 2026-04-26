#ifndef CODE_CAMERA_TRACK_S_CORE_H_
#define CODE_CAMERA_TRACK_S_CORE_H_

#include "zf_common_typedef.h"

// ========================= 共享内存配置 =========================
// 开源库默认在 0x28001000 地址保留了 8KB 空间用于核间数据交互
// CamSharedData_t 放在共享区起始位置，供 cm7_0 读取
#define CAM_SHARED_MEM_ADDR          (0x28001000)
#define FLIGHT_SHARED_MEM_ADDR       (0x28001100)

// ========================= 摄像头参数 =========================
#define CAM_IMG_W                    (188)
#define CAM_IMG_H                    (120)
#define CAM_IMG_SIZE                 (CAM_IMG_W * CAM_IMG_H)
#define CAM_IMG_CENTER_X             (CAM_IMG_W / 2)
#define CAM_IMG_CENTER_Y             (CAM_IMG_H / 2)

// ========================= 信标检测参数 =========================
#define BEACON_BIN_THRESHOLD         (170)
#define GAUSSIAN_KERNEL_SIZE         (1)//3
#define GAUSSIAN_SIGMA               (0.1f)//1.2

#define MAX_BLOB_COUNT               (100)
#define BEACON_SEARCH_RADIUS         (40)
#define CENTROID_FILTER_ALPHA        (0.7f)
#define CLOSE_RANGE_BIN_THRESH       (800)

typedef struct
{
    int    area;
    int    x_min;
    int    x_max;
    int    y_min;
    int    y_max;
    uint16 x_centroid;
    uint16 y_centroid;
    int    brightness;
    float  aspect_ratio;
} Blob_t;

typedef struct
{
    // 兼容旧控制链路：target_* 继续发布信标结果。
    int16  target_cx;
    int16  target_cy;
    uint16 target_area;
    uint8  target_valid;

    int16  beacon_cx;
    int16  beacon_cy;
    uint16 beacon_area;
    uint8  beacon_valid;

    int16  car_cx;
    int16  car_cy;
    uint16 car_area;
    uint8  car_valid;
    int16  car_heading_deg;
    int16  car_dir_x_q10;
    int16  car_dir_y_q10;
    int16  car_err_long_px;
    int16  car_err_lat_px;

    uint8  detect_running;
    uint32 frame_seq;
    uint8  avg_brightness;
    uint8  dbg_max_pixel;
    uint8  dbg_avg_pixel;
    uint16 dbg_bin_count;
    uint16 dbg_edge_count;
    uint16 dbg_blob_count;
    uint16 dbg_pass_count;
    uint8  dbg_beacon_threshold;
    uint8  dbg_car_threshold;
    uint16 dbg_car_bin_count;
    uint16 dbg_car_blob_count;
    uint16 dbg_car_pass_count;
} CamSharedData_t;
typedef struct
{
    uint8 flight_fsm_state;
    float world_x_m;
    float world_y_m;
} FlightSharedData_t;

extern CamSharedData_t cam_shared_data;
extern FlightSharedData_t flight_shared_data;
extern uint8 img_work[CAM_IMG_H][CAM_IMG_W];
extern uint8 img_bin[CAM_IMG_H][CAM_IMG_W];
extern uint8 cam_init_ok;
extern volatile uint8 cam_frame_seen;
extern volatile uint32 cam_processed_frame_cnt;
extern volatile uint32 cam_no_frame_loop_cnt;
void cam_detect_init(void);
void cam_detect_step(void);

#endif
