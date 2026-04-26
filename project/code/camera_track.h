#ifndef CODE_CAMERA_TRACK_H_
#define CODE_CAMERA_TRACK_H_

#include "zf_common_typedef.h"
#include "camera_track_S_core.h"

#define USE_CAMERA_TRACK          (1)
#define CAM_FOV_X_TAN_HALF        (0.4142f)
#define CAM_FOV_Y_TAN_HALF        (0.2679f)
#define CAM_TRACK_STALE_COUNT     (5u)

typedef enum
{
    CAM_TRACK_IDLE = 0,
    CAM_TRACK_NO_TARGET,
    CAM_TRACK_TRACKING,
    CAM_TRACK_STALE,
} CamTrackState_t;

typedef struct
{
    CamTrackState_t state;
    float           target_forward_m;
    float           target_right_m;
    int16           target_cx;
    int16           target_cy;
    uint16          target_area;
    uint8           target_valid;
    int16           car_cx;
    int16           car_cy;
    uint16          car_area;
    uint8           car_valid;
    int16           car_heading_deg;
    int16           car_dir_x_q10;
    int16           car_dir_y_q10;
    int16           car_err_long_px;
    int16           car_err_lat_px;
    uint8           detect_running;
    uint8           avg_brightness;
    uint32          last_frame_seq;
    uint16          stale_cnt;
} CamTrackCtrl_t;

void camera_track_init(void);
void camera_track_update(void);
const CamTrackCtrl_t *camera_track_get_ctrl(void);

#endif
