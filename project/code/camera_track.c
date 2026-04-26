#include "zf_common_headfile.h"
#include "camera_track.h"
#include <string.h>

#if USE_CAMERA_TRACK

#pragma location = CAM_SHARED_MEM_ADDR
__no_init CamSharedData_t cam_shared_data;

/* cm7_0 -> cm7_1 flight display block is mapped at FLIGHT_SHARED_MEM_ADDR and owned by main_cm7_0.c. */

static CamTrackCtrl_t cam_track_ctrl;

static void cam_read_shared(CamSharedData_t *local);
static void cam_pixel_to_body(int16 cx, int16 cy, int16 height_mm,
                              float *forward_m, float *right_m);

void camera_track_init(void)
{
    memset(&cam_track_ctrl, 0, sizeof(cam_track_ctrl));
    cam_track_ctrl.state = CAM_TRACK_IDLE;
}

void camera_track_update(void)
{
    CamSharedData_t local = {0};
    int16 height_mm = 0;
    uint8 data_fresh = 0u;

    {
        uint32 primask = interrupt_global_disable();
        height_mm = flow_height_mm;
        interrupt_global_enable(primask);
    }

    cam_read_shared(&local);

    if(local.frame_seq != cam_track_ctrl.last_frame_seq)
    {
        data_fresh = 1u;
        cam_track_ctrl.last_frame_seq = local.frame_seq;
        cam_track_ctrl.stale_cnt = 0u;
    }
    else if(cam_track_ctrl.stale_cnt < 0xFFFFu)
    {
        cam_track_ctrl.stale_cnt++;
    }

    cam_track_ctrl.detect_running = local.detect_running;
    cam_track_ctrl.target_cx = local.target_cx;
    cam_track_ctrl.target_cy = local.target_cy;
    cam_track_ctrl.target_area = local.target_area;
    cam_track_ctrl.avg_brightness = local.avg_brightness;
    cam_track_ctrl.target_valid = 0u;
    cam_track_ctrl.car_cx = local.car_cx;
    cam_track_ctrl.car_cy = local.car_cy;
    cam_track_ctrl.car_area = local.car_area;
    cam_track_ctrl.car_heading_deg = local.car_heading_deg;
    cam_track_ctrl.car_dir_x_q10 = local.car_dir_x_q10;
    cam_track_ctrl.car_dir_y_q10 = local.car_dir_y_q10;
    cam_track_ctrl.car_err_long_px = local.car_err_long_px;
    cam_track_ctrl.car_err_lat_px = local.car_err_lat_px;
    cam_track_ctrl.car_valid = 0u;
    cam_track_ctrl.target_forward_m = 0.0f;
    cam_track_ctrl.target_right_m = 0.0f;

    if(!local.detect_running)
    {
        cam_track_ctrl.state = CAM_TRACK_IDLE;
        return;
    }

    if((!data_fresh) && (cam_track_ctrl.stale_cnt > CAM_TRACK_STALE_COUNT))
    {
        cam_track_ctrl.state = CAM_TRACK_STALE;
        return;
    }

    if(local.target_valid && (height_mm > 80) && (height_mm < 3000))
    {
        cam_track_ctrl.state = CAM_TRACK_TRACKING;
        cam_track_ctrl.target_valid = 1u;
        cam_pixel_to_body(local.target_cx, local.target_cy, height_mm,
                          &cam_track_ctrl.target_forward_m,
                          &cam_track_ctrl.target_right_m);
    }
    else
    {
        cam_track_ctrl.state = CAM_TRACK_NO_TARGET;
    }

    if(local.car_valid)
    {
        cam_track_ctrl.car_valid = 1u;
    }
}

const CamTrackCtrl_t *camera_track_get_ctrl(void)
{
    return &cam_track_ctrl;
}

static void cam_read_shared(CamSharedData_t *local)
{
    if(NULL == local)
    {
        return;
    }

    SCB_CleanInvalidateDCache_by_Addr((void *)&cam_shared_data, sizeof(cam_shared_data));
    memcpy(local, &cam_shared_data, sizeof(*local));
}

static void cam_pixel_to_body(int16 cx, int16 cy, int16 height_mm,
                              float *forward_m, float *right_m)
{
    float height_m = 0.0f;
    float pixel_dx = 0.0f;
    float pixel_dy = 0.0f;

    if((NULL == forward_m) || (NULL == right_m))
    {
        return;
    }

    height_m = (float)height_mm * 0.001f;
    pixel_dx = (float)(cx - CAM_IMG_CENTER_X);
    pixel_dy = (float)(cy - CAM_IMG_CENTER_Y);

    *forward_m = pixel_dy * (height_m * CAM_FOV_Y_TAN_HALF) / (float)CAM_IMG_CENTER_Y;
    *right_m   = pixel_dx * (height_m * CAM_FOV_X_TAN_HALF) / (float)CAM_IMG_CENTER_X;
}

#endif
