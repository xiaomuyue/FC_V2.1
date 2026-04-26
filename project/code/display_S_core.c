#include "zf_common_headfile.h"
#include "display_S_core.h"
#include "camera_track_S_core.h"

static uint8 disp_frame_toggle = 0;

static void disp_draw_crosshair(int16 cx, int16 cy);
static void disp_draw_crosshair_color(int16 cx, int16 cy, uint16 color);
static void disp_draw_heading(int16 cx, int16 cy, int16 dir_x_q10, int16 dir_y_q10);
static void disp_draw_status_text(void);
static void disp_draw_wait_frame(void);
static void disp_clear_status_rows(void);

void display_S_core_init(void)
{
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_dir(IPS200_PORTAIT);
    ips200_set_color(RGB565_RED, RGB565_BLACK);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_clear();

    if(cam_init_ok)
    {
        ips200_set_color(RGB565_GREEN, RGB565_BLACK);
        ips200_show_string(30, 140, "CAM: OK    ");
    }
    else
    {
        ips200_set_color(RGB565_RED, RGB565_BLACK);
        ips200_show_string(30, 140, "CAM: FAIL  ");
    }

    disp_frame_toggle = 0;
}

void display_S_core_update(void)
{
    disp_frame_toggle++;
    if(disp_frame_toggle < 2u)
    {
        return;
    }
    disp_frame_toggle = 0;

    //SCB_CleanInvalidateDCache_by_Addr((void *)&flight_shared_data, sizeof(flight_shared_data));

    if(!cam_frame_seen)
    {
        disp_draw_wait_frame();
        return;
    }

    ips200_show_gray_image(DISP_IMG_X, DISP_IMG_Y,
                           (const uint8 *)img_work,
                           CAM_IMG_W, CAM_IMG_H,
                           CAM_IMG_W, CAM_IMG_H,
                           0);

    if(cam_shared_data.target_valid)
    {
        disp_draw_crosshair(cam_shared_data.target_cx, cam_shared_data.target_cy);
    }
    if(cam_shared_data.car_valid)
    {
        disp_draw_crosshair_color(cam_shared_data.car_cx, cam_shared_data.car_cy, RGB565_GREEN);
        disp_draw_heading(cam_shared_data.car_cx, cam_shared_data.car_cy,
                          cam_shared_data.car_dir_x_q10,
                          cam_shared_data.car_dir_y_q10);
    }

    disp_draw_status_text();
}

static void disp_draw_crosshair(int16 cx, int16 cy)
{
    disp_draw_crosshair_color(cx, cy, DISP_CROSSHAIR_COLOR);
}

static void disp_draw_crosshair_color(int16 cx, int16 cy, uint16 color)
{
    int16 sx = cx + DISP_IMG_X;
    int16 sy = cy + DISP_IMG_Y;
    int16 x0 = sx - DISP_CROSSHAIR_LEN;
    int16 x1 = sx + DISP_CROSSHAIR_LEN;
    int16 y0 = sy - DISP_CROSSHAIR_LEN;
    int16 y1 = sy + DISP_CROSSHAIR_LEN;

    if(x0 < 0) x0 = 0;
    if(x1 >= 240) x1 = 239;
    if(y0 < 0) y0 = 0;
    if(y1 >= 320) y1 = 319;

    ips200_draw_line((uint16)x0, (uint16)sy, (uint16)x1, (uint16)sy, color);
    ips200_draw_line((uint16)sx, (uint16)y0, (uint16)sx, (uint16)y1, color);
}

static void disp_draw_heading(int16 cx, int16 cy, int16 dir_x_q10, int16 dir_y_q10)
{
    int16 sx = cx + DISP_IMG_X;
    int16 sy = cy + DISP_IMG_Y;
    int16 x1 = sx + (int16)(((int32)dir_x_q10 * DISP_HEADING_DRAW_LEN) / 1024);
    int16 y1 = sy + (int16)(((int32)dir_y_q10 * DISP_HEADING_DRAW_LEN) / 1024);

    if(x1 < 0) x1 = 0;
    if(x1 >= 240) x1 = 239;
    if(y1 < 0) y1 = 0;
    if(y1 >= 320) y1 = 319;

    ips200_draw_line((uint16)sx, (uint16)sy, (uint16)x1, (uint16)y1, RGB565_YELLOW);
}

static void disp_draw_status_text(void)
{
    uint16 y = DISP_TEXT_Y_START;

    disp_clear_status_rows();
    ips200_set_color(RGB565_GREEN, RGB565_BLACK);
    ips200_show_string(0, y, "B:");
    ips200_show_int(16, y, cam_shared_data.beacon_cx, 3);
    ips200_show_string(48, y, ",");
    ips200_show_int(56, y, cam_shared_data.beacon_cy, 3);
    ips200_show_string(96, y, "A:");
    ips200_show_int(112, y, cam_shared_data.beacon_area, 4);
    ips200_show_string(156, y, "P:");
    ips200_show_int(172, y, cam_shared_data.dbg_pass_count, 3);

    y += DISP_TEXT_LINE_H;
    ips200_set_color(RGB565_CYAN, RGB565_BLACK);
    ips200_show_string(0, y, "C:");
    ips200_show_int(16, y, cam_shared_data.car_cx, 3);
    ips200_show_string(48, y, ",");
    ips200_show_int(56, y, cam_shared_data.car_cy, 3);
    ips200_show_string(96, y, "A:");
    ips200_show_int(112, y, cam_shared_data.car_area, 4);
    ips200_show_string(156, y, "P:");
    ips200_show_int(172, y, cam_shared_data.dbg_car_pass_count, 3);

    y += DISP_TEXT_LINE_H;
    ips200_set_color(RGB565_YELLOW, RGB565_BLACK);
    ips200_show_string(0, y, "HDG:");
    ips200_show_int(32, y, cam_shared_data.car_heading_deg, 4);
    ips200_show_string(88, y, "CV:");
    ips200_show_uint(112, y, cam_shared_data.car_valid, 1);
    ips200_show_string(152, y, "TV:");
    ips200_show_uint(176, y, cam_shared_data.target_valid, 1);

    y += DISP_TEXT_LINE_H;
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(0, y, "FSM:");
    //ips200_show_uint(32, y, (uint32)(flight_shared_data.flight_fsm_state + 1u), 1);

    y += DISP_TEXT_LINE_H;
    ips200_set_color(RGB565_CYAN, RGB565_BLACK);
    ips200_show_string(0, y, "WX:");
    //ips200_show_float(24, y, flight_shared_data.world_x_m, 1, 2);
    ips200_show_string(122, y, "WY:");
    //ips200_show_float(146, y, flight_shared_data.world_y_m, 1, 2);
}

static void disp_draw_wait_frame(void)
{
    ips200_clear();

    disp_draw_status_text();
}

static void disp_clear_status_rows(void)
{
    uint16 y = DISP_TEXT_Y_START;
    uint8 row = 0u;

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    for(row = 0u; row < 7u; row++)
    {
        ips200_show_string(0, y, "                              ");
        y += DISP_TEXT_LINE_H;
    }
}
