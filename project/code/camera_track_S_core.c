#include "zf_common_headfile.h"
#include "camera_track_S_core.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>


#pragma location = CAM_SHARED_MEM_ADDR
CamSharedData_t cam_shared_data = {0};

uint8 cam_init_ok = 0;
volatile uint8 cam_frame_seen = 0;
volatile uint32 cam_processed_frame_cnt = 0;
volatile uint32 cam_no_frame_loop_cnt = 0;
static uint32 detect_seq = 0;

uint8 img_work[CAM_IMG_H][CAM_IMG_W];
uint8 img_bin[CAM_IMG_H][CAM_IMG_W];
//uint8 beacon_bin[CAM_IMG_H][CAM_IMG_W];
uint8 img_edge[CAM_IMG_H][CAM_IMG_W];
// Keep the blur source frame out of cm7_1's 8 KB stack.
static uint8 img_blur_src[CAM_IMG_H][CAM_IMG_W];

static float gauss_kern[GAUSSIAN_KERNEL_SIZE][GAUSSIAN_KERNEL_SIZE];
static uint8 gauss_ready = 0;

static uint16 labels[CAM_IMG_H][CAM_IMG_W];
static int label_equiv[MAX_BLOB_COUNT];

static int label_count = 1;    // 连通域数量，从 1 开始。 0 号标签保留给背景，表示未标记的像素。
static Blob_t blobs[MAX_BLOB_COUNT];
static Blob_t previous_blob = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};
static Blob_t secondary_blob = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};


static uint16 cx_filtered = 0;
static uint16 cy_filtered = 0;
static uint8 filter_inited = 0;
static uint16 car_cx_filtered = 0;
static uint16 car_cy_filtered = 0;
static float car_heading_filtered = 0.0f;     // 车头朝向滤波结果，单位为度
static uint8 car_filter_inited = 0u;

// nihe(y) 修正模式：
// 0：不修正，直接使用 y_centroid
// 1：按面积做传统修正
// 2：按画面位置做广角畸变修正（170 度镜头建议）
#define NIHE_Y_COMP_MODE                (2)
#define NIHE_LEGACY_BIG_AREA            (100)
#define NIHE_LEGACY_SMALL_AREA          (30)
#define NIHE_LEGACY_BIG_OFFSET          (-5.0f)
#define NIHE_LEGACY_SMALL_OFFSET        (3.0f)

// 170 度广角镜头的近似反畸变参数。
// 如果修正过强，先减小 K1/K2。
#define NIHE_FISHEYE_INV_K1             (0.22f)
#define NIHE_FISHEYE_INV_K2             (0.06f)
#define NIHE_FISHEYE_X_COUPLE           (0.08f)

// 是否叠加轻微面积偏置，兼容原有调参经验。
#define NIHE_FISHEYE_KEEP_AREA_BIAS     (1)
#define NIHE_FISHEYE_BIG_OFFSET         (-2.0f)
#define NIHE_FISHEYE_SMALL_OFFSET       (1.0f)

#define BEACON_MIN_NIHE_Y               (10.0f)
#define BEACON_SCORE_SWITCH_KEEP_RATIO  (0.92f)
#define BEACON_SCORE_SWITCH_TRACK_DELTA (0.20f)
#define BEACON_SCORE_SEARCH_RELAX       (12)
#define BEACON_SWITCH_CONFIRM_FRAMES    (3u)    // 连续多帧满足切换条件才真正切换，避免偶发跳变。
#define BEACON_SWITCH_CONFIRM_SCORE_GAP (2.5f)   // 新目标得分必须比当前目标高出这个值才考虑切换。
#define BEACON_SWITCH_MATCH_RADIUS      (16)      // 匹配半径，用于判断是否是同一个目标。
#define BEACON_FRAME_CONFIRM_FRAMES     (3u)      // 候选信标连续出现多少帧后才认为有效。
#define BEACON_FRAME_MATCH_RADIUS       (12)      // 多帧确认时，认为同一信标的最大坐标跳动。
#define BEACON_FRAME_HOLD_FRAMES        (2u)      // 已确认信标短暂丢失时，保留旧坐标的帧数。

// ========================= 车灯/V 灯检测参数 =========================
// 第一版先走“高阈值亮点 + 近邻合并 + PCA 主方向”方案，
// 目标是先稳定识别车体中心与车头朝向，不干扰现有信标跟踪。
// 二值化阈值相关参数
#define CAM_SM_CAR_THRESHOOOLD           (90)     // 车灯二值化固定阈值，先不做自适应了
// #define CAR_BIN_THRESHOLD_MIN           (160u)   // 车灯二值化最小阈值，防止阈值过低误检
// #define CAR_BIN_THRESHOLD_MAX           (245u)   // 车灯二值化最大阈值，防止阈值过高漏检
#define CAR_BIN_THRESHOLD_OFFSET        (20)     // 车灯阈值偏移量，用于自适应阈值计算：threshold = max_px - OFFSET
#define CAR_BIN_THRESHOLD_MARGIN        (45)     // 车灯阈值边距，确保阈值不低于信标阈值加边距
// 车灯连通域过滤参数
#define CAR_LIGHT_MIN_AREA              (4)      // 单个车灯连通域最小面积，过滤噪点
#define CAR_LIGHT_ROUND_MIN_AREA        (10)     // 圆形干扰最小面积，避免误滤极小车灯碎片
#define CAR_LIGHT_ROUND_AR_MIN          (0.75f)  // 圆形干扰宽高比下限，宽高接近 1 认为更像圆形信标
#define CAR_LIGHT_ROUND_AR_MAX          (1.35f)  // 圆形干扰宽高比上限
#define CAR_LIGHT_ROUND_FILL_MIN        (0.60f)  // 圆形干扰填充率下限，圆/实心亮斑外接框填充率通常较高
// 车灯分组参数
#define CAR_GROUP_MAX_COUNT             (6)      // 最大车灯组数量，限制内存使用
#define CAR_GROUP_MAX_LABELS            (8)      // 每个车灯组最大连通域数量，防止过度合并
#define CAR_GROUP_MERGE_DX              (26)     // 车灯组X方向合并距离阈值，相近连通域可合并
#define CAR_GROUP_MERGE_DY              (18)     // 车灯组Y方向合并距离阈值，相近连通域可合并
#define CAR_GROUP_MERGE_GAP_X           (10)     // 车灯组X方向间隙阈值，判断是否为同一车灯对
#define CAR_GROUP_MERGE_GAP_Y           (8)      // 车灯组Y方向间隙阈值，判断是否为同一车灯对
// 车灯组尺寸过滤参数
#define CAR_GROUP_MIN_AREA              (12)     // 车灯组最小面积，过滤过小的候选目标
#define CAR_GROUP_MIN_WIDTH             (4)      // 车灯组最小宽度，过滤过窄的候选目标
#define CAR_GROUP_MIN_HEIGHT            (3)      // 车灯组最小高度，过滤过矮的候选目标
// PCA主成分分析参数
#define CAR_PCA_MIN_MAJOR_VAR           (4.0f)   // PCA主成分最小方差，确保车灯有明确方向
#define CAR_PCA_MIN_AXIS_SPAN           (6.0f)   // PCA主轴最小跨度，确保车灯有一定长度
#define CAR_PCA_HALF_MIN_PIXELS         (2u)     // PCA主轴两侧最少像素数，低于该值时方向判断不可靠
#define CAR_PCA_WIDTH_TIE_EPSILON       (0.5f)   // 两侧展开宽度差小于该值时认为接近相等
// 滤波器参数
#define CAR_CENTROID_FILTER_ALPHA       (0.65f)   // 车灯质心滤波系数，用于平滑质心位置变化
#define CAR_HEADING_FILTER_ALPHA        (0.70f)   // 车灯朝向滤波系数，用于平滑朝向角度变化
#define CAR_TARGET_HOLD_FRAMES          (5u)      // 车灯短暂丢失时保留上一帧目标的最大帧数
// 可视化参数
#define CAR_HEADING_DRAW_LEN            (16)     // 车灯朝向绘制长度，用于调试显示
// 数学常数
#define RAD_TO_DEG_LOCAL                (57.2957795f)  // 弧度转角度转换系数
#define DIR_Q10_SCALE                   (1024.0f) // 方向向量的Q10定点缩放系数

#define BIN_CUT                         (0)

typedef enum
{
    CAM_STAGE_WAIT_FRAME = 0,
    CAM_STAGE_LATCH_FRAME,
    CAM_STAGE_BIN,
    CAM_STAGE_FASTPATH_CLOSE,
    CAM_STAGE_GAUSS,
   CAM_STAGE_SOBEL, // Reserved stage id, edge detection is removed.
    CAM_STAGE_CCL1,
    CAM_STAGE_CCL2,
    CAM_STAGE_SELECT,
    CAM_STAGE_PUBLISH
} CamDetectStage_t;

typedef struct
{
    Blob_t blob;
    float score;
    float track_score;
} RankedBlob_t;

typedef struct
{
    Blob_t blob;
    uint8 confirm_cnt;
} PendingSwitch_t;

typedef struct
{
   uint8 valid;           // 结果有效标志，1表示检测到有效车灯，0表示无效
    Blob_t blob;           // 车灯连通域信息，包含质心坐标、边界框、面积、亮度等
    float heading_rad;     // 车灯朝向角度（弧度制），用于表示车头方向
    float dir_x;           // 车灯方向向量的X分量，用于绘制朝向箭头
    float dir_y;           // 车灯方向向量的Y分量，用于绘制朝向箭头
    int16 heading_deg;     // 车灯朝向角度（角度制），便于显示和调试
    int16 err_long_px;     // 纵向误差（像素），车灯质心到目标位置的纵向距离
    int16 err_lat_px;      // 横向误差（像素），车灯质心到目标位置的横向距离
} CarLightResult_t;

typedef struct
{
    uint8 valid;
    uint8 label_count;
    uint16 label_ids[CAR_GROUP_MAX_LABELS];
    Blob_t blob;
} CarBlobGroup_t;

typedef struct
{
    CamDetectStage_t stage;        // 相机检测状态机当前阶段
    uint16 row_idx;                // 当前处理的图像行索引
    uint8 max_px;                  // 当前行的最大像素值
    uint16 bin_cnt;                // 二值化后的像素计数
    uint16 beacon_blob_count;      // 信标连通域数量统计
    uint16 beacon_pass_count;      // 信标通过验证的次数
    uint16 car_bin_cnt;            // 车辆二值化像素计数
    uint16 car_blob_count;         // 车辆连通域数量统计
    uint16 car_pass_count;         // 车辆通过验证的次数
    uint16 edge_cnt;               // 边缘检测计数
    uint32 sum_x;                  // X坐标累加值（用于计算质心）
    uint32 sum_y;                  // Y坐标累加值（用于计算质心）
    uint16 white_cnt;              // 白色像素计数
    uint8 close_range_hit;         // 近距离命中标志
    uint8 beacon_threshold;        // 信标二值化阈值
    uint8 car_threshold;          // 车辆二值化阈值
    Blob_t beacon;                 // 信标连通域信息
    CarLightResult_t car;          // 车灯检测结果
} CamDetectSm_t;

static CamDetectSm_t cam_sm = {0};
static PendingSwitch_t pending_switch = {{0, 0, 0, 0, 0, 0, 0, 0, 0.0f}, 0u};
static Blob_t beacon_candidate_blob = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};
static Blob_t beacon_confirmed_blob = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};
static uint8 beacon_candidate_frames = 0u;
static uint8 beacon_confirmed_valid = 0u;
static uint8 beacon_lost_frames = 0u;
static CarLightResult_t last_car_result = {0};
static uint8 car_target_lost_frames = 0u;

static uint8 calc_avg_brightness(void);
static void img_to_binary_rows(uint8 threshold, uint16 row_begin, uint16 row_end);
static uint16 count_binary_pixels(uint8 threshold, uint16 row_begin, uint16 row_end);
// static void calc_gaussian_kernel(void);
// static void do_gaussian_blur_rows(uint16 row_begin, uint16 row_end);
static void do_sobel_rows(uint16 row_begin, uint16 row_end);
static void reset_labels(void);
static int find_root(int label);
static void union_labels(int a, int b);
static void first_pass_rows(uint16 row_begin, uint16 row_end);
static void first_pass_rows_car(uint16 row_begin, uint16 row_end);
static void second_pass_begin(void);
static void second_pass_rows(uint16 row_begin, uint16 row_end);
static void second_pass_finalize(void);
static void cam_sm_reset_for_next_frame(void);
static void cam_sm_publish_result(void);
static float calc_circularity(Blob_t blob);
static int is_reflective(Blob_t blob);
static float calc_contrast(Blob_t blob);
static Blob_t find_beacon_blob(void);
static CarLightResult_t find_car_light_target(void);
static void write_shared_data(const Blob_t *beacon, const CarLightResult_t *car);
static float calc_nihe_y(const Blob_t *blob);
static void calculate_gaussian_kernel(void);
static void gaussian_blur(unsigned char input[MT9V03X_H][MT9V03X_W], unsigned char output[MT9V03X_H][MT9V03X_W]);
static Blob_t blob_find_largest_in_array(void);
static float calc_equiv_diameter(int area);
static float calc_track_consistency(const Blob_t *blob);
static int blob_passes_beacon_filter(const Blob_t *blob, int is_bright, float nihe, float circularity, float contrast, float fill_ratio);
static float calc_near_score(const Blob_t *blob, float nihe, float circularity, float contrast);
static void ranked_blob_reset(RankedBlob_t *ranked);
static void ranked_blob_consider(RankedBlob_t *best, RankedBlob_t *second, const Blob_t *blob, float score, float track_score);
static int blob_matches_target(const Blob_t *lhs, const Blob_t *rhs, int radius);
static void pending_switch_reset(void);
static uint8 pending_switch_consider(const Blob_t *candidate);
static void apply_rank_switch_hysteresis(RankedBlob_t *best, RankedBlob_t *second);
static void beacon_frame_confirm_reset(void);
static Blob_t apply_beacon_frame_confirm(Blob_t current);
static uint8 calc_car_bin_threshold(uint8 max_px);
static int blob_passes_car_light_filter(const Blob_t *blob, uint8 threshold);
static void car_group_reset(CarBlobGroup_t *group);
static void car_group_add_blob(CarBlobGroup_t *group, uint16 label_id, const Blob_t *blob);
static int car_group_contains_label(const CarBlobGroup_t *group, uint16 label_id);
static int calc_bbox_gap(int lhs_min, int lhs_max, int rhs_min, int rhs_max);
static int blob_can_join_car_group(const Blob_t *blob, const CarBlobGroup_t *group);
static uint8 calc_car_group_pca(const CarBlobGroup_t *group, CarLightResult_t *result);
static float calc_car_group_score(const CarBlobGroup_t *group, const CarLightResult_t *result);
static CarLightResult_t apply_car_target_hold(CarLightResult_t current);
static int16 round_to_i16(float value);
static void draw_crosshair_local(int16 cx, int16 cy, uint16 color);
static void draw_heading_local(int16 cx, int16 cy, float dir_x, float dir_y, uint16 color);
void cam_detect_init(void);
// static void cam_detect_update(void);
static void remove_binary_speckles(uint8 src[CAM_IMG_H][CAM_IMG_W],
                                   uint8 dst[CAM_IMG_H][CAM_IMG_W]);


void cam_detect_init(void)
{
    cam_init_ok = (0 == mt9v03x_init()) ? 1u : 0u;

    memset(img_work, 0, sizeof(img_work));
    memset(img_bin, 0, sizeof(img_bin));
    memset(img_edge, 0, sizeof(img_edge));
    memset(img_blur_src, 0, sizeof(img_blur_src));
    memset(&previous_blob, 0, sizeof(previous_blob));
    memset(&secondary_blob, 0, sizeof(secondary_blob));
    pending_switch_reset();
    beacon_frame_confirm_reset();

    filter_inited = 0u;
    cx_filtered = 0u;
    cy_filtered = 0u;
    car_filter_inited = 0u;
    car_cx_filtered = 0u;
    car_cy_filtered = 0u;
    car_heading_filtered = 0.0f;
    memset(&last_car_result, 0, sizeof(last_car_result));
    car_target_lost_frames = 0u;
    gauss_ready = 0u;
    detect_seq = 0u;
    cam_frame_seen = 0u;
    cam_processed_frame_cnt = 0u;
    cam_no_frame_loop_cnt = 0u;


    memset(&cam_shared_data, 0, sizeof(cam_shared_data));
    cam_shared_data.detect_running = 1u;
    SCB_CleanInvalidateDCache_by_Addr(&cam_shared_data, sizeof(cam_shared_data));

    cam_sm_reset_for_next_frame();
}


#define DISP_IMG_X               (0)   // 图像显示的X坐标起点
#define DISP_IMG_Y               (0)   // 图像显示的Y坐标起点
#define DISP_CROSSHAIR_LEN       (8)


void cam_detect_step(void)
{
    uint16 y = 180;

    cam_sm.max_px = 0u;
    cam_sm.bin_cnt = 0u;
    cam_sm.beacon_blob_count = 0u;
    cam_sm.beacon_pass_count = 0u;
    cam_sm.car_bin_cnt = 0u;
    cam_sm.car_blob_count = 0u;
    cam_sm.car_pass_count = 0u;
    cam_sm.beacon_threshold = BEACON_BIN_THRESHOLD;
    cam_sm.car_threshold = 0u;

    if(mt9v03x_finish_flag)
    {
        SCB_InvalidateDCache_by_Addr(mt9v03x_image[0], MT9V03X_H*MT9V03X_W);
        memcpy((uint8*)img_work,mt9v03x_image,MT9V03X_H*MT9V03X_W);//閸樼喎娴橀崓锟?
        mt9v03x_finish_flag = 0; 
        cam_frame_seen = 1u;
        cam_processed_frame_cnt++;

    }
    else
    {
        cam_no_frame_loop_cnt++;
    }
    img_to_binary_rows(BEACON_BIN_THRESHOLD, 0u, CAM_IMG_H);
    remove_binary_speckles(img_bin, img_blur_src);
    reset_labels();
    first_pass_rows(0u, CAM_IMG_H);
    second_pass_begin();
    second_pass_rows(0u, CAM_IMG_H);
    second_pass_finalize();
    cam_sm.beacon_blob_count = (label_count > 1) ? (uint16)(label_count - 1) : 0u;
    cam_sm.beacon = find_beacon_blob();

    // 第二条链路使用更高阈值提取车灯亮点，再做近邻合并和 PCA 朝向估计。
    // cam_sm.car_threshold = calc_car_bin_threshold(cam_sm.max_px);   
    // cam_sm.car_bin_cnt = count_binary_pixels(cam_sm.car_threshold, 0u, CAM_IMG_H);
    img_to_binary_rows(CAM_SM_CAR_THRESHOOOLD, 0u, CAM_IMG_H);
  // gaussian_blur(img_bin, img_blur_src);
    reset_labels();
    first_pass_rows_car(0u, CAM_IMG_H);
    second_pass_begin();
    second_pass_rows(0u, CAM_IMG_H);
    second_pass_finalize();
    //cam_sm.car.blob = blob_find_largest_in_array();
    cam_sm.car = find_car_light_target();
    detect_seq++;

    write_shared_data(&cam_sm.beacon, &cam_sm.car);
    
    ips200_show_gray_image(DISP_IMG_X, DISP_IMG_Y,
                               (const uint8 *)img_bin,
                               CAM_IMG_W, CAM_IMG_H,
                               CAM_IMG_W, CAM_IMG_H,
                               0);

    if(cam_sm.beacon.area > 0)
    {
        draw_crosshair_local((int16)cam_sm.beacon.x_centroid, (int16)cam_sm.beacon.y_centroid, RGB565_RED);
    }
    if(cam_sm.car.valid)
    {
        draw_crosshair_local((int16)cam_sm.car.blob.x_centroid, (int16)cam_sm.car.blob.y_centroid, RGB565_GREEN);
          draw_heading_local((int16)cam_sm.car.blob.x_centroid, (int16)cam_sm.car.blob.y_centroid,
                           cam_sm.car.dir_x, cam_sm.car.dir_y, RGB565_YELLOW);
        
    //ips200_draw_line((int16)cam_sm.car.blob.x_centroid, (int16)cam_sm.car.blob.y_centroid, (int16)x1, (int16)y1, RGB565_YELLOW);
    }
    
    ips200_show_string(0, y, "B:");
    ips200_show_int(16, y, cam_sm.beacon.x_centroid, 3);
    ips200_show_string(48, y, ",");
    ips200_show_int(56, y, cam_sm.beacon.y_centroid, 3);
    ips200_show_string(96, y, "A:");
    ips200_show_int(112, y, cam_sm.beacon.area, 4);
    ips200_show_string(156, y, "P:");
    ips200_show_int(172, y, cam_sm.beacon_pass_count, 3);

    y += 20;
    ips200_show_string(0, y, "C:");
    ips200_show_int(16, y, cam_sm.car.blob.x_centroid, 3);
    ips200_show_string(48, y, ",");
    ips200_show_int(56, y, cam_sm.car.blob.y_centroid, 3);
    ips200_show_string(96, y, "A:");
    ips200_show_int(112, y, cam_sm.car.blob.area, 4);
    ips200_show_string(156, y, "P:");
    ips200_show_int(172, y, cam_sm.car_pass_count, 3);

    // y += 20;
    // ips200_show_string(0, y, "HDG:");     
    // ips200_show_int(32, y, cam_sm.car.heading_deg, 4);   // 显示车灯朝向角度，单位为度
    // ips200_show_string(88, y, "EL:");
    // ips200_show_int(112, y, cam_sm.car.err_long_px, 4);  // 显示车灯纵向误差，单位为像素
    // ips200_show_string(152, y, "ET:");
    // ips200_show_int(176, y, cam_sm.car.err_lat_px, 4);   // 显示车灯横向误差，单位为像素
                           
  }



static void remove_binary_speckles(uint8 src[CAM_IMG_H][CAM_IMG_W],
                                   uint8 dst[CAM_IMG_H][CAM_IMG_W])
{
    int y, x, dy, dx;

    memset(dst, 0, CAM_IMG_H * CAM_IMG_W);

    for(y = 1; y < CAM_IMG_H - 1; y++)
    {
        for(x = 1; x < CAM_IMG_W - 1; x++)
        {
            uint8 cnt = 0;

            if(src[y][x] != 255u)
            {
                continue;
            }

            for(dy = -1; dy <= 1; dy++)
            {
                for(dx = -1; dx <= 1; dx++)
                {
                    if((dy != 0 || dx != 0) && src[y + dy][x + dx] == 255u)
                    {
                        cnt++;
                    }
                }
            }

            // 至少有 2 个白色邻居才保留，可按实际调成 1/2/3
            dst[y][x] = (cnt >= 2u) ? 255u : 0u;
        }
    }
}


static void cam_sm_reset_for_next_frame(void)
{
    cam_sm.stage = CAM_STAGE_WAIT_FRAME;
    cam_sm.row_idx = 0u;
    cam_sm.max_px = 0u;
    cam_sm.bin_cnt = 0u;
    cam_sm.beacon_blob_count = 0u;
    cam_sm.beacon_pass_count = 0u;
    cam_sm.car_bin_cnt = 0u;
    cam_sm.car_blob_count = 0u;
    cam_sm.car_pass_count = 0u;
    cam_sm.edge_cnt = 0u;
    cam_sm.sum_x = 0u;
    cam_sm.sum_y = 0u;
    cam_sm.white_cnt = 0u;
    cam_sm.close_range_hit = 0u;
    cam_sm.beacon_threshold = BEACON_BIN_THRESHOLD;
    //cam_sm.car_threshold = 0u;
    memset(&cam_sm.beacon, 0, sizeof(cam_sm.beacon));
    memset(&cam_sm.car, 0, sizeof(cam_sm.car));
}

static void cam_sm_publish_result(void)
{
    cam_shared_data.dbg_max_pixel = cam_sm.max_px;    //最大像素值
    cam_shared_data.dbg_avg_pixel = calc_avg_brightness();   
    cam_shared_data.dbg_bin_count = cam_sm.bin_cnt;    //二值化白色像素数量

    if(cam_sm.close_range_hit)
    {
        cam_shared_data.dbg_edge_count = 0u;
        cam_shared_data.dbg_blob_count = 0u;
        cam_shared_data.dbg_pass_count = 0u;
    }
    else
    {
        cam_shared_data.dbg_edge_count = cam_sm.edge_cnt;
        cam_shared_data.dbg_blob_count = (label_count > 1) ? (uint16)(label_count - 1) : 0u;
        cam_shared_data.dbg_pass_count = 0u;
    }

    detect_seq++;
    write_shared_data(&cam_sm.beacon, &cam_sm.car);
}

static void img_to_binary_rows(uint8 threshold, uint16 row_begin, uint16 row_end)
{
    uint16 i = 0;
    uint16 j = 0;
    uint16 white_cnt = 0u;

    for(i = row_begin; i < row_end; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            uint8 px = img_work[i][j];
            if(px > cam_sm.max_px)
            {
                cam_sm.max_px = px;
            }

            if(px > threshold)
            {
                img_bin[i][j] = 255u;
                white_cnt++;
            }
            else
            {
                img_bin[i][j] = 0u;
            }
        }
    }

    // 低阈值统计给信标通道，高阈值统计给车灯通道。
    if((cam_sm.car_threshold > 0u) && (threshold == cam_sm.car_threshold))
    {
        cam_sm.car_bin_cnt = white_cnt;
    }
    else
    {
        cam_sm.bin_cnt = white_cnt;
    }
}

static uint16 count_binary_pixels(uint8 threshold, uint16 row_begin, uint16 row_end)   // 仅统计二值化白色像素数量，避免重复遍历。
{
    uint16 i = 0u;
    uint16 j = 0u;
    uint16 white_cnt = 0u;

    for(i = row_begin; i < row_end; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            if(img_work[i][j] > threshold)
            {
                white_cnt++;
            }
        }
    }

    return white_cnt;
}

static uint8 calc_avg_brightness(void)
{
    uint32 sum = 0u;
    int i = 0;
    int j = 0;

    for(i = 0; i < CAM_IMG_H; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            sum += img_work[i][j];
        }
    }

    return (uint8)(sum / (uint32)(CAM_IMG_H * CAM_IMG_W));
}

static float gaussian_kernel[GAUSSIAN_KERNEL_SIZE][GAUSSIAN_KERNEL_SIZE];

static void gaussian_blur(unsigned char input[MT9V03X_H][MT9V03X_W], unsigned char output[MT9V03X_H][MT9V03X_W]) {
    int i, j, x, y;
    float sum;

    for (i = 0; i < MT9V03X_H; i++) {
        for (j = 0; j < MT9V03X_W; j++) {
            sum = 0.0;
            for (x = 0; x < GAUSSIAN_KERNEL_SIZE; x++) {
                for (y = 0; y < GAUSSIAN_KERNEL_SIZE; y++) {
                    int xi = i + x - (GAUSSIAN_KERNEL_SIZE / 2);
                    int yj = j + y - (GAUSSIAN_KERNEL_SIZE / 2);
                    if (xi >= 0 && xi < MT9V03X_H && yj >= 0 && yj < MT9V03X_W) {
                        sum += input[xi][yj] * gaussian_kernel[x][y];
                    }
                }
            }
            output[i][j] = (unsigned char)sum;
        }
    }
}


static void calculate_gaussian_kernel() {
    float sum = 0.0;
    int i, j;

    for (i = 0; i < GAUSSIAN_KERNEL_SIZE; i++) {
        for (j = 0; j < GAUSSIAN_KERNEL_SIZE; j++) {
            float x = i - (GAUSSIAN_KERNEL_SIZE / 2);
            float y = j - (GAUSSIAN_KERNEL_SIZE / 2);
            gaussian_kernel[i][j] = (1 / (2 * PI * GAUSSIAN_SIGMA * GAUSSIAN_SIGMA)) *
                                    exp(-(x * x + y * y) / (2 * GAUSSIAN_SIGMA * GAUSSIAN_SIGMA));
            sum += gaussian_kernel[i][j];
        }
    }

    // 褰掍竴鍖?
    for (i = 0; i < GAUSSIAN_KERNEL_SIZE; i++) {
        for (j = 0; j < GAUSSIAN_KERNEL_SIZE; j++) {
            gaussian_kernel[i][j] /= sum;
        }
    }
}

static void do_gaussian_blur_rows(uint16 row_begin, uint16 row_end)   
{
    uint16 i = 0;
    uint16 j = 0;
    uint16 x = 0;
    uint16 y = 0;
    int half = (int)(GAUSSIAN_KERNEL_SIZE / 2);

    for(i = row_begin; i < row_end; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            float sum = 0.0f;

            for(x = 0u; x < GAUSSIAN_KERNEL_SIZE; x++)
            {
                for(y = 0u; y < GAUSSIAN_KERNEL_SIZE; y++)
                {
                    int xi = (int)i + (int)x - half;
                    int yj = (int)j + (int)y - half;
                    if(xi >= 0 && xi < CAM_IMG_H && yj >= 0 && yj < CAM_IMG_W)
                    {
                        sum += (float)img_blur_src[(uint16)xi][(uint16)yj] * gauss_kern[x][y];
                    }
                }
            }

            img_bin[i][j] = (uint8)sum;
        }
    }
}

static void reset_labels(void)
{
    int i = 0;

    memset(labels, 0, sizeof(labels));
    for(i = 0; i < MAX_BLOB_COUNT; i++)
    {
        label_equiv[i] = i;
    }
    label_count = 1; // Keep 0 as background for every frame.
}

static int find_root(int label)
{
    while(label != label_equiv[label])
    {
        label = label_equiv[label];
    }
    return label;
}

static void union_labels(int a, int b)
{
    int ra = find_root(a);
    int rb = find_root(b);

    if(ra != rb)
    {
        label_equiv[rb] = ra;
    }
}

static void first_pass_rows(uint16 row_begin, uint16 row_end)   // 第一遍扫描，给每个连通域的像素赋予临时标签，并记录标签等价关系。
{
    uint16 i = 0;
    uint16 j = 0;

    for(i = row_begin; i < row_end; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            if(img_blur_src[i][j] == 255u)     //img_bin
            {
                int left = (j > 0) ? labels[i][j - 1] : 0;
                int top = (i > 0) ? labels[i - 1][j] : 0;

                if(left == 0 && top == 0)
                {
                    if(label_count < MAX_BLOB_COUNT)
                    {
                        // New foreground blob always gets label >= 1.
                        labels[i][j] = (uint16)label_count;
                        label_count++;
                    }
                }
                else if(left > 0 && top > 0)
                {
                    labels[i][j] = (left < top) ? left : top;
                    if(left < MAX_BLOB_COUNT && top < MAX_BLOB_COUNT)
                    {
                        union_labels(left, top);
                    }
                }
                else
                {
                    labels[i][j] = (left > 0) ? left : top;
                }
            }
        }
    }
}

static void first_pass_rows_car(uint16 row_begin, uint16 row_end)   // 第一遍扫描，给每个连通域的像素赋予临时标签，并记录标签等价关系。
{
    uint16 i = 0;
    uint16 j = 0;

    for(i = row_begin; i < row_end; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            if(img_bin[i][j] == 255u)     //img_bin
            {
                int left = (j > 0) ? labels[i][j - 1] : 0;
                int top = (i > 0) ? labels[i - 1][j] : 0;

                if(left == 0 && top == 0)
                {
                    if(label_count < MAX_BLOB_COUNT)
                    {
                        // New foreground blob always gets label >= 1.
                        labels[i][j] = (uint16)label_count;
                        label_count++;
                    }
                }
                else if(left > 0 && top > 0)
                {
                    labels[i][j] = (left < top) ? left : top;
                    if(left < MAX_BLOB_COUNT && top < MAX_BLOB_COUNT)
                    {
                        union_labels(left, top);
                    }
                }
                else
                {
                    labels[i][j] = (left > 0) ? left : top;
                }
            }
        }
    }
}


static void second_pass_begin(void)
{
    int i = 0;

    for(i = 0; i < MAX_BLOB_COUNT; i++)
    {
        blobs[i].area = 0;
        blobs[i].x_min = CAM_IMG_W;
        blobs[i].x_max = 0;
        blobs[i].y_min = CAM_IMG_H;
        blobs[i].y_max = 0;
        blobs[i].x_centroid = 0;
        blobs[i].y_centroid = 0;
        blobs[i].brightness = 0;
        blobs[i].aspect_ratio = 0.0f;
    }

    
}

static void second_pass_rows(uint16 row_begin, uint16 row_end)   // 第二遍扫描，计算每个连通域的属性，如面积、边界框、质心坐标、亮度总和等。
{
    uint16 i = 0;
    uint16 j = 0;

    for(i = row_begin; i < row_end; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            if(labels[i][j] > 0 && labels[i][j] < MAX_BLOB_COUNT)
            {
                int root = find_root(labels[i][j]);
                if(root < MAX_BLOB_COUNT)
                {
                    labels[i][j] = root;
                    blobs[root].area++;
                    if(j < blobs[root].x_min) blobs[root].x_min = j;
                    if(j > blobs[root].x_max) blobs[root].x_max = j;
                    if(i < blobs[root].y_min) blobs[root].y_min = i;
                    if(i > blobs[root].y_max) blobs[root].y_max = i;
                    blobs[root].x_centroid += j;
                    blobs[root].y_centroid += i;
                    blobs[root].brightness += img_work[i][j];
                }
            }
        }
    }
}

static void second_pass_finalize(void)     // 计算每个连通域的最终属性，如质心坐标、亮度均值、宽高比等。
{
    int i = 0;
    for(i = 1; i < label_count && i < MAX_BLOB_COUNT; i++)
    {
        if(blobs[i].area > 0)
        {
            int width = blobs[i].x_max - blobs[i].x_min + 1;
            int height = blobs[i].y_max - blobs[i].y_min + 1;

            blobs[i].x_centroid /= blobs[i].area;     //质心坐标归一化
            blobs[i].y_centroid /= blobs[i].area;     //质心坐标归一化
            blobs[i].brightness /= blobs[i].area;    //亮度归一化
            if(height > 0)
            {
                blobs[i].aspect_ratio = (float)width / (float)height;
            }
        }
    }
}

static float calc_circularity(Blob_t blob)
{
    int w = blob.x_max - blob.x_min + 1;
    int h = blob.y_max - blob.y_min + 1;
    float radius = sqrtf((float)(w * w + h * h)) / 2.0f;
    float ideal = 3.1415926f * radius * radius;

    if(ideal == 0.0f)
    {
        return 0.0f;
    }

    return (float)blob.area / ideal;
}

static int is_reflective(Blob_t blob)    //简单的反光检测，亮度均值高且方差大的blob很可能是反光点
{
    uint32 sum = 0u;
    uint32 sum_sq = 0u;
    int count = 0;
    int y = 0;
    int x = 0;

    for(y = blob.y_min; y <= blob.y_max && y < CAM_IMG_H; y++)
    {
        for(x = blob.x_min; x <= blob.x_max && x < CAM_IMG_W; x++)
        {
            uint8 p = img_work[y][x];
            sum += p;      //亮度总和
            sum_sq += (uint32)p * p; //亮度平方和
            count++;      //像素数量
        }
    }

    if(count == 0)
    {
        return 0;
    }

    {
        float mean = (float)sum / (float)count; //亮度均值
        float var = (float)sum_sq / (float)count - mean * mean; //亮度方差
        float std = sqrtf(var);
        return (mean > 180.0f && std > 30.0f) ? 1 : 0;
    }
}

static float calc_contrast(Blob_t blob)
{
    uint32 sc = 0u;
    uint32 ss = 0u;
    int cc = 0;
    int cs = 0;
    int y = 0;
    int x = 0;
    int sy0 = (blob.y_min - 10 > 0) ? (blob.y_min - 10) : 0;
    int sy1 = (blob.y_max + 10 < CAM_IMG_H) ? (blob.y_max + 10) : (CAM_IMG_H - 1);
    int sx0 = (blob.x_min - 10 > 0) ? (blob.x_min - 10) : 0;
    int sx1 = (blob.x_max + 10 < CAM_IMG_W) ? (blob.x_max + 10) : (CAM_IMG_W - 1);

    for(y = blob.y_min; y <= blob.y_max && y < CAM_IMG_H; y++)
    {
        for(x = blob.x_min; x <= blob.x_max && x < CAM_IMG_W; x++)
        {
            sc += img_work[y][x];
            cc++;
        }
    }

    for(y = sy0; y <= sy1; y++)
    {
        for(x = sx0; x <= sx1; x++)
        {
            if(x < blob.x_min || x > blob.x_max || y < blob.y_min || y > blob.y_max)
            {
                ss += img_work[y][x];
                cs++;
            }
        }
    }

    if(cc == 0 || cs == 0)
    {
        return 0.0f;
    }

    {
        float ac = (float)sc / (float)cc;
        float as = (float)ss / (float)cs;
        if(as == 0.0f)
        {
            return 0.0f;
        }
        return ac / as;
    }
}

static float clampf_local(float v, float lo, float hi)
{
    if(v < lo)
    {
        return lo;
    }
    if(v > hi)
    {
        return hi;
    }
    return v;
}

static float calc_nihe_y(const Blob_t *blob)
{
    float y = (float)blob->y_centroid;
    float x = (float)blob->x_centroid;

#if (NIHE_Y_COMP_MODE == 0)
    return y;
#elif (NIHE_Y_COMP_MODE == 1)
    if(blob->area > NIHE_LEGACY_BIG_AREA)
    {
        y += NIHE_LEGACY_BIG_OFFSET;
    }
    else if(blob->area < NIHE_LEGACY_SMALL_AREA)
    {
        y += NIHE_LEGACY_SMALL_OFFSET;
    }
    return y;
#else
    {
        float cx = (float)CAM_IMG_CENTER_X;
        float cy = (float)CAM_IMG_CENTER_Y;
        // 以画面中心为原点，计算 blob 质心的归一化坐标。
        float nx = (x - cx) / cx;
        float ny = (y - cy) / cy;
        float r2 = nx * nx + ny * ny;   // 归一化半径的平方
        // 反畸变函数，近似为 1 + k1*r^2 + k2*r^4 的形式。注意这里是反畸变，k1/k2 应该是正值。
        float radial = 1.0f + NIHE_FISHEYE_INV_K1 * r2 + NIHE_FISHEYE_INV_K2 * r2 * r2;
        float ny_corr = ny * radial;

        // 超广角边缘处会有 x-y 耦合，给一项温和补偿。
        ny_corr += NIHE_FISHEYE_X_COUPLE * nx * nx * ((ny >= 0.0f) ? 1.0f : -1.0f);
        y = cy + ny_corr * cy;  //原始坐标

#if (NIHE_FISHEYE_KEEP_AREA_BIAS == 1)
        // 可选：保留面积偏移校正
        if(blob->area > NIHE_LEGACY_BIG_AREA)
        {
            y += NIHE_FISHEYE_BIG_OFFSET;
        }
        else if(blob->area < NIHE_LEGACY_SMALL_AREA)
        {
            y += NIHE_FISHEYE_SMALL_OFFSET;
        }
#endif

        return clampf_local(y, 0.0f, (float)(CAM_IMG_H - 1));
    }
#endif
}

static float calc_equiv_diameter(int area)
{
    if(area <= 0)
    {
        return 0.0f;
    }

    return 2.0f * sqrtf((float)area / 3.1415926f);
}

static float calc_track_consistency(const Blob_t *blob)    // 计算跟踪一致性
{
    int dx = 0;
    int dy = 0;
    int min_area = 0;
    int max_area = 0;
    float pos_score = 0.0f;
    float area_score = 0.0f;

    if((NULL == blob) || (blob->area <= 0) || (previous_blob.area <= 0))
    {
        return 0.0f;
    }

    dx = abs((int)blob->x_centroid - (int)previous_blob.x_centroid);
    dy = abs((int)blob->y_centroid - (int)previous_blob.y_centroid);
    pos_score = 1.0f - clampf_local((float)(dx + dy) / (float)(BEACON_SEARCH_RADIUS * 2), 0.0f, 1.0f);

    min_area = (blob->area < previous_blob.area) ? blob->area : previous_blob.area;
    max_area = (blob->area > previous_blob.area) ? blob->area : previous_blob.area;
    if(max_area > 0)
    {
        area_score = (float)min_area / (float)max_area;
    }

    return 0.6f * pos_score + 0.4f * area_score;
}

static int blob_passes_beacon_filter(const Blob_t *blob, int is_bright, float nihe, float circularity, float contrast, float fill_ratio)   //判断blob是否通过信标过滤条件
{
    float ar = 0.0f;
    float min_contrast = 0.0f;
    float min_brightness = 0.0f;

    if(fill_ratio < 0.50f && blob->area < 5)  //过于稀疏的小blob不太可能是信标
    {
        return 0;
    }



    if((NULL == blob) || (blob->area <= 0))
    {
        return 0;
    }

    ar = blob->aspect_ratio;   //宽高比
    if(nihe < BEACON_MIN_NIHE_Y)
    {
        return 0;
    }

    if(ar < 0.55f || ar > 2.2f)
    {
        return 0;
    }

    if(circularity < 0.32f )  //过于细长或不规则的blob不太可能是信标
    {
        return 0;
    }

    if((blob->area >= 15 || nihe >= 50.0f) && (ar < 0.50f || ar > 2.2f))
    {
        return 0;
    }

    if((blob->area >= 20) && (circularity < 0.38f))
    {
        return 0;
    }

    min_contrast = is_bright ? ((blob->area < 15) ? 1.10f : 1.25f)
                             : ((blob->area < 15) ? 1.02f : 1.08f);
    if(contrast < min_contrast)
    {
        return 0;
    }

    min_brightness = is_bright ? ((blob->area < 12) ? 12.0f : 16.0f)
                               : ((blob->area < 12) ? 3.0f : 5.0f);
    if((float)blob->brightness < min_brightness)
    {
        return 0;
    }

    if((blob->brightness > 250) && (blob->area < 6))
    {
        return 0;
    }

    return 1;
}

static float calc_near_score(const Blob_t *blob, float nihe, float circularity, float contrast)
{
    int width = 0;
    int height = 0;
    float fill_ratio = 0.0f;
    float size_score = 0.0f;
    float y_score = 0.0f;
    float track_score = 0.0f;
    float conf_score = 0.0f;
    float penalty = 0.0f;

    if((NULL == blob) || (blob->area <= 0))
    {
        return -1000000.0f;
    }



    size_score = 5.0f * calc_equiv_diameter(blob->area);
    y_score = 0.18f * nihe;
    track_score = 6.0f * calc_track_consistency(blob);
    conf_score = 12.0f * clampf_local(circularity, 0.0f, 1.0f);
    conf_score += 4.0f * clampf_local(contrast - 1.0f, 0.0f, 1.5f);
    conf_score += 2.0f * clampf_local((float)blob->brightness / 255.0f, 0.0f, 1.0f);

    if(blob->x_min <= 1 || blob->y_min <= 1 || blob->x_max >= (CAM_IMG_W - 2) || blob->y_max >= (CAM_IMG_H - 2))
    {
        penalty += 6.0f;
    }

    if(fill_ratio < 0.50f )
    {
        penalty += (0.50f - fill_ratio) * 35.0f;
    }

    if(blob->brightness > 245)
    {
        penalty += 4.0f;
    }

    if((blob->area > 25) && (circularity < 0.6f))
    {
        penalty += 6.0f;
    }

    if((width > height * 3) || (height > width * 3))
    {
        penalty += 6.0f;
    }

    return size_score + y_score + track_score + conf_score - penalty;
}

static void ranked_blob_reset(RankedBlob_t *ranked)    // 重置排名信息
{
    if(NULL != ranked)
    {
        memset(&ranked->blob, 0, sizeof(ranked->blob));
        ranked->score = -1000000.0f;
        ranked->track_score = 0.0f;
    }
}

static void ranked_blob_consider(RankedBlob_t *best, RankedBlob_t *second, const Blob_t *blob, float score, float track_score)
{
    if((NULL == best) || (NULL == second) || (NULL == blob))
    {
        return;
    }

    if(score > best->score)
    {
        *second = *best;
        best->blob = *blob;
        best->score = score;
        best->track_score = track_score;
    }
    else if(score > second->score)
    {
        second->blob = *blob;
        second->score = score;
        second->track_score = track_score;
    }
}

static int blob_matches_target(const Blob_t *lhs, const Blob_t *rhs, int radius)
{
    int dx = 0;
    int dy = 0;

    if((NULL == lhs) || (NULL == rhs) || (lhs->area <= 0) || (rhs->area <= 0))
    {
        return 0;
    }

    dx = abs((int)lhs->x_centroid - (int)rhs->x_centroid);
    dy = abs((int)lhs->y_centroid - (int)rhs->y_centroid);

    return (dx <= radius) && (dy <= radius);
}

static void beacon_frame_confirm_reset(void)
{
    memset(&beacon_candidate_blob, 0, sizeof(beacon_candidate_blob));
    memset(&beacon_confirmed_blob, 0, sizeof(beacon_confirmed_blob));
    beacon_candidate_frames = 0u;
    beacon_confirmed_valid = 0u;
    beacon_lost_frames = 0u;
}

static Blob_t apply_beacon_frame_confirm(Blob_t current)
{
    Blob_t empty = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};

    if(current.area <= 0)
    {
        memset(&beacon_candidate_blob, 0, sizeof(beacon_candidate_blob));
        beacon_candidate_frames = 0u;

        if(beacon_confirmed_valid && (beacon_lost_frames < BEACON_FRAME_HOLD_FRAMES))
        {
            beacon_lost_frames++;
            return beacon_confirmed_blob;
        }

        memset(&beacon_confirmed_blob, 0, sizeof(beacon_confirmed_blob));
        beacon_confirmed_valid = 0u;
        beacon_lost_frames = 0u;
        return empty;
    }

    beacon_lost_frames = 0u;

    if(beacon_confirmed_valid &&
       blob_matches_target(&current, &beacon_confirmed_blob, BEACON_FRAME_MATCH_RADIUS))
    {
        beacon_confirmed_blob = current;
        beacon_candidate_blob = current;
        beacon_candidate_frames = BEACON_FRAME_CONFIRM_FRAMES;
        return current;
    }

    if((beacon_candidate_frames > 0u) &&
       blob_matches_target(&current, &beacon_candidate_blob, BEACON_FRAME_MATCH_RADIUS))
    {
        if(beacon_candidate_frames < 255u)
        {
            beacon_candidate_frames++;
        }
        beacon_candidate_blob = current;
    }
    else
    {
        beacon_candidate_blob = current;
        beacon_candidate_frames = 1u;
    }

    if(beacon_candidate_frames >= BEACON_FRAME_CONFIRM_FRAMES)
    {
        beacon_confirmed_blob = current;
        beacon_confirmed_valid = 1u;
        return current;
    }

    if(beacon_confirmed_valid)
    {
        return beacon_confirmed_blob;
    }

    return empty;
}

static void pending_switch_reset(void)
{
    memset(&pending_switch.blob, 0, sizeof(pending_switch.blob));
    pending_switch.confirm_cnt = 0u;
}

static uint8 pending_switch_consider(const Blob_t *candidate)
{
    if((NULL == candidate) || (candidate->area <= 0))
    {
        pending_switch_reset();
        return 0u;
    }

    if(blob_matches_target(candidate, &pending_switch.blob, BEACON_SWITCH_MATCH_RADIUS))
    {
        if(pending_switch.confirm_cnt < 255u)
        {
            pending_switch.confirm_cnt++;
        }
    }
    else
    {
        pending_switch.blob = *candidate;
        pending_switch.confirm_cnt = 1u;
    }

    return pending_switch.confirm_cnt;
}

static void apply_rank_switch_hysteresis(RankedBlob_t *best, RankedBlob_t *second)
{
    uint8 confirm_cnt = 0u;
    int prev_is_best = 0;
    int prev_is_second = 0;
    float score_gap = 0.0f;

    if((NULL == best) || (NULL == second))
    {
        return;
    }

    if((previous_blob.area <= 0) || (best->blob.area <= 0))
    {
        pending_switch_reset();
        return;
    }

    prev_is_best = blob_matches_target(&best->blob, &previous_blob, BEACON_SWITCH_MATCH_RADIUS);
    if(prev_is_best)
    {
        pending_switch_reset();
        return;
    }

    prev_is_second = blob_matches_target(&second->blob, &previous_blob, BEACON_SWITCH_MATCH_RADIUS);
    if(!prev_is_second)
    {
        pending_switch_reset();
        return;
    }

    score_gap = best->score - second->score;
    if(score_gap > BEACON_SWITCH_CONFIRM_SCORE_GAP)
    {
        pending_switch_reset();
        return;
    }

    confirm_cnt = pending_switch_consider(&best->blob);
    if(confirm_cnt < BEACON_SWITCH_CONFIRM_FRAMES)
    {
        RankedBlob_t keep_tmp = *best;
        *best = *second;
        *second = keep_tmp;
    }
    else
    {
        pending_switch_reset();
    }
}

// static uint8 calc_car_bin_threshold(uint8 max_px)   //根据当前最大像素值计算车灯二值化阈值，确保在信标阈值基础上有一定余量，并且不超过预设范围。
// {
//     int threshold = (int)max_px - CAR_BIN_THRESHOLD_OFFSET;
//     int min_threshold = (int)BEACON_BIN_THRESHOLD + CAR_BIN_THRESHOLD_MARGIN;

//     if(threshold < min_threshold)
//     {
//         threshold = min_threshold;
//     }
//     if(threshold < (int)CAR_BIN_THRESHOLD_MIN)
//     {
//         threshold = (int)CAR_BIN_THRESHOLD_MIN;
//     }
//     if(threshold > (int)CAR_BIN_THRESHOLD_MAX)
//     {
//         threshold = (int)CAR_BIN_THRESHOLD_MAX;
//     }

//     return (uint8)threshold;
// }

static int blob_passes_car_light_filter(const Blob_t *blob, uint8 threshold)
{
    int width = 0;
    int height = 0;
    int bbox_area = 0;
    float aspect_ratio = 0.0f;
    float fill_ratio = 0.0f;

    if((NULL == blob) || (blob->area < CAR_LIGHT_MIN_AREA))
    {
        return 0;
    }

    width = blob->x_max - blob->x_min + 1;
    height = blob->y_max - blob->y_min + 1;
    if((width <= 1) && (height <= 1))
    {
        return 0;
    }
    if((width <= 0) || (height <= 0))
    {
        return 0;
    }

    bbox_area = width * height;
    aspect_ratio = (float)width / (float)height;
    fill_ratio = (float)blob->area / (float)bbox_area;

    if((blob->area >= CAR_LIGHT_ROUND_MIN_AREA) &&
       (aspect_ratio >= CAR_LIGHT_ROUND_AR_MIN) &&
       (aspect_ratio <= CAR_LIGHT_ROUND_AR_MAX) )
       //&&(fill_ratio >= CAR_LIGHT_ROUND_FILL_MIN))
    {
        return 0;
    }

    if((blob->brightness + 5) < threshold)
    {
        return 0;
    }

    if((width > 80) || (height > 50))
    {
        return 0;
    }

    if(((blob->x_min <= 1) || (blob->y_min <= 1) ||
        (blob->x_max >= (CAM_IMG_W - 2)) || (blob->y_max >= (CAM_IMG_H - 2))) &&
       (blob->area < 10))
    {
        return 0;
    }

    return 1;
}

static void car_group_reset(CarBlobGroup_t *group)
{
    if(NULL != group)
    {
        memset(group, 0, sizeof(*group));
    }
}

static void car_group_add_blob(CarBlobGroup_t *group, uint16 label_id, const Blob_t *blob)
{
    uint32 sum_x = 0u;
    uint32 sum_y = 0u;
    uint32 sum_b = 0u;
    uint32 new_area = 0u;
    int width = 0;
    int height = 0;

    if((NULL == group) || (NULL == blob) || (blob->area <= 0))
    {
        return;
    }

    if(!group->valid)
    {
        group->valid = 1u;
        group->blob = *blob;
    }
    else
    {
        new_area = (uint32)group->blob.area + (uint32)blob->area;
        if(0u == new_area)
        {
            return;
        }

        sum_x = (uint32)group->blob.x_centroid * (uint32)group->blob.area
              + (uint32)blob->x_centroid * (uint32)blob->area;
        sum_y = (uint32)group->blob.y_centroid * (uint32)group->blob.area
              + (uint32)blob->y_centroid * (uint32)blob->area;
        sum_b = (uint32)group->blob.brightness * (uint32)group->blob.area
              + (uint32)blob->brightness * (uint32)blob->area;

        group->blob.area = (int)new_area;
        group->blob.x_centroid = (uint16)(sum_x / new_area);
        group->blob.y_centroid = (uint16)(sum_y / new_area);
        group->blob.brightness = (int)(sum_b / new_area);

        if(blob->x_min < group->blob.x_min) group->blob.x_min = blob->x_min;
        if(blob->x_max > group->blob.x_max) group->blob.x_max = blob->x_max;
        if(blob->y_min < group->blob.y_min) group->blob.y_min = blob->y_min;
        if(blob->y_max > group->blob.y_max) group->blob.y_max = blob->y_max;
    }

    width = group->blob.x_max - group->blob.x_min + 1;
    height = group->blob.y_max - group->blob.y_min + 1;
    if(height > 0)
    {
        group->blob.aspect_ratio = (float)width / (float)height;
    }

    if(group->label_count < CAR_GROUP_MAX_LABELS)
    {
        group->label_ids[group->label_count++] = label_id;
    }
}

static int car_group_contains_label(const CarBlobGroup_t *group, uint16 label_id)   //
{
    uint8 i = 0u;

    if((NULL == group) || (!group->valid) || (0u == label_id))
    {
        return 0;
    }

    for(i = 0u; i < group->label_count; i++)
    {
        if(group->label_ids[i] == label_id)
        {
            return 1;
        }
    }

    return 0;
}

static int calc_bbox_gap(int lhs_min, int lhs_max, int rhs_min, int rhs_max)
{
    if(rhs_min > lhs_max)
    {
        return rhs_min - lhs_max - 1;
    }
    if(lhs_min > rhs_max)
    {
        return lhs_min - rhs_max - 1;
    }

    return 0;
}

static int blob_can_join_car_group(const Blob_t *blob, const CarBlobGroup_t *group)
{
    int dx = 0;
    int dy = 0;
    int gap_x = 0;
    int gap_y = 0;

    if((NULL == blob) || (NULL == group) || (!group->valid))
    {
        return 0;
    }

    dx = abs((int)blob->x_centroid - (int)group->blob.x_centroid);
    dy = abs((int)blob->y_centroid - (int)group->blob.y_centroid);
    gap_x = calc_bbox_gap(blob->x_min, blob->x_max, group->blob.x_min, group->blob.x_max);
    gap_y = calc_bbox_gap(blob->y_min, blob->y_max, group->blob.y_min, group->blob.y_max);

    return (((dx <= CAR_GROUP_MERGE_DX) && (dy <= CAR_GROUP_MERGE_DY)) ||
            ((gap_x <= CAR_GROUP_MERGE_GAP_X) && (gap_y <= CAR_GROUP_MERGE_GAP_Y)));
}

static uint8 calc_car_axis_width_metrics(const CarBlobGroup_t *group,
                                          float cx,
                                          float cy,
                                          float e2x,
                                          float e2y,
                                          float *axis_span,
                                          float *w_pos,
                                          float *w_neg)
{
    uint16 y = 0u;
    uint16 x = 0u;
    uint16 neg_count = 0u;
    uint16 pos_count = 0u;
    float e1x = -e2y;
    float e1y = e2x;
    float min_e2 = 1000000.0f;
    float max_e2 = -1000000.0f;
    float pos_min_e1 = 1000000.0f;
    float pos_max_e1 = -1000000.0f;
    float neg_min_e1 = 1000000.0f;
    float neg_max_e1 = -1000000.0f;

    if((NULL == group) || (NULL == axis_span) || (NULL == w_pos) || (NULL == w_neg))
    {
        return 0u;
    }

    for(y = 0u; y < CAM_IMG_H; y++)
    {
        for(x = 0u; x < CAM_IMG_W; x++)
        {
            if(car_group_contains_label(group, labels[y][x]))
            {
                float dx = (float)x - cx;
                float dy = (float)y - cy;
                float proj_e2 = dx * e2x + dy * e2y;      // 沿 e2 投影，用正负号把 V 型灯板分成两半
                float proj_e1 = dx * e1x + dy * e1y;      // 沿 e1 投影，用最大最小值量这一半横向展开宽度

                if(proj_e2 < min_e2) min_e2 = proj_e2;
                if(proj_e2 > max_e2) max_e2 = proj_e2;

                if(proj_e2 >= 0.0f)
                {
                    if(proj_e1 < pos_min_e1) pos_min_e1 = proj_e1;
                    if(proj_e1 > pos_max_e1) pos_max_e1 = proj_e1;
                    pos_count++;
                }
                else
                {
                    if(proj_e1 < neg_min_e1) neg_min_e1 = proj_e1;
                    if(proj_e1 > neg_max_e1) neg_max_e1 = proj_e1;
                    neg_count++;
                }
            }
        }
    }

    if((pos_count < CAR_PCA_HALF_MIN_PIXELS) || (neg_count < CAR_PCA_HALF_MIN_PIXELS))
    {
        return 0u;
    }

    *axis_span = max_e2 - min_e2;
    if(*axis_span < CAR_PCA_MIN_AXIS_SPAN)
    {
        return 0u;
    }

    *w_pos = pos_max_e1 - pos_min_e1;
    *w_neg = neg_max_e1 - neg_min_e1;
    return 1u;
}

static uint8 calc_car_group_pca(const CarBlobGroup_t *group, CarLightResult_t *result)
{
    uint16 y = 0u;
    uint16 x = 0u;
    uint32 count = 0u;
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_xx = 0.0f;
    float sum_yy = 0.0f;
    float sum_xy = 0.0f;
    float cx = 0.0f;
    float cy = 0.0f;
    float mu20 = 0.0f;
    float mu02 = 0.0f;
    float mu11 = 0.0f;
    float major = 0.0f;
    float theta = 0.0f;
    float pc0x = 0.0f;
    float pc0y = 0.0f;
    float pc1x = 0.0f;
    float pc1y = 0.0f;
    float ux = 0.0f;
    float uy = 0.0f;
    float span0 = 0.0f;
    float span1 = 0.0f;
    float w_pos0 = 0.0f;
    float w_neg0 = 0.0f;
    float w_pos1 = 0.0f;
    float w_neg1 = 0.0f;
    float w_pos = 0.0f;
    float w_neg = 0.0f;
    float score0 = -1.0f;
    float score1 = -1.0f;
    uint8 valid0 = 0u;
    uint8 valid1 = 0u;
    Blob_t merged = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};

    if((NULL == group) || (NULL == result) || (!group->valid) || (group->blob.area < CAR_GROUP_MIN_AREA))
    {
        return 0u;
    }

    memset(result, 0, sizeof(*result));

    for(y = 0u; y < CAM_IMG_H; y++)
    {
        for(x = 0u; x < CAM_IMG_W; x++)
        {
            if(car_group_contains_label(group, labels[y][x]))
            {
                float fx = (float)x;
                float fy = (float)y;

                //一阶矩（中心矩）
                sum_x += fx;    //x坐标总和
                sum_y += fy;    //y坐标总和

                //二阶矩(协方差矩阵)
                sum_xx += fx * fx;   //x坐标平方和
                sum_yy += fy * fy;   //y坐标平方和
                sum_xy += fx * fy;   //x*y坐标积和
                count++;
            }
        }
    }

    if(count < (uint32)CAR_GROUP_MIN_AREA)
    {
        return 0u;
    }

    //计算质心
    cx = sum_x / (float)count;
    cy = sum_y / (float)count;

    //计算协方差矩阵元素
    mu20 = sum_xx / (float)count - cx * cx;   // Var(X) = E[X²] - E[X]²
    mu02 = sum_yy / (float)count - cy * cy;   // Var(Y) = E[Y²] - E[Y]²
    mu11 = sum_xy / (float)count - cx * cy;   // Cov(X,Y) = E[XY] - E[X]E[Y]

    // 计算最大特征值（主轴方差）
    major = 0.5f * ((mu20 + mu02) + sqrtf((mu20 - mu02) * (mu20 - mu02) + 4.0f * mu11 * mu11));

    // 检查主轴方差是否足够大，过滤掉过于圆形或噪声的 blob
    if(major < CAR_PCA_MIN_MAJOR_VAR)
    {
        return 0u;
    }

    // PCA 会得到两根互相垂直的轴：
    // pc0 是最大特征值对应的轴，pc1 是与 pc0 垂直的另一根轴。
    // 对 V 型灯板来说，开口宽度很大时 pc0 可能落在横向宽度方向上，
    // 所以这里不盲目把 pc0 当 e2，而是同时试算 pc0/pc1 哪个更像 V 型中轴。
    theta = 0.5f * atan2f(2.0f * mu11, mu20 - mu02);
    pc0x = cosf(theta);
    pc0y = sinf(theta);
    pc1x = -pc0y;
    pc1y = pc0x;

    valid0 = calc_car_axis_width_metrics(group, cx, cy, pc0x, pc0y, &span0, &w_pos0, &w_neg0);
    valid1 = calc_car_axis_width_metrics(group, cx, cy, pc1x, pc1y, &span1, &w_pos1, &w_neg1);
    if((!valid0) && (!valid1))
    {
        return 0u;
    }

    score0 = valid0 ? fabsf(w_pos0 - w_neg0) : -1.0f;
    score1 = valid1 ? fabsf(w_pos1 - w_neg1) : -1.0f;

    // 选择“按这根轴分成两半后，两侧横向展开宽度差更明显”的轴作为 e2。
    // 这样 e1 就是 w_pos/w_neg 的测量方向，e2 必然与 w_pos/w_neg 垂直。
    if(valid1 && ((!valid0) || (score1 > (score0 + CAR_PCA_WIDTH_TIE_EPSILON))))
    {
        ux = pc0x;
        uy = pc0y;
        w_pos = w_pos0;
        w_neg = w_neg0;
    }
    else
    {
        ux = pc1x;
        uy = pc1y;
        w_pos = w_pos1;
        w_neg = w_neg1;
    }

    // V 型灯板的开口端更宽，尖端更窄；车辆朝向取尖端方向。
    // 如果 e2 正半边更宽，说明正半边是开口端，车头在 e2 负方向，因此翻转 e2。

    // 如果 e2 负半边更宽，说明负半边是开口端，车头在 e2 正方向，保持当前 e2。
    // 两侧宽度非常接近时不额外翻转 e2，减少宽度判定带来的方向抖动。
    if((w_pos - w_neg) > CAR_PCA_WIDTH_TIE_EPSILON)
    {
        ux = -ux;
        uy = -uy;
    }
    theta = atan2f(uy, ux);    // 重新计算车头朝向角度，确保朝向 e2 的正方向

    merged = group->blob;     // 直接使用 group 的边界框和面积，避免 PCA 过程中计算的质心漂移导致边界框不准确。
    merged.x_centroid = (uint16)round_to_i16(cx);    // 使用 PCA 计算的质心，获得更准确的中心位置。
    merged.y_centroid = (uint16)round_to_i16(cy);    // 使用 PCA 计算的质心，获得更准确的中心位置。

    result->valid = 1u;
    result->blob = merged;
    result->heading_rad = theta;    // 车头朝向角度，单位为弧度，范围为 (-π, π]，相对于图像 x 轴正方向，逆时针为正。
    result->dir_x = ux;
    result->dir_y = uy;
    result->heading_deg = round_to_i16(theta * RAD_TO_DEG_LOCAL);

    // 将质心误差分解为纵向和横向分量，并转换为像素单位。正向误差表示目标在主轴正方向，横向误差表示目标在主轴右侧。
    result->err_long_px = round_to_i16(((cx - (float)CAM_IMG_CENTER_X) * ux)
                         + ((cy - (float)CAM_IMG_CENTER_Y) * uy));
    result->err_lat_px = round_to_i16((-(cx - (float)CAM_IMG_CENTER_X) * uy)
                        + ((cy - (float)CAM_IMG_CENTER_Y) * ux));

    return 1u;
}

static float calc_car_group_score(const CarBlobGroup_t *group, const CarLightResult_t *result)
{
    int width = 0;
    int height = 0;
    float fill_ratio = 0.0f;
    float score = 0.0f;

    if((NULL == group) || (NULL == result) || (!group->valid) || (!result->valid))
    {
        return -1000000.0f;
    }

    width = group->blob.x_max - group->blob.x_min + 1;
    height = group->blob.y_max - group->blob.y_min + 1;
    if((width <= 0) || (height <= 0))
    {
        return -1000000.0f;
    }

    fill_ratio = (float)group->blob.area / (float)(width * height);
    score += 2.0f * (float)group->blob.area;
    score += 1.5f * (float)width;
    score += 0.4f * (float)group->blob.brightness;

    if(width < height)
    {
        score -= 8.0f;
    }
    if(fill_ratio < 0.08f)
    {
        score -= (0.08f - fill_ratio) * 80.0f;
    }
    if(fill_ratio > 0.85f)
    {
        score -= (fill_ratio - 0.85f) * 50.0f;
    }
    if((group->blob.x_min <= 1) || (group->blob.y_min <= 1) ||
       (group->blob.x_max >= (CAM_IMG_W - 2)) || (group->blob.y_max >= (CAM_IMG_H - 2)))
    {
        score -= 6.0f;
    }

    return score;
}

static CarLightResult_t apply_car_target_hold(CarLightResult_t current)
{
    if(current.valid && (current.blob.area > 0))
    {
        last_car_result = current;
        car_target_lost_frames = 0u;
        return current;
    }

    if(last_car_result.valid && (last_car_result.blob.area > 0) &&
       (car_target_lost_frames < CAR_TARGET_HOLD_FRAMES))
    {
        car_target_lost_frames++;
        return last_car_result;
    }

    memset(&last_car_result, 0, sizeof(last_car_result));
    car_target_lost_frames = 0u;
    return current;
}

static CarLightResult_t find_car_light_target(void)
{
    CarBlobGroup_t selected_group;                // 只保留最大主 blob 和紧邻碎片，远处杂点不进入 PCA。
    CarBlobGroup_t anchor_group;                  // 固定为最大主 blob，避免碎片链式扩张把远处杂点带进来。
    CarLightResult_t best = {0};                  // 最终选定的车灯结果
    CarLightResult_t cur_result = {0};
    Blob_t main_blob = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};
    float final_score = 0.0f;
    uint16 main_label = 0u;
    int width = 0;
    int height = 0;
    int i = 0;

    car_group_reset(&selected_group);
    car_group_reset(&anchor_group);
    cam_sm.car_pass_count = 0u;
    cam_sm.car_blob_count = 0u;

    for(i = 1; i < label_count && i < MAX_BLOB_COUNT; i++)
    {
        Blob_t cur = blobs[i];

        if(!blob_passes_car_light_filter(&cur, 75))
        {
            continue;
        }

        cam_sm.car_pass_count++;

        if((0u == main_label) ||
           (cur.area > main_blob.area) ||
           ((cur.area == main_blob.area) && (cur.brightness > main_blob.brightness)))
        {
            main_blob = cur;
            main_label = (uint16)i;
        }
    }

    if(0u == main_label)
    {
        return apply_car_target_hold(best);
    }

    car_group_add_blob(&selected_group, main_label, &main_blob);
    anchor_group.valid = 1u;
    anchor_group.label_count = 1u;
    anchor_group.label_ids[0] = main_label;
    anchor_group.blob = main_blob;

    for(i = 1; i < label_count && i < MAX_BLOB_COUNT; i++)
    {
        Blob_t cur = blobs[i];

        if((uint16)i == main_label)
        {
            continue;
        }

        if(!blob_passes_car_light_filter(&cur, 75))
        {
            continue;
        }

        if((selected_group.label_count < CAR_GROUP_MAX_LABELS) &&
           blob_can_join_car_group(&cur, &anchor_group))
        {
            car_group_add_blob(&selected_group, (uint16)i, &cur);
        }
    }

    cam_sm.car_blob_count = selected_group.label_count;

    width = selected_group.blob.x_max - selected_group.blob.x_min + 1;
    height = selected_group.blob.y_max - selected_group.blob.y_min + 1;
    if((selected_group.blob.area < CAR_GROUP_MIN_AREA) ||
       (width < CAR_GROUP_MIN_WIDTH) ||
       (height < CAR_GROUP_MIN_HEIGHT))
    {
        return apply_car_target_hold(best);
    }

    if(calc_car_group_pca(&selected_group, &cur_result))
    {
        final_score = calc_car_group_score(&selected_group, &cur_result);
        if(final_score > -1000000.0f)
        {
            best = cur_result;
        }
    }

    return apply_car_target_hold(best);
}

static int16 round_to_i16(float value)   // 将浮点数四舍五入到最近的 int16 整数，正确处理正负值。
{
    if(value >= 0.0f)
    {
        return (int16)(value + 0.5f);
    }

    return (int16)(value - 0.5f);
}

static void draw_crosshair_local(int16 cx, int16 cy, uint16 color)
{
    int16 x0 = cx - DISP_CROSSHAIR_LEN;
    int16 x1 = cx + DISP_CROSSHAIR_LEN;
    int16 y0 = cy - DISP_CROSSHAIR_LEN;
    int16 y1 = cy + DISP_CROSSHAIR_LEN;

    if(x0 < 0) x0 = 0;
    if(x1 >= 240) x1 = 239;
    if(y0 < 0) y0 = 0;
    if(y1 >= 320) y1 = 319;

    ips200_draw_line((uint16)x0, (uint16)cy, (uint16)x1, (uint16)cy, color);
    ips200_draw_line((uint16)cx, (uint16)y0, (uint16)cx, (uint16)y1, color);
}

static void draw_heading_local(int16 cx, int16 cy, float dir_x, float dir_y, uint16 color)
{
    int16 x1 = cx + round_to_i16(dir_x * (float)CAR_HEADING_DRAW_LEN);
    int16 y1 = cy + round_to_i16(dir_y * (float)CAR_HEADING_DRAW_LEN);

    if(x1 < 0) x1 = 0;
    if(x1 >= 240) x1 = 239;
    if(y1 < 0) y1 = 0;
    if(y1 >= 320) y1 = 319;

    ips200_draw_line((uint16)cx, (uint16)cy, (uint16)x1, (uint16)y1, color);
}


Blob_t blob_find_largest_in_array()
{
int count=label_count;
int min_area=0;
    Blob_t best = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};
    int i = 0;

    // 索引 0 为背景, 从 1 开始遍历
    for(i = 1; i < count; i++)
    {
        if((blobs[i].area >= min_area) && (blobs[i].area > best.area))
        {
            best = blobs[i];
        }
    }

    ips200_show_int(112, 20, best.area, 4);

    return best;
}

static Blob_t find_beacon_blob(void)
{
    Blob_t best = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};
    Blob_t second = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};
    RankedBlob_t best_rank;
    RankedBlob_t second_rank;
    uint16 pass_cnt = 0u;
    uint8 avg_br = calc_avg_brightness();
    int is_bright = (avg_br > 100);
    int i = 0;




    ranked_blob_reset(&best_rank);    //重置排名信息
    ranked_blob_reset(&second_rank);  //重置排名信息

    for(i = 1; i < label_count && i < MAX_BLOB_COUNT; i++)
    {
        Blob_t cur = blobs[i];
        float nihe = 0.0f;
        float contrast = 0.0f;
        float circularity = 0.0f;
        float track_score = 0.0f;
        float near_score = 0.0f;
        float fill_ratio = 0.0f;

        int width = 0;
        int height = 0;
        
        width = cur.x_max - cur.x_min + 1;
        height = cur.y_max - cur.y_min + 1;

        if(width > 0 && height > 0)
        {
            fill_ratio = (float)cur.area / (float)(width * height);
        }

        if(is_reflective(cur))
        {
            continue;
        }

        if(is_bright)
        {
            if(cur.area < 3) continue;
        }
        else
        {
            if(cur.area < 5) continue;
        }

        // 根据当前模式，对 nihe 的 y 轴做修正。
        nihe = calc_nihe_y(&cur);

        if(cur.y_centroid == 0) nihe = 0.0f;

        contrast = calc_contrast(cur);    //计算对比度
        circularity = calc_circularity(cur);   //计算圆度
        if(!blob_passes_beacon_filter(&cur, is_bright, nihe, circularity, contrast, fill_ratio))
        {
            continue;
        }

        pass_cnt++;
        track_score = calc_track_consistency(&cur);    // 计算跟踪一致性
        near_score = calc_near_score(&cur, nihe, circularity, contrast);   // 计算综合得分
        ranked_blob_consider(&best_rank, &second_rank, &cur, near_score, track_score);   // 更新排名
    }

    best = best_rank.blob;
    second = second_rank.blob;
    secondary_blob = second;


    // 切换到第二个目标的条件：当前最佳目标得分不够好，且第二目标在得分和跟踪一致性上都有明显优势。
    if((previous_blob.area > 0) &&
       (best.area > 0) &&
       (second.area > 0) &&
       (second_rank.score > best_rank.score * BEACON_SCORE_SWITCH_KEEP_RATIO) &&
       (second_rank.track_score > best_rank.track_score + BEACON_SCORE_SWITCH_TRACK_DELTA))
    {
        RankedBlob_t swap_tmp = best_rank;
        best_rank = second_rank;
        second_rank = swap_tmp;
        best = best_rank.blob;
        second = second_rank.blob;
        secondary_blob = second;
    }

    // 没有找到目标，且上一个目标存在，尝试搜索上一个目标的领域。
    if(best.area == 0 && previous_blob.area > 0)
    {
        for(i = 1; i < label_count && i < MAX_BLOB_COUNT; i++)
        {
            Blob_t cur = blobs[i];
            int dx = abs((int)cur.x_centroid - (int)previous_blob.x_centroid);
            int dy = abs((int)cur.y_centroid - (int)previous_blob.y_centroid);
            float circ = 0.0f;
            float contrast = 0.0f;
            float nihe = 0.0f;
            float score = 0.0f;

            if(dx < (BEACON_SEARCH_RADIUS + BEACON_SCORE_SEARCH_RELAX) &&
               dy < (BEACON_SEARCH_RADIUS + BEACON_SCORE_SEARCH_RELAX) &&
               cur.area > 2)
            {
                circ = calc_circularity(cur);
                if(circ > 0.25f)
                {
                    contrast = calc_contrast(cur);
                    nihe = calc_nihe_y(&cur);
                    score = calc_near_score(&cur, nihe, circ, contrast);
                    if(score > best_rank.score)
                    {
                        best_rank.blob = cur;
                        best_rank.score = score;
                        best_rank.track_score = calc_track_consistency(&cur);
                        best = cur;
                    }
                }
            }
        }
    }

    apply_rank_switch_hysteresis(&best_rank, &second_rank);
    best = best_rank.blob;
    second = second_rank.blob;
    secondary_blob = second;
    best = apply_beacon_frame_confirm(best);

    cam_sm.beacon_pass_count = pass_cnt;

    if(best.area > 0)
    {
        previous_blob = best;
        secondary_blob = second;
    }
    else
    {
        pending_switch_reset();
    }

    return best;
}

static void write_shared_data(const Blob_t *beacon, const CarLightResult_t *car)
{
    cam_shared_data.dbg_max_pixel = cam_sm.max_px;
    cam_shared_data.dbg_avg_pixel = calc_avg_brightness();
    cam_shared_data.dbg_bin_count = cam_sm.bin_cnt;
    cam_shared_data.dbg_edge_count = cam_sm.edge_cnt;
    cam_shared_data.dbg_blob_count = cam_sm.beacon_blob_count;
    cam_shared_data.dbg_pass_count = cam_sm.beacon_pass_count;
    cam_shared_data.dbg_beacon_threshold = BEACON_BIN_THRESHOLD;
    cam_shared_data.dbg_car_threshold = CAM_SM_CAR_THRESHOOOLD;
    cam_shared_data.dbg_car_bin_count = cam_sm.car_bin_cnt;
    cam_shared_data.dbg_car_blob_count = cam_sm.car_blob_count;
    cam_shared_data.dbg_car_pass_count = cam_sm.car_pass_count;

    if((NULL != beacon) && (beacon->area > 0))
    {
        uint16 raw_cx = beacon->x_centroid;
        uint16 raw_cy = beacon->y_centroid;

        if(filter_inited)
        {
            cx_filtered = (uint16)((float)cx_filtered * CENTROID_FILTER_ALPHA
                        + (float)raw_cx * (1.0f - CENTROID_FILTER_ALPHA));
            cy_filtered = (uint16)((float)cy_filtered * CENTROID_FILTER_ALPHA
                        + (float)raw_cy * (1.0f - CENTROID_FILTER_ALPHA));
        }
        else
        {
            cx_filtered = raw_cx;
            cy_filtered = raw_cy;
            filter_inited = 1u;
        }

        // 兼容旧控制链路：target_* 继续发布信标结果。
        cam_shared_data.target_cx = (int16)cx_filtered;
        cam_shared_data.target_cy = (int16)cy_filtered;
        cam_shared_data.target_area = (uint16)beacon->area;
        cam_shared_data.target_valid = 1u;

        cam_shared_data.beacon_cx = (int16)cx_filtered;
        cam_shared_data.beacon_cy = (int16)cy_filtered;
        cam_shared_data.beacon_area = (uint16)beacon->area;
        cam_shared_data.beacon_valid = 1u;
        cam_shared_data.avg_brightness = (uint8)beacon->brightness;
    }
    else
    {
        cam_shared_data.target_cx = 0;
        cam_shared_data.target_cy = 0;
        cam_shared_data.target_area = 0u;
        cam_shared_data.target_valid = 0u;
        cam_shared_data.beacon_cx = 0;
        cam_shared_data.beacon_cy = 0;
        cam_shared_data.beacon_area = 0u;
        cam_shared_data.beacon_valid = 0u;
        cam_shared_data.avg_brightness = 0u;
    }

    if((NULL != car) && car->valid)
    {
        float wrapped_diff = 0.0f;

        if(car_filter_inited)
        {
            car_cx_filtered = (uint16)((float)car_cx_filtered * CAR_CENTROID_FILTER_ALPHA
                             + (float)car->blob.x_centroid * (1.0f - CAR_CENTROID_FILTER_ALPHA));
            car_cy_filtered = (uint16)((float)car_cy_filtered * CAR_CENTROID_FILTER_ALPHA
                             + (float)car->blob.y_centroid * (1.0f - CAR_CENTROID_FILTER_ALPHA));

            wrapped_diff = car->heading_rad - car_heading_filtered;  // 处理角度周期性，确保差值在 (-π, π] 范围内，避免滤波器在周期边界处产生大跳变。
            while(wrapped_diff > 3.1415926f)
            {
                wrapped_diff -= 6.2831852f;
            }
            while(wrapped_diff < -3.1415926f)
            {
                wrapped_diff += 6.2831852f;
            }
            car_heading_filtered += (1.0f - CAR_HEADING_FILTER_ALPHA) * wrapped_diff;
        }
        else
        {
            car_cx_filtered = car->blob.x_centroid;
            car_cy_filtered = car->blob.y_centroid;
            car_heading_filtered = car->heading_rad;
            car_filter_inited = 1u;
        }

        while(car_heading_filtered > 3.1415926f)
        {
            car_heading_filtered -= 6.2831852f;
        }
        while(car_heading_filtered < -3.1415926f)
        {
            car_heading_filtered += 6.2831852f;
        }

        cam_shared_data.car_cx = (int16)car_cx_filtered;
        cam_shared_data.car_cy = (int16)car_cy_filtered;
        cam_shared_data.car_area = (uint16)car->blob.area;
        cam_shared_data.car_valid = 1u;
        cam_shared_data.car_heading_deg = round_to_i16(car_heading_filtered * RAD_TO_DEG_LOCAL);
        cam_shared_data.car_dir_x_q10 = round_to_i16(cosf(car_heading_filtered) * DIR_Q10_SCALE);
        cam_shared_data.car_dir_y_q10 = round_to_i16(sinf(car_heading_filtered) * DIR_Q10_SCALE);
        cam_shared_data.car_err_long_px = car->err_long_px;
        cam_shared_data.car_err_lat_px = car->err_lat_px;
    }
    else
    {
        cam_shared_data.car_cx = 0;
        cam_shared_data.car_cy = 0;
        cam_shared_data.car_area = 0u;
        cam_shared_data.car_valid = 0u;
        cam_shared_data.car_heading_deg = 0;
        cam_shared_data.car_dir_x_q10 = 0;
        cam_shared_data.car_dir_y_q10 = 0;
        cam_shared_data.car_err_long_px = 0;
        cam_shared_data.car_err_lat_px = 0;
    }

    cam_shared_data.frame_seq = detect_seq;
    cam_shared_data.detect_running = 1u;

    SCB_CleanInvalidateDCache_by_Addr(&cam_shared_data, sizeof(cam_shared_data));
}
