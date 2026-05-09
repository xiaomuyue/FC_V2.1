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

float a[4] = {0.0f, 0.0f, 0.0f, 0.0f};
uint8 car_light_flag = 0u;
uint8 img_work[CAM_IMG_H][CAM_IMG_W];
uint8 img_bin[CAM_IMG_H][CAM_IMG_W];
//uint8 img_bin_2[CAM_IMG_H][CAM_IMG_W];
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
static float car_cx_filtered = 0.0f;
static float car_cy_filtered = 0.0f;
static float car_heading_rad_filtered = 0.0f; // 直线灯主轴滤波结果，单位为弧度，用于内部三角函数计算。
static float car_heading_filtered = 0.0f;     // 直线灯相对摄像头前向 y 轴的滤波夹角，单位为度：左偏为负，右偏为正。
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
#define BEACON_CAR_OVERLAP_RADIUS       (10)      // 信标质心和车灯质心小于该像素距离时，认为两个坐标几乎重合。

// ========================= 车灯/直线灯检测参数 =========================
// 现在车灯为车体上的横向直线亮斑，仍走”高阈值亮点 + 近邻合并 + PCA 主方向”方案。
// find_car_light_target() 只接受主轴明显、横向厚度小的线性亮斑，用来排除圆形信标。
// 二值化阈值相关参数
#define CAM_SM_CAR_THRESHOOOLD           (90)     // 车灯二值化固定阈值，先不做自适应了
// #define CAR_BIN_THRESHOLD_MIN           (160u)   // 车灯二值化最小阈值，防止阈值过低误检
// #define CAR_BIN_THRESHOLD_MAX           (245u)   // 车灯二值化最大阈值，防止阈值过高漏检
#define CAR_BIN_THRESHOLD_OFFSET        (20)     // 车灯阈值偏移量，用于自适应阈值计算：threshold = max_px - OFFSET
#define CAR_BIN_THRESHOLD_MARGIN        (45)     // 车灯阈值边距，确保阈值不低于信标阈值加边距
// 车灯连通域过滤参数
#define CAR_LIGHT_MIN_AREA              (4)      // 单个车灯连通域最小面积，过滤噪点
#define CAR_LIGHT_ROUND_MIN_AREA        (16)     // 圆形干扰最小面积，避免误滤极小车灯碎片
#define CAR_LIGHT_ROUND_AR_MIN          (0.75f)  // 圆形干扰宽高比下限，宽高接近 1 认为更像圆形信标
#define CAR_LIGHT_ROUND_AR_MAX          (1.35f)  // 圆形干扰宽高比上限
#define CAR_LIGHT_ROUND_FILL_MIN        (0.60f)  // 圆形干扰填充率下限，圆/实心亮斑外接框填充率通常较高
#define CAR_LIGHT_SQUARE_SIDE_RATIO_MAX (1.20f)  // 外接框长短边比小于该值时认为长宽相似，直接排除。
// 车灯分组参数
#define CAR_GROUP_MAX_COUNT             (6)      // 最大车灯组数量，限制内存使用
#define CAR_GROUP_MAX_LABELS            (8)      // 每个车灯组最大连通域数量，防止过度合并
#define CAR_GROUP_MERGE_DX              (26)     // 车灯组X方向合并距离阈值，相近连通域可合并
#define CAR_GROUP_MERGE_DY              (18)     // 车灯组Y方向合并距离阈值，相近连通域可合并
#define CAR_GROUP_MERGE_GAP_X           (10)     // 车灯组X方向间隙阈值，判断是否为同一车灯对
#define CAR_GROUP_MERGE_GAP_Y           (8)      // 车灯组Y方向间隙阈值，判断是否为同一车灯对
// 车灯组尺寸过滤参数
#define CAR_GROUP_MIN_AREA              (8)      // 车灯组最小面积，过滤过小的候选目标
#define CAR_GROUP_MIN_WIDTH             (3)      // 横向直线灯最小宽度，过滤过短亮点
#define CAR_GROUP_MIN_HEIGHT            (1)      // 横向灯可能很矮，高度主要交给 PCA 线性度判断
#define CAR_GROUP_MIN_LONG_SIDE         (3)      // 直线灯主轴最小长度，过滤过短亮点
// PCA主成分分析参数
#define CAR_PCA_MIN_MAJOR_VAR           (4.0f)   // PCA主成分最小方差，确保车灯有明确方向
#define CAR_PCA_MIN_AXIS_SPAN           (8.0f)   // PCA主轴最小跨度，确保车灯有一定长度
#define CAR_LINE_MIN_AXIS_RATIO         (4.0f)   // 主轴/副轴方差最小比例，越大越像直线
#define CAR_LINE_MAX_WIDTH_RATIO        (0.45f)  // 副轴跨度相对主轴跨度的上限，排除圆形/块状亮斑
#define CAR_LINE_MAX_WIDTH_SPAN         (14.0f)  // 直线灯横向最大厚度，单位像素
#define CAR_LINE_MAX_AXIS_ANGLE_DEG     (80.0f)  // 直线灯偏离主轴(X轴)的最大角度，横向灯接近纵向的亮斑不要
// 车灯断点填充参数
#define CAR_BREAK_FILL_ENABLE           (1)      // 使能二值图闭运算，填补运动造成的直线灯小断点
#define CAR_BREAK_FILL_ITERATIONS       (1u)     // 1 次可填 1~2 像素小断点；过大容易把噪点连到车灯上
// 滤波器参数
#define CAR_CENTROID_FILTER_ALPHA       (0.65f)   // 车灯质心滤波系数，用于平滑质心位置变化
#define CAR_HEADING_FILTER_ALPHA        (0.70f)   // 车灯朝向滤波系数，用于平滑朝向角度变化
#define CAR_TARGET_HOLD_FRAMES          (5u)      // 车灯短暂丢失时保留上一帧目标的最大帧数
#define CAR_TARGET_JUMP_REJECT_DIST     (24)      // 新识别坐标相对上一帧接受坐标跳变超过该像素距离时，先保留旧坐标。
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
    uint8 is_held;         // 1表示短暂丢失时沿用上一帧车灯结果，不参与“车灯/信标重合”剔除。
    Blob_t blob;           // 车灯连通域信息，包含质心坐标、边界框、面积、亮度等
    float heading_rad;     // 直线灯主轴角度（弧度制），相对于图像 x 轴
    float dir_x;           // 直线灯主轴方向向量的 X 分量，用于绘制调试线
    float dir_y;           // 直线灯主轴方向向量的 Y 分量，用于绘制调试线
    int16 heading_deg;     // 直线灯与图像 y 轴夹角（角度制），便于显示和调试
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
static void img_to_binary_rows(uint8 car_threshold, uint16 row_begin, uint16 row_end);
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
static void write_shared_data(const CarLightResult_t *car);
static uint8 get_car_light_flag(const CarLightResult_t *car);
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
static int beacon_is_close_to_car_light(const Blob_t *beacon, const CarLightResult_t *car);
static void reject_beacon_if_close_to_car(Blob_t *beacon, const CarLightResult_t *car);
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
static float calc_camera_y_heading_deg(float heading_rad);
static int16 round_to_i16(float value);
static void draw_crosshair_local(int16 cx, int16 cy, uint16 color);
static void draw_heading_local(int16 cx, int16 cy, float dir_x, float dir_y, uint16 color);
void cam_detect_init(void);
// static void cam_detect_update(void);
static uint16 fill_car_light_breaks(void);
static void remove_binary_speckles(uint8 src[CAM_IMG_H][CAM_IMG_W],
                                   uint8 dst[CAM_IMG_H][CAM_IMG_W]);


void cam_detect_init(void)
{
    cam_init_ok = (0 == mt9v03x_init()) ? 1u : 0u;

    memset(img_work, 0, sizeof(img_work));
    memset(img_bin, 0, sizeof(img_bin));
    //memset(img_bin_2, 0, sizeof(img_bin_2));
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
    car_cx_filtered = 0.0f;
    car_cy_filtered = 0.0f;
    car_heading_rad_filtered = 0.0f;
    car_heading_filtered = 0.0f;
    memset(&last_car_result, 0, sizeof(last_car_result));
    car_target_lost_frames = 0u;
    gauss_ready = 0u;
    detect_seq = 0u;
    cam_frame_seen = 0u;
    cam_processed_frame_cnt = 0u;
    cam_no_frame_loop_cnt = 0u;
    car_light_flag = 0u;
    memset(a, 0, sizeof(a));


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
    cam_sm.car_threshold = CAM_SM_CAR_THRESHOOOLD;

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
    img_to_binary_rows(CAM_SM_CAR_THRESHOOOLD, 0u, CAM_IMG_H);
    cam_sm.car_bin_cnt = fill_car_light_breaks();    // 先填补车灯二值图的断点，再统计白点数量，避免断点过多导致漏检。
    reset_labels();
    first_pass_rows_car(0u, CAM_IMG_H);
    second_pass_begin();
    second_pass_rows(0u, CAM_IMG_H);
    second_pass_finalize();
    //cam_sm.car.blob = blob_find_largest_in_array();
    cam_sm.car = find_car_light_target();
    detect_seq++;

    write_shared_data(&cam_sm.car);
    ips200_show_gray_image(DISP_IMG_X, DISP_IMG_Y,
                               (const uint8 *)img_bin,
                               CAM_IMG_W, CAM_IMG_H,
                               CAM_IMG_W, CAM_IMG_H,
                               0);

    if(cam_sm.car.valid)
    {
        draw_crosshair_local((int16)cam_sm.car.blob.x_centroid, (int16)cam_sm.car.blob.y_centroid, RGB565_GREEN);
        draw_heading_local((int16)cam_sm.car.blob.x_centroid, (int16)cam_sm.car.blob.y_centroid,
                           -cam_sm.car.dir_y, cam_sm.car.dir_x, RGB565_YELLOW);

    //ips200_draw_line((int16)cam_sm.car.blob.x_centroid, (int16)cam_sm.car.blob.y_centroid, (int16)x1, (int16)y1, RGB565_YELLOW);
     }

    y += 20;
    ips200_show_string(0, y, "C:");
    ips200_show_int(16, y, cam_sm.car.blob.x_centroid, 3);
    ips200_show_string(48, y, ",");
    ips200_show_int(56, y, cam_sm.car.blob.y_centroid, 3);
    ips200_show_string(96, y, "A:");
    ips200_show_int(112, y, cam_sm.car.blob.area, 4);
    ips200_show_string(156, y, "P:");
    ips200_show_int(172, y, cam_sm.car_pass_count, 3);
    ips200_show_string(200, y, "F:");
    ips200_show_int(216, y, car_light_flag, 1);

    y += 20;
    ips200_show_string(0, y, "BIN:");
    ips200_show_int(32, y, cam_sm.car_bin_cnt, 5);
    // ips200_show_string(88, y, "T:");
    // ips200_show_int(104, y, cam_sm.car_threshold, 3);
                           
  }



static uint16 fill_car_light_breaks(void)   // 对车灯二值图做闭运算，填补运动造成的细小断点，统计闭运算后的白色像素数量。
{
    uint16 white_cnt = 0u;
    uint8 iter = 0u;
    int y = 0;
    int x = 0;
    int dy = 0;
    int dx = 0;

    if(!CAR_BREAK_FILL_ENABLE)
    {
        for(y = 0; y < CAM_IMG_H; y++)
        {
            for(x = 0; x < CAM_IMG_W; x++)
            {
                if(img_bin[y][x] == 255u)
                {
                    white_cnt++;
                }
            }
        }

        return white_cnt;
    }

    for(iter = 0u; iter < CAR_BREAK_FILL_ITERATIONS; iter++)
    {
        memset(img_blur_src, 0, sizeof(img_blur_src));

        // 先膨胀：只要 3x3 邻域内有白点，就把当前位置补成白点。
        for(y = 0; y < CAM_IMG_H; y++)
        {
            for(x = 0; x < CAM_IMG_W; x++)
            {
                uint8 hit = 0u;

                for(dy = -1; (dy <= 1) && (!hit); dy++)
                {
                    int yy = y + dy;

                    if((yy < 0) || (yy >= CAM_IMG_H))
                    {
                        continue;
                    }

                    for(dx = -1; dx <= 1; dx++)
                    {
                        int xx = x + dx;

                        if((xx >= 0) && (xx < CAM_IMG_W) && (img_bin[yy][xx] == 255u))
                        {
                            hit = 1u;
                            break;
                        }
                    }
                }

                img_blur_src[y][x] = hit ? 255u : 0u;
            }
        }

        white_cnt = 0u;

        // 再腐蚀：收回膨胀造成的变粗，同时保留刚刚接上的小断点。
        for(y = 0; y < CAM_IMG_H; y++)
        {
            for(x = 0; x < CAM_IMG_W; x++)
            {
                uint8 keep = 1u;

                for(dy = -1; (dy <= 1) && keep; dy++)
                {
                    int yy = y + dy;

                    if((yy < 0) || (yy >= CAM_IMG_H))
                    {
                        keep = 0u;
                        break;
                    }

                    for(dx = -1; dx <= 1; dx++)
                    {
                        int xx = x + dx;

                        if((xx < 0) || (xx >= CAM_IMG_W) || (img_blur_src[yy][xx] != 255u))
                        {
                            keep = 0u;
                            break;
                        }
                    }
                }

                if(keep)
                {
                    img_bin[y][x] = 255u;
                    white_cnt++;
                }
                else
                {
                    img_bin[y][x] = 0u;
                }
            }
        }
    }

    return white_cnt;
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
    cam_sm.car_threshold = CAM_SM_CAR_THRESHOOOLD;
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
    write_shared_data(&cam_sm.car);
}

static void img_to_binary_rows(uint8 car_threshold, uint16 row_begin, uint16 row_end)
{
    uint16 i = 0;
    uint16 j = 0;
    uint16 car_cnt = 0u;

    for(i = row_begin; i < row_end; i++)
    {
        for(j = 0; j < CAM_IMG_W; j++)
        {
            uint8 px = img_work[i][j];

            if(px > cam_sm.max_px)
            {
                cam_sm.max_px = px;
            }
            if(px > car_threshold)
            {
                img_bin[i][j] = 255u;
                car_cnt++;
            }
            else
            {
                img_bin[i][j] = 0u;
            }
        }
    }
    cam_sm.car_threshold = car_threshold;
    cam_sm.car_bin_cnt = car_cnt;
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

static int beacon_is_close_to_car_light(const Blob_t *beacon, const CarLightResult_t *car)
{
    int dx = 0;
    int dy = 0;
    int dist_sq = 0;
    int radius_sq = BEACON_CAR_OVERLAP_RADIUS * BEACON_CAR_OVERLAP_RADIUS;

    if((NULL == beacon) || (NULL == car) ||
       (beacon->area <= 0) || (!car->valid) || (car->blob.area <= 0) || car->is_held)
    {
        return 0;
    }

    dx = (int)beacon->x_centroid - (int)car->blob.x_centroid;
    dy = (int)beacon->y_centroid - (int)car->blob.y_centroid;
    dist_sq = dx * dx + dy * dy;

    return (dist_sq <= radius_sq);
}

static void reject_beacon_if_close_to_car(Blob_t *beacon, const CarLightResult_t *car)
{
    if(!beacon_is_close_to_car_light(beacon, car))
    {
        return;
    }

    // 当前信标坐标和车灯坐标几乎重合时，优先认为信标通道把车灯误识别成了信标。
    // 清空信标结果，避免后续信标路径继续使用这个可疑坐标。
    memset(beacon, 0, sizeof(*beacon));
    memset(&previous_blob, 0, sizeof(previous_blob));
    memset(&secondary_blob, 0, sizeof(secondary_blob));
    pending_switch_reset();
    beacon_frame_confirm_reset();

    // 同时清空信标坐标滤波器，避免下一次有效信标被旧的误识别坐标拖偏。
    filter_inited = 0u;
    cx_filtered = 0u;
    cy_filtered = 0u;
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
    int long_side = 0;
    int short_side = 0;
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
    long_side = (width > height) ? width : height;
    short_side = (width > height) ? height : width;
    aspect_ratio = (float)width / (float)height;
    fill_ratio = (float)blob->area / (float)bbox_area;

    if((blob->area >= CAR_LIGHT_ROUND_MIN_AREA) &&
       ((float)long_side <= ((float)short_side * CAR_LIGHT_SQUARE_SIDE_RATIO_MAX)))
    {
        return 0;
    }

    if((blob->area >= CAR_LIGHT_ROUND_MIN_AREA) &&
       (aspect_ratio >= CAR_LIGHT_ROUND_AR_MIN) &&
       (aspect_ratio <= CAR_LIGHT_ROUND_AR_MAX) &&
       (fill_ratio >= CAR_LIGHT_ROUND_FILL_MIN))
    {
        return 0;
    }

    if((blob->brightness + 5) < threshold)
    {
        return 0;
    }

    if((width > 80) || (height > 90))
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

static uint8 calc_car_line_axis_metrics(const CarBlobGroup_t *group,
                                         float cx,
                                         float cy,
                                         float axis_x,
                                         float axis_y,
                                         float *axis_span,
                                         float *cross_span)
{
    uint16 y = 0u;
    uint16 x = 0u;
    uint16 count = 0u;
    float cross_x = -axis_y;
    float cross_y = axis_x;
    float min_axis = 1000000.0f;
    float max_axis = -1000000.0f;
    float min_cross = 1000000.0f;
    float max_cross = -1000000.0f;

    if((NULL == group) || (NULL == axis_span) || (NULL == cross_span))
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
                float proj_axis = dx * axis_x + dy * axis_y;
                float proj_cross = dx * cross_x + dy * cross_y;

                if(proj_axis < min_axis) min_axis = proj_axis;
                if(proj_axis > max_axis) max_axis = proj_axis;
                if(proj_cross < min_cross) min_cross = proj_cross;
                if(proj_cross > max_cross) max_cross = proj_cross;
                count++;
            }
        }
    }

    if(count < (uint16)CAR_GROUP_MIN_AREA)
    {
        return 0u;
    }

    *axis_span = max_axis - min_axis;   // 直线灯主轴方向上的跨度应该足够大，过滤掉过于圆形或噪声的 blob
    if(*axis_span < CAR_PCA_MIN_AXIS_SPAN)
    {
        return 0u;
    }

    *cross_span = max_cross - min_cross;
    if((*cross_span > CAR_LINE_MAX_WIDTH_SPAN) ||
       (*cross_span > (*axis_span * CAR_LINE_MAX_WIDTH_RATIO)))
    {
        return 0u;
    }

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
    float minor = 0.0f;
    float eig_delta = 0.0f;
    float axis_ratio = 0.0f;
    float theta = 0.0f;
    float ux = 0.0f;
    float uy = 0.0f;
    float axis_span = 0.0f;
    float cross_span = 0.0f;
    float angle_y_deg = 0.0f;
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

    // 计算协方差矩阵的主/副特征值。直线灯应该表现为主轴方差大、副轴方差小。
    eig_delta = sqrtf((mu20 - mu02) * (mu20 - mu02) + 4.0f * mu11 * mu11);
    major = 0.5f * ((mu20 + mu02) + eig_delta);
    minor = 0.5f * ((mu20 + mu02) - eig_delta);
    if(minor < 0.0f)
    {
        minor = 0.0f;
    }

    // 检查主轴方差是否足够大，过滤掉过于圆形或噪声的 blob
    if(major < CAR_PCA_MIN_MAJOR_VAR)
    {
        return 0u;
    }

    axis_ratio = major / (minor + 0.05f);
    if(axis_ratio < CAR_LINE_MIN_AXIS_RATIO)
    {
        return 0u;
    }

    // PCA 最大特征值对应的方向就是直线灯主轴。由于直线没有车头/车尾方向，
    // 这里统一让方向向量指向图像 x 正方向，避免 180 度翻转造成滤波跳变。
    theta = 0.5f * atan2f(2.0f * mu11, mu20 - mu02);
    ux = cosf(theta);
    uy = sinf(theta);
    if((ux < 0.0f) || ((fabsf(ux) < 0.0001f) && (uy < 0.0f)))
    {
        ux = -ux;
        uy = -uy;
    }
    theta = atan2f(uy, ux);
    angle_y_deg = calc_camera_y_heading_deg(theta);
    if(fabsf(angle_y_deg) > CAR_LINE_MAX_AXIS_ANGLE_DEG)
    {
        return 0u;
    }

    if(!calc_car_line_axis_metrics(group, cx, cy, ux, uy, &axis_span, &cross_span))    // 进一步验证主轴方向的合理性，过滤掉过于短小或宽胖的 blob。
    {
        return 0u;
    }

    merged = group->blob;     // 直接使用 group 的边界框和面积，避免 PCA 过程中计算的质心漂移导致边界框不准确。
    merged.x_centroid = (uint16)round_to_i16(cx);    // 使用 PCA 计算的质心，获得更准确的中心位置。
    merged.y_centroid = (uint16)round_to_i16(cy);    // 使用 PCA 计算的质心，获得更准确的中心位置。

    result->valid = 1u;
    result->blob = merged;
    result->heading_rad = theta;    // 直线灯主轴角度，单位为弧度，范围为 (-π, π]，相对于图像 x 轴正方向。
    result->dir_x = ux;
    result->dir_y = uy;
    result->heading_deg = round_to_i16(angle_y_deg);

    // 将质心误差分解为沿直线灯方向和垂直直线灯方向的像素误差。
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
    float angle_y_abs = 0.0f;
    int long_side = 0;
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
    angle_y_abs = fabsf(calc_camera_y_heading_deg(result->heading_rad));
    long_side = (width > height) ? width : height;

    score += 2.0f * (float)group->blob.area;
    score += 1.2f * (float)long_side;
    score += 0.5f * (float)group->blob.brightness;
    score -= 0.4f * angle_y_abs;

    if(fill_ratio < 0.12f)
    {
        score -= (0.12f - fill_ratio) * 80.0f;
    }
    if((width <= 2) && (height <= 8))
    {
        score -= 8.0f;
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
        if(last_car_result.valid && (last_car_result.blob.area > 0))
        {
            int dx = (int)current.blob.x_centroid - (int)last_car_result.blob.x_centroid;
            int dy = (int)current.blob.y_centroid - (int)last_car_result.blob.y_centroid;
            int jump_limit_sq = CAR_TARGET_JUMP_REJECT_DIST * CAR_TARGET_JUMP_REJECT_DIST;

            if(((dx * dx) + (dy * dy)) > jump_limit_sq)
            {
                if(car_target_lost_frames < CAR_TARGET_HOLD_FRAMES)
                {
                    CarLightResult_t held_result = last_car_result;

                    held_result.is_held = 1u;
                    car_target_lost_frames++;
                    return held_result;
                }
            }
        }

        current.is_held = 0u;
        last_car_result = current;
        car_target_lost_frames = 0u;
        return current;
    }

    if(last_car_result.valid && (last_car_result.blob.area > 0) &&
       (car_target_lost_frames < CAR_TARGET_HOLD_FRAMES))
    {
        CarLightResult_t held_result = last_car_result;

        held_result.is_held = 1u;
        car_target_lost_frames++;
        return held_result;
    }

    memset(&last_car_result, 0, sizeof(last_car_result));
    car_target_lost_frames = 0u;
    return current;
}

static CarLightResult_t find_car_light_target(void)
{
    CarBlobGroup_t selected_group;                // 只保留当前锚点 blob 和紧邻碎片，远处杂点不进入 PCA。
    CarBlobGroup_t anchor_group;                  // 固定为当前锚点 blob，避免碎片链式扩张把远处杂点带进来。
    CarLightResult_t best = {0};                  // 最终选定的车灯结果
    CarLightResult_t cur_result = {0};
    float final_score = 0.0f;
    float best_score = -1000000.0f;
    uint8 pass_flags[MAX_BLOB_COUNT] = {0u};
    uint16 best_label_count = 0u;
    int width = 0;
    int height = 0;
    int i = 0;
    int j = 0;

    cam_sm.car_pass_count = 0u;
    cam_sm.car_blob_count = 0u;

    for(i = 1; i < label_count && i < MAX_BLOB_COUNT; i++)
    {
        Blob_t cur = blobs[i];

        if(!blob_passes_car_light_filter(&cur, cam_sm.car_threshold))   // 先用简单的特征过滤掉大部分不可能是车灯的 blob，减少后续 PCA 的计算量和误差。
        {
            continue;
        }

        cam_sm.car_pass_count++;
        pass_flags[i] = 1u;
    }

    if(0u == cam_sm.car_pass_count)
    {
        return apply_car_target_hold(best);
    }

    for(i = 1; i < label_count && i < MAX_BLOB_COUNT; i++)
    {
        if(!pass_flags[i])
        {
            continue;
        }

        car_group_reset(&selected_group);
        car_group_reset(&anchor_group);

        car_group_add_blob(&selected_group, (uint16)i, &blobs[i]);  // 以当前 blob 作为锚点，尝试吸附紧邻的碎片形成车灯候选组合
        anchor_group.valid = 1u;
        anchor_group.label_count = 1u;
        anchor_group.label_ids[0] = (uint16)i;
        anchor_group.blob = blobs[i];

        for(j = 1; j < label_count && j < MAX_BLOB_COUNT; j++)
        {
            if((j == i) || (!pass_flags[j]))
            {
                continue;
            }

            if((selected_group.label_count < CAR_GROUP_MAX_LABELS) &&
               blob_can_join_car_group(&blobs[j], &anchor_group))   // 检查当前 blob 是否可以加入到当前候选组合中
            {
                car_group_add_blob(&selected_group, (uint16)j, &blobs[j]);
            }
        }

        width = selected_group.blob.x_max - selected_group.blob.x_min + 1;
        height = selected_group.blob.y_max - selected_group.blob.y_min + 1;
        if((selected_group.blob.area < CAR_GROUP_MIN_AREA) ||
           (width < CAR_GROUP_MIN_WIDTH) ||
           (height < CAR_GROUP_MIN_HEIGHT))
           //|| (long_side < CAR_GROUP_MIN_LONG_SIDE))
        {
            continue;
        }

        if(calc_car_group_pca(&selected_group, &cur_result))
        {
            final_score = calc_car_group_score(&selected_group, &cur_result);
            if(final_score > best_score)
            {
                best_score = final_score;
                best = cur_result;
                best_label_count = selected_group.label_count;
            }
        }

        memset(&cur_result, 0, sizeof(cur_result));
    }

    cam_sm.car_blob_count = best.valid ? best_label_count : 0u;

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

static float calc_camera_y_heading_deg(float heading_rad)
{
    float dir_x = cosf(heading_rad);
    float dir_y = sinf(heading_rad);

    // 横向灯：以摄像头 x 正方向（画面向右，dir_x 为正）为 0 度：
    // dir_y > 0 表示车头顺时针偏转，输出正角；dir_y < 0 表示逆时针，输出负角。
    float heading_x_rad = atan2f(dir_y, dir_x);

    while(heading_x_rad > 3.1415926f)
    {
        heading_x_rad -= 6.2831852f;    // 将角度规范化到 (-π, π] 范围内，避免后续使用时出现周期性跳变。
    }
    while(heading_x_rad < -3.1415926f)
    {
        heading_x_rad += 6.2831852f;
    }

    return heading_x_rad * RAD_TO_DEG_LOCAL;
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

static void write_shared_data(const CarLightResult_t *car)
{
    uint8 car_detected = get_car_light_flag(car);

    car_light_flag = car_detected;

    cam_shared_data.dbg_max_pixel = cam_sm.max_px;
    cam_shared_data.dbg_avg_pixel = calc_avg_brightness();
    cam_shared_data.dbg_bin_count = cam_sm.bin_cnt;
    cam_shared_data.dbg_edge_count = cam_sm.edge_cnt;
    cam_shared_data.dbg_blob_count = 0u;
    cam_shared_data.dbg_pass_count = 0u;
    cam_shared_data.dbg_beacon_threshold = 0u;
    cam_shared_data.dbg_car_threshold = cam_sm.car_threshold;
    cam_shared_data.dbg_car_bin_count = cam_sm.car_bin_cnt;
    cam_shared_data.dbg_car_blob_count = cam_sm.car_blob_count;
    cam_shared_data.dbg_car_pass_count = cam_sm.car_pass_count;

    if((NULL != car) && car->valid)
    {
        float wrapped_diff = 0.0f;

        if(car_filter_inited)
        {
            car_cx_filtered = car_cx_filtered * CAR_CENTROID_FILTER_ALPHA
                            + (float)car->blob.x_centroid * (1.0f - CAR_CENTROID_FILTER_ALPHA);
            car_cy_filtered = car_cy_filtered * CAR_CENTROID_FILTER_ALPHA
                            + (float)car->blob.y_centroid * (1.0f - CAR_CENTROID_FILTER_ALPHA);

            wrapped_diff = car->heading_rad - car_heading_rad_filtered;  // 处理角度周期性，确保差值在 (-π, π] 范围内，避免滤波器在周期边界处产生大跳变。
            while(wrapped_diff > 3.1415926f)
            {
                wrapped_diff -= 6.2831852f;
            }
            while(wrapped_diff < -3.1415926f)
            {
                wrapped_diff += 6.2831852f;
            }
            car_heading_rad_filtered += (1.0f - CAR_HEADING_FILTER_ALPHA) * wrapped_diff;
        }
        else
        {
            car_cx_filtered = car->blob.x_centroid;
            car_cy_filtered = car->blob.y_centroid;
            car_heading_rad_filtered = car->heading_rad;
            car_filter_inited = 1u;
        }

        while(car_heading_rad_filtered > 3.1415926f)
        {
            car_heading_rad_filtered -= 6.2831852f;
        }
        while(car_heading_rad_filtered < -3.1415926f)
        {
            car_heading_rad_filtered += 6.2831852f;
        }

        car_heading_filtered = calc_camera_y_heading_deg(car_heading_rad_filtered);
        a[0] = car_cx_filtered;
        a[1] = car_cy_filtered;
        a[2] = car_heading_filtered;



        cam_shared_data.car_cx = round_to_i16(car_cx_filtered);
        cam_shared_data.car_cy = round_to_i16(car_cy_filtered);
        cam_shared_data.car_area = (uint16)car->blob.area;
        cam_shared_data.car_valid = car_detected;
        cam_shared_data.car_heading_deg = round_to_i16(car_heading_filtered);
        cam_shared_data.car_dir_x_q10 = round_to_i16(cosf(car_heading_rad_filtered) * DIR_Q10_SCALE);
        cam_shared_data.car_dir_y_q10 = round_to_i16(sinf(car_heading_rad_filtered) * DIR_Q10_SCALE);
        cam_shared_data.car_err_long_px = car->err_long_px;
        cam_shared_data.car_err_lat_px = car->err_lat_px;
    }
    else
    {
        a[0] = 0.0f;
        a[1] = 0.0f;
        a[2] = 0.0f;
        car_heading_filtered = 0.0f;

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

    ips200_show_float(104, 220, car_heading_filtered, 3 ,3);
    cam_shared_data.frame_seq = detect_seq;
    cam_shared_data.detect_running = 1u;

    SCB_CleanInvalidateDCache_by_Addr(&cam_shared_data, sizeof(cam_shared_data));
}

static uint8 get_car_light_flag(const CarLightResult_t *car)
{
    if((NULL != car) && car->valid && (!car->is_held) && (car->blob.area > 0))
    {
        return 1u;
    }

    return 0u;
}
