#ifndef _UART_receiver_h_
#define _UART_receiver_h_

/*********************************************************************************************************************
* 文件名称          UART_receiver
* 适用场景          CYT4BB7 UART0 双向轮流收发接收端
*
* 功能说明
* 1. 使用 UART0 接收多个 float 数据
* 2. 协议固定为：
*    帧头0 0xA5
*    帧头1 0x5A
*    数据个数 count
*    count 个 float 原始 4 字节数据
*    1 字节校验和（前面所有字节累加和）
*
* 接线说明
* 本端 UART0_TX(P00_1) -> 对端 UART0_RX(P00_0)
* 对端 UART0_TX(P00_1) -> 本端 UART0_RX(P00_0)
* 两端 GND 共地
*
* 使用说明
* 1. 发送和接收共用同一个 UART0，推荐在 main 中先执行 UART_receiver_init()
*    UART_receiver_init() 内部会调用 UART_link_init()，同时清空接收解析状态
* 2. 如果只想先做底层串口初始化，也可以先执行 UART_link_init()
* 3. 在 while 循环中持续执行 UART_receiver_task()
* 4. 当 UART_receiver_frame_ready 置 1 时，说明收到一帧新数据
* 5. 数据在 UART_receiver_values[0 ... UART_receiver_count - 1]
* 6. 读取完成后执行 UART_receiver_clear_flag()
* 7. 双向轮流收发推荐按“飞机先发一帧，车再回一帧”的请求应答顺序运行
* 8. 当前默认上限为 12 个 float 参数，接收端可直接解析 9 参数以上的扩展帧
*
* 注意事项
* 1. 当前工程默认 debug_init() 也占用 UART0，使用本文件时不要再开启 debug_init()
* 2. 如果要做双向轮流收发，需要同时把 UART_sender.c/.h 和 UART_receiver.c/.h 加到工程里
* 3. 本模块使用轮询接收 UART0，不依赖串口时钟线
*********************************************************************************************************************/

#include "zf_common_headfile.h"

#define UART_RECEIVER_UART_INDEX          (UART_0)
#define UART_RECEIVER_UART_BAUDRATE       (115200)
#define UART_RECEIVER_UART_TX_PIN         (UART0_TX_P00_1)
#define UART_RECEIVER_UART_RX_PIN         (UART0_RX_P00_0)
#define UART_RECEIVER_MAX_FLOAT_COUNT     (12)

typedef struct
{
    uint8 frame_ready;
    uint8 float_count;
    uint8 state;
    uint8 index;
    uint8 expected_size;
    uint8 buffer[4 + UART_RECEIVER_MAX_FLOAT_COUNT * 4];
    float values[UART_RECEIVER_MAX_FLOAT_COUNT];
    uint32 success_count;
    uint32 error_count;
} UART_receiver_struct;

extern UART_receiver_struct UART_receiver_device;
extern float UART_receiver_values[UART_RECEIVER_MAX_FLOAT_COUNT];
extern uint8 UART_receiver_count;
extern uint8 UART_receiver_frame_ready;
extern uint32 UART_receiver_success_count;
extern uint32 UART_receiver_error_count;

void UART_link_init(void);
void UART_receiver_init(void);
void UART_receiver_task(void);
void UART_receiver_feed_byte(uint8 byte);
uint8 UART_receiver_read(float *values, uint8 *count);
void UART_receiver_clear_flag(void);

#endif
