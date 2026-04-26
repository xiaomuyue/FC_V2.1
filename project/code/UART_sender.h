#ifndef _UART_sender_h_
#define _UART_sender_h_

/*********************************************************************************************************************
* 文件名称          UART_sender
* 适用场景          CYT4BB7 UART0 双向轮流收发发送端
*
* 功能说明
* 1. 使用 UART0 发送多个 float 数据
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
* 1. 如果本端既要发送也要接收，推荐先执行 UART_receiver_init() 或 UART_link_init()
* 2. 发送和接收共用同一个 UART0，调用 UART_sender_send_floats(values, count) 即可发一帧
* 3. 双向轮流收发推荐按“飞机先发一帧，车再回一帧”的请求应答顺序运行
* 4. 如果只想快速测试发送，可以执行 UART_sender_init() 后直接调用 UART_sender_test_task()
* 5. 当前默认上限为 12 个 float 参数，可覆盖“头帧、状态帧、A~F、尾帧”这类 9 参数场景
*
* 注意事项
* 1. 当前工程默认 debug_init() 也占用 UART0，使用本文件时不要再开启 debug_init()
* 2. 如果要做双向轮流收发，需要同时把 UART_sender.c/.h 和 UART_receiver.c/.h 加到工程里
* 3. 本模块使用标准 UART 异步通信，不需要串口时钟线
*********************************************************************************************************************/

#include "zf_common_headfile.h"

#define UART_SENDER_UART_INDEX            (UART_0)
#define UART_SENDER_UART_BAUDRATE         (115200)
#define UART_SENDER_UART_TX_PIN           (UART0_TX_P00_1)
#define UART_SENDER_UART_RX_PIN           (UART0_RX_P00_0)
#define UART_SENDER_MAX_FLOAT_COUNT       (12)

extern float UART_sender_test_values[4];

void UART_link_init(void);
void UART_sender_init(void);
uint8 UART_sender_send_floats(const float *values, uint8 count);
void UART_sender_test_task(void);

#endif
