#ifndef _UART_RECEIVER_2_H_
#define _UART_RECEIVER_2_H_

#include "zf_common_headfile.h"

#define UART_RECEIVER_2_UART_INDEX          (UART_2)
#define UART_RECEIVER_2_UART_BAUDRATE       (115200)
#define UART_RECEIVER_2_UART_TX_PIN         (UART2_TX_P10_1)
#define UART_RECEIVER_2_UART_RX_PIN         (UART2_RX_P10_0)
#define UART_RECEIVER_2_MAX_FLOAT_COUNT     (12)

typedef struct
{
    uint8 frame_ready;
    uint8 float_count;
    uint8 state;
    uint8 index;
    uint8 expected_size;
    uint8 buffer[4 + UART_RECEIVER_2_MAX_FLOAT_COUNT * 4];
    float values[UART_RECEIVER_2_MAX_FLOAT_COUNT];
    uint32 success_count;
    uint32 error_count;
} UART_receiver_2_struct;

extern UART_receiver_2_struct UART_receiver_2_device;
extern float UART_receiver_2_values[UART_RECEIVER_2_MAX_FLOAT_COUNT];
extern uint8 UART_receiver_2_count;
extern uint8 UART_receiver_2_frame_ready;
extern uint32 UART_receiver_2_success_count;
extern uint32 UART_receiver_2_error_count;

void UART_link_init_2(void);
void UART_receiver_init_2(void);
void UART_receiver_task_2(void);
void UART_receiver_feed_byte_2(uint8 byte);
uint8 UART_receiver_read_2(float *values, uint8 *count);
void UART_receiver_clear_flag_2(void);

#endif
