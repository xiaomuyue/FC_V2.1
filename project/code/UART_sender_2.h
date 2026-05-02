#ifndef _UART_SENDER_2_H_
#define _UART_SENDER_2_H_

#include "zf_common_headfile.h"

#define UART_SENDER_2_UART_INDEX            (UART_2)
#define UART_SENDER_2_UART_BAUDRATE         (115200)
#define UART_SENDER_2_UART_TX_PIN           (UART2_TX_P10_1)
#define UART_SENDER_2_UART_RX_PIN           (UART2_RX_P10_0)
#define UART_SENDER_2_MAX_FLOAT_COUNT       (12)

extern float UART_sender_2_test_values[4];

void UART_sender_init_2(void);
uint8 UART_sender_send_floats_2(const float *values, uint8 count);
void UART_sender_test_task_2(void);

#endif
