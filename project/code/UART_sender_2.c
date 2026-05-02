#include "UART_sender_2.h"
#include "UART_receiver_2.h"

#define UART_SENDER_2_SOF0                  (0xA5)
#define UART_SENDER_2_SOF1                  (0x5A)
#define UART_SENDER_2_FRAME_OVERHEAD        (4)
#define UART_SENDER_2_FRAME_MAX_SIZE        (UART_SENDER_2_FRAME_OVERHEAD + UART_SENDER_2_MAX_FLOAT_COUNT * 4)

float UART_sender_2_test_values[4] = {1.0f, 2.0f, 3.14f, 0.0f};

static uint8 UART_sender_2_checksum(const uint8 *buffer, uint8 length)
{
    uint8 checksum = 0;
    uint8 index = 0;

    for(index = 0; index < length; index++)
    {
        checksum += buffer[index];
    }

    return checksum;
}

void UART_sender_init_2(void)
{
    UART_link_init_2();
}

uint8 UART_sender_send_floats_2(const float *values, uint8 count)
{
    uint8 frame_size = 0;
    uint8 frame_buffer[UART_SENDER_2_FRAME_MAX_SIZE] = {0};
    uint8 index = 0;

    if((NULL == values) || (0 == count) || (UART_SENDER_2_MAX_FLOAT_COUNT < count))
    {
        return ZF_FALSE;
    }

    UART_link_init_2();

    frame_size = UART_SENDER_2_FRAME_OVERHEAD + count * 4;
    frame_buffer[0] = UART_SENDER_2_SOF0;
    frame_buffer[1] = UART_SENDER_2_SOF1;
    frame_buffer[2] = count;

    for(index = 0; index < count; index++)
    {
        memcpy(&frame_buffer[3 + index * 4], &values[index], 4);
    }

    frame_buffer[frame_size - 1] = UART_sender_2_checksum(frame_buffer, frame_size - 1);
    uart_write_buffer(UART_SENDER_2_UART_INDEX, frame_buffer, frame_size);

    return ZF_TRUE;
}

void UART_sender_test_task_2(void)
{
    static float counter = 0.0f;

    UART_sender_2_test_values[0] = 1.0f;
    UART_sender_2_test_values[1] = 2.0f;
    UART_sender_2_test_values[2] = 3.14f;
    UART_sender_2_test_values[3] = counter;

    UART_sender_send_floats_2(UART_sender_2_test_values, 4);
    counter += 1.0f;

    system_delay_ms(100);
}
