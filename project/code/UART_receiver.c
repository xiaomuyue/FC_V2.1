#include "zf_common_headfile.h"

#define UART_RECEIVER_SOF0                (0xA5)
#define UART_RECEIVER_SOF1                (0x5A)
#define UART_RECEIVER_FRAME_OVERHEAD      (4)

enum
{
    UART_RECEIVER_STATE_WAIT_SOF0 = 0,
    UART_RECEIVER_STATE_WAIT_SOF1,
    UART_RECEIVER_STATE_WAIT_COUNT,
    UART_RECEIVER_STATE_WAIT_PAYLOAD
};

UART_receiver_struct UART_receiver_device;
float UART_receiver_values[UART_RECEIVER_MAX_FLOAT_COUNT] = {0};
uint8 UART_receiver_count = 0;
uint8 UART_receiver_frame_ready = ZF_FALSE;
uint32 UART_receiver_success_count = 0;
uint32 UART_receiver_error_count = 0;
static uint8 uart_link_initialized = ZF_FALSE;
static uint8 uart_receiver_state_initialized = ZF_FALSE;

static void UART_receiver_reset(UART_receiver_struct *receiver)
{
    receiver->state = UART_RECEIVER_STATE_WAIT_SOF0;
    receiver->index = 0;
    receiver->expected_size = 0;
}

static uint8 UART_receiver_checksum(const uint8 *buffer, uint8 length)
{
    uint8 checksum = 0;
    uint8 index = 0;

    for(index = 0; index < length; index++)
    {
        checksum += buffer[index];
    }

    return checksum;
}

void UART_link_init(void)
{
    if(ZF_FALSE == uart_link_initialized)
    {
        uart_init(UART_RECEIVER_UART_INDEX, UART_RECEIVER_UART_BAUDRATE, UART_RECEIVER_UART_TX_PIN, UART_RECEIVER_UART_RX_PIN);
        uart_link_initialized = ZF_TRUE;
    }
}

void UART_receiver_init(void)
{
    UART_link_init();
    memset(&UART_receiver_device, 0, sizeof(UART_receiver_device));
    UART_receiver_reset(&UART_receiver_device);
    memset(UART_receiver_values, 0, sizeof(UART_receiver_values));
    UART_receiver_count = 0;
    UART_receiver_frame_ready = ZF_FALSE;
    UART_receiver_success_count = 0;
    UART_receiver_error_count = 0;
    uart_receiver_state_initialized = ZF_TRUE;
}

void UART_receiver_feed_byte(uint8 byte)
{
    uint8 checksum = 0;
    uint8 index = 0;

    switch(UART_receiver_device.state)
    {
        case UART_RECEIVER_STATE_WAIT_SOF0:
        {
            if(UART_RECEIVER_SOF0 == byte)
            {
                UART_receiver_device.buffer[0] = byte;
                UART_receiver_device.index = 1;
                UART_receiver_device.state = UART_RECEIVER_STATE_WAIT_SOF1;
            }
        } break;

        case UART_RECEIVER_STATE_WAIT_SOF1:
        {
            if(UART_RECEIVER_SOF1 == byte)
            {
                UART_receiver_device.buffer[1] = byte;
                UART_receiver_device.index = 2;
                UART_receiver_device.state = UART_RECEIVER_STATE_WAIT_COUNT;
            }
            else
            {
                UART_receiver_reset(&UART_receiver_device);
                if(UART_RECEIVER_SOF0 == byte)
                {
                    UART_receiver_device.buffer[0] = byte;
                    UART_receiver_device.index = 1;
                    UART_receiver_device.state = UART_RECEIVER_STATE_WAIT_SOF1;
                }
            }
        } break;

        case UART_RECEIVER_STATE_WAIT_COUNT:
        {
            if((0 == byte) || (UART_RECEIVER_MAX_FLOAT_COUNT < byte))
            {
                UART_receiver_device.error_count++;
                UART_receiver_reset(&UART_receiver_device);
            }
            else
            {
                UART_receiver_device.buffer[2] = byte;
                UART_receiver_device.index = 3;
                UART_receiver_device.expected_size = UART_RECEIVER_FRAME_OVERHEAD + byte * 4;
                UART_receiver_device.state = UART_RECEIVER_STATE_WAIT_PAYLOAD;
            }
        } break;

        case UART_RECEIVER_STATE_WAIT_PAYLOAD:
        {
            UART_receiver_device.buffer[UART_receiver_device.index++] = byte;
            if(UART_receiver_device.index >= UART_receiver_device.expected_size)
            {
                checksum = UART_receiver_checksum(UART_receiver_device.buffer, UART_receiver_device.expected_size - 1);
                if(checksum == UART_receiver_device.buffer[UART_receiver_device.expected_size - 1])
                {
                    UART_receiver_device.float_count = UART_receiver_device.buffer[2];
                    for(index = 0; index < UART_receiver_device.float_count; index++)
                    {
                        memcpy(&UART_receiver_device.values[index], &UART_receiver_device.buffer[3 + index * 4], 4);
                    }
                    UART_receiver_device.frame_ready = ZF_TRUE;
                    UART_receiver_device.success_count++;
                }
                else
                {
                    UART_receiver_device.error_count++;
                }

                UART_receiver_reset(&UART_receiver_device);
            }
        } break;

        default:
        {
            UART_receiver_reset(&UART_receiver_device);
        } break;
    }
}

void UART_receiver_task(void)
{
    uint8 byte = 0;

    if(ZF_FALSE == uart_receiver_state_initialized)
    {
        UART_receiver_init();
    }

    while(uart_query_byte(UART_RECEIVER_UART_INDEX, &byte))
    {
        UART_receiver_feed_byte(byte);
    }

    if(UART_receiver_read(UART_receiver_values, &UART_receiver_count))
    {
        UART_receiver_frame_ready = ZF_TRUE;
    }

    UART_receiver_success_count = UART_receiver_device.success_count;
    UART_receiver_error_count = UART_receiver_device.error_count;
}

uint8 UART_receiver_read(float *values, uint8 *count)
{
    if(ZF_FALSE == UART_receiver_device.frame_ready)
    {
        return ZF_FALSE;
    }

    if(NULL != count)
    {
        *count = UART_receiver_device.float_count;
    }

    if(NULL != values)
    {
        memcpy(values, UART_receiver_device.values, UART_receiver_device.float_count * sizeof(float));
    }

    UART_receiver_device.frame_ready = ZF_FALSE;
    return ZF_TRUE;
}

void UART_receiver_clear_flag(void)
{
    UART_receiver_device.frame_ready = ZF_FALSE;
    UART_receiver_frame_ready = ZF_FALSE;
}
