#ifndef SMALL_DRIVER_UART_CONTROL_H_
#define SMALL_DRIVER_UART_CONTROL_H_

#include "zf_common_headfile.h"


#define SMALL_DRIVER_UART                       (UART_4        )

#define SMALL_DRIVER_BAUDRATE                   (460800        )

#define SMALL_DRIVER_RX                         (UART4_TX_P14_1)

#define SMALL_DRIVER_TX                         (UART4_RX_P14_0)

typedef struct
{
    uint8 send_data_buffer[11];                 // ���ͻ�������

    uint8 receive_data_buffer[11];              // ���ջ�������

    uint8 receive_data_count;                   // ���ռ���

    uint8 sum_check_data;                       // У��λ

    int16 receive_speed_data[4];                // ���յ��ĵ���ٶ�����

}small_device_value_struct;

extern small_device_value_struct motor_value;



void uart_control_callback(void);                                   // ��ˢ���� ���ڽ��ջص�����

void small_driver_set_duty(int16 motor_duty_1, int16 motor_duty_2, int16 motor_duty_3, int16 motor_duty_4);      // ��ˢ���� ���õ��ռ�ձ�

void small_driver_get_speed(void);                                  // ��ˢ���� ��ȡ�ٶ���Ϣ

void small_driver_uart_init(void);                                  // ��ˢ���� ����ͨѶ��ʼ��


#endif
