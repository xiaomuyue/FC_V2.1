
#include "zf_common_headfile.h"

#define TASK_CNT_INC(cnt) do { if((cnt) < 0xFFFFu) { (cnt)++; } } while(0)

// **************************** PIT中断函数 ****************************
void pit0_ch0_isr()                     // 定时器通道 0 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH0);

    imu660ra_get_gyro();
    imu660ra_get_acc();
    imu660ra_update(imu660ra_gyro_x, imu660ra_gyro_y, imu660ra_gyro_z,
                    imu660ra_acc_x, imu660ra_acc_y, imu660ra_acc_z);
#if USE_PMW3901
    TASK_CNT_INC(g_task_xy_hold_cnt);
#endif

    // 角度外环每 2ms 执行一次
    pitch_rate_ref = PID_Get(&Pitch_Angle_PID, pitch_setpoint, pitch);
    roll_rate_ref = PID_Get(&Roll_Angle_PID, roll_setpoint, roll);

    // Fixed control-path gyro preprocessing
    Gyro_Filter_Update(gyro_ctrl_x_dps, gyro_ctrl_y_dps, gyro_ctrl_z_dps);

    // 角速度内环使用预处理后的陀螺数据进行闭环
    roll_out  = PID_Get(&Roll_Vel_PID,  roll_rate_ref,  gyro_x_f);
   pitch_out = PID_Get(&Pitch_Vel_PID, pitch_rate_ref, gyro_y_f);

    // roll_out  = PID_Get(&Roll_Vel_PID,  0,  gyro_x_f);
    // pitch_out = PID_Get(&Pitch_Vel_PID, 0, gyro_y_f);

    yaw_rate_ref = yaw_rate_reference_update(yaw_setpoint, yaw);
    yaw_out   = PID_Get(&Yaw_Vel_PID,   yaw_rate_ref,   gyro_z_f);

    TASK_CNT_INC(g_task_motor_ctrl_cnt);
}
void pit0_ch1_isr()                     // 定时器通道 1 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH1);
}

void pit0_ch2_isr()                     // 定时器通道 2 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH2);

    TASK_CNT_INC(g_task_wireless_cnt);
    TASK_CNT_INC(g_task_vofa_cnt);
}

void pit0_ch10_isr()                     // 定时器通道 10 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH10);

    TASK_CNT_INC(g_task_mag_cnt);
}

void pit0_ch11_isr()                     // 定时器通道 11 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH11);

    TASK_CNT_INC(g_task_tof_cnt);
}

void pit0_ch12_isr()                     // 定时器通道 12 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH12);

    TASK_CNT_INC(g_task_display_cnt);
}

void pit0_ch13_isr()                     // 定时器通道 13 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH13);

#if USE_CAMERA_TRACK
    TASK_CNT_INC(g_task_cam_track_cnt);
#endif
}

void pit0_ch14_isr()                     // 定时器通道 14 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH14);

}

void pit0_ch15_isr()                     // 定时器通道 15 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH15);

}

void pit0_ch16_isr()                     // 定时器通道 16 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH16);

}

void pit0_ch17_isr()                     // 定时器通道 17 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH17);

}

void pit0_ch18_isr()                     // 定时器通道 18 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH18);

}

void pit0_ch19_isr()                     // 定时器通道 19 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH19);

}

void pit0_ch20_isr()                     // 定时器通道 20 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH20);

}

void pit0_ch21_isr()                     // 定时器通道 21 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH21);
    tsl1401_collect_pit_handler();
}
// **************************** PIT中断函数 ****************************


// **************************** 外部中断函数 ****************************
void gpio_0_exti_isr()                  // 外部 GPIO_0 中断服务函数
{



}

void gpio_1_exti_isr()                  // 外部 GPIO_1 中断服务函数
{
    if(exti_flag_get(P01_0))		// 示例 P1_0 端口外部中断判断
    {




    }
    if(exti_flag_get(P01_1))
    {



    }
}

void gpio_2_exti_isr()                  // 外部 GPIO_2 中断服务函数
{
    if(exti_flag_get(P02_0))
    {


    }
    if(exti_flag_get(P02_4))
    {


    }

}

void gpio_3_exti_isr()                  // 外部 GPIO_3 中断服务函数
{



}

void gpio_4_exti_isr()                  // 外部 GPIO_4 中断服务函数
{



}

void gpio_5_exti_isr()                  // 外部 GPIO_5 中断服务函数
{



}


void gpio_6_exti_isr()                  // 外部 GPIO_6 中断服务函数
{



}

void gpio_7_exti_isr()                  // 外部 GPIO_7 中断服务函数
{



}

void gpio_8_exti_isr()                  // 外部 GPIO_8 中断服务函数
{



}

void gpio_9_exti_isr()                  // 外部 GPIO_9 中断服务函数
{



}

void gpio_10_exti_isr()                  // 外部 GPIO_10 中断服务函数
{



}

void gpio_11_exti_isr()                  // 外部 GPIO_11 中断服务函数
{



}

void gpio_12_exti_isr()                  // 外部 GPIO_12 中断服务函数
{



}

void gpio_13_exti_isr()                  // 外部 GPIO_13 中断服务函数
{



}

void gpio_14_exti_isr()                  // 外部 GPIO_14 中断服务函数
{



}

void gpio_15_exti_isr()                  // 外部 GPIO_15 中断服务函数
{



}

void gpio_16_exti_isr()                  // 外部 GPIO_16 中断服务函数
{



}

void gpio_17_exti_isr()                  // 外部 GPIO_17 中断服务函数
{



}

void gpio_18_exti_isr()                  // 外部 GPIO_18 中断服务函数
{



}

void gpio_19_exti_isr()                  // 外部 GPIO_19 中断服务函数
{



}

void gpio_20_exti_isr()                  // 外部 GPIO_20 中断服务函数
{



}

void gpio_21_exti_isr()                  // 外部 GPIO_21 中断服务函数
{



}

void gpio_22_exti_isr()                  // 外部 GPIO_22 中断服务函数
{



}

void gpio_23_exti_isr()                  // 外部 GPIO_23 中断服务函数
{



}
// **************************** 外部中断函数 ****************************

//// **************************** DMA中断函数 ****************************
//void dma_event_callback(void* callback_arg, cyhal_dma_event_t event)
//{
//    CY_UNUSED_PARAMETER(event);
//
//
//
//
//}
// **************************** DMA中断函数 ****************************

// **************************** 串口中断函数 ****************************
// 串口0默认作为调试串口
void uart0_isr (void)
{
    if(Cy_SCB_GetRxInterruptMask(get_scb_module(UART_0)) & CY_SCB_UART_RX_NOT_EMPTY)            // 串口0接收中断
    {
        Cy_SCB_ClearRxInterrupt(get_scb_module(UART_0), CY_SCB_UART_RX_NOT_EMPTY);              // 清除接收中断标志位

#if DEBUG_UART_USE_INTERRUPT                         				                // 如果开启 debug 串口中断
        debug_interrupr_handler();                  				                // 调用 debug 串口接收处理函数 数据会被 debug 环形缓冲区读取
#endif                                              				                // 如果修改了 DEBUG_UART_INDEX 那这段代码需要放到对应的串口中断去



    }
    else if(Cy_SCB_GetTxInterruptMask(get_scb_module(UART_0)) & CY_SCB_UART_TX_DONE)            // 串口0发送中断
    {
        Cy_SCB_ClearTxInterrupt(get_scb_module(UART_0), CY_SCB_UART_TX_DONE);                   // 清除发送中断标志位



    }
}

void uart1_isr (void)
{
    if(Cy_SCB_GetRxInterruptMask(get_scb_module(UART_1)) & CY_SCB_UART_RX_NOT_EMPTY)            // 串口1接收中断
    {
        Cy_SCB_ClearRxInterrupt(get_scb_module(UART_1), CY_SCB_UART_RX_NOT_EMPTY);              // 清除接收中断标志位

        uart_rx_interrupt_handler();
        //wireless_module_uart_handler();



    }
    else if(Cy_SCB_GetTxInterruptMask(get_scb_module(UART_1)) & CY_SCB_UART_TX_DONE)            // 串口1发送中断
    {
        Cy_SCB_ClearTxInterrupt(get_scb_module(UART_1), CY_SCB_UART_TX_DONE);                   // 清除发送中断标志位



    }
}

void uart2_isr (void)
{
    if(Cy_SCB_GetRxInterruptMask(get_scb_module(UART_2)) & CY_SCB_UART_RX_NOT_EMPTY)            // 串口2接收中断
    {
        Cy_SCB_ClearRxInterrupt(get_scb_module(UART_2), CY_SCB_UART_RX_NOT_EMPTY);              // 清除接收中断标志位

        

      //  gnss_uart_callback();


    }
    else if(Cy_SCB_GetTxInterruptMask(get_scb_module(UART_2)) & CY_SCB_UART_TX_DONE)            // 串口2发送中断
    {
        Cy_SCB_ClearTxInterrupt(get_scb_module(UART_2), CY_SCB_UART_TX_DONE);                   // 清除发送中断标志位



    }
}

void uart3_isr (void)
{
    if(Cy_SCB_GetRxInterruptMask(get_scb_module(UART_3)) & CY_SCB_UART_RX_NOT_EMPTY)            // 串口3接收中断
    {
        Cy_SCB_ClearRxInterrupt(get_scb_module(UART_3), CY_SCB_UART_RX_NOT_EMPTY);              // 清除接收中断标志位




    }
    else if(Cy_SCB_GetTxInterruptMask(get_scb_module(UART_3)) & CY_SCB_UART_TX_DONE)            // 串口3发送中断
    {
        Cy_SCB_ClearTxInterrupt(get_scb_module(UART_3), CY_SCB_UART_TX_DONE);                   // 清除发送中断标志位



    }
}

void uart4_isr (void)
{

    if(Cy_SCB_GetRxInterruptMask(get_scb_module(UART_4)) & CY_SCB_UART_RX_NOT_EMPTY)            // 串口4接收中断
    {
        Cy_SCB_ClearRxInterrupt(get_scb_module(UART_4), CY_SCB_UART_RX_NOT_EMPTY);              // 清除接收中断标志位

        uart_control_callback();

       // uart_receiver_handler();                                                                // 串口接收机回调函数


    }
    else if(Cy_SCB_GetTxInterruptMask(get_scb_module(UART_4)) & CY_SCB_UART_TX_DONE)            // 串口4发送中断
    {
        Cy_SCB_ClearTxInterrupt(get_scb_module(UART_4), CY_SCB_UART_TX_DONE);                   // 清除发送中断标志位



    }
}
// **************************** 串口中断函数 ****************************



