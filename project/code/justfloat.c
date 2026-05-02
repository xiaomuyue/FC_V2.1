#include"justfloat.h"

typedef union
{
    float fdata;
    unsigned long ldata;
} FloatLongType;
 
/*
将浮点数f转化为4个字节数据存放在byte[4]中
*/
void Float_to_Byte(float f,unsigned char byte[])
{
    FloatLongType fl;
    fl.fdata=f;
    byte[0]=(unsigned char)fl.ldata;
    byte[1]=(unsigned char)(fl.ldata>>8);
    byte[2]=(unsigned char)(fl.ldata>>16);
    byte[3]=(unsigned char)(fl.ldata>>24);
}

static void justfloat_send_channels(const float *values, uint8 count)
{
    uint8 index = 0;
    uint8 byte[4] = {0};
    uint8 tail[4] = {0x00, 0x00, 0x80, 0x7f};

    for(index = 0; index < count; index++)
    {
        Float_to_Byte(values[index], byte);
        uart_write_buffer(UART_1, byte, 4);
    }

    uart_write_buffer(UART_1, tail, 4);
}
 
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将单个float数据类型的数据通过串口发送
// 参数说明     a需要传送的两组数据
// 返回参数     void
// 使用示例     JustFloat_Test_one(sin(t));
// 备注信息     通过vofa串口显示波形图
//-------------------------------------------------------------------------------------------------------------------
 
void JustFloat_Test_one(float a)   //justfloat 数据协议测试//可传输两组数据
{
    const float values[] = {a};
    justfloat_send_channels(values, 1u);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将两组float数据类型的数据通过串口发送
// 参数说明     a、b需要传送的两组数据
// 返回参数     void
// 使用示例     JustFloat_Test_two(sin(t),sin(2*t));
// 备注信息     通过vofa串口显示波形图
//-------------------------------------------------------------------------------------------------------------------
 
void JustFloat_Test_two(float a, float b)   //justfloat 数据协议测试//可传输两组数据
{
    const float values[] = {a, b};
    justfloat_send_channels(values, 2u);
}
 
 
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将三组float数据类型的数据通过串口发送
// 参数说明     a、b、c需要传送的三组数据
// 返回参数     void
// 使用示例     JustFloat_Test_three(sin(t),sin(2*t)，sin(3*t));
// 备注信息     通过vofa串口显示波形图
//-------------------------------------------------------------------------------------------------------------------
 
void JustFloat_Test_three(float a, float b,float c)   //justfloat 数据协议测试
{
    const float values[] = {a, b, c};
    justfloat_send_channels(values, 3u);
}


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将四组float数据类型的数据通过串口发送
// 参数说明     a, b, c, d 需要传送的四组数据
// 使用示例     JustFloat_Test_four(val1, val2, val3, val4);
//-------------------------------------------------------------------------------------------------------------------
void JustFloat_Test_four(float a, float b, float c, float d)
{
    const float values[] = {a, b, c, d};
    justfloat_send_channels(values, 4u);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将五组float数据类型的数据通过串口发送
// 参数说明     a, b, c, d, e 需要传送的五组数据
//-------------------------------------------------------------------------------------------------------------------
void JustFloat_Test_five(float a, float b, float c, float d, float e)
{
    const float values[] = {a, b, c, d, e};
    justfloat_send_channels(values, 5u);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将六组float数据类型的数据通过串口发送
// 参数说明     a, b, c, d, e, f 需要传送的六组数据
//-------------------------------------------------------------------------------------------------------------------
void JustFloat_Test_six(float a, float b, float c, float d, float e, float f)
{
    const float values[] = {a, b, c, d, e, f};
    justfloat_send_channels(values, 6u);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将七组float数据类型的数据通过串口发送
// 参数说明     a, b, c, d, e, f, g 需要传送的七组数据
//-------------------------------------------------------------------------------------------------------------------
void JustFloat_Test_seven(float a, float b, float c, float d, float e, float f, float g)
{
    const float values[] = {a, b, c, d, e, f, g};
    justfloat_send_channels(values, 7u);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将八组float数据类型的数据通过串口发送
// 参数说明     a, b, c, d, e, f, g, h 需要传送的八组数据
//-------------------------------------------------------------------------------------------------------------------
void JustFloat_Test_eight(float a, float b, float c, float d, float e, float f, float g, float h)
{
    const float values[] = {a, b, c, d, e, f, g, h};
    justfloat_send_channels(values, 8u);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将九组float数据类型的数据通过串口发送
// 参数说明     a, b, c, d, e, f, g, h, i 需要传送的九组数据
//-------------------------------------------------------------------------------------------------------------------
void JustFloat_Test_nine(float a, float b, float c, float d, float e, float f, float g, float h, float i)
{
    const float values[] = {a, b, c, d, e, f, g, h, i};
    justfloat_send_channels(values, 9u);
}