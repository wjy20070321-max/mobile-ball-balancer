/**
  ******************************************************************************
  * @file    vofa.c
  * @brief   VOFA+ 串口上位机数据波形打印驱动实现
  ******************************************************************************
  */

#include "vofa.h"
#include "oled.h"
#include <math.h>
#include <stdio.h>

/**
  * @brief  VOFA 通讯外设初始化
  */
void VOFA_Init(void) {
    // USART2 (PD5/PD6) 由 CubeMX 生成的 MX_USART2_UART_Init() 初始化
}

/**
  * @brief  使用 VOFA+ JustFloat 协议向上位机发送 3 通道 float 数据波形
  * @param  ch1  通道 1 数据（例如：小球目标位置 target_x）
  * @param  ch2  通道 2 数据（例如：小球实际位置 ball_x）
  * @param  ch3  通道 3 数据（例如：舵机角度 / 车速）
  */
void VOFA_SendFrames(float ch1, float ch2, float ch3) {
    // JustFloat 协议帧定义
    VOFA_JustFloat_Frame_t frame;
    frame.ch1 = ch1;
    frame.ch2 = ch2;
    frame.ch3 = ch3;

    // VOFA+ 协议规定的固定帧尾 (IEEE 754 标准 NaN 尾帧: 0x00, 0x00, 0x80, 0x7F)
    frame.tail[0] = 0x00;
    frame.tail[1] = 0x00;
    frame.tail[2] = 0x80;
    frame.tail[3] = 0x7F;

    // 通过 USART2 发送结构体二进制字节数据 (超时设置为 20ms，留足安全余量)
    HAL_UART_Transmit(VOFA_UART, (uint8_t *)&frame, sizeof(VOFA_JustFloat_Frame_t), 20);
}

/* ============================================================================
   VOFA+ 模块独立调试接口
   ============================================================================ */
/**
  * @brief  VOFA+ 串口通讯独立测试函数
  * @note   向电脑发送正弦波、余弦波和三角波，用于验证电脑上位机能否成功接收并画出波形
  */
void VOFA_Test_Loop(void) {
    static float angle = 0.0f;
    
    // 生成模拟测试波形数据
    float sin_wave = sinf(angle);
    float cos_wave = cosf(angle);
    float tri_wave = (angle > 3.14159f) ? (6.28318f - angle) : angle;

    // 发送波形数据到 VOFA+
    VOFA_SendFrames(sin_wave, cos_wave, tri_wave);

    // OLED 显示串口发送状态
    OLED_ShowString(1, 1, "VOFA+ Wave Test");
    OLED_ShowString(2, 1, "Sending: Sin/Cos");
    OLED_ShowString(3, 1, "Baudrate: 115200");
    OLED_ShowString(4, 1, "Port: PD5/PD6   ");

    angle += 0.1f;
    if (angle > 6.28318f) {
        angle = 0.0f;
    }

    HAL_Delay(20); // 50Hz 刷新率
}
