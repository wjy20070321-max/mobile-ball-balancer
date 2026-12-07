/**
  ******************************************************************************
  * @file    maixcam.c
  * @brief   MaixCam2 视觉通信与状态机接收实现
  ******************************************************************************
  */

#include "maixcam.h"
#include "oled.h"
#include "vofa.h"
#include "tuning_config.h"
#include <stdio.h>

volatile BallData_t g_ball_data = {0};
static uint8_t rx_byte = 0; // 单字节接收缓冲区

/**
  * @brief  MaixCam 视觉串口接收初始化 (开启 USART1 中断接收)
  */
void MaixCam_Init(void) {
    g_ball_data.found = false;
    g_ball_data.x = 0.0f;
    g_ball_data.updated = false;

    // 开启 USART1 (PA9/PA10) 的单字节中断接收
    HAL_UART_Receive_IT(MAIXCAM_UART, &rx_byte, 1);
}

/**
  * @brief  每收到一个串口字节，调用一次该函数 (逐字节状态机解析)
  * @retval bool true 表示成功解析出一帧完整数据
  */
bool Ball_UART_ParseByte(uint8_t byte) {
    static uint8_t state = 0;
    static uint8_t x_low = 0;
    static uint8_t x_high = 0;

    switch (state) {
        case 0: // 等待帧头 (0xAA)
            if (byte == ALL_FRAME_HEADER) {
                state = 1;
            }
            break;

        case 1: // 接收 x 低字节
            x_low = byte;
            state = 2;
            break;

        case 2: // 接收 x 高字节
            x_high = byte;
            state = 3;
            break;

        case 3: // 检查帧尾 (0x55)
            if (byte == ALL_FRAME_TAIL) {
                int16_t raw_x = (int16_t)((uint16_t)x_low | ((uint16_t)x_high << 8));

                g_ball_data.raw_x = raw_x;

                if (raw_x == ALL_NOT_FOUND_VALUE) {
                    g_ball_data.found = false;
                    g_ball_data.x = 0.0f;
                } else if (raw_x >= -1250 && raw_x <= 1250) {
                    g_ball_data.found = true;
                    g_ball_data.x = ((float)raw_x - TUNE_VISION_ZERO_RAW) /
                                    TUNE_VISION_RAW_PER_CM;
                } else {
                    // 坐标超出范围，认为该帧无效
                    state = 0;
                    return false;
                }

                g_ball_data.updated = true;
                state = 0;
                return true;
            }

            // 帧尾错误；如果当前字节是帧头，直接开始接收下一帧
            state = (byte == ALL_FRAME_HEADER) ? 1 : 0;
            break;

        default:
            state = 0;
            break;
    }

    return false;
}

/**
  * @brief  HAL 库串口接收中断回调函数
  * @note   此函数重写 HAL_UART_RxCpltCallback，收到数据自动触发
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) { // 绑定 MaixCam 串口 (PA9/PA10)
        Ball_UART_ParseByte(rx_byte);
        
        // 重新开启下一次中断接收
        HAL_UART_Receive_IT(MAIXCAM_UART, &rx_byte, 1);
    }
}

/* ============================================================================
   MaixCam 独立调试接口
   ============================================================================ */
/**
  * @brief  视觉接收独立测试函数
  * @note   在 OLED 屏实时显示小球坐标及识别状态，同时将坐标推送到 VOFA+ 波形图
  */
void MaixCam_Test_Loop(void) {
    char uf1[17], uf2[17];

    if (g_ball_data.found) {
        snprintf(uf1, sizeof(uf1), "Ball: FOUND  ");
        snprintf(uf2, sizeof(uf2), "X: %+.2f cm", g_ball_data.x);
    } else {
        snprintf(uf1, sizeof(uf1), "Ball: LOST!  ");
        snprintf(uf2, sizeof(uf2), "X: --.-- cm  ");
    }

    OLED_ShowString(1, 1, "MaixCam Vision");
    OLED_ShowString(2, 1, uf1);
    OLED_ShowString(3, 1, uf2);
    OLED_ShowString(4, 1, g_ball_data.updated ? "New Frame OK " : "Waiting...   ");

    // 标志位清空，方便观察是否有新数据持续刷新
    g_ball_data.updated = false;

    // 推送波形至 VOFA+ 上位机 (显示视觉坐标 x)
    VOFA_SendFrames(g_ball_data.x, (float)g_ball_data.found, (float)g_ball_data.raw_x);

    HAL_Delay(30);
}
