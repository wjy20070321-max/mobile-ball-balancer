/**
  ******************************************************************************
  * @file    maixcam.h
  * @brief   MaixCam2 视觉通信与状态机接收头文件
  ******************************************************************************
  */

#ifndef __MAIXCAM_H
#define __MAIXCAM_H

#include "hardware_config.h"
#include <stdbool.h>
#include <stdint.h>

#define ALL_FRAME_HEADER     0xAA
#define ALL_FRAME_TAIL       0x55
#define ALL_NOT_FOUND_VALUE  INT16_MIN

typedef struct {
    float x;          // 实际坐标：-12.50 ~ +12.50 cm
    int16_t raw_x;    // 接收到的原始值：-1250 ~ 1250
    bool found;       // 是否检测到小球
    bool updated;     // 是否收到一帧新数据
} BallData_t;

extern volatile BallData_t g_ball_data;

void MaixCam_Init(void);
bool Ball_UART_ParseByte(uint8_t byte);

/* ---------------- 调试接口 ---------------- */
void MaixCam_Test_Loop(void); // 在 main 循环中调用的视觉测试函数

#endif /* __MAIXCAM_H */
