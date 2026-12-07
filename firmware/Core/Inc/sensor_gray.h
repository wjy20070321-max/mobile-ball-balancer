/**
  ******************************************************************************
  * @file    sensor_gray.h
  * @brief   八路灰度循迹传感器驱动头文件
  ******************************************************************************
  */

#ifndef __SENSOR_GRAY_H
#define __SENSOR_GRAY_H

#include "hardware_config.h"
#include "tuning_config.h"

// 传感器触发电平定义（根据硬件模组修改：一般识别到黑线输出高电平 GPIO_PIN_SET，若为低电平改为 GPIO_PIN_RESET）
#if TUNE_GRAY_LINE_IS_HIGH
#define GRAY_LINE_TRIGGER_STATE    GPIO_PIN_SET
#else
#define GRAY_LINE_TRIGGER_STATE    GPIO_PIN_RESET
#endif

extern volatile uint8_t g_gray_raw;

void Sensor_Gray_Init(void);
uint8_t Sensor_Gray_ReadRaw(void);
float Sensor_Gray_GetError(void);
uint8_t Sensor_Gray_IsLineCount(uint8_t minimum_count);
uint8_t Sensor_Gray_IsStopLine(void);

/* ---------------- 调试接口 ---------------- */
void Sensor_Gray_Test_Loop(void); // 在 main 循环中调用的灰度单体测试函数

#endif /* __SENSOR_GRAY_H */
