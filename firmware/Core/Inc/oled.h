/**
  ******************************************************************************
  * @file    oled.h
  * @brief   0.96寸 I2C OLED 屏幕驱动头文件 (软件 I2C)
  ******************************************************************************
  */

#ifndef __OLED_H
#define __OLED_H

#include "hardware_config.h"

// OLED I2C 引脚在 hardware_config.h 中统一定义：PB6=SCL，PB7=SDA。

// 引脚电平控制宏
#define OLED_SCL_CLR()      HAL_GPIO_WritePin(OLED_SCL_PORT, OLED_SCL_PIN, GPIO_PIN_RESET)
#define OLED_SCL_SET()      HAL_GPIO_WritePin(OLED_SCL_PORT, OLED_SCL_PIN, GPIO_PIN_SET)
#define OLED_SDA_CLR()      HAL_GPIO_WritePin(OLED_SDA_PORT, OLED_SDA_PIN, GPIO_PIN_RESET)
#define OLED_SDA_SET()      HAL_GPIO_WritePin(OLED_SDA_PORT, OLED_SDA_PIN, GPIO_PIN_SET)

// API 函数声明
void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);

/* ---------------- 调试接口 ---------------- */
void OLED_Test_Loop(void); // 在 main 循环中调用的 OLED 屏独立显示测试

#endif /* __OLED_H */
