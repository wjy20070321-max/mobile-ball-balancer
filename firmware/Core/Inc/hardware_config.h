/**
  ******************************************************************************
  * @file    hardware_config.h
  * @brief   2026电赛H题 - 车载平衡滚球运动控制系统 硬件引脚与外设映射头文件
  * @note    严格对应 STM32F407ZGT6 器件引脚分配表
  ******************************************************************************
  */

#ifndef __HARDWARE_CONFIG_H
#define __HARDWARE_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* ============================================================================
   1. 定时器与串口外设句柄声明 (外部引入 CubeMX 生成的句柄)
   ============================================================================ */
extern TIM_HandleTypeDef htim2;   // PWM 舵机 (PA15)
extern TIM_HandleTypeDef htim3;   // 左轮编码器 (PB4, PB5)
extern TIM_HandleTypeDef htim4;   // 右轮编码器 (PD12, PD13)
extern TIM_HandleTypeDef htim6;   // 1ms 系统时基，分频产生 10ms 控制周期
extern TIM_HandleTypeDef htim1;   // 电机 A/B PWM (PE9, PE11)

extern UART_HandleTypeDef huart1; // MaixCam2 视觉通信 (PA9, PA10)
extern UART_HandleTypeDef huart2; // VOFA+ 调试串口 (PD5, PD6)

/* ============================================================================
   2. 八路灰度传感器 GPIO 映射
   ============================================================================ */
#define GRAY_1_GPIO_PORT    GPIOF
#define GRAY_1_PIN          GPIO_PIN_14

#define GRAY_2_GPIO_PORT    GPIOG
#define GRAY_2_PIN          GPIO_PIN_0

#define GRAY_3_GPIO_PORT    GPIOG
#define GRAY_3_PIN          GPIO_PIN_3

#define GRAY_4_GPIO_PORT    GPIOG
#define GRAY_4_PIN          GPIO_PIN_4

#define GRAY_5_GPIO_PORT    GPIOF
#define GRAY_5_PIN          GPIO_PIN_2

#define GRAY_6_GPIO_PORT    GPIOF
#define GRAY_6_PIN          GPIO_PIN_4

#define GRAY_7_GPIO_PORT    GPIOE
#define GRAY_7_PIN          GPIO_PIN_7

#define GRAY_8_GPIO_PORT    GPIOF
#define GRAY_8_PIN          GPIO_PIN_12

/* ============================================================================
   3. 直流电机驱动 GPIO 与 PWM 映射
   ============================================================================ */
/* 左直流电机 */
#define MOTOR_L_PWM_TIM     &htim1
#define MOTOR_L_PWM_CHANNEL TIM_CHANNEL_1  // PE9, 电机 A
#define MOTOR_L_IN1_PORT    GPIOG
#define MOTOR_L_IN1_PIN     GPIO_PIN_8
#define MOTOR_L_IN2_PORT    GPIOG
#define MOTOR_L_IN2_PIN     GPIO_PIN_7

/* 右直流电机 */
#define MOTOR_R_PWM_TIM     &htim1
#define MOTOR_R_PWM_CHANNEL TIM_CHANNEL_2  // PE11, 电机 B
#define MOTOR_R_IN1_PORT    GPIOG
#define MOTOR_R_IN1_PIN     GPIO_PIN_6
#define MOTOR_R_IN2_PORT    GPIOG
#define MOTOR_R_IN2_PIN     GPIO_PIN_5

/* ============================================================================
   4. PWM 舵机映射
   ============================================================================ */
#define SERVO_PWM_TIM       &htim2
#define SERVO_PWM_CHANNEL   TIM_CHANNEL_1  // PA15

/* ============================================================================
   5. 编码器定时器映射
   ============================================================================ */
#define ENCODER_L_TIM       &htim3         // PB4 (A), PB5 (B)
#define ENCODER_R_TIM       &htim4         // PD12 (A), PD13 (B)

/* ============================================================================
   6. 菜单按键 GPIO 映射
   ============================================================================ */
#define KEY_UP_PORT         GPIOF
#define KEY_UP_PIN          GPIO_PIN_3  // 上一个

#define KEY_DOWN_PORT       GPIOF
#define KEY_DOWN_PIN        GPIO_PIN_5  // 下一个

#define KEY_OK_PORT         GPIOE
#define KEY_OK_PIN          GPIO_PIN_4  // 确认/启动

#define KEY_BACK_PORT       GPIOC
#define KEY_BACK_PIN        GPIO_PIN_13 // 返回/停止 (原 KEY_ACK 改为标准 KEY_BACK)

/* ============================================================================
   7. 通信串口映射
   ============================================================================ */
#define MAIXCAM_UART        &huart1     // PA9 (TX), PA10 (RX)
#define VOFA_UART           &huart2     // PD5 (RX), PD6 (TX)

/* ============================================================================
   8. 0.96寸 OLED 屏幕 (软件 I2C) GPIO 映射
   ============================================================================ */
#define OLED_SCL_PORT       GPIOB
#define OLED_SCL_PIN        GPIO_PIN_6

#define OLED_SDA_PORT       GPIOB
#define OLED_SDA_PIN        GPIO_PIN_7

#ifdef __cplusplus
}
#endif

#endif /* __HARDWARE_CONFIG_H */
