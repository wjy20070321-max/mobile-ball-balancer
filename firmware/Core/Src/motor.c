/**
  ******************************************************************************
  * @file    motor.c
  * @brief   TB6612 电机驱动与编码器测速实现
  ******************************************************************************
  */

#include "motor.h"
#include "tuning_config.h"

volatile int16_t g_motor_left_pwm = 0;
volatile int16_t g_motor_right_pwm = 0;

void Motor_Init(void) {
    // 开启定时器 PWM 输出
    HAL_TIM_PWM_Start(MOTOR_L_PWM_TIM, MOTOR_L_PWM_CHANNEL);
    HAL_TIM_PWM_Start(MOTOR_R_PWM_TIM, MOTOR_R_PWM_CHANNEL);

    // 开启编码器计数 (正交解码模式)
    HAL_TIM_Encoder_Start(ENCODER_L_TIM, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(ENCODER_R_TIM, TIM_CHANNEL_ALL);

    // 初始状态下停止电机
    Motor_Stop();
}

/**
  * @brief  设置左右电机 PWM 与方向
  * @param  left_pwm:  左轮 PWM (-999 ~ +999)
  * @param  right_pwm: 右轮 PWM (-999 ~ +999)
  */
void Motor_SetSpeed(int16_t left_pwm, int16_t right_pwm) {
    left_pwm = (int16_t)((float)left_pwm * TUNE_MOTOR_LEFT_SCALE);
    right_pwm = (int16_t)((float)right_pwm * TUNE_MOTOR_RIGHT_SCALE);

    // 1. 全局 PWM 幅值严格限幅
    if (left_pwm > MOTOR_PWM_MAX)   left_pwm = MOTOR_PWM_MAX;
    if (left_pwm < MOTOR_PWM_MIN)   left_pwm = MOTOR_PWM_MIN;
    if (right_pwm > MOTOR_PWM_MAX)  right_pwm = MOTOR_PWM_MAX;
    if (right_pwm < MOTOR_PWM_MIN)  right_pwm = MOTOR_PWM_MIN;

    g_motor_left_pwm = left_pwm;
    g_motor_right_pwm = right_pwm;

    // 2. 后驱安装方向：正值对应小车前进
    if (left_pwm >= 0) {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_SET);   // PG8
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_RESET); // PG7
        __HAL_TIM_SET_COMPARE(MOTOR_L_PWM_TIM, MOTOR_L_PWM_CHANNEL, (uint16_t)left_pwm);
    } else {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(MOTOR_L_PWM_TIM, MOTOR_L_PWM_CHANNEL, (uint16_t)(-left_pwm));
    }

    // 3. 后驱安装方向：正值对应小车前进
    if (right_pwm >= 0) {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_SET);   // PG6
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_RESET); // PG5
        __HAL_TIM_SET_COMPARE(MOTOR_R_PWM_TIM, MOTOR_R_PWM_CHANNEL, (uint16_t)right_pwm);
    } else {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(MOTOR_R_PWM_TIM, MOTOR_R_PWM_CHANNEL, (uint16_t)(-right_pwm));
    }
}

/**
  * @brief  TB6612 短刹车：PWM保持高电平，IN1/IN2同时拉高
  */
void Motor_Stop(void) {
    g_motor_left_pwm = 0;
    g_motor_right_pwm = 0;

    HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(MOTOR_L_PWM_TIM, MOTOR_L_PWM_CHANNEL, MOTOR_PWM_MAX);
    __HAL_TIM_SET_COMPARE(MOTOR_R_PWM_TIM, MOTOR_R_PWM_CHANNEL, MOTOR_PWM_MAX);
}

/**
  * @brief  读取增量脉冲数并清零定时器
  */
void Encoder_ReadTicks(int16_t *left_ticks, int16_t *right_ticks) {
    if (left_ticks != NULL) {
        *left_ticks = (int16_t)__HAL_TIM_GET_COUNTER(ENCODER_L_TIM);
        __HAL_TIM_SET_COUNTER(ENCODER_L_TIM, 0);
    }
    
    if (right_ticks != NULL) {
        *right_ticks = (int16_t)__HAL_TIM_GET_COUNTER(ENCODER_R_TIM);
        __HAL_TIM_SET_COUNTER(ENCODER_R_TIM, 0);
    }
}
