/**
  ******************************************************************************
  * @file    sensor_gray.c
  * @brief   数字量灰度循迹传感器驱动实现
  ******************************************************************************
  */

#include "sensor_gray.h"
#include "tuning_config.h"

volatile uint8_t g_gray_raw = 0U;

void Sensor_Gray_Init(void) {
    // GPIO 初始化由 CubeMX 处理
}

uint8_t Sensor_Gray_ReadRaw(void) {
    uint8_t raw_val = 0x00;

    if (HAL_GPIO_ReadPin(GRAY_1_GPIO_PORT, GRAY_1_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 0); // PF14
    if (HAL_GPIO_ReadPin(GRAY_2_GPIO_PORT, GRAY_2_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 1); // PG0
    if (HAL_GPIO_ReadPin(GRAY_3_GPIO_PORT, GRAY_3_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 2); // PG3
    if (HAL_GPIO_ReadPin(GRAY_4_GPIO_PORT, GRAY_4_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 3); // PG4
    if (HAL_GPIO_ReadPin(GRAY_5_GPIO_PORT, GRAY_5_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 4); // PF2
    if (HAL_GPIO_ReadPin(GRAY_6_GPIO_PORT, GRAY_6_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 5); // PF4
    if (HAL_GPIO_ReadPin(GRAY_7_GPIO_PORT, GRAY_7_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 6); // PE7
    if (HAL_GPIO_ReadPin(GRAY_8_GPIO_PORT, GRAY_8_PIN) == GRAY_LINE_TRIGGER_STATE) raw_val |= (1 << 7); // PF12

    g_gray_raw = raw_val;
    return raw_val;
}

float Sensor_Gray_GetError(void) {
    uint8_t val = Sensor_Gray_ReadRaw();
    float sum = 0.0f;
    uint8_t count = 0;
    static float last_error = 0.0f;
    static int8_t last_direction = 0;

    /* Match the physical array: sensors are dense near the center and sparse outside. */
    static const float weights[8] = {
        TUNE_GRAY_POS_1, TUNE_GRAY_POS_2, TUNE_GRAY_POS_3, TUNE_GRAY_POS_4,
        TUNE_GRAY_POS_5, TUNE_GRAY_POS_6, TUNE_GRAY_POS_7, TUNE_GRAY_POS_8
    };

    for (uint8_t i = 0; i < 8; i++) {
        if (val & (1 << i)) {
            sum += weights[i];
            count++;
        }
    }

    /* When the line is lost, progressively search toward its last known side. */
    if (count == 0) {
        if (last_direction < 0) {
            last_error -= TUNE_GRAY_LOST_STEP;
            if (last_error < -TUNE_GRAY_LOST_MAX) last_error = -TUNE_GRAY_LOST_MAX;
        } else if (last_direction > 0) {
            last_error += TUNE_GRAY_LOST_STEP;
            if (last_error > TUNE_GRAY_LOST_MAX) last_error = TUNE_GRAY_LOST_MAX;
        }
        return last_error;
    }

    last_error = sum / (float)count;
    if (last_error < -0.1f) last_direction = -1;
    if (last_error > 0.1f) last_direction = 1;
    return last_error;
}

uint8_t Sensor_Gray_IsLineCount(uint8_t minimum_count) {
    uint8_t val = Sensor_Gray_ReadRaw();
    uint8_t count = 0;
    
    for (uint8_t i = 0; i < 8; i++) {
        if (val & (1 << i)) count++;
    }
    
    return (count >= minimum_count) ? 1U : 0U;
}

uint8_t Sensor_Gray_IsStopLine(void) {
    return Sensor_Gray_IsLineCount(TUNE_GRAY_STOP_SENSOR_COUNT);
}
