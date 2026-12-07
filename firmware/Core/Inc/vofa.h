/**
  ******************************************************************************
  * @file    vofa.h
  * @brief   VOFA+ 串口上位机数据波形打印驱动头文件
  ******************************************************************************
  */

#ifndef __VOFA_H
#define __VOFA_H

#include "hardware_config.h"

#pragma pack(1) // 开启单字节对齐，防止结构体内存填充导致串口帧错位
typedef struct {
    float ch1;
    float ch2;
    float ch3;
    uint8_t tail[4]; // 协议尾帧：0x00, 0x00, 0x80, 0x7F (小端 IEEE 754 标准 NaN)
} VOFA_JustFloat_Frame_t;
#pragma pack()   // 恢复默认对齐

void VOFA_Init(void);
void VOFA_SendFrames(float ch1, float ch2, float ch3);

/* ---------------- 调试接口 ---------------- */
void VOFA_Test_Loop(void); // 在 main 循环中调用的串口上位机通讯独立测试函数

#endif /* __VOFA_H */
