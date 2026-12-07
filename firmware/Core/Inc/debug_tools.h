#ifndef __DEBUG_TOOLS_H
#define __DEBUG_TOOLS_H

#include "stm32f4xx_hal.h"

void DebugTools_Enter(void);
void DebugTools_Process(void);
uint8_t DebugTools_IsActive(void);

#endif /* __DEBUG_TOOLS_H */
