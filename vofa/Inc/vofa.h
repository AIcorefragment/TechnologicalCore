#ifndef VOFA_H
#define VOFA_H

#include "stm32h7xx_hal.h"
#include "stdint.h"
#include "stdlib.h"

typedef void(*Vofa_Callback_t)(const char *key, float value);

void Vofa_Init(Vofa_Callback_t callback);

void Vofa_InputByte(uint8_t byte);

#endif