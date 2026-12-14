/*
 * TIM2.h - Timer para trigger periódico del ADC
 */
#ifndef TIM2_H
#define TIM2_H

#include "stm32u073xx.h"
#include <stdint.h>

void TIM2_Init_SampleRate(uint32_t sample_rate_hz);
void TIM2_Start(void);
void TIM2_Stop(void);

#endif
