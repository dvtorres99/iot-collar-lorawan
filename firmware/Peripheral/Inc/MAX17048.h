/*
 * MAX17048.h
 */
#ifndef MAX17048_H
#define MAX17048_H

#include <stdint.h>
#include <stdbool.h>

void     MAX17048_Init(void);
bool     MAX17048_Check(void);
float    MAX17048_GetVoltage_V(void);
uint16_t MAX17048_GetVoltage_mV(void);
float    MAX17048_GetSOC_float(void);
uint16_t MAX17048_GetSOC_x10(void);
uint16_t MAX17048_GetVersion(void);
uint16_t MAX17048_GetRaw_VCELL(void);
void MAX17048_Sleep(void);
void MAX17048_WakeUp(void);


#endif
