/*
 * I2C2.h
 */
#ifndef I2C2_H
#define I2C2_H

#include "stm32u073xx.h"
#include <stdint.h>
#include <stdbool.h>

void     I2C2_Init(void);
bool     I2C2_Slave_Exist(uint8_t address);
void     I2C2_WriteByte(uint8_t devAddr, uint8_t reg, uint8_t data);
void     I2C2_ReadMulti(uint8_t devAddr, uint8_t reg, uint8_t *buffer, uint8_t size);

#endif
