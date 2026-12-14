/*
 * SPI2.h
 *
 *  Created on: 11 may. 2026
 *      Author: Domingo Torres
 */

#ifndef INC_SPI1_H_
#define INC_SPI1_H_

#include "main.h"



void SPI1_Int (void);

uint8_t SPI1_Transfer(uint8_t data);
void ADS1220_Init(void);
int32_t ADS1220_ReadRaw(void);
float ADS1220_ReadVoltage(void);

#endif /* INC_SPI1_H_ */
