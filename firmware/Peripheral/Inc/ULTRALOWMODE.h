/*
 * ULTRALOWMODE.h
 *
 *  Created on: 23 abr. 2026
 *      Author: Domingo Torres
 */

#ifndef INC_ULTRALOWMODE_H_
#define INC_ULTRALOWMODE_H_
#include <stdint.h>
extern volatile uint32_t g_seg;    /* segundos reales desde el arranque */
extern volatile uint8_t  g_tick;   /* bandera: toca vaciar el FIFO      */
void RTC_Config_Wakeup_LSI(uint32_t tiempo);
void Enter_STOP2(void);

#endif /* INC_ULTRALOWMODE_H_ */
