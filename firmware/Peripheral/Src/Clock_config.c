/*
 * Clock_config.c
 *
 *  Created on: 23 abr. 2026
 *      Author: Domingo Torres
 */

#include "Clock_config.h"
#include "stm32u0xx.h"

void SystemClock_Config_Internal(void) {
    // 1. Activar HSI16 (Oscilador interno de 16 MHz)
    RCC->CR |= RCC_CR_HSION;
    while(!(RCC->CR & RCC_CR_HSIRDY));

    // 2. Configurar la latencia de la Memoria Flash
    // Para 16 MHz, se recomienda LATENCY_0 (0 wait states) o LATENCY_1
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_0;

    // 3. Configurar Prescalers de los Buses
    // En STM32U0 se usa RCC_CFGR_PPRE (sin el '1')
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE);

    // 4. Seleccionar HSI16 como fuente del reloj del sistema (SW)
    // Usamos la constante RCC_CFGR_SW_0 que equivale a HSI en esta familia
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_0;

    // 5. Esperar a que el sistema confirme el cambio (SWS)
    // El bit 0 de SWS indica que HSI es la fuente (01)
    while((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_0);
}
