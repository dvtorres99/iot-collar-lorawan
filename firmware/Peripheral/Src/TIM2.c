/*
 * TIM2.c - Timer para muestreo periódico a sample rate exacto
 */
#include "TIM2.h"

#define HSI_CLOCK_HZ  16000000UL  // 16 MHz HSI

void TIM2_Init_SampleRate(uint32_t sample_rate_hz)
{
    /* 1. Habilitar clock TIM2 */
    RCC->APBENR1 |= RCC_APBENR1_TIM2EN;

    /* 2. Resetear configuración del timer */
    TIM2->CR1 = 0;
    TIM2->CR2 = 0;

    /* 3. Calcular PSC y ARR de forma óptima
     *
     * Estrategia:
     * - Para sample rates BAJOS (<1 kHz): usar PSC grande
     * - Para sample rates ALTOS (>1 kHz): usar PSC pequeño
     *
     * Esto maximiza la precisión del timer
     */

    uint32_t psc, arr;
    uint32_t total_ticks = HSI_CLOCK_HZ / sample_rate_hz;

    if (sample_rate_hz <= 250) {
        /* Sample rates muy bajos: PSC = 255 */
        psc = 255;
        arr = (total_ticks / 256) - 1;
    }
    else if (sample_rate_hz <= 2000) {
        /* Sample rates bajos (250 Hz - 2 kHz): PSC = 15 */
        psc = 15;
        arr = (total_ticks / 16) - 1;
    }
    else if (sample_rate_hz <= 20000) {
        /* Sample rates medios (2 kHz - 20 kHz): PSC = 1 */
        psc = 1;
        arr = (total_ticks / 2) - 1;
    }
    else {
        /* Sample rates altos (>20 kHz): sin prescaler */
        psc = 0;
        arr = total_ticks - 1;
    }

    TIM2->PSC = psc;
    TIM2->ARR = arr;

    /* 4. Resetear contador */
    TIM2->CNT = 0;

    /* 5. Generar evento de update para cargar PSC y ARR */
    TIM2->EGR |= TIM_EGR_UG;

    /* 6. Limpiar flag UIF */
    TIM2->SR &= ~TIM_SR_UIF;

    /* 7. Habilitar interrupción de update */
    TIM2->DIER |= TIM_DIER_UIE;

    /* 8. Habilitar interrupción TIM2 en NVIC */
    NVIC_EnableIRQ(TIM2_IRQn);
    NVIC_SetPriority(TIM2_IRQn, 1);
}

void TIM2_Start(void)
{
    TIM2->CNT = 0;
    TIM2->SR &= ~TIM_SR_UIF;
    TIM2->CR1 |= TIM_CR1_CEN;
}

void TIM2_Stop(void)
{
    TIM2->CR1 &= ~TIM_CR1_CEN;
}
