
#include "stm32u0xx.h"
#include "ULTRALOWMODE.h"


volatile uint32_t g_seg  = 0;
volatile uint8_t  g_tick = 0;

/* -------- RTC + WAKEUP (LSI) -------- */
void RTC_Config_Wakeup_LSI(uint32_t tiempo)
{
    RCC->APBENR1 |= RCC_APBENR1_PWREN;
    PWR->CR1 |= PWR_CR1_DBP;
    while (!(PWR->CR1 & PWR_CR1_DBP));

    // Forzar reinicio del dominio de backup si el RTC está bloqueado
    RCC->BDCR |= RCC_BDCR_BDRST;
    RCC->BDCR &= ~RCC_BDCR_BDRST;

    RCC->CSR |= RCC_CSR_LSION;
    while (!(RCC->CSR & RCC_CSR_LSIRDY));

    RCC->BDCR |= RCC_BDCR_RTCSEL_1; // LSI
    RCC->BDCR |= RCC_BDCR_RTCEN;

    RTC->WPR = 0xCA;
    RTC->WPR = 0x53;

    RTC->CR &= ~RTC_CR_WUTE;
    while (!(RTC->ICSR & RTC_ICSR_WUTWF));

    // WUCKSEL = 10x: ck_spre (1Hz) si PRER está a 32kHz
    // Con LSI (~32kHz), ajustamos PRER para tener 1Hz exacto
    RTC->PRER = (127 << 16) | 249;

    // 4: ck_spre (1Hz) seleccionado como base para el WUT
    RTC->CR &= ~RTC_CR_WUCKSEL;
    RTC->CR |= (4U << RTC_CR_WUCKSEL_Pos);

    // 9 = 10 segundos (n+1)
    RTC->WUTR = tiempo;

    RTC->CR |= RTC_CR_WUTIE;
    RTC->CR |= RTC_CR_WUTE;
    RTC->WPR = 0xFF;

    // EXTI Line 20 (RTC Wakeup)
    EXTI->IMR1 |= (1U << 20);
    EXTI->RTSR1 |= (1U << 20);

    NVIC_SetPriority(RTC_TAMP_IRQn, 0);
    NVIC_EnableIRQ(RTC_TAMP_IRQn);
}

/* -------- STOP2 -------- */
void Enter_STOP2(void)
{


	uint32_t systick_ctrl = SysTick->CTRL;
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;

    /* 2. Limpiar flags de Wakeup del PWR (ajustado a 5 flags) */
    PWR->SCR |= (PWR_SCR_CWUF1 | PWR_SCR_CWUF2 | PWR_SCR_CWUF3 |
                 PWR_SCR_CWUF4 | PWR_SCR_CWUF5);

    /* 3. Limpiar flags del RTC */
    RTC->WPR = 0xCA;
    RTC->WPR = 0x53;
    RTC->SCR |= RTC_SCR_CWUTF;
    RTC->WPR = 0xFF;

    /* 4. Limpiar EXTI Pendiente (Línea 20 = RTC Wakeup) */
    EXTI->RPR1 = (1U << 20);

    /* 5. Limpiar cualquier interrupción pendiente en el NVIC */
    NVIC_ClearPendingIRQ(RTC_TAMP_IRQn);

    /* 6. Configurar modo STOP2 */
    PWR->CR1 &= ~PWR_CR1_LPMS;
    PWR->CR1 |= (2U << PWR_CR1_LPMS_Pos); // 010 = STOP2

    /* 7. Habilitar Deep Sleep en el núcleo */
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

    /* 8. Entrar en bajo consumo */
    __WFI();

    /* --- EL MICRO SE DESPIERTA AQUÍ --- */

    /* 9. Restaurar configuración */
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    SysTick->CTRL = systick_ctrl; // Restaurar SysTick
}

void RTC_TAMP_IRQHandler(void)
{
    EXTI->RPR1 = (1U << 20);        /* '=' , NO '|=' */

    RTC->WPR = 0xCA;
    RTC->WPR = 0x53;
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->WPR = 0xFF;

    g_seg++;                        /* <-- nuevo */
    g_tick = 1;                     /* <-- nuevo */
}
