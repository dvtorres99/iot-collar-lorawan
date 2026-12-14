/*
 * I2C2.c
 * I2C2 en PB3 (SCL) y PB4 (SDA) — AF3 — STM32U073
 */

#include "I2C2.h"

/* ────────────────────────────────────────────────────────────
   CONFIGURACIÓN DE PINES
   ──────────────────────────────────────────────────────────── */
static void Config_pines_PB3_PB4(void)
{
    /* 1. Habilitar reloj GPIOB */
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN;

    /* 2. Modo función alterna (10) para PB3 y PB4 */
    GPIOB->MODER &= ~(GPIO_MODER_MODE3 | GPIO_MODER_MODE4);
    GPIOB->MODER |=  (GPIO_MODER_MODE3_1 | GPIO_MODER_MODE4_1);

    /* 3. AF3 = I2C2 en PB3 (SCL) y PB4 (SDA) */
    GPIOB->AFR[0] &= ~(GPIO_AFRL_AFSEL3 | GPIO_AFRL_AFSEL4);
    GPIOB->AFR[0] |=  (3U << GPIO_AFRL_AFSEL3_Pos) |
                      (3U << GPIO_AFRL_AFSEL4_Pos);

    /* 4. Open-drain obligatorio para I2C */
    GPIOB->OTYPER |=  (GPIO_OTYPER_OT3 | GPIO_OTYPER_OT4);

    /* 5. Pull-up interno */
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPD3 | GPIO_PUPDR_PUPD4);
    GPIOB->PUPDR |=  (GPIO_PUPDR_PUPD3_0 | GPIO_PUPDR_PUPD4_0);

    /* 6. Alta velocidad */
    GPIOB->OSPEEDR |= (GPIO_OSPEEDR_OSPEED3 | GPIO_OSPEEDR_OSPEED4);
}

/* ────────────────────────────────────────────────────────────
   INICIALIZACIÓN I2C2
   ──────────────────────────────────────────────────────────── */
void I2C2_Init(void)
{
    Config_pines_PB3_PB4();

    /* 1. Habilitar reloj I2C2 */
    RCC->APBENR1 |= RCC_APBENR1_I2C2EN;

    /* 2. Reset del periférico */
    RCC->APBRSTR1 |=  RCC_APBRSTR1_I2C2RST;
    RCC->APBRSTR1 &= ~RCC_APBRSTR1_I2C2RST;

    /* 3. Deshabilitar antes de configurar */
    I2C2->CR1 &= ~I2C_CR1_PE;

    /* 4. Timing 100 kHz */
    I2C2->TIMINGR = 0x00303D5B;

    /* 5. Habilitar */
    I2C2->CR1 |= I2C_CR1_PE;
}

/* ────────────────────────────────────────────────────────────
   VERIFICAR SI UN ESCLAVO EXISTE
   ──────────────────────────────────────────────────────────── */
bool I2C2_Slave_Exist(uint8_t address)
{
    while(I2C2->ISR & I2C_ISR_BUSY);

    I2C2->ICR |= I2C_ICR_STOPCF | I2C_ICR_NACKCF;

    I2C2->CR2 = (address << 1) |
                (0 << 16)      |
                I2C_CR2_AUTOEND;

    I2C2->CR2 |= I2C_CR2_START;

    while(!(I2C2->ISR & (I2C_ISR_STOPF | I2C_ISR_NACKF)));

    if(I2C2->ISR & I2C_ISR_NACKF)
    {
        I2C2->ICR |= I2C_ICR_NACKCF;
        I2C2->ICR |= I2C_ICR_STOPCF;
        return false;
    }

    I2C2->ICR |= I2C_ICR_STOPCF;
    return true;
}

/* ────────────────────────────────────────────────────────────
   ESCRIBIR UN BYTE EN UN REGISTRO
   ──────────────────────────────────────────────────────────── */
void I2C2_WriteByte(uint8_t devAddr, uint8_t reg, uint8_t data)
{
    while(I2C2->ISR & I2C_ISR_BUSY);

    I2C2->CR2 = (devAddr << 1) |
                (2 << 16)      |
                I2C_CR2_AUTOEND;

    I2C2->CR2 |= I2C_CR2_START;

    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = reg;

    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = data;

    while(!(I2C2->ISR & I2C_ISR_STOPF));
    I2C2->ICR |= I2C_ICR_STOPCF;
}

/* ────────────────────────────────────────────────────────────
   LEER MÚLTIPLES BYTES DESDE UN REGISTRO
   ──────────────────────────────────────────────────────────── */
void I2C2_ReadMulti(uint8_t devAddr, uint8_t reg,
                    uint8_t *buffer, uint8_t size)
{
    uint8_t i;

    while(I2C2->ISR & I2C_ISR_BUSY);

    /* Fase 1: enviar dirección del registro */
    I2C2->CR2 = (devAddr << 1) | (1 << 16);
    I2C2->CR2 |= I2C_CR2_START;

    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = reg;

    while(!(I2C2->ISR & I2C_ISR_TC));

    /* Fase 2: leer bytes con repeated start */
    I2C2->CR2 = (devAddr << 1) |
                 I2C_CR2_RD_WRN |
                (size << 16)    |
                 I2C_CR2_AUTOEND;

    I2C2->CR2 |= I2C_CR2_START;

    for(i = 0; i < size; i++)
    {
        while(!(I2C2->ISR & I2C_ISR_RXNE));
        buffer[i] = I2C2->RXDR;
    }

    while(!(I2C2->ISR & I2C_ISR_STOPF));
    I2C2->ICR |= I2C_ICR_STOPCF;
}
