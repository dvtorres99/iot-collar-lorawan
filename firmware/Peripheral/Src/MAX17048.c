/*
 * MAX17048.c
 * Driver para MAX17048G+T10 — Fuel Gauge LiPo
 * Usa I2C2 en PB3/PB4
 */

#include "MAX17048.h"
#include "I2C2.h"

/* ── Dirección I2C fija del MAX17048 ── */
#define MAX17048_ADDR      0x36

/* ── Registros ── */
#define REG_VCELL          0x02
#define REG_SOC            0x04
#define REG_MODE           0x06
#define REG_VERSION        0x08
#define REG_CONFIG         0x0C
#define REG_COMMAND        0xFE

/* ────────────────────────────────────────────────────────────
   INICIALIZACIÓN — Quick Start
   ──────────────────────────────────────────────────────────── */
void MAX17048_Init(void)
{
    /* Quick-Start */
    while(I2C2->ISR & I2C_ISR_BUSY);
    I2C2->CR2 = (MAX17048_ADDR << 1) | (3 << 16) | I2C_CR2_AUTOEND;
    I2C2->CR2 |= I2C_CR2_START;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = REG_MODE;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = 0x40;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = 0x00;
    while(!(I2C2->ISR & I2C_ISR_STOPF));
    I2C2->ICR |= I2C_ICR_STOPCF;

    /* Esperar mínimo 1 segundo para que el modelo converja */
    for(volatile int i = 0; i < 3000000; i++);
}
/* ────────────────────────────────────────────────────────────
   VERIFICAR QUE EL MAX17048 RESPONDE
   ──────────────────────────────────────────────────────────── */
bool MAX17048_Check(void)
{
    return I2C2_Slave_Exist(MAX17048_ADDR);
}

/* ────────────────────────────────────────────────────────────
   VOLTAJE DE CELDA
   Resolución: 78.125 µV/LSB
   ──────────────────────────────────────────────────────────── */
float MAX17048_GetVoltage_V(void)
{
    uint8_t buf[2];
    I2C2_ReadMulti(MAX17048_ADDR, REG_VCELL, buf, 2);
    uint16_t raw = ((uint16_t)buf[0] << 8) | buf[1];

    /* Los 4 bits bajos no se usan — desplazar 4 bits a la derecha */
    raw = raw >> 4;

    /* Resolución real: 1.25 mV/LSB después del shift de 4 bits */
    return (float)raw * 0.00125f;   /* Voltios */
}

uint16_t MAX17048_GetVoltage_mV(void)
{
    uint8_t buf[2];
    I2C2_ReadMulti(MAX17048_ADDR, REG_VCELL, buf, 2);
    uint16_t raw = ((uint16_t)buf[0] << 8) | buf[1];
    /* raw * 78.125 µV → mV: raw * 625 / 8000 */
    return (uint32_t)raw * 625 / 8000;
}

/* ────────────────────────────────────────────────────────────
   ESTADO DE CARGA (SOC)
   buf[0] = parte entera %, buf[1] = fracción /256
   ──────────────────────────────────────────────────────────── */
float MAX17048_GetSOC_float(void)
{
    uint8_t buf[2];
    I2C2_ReadMulti(MAX17048_ADDR, REG_SOC, buf, 2);
    return (float)buf[0] + (float)buf[1] / 256.0f;
}

/* Retorna SOC x10 para evitar float: ej. 874 = 87.4% */
uint16_t MAX17048_GetSOC_x10(void)
{
    uint8_t buf[2];
    I2C2_ReadMulti(MAX17048_ADDR, REG_SOC, buf, 2);
    return (uint16_t)buf[0] * 10 + (buf[1] * 10 / 256);
}

uint16_t MAX17048_GetVersion(void)
{
    uint8_t buf[2];
    I2C2_ReadMulti(MAX17048_ADDR, REG_VERSION, buf, 2);
    return ((uint16_t)buf[0] << 8) | buf[1];
}

uint16_t MAX17048_GetRaw_VCELL(void)
{
    uint8_t buf[2];
    I2C2_ReadMulti(MAX17048_ADDR, REG_VCELL, buf, 2);
    return ((uint16_t)buf[0] << 8) | buf[1];
}

void MAX17048_Sleep(void)
{
    uint8_t buf[2];

    /* 1. Leer MODE y activar EnSleep (bit 13) */
    I2C2_ReadMulti(MAX17048_ADDR, REG_MODE, buf, 2);
    uint16_t mode = (((uint16_t)buf[0] << 8) | buf[1]) | (1 << 13);

    while(I2C2->ISR & I2C_ISR_BUSY);
    I2C2->CR2 = (MAX17048_ADDR << 1) | (3 << 16) | I2C_CR2_AUTOEND;
    I2C2->CR2 |= I2C_CR2_START;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = REG_MODE;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = (mode >> 8) & 0xFF;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = mode & 0xFF;
    while(!(I2C2->ISR & I2C_ISR_STOPF));
    I2C2->ICR |= I2C_ICR_STOPCF;

    /* 2. Leer CONFIG y activar SLEEP (bit 7) */
    I2C2_ReadMulti(MAX17048_ADDR, REG_CONFIG, buf, 2);
    uint16_t config = (((uint16_t)buf[0] << 8) | buf[1]) | (1 << 7);

    while(I2C2->ISR & I2C_ISR_BUSY);
    I2C2->CR2 = (MAX17048_ADDR << 1) | (3 << 16) | I2C_CR2_AUTOEND;
    I2C2->CR2 |= I2C_CR2_START;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = REG_CONFIG;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = (config >> 8) & 0xFF;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = config & 0xFF;
    while(!(I2C2->ISR & I2C_ISR_STOPF));
    I2C2->ICR |= I2C_ICR_STOPCF;
}

void MAX17048_WakeUp(void)
{
    /* Escritura directa: RCOMP=0x97 (default que ya usas), SLEEP=0 */
    while(I2C2->ISR & I2C_ISR_BUSY);
    I2C2->CR2 = (MAX17048_ADDR << 1) | (3 << 16) | I2C_CR2_AUTOEND;
    I2C2->CR2 |= I2C_CR2_START;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = REG_CONFIG;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = 0x97;
    while(!(I2C2->ISR & I2C_ISR_TXIS));
    I2C2->TXDR = 0x00;
    while(!(I2C2->ISR & I2C_ISR_STOPF));
    I2C2->ICR |= I2C_ICR_STOPCF;
}

