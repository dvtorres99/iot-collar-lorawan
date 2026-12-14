/*
 * LIS2DW12.h
 * Driver para acelerometro LIS2DW12 via I2C2 (STM32U073)
 * Usa las funciones ya existentes en I2C2.c / I2C2.h
 */

#ifndef LIS2DW12_H_
#define LIS2DW12_H_

#include <stdint.h>
#include <stdbool.h>
#include "I2C2.h"

/* ───────────── Dirección I2C ─────────────
 * SA0 = 1 -> 0x19   (la más común en breakouts)
 * SA0 = 0 -> 0x18
 * Cambia esto según tu hardware (revisa el pin SA0/SDO del módulo)
 */
#define LIS2DW12_ADDR        0x19

/* ───────────── Registros principales ───────────── */
#define LIS2DW12_WHO_AM_I    0x0F   // Debe devolver 0x44
#define LIS2DW12_CTRL1       0x20
#define LIS2DW12_CTRL2       0x21
#define LIS2DW12_CTRL3       0x22
#define LIS2DW12_CTRL6       0x25
#define LIS2DW12_STATUS      0x27
#define LIS2DW12_OUT_X_L     0x28
#define LIS2DW12_OUT_X_H     0x29
#define LIS2DW12_OUT_Y_L     0x2A
#define LIS2DW12_OUT_Y_H     0x2B
#define LIS2DW12_OUT_Z_L     0x2C
#define LIS2DW12_OUT_Z_H     0x2D

#define LIS2DW12_CTRL1_NORMAL_MODE     0x54
#define LIS2DW12_CTRL1_POWER_DOWN      0x00



#define LIS2DW12_WHOAMI_VAL  0x44

/* Sensibilidad para escala ±2g, dato de 16 bits (mg por LSB) */
#define LIS2DW12_SENS_2G_MG  0.061f


/* LIS2DW12.h - añadir */
#define LIS2DW12_CTRL4_INT1   0x23
#define LIS2DW12_CTRL7        0x3F
#define LIS2DW12_FIFO_CTRL    0x2E
#define LIS2DW12_FIFO_SAMPLES 0x2F
#define LIS2DW12_CTRL1_LP25_M2   0x31

#define FIFO_WATERMARK  31      /* 256 / 16 = 16 despertares por ventana */


/* ───────────── Estructura de datos ───────────── */
typedef struct
{
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;

    float   x_mg;   // aceleración en mili-g
    float   y_mg;
    float   z_mg;

    float   x_g;    // aceleración en g
    float   y_g;
    float   z_g;
} LIS2DW12_Data_t;

/* ───────────── Funciones públicas ───────────── */

/* Inicializa el sensor (ODR 200Hz, High-Performance, ±2g)
 * Retorna true si WHO_AM_I coincide y la config fue exitosa
 */
bool LIS2DW12_Init(void);

/* Verifica si el sensor responde y su WHO_AM_I es correcto */
bool LIS2DW12_Check(void);

/* Lee los 6 bytes de aceleración y llena la estructura con
 * valores crudos, mg y g
 */
void LIS2DW12_ReadAccel(LIS2DW12_Data_t *data);

void LIS2DW12_SetPowerDown(void);


void LIS2DW12_SetNormalMode(void);
bool LIS2DW12_InitLowPower(void);

bool LIS2DW12_Init2(void);

uint8_t LIS2DW12_FifoLevel(void);
void LIS2DW12_ReadFifo(uint8_t *buf, uint8_t n);


#endif /* LIS2DW12_H_ */
