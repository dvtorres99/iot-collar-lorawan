/*
 * LIS2DW12.c
 * Driver para acelerometro LIS2DW12 via I2C2 (STM32U073)
 */

#include "LIS2DW12.h"
static volatile uint32_t ovr_count = 0;
/* ────────────────────────────────────────────────────────────
   LEER UN SOLO REGISTRO (helper local, usando ReadMulti con size=1)
   ──────────────────────────────────────────────────────────── */
static uint8_t LIS2DW12_ReadReg(uint8_t reg)
{
    uint8_t value = 0;
    I2C2_ReadMulti(LIS2DW12_ADDR, reg, &value, 1);
    return value;
}

/* ────────────────────────────────────────────────────────────
   VERIFICAR IDENTIDAD DEL SENSOR (WHO_AM_I)
   ──────────────────────────────────────────────────────────── */
bool LIS2DW12_Check(void)
{
    if (!I2C2_Slave_Exist(LIS2DW12_ADDR))
        return false;

    uint8_t whoami = LIS2DW12_ReadReg(LIS2DW12_WHO_AM_I);

    return (whoami == LIS2DW12_WHOAMI_VAL);
}

/* ────────────────────────────────────────────────────────────
   INICIALIZACIÓN
   ──────────────────────────────────────────────────────────── */
bool LIS2DW12_Init(void)
{
    if (!LIS2DW12_Check())
        return false;

    /* CTRL1 (0x20): ODR = 25 Hz (0011), MODE = High-Performance (01) -> 0x34 */
        I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL1, 0x34);

        /* CTRL2 (0x21): BDU = 1 (bit 3), IF_ADD_INC = 1 (bit 2) -> 0x0C */
        I2C2_WriteByte(LIS2DW12_ADDR, 0x21, 0x0C);

        /* CTRL3 (0x22): activo alto, push-pull, sin latch -> 0x00
           (sin efecto mientras no se use INT1/INT2) */
        I2C2_WriteByte(LIS2DW12_ADDR, 0x22, 0x00);

        /* CTRL6 (0x25): BW_FILT = 00 (ODR/2 = 12.5 Hz), FS = +-2g,
           FDS = 0, LOW_NOISE = 1 -> 0x04 */
        I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL6, 0x04);

    return true;
}

/* ────────────────────────────────────────────────────────────
   LEER ACELERACIÓN X, Y, Z
   ──────────────────────────────────────────────────────────── */
void LIS2DW12_ReadAccel(LIS2DW12_Data_t *data)
{
    uint8_t raw[6];

    /* Lectura en bloque desde OUT_X_L (0x28) hasta OUT_Z_H (0x2D) */
    I2C2_ReadMulti(LIS2DW12_ADDR, LIS2DW12_OUT_X_L, raw, 6);

    /* Combinar bytes: little-endian, 16 bits con signo */
    data->raw_x = (int16_t)((raw[1] << 8) | raw[0]);
    data->raw_y = (int16_t)((raw[3] << 8) | raw[2]);
    data->raw_z = (int16_t)((raw[5] << 8) | raw[4]);

    /* Convertir a mili-g y a g (escala configurada: ±2g) */
    data->x_mg = data->raw_x * LIS2DW12_SENS_2G_MG;
    data->y_mg = data->raw_y * LIS2DW12_SENS_2G_MG;
    data->z_mg = data->raw_z * LIS2DW12_SENS_2G_MG;

    data->x_g = data->x_mg / 1000.0f;
    data->y_g = data->y_mg / 1000.0f;
    data->z_g = data->z_mg / 1000.0f;
}

/* ────────────────────────────────────────────────────────────
   ENTRAR EN POWER-DOWN (consumo mínimo absoluto, sin muestreo)
   ──────────────────────────────────────────────────────────── */
void LIS2DW12_SetPowerDown(void)
{
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL1, LIS2DW12_CTRL1_POWER_DOWN);
}

/* ────────────────────────────────────────────────────────────
   REGRESAR A MODO NORMAL (High-Performance)
   ──────────────────────────────────────────────────────────── */
void LIS2DW12_SetNormalMode(void)
{
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL1, LIS2DW12_CTRL1_NORMAL_MODE);
}


bool LIS2DW12_Init2(void)
{
    if (!LIS2DW12_Check())
        return false;


    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL1, 0x34);   /* ODR=25Hz, HP */
    /* CTRL2 (0x21): BDU=1, IF_ADD_INC=1 -> 0x0C  (sin cambios) */
    I2C2_WriteByte(LIS2DW12_ADDR, 0x21, 0x0C);

    /* CTRL3 (0x22): push-pull, activo alto, sin latch -> 0x00 */
    I2C2_WriteByte(LIS2DW12_ADDR, 0x22, 0x00);

    /* CTRL4_INT1_PAD_CTRL (0x23): INT1_FTH (bit 1) -> interrupcion por watermark */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL4_INT1, 0x02);


    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL6, 0x44);   /* LOW_NOISE=1, BW=ODR/4 */
    /* FIFO_CTRL (0x2E): modo Continuous (110) + threshold */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_FIFO_CTRL,
                   (0x06 << 5) | FIFO_WATERMARK);

    /* CTRL7 (0x3F): INTERRUPTS_ENABLE (bit 5) */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL7, 0x20);

    return true;
}

bool LIS2DW12_InitLowPower(void)
{
    if (!LIS2DW12_Check())
        return false;

    /* Parar el sensor antes de reconfigurar */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL1, LIS2DW12_CTRL1_POWER_DOWN);

    /* CTRL2 (0x21): BDU=1, IF_ADD_INC=1 -> 0x0C */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL2, 0x0C);

    /* CTRL3 (0x22): push-pull, activo alto, sin latch -> 0x00 */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL3, 0x00);

    /* CTRL4_INT1_PAD_CTRL (0x23): INT1_FTH -> interrupcion por watermark */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL4_INT1, 0x02);

    /* CTRL6 (0x25): BW_FILT=01 (ODR/4 = 6.25 Hz), FS=+-2g,
     *               FDS=0 (paso bajo), LOW_NOISE=1  -> 0x44
     *               (identico al que ya tenias) */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL6, 0x44);

    /* FIFO_CTRL (0x2E): modo Continuous (110) + watermark */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_FIFO_CTRL,
                   (0x06 << 5) | FIFO_WATERMARK);

    /* CTRL7 (0x3F): INTERRUPTS_ENABLE */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL7, 0x20);

    /* CTRL1 EL ULTIMO: el sensor arranca en cuanto recibe el ODR */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_CTRL1, LIS2DW12_CTRL1_LP25_M2);

    return true;
}


uint8_t LIS2DW12_FifoLevel(void)
{

	uint8_t v = 0;
    I2C2_ReadMulti(LIS2DW12_ADDR, LIS2DW12_FIFO_SAMPLES, &v, 1);
    if (v & 0x40) ovr_count++;
    return (v & 0x3F);        /* DIFF[5:0] = muestras disponibles */
}

/* Vacia n muestras del FIFO. buf debe tener n*6 bytes. */
void LIS2DW12_ReadFifo(uint8_t *buf, uint8_t n)
{
    for (uint8_t i = 0; i < n; i++)
        I2C2_ReadMulti(LIS2DW12_ADDR, LIS2DW12_OUT_X_L, &buf[i*6], 6);
}
