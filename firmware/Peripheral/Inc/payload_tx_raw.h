/* ============================================================================
 * payload_tx_raw.h
 *
 * Envio del buffer temporal crudo (accel_raw_x / _y / _z) por LoRaWAN.
 *
 * Captura completa: RAWX_NSAMPLES muestras x 3 ejes.
 *
 * Uplinks por captura completa con 1024 muestras y payload de 222 B:
 *
 *   RAWX_MODE_RAW16   -> 103 muestras/frag -> 10 frag/eje -> 30 uplinks
 *   RAWX_MODE_SCALED8 -> 207 muestras/frag ->  5 frag/eje -> 15 uplinks
 *   RAWX_MODE_NIBBLE4 -> 414 muestras/frag ->  3 frag/eje ->  9 uplinks
 *
 * Error de reconstruccion medido sobre datos reales del LIS2DW12:
 *   RAW16   -> 0.0 %   (sin perdida, el valor tal cual del sensor)
 *   SCALED8 -> 0.6 %
 *   NIBBLE4 -> 11.2 %  (solo 16 niveles por eje)
 * ==========================================================================*/

#ifndef PAYLOAD_TX_RAW_H
#define PAYLOAD_TX_RAW_H

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Formato de los datos
 * -------------------------------------------------------------------------*/
#define RAWX_MODE_RAW16     0   /* int16 tal cual sale del LIS2DW12 (BE) */
#define RAWX_MODE_SCALED8   1   /* int8:  (x - dc) escalado a +-127      */
#define RAWX_MODE_NIBBLE4   2   /* int4:  (x - dc) escalado a +-7        */

#ifndef RAWX_MODE
#define RAWX_MODE           RAWX_MODE_RAW16
#endif

/* ---------------------------------------------------------------------------
 * Parametros de la captura. Deben coincidir con main.c (WIN / SAMPLE_RATE)
 * -------------------------------------------------------------------------*/
#define RAWX_NSAMPLES       1024    /* = WIN = FFT_SIZE   */
#define RAWX_FS_HZ          25      /* = SAMPLE_RATE (Hz) */

/* ---------------------------------------------------------------------------
 * Transporte
 *
 * US915/AU915 DR3 (SF7BW125) y DR4 (SF8BW500) admiten hasta 242 B de payload.
 * 222 deja margen. Si el RAK3172 devuelve ERROR con comandos largos
 * (222 B = 444 caracteres hex en la linea AT+SEND), bajar a 180.
 * -------------------------------------------------------------------------*/
#define RAWX_FPORT          1       /* puerto distinto al de la FFT */
#define RAWX_PKT_TYPE       0x05    /* time-domain raw              */

#define RAWX_PAYLOAD_MAXLEN 180
#define RAWX_HDR_LEN        15

/* Capacidad util de datos por fragmento */
#define RAWX_DATA_BYTES     (RAWX_PAYLOAD_MAXLEN - RAWX_HDR_LEN)

/* Muestras por fragmento: DERIVADO de la capacidad real.
   Si cambias RAWX_PAYLOAD_MAXLEN, esto se recalcula solo. */
#if   (RAWX_MODE == RAWX_MODE_RAW16)
  #define RAWX_SAMPLES_PER_FRAG   (RAWX_DATA_BYTES / 2U)
  #define RAWX_FRAG_BYTES(n)      ((n) * 2U)
#elif (RAWX_MODE == RAWX_MODE_SCALED8)
  #define RAWX_SAMPLES_PER_FRAG   (RAWX_DATA_BYTES)
  #define RAWX_FRAG_BYTES(n)      (n)
#else
  #define RAWX_SAMPLES_PER_FRAG   (RAWX_DATA_BYTES * 2U)
  #define RAWX_FRAG_BYTES(n)      (((n) + 1U) / 2U)
#endif

#define RAWX_FRAG_TOTAL \
    ((RAWX_NSAMPLES + RAWX_SAMPLES_PER_FRAG - 1) / RAWX_SAMPLES_PER_FRAG)

#define RAWX_UPLINKS_TOTAL  (RAWX_FRAG_TOTAL * 3U)

/* El fragmento debe caber en el payload */
#if (RAWX_HDR_LEN + RAWX_FRAG_BYTES(RAWX_SAMPLES_PER_FRAG)) > RAWX_PAYLOAD_MAXLEN
  #error "RAWX: el fragmento no cabe en RAWX_PAYLOAD_MAXLEN"
#endif

/* frag y frag_total viajan en un byte */
#if (RAWX_FRAG_TOTAL > 255)
  #error "RAWX: RAWX_FRAG_TOTAL no cabe en un byte"
#endif

#define RAWX_AXIS_X         0
#define RAWX_AXIS_Y         1
#define RAWX_AXIS_Z         2

/* Pausa entre uplinks. A DR4 (SF8BW500) el airtime de 221 B es ~110 ms;
   700 ms deja margen amplio. Si se pierden fragmentos, subir en pasos de
   200 ms hasta que lleguen todos. */
#define RAWX_GAP_MS         1000

/* 1 = un reintento si el modulo no responde OK.
   Ponlo en 0 mientras calibras el GAP: los reintentos anaden un GAP
   completo mas otra transmision y falsean la medida de tiempo. */
#define RAWX_RETRY          1

/* ---------------------------------------------------------------------------
 * CABECERA DE 15 BYTES
 *
 *   [0]      tipo de paquete           = RAWX_PKT_TYPE (0x05)
 *   [1]      eje                       0=X, 1=Y, 2=Z
 *   [2]      indice de fragmento       0 .. frag_total-1
 *   [3]      total de fragmentos
 *   [4]      numero de captura (seq)
 *   [5..6]   offset de muestra         uint16 big-endian
 *   [7..8]   muestras en el fragmento  uint16 big-endian
 *   [9]      frecuencia de muestreo    Hz
 *   [10]     formato                   0=RAW16, 1=SCALED8, 2=NIBBLE4
 *   [11..12] escala = max|x-dc|        uint16 big-endian
 *   [13..14] dc (media del eje)        int16 big-endian, complemento a 2
 *
 * En RAW16 los campos escala y dc son solo informativos: los datos van
 * sin escalar y se decodifican sin usarlos.
 *
 * Reconstruccion en el servidor:
 *   RAW16   : x[i] = int16_be(d[2i], d[2i+1])
 *   SCALED8 : x[i] = dc + (int8(d[i]) * escala) / 127
 *   NIBBLE4 : nibble alto de d[k] -> muestra 2k, nibble bajo -> muestra 2k+1
 *             n = nibble; if (n > 7) n -= 16;
 *             x[i] = dc + (n * escala) / 7
 * -------------------------------------------------------------------------*/

void Send_Raw_Axis(uint8_t axis_id, const volatile int16_t *samples);

void Send_Raw_All(const volatile int16_t *x,
                  const volatile int16_t *y,
                  const volatile int16_t *z);

void Raw_Seq_Set(uint8_t seq);
uint8_t Raw_Seq_Get(void);

/* Estadisticas de la ultima captura enviada (para depuracion) */
uint32_t Raw_LastTxMs(void);      /* duracion total del ultimo Send_Raw_All */
uint16_t Raw_LastFails(void);     /* fragmentos sin OK en el ultimo envio   */

#endif /* PAYLOAD_TX_RAW_H */
