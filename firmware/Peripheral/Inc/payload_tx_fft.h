#ifndef PAYLOAD_TX_FFT_H
#define PAYLOAD_TX_FFT_H

#include <stdint.h>
#include "arm_math.h"

/* ============================================================================
 *  ENVÍO DEL ESPECTRO FFT COMPLETO (3 EJES) POR LORAWAN
 *
 *  fs = 60 Hz   Nfft = 1024   ->  512 bins   df = 0.05859375 Hz
 *
 *  MÓDULO AUTOCONTENIDO: todas las macros llevan prefijo FFTX_ para no
 *  chocar con las de payload_tx.h (BINS_PER_FRAGMENT, FFT_FRAG_TOTAL, etc).
 *  Puedes incluir los dos headers en el mismo .c sin ningún warning.
 * ==========================================================================*/

/* ------------------------------ DIMENSIONES ---------------------------- */
#define FFTX_NFFT             1024
#define FFTX_NBINS            (FFTX_NFFT / 2)              /* 512 bins */

/* Primer bin transmitido: 1 = se salta el DC */
#define FFTX_BIN_FIRST        1
#define FFTX_BINS_TX          (FFTX_NBINS - FFTX_BIN_FIRST)   /* 511 */

/* ------------------------------ MODO DE ENVÍO --------------------------- */
#define FFTX_MODE_RAW16       0   /* 2 bytes/bin, q15 big-endian */
#define FFTX_MODE_SCALED8     1   /* 1 byte/bin escalado contra vmax del eje */

/* SCALED8 recomendado: misma gráfica con menos de la mitad de uplinks. */
#ifndef FFTX_MODE
#define FFTX_MODE             FFTX_MODE_SCALED8
#endif

/* ------------------------ TAMAÑO DEL PAYLOAD ---------------------------- */
/* 180 es conservador: 180*2 = 360 caracteres hex en la línea AT.
 * Si tu buffer de comandos del RAK aguanta, súbelo a 222 (DR3 admite 242). */
#ifndef FFTX_PAYLOAD_MAXLEN
#define FFTX_PAYLOAD_MAXLEN   180
#endif

#define FFTX_HDR_LEN          9

#if (FFTX_MODE == FFTX_MODE_RAW16)
  #define FFTX_BYTES_PER_BIN  2
  #define FFTX_PKT_TYPE       0x01      /* espectro q15 crudo    */
#else
  #define FFTX_BYTES_PER_BIN  1
  #define FFTX_PKT_TYPE       0x03      /* espectro escalado 8 b */
#endif

#define FFTX_BINS_PER_FRAG    ((FFTX_PAYLOAD_MAXLEN - FFTX_HDR_LEN) / FFTX_BYTES_PER_BIN)
#define FFTX_FRAG_TOTAL       ((FFTX_BINS_TX + FFTX_BINS_PER_FRAG - 1) / FFTX_BINS_PER_FRAG)

/* ------------------------------- IDs ------------------------------------ */
#define FFTX_AXIS_X           0x00
#define FFTX_AXIS_Y           0x01
#define FFTX_AXIS_Z           0x02

#define FFTX_FPORT            1         /* "AT+SEND=1:" como ya lo tenías */

/* Espera extra entre fragmentos (ms), para que RX1/RX2 (5 s / 6 s) cierren */
#define FFTX_GAP_MS          5000

/* Reintento si el módulo no responde OK (1 = activado) */
#define FFTX_RETRY            1

/* ============================================================================
 *  CABECERA DE CADA FRAGMENTO (9 bytes)
 *
 *    [0]     pkt_type    0x01 = RAW16 | 0x03 = SCALED8
 *    [1]     axis_id     0=X 1=Y 2=Z
 *    [2]     frag_index  0 .. frag_total-1
 *    [3]     frag_total
 *    [4]     seq         id de captura (0..255)
 *    [5..6]  bin_offset  uint16 BE, primer bin absoluto de este fragmento
 *    [7..8]  vmax        uint16 BE, máximo q15 del eje
 *
 *  DATOS:
 *    RAW16   -> bins q15 big-endian (HIGH, LOW)
 *    SCALED8 -> bins uint8;  mag_real = byte * vmax / 255
 * ==========================================================================*/

void Send_FFT_Spectrum_Axis(uint8_t axis_id, const q15_t *fft_mag);
void Send_FFT_Spectrum_All(const q15_t *mag_x,
                           const q15_t *mag_y,
                           const q15_t *mag_z);

/* Configura el módulo para uplinks grandes. Llamar UNA VEZ tras el JOIN. */
void rak_config_bulk_tx(void);

#endif /* PAYLOAD_TX_FFT_H */
