#ifndef PAYLOAD_TX_H
#define PAYLOAD_TX_H

#include <stdint.h>
#include "arm_math.h"   /* q15_t */
#include "MAXM10S.h"    /* gps_data_t */

/* ====================== CONFIG FRAGMENTACIÓN FFT ====================== */



#define FFT_HALF_SIZE       512U   /* FFT_SIZE / 2 */
#define BINS_PER_FRAGMENT   115U   /* bins de magnitud por paquete */
#define FFT_FRAG_TOTAL      ((FFT_HALF_SIZE + BINS_PER_FRAGMENT - 1U) / BINS_PER_FRAGMENT) /* = 5 */

#define PKT_TYPE_FFT        0x01U


/* Header (3 bytes) + hasta 115 bins * 2 bytes = 233 bytes máx */
#define FFT_PAYLOAD_MAXLEN  (3U + (BINS_PER_FRAGMENT * 2U))
#define PKT_TYPE_FFT_PEAKS   0x03
#define MAX_PEAKS            5

typedef struct {
  uint16_t bin;   // freq_Hz = bin * SAMPLE_RATE / FFT_SIZE
  uint16_t mag;   // magnitud q15
      } fft_peak_t;

uint8_t Find_FFT_Peaks(const q15_t *mag, fft_peak_t *peaks,uint8_t max_peaks);
void Send_FFT_Peaks(uint8_t axis_id, const fft_peak_t *peaks,uint8_t n);








/* ====================== API PÚBLICA ====================== */

/* Envía el espectro de magnitud FFT del eje X fragmentado en
 * FFT_FRAG_TOTAL paquetes AT+SEND.
 * fft_mag: arreglo de tamaño FFT_HALF_SIZE (ej. fft_magnitude_x) */
void Send_FFT_Fragments_X(const q15_t *fft_mag);

/* Envía latitud/longitud en un solo paquete AT+SEND.
 * gps: puntero a estructura gps_data_t ya llena (ej. por max_get_lat_lon) */

#endif /* PAYLOAD_TX_H */
