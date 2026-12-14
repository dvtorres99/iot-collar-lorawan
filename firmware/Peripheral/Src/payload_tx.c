
#include "payload_tx.h"
#include <string.h>
#define MIN_PEAK_MAG  10
#define THRESHOLD_FACTOR  4
#define AXIS_X  0x00
#define AXIS_Y  0x01
#define AXIS_Z  0x02


extern uint8_t rak_send_and_read(const char *cmd, char *response, uint32_t timeout_ms);


static const char hex_digits[] = "0123456789ABCDEF";

static inline char *byte_to_hex(char *dst, uint8_t b)
{
    dst[0] = hex_digits[(b >> 4) & 0x0F];
    dst[1] = hex_digits[b & 0x0F];
    return dst + 2;
}

/* ====================== ENVÍO FRAGMENTADO DEL FFT (EJE X) ====================
 *
 * Estructura de cada paquete:
 *   payload[0] = PKT_TYPE_FFT (0x01)
 *   payload[1] = frag_index   (0 .. FFT_FRAG_TOTAL-1)
 *   payload[2] = frag_total   (siempre FFT_FRAG_TOTAL)
 *   payload[3..] = bins de magnitud q15_t, big-endian (HIGH, LOW por bin)
 * ============================================================================ */
void Send_FFT_Fragments_X(const q15_t *fft_mag)
{
    uint8_t payload[FFT_PAYLOAD_MAXLEN];
    char    cmd[3 + (FFT_PAYLOAD_MAXLEN * 2) + 16]; /* "AT+SEND=1:" + hex + margen */
    char    response[128];

    uint32_t bin_offset = 0;

    for (uint8_t frag = 0; frag < FFT_FRAG_TOTAL; frag++)
    {
        /* Bins que van en este fragmento (el último puede ser parcial) */
        uint32_t bins_remaining = FFT_HALF_SIZE - bin_offset;
        uint32_t bins_this_frag = (bins_remaining < BINS_PER_FRAGMENT)
                                       ? bins_remaining
                                       : BINS_PER_FRAGMENT;

        /* ── Payload: header (3 bytes) + datos ───────────────── */
        payload[0] = PKT_TYPE_FFT;
        payload[1] = frag;
        payload[2] = (uint8_t)FFT_FRAG_TOTAL;

        uint32_t p = 3;
        for (uint32_t i = 0; i < bins_this_frag; i++)
        {
            q15_t mag = fft_mag[bin_offset + i];
            payload[p++] = (mag >> 8) & 0xFF;  /* HIGH */
            payload[p++] =  mag       & 0xFF;  /* LOW  */
        }

        uint32_t payload_len = p; /* 3 + bins_this_frag*2 */


        char *cursor = cmd;
        memcpy(cursor, "AT+SEND=1:", 10);
        cursor += 10;
        for (uint32_t b = 0; b < payload_len; b++)
            cursor = byte_to_hex(cursor, payload[b]);
        *cursor = '\0';

        memset(response, 0, sizeof(response));
        uint8_t got_downlink = rak_send_and_read(cmd, response, 7000);
        (void)got_downlink; /* manejar downlink si aplica */

        bin_offset += bins_this_frag;
    }
}

static uint16_t Adaptive_Threshold(const q15_t *mag, uint32_t n)
{
    uint32_t sum = 0;
    for (uint32_t i = 1; i < n; i++)
        sum += (uint16_t)mag[i];

    uint32_t th = (sum / (n - 1)) * THRESHOLD_FACTOR;
    if (th < MIN_PEAK_MAG) th = MIN_PEAK_MAG;   /* ← piso absoluto */
    if (th > 65535U) th = 65535U;
    return (uint16_t)th;
}

uint8_t Find_FFT_Peaks(const q15_t *mag, fft_peak_t *peaks, uint8_t max_peaks)
{
    uint16_t th = Adaptive_Threshold(mag, FFT_HALF_SIZE);
    uint8_t count = 0;

    for (uint32_t i = 1; i < FFT_HALF_SIZE - 1; i++) {

        uint16_t m = (uint16_t)mag[i];

        if (m < th)                                     continue;
        if (!(mag[i] > mag[i-1] && mag[i] >= mag[i+1])) continue; /* no es máximo local */

        if (count < max_peaks) {
            peaks[count].bin = (uint16_t)i;
            peaks[count].mag = m;
            count++;
        } else if (m > peaks[max_peaks - 1].mag) {
            peaks[max_peaks - 1].bin = (uint16_t)i;
            peaks[max_peaks - 1].mag = m;
        } else {
            continue;
        }

        /* insertion sort descendente (lista chica) */
        for (int j = count - 1; j > 0 && peaks[j].mag > peaks[j-1].mag; j--) {
            fft_peak_t tmp = peaks[j];
            peaks[j]   = peaks[j-1];
            peaks[j-1] = tmp;
        }
    }
    return count;
}

void Send_FFT_Peaks(uint8_t axis_id, const fft_peak_t *peaks, uint8_t n)
{
    uint8_t payload[3 + MAX_PEAKS * 4];
    char    cmd[10 + sizeof(payload) * 2 + 1];  /* "AT+SEND=1:" + hex + '\0' */
    char    response[128];

    /* ── Payload: header (3 bytes) + picos ───────────────── */
    payload[0] = PKT_TYPE_FFT_PEAKS;
    payload[1] = axis_id;
    payload[2] = n;

    uint32_t p = 3;
    for (uint8_t k = 0; k < n; k++) {
        payload[p++] = (peaks[k].bin >> 8) & 0xFF;  /* bin HIGH */
        payload[p++] =  peaks[k].bin       & 0xFF;  /* bin LOW  */
        payload[p++] = (peaks[k].mag >> 8) & 0xFF;  /* mag HIGH */
        payload[p++] =  peaks[k].mag       & 0xFF;  /* mag LOW  */
    }

    /* ── Comando AT ──────────────────────────────────────── */
    char *cursor = cmd;
    memcpy(cursor, "AT+SEND=1:", 10);
    cursor += 10;
    for (uint32_t b = 0; b < p; b++)
        cursor = byte_to_hex(cursor, payload[b]);
    *cursor = '\0';

    memset(response, 0, sizeof(response));
    uint8_t got_downlink = rak_send_and_read(cmd, response, 7000);
    (void)got_downlink; /* manejar downlink si aplica */
}





/* ====================== ENVIO DE COORDENADAS GPS (P2P) ======================
 *
 * Estructura del paquete (9 bytes):
 *   payload[0]    = SEQ_GPS (200 = 0xC8), fuera de los rangos RAW/FFT
 *   payload[1..4] = latitud  (int32_t, valor real * 1,000,000, big-endian)
 *   payload[5..8] = longitud (int32_t, valor real * 1,000,000, big-endian)
 *
 * Sin fix: latitud = longitud = 0x7FFFFFFF (valor imposible, el receptor
 *          lo interpreta como "GPS sin posicion").
 * ============================================================================ */






