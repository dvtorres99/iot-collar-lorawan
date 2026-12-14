/* ============================================================================
 * payload_tx_fft.c
 *
 * Envío del espectro FFT completo (X, Y, Z) por LoRaWAN, fragmentado.
 *
 * AUTOCONTENIDO: implementa sus propias versiones de byte_to_hex y delay_ms
 * porque las tuyas son 'static' (visibles sólo dentro de payload_tx.c y
 * main.c respectivamente). La única dependencia externa es rak_send_and_read.
 *
 * Uplinks por espectro completo (FFTX_PAYLOAD_MAXLEN = 180, 511 bins/eje):
 *
 *   FFTX_MODE_RAW16    ->  85 bins/frag  ->  7 frag/eje  ->  21 uplinks
 *   FFTX_MODE_SCALED8  -> 171 bins/frag  ->  3 frag/eje  ->   9 uplinks  <-- default
 * ==========================================================================*/

#include <string.h>
#include "payload_tx_fft.h"

/* ---- lo único que se toma del resto del proyecto ----------------------- */
extern uint8_t  rak_send_and_read(const char *cmd, char *resp, uint32_t timeout_ms);
extern uint32_t millis(void);          /* main.c, NO es static -> visible */

static uint8_t g_fft_seq = 0;          /* id de captura, se incrementa solo */

/* ============================================================================
 * Helpers locales (copias privadas: no colisionan con las tuyas)
 * ==========================================================================*/
static char *fftx_byte_to_hex(char *dst, uint8_t b)
{
    static const char HEXC[] = "0123456789ABCDEF";
    *dst++ = HEXC[b >> 4];
    *dst++ = HEXC[b & 0x0F];
    return dst;
}

static void fftx_delay_ms(uint32_t ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < ms) {
        /* Busy-wait. Si quieres bajar consumo, incluye "stm32u0xx.h"
         * y pon __WFI() aquí: el SysTick de 1 ms te despierta. */
    }
}

/* ============================================================================
 * Construye "AT+SEND=<port>:<hex>" y lo envía. Devuelve 1 si respondió OK.
 * ==========================================================================*/
static uint8_t fftx_tx_payload(const uint8_t *payload, uint32_t len)
{
    static char cmd[16 + (FFTX_PAYLOAD_MAXLEN * 2) + 4];
    char        response[128];
    char       *cursor;

    cursor = cmd;
    memcpy(cursor, "AT+SEND=", 8);
    cursor += 8;
    *cursor++ = (char)('0' + FFTX_FPORT);     /* puerto de 1 dígito */
    *cursor++ = ':';

    for (uint32_t b = 0; b < len; b++)
        cursor = fftx_byte_to_hex(cursor, payload[b]);
    *cursor = '\0';

    memset(response, 0, sizeof(response));
    rak_send_and_read(cmd, response, 7000);

    return (strstr(response, "OK") != NULL) ? 1U : 0U;
}

/* ============================================================================
 * Máximo del eje (excluyendo el DC). Es la escala en modo SCALED8.
 * ==========================================================================*/
static uint16_t fftx_axis_max(const q15_t *mag)
{
    uint16_t vmax = 1;                       /* nunca 0: se usa de divisor */

    for (uint32_t i = FFTX_BIN_FIRST; i < FFTX_NBINS; i++) {
        uint16_t v = (uint16_t)mag[i];
        if (v > vmax) vmax = v;
    }
    return vmax;
}

/* ============================================================================
 * Envía el espectro de un eje, fragmentado.
 * ==========================================================================*/
void Send_FFT_Spectrum_Axis(uint8_t axis_id, const q15_t *fft_mag)
{
    uint8_t  payload[FFTX_PAYLOAD_MAXLEN];
    uint16_t vmax       = fftx_axis_max(fft_mag);
    uint32_t bin_offset = FFTX_BIN_FIRST;

    for (uint8_t frag = 0; frag < FFTX_FRAG_TOTAL; frag++)
    {
        /* Bins que van en este fragmento (el último puede ser parcial) */
        uint32_t bins_remaining = FFTX_NBINS - bin_offset;
        uint32_t bins_this_frag = (bins_remaining < FFTX_BINS_PER_FRAG)
                                       ? bins_remaining
                                       : (uint32_t)FFTX_BINS_PER_FRAG;

        /* ── Cabecera (9 bytes) ─────────────────────────────── */
        payload[0] = FFTX_PKT_TYPE;
        payload[1] = axis_id;
        payload[2] = frag;
        payload[3] = (uint8_t)FFTX_FRAG_TOTAL;
        payload[4] = g_fft_seq;
        payload[5] = (uint8_t)(bin_offset >> 8);
        payload[6] = (uint8_t)(bin_offset & 0xFF);
        payload[7] = (uint8_t)(vmax >> 8);
        payload[8] = (uint8_t)(vmax & 0xFF);

        /* ── Datos ──────────────────────────────────────────── */
        uint32_t p = FFTX_HDR_LEN;

#if (FFTX_MODE == FFTX_MODE_RAW16)
        for (uint32_t i = 0; i < bins_this_frag; i++) {
            q15_t mag = fft_mag[bin_offset + i];
            payload[p++] = (uint8_t)((mag >> 8) & 0xFF);   /* HIGH */
            payload[p++] = (uint8_t)( mag       & 0xFF);   /* LOW  */
        }
#else
        for (uint32_t i = 0; i < bins_this_frag; i++) {
            uint32_t v = ((uint32_t)(uint16_t)fft_mag[bin_offset + i] * 255U) / vmax;
            payload[p++] = (uint8_t)(v > 255U ? 255U : v);
        }
#endif

        /* ── Envío ──────────────────────────────────────────── */
        uint8_t ok = fftx_tx_payload(payload, p);

#if (FFTX_RETRY)
        if (!ok) {
            fftx_delay_ms(FFTX_GAP_MS);
            ok = fftx_tx_payload(payload, p);     /* un reintento */
        }
#endif
        (void)ok;   /* si quieres, marca aquí el fragmento perdido */

        bin_offset += bins_this_frag;
        fftx_delay_ms(FFTX_GAP_MS);
    }
}

/* ============================================================================
 * Envía los tres ejes e incrementa el número de captura.
 * ==========================================================================*/
void Send_FFT_Spectrum_All(const q15_t *mag_x,
                           const q15_t *mag_y,
                           const q15_t *mag_z)
{
    Send_FFT_Spectrum_Axis(FFTX_AXIS_X, mag_x);
    Send_FFT_Spectrum_Axis(FFTX_AXIS_Y, mag_y);
    Send_FFT_Spectrum_Axis(FFTX_AXIS_Z, mag_z);

    g_fft_seq++;
}

/* ============================================================================
 * Configuración previa. IMPRESCINDIBLE antes del primer espectro: sin
 * ADR=0 / DR=3 el servidor puede bajarte a DR0 (11 bytes) y todos los
 * fragmentos de 180 B fallan en silencio.
 * ==========================================================================*/
void rak_config_bulk_tx(void)
{
    char response[128];

    rak_send_and_read("AT+ADR=0", response, 2000);  /* ADR off               */
    rak_send_and_read("AT+DR=3",  response, 2000);  /* US915 DR3 = SF7BW125  */
    rak_send_and_read("AT+CFM=0", response, 2000);  /* unconfirmed uplinks   */
}




/* ============================================================================
 * USO EN main():
 *
 *   rak_send_command("AT+JOIN=1:0:10:8");
 *   for (volatile int i = 0; i < 9000000; i++);
 *   rak_config_bulk_tx();                    <-- añadir
 *
 *   while (1) {
 *       Start_Capture();
 *       while (!buffer_ready_flag) { }
 *       Process_FFT_All_Axes();
 *
 *       Send_FFT_Spectrum_All(fft_magnitude_x,
 *                             fft_magnitude_y,
 *                             fft_magnitude_z);
 *
 *       fftx_delay_ms no es pública: usa tu propio delay aquí.
 *   }
 * ==========================================================================*/
