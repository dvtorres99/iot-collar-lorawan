/* ============================================================================
 * payload_tx_raw.c
 *
 * Envio del buffer temporal crudo (accel_raw_x/_y/_z) por LoRaWAN.
 *
 * Cambios respecto a la version anterior:
 *   - RAWX_SAMPLES_PER_FRAG derivado de RAWX_PAYLOAD_MAXLEN (aprovecha
 *     todo el payload en vez de desperdiciar 79 bytes por paquete).
 *   - Drenado del UART antes de cada AT+SEND: evita leer el +EVT del
 *     envio anterior como si fuera el OK del actual.
 *   - Cabecera de 15 bytes con n en 16 bits (coherente con el .h).
 *   - Contadores de tiempo y de fragmentos fallidos para depuracion.
 *   - En RAW16 se omite el calculo de dc/absmax cuando no aporta nada
 *     al encoding (solo se rellena la cabecera).
 * ==========================================================================*/

#include <string.h>
#include "payload_tx_raw.h"
#include "UART.h"

extern uint32_t millis(void);

static uint8_t  g_raw_seq   = 0;
static uint32_t g_last_ms   = 0;
static uint16_t g_last_fail = 0;

/* ============================================================================
 * Helpers locales
 * ==========================================================================*/
static char *rawx_byte_to_hex(char *dst, uint8_t b)
{
    static const char HEXC[] = "0123456789ABCDEF";
    *dst++ = HEXC[b >> 4];
    *dst++ = HEXC[b & 0x0F];
    return dst;
}

static void rawx_delay_ms(uint32_t ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < ms) { }
}

/* ============================================================================
 * Construye "AT+SEND=<port>:<hex>" y lo envia. Devuelve 1 si respondio OK.
 * ==========================================================================*/
static uint8_t rawx_tx_payload(const uint8_t *payload, uint32_t len)
{
    static char cmd[16 + (RAWX_PAYLOAD_MAXLEN * 2) + 4];
    char        response[128];
    char       *cursor;

    /* Descarta lo que haya quedado del envio anterior (+EVT, ecos, etc).
       Sin esto, strstr(response,"OK") puede encontrar un OK viejo y dar
       por bueno un fragmento que en realidad nunca salio.               */
    while (uart1_available()) {
        (void)uart1_read();
    }

    cursor = cmd;
    memcpy(cursor, "AT+SEND=", 8);
    cursor += 8;
    *cursor++ = (char)('0' + RAWX_FPORT);     /* puerto de 1 digito */
    *cursor++ = ':';

    for (uint32_t b = 0; b < len; b++)
        cursor = rawx_byte_to_hex(cursor, payload[b]);
    *cursor = '\0';

    memset(response, 0, sizeof(response));
    rak_send_and_read(cmd, response, 3000);

    if (strstr(response, "ERROR") != NULL) return 0U;
    return (strstr(response, "OK") != NULL) ? 1U : 0U;
}

/* ============================================================================
 * Media (DC) y maxima desviacion del eje.
 * En SCALED8/NIBBLE4 es la escala de cuantizacion.
 * En RAW16 solo se usa como metadato de la cabecera.
 * ==========================================================================*/
static void rawx_axis_stats(const volatile int16_t *s,
                            int16_t  *out_dc,
                            uint16_t *out_absmax)
{
    int32_t sum = 0;

    for (uint32_t i = 0; i < RAWX_NSAMPLES; i++)
        sum += (int32_t)s[i];

    int32_t  dc   = sum / (int32_t)RAWX_NSAMPLES;
    uint16_t amax = 1;                       /* nunca 0: se usa de divisor */

    for (uint32_t i = 0; i < RAWX_NSAMPLES; i++) {
        int32_t d = (int32_t)s[i] - dc;
        if (d < 0) d = -d;
        if (d > 65535) d = 65535;
        if (d > (int32_t)amax) amax = (uint16_t)d;
    }

    *out_dc     = (int16_t)dc;
    *out_absmax = amax;
}

#if (RAWX_MODE != RAWX_MODE_RAW16)
static int32_t rawx_quantize(int16_t x, int16_t dc, uint16_t absmax, int32_t full)
{
    int32_t d = ((int32_t)x - dc) * full;
    d /= (int32_t)absmax;
    if (d >  full) d =  full;
    if (d < -full) d = -full;
    return d;
}
#endif

/* ============================================================================
 * Envia el buffer de un eje, fragmentado.
 * ==========================================================================*/
void Send_Raw_Axis(uint8_t axis_id, const volatile int16_t *samples)
{
    uint8_t  payload[RAWX_PAYLOAD_MAXLEN];
    int16_t  dc;
    uint16_t absmax;
    uint32_t offset = 0;

    rawx_axis_stats(samples, &dc, &absmax);

    for (uint32_t frag = 0; frag < RAWX_FRAG_TOTAL; frag++)
    {
        /* Muestras que van en este fragmento (el ultimo puede ser parcial) */
        uint32_t remaining = RAWX_NSAMPLES - offset;
        uint32_t n         = (remaining < RAWX_SAMPLES_PER_FRAG)
                                 ? remaining
                                 : (uint32_t)RAWX_SAMPLES_PER_FRAG;

        /* ---- Cabecera (15 bytes) ---------------------------------- */
        payload[0]  = RAWX_PKT_TYPE;
        payload[1]  = axis_id;
        payload[2]  = (uint8_t)frag;
        payload[3]  = (uint8_t)RAWX_FRAG_TOTAL;
        payload[4]  = g_raw_seq;
        payload[5]  = (uint8_t)(offset >> 8);
        payload[6]  = (uint8_t)(offset & 0xFF);
        payload[7]  = (uint8_t)(n >> 8);
        payload[8]  = (uint8_t)(n & 0xFF);
        payload[9]  = (uint8_t)RAWX_FS_HZ;
        payload[10] = (uint8_t)RAWX_MODE;
        payload[11] = (uint8_t)(absmax >> 8);
        payload[12] = (uint8_t)(absmax & 0xFF);
        payload[13] = (uint8_t)(((uint16_t)dc) >> 8);
        payload[14] = (uint8_t)(((uint16_t)dc) & 0xFF);

        /* ---- Datos ------------------------------------------------- */
        uint32_t p = RAWX_HDR_LEN;

#if   (RAWX_MODE == RAWX_MODE_RAW16)
        for (uint32_t i = 0; i < n; i++) {
            uint16_t v = (uint16_t)samples[offset + i];
            payload[p++] = (uint8_t)(v >> 8);      /* HIGH */
            payload[p++] = (uint8_t)(v & 0xFF);    /* LOW  */
        }

#elif (RAWX_MODE == RAWX_MODE_SCALED8)
        for (uint32_t i = 0; i < n; i++) {
            int32_t q = rawx_quantize(samples[offset + i], dc, absmax, 127);
            payload[p++] = (uint8_t)(int8_t)q;
        }

#else   /* NIBBLE4: dos muestras por byte, alta = par, baja = impar */
        for (uint32_t i = 0; i < n; i += 2) {
            int32_t hi = rawx_quantize(samples[offset + i], dc, absmax, 7);
            int32_t lo = 0;
            if ((i + 1) < n)
                lo = rawx_quantize(samples[offset + i + 1], dc, absmax, 7);

            payload[p++] = (uint8_t)(((uint8_t)(hi & 0x0F) << 4) |
                                      (uint8_t)(lo & 0x0F));
        }
#endif

        /* ---- Envio ------------------------------------------------- */
        uint8_t ok = rawx_tx_payload(payload, p);

#if (RAWX_RETRY)
        if (!ok) {
            rawx_delay_ms(RAWX_GAP_MS);
            ok = rawx_tx_payload(payload, p);     /* un reintento */
        }
#endif
        if (!ok) g_last_fail++;

        offset += n;
        rawx_delay_ms(RAWX_GAP_MS);
    }
}

/* ============================================================================
 * Envia los tres ejes e incrementa el numero de captura.
 * ==========================================================================*/
void Send_Raw_All(const volatile int16_t *x,
                  const volatile int16_t *y,
                  const volatile int16_t *z)
{
    uint32_t t0 = millis();
    g_last_fail = 0;

    Send_Raw_Axis(RAWX_AXIS_X, x);
    Send_Raw_Axis(RAWX_AXIS_Y, y);
    Send_Raw_Axis(RAWX_AXIS_Z, z);

    g_last_ms = millis() - t0;
    g_raw_seq++;
}

void     Raw_Seq_Set(uint8_t seq) { g_raw_seq = seq; }
uint8_t  Raw_Seq_Get(void)        { return g_raw_seq; }
uint32_t Raw_LastTxMs(void)       { return g_last_ms; }
uint16_t Raw_LastFails(void)      { return g_last_fail; }
