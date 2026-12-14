/**
 * rak_p2p_send.c
 */

#include "stm32u0xx.h"
#include "UART.h"
#include "rak_p2p_send.h"
#include <string.h>

extern uint32_t millis(void);

static const char HEXLUT[] = "0123456789ABCDEF";

/* ------------------------------------------------------------------ */
/* UART: limpieza y espera de respuesta                                */
/* ------------------------------------------------------------------ */

/* Importante: despues de cada AT+PSEND el modulo puede emitir
 * "+EVT:TXP2P DONE". Si esos bytes se quedan sin leer, ensucian la
 * respuesta del comando siguiente y disparan el flag ORE. */
void uart1_flush_rx(void)
{
    uint32_t t0 = millis();

    while ((millis() - t0) < 3) {
        if (uart1_available()) {
            (void)uart1_read();
            t0 = millis();          /* mientras siga llegando, seguir */
        }
    }
    uart1_check_errors();
}

/* Espera una linea que sea exactamente "OK". Descarta ecos y eventos.
 * Analiza linea por linea en vez de hacer strstr sobre todo el buffer,
 * asi un "+EVT:...OK..." no da un falso positivo. */
static uint8_t rak_wait_ok(uint32_t timeout_ms)
{
    char line[64];
    uint8_t i = 0;
    uint32_t t0 = millis();

    while ((millis() - t0) < timeout_ms) {

        if (!uart1_available()) {
            uart1_check_errors();
            continue;
        }

        char c = uart1_read();

        if (c == '\n') {
            line[i] = '\0';
            if (i >= 2 && line[0] == 'O' && line[1] == 'K') {
                return 1;
            }
            if (strstr(line, "ERROR") != NULL) {
                return 0;
            }
            i = 0;                  /* otra linea: descartar */
        }
        else if (c != '\r' && i < sizeof(line) - 1) {
            line[i++] = c;
        }
    }
    return 0;                       /* timeout */
}

/* ------------------------------------------------------------------ */
/* Configuracion P2P                                                   */
/* ------------------------------------------------------------------ */

uint8_t rak_p2p_init(void)
{
    uint8_t ok;

    uart1_flush_rx();

    /* OJO: AT+NWM=0 REINICIA el modulo. Queda guardado en flash, asi
     * que si ya lo pusiste en P2P una vez puedes comentar estas dos
     * lineas y ahorrarte 3 s en cada arranque. */
    rak_send_command("AT+NWM=0");
    rak_wait_ok(2000);
    for (volatile uint32_t d = 0; d < 3; d++) {
        uint32_t t = millis();
        while ((millis() - t) < 1000) { }       /* ~3 s de reboot */
    }
    uart1_flush_rx();

    /* frecuencia : SF : BW : CR : preambulo : potencia
     *   915000000  banda ISM libre en Peru (902-928 MHz)
     *   SF5        el mas rapido del SX1262
     *   BW 500     el mas ancho -> mas bits/s
     *   CR 0=4/5   menos redundancia
     *   preambulo 8
     *   22 dBm     potencia maxima del RAK3172
     *
     * Si pierdes paquetes por distancia, sube a SF7 (mismo comando
     * cambiando el 5 por 7) EN AMBOS modulos. */
    rak_send_command("AT+P2P=915000000:5:500:0:8:22");
    ok = rak_wait_ok(2000);

    /* Salir de escucha continua: el TX no puede estar en RX. */
    uart1_flush_rx();
    rak_send_command("AT+PRECV=0");
    rak_wait_ok(1000);
    uart1_flush_rx();

    return ok;
}

/* ------------------------------------------------------------------ */
/* Envio de un paquete                                                 */
/* ------------------------------------------------------------------ */

/* Espera una linea que contenga `token`. Devuelve 1 si llego a tiempo. */
static uint8_t rak_wait_token(const char *token, uint32_t timeout_ms)
{
    char line[64];
    uint8_t i = 0;
    uint32_t t0 = millis();

    while ((millis() - t0) < timeout_ms) {

        if (!uart1_available()) {
            uart1_check_errors();
            continue;
        }

        char c = uart1_read();

        if (c == '\n') {
            line[i] = '\0';
            if (strstr(line, token) != NULL) {
                return 1;
            }
            i = 0;
        }
        else if (c != '\r' && i < sizeof(line) - 1) {
            line[i++] = c;
        }
    }
    return 0;
}

/* Escribe el comando directo a la UART, sin buffer intermedio de 512 B.
 * uart1_write ya bloquea en TXE, asi que el streaming es seguro. */
static uint8_t send_packet(const uint8_t *data, uint16_t len)
{
    uart1_flush_rx();

    uart1_write_str("AT+PSEND=");
    for (uint16_t i = 0; i < len; i++) {
        uart1_write(HEXLUT[data[i] >> 4]);
        uart1_write(HEXLUT[data[i] & 0x0F]);
    }
    uart1_write_str("\r\n");

    /* PASO 1: el OK solo confirma que el modulo ACEPTO el comando y
     * EMPEZO a transmitir. NO significa que la transmision termino. */
    if (!rak_wait_ok(2000)) {
        return 0;
    }

    /* PASO 2: esperar el evento asincrono que marca el fin real del TX.
     * El manual RUI3 lo exige: hay que consumir este evento ANTES de
     * mandar el comando siguiente, o el modulo responde AT_BUSY_ERROR
     * o descarta el paquete. Este era el fallo.
     *
     * Timeout generoso: a SF12 un paquete de 249 B pasa de 6 s. */
    if (!rak_wait_token("TXP2P", 8000)) {
        return 0;
    }

    uart1_flush_rx();
    return 1;
}

/* ------------------------------------------------------------------ */
/* Envio de la ventana completa                                        */
/* ------------------------------------------------------------------ */

uint8_t Send_Raw_All_2(volatile int16_t *x,
                     volatile int16_t *y,
                     volatile int16_t *z)
{
    uint8_t pkt[PKT_HDR + SAMPLES_PER_PKT * 6];
    uint8_t enviados = 0;

    for (uint8_t seq = 0; seq < N_PKT; seq++) {

        uint16_t base  = (uint16_t)seq * SAMPLES_PER_PKT;
        uint16_t count = 1024 - base;
        uint8_t *d     = &pkt[PKT_HDR];

        if (count > SAMPLES_PER_PKT) {
            count = SAMPLES_PER_PKT;
        }

        pkt[0] = seq;
        pkt[1] = N_PKT;
        pkt[2] = (uint8_t)count;

        for (uint16_t i = 0; i < count; i++) {
            int16_t vx = x[base + i];
            int16_t vy = y[base + i];
            int16_t vz = z[base + i];

            *d++ = (uint8_t)(vx >> 8);  *d++ = (uint8_t)vx;
            *d++ = (uint8_t)(vy >> 8);  *d++ = (uint8_t)vy;
            *d++ = (uint8_t)(vz >> 8);  *d++ = (uint8_t)vz;
        }

        if (send_packet(pkt, (uint16_t)(PKT_HDR + count * 6))) {
            enviados++;
        }
    }

    return enviados;
}

/* ------------------------------------------------------------------ */
/* Envio de los espectros de la FFT                                    */
/* ------------------------------------------------------------------ */

/* Mismo formato de paquete, pero los valores van como uint16 sin signo
 * (magnitud escalada). Ajusta FFT_SCALE segun el rango de tu magnitud. */
#define FFT_SCALE   10.0f

static uint16_t mag_to_u16(float m)
{
    float v = m * FFT_SCALE;
    if (v < 0.0f)     { return 0u; }
    if (v > 65535.0f) { return 65535u; }
    return (uint16_t)(v + 0.5f);
}

uint8_t Send_FFT_Spectrum_All_2(const float *mx,
                              const float *my,
                              const float *mz,
                              uint16_t n)
{
    uint8_t pkt[PKT_HDR + SAMPLES_PER_PKT * 6];
    uint8_t enviados = 0;
    uint8_t total    = (uint8_t)((n + SAMPLES_PER_PKT - 1) / SAMPLES_PER_PKT);

    for (uint8_t seq = 0; seq < total; seq++) {

        uint16_t base  = (uint16_t)seq * SAMPLES_PER_PKT;
        uint16_t count = n - base;
        uint8_t *d     = &pkt[PKT_HDR];

        if (count > SAMPLES_PER_PKT) {
            count = SAMPLES_PER_PKT;
        }

        pkt[0] = seq;
        pkt[1] = total;
        pkt[2] = (uint8_t)count;

        for (uint16_t i = 0; i < count; i++) {
            uint16_t a = mag_to_u16(mx[base + i]);
            uint16_t b = mag_to_u16(my[base + i]);
            uint16_t c = mag_to_u16(mz[base + i]);

            *d++ = (uint8_t)(a >> 8);  *d++ = (uint8_t)a;
            *d++ = (uint8_t)(b >> 8);  *d++ = (uint8_t)b;
            *d++ = (uint8_t)(c >> 8);  *d++ = (uint8_t)c;
        }

        if (send_packet(pkt, (uint16_t)(PKT_HDR + count * 6))) {
            enviados++;
        }
    }

    return enviados;
}
