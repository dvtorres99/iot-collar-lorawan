/*
 * codec_accel.c - ver codec_accel.h (formato de los paquetes).
 * C puro, sin hardware: se prueba en la PC contra el receptor en Python.
 */
#include "codec_accel.h"

#define BITS_DISPONIBLES  ((CA_BYTES_MAX - CA_CABECERA - 2) * 8)   /* 1832 */

uint16_t ca_crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint8_t ca_desplazamiento(const volatile int16_t *v, uint16_t n)
{
    for (uint16_t i = 0; i < n; i++)
        if (v[i] & 3) return 0;
    return 2;
}

static inline int16_t valor(const volatile int16_t *v, uint16_t i, uint8_t desp)
{
    return (int16_t)(v[i] >> desp);              /* desplazamiento aritmetico (exacto: multiplos de 4) */
}

static inline uint16_t zigzag(int16_t actual, int16_t anterior)
{
    int16_t d = (int16_t)(uint16_t)((uint16_t)actual - (uint16_t)anterior);   /* resta con vuelta en 16 bits */
    return (uint16_t)(((uint16_t)d << 1) ^ (uint16_t)(d >> 15));
}

static inline uint8_t largo_rice(uint16_t z, uint8_t k)
{
    uint16_t q = (uint16_t)(z >> k);
    return (q >= CA_ESCAPE) ? (uint8_t)(CA_ESCAPE + 16) : (uint8_t)(q + 1 + k);
}

/* cuantas muestras (contando la primera) entran desde 'inicio' con este k */
static uint16_t cuantas_entran(const volatile int16_t *v, uint16_t n_total, uint16_t inicio,
                               uint8_t desp, uint8_t k)
{
    uint16_t bits = 0, i = (uint16_t)(inicio + 1);
    int16_t ant = valor(v, inicio, desp);
    while (i < n_total) {
        int16_t x = valor(v, i, desp);
        uint8_t l = largo_rice(zigzag(x, ant), k);
        if ((uint16_t)(bits + l) > BITS_DISPONIBLES) break;
        bits = (uint16_t)(bits + l);
        ant = x;
        i++;
    }
    return (uint16_t)(i - inicio);
}

static void poner_bits(uint8_t *b, uint16_t *pos, uint16_t valor_bits, uint8_t n)
{
    while (n--) {
        if ((valor_bits >> n) & 1) b[*pos >> 3] |= (uint8_t)(0x80 >> (*pos & 7));
        (*pos)++;
    }
}

static void poner_unos(uint8_t *b, uint16_t *pos, uint16_t n)
{
    while (n--) {
        b[*pos >> 3] |= (uint8_t)(0x80 >> (*pos & 7));
        (*pos)++;
    }
}

uint16_t ca_armar_paquete(uint8_t *pkt, const volatile int16_t *v, uint16_t n_total,
                          uint8_t eje, uint8_t captura, uint8_t num, uint16_t inicio,
                          uint8_t desp, uint16_t *siguiente)
{
    /* el k que mete mas muestras en el paquete (empate: el menor) */
    uint16_t mejor_n = 0;
    uint8_t  mejor_k = 0;
    for (uint8_t k = 0; k < 16; k++) {
        uint16_t n = cuantas_entran(v, n_total, inicio, desp, k);
        if (n > mejor_n) { mejor_n = n; mejor_k = k; }
    }

    for (uint16_t i = 0; i < CA_BYTES_MAX; i++) pkt[i] = 0;
    int16_t primera = valor(v, inicio, desp);
    pkt[0] = (uint8_t)(CA_SEQ_DATOS + eje);
    pkt[1] = captura;
    pkt[2] = num;
    pkt[3] = (uint8_t)(inicio >> 8);   pkt[4] = (uint8_t)inicio;
    pkt[5] = (uint8_t)(mejor_n >> 8);  pkt[6] = (uint8_t)mejor_n;
    pkt[7] = (uint8_t)(mejor_k | (desp ? 0x10 : 0));
    pkt[8] = (uint8_t)((uint16_t)primera >> 8);  pkt[9] = (uint8_t)primera;

    uint8_t *bits = &pkt[CA_CABECERA];
    uint16_t pos = 0;
    int16_t ant = primera;
    for (uint16_t i = (uint16_t)(inicio + 1); i < (uint16_t)(inicio + mejor_n); i++) {
        int16_t x = valor(v, i, desp);
        uint16_t z = zigzag(x, ant);
        uint16_t q = (uint16_t)(z >> mejor_k);
        if (q >= CA_ESCAPE) {
            poner_unos(bits, &pos, CA_ESCAPE);
            poner_bits(bits, &pos, z, 16);
        } else {
            poner_unos(bits, &pos, q);
            pos++;                                          /* el cero que cierra los unos */
            poner_bits(bits, &pos, z, mejor_k);             /* los k bits bajos */
        }
        ant = x;
    }

    uint16_t largo = (uint16_t)(CA_CABECERA + (pos + 7) / 8);
    uint16_t crc = ca_crc16(pkt, largo);
    pkt[largo]     = (uint8_t)(crc >> 8);
    pkt[largo + 1] = (uint8_t)crc;
    *siguiente = (uint16_t)(inicio + mejor_n);
    return (uint16_t)(largo + 2);
}

uint16_t ca_armar_fin(uint8_t *pkt, uint8_t captura, uint8_t n_paquetes, uint8_t ronda)
{
    pkt[0] = CA_SEQ_FIN;
    pkt[1] = captura;
    pkt[2] = n_paquetes;
    pkt[3] = ronda;
    uint16_t crc = ca_crc16(pkt, 4);
    pkt[4] = (uint8_t)(crc >> 8);
    pkt[5] = (uint8_t)crc;
    return 6;
}

int16_t ca_leer_nack(const uint8_t *pkt, uint16_t len, uint8_t captura,
                     uint8_t *lista, uint8_t max)
{
    if (len < 5 || pkt[0] != CA_SEQ_NACK) return -1;
    uint8_t m = pkt[2];
    if (len != (uint16_t)(3 + m + 2)) return -1;
    uint16_t crc = ca_crc16(pkt, (uint16_t)(len - 2));
    if (pkt[len - 2] != (uint8_t)(crc >> 8) || pkt[len - 1] != (uint8_t)crc) return -1;
    if (pkt[1] != captura) return -1;
    if (m > max) m = max;
    for (uint8_t i = 0; i < m; i++) lista[i] = pkt[3 + i];
    return m;
}
