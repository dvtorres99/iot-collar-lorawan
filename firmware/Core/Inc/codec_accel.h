/*
 * codec_accel.h - aceleracion cruda comprimida SIN PERDIDA para el envio P2P.
 *
 * Por que: con SF9 y CR 4/8 cada paquete de 241 B tarda ~1.85 s en el aire.
 * Mandar 1024 muestras x 3 ejes en int16 eran 27 paquetes (~50 s). Las muestras
 * vecinas se parecen mucho, asi que se manda la DIFERENCIA con la anterior en
 * codigo Rice (las diferencias chicas ocupan pocos bits). Con 81 capturas reales
 * de vacas: 12 paquetes (parada) a 20 (ingesta), 16 en promedio.
 *
 * Y cada paquete lleva un CRC-16 propio: si el dato se dano en el camino
 * (UART del collar -> RAK -> radio -> receptor), el receptor lo detecta y le pide
 * al collar que lo mande otra vez (paquete NACK).
 *
 * Paquete de datos (SEQ 230 X, 231 Y, 232 Z), 241 B como maximo:
 *   [0]    230 + eje (0 X, 1 Y, 2 Z)
 *   [1]    n.o de captura del collar
 *   [2]    n.o de paquete dentro de la captura (0, 1, 2 ...)
 *   [3-4]  indice de la primera muestra (0..1023), big endian
 *   [5-6]  cantidad de muestras del paquete, big endian
 *   [7]    bits 0-3: k del codigo Rice; bit 4: 1 = valores divididos entre 4
 *          (el LIS2DW12 da 14 bits: los 2 bits bajos siempre valen 0)
 *   [8-9]  primera muestra (ya dividida), int16 big endian
 *   [10..] por cada muestra siguiente: z = zigzag(v[i] - v[i-1]) en Rice:
 *            q = z >> k;  si q < 20: q unos, un cero y los k bits bajos de z;
 *            si q >= 20: 20 unos y z en 16 bits (escape).
 *          Bits del mas significativo al menos; el ultimo byte se rellena con 0.
 *   [fin]  CRC-16/CCITT (polinomio 0x1021, inicio 0xFFFF) de todo lo anterior, BE.
 *
 * Fin de captura (SEQ 233, 6 B): [233][captura][n.o de paquetes][ronda][CRC 2 B]
 * Pedido del receptor (SEQ 234):  [234][captura][m][m numeros de paquete][CRC 2 B]
 *                                 (m = 0: llego todo bien)
 */
#ifndef CODEC_ACCEL_H
#define CODEC_ACCEL_H

#include <stdint.h>

#define CA_SEQ_DATOS     230     /* + eje */
#define CA_SEQ_FIN       233
#define CA_SEQ_NACK      234
#define CA_BYTES_MAX     241     /* el mismo tamano que ya funcionaba con el RAK */
#define CA_CABECERA      10
#define CA_ESCAPE        20
#define CA_MAX_PAQUETES  40      /* peor caso real: 27 (datos que no se comprimen nada) */

uint16_t ca_crc16(const uint8_t *p, uint16_t n);

/* 2 si todas las muestras son multiplo de 4 (se mandan divididas entre 4), si no 0 */
uint8_t ca_desplazamiento(const volatile int16_t *v, uint16_t n);

/* Arma en pkt[] el paquete que empieza en la muestra 'inicio' con todas las que
 * entren. Devuelve el largo total (con CRC) y en *siguiente la primera muestra que
 * no entro. Con los mismos datos siempre da el mismo paquete (sirve para reenviar). */
uint16_t ca_armar_paquete(uint8_t *pkt, const volatile int16_t *v, uint16_t n_total,
                          uint8_t eje, uint8_t captura, uint8_t num, uint16_t inicio,
                          uint8_t desp, uint16_t *siguiente);

uint16_t ca_armar_fin(uint8_t *pkt, uint8_t captura, uint8_t n_paquetes, uint8_t ronda);

/* Revisa un pedido del receptor. Devuelve cuantos paquetes pide (0 = todo bien)
 * y los copia en lista[] (hasta max), o -1 si no es un pedido valido de esta captura. */
int16_t ca_leer_nack(const uint8_t *pkt, uint16_t len, uint8_t captura,
                     uint8_t *lista, uint8_t max);

#endif
