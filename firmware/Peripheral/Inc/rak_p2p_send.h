/**
 * rak_p2p_send.h - Envio de las 1024 muestras crudas de aceleracion
 *                  RAK3172 -> RAK3172 por LoRa P2P (comandos AT).
 *
 * Se apoya en TUS funciones de UART.h:
 *      uart1_write, uart1_write_str, uart1_available,
 *      uart1_read, uart1_check_errors, millis()
 *
 * FORMATO DEL PAQUETE (249 bytes -> 498 caracteres hex)
 *   [0]      SEQ    numero de paquete 0..24
 *   [1]      TOTAL  25
 *   [2]      COUNT  muestras en este paquete (41; el ultimo 40)
 *   [3..]    COUNT * (x,y,z) int16 big endian
 *
 * El RAK3172 receptor no necesita firmware: imprime cada paquete por su
 * UART como  +EVT:RXP2P:<rssi>:<snr>:<hex>
 */

#ifndef RAK_P2P_SEND_H
#define RAK_P2P_SEND_H

#include <stdint.h>

/* 41 muestras * 6 B = 246 + 3 de cabecera = 249  (limite LoRa: 255) */
#define SAMPLES_PER_PKT     41
#define PKT_HDR             3
#define N_PKT               ((1024 + SAMPLES_PER_PKT - 1) / SAMPLES_PER_PKT)  /* 25 */

/**
 * Configura el RAK3172 en modo LoRa P2P rapido (SF5 / BW500 / CR4-5).
 * Los ajustes quedan en flash: basta llamarlo una vez.
 * Devuelve 1 si el modulo respondio OK a la configuracion de radio.
 */
uint8_t rak_p2p_init(void);

/**
 * Trocea y transmite la ventana completa.
 * Bloqueante: ~2 s a 115200 bd, ~1.1 s a 460800 bd.
 * Devuelve cuantos paquetes se enviaron con exito (deberia ser N_PKT).
 *
 * NO toca widx ni win_lista: eso lo sigues manejando tu en el main.
 */
uint8_t Send_Raw_All_2(volatile int16_t *x,
                     volatile int16_t *y,
                     volatile int16_t *z);

/**
 * Igual pero para los espectros de la FFT (float -> uint16 escalado).
 * n = numero de bins por eje.
 */
uint8_t Send_FFT_Spectrum_All_2(const float *mx,
                              const float *my,
                              const float *mz,
                              uint16_t n);

/** Vacia cualquier byte pendiente en RX y limpia el flag ORE. */
void uart1_flush_rx(void);

#endif /* RAK_P2P_SEND_H */
