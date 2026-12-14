
#ifndef MAXM10S_H
#define MAXM10S_H

#include "stm32u0xx.h"
#include <stdint.h>

/* ====================== ESTRUCTURA DE DATOS GPS ====================== */
typedef struct {
    double latitud;      // en grados decimales (+ Norte, - Sur)
    double longitud;     // en grados decimales (+ Este, - Oeste)
    uint8_t fix_valido;  // 1 si hay fix válido, 0 si no
    uint8_t satelites;   // número de satélites usados (si está disponible)
} gps_data_t;

/* ====================== INICIALIZACIÓN ====================== */
void max_uart2_gpio_config(void);
void max_uart2_init(void);

/* ====================== FUNCIONES BÁSICAS UART2 ====================== */
void max_uart2_write(char c);
void max_uart2_write_str(const char *s);
void max_uart2_write_bytes(const uint8_t *data, uint16_t len);
int  max_uart2_available(void);
char max_uart2_read(void);
void max_uart2_check_errors(void);

/* ====================== NMEA: LECTURA DE LAT/LON ====================== */
// Lee del UART2 hasta encontrar una sentencia GGA o RMC completa y la parsea.
// Retorna 1 si obtuvo lat/lon válidos, 0 si no (timeout o sin fix).
int max_get_lat_lon(gps_data_t *gps, uint32_t timeout_ms);

/* ====================== UBX: CONFIGURACION POWER SAVE ====================== */
// Configura el MAX-M10S en el modo de ahorro de energía más eficiente:
// PSMOO (Power Save Mode On/Off) vía UBX-CFG-VALSET + UBX-CFG-RXM legacy fallback.
void max_set_power_save_mode(void);
void max_enter_backup_mode(void);
void max_set_normal_mode(void);
void max_dump_raw(uint32_t timeout_ms);
#endif
