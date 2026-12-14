#ifndef RAK_IDENTITY_H
#define RAK_IDENTITY_H

#include <stdint.h>

/* Tamaños esperados de las cadenas de respuesta.
 * DevEUI = 8 bytes -> 16 caracteres hex
 * AppKey = 16 bytes -> 32 caracteres hex
 * Se reservan algunos bytes extra para "OK\r\n" u otros caracteres de protocolo. */
#define DEVEUI_STR_LEN   16
#define APPKEY_STR_LEN   32

/* Lee el DevEUI ya grabado en el módulo (AT+DEVEUI=?).
 * out_deveui: buffer del llamador, tamaño mínimo DEVEUI_STR_LEN+1 (para '\0')
 * Retorna 1 si se obtuvo respuesta y se extrajo el valor, 0 si falló. */
uint8_t RAK_Get_DevEUI(char *out_deveui, uint32_t out_len);

/* Lee el AppKey ya configurado en el módulo (AT+APPKEY=?).
 * out_appkey: buffer del llamador, tamaño mínimo APPKEY_STR_LEN+1 (para '\0')
 * Retorna 1 si se obtuvo respuesta y se extrajo el valor, 0 si falló. */
uint8_t RAK_Get_AppKey(char *out_appkey, uint32_t out_len);

#endif /* RAK_IDENTITY_H */
