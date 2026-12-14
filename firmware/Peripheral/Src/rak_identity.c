#include "rak_identity.h"
#include <string.h>
#include "UART.h"
/* Misma función que ya usas en payload_tx.c para hablar con el RAK3172.
 * Si tienes su prototipo real en UART.h, reemplaza esta línea por:
 *   #include "UART.h"
 * y borra este extern. */


/* Busca el valor después del primer ':' o '=' en la respuesta cruda del módulo
 * y lo copia (sin \r\n) a out_buf. Retorna 1 si encontró algo, 0 si no. */
static uint8_t Extract_Value(const char *response, char *out_buf, uint32_t out_len)
{
    /* Respuestas típicas RUI3, ej:
     *   "AT+DEVEUI=?\r\nAC1F09FFFE0A1234\r\nOK\r\n"
     * Buscamos el primer salto de línea después del eco del comando,
     * y tomamos el token hasta el siguiente \r o \n. */
    const char *p = strchr(response, '\n');
    if (p == NULL) {
        return 0;
    }
    p++; /* saltar el '\n' */

    /* Saltar espacios o \r residuales */
    while (*p == '\r' || *p == '\n' || *p == ' ') {
        p++;
    }

    uint32_t i = 0;
    while (p[i] != '\0' && p[i] != '\r' && p[i] != '\n' && i < (out_len - 1)) {
        out_buf[i] = p[i];
        i++;
    }
    out_buf[i] = '\0';

    return (i > 0) ? 1 : 0;
}

uint8_t RAK_Get_DevEUI(char *out_deveui, uint32_t out_len)
{
    char response[128] = {0};

    uint8_t ok = rak_send_and_read("AT+DEVEUI=?", response, 3000);
    if (!ok) {
        return 0;
    }

    return Extract_Value(response, out_deveui, out_len);
}

uint8_t RAK_Get_AppKey(char *out_appkey, uint32_t out_len)
{
    char response[128] = {0};

    uint8_t ok = rak_send_and_read("AT+APPKEY=?", response, 3000);
    if (!ok) {
        return 0;
    }

    return Extract_Value(response, out_appkey, out_len);
}
