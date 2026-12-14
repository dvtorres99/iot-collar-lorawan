
#include "MAXM10S.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>
char dbg_last_line[128];
#include <ctype.h>
volatile uint16_t dbg_line_count = 0;
#define GPS_DBG_SIZE 2048
char     gps_dbg_buf[GPS_DBG_SIZE];
volatile uint32_t gps_dbg_idx = 0;
volatile uint32_t gps_dbg_total = 0;   // total de bytes recibidos

extern uint32_t millis(void);  //

/* =====================================================================
 *                      CONFIGURACION GPIO PA2/PA3
 *      PA2 = USART2_TX   |   PA3 = USART2_RX
 * ===================================================================== */
void max_uart2_gpio_config(void)
{
    // Reloj GPIOA
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;

    // Modo función alterna para PA2 y PA3
    GPIOA->MODER &= ~(GPIO_MODER_MODE2 | GPIO_MODER_MODE3);
    GPIOA->MODER |=  (GPIO_MODER_MODE2_1 | GPIO_MODER_MODE3_1);

    // Push-pull, sin pull-up/down, velocidad por defecto
    GPIOA->OTYPER  &= ~(GPIO_OTYPER_OT2 | GPIO_OTYPER_OT3);
    GPIOA->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED2 | GPIO_OSPEEDR_OSPEED3);
    GPIOA->PUPDR   &= ~(GPIO_PUPDR_PUPD2 | GPIO_PUPDR_PUPD3);

    // AF7 = USART2 en PA2/PA3 (confirmado en datasheet STM32U0: AF7 -> bits 0111)
    GPIOA->AFR[0] &= ~(GPIO_AFRL_AFSEL2 | GPIO_AFRL_AFSEL3);
    GPIOA->AFR[0] |=  (GPIO_AFRL_AFSEL2_2 | GPIO_AFRL_AFSEL2_1 | GPIO_AFRL_AFSEL2_0); // AF7 en PA2
    GPIOA->AFR[0] |=  (GPIO_AFRL_AFSEL3_2 | GPIO_AFRL_AFSEL3_1 | GPIO_AFRL_AFSEL3_0); // AF7 en PA3
}


/* =====================================================================
 *                      INICIALIZACION USART2
 *      Baudrate por defecto del MAX-M10S = 9600 (de fábrica)
 * ===================================================================== */
void max_uart2_init(void)
{
    max_uart2_gpio_config();

    RCC->APBENR1 |= RCC_APBENR1_USART2EN;   // Reloj USART2

    // BRR = fclk / baudrate => 16000000 / 9600 = 1667 (aprox)
    USART2->BRR = 1667;

    USART2->CR1 &= ~(USART_CR1_M);        // 8 bits de datos
    USART2->CR1 &= ~(USART_CR1_PCE);      // Sin paridad
    USART2->CR2 &= ~(USART_CR2_STOP);     // 1 bit de parada
    USART2->CR3 &= ~(USART_CR3_CTSE | USART_CR3_RTSE); // Sin flow control
    USART2->CR3 &= ~(USART_CR3_HDSEL);    // Full duplex

    USART2->CR1 |= (USART_CR1_TE | USART_CR1_RE); // TX y RX
    USART2->CR1 |= USART_CR1_UE;          // Habilitar USART2
}

/* =====================================================================
 *                      FUNCIONES BASICAS UART2
 * ===================================================================== */
void max_uart2_write(char c)
{
    while (!(USART2->ISR & USART_ISR_TXE_TXFNF));
    USART2->TDR = c;
}

void max_uart2_write_str(const char *s)
{
    while (*s) max_uart2_write(*s++);
}

void max_uart2_write_bytes(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        max_uart2_write((char)data[i]);
    }
}

int max_uart2_available(void)
{
    return (USART2->ISR & USART_ISR_RXNE_RXFNE) ? 1 : 0;
}

char max_uart2_read(void)
{
    while (!max_uart2_available());
    return (char)(USART2->RDR & 0xFF);
}

void max_uart2_check_errors(void)
{
    if (USART2->ISR & USART_ISR_ORE) {
        USART2->ICR |= USART_ICR_ORECF;
    }
    if (USART2->ISR & USART_ISR_FE) {
        USART2->ICR |= USART_ICR_FECF;
    }
    if (USART2->ISR & USART_ISR_NE) {
        USART2->ICR |= USART_ICR_NECF;
    }
}

/* =====================================================================
 *          CONVERSION DE COORDENADAS NMEA (ddmm.mmmm -> grados decimales)
 * ===================================================================== */
static double nmea_to_decimal(const char *campo, char hemisferio)
{
    if (campo == NULL || strlen(campo) == 0) return 0.0;

    double valor = atof(campo);
    int grados = (int)(valor / 100);
    double minutos = valor - (grados * 100);
    double decimal = grados + (minutos / 60.0);

    if (hemisferio == 'S' || hemisferio == 'W') {
        decimal = -decimal;
    }
    return decimal;
}

/* XOR entre '$' y '*' comparado con los dos dígitos hex finales */
static int nmea_checksum_ok(const char *linea)
{
    if (linea[0] != '$') return 0;

    uint8_t calc = 0;
    const char *p = linea + 1;

    while (*p && *p != '*')
        calc ^= (uint8_t)*p++;

    if (*p != '*' || !isxdigit((unsigned char)p[1])
                  || !isxdigit((unsigned char)p[2]))
        return 0;

    uint8_t recibido = (uint8_t)strtol(p + 1, NULL, 16);
    return (calc == recibido);
}

static int parse_gga(const char *linea, gps_data_t *gps)
{
    char buf[128];
    char *campos[16] = {0};
    int n = 0;

    gps->fix_valido = 0;

    if (!nmea_checksum_ok(linea))
        return 0;

    strncpy(buf, linea, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    /* Split manual: preserva los campos vacíos */
    campos[n++] = buf;
    for (char *p = buf; *p && n < 16; p++)
    {
        if (*p == ',') {
            *p = '\0';
            campos[n++] = p + 1;
        }
        else if (*p == '*') {   /* fin de datos, empieza el checksum */
            *p = '\0';
            break;
        }
    }

    if (n < 8) return 0;

    int fix_status = atoi(campos[6]);
    if (fix_status != 1 && fix_status != 2 && fix_status != 4 && fix_status != 5)
        return 0;   /* 0 = sin fix, 6 = dead reckoning, 8 = test */

    /* Los campos de posición deben tener contenido */
    if (campos[2][0] == '\0' || campos[4][0] == '\0' ||
        campos[3][0] == '\0' || campos[5][0] == '\0')
        return 0;

    if ((campos[3][0] != 'N' && campos[3][0] != 'S') ||
        (campos[5][0] != 'E' && campos[5][0] != 'W'))
        return 0;

    gps->latitud   = nmea_to_decimal(campos[2], campos[3][0]);
    gps->longitud  = nmea_to_decimal(campos[4], campos[5][0]);
    gps->satelites = (uint8_t)atoi(campos[7]);
    gps->fix_valido = 1;

    return 1;
}

/* =====================================================================
 *          LECTURA Y PARSEO: OBTENER LAT/LON DESDE EL MAX-M10S
 *  Lee bytes del UART2 hasta formar una línea NMEA completa que contenga
 *  "GGA", la parsea, y devuelve 1 si encontró fix válido.
 * ===================================================================== */
int max_get_lat_lon(gps_data_t *gps, uint32_t timeout_ms)
{
    char linea[128];
    uint16_t idx = 0;
    uint8_t capturando = 0;
    uint8_t overflow  = 0;
    uint32_t t_start = millis();

    gps->fix_valido = 0;

    while ((millis() - t_start) < timeout_ms)
    {
        max_uart2_check_errors();

        if (!max_uart2_available())
            continue;                 /* aquí: kick del watchdog si aplica */

        char c = max_uart2_read();

        if (c == '$')
        {
            idx = 0;
            overflow = 0;
            capturando = 1;
            linea[idx++] = c;
        }
        else if (c == '\n')
        {
            if (capturando && !overflow && idx > 6)
            {
                if (linea[idx - 1] == '\r')   /* quitamos el CR */
                    idx--;
                linea[idx] = '\0';

                if (strncmp(&linea[3], "GGA", 3) == 0)
                {
                    if (parse_gga(linea, gps))
                        return 1;
                }
            }
            idx = 0;
            capturando = 0;
            overflow = 0;
        }
        else if (capturando)
        {
            if (idx < sizeof(linea) - 1)
                linea[idx++] = c;
            else
                overflow = 1;          /* línea inválida, se descartará */
        }
    }

    return 0;
}

/* =====================================================================
 *      SACAR EL MAX-M10S DE BACKUP Y PONERLO EN MODO NORMAL
 *
 *  Estrategia:
 *   1) Pulso por hardware en EXTINT (PA4) para despertarlo del backup.
 *   2) Hot start vía UBX-CFG-RST (resetMask=0x0000, startType=0x09)
 *      -> conserva efemérides/almanaque/posición (readquisición rápida).
 *
 *  Con esto el receptor vuelve a emitir NMEA y a navegar en modo continuo.
 * ===================================================================== */
void max_set_normal_mode(void)
{
    /* --- 1. Despertar por hardware (pulso EXTINT en PA4) --- */
    GPIOA->ODR &= ~(1U << 4);              // EXTINT a BAJO -> despierta
    for (volatile uint32_t i = 0; i < 350000; i++);
    GPIOA->ODR |=  (1U << 4);              // vuelve a ALTO
    for (volatile uint32_t i = 0; i < 350000; i++);

    /* --- 2. UBX-CFG-RST: hot start (no borra nada, readquiere rápido) --- */
    // B5 62 | 06 04 | 04 00 | navBbrMask(2) startType(1) reserved(1) | CK_A CK_B
    // navBbrMask = 0x0000 (hot start, conserva todo)
    // resetMode  = 0x09  (controlled GNSS start, sin reset HW)

    /*
    static const uint8_t ubx_cfg_rst_hotstart[] = {
        0xB5, 0x62,             // sync
        0x06, 0x04,             // CFG-RST
        0x04, 0x00,             // length = 4
        0x00, 0x00,             // navBbrMask = 0x0000 (hot start)
        0x09,                   // resetMode = 0x09 (controlled GNSS start)
        0x00,                   // reserved
        0x17, 0x76              // checksum CK_A, CK_B
    };

    max_uart2_write_bytes(ubx_cfg_rst_hotstart, sizeof(ubx_cfg_rst_hotstart));

    // Asegura que el último byte salió antes de continuar
    while (!(USART2->ISR & USART_ISR_TC));
    */

}







/* =====================================================================
 *      CONFIGURACION DE MODO AHORRO DE ENERGIA (UBX-CFG-VALSET PSMOO)
 *
 *  Se configura PSMOO (Power Save Mode On/Off) que es el modo más
 *  eficiente energéticamente: el receptor se apaga completamente entre
 *  fixes y solo se enciende periódicamente para calcular posición.
 *
 *  Claves usadas (capa RAM, layer = 0x01):
 *    CFG-PM-OPERATEMODE     (0x20D0001E) = 1 (PSMOO)
 *    CFG-PM-POSUPDATEPERIOD (0x40D0000C) = 10 segundos entre fixes
 *
 *  NOTA: Si quieres que la configuración persista tras un reinicio,
 *  cambia layer a 0x01|0x02|0x04 (RAM+BBR+Flash) y agrega UBX-CFG-CFG
 *  para guardar en memoria no volátil del módulo (si tiene EEPROM/Flash externa).
 * ===================================================================== */
void max_set_power_save_mode(void)
{
    // Trama generada y verificada con checksum Fletcher-8 (B5 62 ... CK_A CK_B)
    static const uint8_t ubx_cfg_valset_psmoo_10s[25] = {
        0xB5, 0x62, 0x06, 0x8A, 0x11, 0x00,
        0x00, 0x01, 0x00, 0x00,             // version, layer=RAM, reserved
        0x1E, 0x00, 0xD0, 0x20, 0x01,        // key CFG-PM-OPERATEMODE = 1 (PSMOO)
        0x0C, 0x00, 0xD0, 0x40, 0x0A, 0x00, 0x00, 0x00, // key CFG-PM-POSUPDATEPERIOD = 10
        0xD7, 0x00                           // checksum CK_A, CK_B
    };

    max_uart2_write_bytes(ubx_cfg_valset_psmoo_10s, sizeof(ubx_cfg_valset_psmoo_10s));
}

void max_enter_backup_mode(void)
{
    // UBX-RXM-PMREQ (payload largo de 16 bytes, version = 0)
    // duration = 0 (infinito) -> solo despierta por la fuente indicada
    // flags = 0x06 -> backup | force
    // wakeupSources = 0x20 -> EXTINT0 (el pin EXTINT del MAX-M10S)
    static const uint8_t cmd[] =
    {
        0xB5, 0x62,             // Sync
        0x02, 0x41,             // Class/ID: RXM-PMREQ
        0x10, 0x00,             // Length = 16

        0x00,                   // version = 0
        0x00, 0x00, 0x00,       // reserved1
        0x00, 0x00, 0x00, 0x00, // duration = 0 (infinito)
        0x06, 0x00, 0x00, 0x00, // flags = backup | force
        0x20, 0x00, 0x00, 0x00, // wakeupSources = EXTINT0

        0x79, 0xCB              // checksum CK_A, CK_B
    };

    max_uart2_write_bytes(cmd, sizeof(cmd));

    // Espera a que el ULTIMO byte salga completo antes de apagar el USART
    while (!(USART2->ISR & USART_ISR_TC));
}


void max_dump_raw(uint32_t timeout_ms)
{
    uint32_t t_start = millis();
    gps_dbg_idx = 0;
    gps_dbg_total = 0;
    memset(gps_dbg_buf, 0, sizeof(gps_dbg_buf));

    while ((millis() - t_start) < timeout_ms)
    {
        max_uart2_check_errors();

        if (max_uart2_available())
        {
            char c = max_uart2_read();
            gps_dbg_total++;

            if (gps_dbg_idx < GPS_DBG_SIZE - 1)
                gps_dbg_buf[gps_dbg_idx++] = c;
            // cuando se llena, deja de escribir pero sigue contando en gps_dbg_total
        }
    }
}



