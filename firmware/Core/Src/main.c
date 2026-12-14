#include "main.h"
#include "stm32u0xx.h"
#include "stm32u073xx.h"
#include "MAXM10S.h"          /* solo se usa el USART2 (PA2/PA3); los comandos UBX no sirven al LC86L */
#include "Clock_config.h"
#include "UART.h"
#include "I2C2.h"
#include "LIS2DW12.h"
#include "MAX17048.h"
#include "ULTRALOWMODE.h"
#include "codec_accel.h"      /* aceleracion comprimida + CRC (formato en codec_accel.h) */
#include <string.h>
#include <stdint.h>
#include <stdio.h>

/*
 * COLLAR - MODO CONTINUO: ACELERACION CRUDA + GPS LC86L + BATERIA (LoRa P2P)
 * ------------------------------------------------------------------------------------------------
 * Arranque y lazo de captura IGUALES al main de TESIS que funciona (mismo orden de inicializacion y
 * la misma captura: vaciar FIFO, STOP2, leer el FIFO cada segundo hasta 1024 muestras por eje).
 * Manda la captura cruda (27 paquetes + diagnostico SEQ 220) y ademas:
 *   - bateria (SEQ 201) despues de CADA captura: voltaje, %, velocidad de carga y si hay sol;
 *   - GPS (SEQ 200) cada 10 min con el LC86L, el mismo codigo de la ultima prueba (dio posicion en 8 s).
 * El RAK usa la configuracion P2P que ya tiene guardada (AT+P2P=915000000:9:0:3:8:22): no se toca.
 *
 * PINES (esquematico "Sheet1.SchDoc" del 12/07/2026)
 *   PA2  RX_GPS   MCU TX (USART2) -> divisor 1k/5.6k -> RXD del LC86L
 *   PA3  TX_GPS   TXD del LC86L -> 1k -> MCU RX (USART2)
 *   PA4  EXTINT   -> WAKE_UP (FORCE_ON) del LC86L: ALTO = despertar; en BAJO mientras duerme
 *   PA6  PIN_SOL  PG del BQ24210 (drenador abierto, pull-up 470k): BAJO = hay sol
 *                 OJO: en la placa PIN_SOL tambien llega al /EN del BQ24210. El micro NUNCA debe
 *                 manejar este pin como salida: solo se lee.
 *   PA9  TX_RAK   USART1 TX -> UART2_RX del RAK3172      PA10 RX_RAK  <- UART2_TX del RAK3172
 *   PB3  SCL, PB4 SDA  I2C2: LIS2DW12 (0x19) y MAX17048 (0x36)
 *
 * PAQUETES
 *   230..232  aceleracion X / Y / Z COMPRIMIDA sin perdida, con CRC-16 (ver codec_accel.h):
 *             ~16 paquetes por captura en vez de 27 (12 con la vaca parada, 20 comiendo)
 *   233  fin de captura: el receptor contesta con 234 = paquetes que llegaron mal o no llegaron,
 *        y el collar los vuelve a mandar (hasta RONDAS_REENVIO veces)
 *   0..8 / 40..48 / 80..88   formato anterior sin comprimir (FORMATO_COMPRIMIDO 0)
 *   220  diagnostico del envio (10 bytes: los 8 de siempre + paquetes de datos + reenviados)
 *   200  GPS (13 bytes): [1..4] lat x1e6  [5..8] lon x1e6 (int32 BE; 0x7FFFFFFF = sin posicion)
 *        [9] satelites  [10..11] segundos hasta la posicion (uint16 BE; 0xFFFF = no la consiguio)
 *        [12] HDOP x10 (255 = sin dato)
 *   201  bateria (9 bytes): [1..2] voltaje en mV (uint16 BE)  [3..4] % de carga x256 (uint16 BE)
 *        [5..6] velocidad de carga, int16 BE, x0.208 %/h (positivo = cargando)
 *        [7] banderas: bit0 = hay sol, bit1 = el MAX17048 respondio, bit2 = GPS dormido (comprobado)
 *        [8] numero de captura
 *   202  arranque (2 bytes): [1] bit0 acelerometro OK, bit1 MAX17048 OK, bit2 GPS respondio,
 *        bit3 GPS dormido (comprobado)
 */

/* ====================== Paquetes de aceleracion (igual que antes) ====================== */
#define WIN               1024     /* muestras por eje: 40.96 s a 25 Hz      */
#define MUESTRAS_POR_PKT  120      /* 120 int16 = 240 B + 1 de SEQ = 241 B    */
#define BYTES_PKT         (1 + 2 * MUESTRAS_POR_PKT)
#define SEQ_RAW_X         0
#define SEQ_RAW_Y         40
#define SEQ_RAW_Z         80

#define PRUEBA_CONSUMO         1     /* 1 = NO funciona como collar: hace la prueba de consumo por
                                        etapas (ver prueba_consumo() y LEEME). Volver a 0 despues */
#define PRUEBA_SEG             30    /* cuanto dura cada etapa de la prueba (s) */
#define FORMATO_COMPRIMIDO     1     /* 1 = comprimido + CRC + reenvio (SEQ 230..234); 0 = como antes */
#define RONDAS_REENVIO         3     /* veces que se pregunta al receptor que le falta          */
#define VENTANA_NACK_MS        3000  /* cuanto se escucha la respuesta del receptor             */
#define PAUSA_ANTES_REENVIO_MS 300   /* tiempo para que el receptor vuelva a escuchar           */
#define STR_(x) #x
#define XSTR(x) STR_(x)

/* ====================== Control del envio (igual que antes) ====================== */
#define SILENCIO_OK_MS      40
#define OK_MAX_MS           300
#define TX_TIMEOUT_MS       3000   /* espera maxima del +EVT:TXP2P DONE. Con SF9 y CR 4/8 un paquete
                                      de 241 bytes dura ~1.85 s en el aire (con SF5 bastaban 600 ms) */
#define TX_REINTENTOS       6
#define PAUSA_ENTRE_PKT_MS  0
#define SEQ_DIAG            220

/* ====================== RAK3172 ====================== */
#define CONFIGURAR_RAK      0      /* 1 = al encender pone el RAK en P2P con los parametros de abajo
                                      (un RAK nuevo viene en LoRaWAN). 0 = usa lo que el RAK ya tiene */
#define RAK_P2P_CFG         "AT+P2P=915000000:9:0:3:8:22"   /* 915 MHz, SF9, 125 kHz, CR 4/8,
                                      preambulo 8, 22 dBm: IGUAL en el RAK receptor */

/* ====================== GPS (Quectel LC86L) ====================== */
#define SEQ_GPS             200
#define PERIODO_GPS_S       600    /* un paquete de GPS cada 10 min                         */
#define GPS_TIMEOUT_MS      30000  /* espera maxima de una posicion (arranque en caliente <2 s) */
#define GPS_TIMEOUT_1RO_MS  120000 /* la primera vez (arranque en frio: ~35 s, hasta 2 min)  */
#define GPS_HDOP_MAX_X10    25     /* acepta la posicion con HDOP <= 2.5 y >= 4 satelites...  */
#define GPS_ESPERA_MEJOR_MS 5000   /* ...o la que tenga 5 s despues de la primera posicion    */
#define GPS_SOLO_GPS        0      /* 1 = solo satelites GPS ($PMTK353): gasta algo menos pero
                                      tarda mas en dar la posicion. 0 = lo de fabrica           */
#define GPS_NO_FIX          0x7FFFFFFF
#define PIN_GPS_WAKE        4      /* PA4 -> WAKE_UP del LC86L */

/* ====================== Bateria ====================== */
#define SEQ_BAT             201
#define CADA_CAPTURAS_BAT   1      /* paquete de bateria cada N capturas (1 = siempre)        */
#define MAX17048_ADDR       0x36
#define MAX_REG_VCELL       0x02
#define MAX_REG_SOC         0x04
#define MAX_REG_MODE        0x06   /* bit 12 = HibStat: 1 = esta hibernando                    */
#define MAX_REG_HIBRT       0x0A   /* 0xFFFF = hibernar siempre; 0x0000 = nunca                 */
#define MAX_REG_CONFIG      0x0C
#define MAX_REG_CRATE       0x16
#define MAX_HIBERNAR        1      /* 1 = MAX17048 siempre en hibernacion (~3 uA en vez de ~23 uA).
                                      Sigue midiendo (una lectura cada 45 s) y el % sigue al dia.
                                      NO se usa el SLEEP del chip: ahi deja de medir (< 1 uA) y
                                      el % se queda congelado (ya paso antes).                    */
#define PIN_SOL             6      /* PA6 <- PG del BQ24210 (bajo = hay sol) */

/* ====================== SysTick ====================== */
volatile uint32_t g_ms_ticks = 0;

void SysTick_Handler(void) { g_ms_ticks++; }

void systick_init_1ms(void)
{
    SysTick->LOAD = (16000000U / 1000U) - 1U;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

uint32_t millis(void) { return g_ms_ticks; }

static void delay_ms(uint32_t ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < ms) { }
}

/* ====================== Captura de aceleracion (igual que antes) ====================== */
volatile int16_t accel_raw_x[WIN], accel_raw_y[WIN], accel_raw_z[WIN];
volatile uint16_t widx = 0;
volatile uint8_t  win_lista = 0;

static void LeerFIFO_y_acumular(void)
{
    uint8_t n = LIS2DW12_FifoLevel();
    if (n > 32) n = 32;
    if (n == 0) return;

    static uint8_t buf[32*6];
    LIS2DW12_ReadFifo(buf, n);

    for (uint8_t i = 0; i < n && widx < WIN; i++, widx++) {
        accel_raw_x[widx] = (int16_t)((buf[i*6+1]<<8)|buf[i*6+0]);
        accel_raw_y[widx] = (int16_t)((buf[i*6+3]<<8)|buf[i*6+2]);
        accel_raw_z[widx] = (int16_t)((buf[i*6+5]<<8)|buf[i*6+4]);
    }
    if (widx >= WIN) win_lista = 1;
}

static void LIS2DW12_FlushFifo(void)
{
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_FIFO_CTRL, 0x00);   /* bypass: vacia */
    I2C2_WriteByte(LIS2DW12_ADDR, LIS2DW12_FIFO_CTRL,
                   (0x06 << 5) | FIFO_WATERMARK);              /* continuous   */
}

/* Apaga los dos UART antes de dormir.
   PA9 (TX al RAK) queda en ALTO: si flota puede despertar al RAK.
   PA2 (TX al GPS) queda en ANALOGICO, NO en alto: en la placa nueva PA2 va al divisor
   1k + 5.6k a GND y en alto gastaria ~500 uA todo el tiempo. */
static void uarts_off(void)
{
    USART1->CR1  &= ~USART_CR1_UE;
    RCC->APBENR2 &= ~RCC_APBENR2_USART1EN;
    GPIOA->MODER &= ~(3U << (9*2));
    GPIOA->MODER |=  (1U << (9*2));     /* PA9 salida */
    GPIOA->ODR   |=  (1U << 9);         /* en alto (reposo del UART) */
    GPIOA->MODER |=  (3U << (10*2));    /* PA10 analogico */

    USART2->CR1  &= ~USART_CR1_UE;
    RCC->APBENR1 &= ~RCC_APBENR1_USART2EN;
    GPIOA->MODER |=  (3U << (2*2)) | (3U << (3*2));   /* PA2 y PA3 analogicos */
}

/* ====================== LoRa P2P (igual que antes) ====================== */
static void bytes_to_hex(const uint8_t *src, uint16_t len, char *dst)
{
    static const char hex_digits[] = "0123456789ABCDEF";
    for (uint16_t i = 0; i < len; i++) {
        dst[i * 2]     = hex_digits[(src[i] >> 4) & 0x0F];
        dst[i * 2 + 1] = hex_digits[src[i] & 0x0F];
    }
    dst[len * 2] = '\0';
}

static struct {
    uint8_t captura, enviados, reintentos, busy, errores, sin_respuesta, sin_done;
    uint8_t paquetes, reenviados;          /* paquetes de aceleracion y cuantos se mandaron de nuevo */
} diag;

static void sumar(uint8_t *c) { if (*c < 255) (*c)++; }

static uint8_t esperar_bandera(uint32_t bandera)   /* con tope: nunca colgarse */
{
    uint32_t t0 = millis();
    while (!(USART1->ISR & bandera)) {
        while (uart1_available()) { (void)uart1_read(); }      /* eco: descartar */
        if ((millis() - t0) > 5) return 0;
    }
    return 1;
}

static void rak_escribir(const char *s)
{
    while (*s) {
        if (!esperar_bandera(USART_ISR_TXE_TXFNF)) return;
        USART1->TDR = (uint8_t)*s++;
    }
    if (!esperar_bandera(USART_ISR_TXE_TXFNF)) return;
    USART1->TDR = '\r';
    if (!esperar_bandera(USART_ISR_TXE_TXFNF)) return;
    USART1->TDR = '\n';
    (void)esperar_bandera(USART_ISR_TC);
    USART1->ICR = USART_ICR_ORECF;
}

#define R_NADA   0
#define R_OK     1
#define R_DONE   2
#define R_BUSY   3
#define R_ERROR  4

static uint8_t Leer_Respuesta(uint32_t timeout_ms, uint8_t por_silencio)
{
    char linea[48];
    uint8_t n = 0;
    uint32_t t0 = millis(), t_ini = t0;

    while ((millis() - t0) < timeout_ms) {
        if (por_silencio && (millis() - t_ini) >= OK_MAX_MS) break;
        while (uart1_available()) {
            char c = (char)uart1_read();
            if (por_silencio) t0 = millis();
            if (c == '\r' || c == '\n') {
                if (n > 0) {
                    linea[n] = '\0';
                    if (strstr(linea, "TXP2P"))                              return R_DONE;
                    if (strstr(linea, "BUSY"))                               return R_BUSY;
                    if (strstr(linea, "ERROR") || strstr(linea, "NOT_FOUND")) return R_ERROR;
                    if (linea[0] == 'O' && linea[1] == 'K')                  return R_OK;
                }
                n = 0;
            } else if (n < sizeof(linea) - 1) {
                linea[n++] = c;
            }
        }
    }
    return R_NADA;
}

static char hex_str[2 * BYTES_PKT + 1];
static char cmd[2 * BYTES_PKT + 16];

static void Enviar_Paquete_P2P(const uint8_t *data, uint16_t len)
{
    bytes_to_hex(data, len, hex_str);
    snprintf(cmd, sizeof(cmd), "AT+PSEND=%s", hex_str);

    for (uint8_t intento = 0; intento < TX_REINTENTOS; intento++) {
        if (intento) sumar(&diag.reintentos);
        while (uart1_available()) { (void)uart1_read(); }
        rak_escribir(cmd);

        uint8_t r  = Leer_Respuesta(SILENCIO_OK_MS, 1);
        uint8_t ok = (r == R_OK);
        if (ok) r = Leer_Respuesta(TX_TIMEOUT_MS, 0);

        if (r == R_DONE) {
            sumar(&diag.enviados);
            if (PAUSA_ENTRE_PKT_MS) delay_ms(PAUSA_ENTRE_PKT_MS);
            return;
        }
        if (r == R_BUSY)  { sumar(&diag.busy); (void)Leer_Respuesta(TX_TIMEOUT_MS, 0); continue; }
        if (r == R_ERROR) { sumar(&diag.errores); continue; }
        if (ok)           { sumar(&diag.sin_done); return; }
        sumar(&diag.sin_respuesta);
    }
}

__attribute__((unused))
static void Enviar_Eje_P2P(volatile int16_t *eje, uint8_t seq_base)
{
    static uint8_t buf[BYTES_PKT];
    uint16_t enviadas = 0;
    uint8_t  seq = 0;

    while (enviadas < WIN) {
        uint16_t n = WIN - enviadas;
        if (n > MUESTRAS_POR_PKT) n = MUESTRAS_POR_PKT;

        buf[0] = (uint8_t)(seq_base + seq);
        seq++;
        for (uint16_t i = 0; i < n; i++) {
            int16_t v = eje[enviadas + i];
            buf[1 + i * 2] = (uint8_t)(v & 0xFF);              /* little endian */
            buf[2 + i * 2] = (uint8_t)((v >> 8) & 0xFF);
        }
        Enviar_Paquete_P2P(buf, (uint16_t)(1 + n * 2));
        enviadas += n;
    }
}

static void poner_u16_be(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

static void poner_i32_be(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u >> 24); p[1] = (uint8_t)(u >> 16); p[2] = (uint8_t)(u >> 8); p[3] = (uint8_t)u;
}

/* ====================== Bateria: MAX17048 + PG del BQ24210 ====================== */
static uint8_t max17048_ok = 0;
static uint8_t gps_dormido = 0;        /* 1 = se comprobo que el GPS entro en backup */

static uint16_t max17048_leer(uint8_t reg)
{
    uint8_t b[2];
    I2C2_ReadMulti(MAX17048_ADDR, reg, b, 2);
    return (uint16_t)((b[0] << 8) | b[1]);
}

/* Escribe un registro de 16 bits del MAX17048 (MSB primero). Con limite de espera: si el chip
   no contesta, se rinde en vez de colgar el collar. Devuelve 1 si la escritura termino. */
static uint8_t max17048_escribir(uint8_t reg, uint16_t valor)
{
    const uint8_t datos[3] = { reg, (uint8_t)(valor >> 8), (uint8_t)valor };
    uint32_t espera = 100000;
    while ((I2C2->ISR & I2C_ISR_BUSY) && --espera);
    if (!espera) return 0;
    I2C2->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
    I2C2->CR2 = ((uint32_t)MAX17048_ADDR << 1) | (3U << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    for (uint8_t i = 0; i < 3; i++) {
        espera = 100000;
        while (!(I2C2->ISR & (I2C_ISR_TXIS | I2C_ISR_NACKF)) && --espera);
        if (!espera || (I2C2->ISR & I2C_ISR_NACKF)) break;
        I2C2->TXDR = datos[i];
    }
    espera = 100000;
    while (!(I2C2->ISR & I2C_ISR_STOPF) && --espera);
    uint8_t ok = (uint8_t)(espera && !(I2C2->ISR & I2C_ISR_NACKF));
    I2C2->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
    return ok;
}

/* Deja el MAX17048 hibernando siempre (HIBRT = 0xFFFF). Devuelve 1 si quedo escrito. */
static uint8_t max17048_hibernar(void)
{
    if (!max17048_ok) return 0;
    if (!max17048_escribir(MAX_REG_HIBRT, 0xFFFF)) return 0;
    return (uint8_t)(max17048_leer(MAX_REG_HIBRT) == 0xFFFF);
}

/* 1 = el MAX17048 dice que esta hibernando (MODE.HibStat) */
static uint8_t max17048_hibernando(void)
{
    return (uint8_t)((max17048_leer(MAX_REG_MODE) >> 12) & 1U);
}

/* PIN_SOL se lee como entrada sin pull (el pull-up de 470k esta en la placa) y vuelve a
   analogico para no gastar en STOP2. Nunca se configura como salida. */
static uint8_t hay_sol(void)
{
    RCC->IOPENR  |= RCC_IOPENR_GPIOAEN;
    GPIOA->PUPDR &= ~(3U << (PIN_SOL * 2));
    GPIOA->MODER &= ~(3U << (PIN_SOL * 2));            /* entrada */
    for (volatile uint32_t i = 0; i < 200; i++);       /* ~50 us: se carga la entrada */
    uint8_t sol = (GPIOA->IDR & (1U << PIN_SOL)) ? 0 : 1;   /* PG en bajo = hay sol */
    GPIOA->MODER |=  (3U << (PIN_SOL * 2));            /* analogico */
    return sol;
}

static void Enviar_Bateria_P2P(void)
{
    uint8_t p[9] = { SEQ_BAT };
    uint16_t mv = 0, soc = 0, crate = 0;
    uint8_t hib = 0;

    if (max17048_ok) max17048_ok = I2C2_Slave_Exist(MAX17048_ADDR) ? 1 : 0;
    if (max17048_ok) {
        mv    = (uint16_t)((uint32_t)max17048_leer(MAX_REG_VCELL) * 625U / 8000U);  /* 78.125 uV/LSB */
        soc   = max17048_leer(MAX_REG_SOC);                                        /* 1/256 %      */
        crate = max17048_leer(MAX_REG_CRATE);                                      /* 0.208 %/h    */
#if MAX_HIBERNAR
        /* si el chip se reinicio (bateria muy baja) vuelve a HIBRT de fabrica: se repone */
        if (max17048_leer(MAX_REG_HIBRT) != 0xFFFF) (void)max17048_hibernar();
#endif
        hib = max17048_hibernando();
    }
    poner_u16_be(&p[1], mv);
    poner_u16_be(&p[3], soc);
    poner_u16_be(&p[5], crate);
    /* bit0 sol, bit1 MAX17048 responde, bit2 GPS dormido, bit3 MAX17048 hibernando */
    p[7] = (uint8_t)(hay_sol() | (max17048_ok << 1) | (gps_dormido << 2) | (hib << 3));
    p[8] = diag.captura;
    Enviar_Paquete_P2P(p, sizeof(p));
}

/* 07/12: la aceleracion se leia bien (se vio en el depurador) pero llegaban muestras
 * danadas al final del PRIMER paquete despues de ~40 s sin hablarle al RAK. Antes de
 * mandar se despierta al RAK con "AT" y se espera su OK. */
static void rak_despertar(void)
{
    for (uint8_t i = 0; i < 3; i++) {
        while (uart1_available()) { (void)uart1_read(); }
        rak_escribir("AT");
        if (Leer_Respuesta(OK_MAX_MS, 0) == R_OK) return;
    }
}

#if FORMATO_COMPRIMIDO
/* ---------- aceleracion comprimida + CRC + reenvio de lo que llego mal ---------- */
static volatile int16_t *const ejes_accel[3] = { accel_raw_x, accel_raw_y, accel_raw_z };
static uint8_t  desp_eje[3];
static uint8_t  pkt_eje[CA_MAX_PAQUETES];      /* de que eje y desde que muestra es cada */
static uint16_t pkt_inicio[CA_MAX_PAQUETES];   /* paquete: para rearmarlo igual si lo piden */
static uint8_t  pkt_tx[CA_BYTES_MAX];
static uint8_t  receptor_contesta = 0;         /* 1 = el receptor ya respondio alguna vez */

static uint16_t armar_paquete_num(uint8_t num, uint16_t *siguiente)
{
    uint8_t e = pkt_eje[num];
    return ca_armar_paquete(pkt_tx, ejes_accel[e], WIN, e, diag.captura, num,
                            pkt_inicio[num], desp_eje[e], siguiente);
}

static uint8_t hex_a_byte(char c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
    return 0xFF;
}

/* Escucha la respuesta del receptor. Devuelve cuantos paquetes pide (0 = todo bien)
 * y los deja en lista[], o -1 si no contesto. */
static int16_t esperar_pedido(uint8_t *lista, uint8_t max)
{
    static char linea[200];
    uint8_t  b[CA_MAX_PAQUETES + 8];
    uint16_t n = 0;
    int16_t  r = -1;

    while (uart1_available()) { (void)uart1_read(); }
    rak_escribir("AT+PRECV=" XSTR(VENTANA_NACK_MS));
    uint32_t t0 = millis();
    while ((millis() - t0) < (VENTANA_NACK_MS + 500)) {
        USART1->ICR = USART_ICR_ORECF;
        if (!uart1_available()) continue;
        char c = (char)uart1_read();
        if (c == '\r') continue;
        if (c != '\n') { if (n < sizeof(linea) - 1) linea[n++] = c; continue; }
        linea[n] = '\0';
        n = 0;
        if (strstr(linea, "TIMEOUT")) break;               /* +EVT:RXP2P RECEIVE TIMEOUT */
        if (!strstr(linea, "RXP2P:")) continue;            /* OK, RECEIVE ERROR, etc.    */
        const char *h = strrchr(linea, ':') + 1;
        uint16_t nb = 0;
        while (h[0] && h[1] && nb < sizeof(b)) {
            uint8_t a = hex_a_byte(h[0]), d = hex_a_byte(h[1]);
            if (a > 15 || d > 15) break;
            b[nb++] = (uint8_t)((a << 4) | d);
            h += 2;
        }
        r = ca_leer_nack(b, nb, diag.captura, lista, max);
        if (r >= 0) break;
    }
    rak_escribir("AT+PRECV=0");                            /* deja de escuchar */
    (void)Leer_Respuesta(OK_MAX_MS, 0);
    return r;
}

static void Enviar_Aceleracion_P2P(void)
{
    static uint8_t lista[CA_MAX_PAQUETES];
    uint8_t  n_pkt = 0;
    uint16_t sig;

    for (uint8_t e = 0; e < 3; e++) {
        desp_eje[e] = ca_desplazamiento(ejes_accel[e], WIN);
        uint16_t inicio = 0;
        while (inicio < WIN && n_pkt < CA_MAX_PAQUETES) {
            pkt_eje[n_pkt] = e;
            pkt_inicio[n_pkt] = inicio;
            uint16_t len = armar_paquete_num(n_pkt, &sig);
            Enviar_Paquete_P2P(pkt_tx, len);
            inicio = sig;
            n_pkt++;
        }
    }
    diag.paquetes = n_pkt;

    for (uint8_t ronda = 0; ronda < RONDAS_REENVIO; ronda++) {
        uint16_t len = ca_armar_fin(pkt_tx, diag.captura, n_pkt, ronda);
        Enviar_Paquete_P2P(pkt_tx, len);
        int16_t m = esperar_pedido(lista, sizeof(lista));
        if (m < 0) {                     /* no contesto: receptor viejo o se perdio la respuesta */
            if (!receptor_contesta) break;
            continue;
        }
        receptor_contesta = 1;
        if (m == 0) break;               /* llego todo bien */
        delay_ms(PAUSA_ANTES_REENVIO_MS);
        for (int16_t j = 0; j < m; j++) {
            if (lista[j] >= n_pkt) continue;
            len = armar_paquete_num(lista[j], &sig);
            Enviar_Paquete_P2P(pkt_tx, len);
            sumar(&diag.reenviados);
        }
    }
}
#endif

static void Enviar_Captura_P2P(void)
{
    diag.enviados = diag.reintentos = diag.busy = 0;
    diag.errores = diag.sin_respuesta = diag.sin_done = 0;
    diag.paquetes = diag.reenviados = 0;

    rak_despertar();
#if FORMATO_COMPRIMIDO
    Enviar_Aceleracion_P2P();
#else
    Enviar_Eje_P2P(accel_raw_x, SEQ_RAW_X);
    Enviar_Eje_P2P(accel_raw_y, SEQ_RAW_Y);
    Enviar_Eje_P2P(accel_raw_z, SEQ_RAW_Z);
    diag.paquetes = (uint8_t)(3 * ((WIN + MUESTRAS_POR_PKT - 1) / MUESTRAS_POR_PKT));
#endif

    uint8_t p[10] = { SEQ_DIAG, diag.captura, diag.enviados, diag.reintentos,
                      diag.busy, diag.errores, diag.sin_respuesta, diag.sin_done,
                      diag.paquetes, diag.reenviados };
    Enviar_Paquete_P2P(p, sizeof(p));

    if ((diag.captura % CADA_CAPTURAS_BAT) == 0) Enviar_Bateria_P2P();
    diag.captura++;
}

/* ====================== GPS: Quectel LC86L ====================== */
static void gps_pin_wake_init(void)
{
    RCC->IOPENR  |= RCC_IOPENR_GPIOAEN;
    GPIOA->ODR   &= ~(1U << PIN_GPS_WAKE);              /* en BAJO: si queda en alto no duerme */
    GPIOA->OTYPER &= ~(1U << PIN_GPS_WAKE);
    GPIOA->PUPDR &= ~(3U << (PIN_GPS_WAKE * 2));
    GPIOA->MODER &= ~(3U << (PIN_GPS_WAKE * 2));
    GPIOA->MODER |=  (1U << (PIN_GPS_WAKE * 2));       /* salida push-pull */
}

/* Manda "$<cuerpo>*CS\r\n" calculando el checksum NMEA */
static void gps_pmtk(const char *cuerpo)
{
    uint8_t cs = 0;
    for (const char *p = cuerpo; *p; p++) cs ^= (uint8_t)*p;
    char cola[6];
    snprintf(cola, sizeof(cola), "*%02X\r\n", cs);
    max_uart2_write('$');
    max_uart2_write_str(cuerpo);
    max_uart2_write_str(cola);
    while (!(USART2->ISR & USART_ISR_TC));
}

/* Espera el inicio de una frase NMEA ('$') o se rinde a los timeout_ms. Solo cuenta '$': cuando el
   LC86L entra en backup su TXD puede dejar basura o ceros en la linea, y eso no es "hablar". */
static uint8_t gps_espera_dato(uint32_t timeout_ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < timeout_ms) {
        max_uart2_check_errors();
        if (max_uart2_available() && max_uart2_read() == '$') return 1;
    }
    return 0;
}

/* Saca al LC86L del backup: WAKE_UP en alto hasta que vuelve a hablar, y luego en bajo.
   Despues le pide solo la frase GGA (lo demas no se usa). Devuelve 1 si respondio. */
static uint8_t gps_despertar(void)
{
    max_uart2_init();
    GPIOA->ODR |= (1U << PIN_GPS_WAKE);
    uint8_t ok = gps_espera_dato(2000);
    GPIOA->ODR &= ~(1U << PIN_GPS_WAKE);
    if (ok) {
        delay_ms(1000);                       /* recien despierto puede ignorar comandos */
        gps_pmtk("PMTK314,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0");   /* solo GGA, 1 por segundo */
    }
    return ok;
}

/* Backup: ~6 uA con V_BCKP alimentado (conserva efemerides: el siguiente arranque es en caliente).
   Se COMPRUEBA que se durmio: si en 1.5 s no sale ninguna frase NMEA (salen 1 por segundo), esta en
   backup; si sigue hablando se repite el comando (hasta 3 veces). Si el GPS se queda despierto gasta
   ~25 mA todo el tiempo. El resultado va en el paquete de bateria (bit2) y en el de arranque (bit3). */
static uint8_t gps_dormir(void)
{
    GPIOA->ODR &= ~(1U << PIN_GPS_WAKE);
    gps_dormido = 0;
    for (uint8_t intento = 0; intento < 3 && !gps_dormido; intento++) {
        gps_pmtk("PMTK225,4");
        delay_ms(300);
        while (max_uart2_available()) (void)max_uart2_read();     /* lo que ya venia en camino */
        max_uart2_check_errors();
        gps_dormido = gps_espera_dato(1500) ? 0 : 1;
    }
    USART2->CR1  &= ~USART_CR1_UE;
    RCC->APBENR1 &= ~RCC_APBENR1_USART2EN;
    GPIOA->MODER |=  (3U << (2*2)) | (3U << (3*2));   /* PA2 y PA3 analogicos (ver uarts_off) */
    return gps_dormido;
}

typedef struct {
    uint8_t fix, sat, hdop10;
    int32_t lat, lon;           /* grados x 1e6 */
} gga_t;

static uint8_t es_digito(char c) { return (uint8_t)(c >= '0' && c <= '9'); }

/* "ddmm.mmmm" (lat, gdig = 2) o "dddmm.mmmm" (lon, gdig = 3) -> grados x 1e6, sin float */
static uint8_t nmea_a_micro(const char *c, uint8_t gdig, int32_t *out)
{
    int32_t grados = 0;
    uint32_t min_e = 0, frac = 0, escala = 1000000U;
    for (uint8_t i = 0; i < gdig; i++, c++) {
        if (!es_digito(*c)) return 0;
        grados = grados * 10 + (*c - '0');
    }
    for (uint8_t i = 0; i < 2; i++, c++) {
        if (!es_digito(*c)) return 0;
        min_e = min_e * 10 + (uint32_t)(*c - '0');
    }
    if (*c == '.') {
        c++;
        while (es_digito(*c) && escala > 1) { escala /= 10; frac += (uint32_t)(*c - '0') * escala; c++; }
    }
    uint32_t min_micro = min_e * 1000000U + frac;       /* minutos x 1e6 (< 60e6) */
    *out = grados * 1000000 + (int32_t)(min_micro / 60U);
    return 1;
}

/* Lee una frase $xxGGA ya completa (sin \r\n). Devuelve 1 si es GGA con checksum correcto. */
static uint8_t parse_gga(char *s, gga_t *g)
{
    if (s[0] != '$' || strncmp(&s[3], "GGA,", 4) != 0) return 0;
    uint8_t cs = 0;
    char *p = s + 1;
    while (*p && *p != '*') cs ^= (uint8_t)*p++;
    if (*p != '*') return 0;
    uint8_t rx = 0;
    for (uint8_t i = 1; i <= 2; i++) {
        char h = p[i];
        uint8_t v = es_digito(h) ? (uint8_t)(h - '0') : (h >= 'A' && h <= 'F') ? (uint8_t)(h - 'A' + 10) : 0xFF;
        if (v == 0xFF) return 0;
        rx = (uint8_t)((rx << 4) | v);
    }
    if (rx != cs) return 0;
    *p = '\0';

    char *campo[15] = { 0 };
    uint8_t n = 0;
    campo[n++] = s;
    for (char *q = s; *q && n < 15; q++)
        if (*q == ',') { *q = '\0'; campo[n++] = q + 1; }
    if (n < 9) return 0;

    g->fix = (uint8_t)(campo[6][0] >= '1' && campo[6][0] <= '5' && campo[6][0] != '3');
    g->sat = 0;
    for (char *q = campo[7]; es_digito(*q); q++) g->sat = (uint8_t)(g->sat * 10 + (*q - '0'));

    /* HDOP "1.23" -> 12 */
    g->hdop10 = 255;
    if (es_digito(campo[8][0])) {
        uint32_t e = 0, d = 0;
        char *q = campo[8];
        while (es_digito(*q)) { e = e * 10 + (uint32_t)(*q - '0'); q++; }
        if (*q == '.' && es_digito(q[1])) d = (uint32_t)(q[1] - '0');
        uint32_t h = e * 10 + d;
        g->hdop10 = (uint8_t)(h > 254 ? 254 : h);
    }

    if (g->fix) {
        int32_t lat, lon;
        if (!nmea_a_micro(campo[2], 2, &lat) || !nmea_a_micro(campo[4], 3, &lon)) { g->fix = 0; return 1; }
        if (campo[3][0] == 'S') lat = -lat;
        if (campo[5][0] == 'W') lon = -lon;
        g->lat = lat;
        g->lon = lon;
    }
    return 1;
}

static uint8_t gps_primera_vez = 1;

static void Enviar_GPS_P2P(void)
{
    gga_t g = { 0 }, mejor = { 0 };
    uint8_t p[13];
    uint16_t seg_fix = 0xFFFF;
    uint32_t timeout = gps_primera_vez ? GPS_TIMEOUT_1RO_MS : GPS_TIMEOUT_MS;
    gps_primera_vez = 0;

    uint32_t t0 = millis(), t_fix = 0;
    uint8_t ultimo_sat = 0;
    if (gps_despertar()) {
        static char linea[100];
        uint8_t n = 0, capturando = 0;

        while ((millis() - t0) < timeout) {
            max_uart2_check_errors();
            if (!max_uart2_available()) continue;
            char c = max_uart2_read();
            if (c == '$') { n = 0; capturando = 1; }
            if (!capturando) continue;
            if (c == '\r' || c == '\n') {
                linea[n] = '\0';
                capturando = 0;
                if (!parse_gga(linea, &g)) continue;
                ultimo_sat = g.sat;
                if (!g.fix) continue;
                if (!mejor.fix) t_fix = millis();
                mejor = g;
                if ((g.sat >= 4 && g.hdop10 <= GPS_HDOP_MAX_X10) ||
                    (millis() - t_fix) >= GPS_ESPERA_MEJOR_MS) break;
            } else if (n < sizeof(linea) - 1) {
                linea[n++] = c;
            } else {
                capturando = 0;                       /* linea demasiado larga: se descarta */
            }
        }
    }
    (void)gps_dormir();

    if (mejor.fix) {
        uint32_t s = (millis() - t0 + 500U) / 1000U;
        seg_fix = (uint16_t)(s > 0xFFFE ? 0xFFFE : s);
    }
    p[0] = SEQ_GPS;
    poner_i32_be(&p[1], mejor.fix ? mejor.lat : GPS_NO_FIX);
    poner_i32_be(&p[5], mejor.fix ? mejor.lon : GPS_NO_FIX);
    p[9]  = mejor.fix ? (mejor.sat ? mejor.sat : 1) : ultimo_sat;
    poner_u16_be(&p[10], seg_fix);
    p[12] = mejor.fix ? mejor.hdop10 : 255;
    Enviar_Paquete_P2P(p, sizeof(p));
}

/* Al encender el LC86L esta en modo normal: se comprueba que habla, se configura y se duerme */
static uint8_t gps_arranque(void)
{
    gps_pin_wake_init();
    max_uart2_init();
    uint8_t ok = gps_espera_dato(3000);
    if (!ok) ok = gps_despertar();          /* quiza ya estaba en backup (V_BCKP con bateria) */
    if (ok) {
        delay_ms(1000);                         /* que termine de arrancar antes de darle comandos */
        gps_pmtk("PMTK314,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0");
#if GPS_SOLO_GPS
        delay_ms(100);
        gps_pmtk("PMTK353,1,0,0,0,0");
#endif
        delay_ms(100);
    }
    (void)gps_dormir();
    return ok;
}

/* ====================== RAK3172 en P2P ====================== */
static void rak_configurar_p2p(void)
{
#if CONFIGURAR_RAK
    rak_escribir("AT+NWM=0");                /* si estaba en LoRaWAN cambia a P2P y se reinicia */
    delay_ms(2500);
    while (uart1_available()) { (void)uart1_read(); }
    rak_escribir("AT+PRECV=0");              /* por si estaba escuchando */
    (void)Leer_Respuesta(300, 0);
    rak_escribir(RAK_P2P_CFG);
    (void)Leer_Respuesta(500, 0);
#endif
}

#if PRUEBA_CONSUMO
/* ====================== Prueba de consumo por etapas ======================
 * Cada etapa dura PRUEBA_SEG segundos y la anuncia por radio con un texto que el receptor muestra
 * ("PRUEBA E3 ..."). Durante la etapa se mide con el multimetro en J6. Cada etapa APAGA una cosa
 * MAS que la anterior, asi que la diferencia entre dos etapas es lo que gastaba esa cosa.
 * El ciclo se repite para poder medir varias veces. */

/* Cambia el periodo del despertador del RTC (1 = cada segundo, como en el collar normal) */
static void rtc_cada(uint32_t seg)
{
    RTC->WPR = 0xCA;
    RTC->WPR = 0x53;
    RTC->CR &= ~RTC_CR_WUTE;
    while (!(RTC->ICSR & RTC_ICSR_WUTWF));
    RTC->WUTR = seg - 1U;
    RTC->SCR  = RTC_SCR_CWUTF;
    RTC->CR  |= RTC_CR_WUTE;
    RTC->WPR  = 0xFF;
}

/* Manda un texto por radio (el receptor lo muestra entre comillas) y apaga los UART */
static void prueba_anunciar(const char *txt)
{
    static uint8_t buf[64];
    uint16_t n = 0;
    while (txt[n] && n < sizeof(buf) - 1) { buf[n] = (uint8_t)txt[n]; n++; }
    if (n & 1U) buf[n++] = ' ';          /* el receptor solo toma como texto los de largo par */
    uart1_init();
    delay_ms(25);
    rak_despertar();
    Enviar_Paquete_P2P(buf, n);
    uarts_off();
}

/* STOP2 durante seg segundos SIN despertar en medio */
static void prueba_dormir(uint32_t seg)
{
    rtc_cada(seg);
    Enter_STOP2();
    SystemClock_Config_Internal();
    systick_init_1ms();
}

/* Como el collar normal: STOP2 y cada 1 s despierta a vaciar el FIFO del acelerometro */
static void prueba_como_collar(uint32_t seg)
{
    rtc_cada(1);
    LIS2DW12_FlushFifo();
    widx = 0;
    for (uint32_t i = 0; i < seg; i++) {
        Enter_STOP2();
        SystemClock_Config_Internal();
        LeerFIFO_y_acumular();
        if (widx >= WIN) widx = 0;
    }
    systick_init_1ms();
}

/* Lee DBGMCU->CR (solo lee: no cambia nada). Bit1 = DBG_STOP: si esta en 1, el STOP2 no es real */
static uint32_t leer_dbgmcu(void)
{
    uint32_t antes = RCC->DBGCFGR & RCC_DBGCFGR_DBGEN;
    RCC->DBGCFGR |= RCC_DBGCFGR_DBGEN;
    uint32_t v = DBGMCU->CR;
    if (!antes) RCC->DBGCFGR &= ~RCC_DBGCFGR_DBGEN;
    return v;
}

/* Standby durante seg segundos; lo despierta el RTC y el micro arranca de cero (no vuelve).
   En Standby los pines quedan sueltos: se fijan con las resistencias del PWR (APC):
   PA4 (FORCE_ON del GPS) abajo para que el GPS siga en backup, PA9 (RX del RAK) arriba. */
static void prueba_standby(uint32_t seg)
{
    rtc_cada(seg);
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;

    PWR->PUCRA = PWR_PUCRA_PU9;
    PWR->PDCRA = PWR_PDCRA_PD4;
    PWR->CR3  |= PWR_CR3_APC | PWR_CR3_EIWUL;

    RTC->WPR = 0xCA;
    RTC->WPR = 0x53;
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->WPR = 0xFF;
    PWR->SCR = PWR_SCR_CWUF1 | PWR_SCR_CWUF2 | PWR_SCR_CWUF3 | PWR_SCR_CWUF4 | PWR_SCR_CWUF5 | PWR_SCR_CSBF;

    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_LPMS) | (3U << PWR_CR1_LPMS_Pos);   /* 011 = Standby */
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __DSB();
    __WFI();
    while (1);                                   /* no deberia llegar aqui */
}

static void prueba_consumo(void)
{
    char t[64];
    /* si venimos de la etapa E7 (Standby), quitar las resistencias del PWR que se pusieron ahi */
    PWR->CR3  &= ~PWR_CR3_APC;
    PWR->PUCRA = 0;
    PWR->PDCRA = 0;
    for (uint8_t ciclo = 1; ; ciclo++) {
        snprintf(t, sizeof(t), "PRUEBA ciclo %u: DBGMCU=%lX (bit1=1: depuracion en STOP)",
                 ciclo, (unsigned long)leer_dbgmcu());
        prueba_anunciar(t);

        prueba_anunciar("PRUEBA E1: como el collar (lee FIFO cada 1 s)");
        prueba_como_collar(PRUEBA_SEG);

        prueba_anunciar("PRUEBA E2: sin despertar cada 1 s");
        prueba_dormir(PRUEBA_SEG);

        prueba_anunciar("PRUEBA E3: + acelerometro apagado");
        LIS2DW12_SetPowerDown();
        prueba_dormir(PRUEBA_SEG);

        prueba_anunciar("PRUEBA E4: + RAK con AT+SLEEP");
        uart1_init();
        delay_ms(25);
        rak_escribir("AT+SLEEP");
        (void)Leer_Respuesta(OK_MAX_MS, 0);
        uarts_off();
        prueba_dormir(PRUEBA_SEG);

        prueba_anunciar("PRUEBA E5: + I2C apagado (PB3 PB4 analogicos)");
        I2C2->CR1 &= ~I2C_CR1_PE;
        RCC->APBENR1 &= ~RCC_APBENR1_I2C2EN;
        GPIOB->PUPDR &= ~((3U << (3 * 2)) | (3U << (4 * 2)));
        GPIOB->MODER |=  (3U << (3 * 2)) | (3U << (4 * 2));
        prueba_dormir(PRUEBA_SEG);

        prueba_anunciar("PRUEBA E6: + PA9 (TX al RAK) analogico");
        GPIOA->MODER |= (3U << (9 * 2));
        prueba_dormir(PRUEBA_SEG);

        /* E7: el STM32 en STANDBY (casi todo el micro apagado, < 1 uA). Si la corriente cae mucho,
           lo que gastaba era el STM32; si sigue igual, es el GPS (es lo unico que queda).
           Al salir el micro se REINICIA: manda "Hola" y empieza otro ciclo. */
        prueba_anunciar("PRUEBA E7: STM32 en STANDBY (luego se reinicia y manda Hola)");
        prueba_standby(PRUEBA_SEG);
    }
}
#endif

/* ====================== Programa principal ====================== */
int main(void)
{
    SystemClock_Config_Internal();
    systick_init_1ms();
    I2C2_Init();
    MAX17048_Init();
    max17048_ok = I2C2_Slave_Exist(MAX17048_ADDR) ? 1 : 0;
    /* MAX17048_Sleep() QUITADO: dormido, el MAX17048 deja de medir y la bateria no cambiaria nunca.
       En su lugar, hibernacion forzada: sigue midiendo cada 45 s con ~3 uA. */
#if MAX_HIBERNAR
    (void)max17048_hibernar();
#endif

    LIS2DW12_InitLowPower();

    /* GPS LC86L: comprueba que responde, le pide solo GGA y lo deja dormido (backup) */
    (void)gps_arranque();

    uart1_init();
    rak_configurar_p2p();                           /* no hace nada con CONFIGURAR_RAK 0 */

    rak_send_command("AT+PSEND=486F6C61");          /* "Hola": el collar arranco */
    delay_ms(100);
    uarts_off();

    RTC_Config_Wakeup_LSI(0);                       /* 1 Hz permanente */

    uint32_t t_gps = g_seg - PERIODO_GPS_S;         /* el primer GPS sale tras la 1ra captura */

#if PRUEBA_CONSUMO
    prueba_consumo();                               /* no vuelve */
#endif

    while (1) {

        /* ============ 1. CAPTURA: 1024 muestras durmiendo en STOP2 ============ */
        LIS2DW12_FlushFifo();
        widx = 0;  win_lista = 0;  g_tick = 0;
        SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;

        while (!win_lista)
        {
            Enter_STOP2();
            SystemClock_Config_Internal();
            LeerFIFO_y_acumular();
        }

        systick_init_1ms();

        /* ============ 2. ENVIO: X, Y, Z (27 paquetes) + diagnostico + bateria ============ */
        uart1_init();
        delay_ms(25);
        Enviar_Captura_P2P();                       /* incluye la bateria (SEQ 201) al final */

        /* ============ 3. CADA 10 MIN: POSICION GPS (SEQ 200) ============ */
        if ((uint32_t)(g_seg - t_gps) >= PERIODO_GPS_S) {
            Enviar_GPS_P2P();
            t_gps = g_seg;
        }
        uarts_off();
    }
}
