#include "stm32u0xx.h"
#include "UART.h"
/**
 * @brief Inicializa el USART1 sin interrupciones.
 * @param periph_clk Frecuencia del reloj del periférico (ej. 16000000)
 */

#include "stm32u0xx.h"
#include <string.h>   // memset, strstr
#include <stdlib.h>   // atoi, strtol

#define RAK_RESP_LEN  128
void uart1_gpio_config(void){

	//CONFIGURACION DE RELOJS DEL GPIOA (PA9_PA10)
	RCC->IOPENR  |= RCC_IOPENR_GPIOAEN;
	//HABILITAMOS LA FUNCION ALTERNATIVA
	GPIOA->MODER &=~(GPIO_MODER_MODE9|GPIO_MODER_MODE10);
	GPIOA->MODER |=(GPIO_MODER_MODE9_1|GPIO_MODER_MODE10_1);

	//CONFIGURACION PUSH PULL, PULL UO, HIGH SPEED
	GPIOA->OTYPER &= ~(GPIO_OTYPER_OT9|GPIO_OTYPER_OT10);
	GPIOA->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED9|GPIO_OSPEEDR_OSPEED10);
	GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD9|GPIO_PUPDR_PUPD10);

	//CONFIGURACION FUNCION ALTERNA F7 PARA LOS PINES PA9 Y PA10
	GPIOA->AFR[1]&=~(GPIO_AFRH_AFSEL9|GPIO_AFRH_AFSEL10);
	GPIOA->AFR[1]|=GPIO_AFRH_AFSEL9_2|GPIO_AFRH_AFSEL9_1|GPIO_AFRH_AFSEL9_0;
	GPIOA->AFR[1]|=GPIO_AFRH_AFSEL10_2|GPIO_AFRH_AFSEL10_1|GPIO_AFRH_AFSEL10_0;


}


void uart1_init(void)
{

	uart1_gpio_config();
	// Reloj puerto A

	RCC->APBENR2 |= RCC_APBENR2_USART1EN;   // Reloj USART1
    // CONFIGURAMOS LOS BAUDIOS
	//BRR=16000000/115200
    USART1->BRR = 139;    //
    //COFNIGURACION DE 8 BITS DE DATOS
    USART1->CR1&=~(USART_CR1_M);
    //CONFIGRUACION NO PARIADAD
    USART1->CR1&=~(USART_CR1_PCE);
    //CONFIGURACION DE 1 BIT DE PARADA
    USART1->CR2&=~(USART_CR2_STOP);
    //DESHABILIACION DE FLOW CONTROL
    USART1->CR3&=~(USART_CR3_CTSE|USART_CR3_RTSE);
    //MODO FULL DUBLEX
    USART1->CR3&=~(USART_CR3_HDSEL);
    //HABILITAMOS TRANSMISION Y RECEPCION
    USART1->CR1|=(USART_CR1_TE|USART_CR1_RE);
    //HABILITAMOS USART
    USART1->CR1|=USART_CR1_UE;


}

void uart1_write(char c)
{
	while (!(USART1->ISR & USART_ISR_TXE_TXFNF));
    USART1->TDR = c;
}

void uart1_write_str(const char *s)
{
    while (*s) uart1_write(*s++);
}

int uart1_available(void)
{
    return (USART1->ISR & USART_ISR_RXNE_RXFNE) ? 1 : 0;
}

char uart1_read(void)
{
    while (!uart1_available());
    return (char)(USART1->RDR & 0xFF);
}

void uart1_check_errors(void)
{
    if (USART1->ISR & USART_ISR_ORE) {
        USART1->ICR |= USART_ICR_ORECF;
    }
}

void rak_send_command(const char *cmd)
{
    uart1_write_str(cmd);
    uart1_write_str("\r\n");
}

extern uint32_t millis(void);

int rak_read_response(char *buffer, uint16_t max_len, uint32_t timeout_ms)
{
    uint16_t i = 0;
    memset(buffer, 0, max_len);

    uint32_t t_start = millis();

    while ((millis() - t_start) < timeout_ms)
    {
        if (uart1_available())
        {
            char c = uart1_read();
            if (i < max_len - 1) buffer[i++] = c;
        }
        uart1_check_errors();

        // ✅ Espera que la línea RX esté completa (termina en \n)
        char *rx_pos = strstr(buffer, "+EVT:RX");
        if (rx_pos != NULL && strchr(rx_pos, '\n') != NULL) break;

        if (strstr(buffer, "+EVT:TX_TIMEOUT") != NULL) break;
    }

    buffer[i] = '\0';
    return (strstr(buffer, "+EVT:RX") != NULL);
}


uint8_t rak_send_and_read(const char *cmd, char *response, uint16_t timeout_ms)
{
    memset(response, 0, RAK_RESP_LEN);
    rak_send_command(cmd);

    uint32_t t0 = millis();
    uint16_t i  = 0;

    while ((millis() - t0) < timeout_ms && i < (RAK_RESP_LEN - 1)) {
        if (uart1_available()) {
            response[i++] = uart1_read();
            response[i]   = '\0';

            if (strstr(response, "OK"))    return 1;
            if (strstr(response, "ERROR")) return 0;
        }
        uart1_check_errors();
    }
    return 0;
}

uint8_t parse_downlink_rak(const char *response,
                            uint8_t *out_buf, uint8_t *out_port)
{
    const char *p = strstr(response, "+EVT:RX");
    if (!p) return 0;
    uint8_t colons = 0;
    while (*p && colons < 5) { if (*p == ':') colons++; p++; }
    if (!*p) return 0;
    *out_port = (uint8_t)atoi(p);
    colons = 0;
    while (*p && colons < 1) { if (*p == ':') colons++; p++; }
    if (!*p) return 0;
    uint8_t count = 0;
    while (p[0] && p[1] && p[0] != '\r' && p[0] != '\n' && count < 16) {
        char byte_str[3] = { p[0], p[1], '\0' };
        out_buf[count++] = (uint8_t)strtol(byte_str, NULL, 16);
        p += 2;
    }
    return count;
}

static uint8_t rak_wait_tx_done(uint32_t timeout_ms)
{
    char resp[128];
    memset(resp, 0, sizeof(resp));
    uint32_t t0 = millis();
    uint16_t i = 0;

    while ((millis() - t0) < timeout_ms && i < sizeof(resp) - 1) {
        if (uart1_available()) {
            resp[i++] = uart1_read();
            resp[i] = '\0';
            /* el RAK3172 emite alguno de estos al terminar */
            if (strstr(resp, "SEND_CONFIRMED_OK"))   return 1;
            if (strstr(resp, "TX_DONE"))             return 1;
            if (strstr(resp, "SEND_CONFIRMED_FAILED")) return 0;
        }
        uart1_check_errors();
    }
    return 0;   /* timeout */
}
