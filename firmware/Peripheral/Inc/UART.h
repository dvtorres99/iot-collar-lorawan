/*
 * UART.h
 *
 *  Created on: 23 abr. 2026
 *      Author: Domingo Torres
 */

#ifndef INC_UART_H_
#define INC_UART_H_


void uart1_init (void);
void uart1_write(char c);
void uart1_write_str(const char *s);
int uart1_available(void);
char uart1_read(void);
void uart1_check_errors(void);
void rak_send_command(const char *cmd);
int rak_read_response(char *buffer, uint16_t max_len, uint32_t timeout_val);
uint8_t rak_send_and_read(const char *cmd, char *response, uint16_t timeout_ms);
uint8_t parse_downlink_rak(const char *response,uint8_t *out_buf, uint8_t *out_port);

#endif /* INC_UART_H_ */
