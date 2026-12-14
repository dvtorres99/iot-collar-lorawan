/*
 * SPI2.c
 *
 *  Created on: 11 may. 2026
 *      Author: Domingo Torres
 */


#include "SPI1.h"



void Config_Pins(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;

    // SPI: PA5, PA6, PA7
    GPIOA->MODER &= ~(GPIO_MODER_MODE5 | GPIO_MODER_MODE6 | GPIO_MODER_MODE7);
    GPIOA->MODER |=  (GPIO_MODER_MODE5_1 | GPIO_MODER_MODE6_1 | GPIO_MODER_MODE7_1);
    GPIOA->AFR[0] &= ~(GPIO_AFRL_AFSEL5 | GPIO_AFRL_AFSEL6 | GPIO_AFRL_AFSEL7);
    GPIOA->AFR[0] |=  (5 << GPIO_AFRL_AFSEL5_Pos) |
                      (5 << GPIO_AFRL_AFSEL6_Pos) |
                      (5 << GPIO_AFRL_AFSEL7_Pos);
    GPIOA->OTYPER  &= ~(GPIO_OTYPER_OT5 | GPIO_OTYPER_OT6 | GPIO_OTYPER_OT7);
    GPIOA->PUPDR   &= ~(GPIO_PUPDR_PUPD5 | GPIO_PUPDR_PUPD6 | GPIO_PUPDR_PUPD7);
    GPIOA->OSPEEDR |=  (GPIO_OSPEEDR_OSPEED5 | GPIO_OSPEEDR_OSPEED6 | GPIO_OSPEEDR_OSPEED7);

    // CS: PA4 salida
    GPIOA->MODER &= ~(GPIO_MODER_MODE4);
    GPIOA->MODER |=   GPIO_MODER_MODE4_0;
    GPIOA->OSPEEDR |= GPIO_OSPEEDR_OSPEED4;
    GPIOA->ODR |= (1 << 4); // CS HIGH

    // ✅ DRDY: PA8 entrada con pull-up
    GPIOA->MODER &= ~(3U << (8 * 2));  // Input (00)
    GPIOA->PUPDR &= ~(3U << (8 * 2));
    GPIOA->PUPDR |=  (1U << (8 * 2));  // Pull-up
}

	void SPI1_Int(void){

		Config_Pins();

		RCC->APBENR2|= RCC_APBENR2_SPI1EN;

		SPI1->CR1 &= ~SPI_CR1_BR;
		SPI1->CR1 |=  SPI_CR1_BR_2 | SPI_CR1_BR_1 | SPI_CR1_BR_0;

		SPI1->CR1 &= ~(SPI_CR1_SPE);

		SPI1->CR1|=(SPI_CR1_CPHA); //por el MAX

		SPI1->CR1&=~(SPI_CR1_CPOL);



		SPI1->CR1|=SPI_CR1_MSTR;

		SPI1->CR1&=~(SPI_CR1_LSBFIRST);

		SPI1->CR2 &= ~(SPI_CR2_DS);
		SPI1->CR2 |= (7 << SPI_CR2_DS_Pos);

		SPI1->CR2 |= SPI_CR2_FRXTH;

		SPI1->CR1&=~(SPI_CR1_RXONLY);

		SPI1->CR1|=(SPI_CR1_SSI|SPI_CR1_SSM);

		SPI1->CR1|=SPI_CR1_SPE;

		uint32_t temp=SPI1->SR;
		(void)temp;
		(void)SPI1->DR;
		(void)SPI1->SR;
		GPIOA->MODER &= ~(3U << (8 * 2));  // Input
		GPIOA->PUPDR &= ~(3U << (8 * 2));
		GPIOA->PUPDR |=  (1U << (8 * 2));  // Pull-up
	}


	uint8_t SPI1_Transfer(uint8_t data)
	{
	    // 1. Si hubo un error de desbordamiento (Overrun) previo, lo limpiamos de forma segura
	    if (SPI1->SR & SPI_SR_OVR) {
	        volatile uint8_t temp_dr = *((__IO uint8_t *)&SPI1->DR);
	        volatile uint32_t temp_sr = SPI1->SR;
	        (void)temp_dr;
	        (void)temp_sr;
	    }

	    // 2. Forzar al compilador a escribir estrictamente 8 bits en el FIFO
	    *((__IO uint8_t *)&SPI1->DR) = data;

	    // 3. Esperar hasta que el FIFO de recepción tenga al menos 1 byte listo
	    while (!(SPI1->SR & SPI_SR_RXNE));

	    // 4. Forzar al compilador a leer estrictamente 8 bits del FIFO para avanzar al siguiente byte
	    return *((__IO uint8_t *)&SPI1->DR);
	}

	void ADS1220_WriteRegister(uint8_t reg, uint8_t value) {
	    GPIOA->ODR &= ~(1 << 4); // CS LOW
	    SPI1_Transfer(0x40 | (reg << 2)); // Comando WREG
	    SPI1_Transfer(value);
	    GPIOA->ODR |= (1 << 4);  // CS HIGH
	    for (volatile int i = 0; i < 2000; i++); // Pequeña pausa
	}
	void ADS1220_Init(void)
	{
	    // 1. Reset físico del chip vía software
	    GPIOA->ODR &= ~(1 << 4);
	    SPI1_Transfer(0x06);
	    GPIOA->ODR |= (1 << 4);
	    for (volatile int i = 0; i < 200000; i++); // Espera a que el chip despierte

	    // 2. REG 0: Configuración de entradas y Ganancia
	    // 0x57 = Entradas AIN1(+) y AIN2(-), PGA ON, Ganancia 128
	    ADS1220_WriteRegister(0, 0x3E);

	    // 3. REG 1: Velocidad y Modo
	    // 0x0B = 20 SPS, Modo Normal, Conversión Continua (Bit CM=1)
	    ADS1220_WriteRegister(1, 0x04);

	    // 4. REG 2: Referencia de Voltaje
	    // 0x50 = Referencia externa ratiométrica en REFP1 y REFN1 (tus pines E+ y E-)
	    ADS1220_WriteRegister(2, 0x98);

	    // 5. REG 3: Configuración adicional
	    // 0x00 = Desactiva IDACs y otras funciones extra
	    ADS1220_WriteRegister(3, 0x00);

	    // 6. COMANDO START (Crítico para que el pin DRDY empiece a trabajar)
	    GPIOA->ODR &= ~(1 << 4);
	    SPI1_Transfer(0x08);
	    GPIOA->ODR |= (1 << 4);

	    // Espera final para que la primera conversión se complete
	    for (volatile int i = 0; i < 500000; i++);
	}
	int32_t ADS1220_ReadRaw(void)
	{
	    uint8_t b1, b2, b3;
	    // COMENTA TODO EL BLOQUE DEL TIMEOUT Y DRDY
	    // while ((GPIOA->IDR & (1U << 8)) && --timeout);

	    // Simplemente espera un tiempo fijo (equivalente a 20SPS con margen)
	    for (volatile int i = 0; i < 500000; i++);

	    GPIOA->ODR &= ~(1 << 4);
	    SPI1_Transfer(0x10);
	    b1 = SPI1_Transfer(0xFF);
	    b2 = SPI1_Transfer(0xFF);
	    b3 = SPI1_Transfer(0xFF);
	    while (SPI1->SR & SPI_SR_BSY);
	    GPIOA->ODR |= (1 << 4);

	    int32_t value = ((int32_t)b1 << 16) | ((int32_t)b2 << 8) | (int32_t)b3;
	    if (value & 0x800000) value |= 0xFF000000;
	    return value;
	}
	float ADS1220_ReadVoltage(void)
	{
	    int32_t raw;
	    float voltage;
	    raw = ADS1220_ReadRaw();
	    voltage = ((float)raw / 8388608.0f) * 3.2f;
	    return voltage;
	}
