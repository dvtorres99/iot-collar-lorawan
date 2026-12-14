# Firmware del collar (STM32U073CBT6)

Documento técnico del firmware del nodo collar: arquitectura, módulos, formato de las tramas, manejo de energía y cómo
compilarlo. Proyecto de **STM32CubeIDE**, escrito en C **a nivel de registros** (sin HAL), con CMSIS-DSP para la FFT.

## Qué hace

Cada ciclo de captura:

1. **Adquisición:** el acelerómetro LIS2DW12 muestrea los 3 ejes a **25 Hz** y guarda las muestras en su FIFO. El
   microcontrolador duerme en **STOP2** y despierta cada segundo (RTC) para vaciar el FIFO, hasta juntar
   **1024 muestras por eje** (40,96 s).
2. **Procesamiento:** FFT real Q15 de 1024 puntos por eje con CMSIS-DSP (`arm_rfft_q15` + `arm_cmplx_mag_q15`),
   resolución de 0,0244 Hz y 512 *bins*. Tarda 112 ms a 16 MHz. Los módulos de envío del espectro están en
   `Peripheral/`; el `main.c` de esta versión transmite la captura cruda para analizarla en la PC.
3. **Transmisión LoRa P2P** por el RAK3172 (comandos AT por UART):
   - componentes de aceleración X, Y, Z (cruda o comprimida sin pérdida con CRC-16 y reenvío de lo que falte);
   - espectro FFT de los 3 ejes, completo o solo los picos dominantes;
   - posición GPS cada 10 minutos;
   - estado de la batería (voltaje, % de carga, si hay sol).
4. **Reposo:** apaga UARTs, deja el GPS en *backup*, el *fuel gauge* en hibernación y el MCU en STOP2.
   Consumo medido en reposo con adquisición: **57 µA**.

## Organización

| Carpeta / archivo | Contenido |
|---|---|
| `Core/Src/main.c` | Lazo principal: captura, envío por LoRa P2P, GPS, batería, ciclo de bajo consumo y prueba de consumo por etapas |
| `Core/Src/codec_accel.c` | Compresión sin pérdida de la aceleración, CRC-16 y protocolo de reenvío (NACK) |
| `Peripheral/Src/LIS2DW12.c` | Driver del acelerómetro: configuración, FIFO, modos de bajo consumo |
| `Peripheral/Src/MAXM10S.c` | Driver del GPS por USART2: lectura NMEA (GGA), modos normal, *power save* y *backup* |
| `Peripheral/Src/MAX17048.c` | Driver del *fuel gauge* por I²C: voltaje, % de carga, hibernación |
| `Peripheral/Src/payload_tx_fft.c` | Envío del espectro FFT de los 3 ejes, fragmentado y escalado a 8 bits |
| `Peripheral/Src/payload_tx.c` | Envío de la FFT por fragmentos y detección de picos con umbral adaptativo |
| `Peripheral/Src/payload_tx_raw.c` | Envío de las componentes de aceleración crudas por eje, con estadísticas |
| `Peripheral/Src/rak_p2p_send.c` | Configuración P2P del RAK3172 y envío de aceleración y espectro |
| `Peripheral/Src/ULTRALOWMODE.c` | RTC con LSI, *wake-up timer* y entrada a STOP2 |
| `Peripheral/Src/UART.c`, `I2C2.c`, `TIM2.c`, `Clock_config.c` | Periféricos a nivel de registros |
| `Middlewares/CMSIS_DSP` | Biblioteca CMSIS-DSP (FFT Q15) |

## Pines

| Pin | Función |
|---|---|
| PA2 / PA3 | USART2: TX y RX del GPS |
| PA4 | EXTINT / *wake-up* del GPS |
| PA9 / PA10 | USART1: UART2 del RAK3172 |
| PB3 / PB4 | I2C2: LIS2DW12 (0x19) y MAX17048 (0x36) |
| PA6 | Detección de panel solar (solo entrada) |

## Formato de las tramas (LoRa P2P)

El primer byte (SEQ) identifica el tipo de paquete.

| SEQ | Contenido |
|---|---|
| 0–8 / 40–48 / 80–88 | Aceleración cruda X / Y / Z: 120 muestras `int16` por paquete |
| 230–232 | Aceleración X / Y / Z comprimida sin pérdida + CRC-16 (unos 16 paquetes por captura en vez de 27) |
| 233 / 234 | Fin de captura / respuesta del receptor con los paquetes que faltan (reenvío) |
| 0x01 / 0x03 | Espectro FFT por eje: cabecera de 9 bytes (eje, fragmento, *offset* de *bin*, `vmax`) + *bins* Q15 o escalados a 8 bits |
| 200 | GPS: latitud y longitud ×10⁶ (`int32` BE), satélites, segundos hasta la posición, HDOP |
| 201 | Batería: voltaje (mV), % de carga, velocidad de carga, banderas (sol, *fuel gauge*, GPS dormido) |
| 202 | Arranque: qué sensores respondieron |
| 220 | Diagnóstico del envío |

## Energía

Consumo medido con un Nordic PPK2 durante una hora:

| Modo | Corriente media | Autonomía estimada (2080 mAh útiles) |
|---|---|---|
| Periódico (espectro + GPS cada 10 min) | 296 µA | ≈ 290 días |
| Continuo (aceleración + espectro en cada ventana) | 4,58 mA | ≈ 19 días |

`main.c` incluye una **prueba de consumo por etapas** (`PRUEBA_CONSUMO`): cuando vale `1`, el collar recorre cada
estado (reposo, captura, GPS, transmisión) durante `PRUEBA_SEG` segundos para medirlo con el PPK2. En `0` funciona
como collar.

## Compilar y cargar

1. Abrir STM32CubeIDE → *File › Import › Existing Projects into Workspace* → seleccionar esta carpeta.
2. *Project › Build* (configuración Debug, `-Os`).
3. Cargar con ST-LINK por SWD (PA13 SWDIO, PA14 SWCLK) desde *Run › Debug*.
4. Receptor: otro RAK3172 en modo P2P con los mismos parámetros (frecuencia, SF, ancho de banda, CR) conectado
   a la PC por serie.
