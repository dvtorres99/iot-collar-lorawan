# Collar IoT para monitoreo de comportamiento bovino

Nodo embebido que se coloca en el cuello de la vaca: mide aceleración en 3 ejes y posición GPS, calcula la FFT a
bordo y transmite por **LoRa**, con un ciclo de bajo consumo pensado para meses de autonomía con una celda 18650.

Diseñado por **Domingo Torres** (Ingeniero Electrónico, PUCP) como tesis de pregrado: hardware en Altium Designer,
firmware en C a nivel de registros para STM32 y validación en laboratorio y en campo.

<p align="center">
  <img src="docs/img/pcb_3d.png" width="52%" alt="Vista 3D de la placa del collar en Altium Designer">
  &nbsp;
  <img src="docs/img/collar_en_vaca.jpg" width="33%" alt="Collar colocado en una vaca durante la prueba de campo">
</p>

## Contenido

| Carpeta | Qué hay |
|---|---|
| [`firmware/`](firmware) | Proyecto STM32CubeIDE del STM32U073: adquisición del acelerómetro, envío de aceleración y espectro FFT por LoRa P2P, GPS, batería y modo de reposo STOP2. **[Documento técnico del firmware](firmware/README.md)** |
| [`hardware/pcb_altium/`](hardware/pcb_altium) | Proyecto de Altium Designer: esquemático, PCB de 4 capas, Gerbers, *pick and place*, BOM y PDF |
| [`docs/img/`](docs/img) | Figuras de los resultados |

## Resultados en números

| Prueba | Resultado |
|---|---|
| **Acelerómetro** (reposo, 3 ejes contra g₀) | Error relativo de **0,39 % a 0,95 %**; desviación estándar de 0,0022–0,0026 m/s² |
| **FFT embebida** (yugo escocés a 1,03 / 3,08 / 4,91 Hz) | Frecuencia dominante con error de **0,06 % a 0,49 %**, por debajo de la resolución espectral |
| **FFT del MCU contra MATLAB** (mismas 1024 muestras) | Mismo *bin* dominante en **9 de 9 casos**; correlación de Pearson **0,984–1,000**; pico con error < 2,4 % |
| **Procesamiento a bordo** | FFT Q15 de 1024 puntos en **112 ms** a 16 MHz (0,27 % de la ventana de 41 s) |
| **Consumo** (medido con Nordic PPK2) | **296 µA** de media en modo periódico, **57 µA** en reposo con adquisición |
| **Autonomía** (celda 18650, 2080 mAh útiles) | **≈ 290 días** en modo periódico y 19 días en modo continuo (estimada a partir del consumo medido) |
| **GPS** MAX-M10S (ensayo estático, ~285 posiciones por punto) | Error medio de **1,77 m** (CEP50 1,76 m); 5,30 m en el punto con arranque en frío |
| **Enlace LoRa** P2P SF12 | SNR de **−3,4 dB a 221 m**: **16,6 dB de margen** sobre el umbral de demodulación |
| **Conducta en campo** (VeDBA, mediana) | Reposo 5,7 mg · rumia 32,1 mg · caminata 117,6 mg · ingesta 130,4 mg |
| **Rumia** | Pico espectral en **2,59 Hz** (eje Y), dentro de la banda de 2–4 Hz reportada en la literatura |

Los ensayos de campo se hicieron con un solo animal: los resultados demuestran la implementación, pero no reemplazan
una validación estadística con varios animales.

## Hardware (Altium Designer)

Placa de **4 capas** de 70,5 × 71,2 mm, con todos los componentes de montaje superficial.

| Función | Componente |
|---|---|
| Microcontrolador | STM32U073CBT6 (Cortex-M0+, ultra bajo consumo) |
| Acelerómetro | LIS2DW12 (I²C, 25 Hz, FIFO) |
| GPS | u-blox MAX-M10S con antena U.FL |
| Radio | RAK3172 (STM32WLE5, LoRa) |
| Medidor de batería | MAX17048 (*fuel gauge*) |
| Regulador | TPS7A0233 (LDO de 3,3 V, 25 nA de Iq) |

**Vista 3D**

<p align="center"><img src="docs/img/pcb_3d.png" width="70%" alt="Vista 3D de la placa del collar"></p>

**Esquemático**

![Esquemático del collar](docs/img/esquematico.png)

**Layout de la PCB**

<p align="center"><img src="docs/img/pcb_layout.png" width="70%" alt="Layout de la PCB del collar"></p>

## Resultados de laboratorio

**Acelerómetro en reposo** (eje Y paralelo a la gravedad):

![Histograma de lecturas del eje Y en reposo](docs/img/histograma_Y.png)

**FFT embebida contra MATLAB:** vibración mecánica conocida (yugo escocés, 4,907 Hz), señal temporal y espectros.

![Señales y espectros del ensayo 3 del yugo escocés](docs/img/yugo_ensayo3.png)

**Consumo de energía:** una hora en modo periódico medida con el PPK2. Los picos son los despertares de GPS + LoRa;
el resto del tiempo el collar está en ~57 µA.

![Corriente del collar durante una hora en modo periódico](docs/img/Captura_completa_modo_periodico.png)

## Resultados de campo

Capturas de 40,96 s (1024 muestras a 25 Hz) transmitidas por LoRa. Para cada conducta: FFT calculada por el
microcontrolador (arriba) y espectrograma (abajo), por eje.

**Rumia:** franja estable cerca de 2,6 Hz por la masticación.

![FFT y espectrograma de la rumia](docs/img/campo_rumia_fft.png)

**Ingesta (comer):** energía repartida de 1 a 5 Hz.

![FFT y espectrograma de la ingesta](docs/img/campo_comer_fft.png)

**Caminata:**

![FFT y espectrograma de la caminata](docs/img/campo_caminata_fft.png)

**Reposo de pie:**

![FFT y espectrograma del reposo](docs/img/campo_quieto_fft.png)

**Componentes de aceleración durante la rumia:**

![Aceleración en X, Y y Z durante la rumia](docs/img/campo_rumia_aceleracion.png)

## GPS y LoRa

**Trayectoria GPS de la vaca:** 77 posiciones válidas en 2 h 36 min.

<p align="center"><img src="docs/img/campo_trayectoria_gps.png" width="45%" alt="Trayectoria GPS registrada en campo"></p>

**Precisión del GPS en un punto fijo** (error horizontal en el tiempo):

![Evolución del error horizontal del GPS](docs/img/gps_error_posicion.png)

**Alcance LoRa:** recorrido con tres paradas a 67, 130 y 221 m del receptor, y la SNR medida en cada una.

![Recorrido del ensayo LoRa](docs/img/lora_recorrido_snr.jpg)

![Distribución de la SNR en los tres puntos](docs/img/snr_paradas.png)
