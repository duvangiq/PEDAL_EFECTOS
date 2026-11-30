# PRISMA MULTI-FX
## Plataforma Embebida de Procesamiento Digital de Audio en Tiempo Real con Control Inalámbrico Wi-Fi

---

### Información Institucional y del Proyecto
- **Institución:** Universidad Tecnológica de Bolívar (UTB)
- **Facultad:** Escuela de ingenieria, diseño y arquitectura
- **Programa:** Ingeniería Mecatrónica
- **Asignatura:** Sistemas Embebidos 
- **Docente:** Profesor Alcides ArZ
- **Autores:** 
  - Duvan Giraldo ([@duvangiq](https://github.com/duvangiq))
  - Victoria Montes
- **Periodo Académico:** 2026-II

---

## 1. Resumen Ejecutivo

PRISMA MULTI-FX es una plataforma embebida de procesamiento de audio en tiempo real que sustituye una cadena completa de pedales analógicos individuales en un solo dispositivo compacto, Diseñada sobre un microcontrolador STM32H562 a 250 MHz, procesa 18 algoritmos de audio en tiempo real a 44.1 kHz con menos de 5.8 ms de latencia.

El proyecto reúne múltiples efectos para guitarra eléctrica con alta fidelidad sonora, permitiendo además calibrarlos de forma inalámbrica desde el celular y modular el sonido mediante un pedal de expresión con sensor de movimiento, eliminando el desgaste de las piezas mecánicas tradicionales.

retroalimentación visual mediante pantalla OLED y tira reactiva **NeoPixel WS2812B**, y telemetría bidireccional inalámbrica de alta velocidad a través de un módulo **Wi-Fi DT-06 (ESP8285)** conectado a un panel de control web reactivo.



---

## 2. Objetivos del Proyecto

### Objetivo General
Diseñar, implementar y validar experimentalmente una plataforma embebida de procesamiento digital de señales de audio (DSP) en tiempo real basada en el microcontrolador STM32H562, dotada de acondicionamiento analógico de bajo ruido, control gestual inercial para efectos dinámicos y supervisión/parametrización remota mediante enlace inalámbrico Wi-Fi.

### Objetivos Específicos
1. **Acondicionamiento Analógico de Entrada:** Implementar un circuito de entrada con amplificador operacional TL072 que presente una impedancia de entrada de 1 MΩ, polarización DC en 1.65 V mediante divisor resistivo desacoplado y filtrado activo anti-aliasing de segundo orden (20 Hz - 20 kHz).
2. **Procesamiento Digital de Audio de Ultrabaja Latencia:** Configurar el periférico ADC1 y DAC1 a 12 bits en modo circular con DMA dual (Ping-Pong buffers de 256 muestras a 44.1 kHz), logrando un tiempo de procesamiento deterministicamente inferior a 6 ms.
3. **Desarrollo de Algoritmos DSP en Coma Flotante:** Programar una librería modular con 18 efectos de audio (overdrive simétrico/asimétrico, saturación por tangente hiperbólica, delay circular de hasta 800 ms con atenuación de cinta, chorus/flanger con retardo fraccional, ecualizador paramétrico biquad y filtro resonante Wah-Wah).
4. **Control Gestual Inercial por Filtro de Kalman:** Integrar una unidad de medición inercial MPU-6050 vía bus I2C a 400 kHz y programar un filtro de Kalman a 28 Hz para la estimación precisa del ángulo de inclinación del pedal de expresión sin ruidos mecánicos de potenciómetros.
5. **Telemetría y Control Remoto Wi-Fi:** Implementar comunicación serie UART3 DMA a 460,800 baudios conectada al módulo Wi-Fi DT-06 (ESP8285) para enlazar el pedal mediante sockets TCP transparentes con un servidor WebSockets en Python y una interfaz web con osciloscopio en tiempo real.
6. **Diseño, Fabricación y Ensamble de Hardware:** Diseñar el esquemático y la placa de circuito impreso (PCB) a doble capa en Proteus/ARES con partición estricta de masas analógica (AGND) y digital (DGND), montarla en un gabinete metálico apantallado y verificar experimentalmente sus métricas de distorsión armónica (THD+N < 0.05%) y relación señal/ruido (SNR > 92 dB).

---

## 3. Arquitectura del Sistema

```mermaid
flowchart TD
    subgraph ENTRADA_ANALOGICA ["Etapa Analógica de Entrada"]
        GTR["Guitarra Eléctrica (Hi-Z, 0.5 Vpp)"] --> BUF["Buffer JFET TL072 (Zin = 1 MΩ)"]
        BIAS["Divisor Resistivo 1.65 V + Cap 10 uF"] --> BUF
        BUF --> AAF["Filtro Anti-Aliasing Sallen-Key (fc = 20 kHz)"]
    end

    subgraph PROCESAMIENTO_STM32 ["Núcleo Digital STM32H562 (250 MHz)"]
        AAF --> ADC["ADC1 (12-bit @ 44.1 kHz)"]
        ADC --> DMA_IN["DMA1 Circular (Ping-Pong Buffer: 256 muestras)"]
        DMA_IN --> DSP["Motor CMSIS-DSP Cortex-M33\n- 18 Efectos de Audio\n- Filtros IIR Biquad\n- Saturación No Lineal"]
        DSP --> DMA_OUT["DMA2 Circular (DAC Buffer)"]
        DMA_OUT --> DAC["DAC1 (12-bit @ 44.1 kHz)"]
    end

    subgraph SALIDA_ANALOGICA ["Etapa Analógica de Salida"]
        DAC --> LPF["Filtro de Reconstrucción Activo (fc = 20 kHz)"]
        LPF --> DC_BLOCK["Condensador de Desacople DC (4.7 uF)"]
        DC_BLOCK --> OUT["Jack Salida 1/4 (A Amplificador / Interfaz)"]
    end

    subgraph INTERACCION_SENSORES ["Sensores e Interfaz Física"]
        MPU["Pedal Inercial MPU-6050 (Acelerómetro + Giroscopio)"] -->|I2C 400 kHz| KALMAN["Filtro de Kalman (28 Hz)"]
        KALMAN -->|Modulación Wah| DSP
        FS["Footswitches de Pie (Bypass / Presets)"] -->|GPIO INT| DSP
        DSP -->|I2C| OLED["Pantalla OLED SSD1306 (128x64)"]
        DSP -->|SPI + DMA| NEO["Tira LED WS2812B NeoPixel Reactiva"]
    end

    subgraph COMUNICACION_WIFI ["Telemetría y Control Inalámbrico"]
        DSP -->|UART3 DMA 460800 baud| DT06["Módulo Wi-Fi DT-06 (ESP8285)"]
        DT06 -->|Socket TCP Puerto 9000| PY_SRV["Servidor Local Python (server.py)"]
        PY_SRV -->|WebSockets Puerto 5001| WEB_APP["Wi-Fi Web Studio (index.html)\n- Osciloscopio en tiempo real\n- Afinador cromático\n- Ajuste de parámetros"]
    end
```

---

## 4. Diseños de Hardware y Enlaces del Repositorio

Todos los archivos de diseño electrónico y mecánico están disponibles en las rutas correspondientes del repositorio:

| Archivo / Carpeta | Tipo de Diseño | Descripción Técnica |
| :--- | :--- | :--- |
| [`pedal_efectos_esquematico.pdsprj`](pedal_efectos_esquematico.pdsprj) | Esquemático Proteus | Diagrama esquemático completo: fuente 9V/3.3V, acondicionamiento TL072, STM32H562, conectores y filtrado. |
| [`PRISMA .MULTI-FX - CADCAM.ZIP`](PRISMA%20.MULTI-FX%20-%20CADCAM.ZIP) | Archivos de Fabricación Gerber | Paquete CADCAM/Gerber para fabricación de PCB a doble cara (cobre superior/inferior, máscara, serigrafía y taladros). |
| [`DVN PRISMA .MULTI-FX - CADCAM.ZIP`](DVN%20PRISMA%20.MULTI-FX%20%20-%20CADCAM.ZIP) | Respaldo Gerber Alternativo | Versión alternativa del paquete Gerber para manufactura industrial. |
| [`3D_ENCLOSURE/`](3D_ENCLOSURE/) | Modelado Mecánico 3D | Modelos CAD STL/STEP para el chasis y soportes internos del pedal de expresión balancín. |

### Consideraciones Críticas de Diseño Electrónico en la PCB
- **Partición de Planos de Masa:** Se implementó una separación física estricta entre la masa analógica (**AGND**) y la masa digital (**DGND**), unidas exclusivamente en un único punto en estrella bajo el conversor del microcontrolador para evitar la inyección de armónicos digitales en la señal de guitarra.
- **Divisor de Polarización de 1.65 V:** Se diseñó un puente resistivo con resistencias de precisión de 100 kΩ y un condensador de desacople a masa de 10 µF, garantizando una referencia de tensión continua ultra-estable para que la señal alterna de la guitarra (±0.5 V) oscile dentro del rango dinámico del ADC (0 V a 3.3 V).
- **Filtrado Activo y Buffer de Alta Impedancia:** El operacional TL072 en configuración no inversora aporta una impedancia de entrada superior a 1 MΩ, evitando la degradación de frecuencias agudas debida a la carga capacitiva de las pastillas inductivas pasivas de la guitarra.

---

## 5. Estructura del Firmware y Códigos Fuente

El código se encuentra dividido entre el firmware embebido del microcontrolador y la aplicación de control de usuario para PC y dispositivos móviles:

### 5.1. Firmware del Microcontrolador STM32H562 (`Core/` y `.ioc`)
- [`PEDAL_EFECTOS.ioc`](PEDAL_EFECTOS.ioc): Archivo de configuración gráfica de **STM32CubeMX**. Define la arquitectura del microcontrolador: configuración del árbol de reloj PLL a 250 MHz, temporizador de muestreo a 44.1 kHz (TRGO), canales DMA/GPDMA en modo circular para ADC1 y DAC1, y asignación de pines para I2C, UART3, SPI y GPIOs.
- [`Core/Src/main.c`](Core/Src/main.c): Punto de entrada del firmware. Integra la inicialización de hardware generada por CubeMX, el arranque del pipeline de audio con DMA dual (Ping-Pong buffers), los callbacks de interrupción para procesamiento en tiempo real y el bucle de control principal no bloqueante (sensores, OLED y telemetría Wi-Fi).
- [`Core/Src/librerias/dsp_effects.c`](Core/Src/librerias/dsp_effects.c) / [`dsp_effects.h`](Core/Inc/librerias/dsp_effects.h): Motor de procesamiento digital con 18 algoritmos optimizados:
  - **Saturación:** Overdrive suave simétrico, Overdrive asimétrico a válvulas, Fuzz basado en $\tanh(x)$, Distorsión Heavy Metal (Hard-Clipping).
  - **Modulación:** Chorus y Flanger estéreo con interpolación fraccional de retardo y osciladores LFO senoidales, Tremolo analógico por modulación de amplitud.
  - **Tiempo y Espacio:** Delay circular de 800 ms con filtro pasa-bajos en el lazo de feedback (Tape Delay), Reverb algorítmica Schroeder.
  - **Filtros Dinámicos:** Wah-Wah resonante IIR de segundo orden con barrido controlado por el pedal de expresión inercial.
  - **Emulación de Altavoz:** Cab Sim 4x12 simulando la respuesta en frecuencia de un altavoz Celestion Vintage 30 mediante filtros biquad en cascada.
- [`Core/Src/librerias/MPU6050.c`](Core/Src/librerias/MPU6050.c) / [`MPU6050.h`](Core/Inc/librerias/MPU6050.h): Driver I2C para lectura de datos inerciales de acelerómetro y giróscopo, integrando un **Filtro de Kalman** de 1 grado de libertad que calcula el ángulo de inclinación a 28 Hz con cero deriva y alta inmunidad al ruido de impacto.
- [`Core/Src/librerias/oled_ssd1306.c`](Core/Src/librerias/oled_ssd1306.c) / [`oled_ssd1306.h`](Core/Inc/librerias/oled_ssd1306.h): Controlador gráfico por I2C para pantalla OLED monocromática de 128x64 píxeles.
- [`Core/Src/librerias/tuner.c`](Core/Src/librerias/tuner.c) / [`tuner.h`](Core/Inc/librerias/tuner.h): Algoritmo de detección de tono por autocorrelación y cruce por cero para afinador cromático de alta precisión (resolución < 1 cent).

### 5.2. Aplicación PC / Web Studio Wi-Fi (`APP_WIFI/`)
- [`APP_WIFI/server.py`](APP_WIFI/server.py): Servidor de enlace multiprotocolo en Python. Conecta por socket TCP transparente al módulo DT-06 (ESP8285) en la red local o punto de acceso directo (IP `192.168.4.1` / `10.51.79.9`, puerto `9000`), sirviendo la aplicación web vía HTTP en el puerto `5000` y transmitiendo telemetría en tiempo real por WebSockets en el puerto `5001`.
- [`APP_WIFI/index.html`](APP_WIFI/index.html): Dashboard web interactivo y reactivo:
  - **Osciloscopio Digital en Vivo:** Grafica las 256 muestras de audio por trama transmitidas desde el STM32 a 20 FPS.
  - **Afinador Cromático:** Visualización gráfica de nota fundamental y desviación en centésimas.
  - **Perillas Virtuales (Knobs):** Control de ganancia, tono, nivel y parámetros específicos con algoritmos de envío throttled para evitar saturación del buffer.
  - **Presets y Stompboxes:** Selección instantánea de presets y conmutación de bypass.
- [`APP_WIFI/iniciar_app.bat`](APP_WIFI/iniciar_app.bat) / [`INICIAR_APP_WIFI.bat`](INICIAR_APP_WIFI.bat): Scripts de inicio en un solo clic para Windows.
- [`APP_WIFI/COMO_USAR.md`](APP_WIFI/COMO_USAR.md): Manual detallado de puesta en marcha del software.

---

## 6. Galería de Fotos Reales del Proyecto

Las siguientes fotografías documentan las diferentes etapas de desarrollo, montaje en laboratorio, pruebas de instrumentación y resultado final:

| Fotografía | Etapa de Desarrollo | Descripción Técnica |
| :---: | :---: | :--- |
| ![Prototipo en Protoboard](docs/fotos/01_prototipo_protoboard.jpg) | **01. Prototipado y Validación** | Montaje experimental en protoboard de la etapa de polarización de 1.65 V, amplificador operacional TL072 y validación con generador de señales. |
| ![PCB Montada PRISMA](docs/fotos/02_pcb_montada_componentes.jpg) | **02. Fabricación y Soldadura de PCB** | Placa de circuito impreso PRISMA V001 ensamblada con componentes pasivos de precisión, zócalos para integrados y borneras de conexión. |
| ![Cableado Interno](docs/fotos/03_cableado_interno_chasis.jpg) | **03. Cableado e Integración Interna** | Distribución interna de cableado blindado para señales de audio, bus I2C apantallado y cableado de alimentación dentro del chasis. |
| ![Tapa Frontal con Grabado](docs/fotos/04_tapa_chasis_grabado_laser.jpg) | **04. Mecanizado y Acabado Exterior** | Tapa frontal impresa en 3d en negro con mecanizado para pantalla OLED, perillas y grabado láser de la tipografía PRISMA. |
| ![Pedal Terminado con Balancín](docs/fotos/07_pedal_terminado_con_balancin.jpg) | **07. Sistema PRISMA Terminado** | Unidad multiefectos completamente ensamblada junto a su pedal balancín de expresión con sensor MPU-6050 integrado. |
| ![Esquemático Proteus](docs/fotos/08_esquematico_electronico_proteus.png) | **08. Diagrama Esquemático Proteus** | Captura completa del diseño esquemático desarrollado en Proteus Design Suite con bloques funcionales etiquetados. |
| ![Ruteo PCB](docs/fotos/09_diseno_pcb_pistas_ares.png) | **09. Diseño de Pistas y Ruteo** | Vista de capas superior e inferior. |


---

## 7. Presentación Oficial del Proyecto

se encuentra disponible en la carpeta [`presentacion/`](presentacion/):

- **Documento PDF Oficial:** [`presentacion/PRESENTACION_PEDAL_PRISMA_STM32.pdf`](presentacion/PRESENTACION_PEDAL_PRISMA_STM32.pdf) 
- **Presentación PowerPoint:** [`presentacion/PRESENTACION_PEDAL_PRISMA_STM32.pptx`](presentacion/PRESENTACION_PEDAL_PRISMA_STM32.pptx).

---

## 8. Resultados Técnicos y de Laboratorio

Las pruebas cuantitativas realizadas en el laboratorio de Sistemas Embebidos arrojaron los siguientes resultados de rendimiento:

| Métrica / Parámetro | Valor Medido en Laboratorio | Criterio de Calidad | Evaluación |
| :--- | :---: | :---: | :---: |
| **Latencia Total de Audio** | **5.76 ms** | < 10.0 ms (Estándar de la industria) | Excelente (imperceptible en vivo) |
| **Frecuencia de Muestreo ($f_s$)** | **44.1 kHz** | Estándar CD Audio (20 Hz - 20 kHz) | Cumple Nyquist-Shannon |
| **Resolución del ADC / DAC** | **12 bits** | Rango dinámico teórico: 72.2 dB | Fidelidad de audio comprobada |
| **Relación Señal/Ruido (SNR)** | **> 92 dB** | > 85 dB en pedales profesionales | Bajo piso de ruido gracias a AGND |
| **Distorsión Armónica Total (THD+N)** | **< 0.05%** | < 0.1% en modo Clean | Alta transparencia lineal |
| **Frecuencia de Kalman (Wah Inercial)** | **28 Hz** | 20 a 30 Hz para respuesta humana fluida | Cero jitter mecánico |
| **Rango de Barrido del Filtro Wah** | **400 Hz – 2.4 kHz** | Curva clásica pedal Cry Baby | Respuesta resonante con factor Q = 3.5 |
| **Tasa de Refresco Wi-Fi (Telemetría)** | **20 tramas/segundo** | Paquete de 529 bytes (256 muestras de audio) | Osciloscopio fluido en navegador |
| **Consumo de Corriente Total** | **220 mA @ 9V DC** | Compatible con fuentes convencionales | Funcionamiento térmico estable |

---

## 9. Instrucciones de Compilación y Puesta en Marcha

### Requisitos Previos
- **Para el Firmware:** STM32CubeIDE versión 1.15+ o VS Code con extensión STM32 / CMake + Ninja y toolchain `arm-none-eabi-gcc`.
- **Para la Aplicación Web:** Python 3.9 o superior con bibliotecas `pyserial` y `websockets` (se instalan automáticamente con el script).
- **Navegador Web:** Google Chrome o Microsoft Edge.

### Pasos de Ejecución

1. **Compilar y Flashear el Firmware:**
   ```bash
   # Clonar el repositorio
   git clone https://github.com/duvangiq/PEDAL_EFECTOS.git
   cd PEDAL_EFECTOS

   # Abrir el proyecto en STM32CubeIDE o compilar vía CMake:
   cmake --preset default
   cmake --build --preset default
   ```
   Cargar el archivo binario generado `build/PEDAL_EFECTOS.elf` en la placa STM32H562 utilizando el programador ST-Link V3 / V2.

2. **Iniciar la Aplicación de Control Wi-Fi:**
   - Conecta tu computador a la red Wi-Fi del módulo DT-06 (`Doit_WiFi_xxxx`) o asegúrate de que ambos dispositivos compartan la misma subred.
   - Ejecuta en Windows:
     ```cmd
     INICIAR_APP_WIFI.bat
     ```
   - El script levantará el servidor puente en Python y abrirá en tu navegador la dirección `http://localhost:5000`.

---

## 10. Licencia y Créditos

Este proyecto ha sido desarrollado con fines académicos y de investigación para la asignatura de **Sistemas Embebidos** de la **Universidad Tecnológica de Bolívar (UTB)**.

- **Diseño Electrónico, Firmware y Aplicación Web:** Duvan Giraldo & Victoria Montes.
- **Asesoría Docente:** Profesor Alcides ArZ.
- **Cartagena de Indias, Colombia — 2026.**
