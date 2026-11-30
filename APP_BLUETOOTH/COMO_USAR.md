# 🎸 DVN PRISMA MULTI-FX | APP BLUETOOTH STUDIO (PC & CELULAR)

Esta aplicación te permite monitorear y controlar en tiempo real el pedal multiefectos **DVN PRISMA** tanto desde tu **computador** como desde tu **teléfono celular** (Android o iPhone).

---

## 🚀 Inicio Rápido (1 Clic)

1. En la carpeta raíz del proyecto, haz doble clic en:
   👉 **`INICIAR_APP_BLUETOOTH.bat`** (o en `APP_BLUETOOTH\iniciar_app.bat`).
2. Se abrirá la terminal y automáticamente tu navegador web en la PC con la interfaz de estudio en:
   - **En este PC:** `http://localhost:5000`
   - **En tu Celular:** `http://192.168.20.10:5000` *(tu IP local)*

---

## 📱 ¿Cómo Conectar tu Celular?

1. Conecta tu celular a la misma red Wi-Fi de tu casa (o si estás en vivo/ensayo, comparte zona Wi-Fi / Hotspot desde tu celular a la PC).
2. Abre la cámara de tu celular y apunta al código QR que aparece en la pantalla de la PC en la ventana de conexión, o escribe la dirección IP en Chrome / Safari (ejemplo: `http://192.168.20.10:5000`).
3. **¡Listo!** Verás la misma interfaz en tu celular y podrás cambiar efectos y mover perillas desde cualquier lugar de la habitación o escenario.

---

## 💻 Conexión Directa en PC (Sin Servidor)

Si estás en la PC usando **Google Chrome** o **Microsoft Edge**:
1. Abre directamente el archivo `APP_BLUETOOTH/index.html`.
2. Haz clic en **⚡ Conectar** $\rightarrow$ **Bluetooth COM / USB Serial**.
3. Selecciona el puerto COM de tu Bluetooth emparejado (ejemplo: `COM6` o `COM7`) o el cable USB (`COM4`).
4. ¡El osciloscopio, afinador y perillas responderán directamente a 460,800 baudios!

---

## 🎛️ Funciones Disponibles desde la App

- **〰️ Osciloscopio en Vivo (44.1 kHz):** Visualización continua de la forma de onda de audio de tu guitarra con medidor de nivel VU y pico en dB.
- **🎯 Afinador Cromático Digital:** Muestra la nota musical exacta, frecuencia en Hz, aguja de desviación (-50 a +50 cents) e indicador verde cuando está perfectamente afinada ($\pm 3$ cents).
- **🔥 Perillas Táctiles / Arrastrables:**
  - **GAIN:** Ganancia / saturación de entrada del pedal (0 a 100%).
  - **TONE:** Control de tono y presencia de agudos/graves.
  - **LEVEL:** Volumen maestro de salida del DAC.
- **🌌 Selector Rápido de los 17 Modos:**
  - **9 Stompboxes:** Clean, Overdrive, Distortion, Fuzz, Tremolo, Chorus, Phaser, Delay, Reverb.
  - **8 Presets de Estudio:** Lead Solo, Dream Chorus, Blues Crunch, Psych Fuzz, Surf Trem, Space Echo, Heavy Metal, Shoegaze.
- **🔘 Conmutadores de Pie Virtuales:**
  - **TRUE BYPASS:** Activa o desactiva el paso directo analógico (Relé PB1).
  - **AFINADOR:** Activa afinación silenciosa en vivo (Mute).
  - **NOISE GATE:** Enciende/apaga la compuerta de reducción de ruido.
  - **EXPRESIÓN MPU:** Habilita el pedal de volumen por inclinación del sensor MPU-6050.
  - **PREV / NEXT:** Recorre secuencialmente todos los efectos igual que los pedales físicos.
