# PRISMA MULTI-FX | Guía de Conexión Wi-Fi Studio

Esta aplicación permite el control remoto bidireccional y la visualización de telemetría en tiempo real (osciloscopio digital, afinador cromático y parámetros de audio) para el pedal PRISMA MULTI-FX basado en STM32H562.

---

## Modos de Conexión

### 1. Conexión Wi-Fi DT-06 (Modo Recomendado)

El módulo DT-06 (ESP8285) se comunica con el microcontrolador STM32H562 mediante UART3 DMA y expone un socket TCP transparente.

1. **Conectar a la red Wi-Fi:**
   - Si el módulo está en modo Punto de Acceso (AP), conéctate desde tu PC o celular a la red:
     `Doit_WiFi_xxxxxx` (sin contraseña por defecto).
   - Si el módulo está conectado a una red institucional o router local, utiliza la IP asignada por DHCP (ejemplo: `10.51.79.9`).
2. **Ejecutar el servidor local:**
   - Haz doble clic en `INICIAR_APP_WIFI.bat`.
   - El script ejecutará automáticamente `server.py`, el cual escaneará y establecerá el puente TCP hacia el módulo DT-06 en el puerto `9000` (o `9003`/`8080`).
3. **Acceder a la interfaz web:**
   - La aplicación abrirá automáticamente tu navegador predeterminado en:
     `http://localhost:5000`
   - Para controlar desde tu celular o tablet en la misma red Wi-Fi, abre la URL que indica la consola (ejemplo: `http://192.168.4.2:5000` o la IP de tu PC).

---

### 2. Conexión Cable USB Serial (Modo Fallback / Laboratorio)

Si deseas operar sin conexión inalámbrica:
1. Conecta el puerto USB ST-Link / UART del STM32 al computador.
2. Abre la aplicación en Google Chrome o Microsoft Edge.
3. Haz clic en **Conectar** y selecciona **Cable USB / ST-Link Directo (PC)**.
4. Selecciona el puerto COM correspondiente a una velocidad de **9600 baudios** (o la configurada en firmware).

---

## Estructura de la Aplicación

- `server.py`: Servidor de enlace TCP Socket / WebSockets asíncrono y servidor HTTP local.
- `index.html`: Dashboard reactivo con osciloscopio en tiempo real (256 muestras de audio por trama), afinador cromático digital, selector de 18 algoritmos DSP y control de perillas virtuales con limitador anti-colisión.
- `iniciar_app.bat`: Script de inicio rápido de un solo clic.
