#!/usr/bin/env python3
"""
DVN PRISMA MULTI-FX | SERVIDOR WI-FI DT-06 & PUENTE SERIAL (PC & CELULAR)
-------------------------------------------------------------------------
Servidor de puente para el módulo Wi-Fi DT-06 (ESP8285/ESP8266) a 9600 baudios,
con soporte automático de socket TCP transparente (192.168.4.1:9000) y fallback
a puerto serie USB (COM4/COM7).
"""

import sys
import os
import time
import socket
import threading
import webbrowser
from http.server import HTTPServer, SimpleHTTPRequestHandler

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[!] Instalando pyserial...")
    os.system(f'"{sys.executable}" -m pip install pyserial')
    import serial
    import serial.tools.list_ports

try:
    import websockets.sync.server as ws_server
except ImportError:
    print("[!] Instalando websockets...")
    os.system(f'"{sys.executable}" -m pip install websockets')
    import websockets.sync.server as ws_server

HTTP_PORT = 5000
WS_PORT = 5001
BAUD_RATE = 9600

# Parámetros del módulo Wi-Fi DT-06 por defecto
DT06_HOST = os.environ.get("DT06_HOST", "192.168.4.1")
DT06_PORTS = [9000, 9003, 8080, 8899]

connected_clients = set()
clients_lock = threading.Lock()

ser_instance = None
tcp_instance = None
conn_lock = threading.Lock()
running = True
current_conn_type = "Buscando..."

def get_local_ip():
    """Detecta la dirección IP de red local del computador."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return '127.0.0.1'

def try_connect_dt06_wifi():
    """Intenta conectarse al socket TCP del módulo Wi-Fi DT-06."""
    for p in DT06_PORTS:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(0.8)
            s.connect((DT06_HOST, p))
            s.settimeout(None)
            return s, p
        except Exception:
            try:
                s.close()
            except Exception:
                pass
    return None, None

def find_serial_port():
    """Busca puertos COM disponibles."""
    if len(sys.argv) > 1 and sys.argv[1].upper().startswith("COM"):
        return sys.argv[1].upper()

    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    for p in ports:
        desc = (p.description or '').lower()
        if 'stlink' in desc or 'stmicro' in desc or 'usb' in desc:
            return p.device
    for p in ports:
        desc = (p.description or '').lower()
        if 'bluetooth' in desc or 'hc-05' in desc:
            return p.device
    return ports[0].device

def hardware_reader_thread():
    """Hilo encargado de mantener la conexión activa con el DT-06 (Wi-Fi) o Serial."""
    global ser_instance, tcp_instance, running, current_conn_type

    while running:
        with conn_lock:
            has_conn = (tcp_instance is not None) or (ser_instance is not None and ser_instance.is_open)

        if not has_conn:
            # 1. Intentar conexión Wi-Fi DT-06 primero (Recomendada)
            sock, port = try_connect_dt06_wifi()
            if sock:
                with conn_lock:
                    tcp_instance = sock
                    current_conn_type = f"Wi-Fi DT-06 ({DT06_HOST}:{port})"
                print(f"[OK] ¡Conectado al Módulo Wi-Fi DT-06 en {DT06_HOST}:{port}!")
                continue

            # 2. Fallback a puerto Serial (USB STLink / COM)
            ser_port = find_serial_port()
            if ser_port:
                try:
                    s = serial.Serial(ser_port, BAUD_RATE, timeout=0.1)
                    with conn_lock:
                        ser_instance = s
                        current_conn_type = f"Serial ({ser_port})"
                    print(f"[OK] ¡Pedal conectado por puerto Serial en {ser_port} @ {BAUD_RATE} baud!")
                    continue
                except Exception:
                    pass

            time.sleep(2)
            continue

        # Lectura de datos desde Wi-Fi o Serial y retransmisión por WebSockets
        try:
            data = None
            if tcp_instance:
                tcp_instance.settimeout(0.2)
                try:
                    data = tcp_instance.recv(512)
                except socket.timeout:
                    data = None
                except Exception as e:
                    print(f"[-] Desconexión Wi-Fi DT-06: {e}")
                    with conn_lock:
                        try: tcp_instance.close()
                        except Exception: pass
                        tcp_instance = None
                    continue
            elif ser_instance and ser_instance.is_open:
                if ser_instance.in_waiting > 0:
                    data = ser_instance.read(min(ser_instance.in_waiting, 512))

            if data and len(data) > 0:
                with clients_lock:
                    dead = []
                    for c in connected_clients:
                        try:
                            c.send(data)
                        except Exception:
                            dead.append(c)
                    for d in dead:
                        connected_clients.discard(d)
        except Exception:
            time.sleep(0.05)

def send_to_pedal(cmd_bytes):
    """Envía un comando al pedal ya sea por Wi-Fi DT-06 o por puerto Serial."""
    with conn_lock:
        if tcp_instance:
            try:
                tcp_instance.sendall(cmd_bytes)
                return True
            except Exception as e:
                print(f"[!] Error enviando por Wi-Fi: {e}")
        elif ser_instance and ser_instance.is_open:
            try:
                ser_instance.write(cmd_bytes)
                ser_instance.flush()
                return True
            except Exception as e:
                print(f"[!] Error enviando por Serial: {e}")
    return False

def ws_handler(websocket):
    """Maneja las conexiones WebSocket de la App (PC y Teléfonos)."""
    print(f"[+] Nuevo cliente conectado desde {websocket.remote_address}")
    with clients_lock:
        connected_clients.add(websocket)

    try:
        for message in websocket:
            if isinstance(message, str):
                cmd = message.strip() + "\r\n"
                print(f"[APP -> PEDAL ({current_conn_type})]: {cmd.strip()}")
                send_to_pedal(cmd.encode('ascii'))
            elif isinstance(message, bytes):
                send_to_pedal(message)
    except Exception:
        pass
    finally:
        with clients_lock:
            connected_clients.discard(websocket)
        print(f"[-] Cliente desconectado")

def start_http_server():
    """Servidor web estático para la App."""
    web_dir = os.path.dirname(os.path.abspath(__file__))
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=web_dir, **kwargs)
        def log_message(self, format, *args):
            return

    httpd = HTTPServer(('0.0.0.0', HTTP_PORT), Handler)
    httpd.serve_forever()

def main():
    print("=" * 64)
    print("    🎸 DVN PRISMA MULTI-FX - WI-FI DT-06 & SERIAL STUDIO 🎸")
    print("=" * 64)

    local_ip = get_local_ip()

    print(f"\n[OK] Servidor Web y de Control Iniciado:")
    print(f"     -> EN ESTE COMPUTADOR: http://localhost:{HTTP_PORT}")
    print(f"     -> EN TU CELULAR:      http://{local_ip}:{HTTP_PORT}")
    print("\n   [CONEXIÓN CON EL MÓDULO WI-FI DT-06]:")
    print("   1. Enciende el pedal con el DT-06 conectado.")
    print("   2. En tu PC o celular, conéctate a la red Wi-Fi: 'Doit_WiFi_xxxxxx'")
    print(f"   3. Abre en el navegador: http://localhost:{HTTP_PORT} (o http://{local_ip}:{HTTP_PORT})\n")
    print("=" * 64 + "\n")

    # Iniciar hilo de comunicación con hardware (Wi-Fi / Serial)
    t_hw = threading.Thread(target=hardware_reader_thread, daemon=True)
    t_hw.start()

    # Iniciar hilo HTTP
    t_http = threading.Thread(target=start_http_server, daemon=True)
    t_http.start()

    # Abrir navegador automáticamente
    try:
        webbrowser.open(f"http://localhost:{HTTP_PORT}")
    except Exception:
        pass

    # Servidor WebSocket
    with ws_server.serve(ws_handler, '0.0.0.0', WS_PORT) as server:
        server.serve_forever()

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\n[!] Cerrando servidor...")
        running = False
