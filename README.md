# EmotiBit MQTT

Firmware para EmotiBit que publica datos de sensores por MQTT.

Descripción
- Este proyecto lee sensores del EmotiBit (PPG, EDA, IMU, temperatura, batería) y publica paquetes JSON por MQTT para ser consumidos por un broker en la red local.

Estructura del repositorio
- Código principal: `src/main.cpp`
- Configuración local: `config.txt` (credenciales WiFi en la SD, usadas por EmotiBit)
- Configuración de build: `platformio.ini`

Requisitos
- PlatformIO (extensión de VSCode o CLI `platformio`)
- Placa EmotiBit / ESP32 compatible con las librerías usadas
- Broker MQTT accesible desde la misma red (ej. Mosquitto)

Compilar y subir
Usando PlatformIO desde la raíz del proyecto:

```bash
# Compilar
platformio run

# Subir al dispositivo (ajusta el entorno en platformio.ini si es necesario)
platformio run --target upload

# Monitor serie (velocidad por defecto en el firmware)
platformio device monitor --baud 2000000
```

Configuración WiFi (config.txt)
- El EmotiBit carga las credenciales WiFi desde la tarjeta SD usando `config.txt`.
- Ejemplo de `config.txt` (JSON):

```json
{"WifiCredentials": [{"ssid": "tu_ssid", "password": "tu_password"}]}
```

Coloca ese `config.txt` en la SD del EmotiBit antes de arrancar para que el dispositivo se conecte automáticamente.

Configuración MQTT
- Valores por defecto (en `src/main.cpp`):
  - Broker: `192.168.50.1`
  - Puerto: `1883`
  - Usuario: `admin`
  - Contraseña: `galgo2526`
- Topics usados (con MAC del dispositivo):
  - `ETSIIAB/emotibit/<MAC>/data` — paquetes de datos de sensores
  - `ETSIIAB/emotibit/<MAC>/status` — heartbeat / estado

Ejemplo de payload `data` (compacto):

```json
{
  "ts": 12345678,
  "seq": 42,
  "type": "emotibit",
  "ppg": {"hz": 75.0, "g": [12345, 12350], "ts_g": 12345670},
  "eda": {"hz": 75.0, "uS": [0.1234], "ts": 12345670},
  "acc": {"hz": 25.0, "x": [0.001, -0.002], "y": [0.000], "z": [0.999], "ts": 12345670}
}
```

Ejemplo de payload `status` (heartbeat):

```json
{
  "ts": 12345678,
  "type": "emotibit",
  "status": "online",
  "rssi": -55,
  "seq": 42,
  "heap": 34560,
  "uptime": 3600,
  "rates": {"ppg": 75.0, "eda": 75.0, "imu": 25.0, "temp": 7.5},
  "batV": "3.95",
  "bat": 78
}
```

Notas sobre `src/main.cpp`
- El firmware lee continuamente los sensores mediante `emotibit.update()` y publica paquetes cada `PUBLISH_INTERVAL_MS` (por defecto 100 ms).
- El tamaño del buffer JSON y la serialización están optimizados para minimizar uso de heap.
- Cambia las constantes MQTT en la parte superior del archivo si necesitas otro broker o credenciales.

Depuración
- Monitor serie: `2000000` bps (constante `SERIAL_BAUD`).
- El código imprime logs compactos y resúmenes periódicos (cada `LOG_INTERVAL_MS`).

Problemas comunes y soluciones
- No conecta a WiFi: verifica `config.txt` en la SD y la visibilidad de la red.
- Fallos MQTT: comprueba que el broker está accesible, credenciales y que el topic es correcto.
- Mensajes muy grandes: reduce `PUBLISH_INTERVAL_MS` o filtra/summariza datos antes de publicar.

Contribuir
- Abre issues o pull requests en el repositorio remoto.
- Mantén las modificaciones específicas en ramas y escribe mensajes de commit claros.

Licencia y contacto
- Repo remoto: https://github.com/marchanero/galgo-school-emotibiit.git

---
README ampliado. Ajusta texto y ejemplos según tu entorno y necesidades.
