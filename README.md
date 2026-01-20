# EmotiBit MQTT

Firmware para EmotiBit que publica datos de sensores por MQTT.

**Descripción:**
- Proyecto para leer sensores del EmotiBit (PPG, EDA, IMU, temperatura, batería) y publicar paquetes JSON por MQTT.

**Contenido relevante:**
- Código principal: `src/main.cpp`
- Configuración: `config.txt` (credenciales WiFi en la SD, usadas por EmotiBit)
- PlatformIO: `platformio.ini`

**Requisitos**
- PlatformIO (VSCode + PlatformIO extension) o `platformio` en CLI
- Placa EmotiBit / ESP32 compatible
- Broker MQTT accesible en la red

**Compilar y subir**
Desde la raíz del proyecto, usar PlatformIO:

```bash
# Compilar
platformio run

# Subir al dispositivo (ajusta el entorno en platformio.ini si es necesario)
platformio run --target upload
```

**Configuración WiFi**
- EmotiBit carga credenciales WiFi desde la tarjeta SD en `config.txt`.
- Ejemplo de `config.txt` (JSON):

```json
{"WifiCredentials": [{"ssid": "tu_ssid", "password": "tu_password"}]}
```

Coloca ese `config.txt` en la SD del EmotiBit antes de arrancar para que el dispositivo se conecte.

**Configuración MQTT**
- Valores por defecto en `src/main.cpp`:
  - Broker: `192.168.50.1`
  - Puerto: `1883`
  - Usuario: `admin`
  - Contraseña: `galgo2526`

Edita `src/main.cpp` si necesitas cambiar el broker o credenciales MQTT.

Los topics construidos son:
- `ETSIIAB/emotibit/<MAC>/data`
- `ETSIIAB/emotibit/<MAC>/status`

**Formato de los mensajes**
- `data`: JSON con timestamps y arrays para PPG, EDA, IMU, etc.
- `status`: heartbeat con RSSI, batería, heap y tasas de muestreo.

**Depuración**
- Monitor serie a `2000000` bps (`SERIAL_BAUD` en `src/main.cpp`).

**Notas**
- `EmotiBit` maneja la conexión WiFi mediante `config.txt` en SD.
- MQTT se configura en el código; podrías externalizarlo si lo deseas.

**Contacto**
- Repo remoto: https://github.com/marchanero/galgo-school-emotibiit.git

---
Documentación mínima añadida por automatización. Ajusta y expande según necesidades del proyecto.
