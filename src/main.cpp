#include <Arduino.h>
#include <SPI.h>
#include "EmotiBit.h"
// heartRate.h ya está incluido por EmotiBit.h (checkForBeat para cálculo de HR/IBI)
#include "DigitalFilter.h"  // Para filtros IIR
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#define SerialUSB SERIAL_PORT_USBVIRTUAL
const uint32_t SERIAL_BAUD = 2000000;

// ============================================================
//                    CONFIGURACIÓN MQTT
// ============================================================

const char *mqtt_broker   = "192.168.50.1";
const int   mqtt_port     = 1883;
const char *mqtt_username = "admin";
const char *mqtt_password = "galgo2526";

// Intervalos de publicación
const uint32_t PUBLISH_INTERVAL_MS = 100;    // Datos cada 100ms (más frecuente para mayor precisión)
const uint32_t HEARTBEAT_INTERVAL_MS = 5000; // Status cada 5s
const uint32_t LOG_INTERVAL_MS = 10000;      // Resumen cada 10s

// ============================================================
//                    TASAS DE MUESTREO EMOTIBIT (de EmotiBit.h)
// ============================================================
// BASE_SAMPLING_FREQ = 150 Hz (frecuencia base del timer ISR)
//
// Divisores y tasas efectivas:
// - PPG_SAMPLING_DIV = 2      -> 150/2 = 75 Hz (sensor MAX30101: 400Hz/16avg)
// - EDA_SAMPLING_DIV = 2      -> 150/2 = 75 Hz
// - IMU_SAMPLING_DIV = 2      -> 150/2 = 75 Hz (BMI160 acc/gyr + BMM150 mag)
// - TEMPERATURE_0_SAMPLING_DIV = 10 -> 150/10 = 15 Hz (Si7013)
// - THERMOPILE_SAMPLING_DIV = 20    -> 150/20 = 7.5 Hz (MLX90632)
// - BATTERY_SAMPLING_DIV = 50       -> 150/50 = 3 Hz
//
// El sensor IMU está configurado a 25Hz en imuSettings (BMI160_ACCEL_RATE_25HZ)
// pero se lee a 75Hz, por lo que puede haber datos repetidos.

const float SAMPLE_RATE_PPG = 75.0;   // Hz (lectura a 75Hz del sensor)
const float SAMPLE_RATE_EDA = 75.0;   // Hz
const float SAMPLE_RATE_IMU = 25.0;   // Hz (sensor configurado a 25Hz, aunque se lee a 75Hz)
const float SAMPLE_RATE_TEMP = 7.5;   // Hz (thermopile MLX90632)

// ============================================================
//                    VARIABLES GLOBALES
// ============================================================

EmotiBit emotibit;
const size_t dataSize = EmotiBit::MAX_DATA_BUFFER_SIZE;

// Buffers para cada tipo de dato
float bufPpgGreen[dataSize], bufPpgRed[dataSize], bufPpgIR[dataSize];
float bufEda[dataSize];
float bufTemp[dataSize];
float bufAccelX[dataSize], bufAccelY[dataSize], bufAccelZ[dataSize];
float bufGyroX[dataSize], bufGyroY[dataSize], bufGyroZ[dataSize];
float bufMagX[dataSize], bufMagY[dataSize], bufMagZ[dataSize];
// Timestamps por sensor (del EmotiBit)
uint32_t tsPpgG, tsPpgR, tsPpgIR;
uint32_t tsEda, tsTemp;
uint32_t tsAccX, tsAccY, tsAccZ;
uint32_t tsGyrX, tsGyrY, tsGyrZ;
uint32_t tsMagX, tsMagY, tsMagZ;

// ============================================================
//                    HEART RATE / IBI CALCULATION (v2 - Profesional)
// ============================================================
// Algoritmo basado en investigación científica:
// - Canal GREEN (menos susceptible a artefactos de movimiento)
// - Filtro Bandpass Butterworth 0.5-4 Hz (estándar clínico)
// - Slope Sum Function (SSF) para detección de picos
// - Umbral adaptativo y validación con mediana

// Filtros Butterworth Bandpass (0.5-4 Hz) usando cascada highpass + lowpass
// Frecuencia de corte: 0.5 Hz (elimina deriva) y 4 Hz (elimina ruido/movimiento)
DigitalFilter ppgHighpassFilter(DigitalFilter::FilterType::IIR_HIGHPASS, SAMPLE_RATE_PPG, 0.5f);
DigitalFilter ppgLowpassFilter(DigitalFilter::FilterType::IIR_LOWPASS, SAMPLE_RATE_PPG, 4.0f);

// Parámetros del algoritmo
const float PPG_TIME_PERIOD_MS = (1.0f / SAMPLE_RATE_PPG) * 1000.0f;  // ~13.33 ms

// Rangos fisiológicos válidos para HR (40-180 BPM)
const float HR_MIN_BPM = 40.0f;
const float HR_MAX_BPM = 180.0f;
const float IBI_MIN_MS = 333.0f;   // 60000/180 = 333ms (180 BPM max)
const float IBI_MAX_MS = 1500.0f;  // 60000/40 = 1500ms (40 BPM min)

// Período refractario (tiempo mínimo entre latidos detectados)
const uint32_t REFRACTORY_PERIOD_MS = 300;  // 300ms = 200 BPM max teórico

// Slope Sum Function (SSF) - ventana de muestras
const size_t SSF_WINDOW_SIZE = 6;  // ~80ms a 75Hz
float ssfBuffer[SSF_WINDOW_SIZE] = {0};
size_t ssfIndex = 0;

// Buffer circular para IBIs (para calcular mediana)
const size_t IBI_BUFFER_SIZE = 8;
float ibiBuffer[IBI_BUFFER_SIZE] = {0};
size_t ibiBufferIndex = 0;
size_t ibiBufferCount = 0;

// Variables de estado
uint32_t lastBeatTimeMs = 0;
uint32_t sampleCount = 0;
float lastFilteredValue = 0;
bool wasAboveThreshold = false;

// Umbral adaptativo
float signalRunningMean = 0;
float signalRunningMax = 0;
const float ADAPTIVE_ALPHA = 0.02f;  // Factor de suavizado para media móvil

// Últimos valores calculados de HR/IBI
float lastHeartRate = 0;
float lastIBI = 0;
uint32_t lastBeatTimestamp = 0;
bool newBeatDetected = false;

// ============================================================
//                    FUNCIONES HR AUXILIARES
// ============================================================

// Calcular Slope Sum Function (SSF) - realza pendientes ascendentes
float calculateSSF(float newSample) {
  // Almacenar muestra
  float oldSample = ssfBuffer[ssfIndex];
  ssfBuffer[ssfIndex] = newSample;
  ssfIndex = (ssfIndex + 1) % SSF_WINDOW_SIZE;

  // Calcular suma de pendientes positivas
  float ssf = 0;
  for (size_t i = 1; i < SSF_WINDOW_SIZE; i++) {
    size_t currIdx = (ssfIndex + i) % SSF_WINDOW_SIZE;
    size_t prevIdx = (ssfIndex + i - 1) % SSF_WINDOW_SIZE;
    float slope = ssfBuffer[currIdx] - ssfBuffer[prevIdx];
    if (slope > 0) {
      ssf += slope;
    }
  }
  return ssf;
}

// Calcular mediana de los últimos IBIs
float calculateMedianIBI() {
  if (ibiBufferCount == 0) return 0;

  // Copiar buffer para ordenar
  float sorted[IBI_BUFFER_SIZE];
  size_t count = min(ibiBufferCount, IBI_BUFFER_SIZE);
  for (size_t i = 0; i < count; i++) {
    sorted[i] = ibiBuffer[i];
  }

  // Ordenar (bubble sort simple, buffer pequeño)
  for (size_t i = 0; i < count - 1; i++) {
    for (size_t j = 0; j < count - i - 1; j++) {
      if (sorted[j] > sorted[j + 1]) {
        float temp = sorted[j];
        sorted[j] = sorted[j + 1];
        sorted[j + 1] = temp;
      }
    }
  }

  // Retornar mediana
  if (count % 2 == 0) {
    return (sorted[count / 2 - 1] + sorted[count / 2]) / 2.0f;
  } else {
    return sorted[count / 2];
  }
}

// Añadir IBI al buffer circular
void addIBIToBuffer(float ibi) {
  ibiBuffer[ibiBufferIndex] = ibi;
  ibiBufferIndex = (ibiBufferIndex + 1) % IBI_BUFFER_SIZE;
  if (ibiBufferCount < IBI_BUFFER_SIZE) {
    ibiBufferCount++;
  }
}

// Validar IBI contra mediana (rechazar outliers)
bool isValidIBI(float ibi) {
  // Siempre aceptar si no hay historia
  if (ibiBufferCount < 3) return true;

  float median = calculateMedianIBI();
  float tolerance = median * 0.25f;  // ±25% de tolerancia
  return (ibi >= median - tolerance && ibi <= median + tolerance);
}

// Topics MQTT
String topic_data;
String topic_status;
String deviceMAC = "";

// MQTT Client
WiFiClient espClient;
PubSubClient client(espClient);

// Timers
uint32_t lastPublish = 0;
uint32_t lastHeartbeat = 0;
uint32_t lastLogSummary = 0;

// Contadores y estadísticas
uint32_t packetSequence = 0;
uint32_t packetsOK = 0;
uint32_t packetsFail = 0;
uint32_t totalBytesSent = 0;
uint32_t mqttReconnects = 0;

// Buffer JSON (aumentado para incluir más datos)
JsonDocument jsonDoc;

// Estado
int8_t wifiRSSI = 0;
float lastBatteryVoltage = -1;
int lastBatteryPercent = -1;

// Últimos valores de sensores (para mostrar en resumen)
struct LastSensorValues {
  float ppgGreen = 0, ppgRed = 0, ppgIR = 0;
  float eda = 0;
  float temp = 0;
  float accX = 0, accY = 0, accZ = 0;
  float gyrX = 0, gyrY = 0, gyrZ = 0;
  float magX = 0, magY = 0, magZ = 0;
  float heartRate = 0, ibi = 0;  // BPM e Inter-Beat Interval
  size_t nPpg = 0, nEda = 0, nTemp = 0, nAcc = 0, nGyr = 0, nMag = 0;
  size_t nHR = 0, nIBI = 0;  // Contadores para HR e IBI
} lastValues;

// ============================================================
//                    UTILIDADES
// ============================================================

String getTimeStr() {
  uint32_t ms = millis();
  uint32_t s = ms / 1000;
  uint32_t m = s / 60;
  uint32_t h = m / 60;
  char buf[12];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d.%03d",
           (int)(h % 24), (int)(m % 60), (int)(s % 60), (int)(ms % 1000));
  return String(buf);
}

String getDeviceMAC() {
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X%02X%02X%02X%02X%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

void logInfo(const char* tag, const char* format, ...) {
  char buf[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);
  Serial.printf("[%s] [%s] %s\n", getTimeStr().c_str(), tag, buf);
}

void logError(const char* tag, const char* format, ...) {
  char buf[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);
  Serial.printf("[%s] [%s] ERROR: %s\n", getTimeStr().c_str(), tag, buf);
}

void logWarn(const char* tag, const char* format, ...) {
  char buf[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);
  Serial.printf("[%s] [%s] WARN: %s\n", getTimeStr().c_str(), tag, buf);
}

void printSeparator(char c = '-', int len = 50) {
  for (int i = 0; i < len; i++) Serial.print(c);
  Serial.println();
}

void printHeader(const char* title) {
  Serial.println();
  printSeparator('=', 50);
  Serial.printf("  %s\n", title);
  printSeparator('=', 50);
}

// ============================================================
//                    CONEXIÓN MQTT
// ============================================================

void ensureMqtt() {
  if (client.connected()) return;
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  logInfo("MQTT", "Conectando a %s:%d...", mqtt_broker, mqtt_port);

  String cid = "emotibit-" + deviceMAC;
  if (client.connect(cid.c_str(), mqtt_username, mqtt_password)) {
    mqttReconnects++;
    logInfo("MQTT", "Conectado! (reconexiones: %d)", mqttReconnects);
  } else {
    int state = client.state();
    const char* stateStr;
    switch(state) {
      case -4: stateStr = "TIMEOUT"; break;
      case -3: stateStr = "LOST_CONNECTION"; break;
      case -2: stateStr = "CONNECT_FAILED"; break;
      case -1: stateStr = "DISCONNECTED"; break;
      case 1:  stateStr = "BAD_PROTOCOL"; break;
      case 2:  stateStr = "BAD_CLIENT_ID"; break;
      case 3:  stateStr = "UNAVAILABLE"; break;
      case 4:  stateStr = "BAD_CREDENTIALS"; break;
      case 5:  stateStr = "UNAUTHORIZED"; break;
      default: stateStr = "UNKNOWN"; break;
    }
    logError("MQTT", "Fallo conexion: %s (code=%d)", stateStr, state);
  }
}

// ============================================================
//                    AÑADIR ARRAY AL JSON (OPTIMIZADO)
// ============================================================

void addArrayToJson(JsonObject& obj, const char* key, float* data, size_t n, unsigned int precision = 2) {
  if (n == 0) return;
  JsonArray arr = obj[key].to<JsonArray>();
  for (size_t i = 0; i < n; i++) {
    arr.add(serialized(String(data[i], precision)));
  }
}

// ============================================================
//                    PUBLICAR DATOS
// ============================================================

void publicarDatos() {
  if (!client.connected()) {
    packetsFail++;
    return;
  }

  // Leer todos los sensores CON TIMESTAMPS
  // El timestamp es el momento en que se tomó la última muestra del buffer
  size_t nPpgG = emotibit.readData(EmotiBit::DataType::PPG_GREEN, bufPpgGreen, dataSize, tsPpgG);
  size_t nPpgR = emotibit.readData(EmotiBit::DataType::PPG_RED, bufPpgRed, dataSize, tsPpgR);
  size_t nPpgIR = emotibit.readData(EmotiBit::DataType::PPG_INFRARED, bufPpgIR, dataSize, tsPpgIR);
  size_t nEda = emotibit.readData(EmotiBit::DataType::EDA, bufEda, dataSize, tsEda);
  size_t nTemp = emotibit.readData(EmotiBit::DataType::THERMOPILE, bufTemp, dataSize, tsTemp);
  size_t nAccX = emotibit.readData(EmotiBit::DataType::ACCELEROMETER_X, bufAccelX, dataSize, tsAccX);
  size_t nAccY = emotibit.readData(EmotiBit::DataType::ACCELEROMETER_Y, bufAccelY, dataSize, tsAccY);
  size_t nAccZ = emotibit.readData(EmotiBit::DataType::ACCELEROMETER_Z, bufAccelZ, dataSize, tsAccZ);
  size_t nGyrX = emotibit.readData(EmotiBit::DataType::GYROSCOPE_X, bufGyroX, dataSize, tsGyrX);
  size_t nGyrY = emotibit.readData(EmotiBit::DataType::GYROSCOPE_Y, bufGyroY, dataSize, tsGyrY);
  size_t nGyrZ = emotibit.readData(EmotiBit::DataType::GYROSCOPE_Z, bufGyroZ, dataSize, tsGyrZ);
  size_t nMagX = emotibit.readData(EmotiBit::DataType::MAGNETOMETER_X, bufMagX, dataSize, tsMagX);
  size_t nMagY = emotibit.readData(EmotiBit::DataType::MAGNETOMETER_Y, bufMagY, dataSize, tsMagY);
  size_t nMagZ = emotibit.readData(EmotiBit::DataType::MAGNETOMETER_Z, bufMagZ, dataSize, tsMagZ);

  // ============================================================
  // Calcular Heart Rate / IBI usando PPG GREEN (v2 - Profesional)
  // Pipeline: Bandpass Filter → SSF → Peak Detection → IBI → HR
  // ============================================================
  newBeatDetected = false;
  size_t nHR = 0, nIBI = 0;

  // Usar GREEN (menos susceptible a artefactos de movimiento)
  if (nPpgG > 0) {
    uint32_t currentTimeMs = millis();

    for (size_t i = 0; i < nPpgG; i++) {
      sampleCount++;

      // 1. Filtro Bandpass (0.5-4 Hz) usando cascada HP + LP
      float filtered = ppgHighpassFilter.filter(bufPpgGreen[i]);
      filtered = ppgLowpassFilter.filter(filtered);

      // 2. Slope Sum Function (SSF) - realza pendientes ascendentes
      float ssf = calculateSSF(filtered);

      // 3. Actualizar estadísticas adaptativas
      signalRunningMean = signalRunningMean * (1.0f - ADAPTIVE_ALPHA) + ssf * ADAPTIVE_ALPHA;
      if (ssf > signalRunningMax) {
        signalRunningMax = ssf;
      } else {
        signalRunningMax = signalRunningMax * 0.999f;  // Decay lento
      }

      // 4. Umbral adaptativo
      float threshold = signalRunningMean + 0.4f * (signalRunningMax - signalRunningMean);

      // 5. Detección de pico (cruce de umbral descendente = pico detectado)
      bool isAboveThreshold = (ssf > threshold);
      bool peakDetected = (wasAboveThreshold && !isAboveThreshold && ssf > signalRunningMean * 1.5f);
      wasAboveThreshold = isAboveThreshold;

      // 6. Verificar período refractario
      uint32_t timeSinceLastBeat = currentTimeMs - lastBeatTimeMs;

      if (peakDetected && timeSinceLastBeat >= REFRACTORY_PERIOD_MS) {
        // Calcular IBI
        float ibi = (float)timeSinceLastBeat;

        // Validar rango fisiológico
        if (ibi >= IBI_MIN_MS && ibi <= IBI_MAX_MS) {
          // Validar contra mediana de IBIs anteriores
          if (isValidIBI(ibi)) {
            // Calcular timestamp del latido
            uint32_t timeAdjustment = (nPpgG - i - 1) * PPG_TIME_PERIOD_MS;
            uint32_t beatTime = tsPpgG - timeAdjustment;

            // Añadir IBI al buffer para futuras validaciones
            addIBIToBuffer(ibi);

            // Calcular HR desde mediana de IBIs (más estable)
            float medianIBI = calculateMedianIBI();
            float hr = 60000.0f / medianIBI;

            // Guardar valores
            lastHeartRate = hr;
            lastIBI = ibi;
            lastBeatTimestamp = beatTime;
            lastBeatTimeMs = currentTimeMs;
            newBeatDetected = true;
            nHR = 1;
            nIBI = 1;
          }
        }

        // Actualizar tiempo del último latido aunque no sea válido
        // para mantener el período refractario correcto
        if (ibi >= IBI_MIN_MS) {
          lastBeatTimeMs = currentTimeMs;
        }
      }
    }
  }

  // Total de muestras
  size_t totalSamples = nPpgG + nPpgR + nPpgIR + nEda + nTemp +
                        nAccX + nAccY + nAccZ + nGyrX + nGyrY + nGyrZ +
                        nMagX + nMagY + nMagZ;

  if (totalSamples == 0) {
    return; // Sin datos, no publicar
  }

  // Guardar últimos valores para el resumen
  if (nPpgG > 0) lastValues.ppgGreen = bufPpgGreen[nPpgG - 1];
  if (nPpgR > 0) lastValues.ppgRed = bufPpgRed[nPpgR - 1];
  if (nPpgIR > 0) lastValues.ppgIR = bufPpgIR[nPpgIR - 1];
  if (nEda > 0) lastValues.eda = bufEda[nEda - 1];
  if (nTemp > 0) lastValues.temp = bufTemp[nTemp - 1];
  if (nAccX > 0) lastValues.accX = bufAccelX[nAccX - 1];
  if (nAccY > 0) lastValues.accY = bufAccelY[nAccY - 1];
  if (nAccZ > 0) lastValues.accZ = bufAccelZ[nAccZ - 1];
  if (nGyrX > 0) lastValues.gyrX = bufGyroX[nGyrX - 1];
  if (nGyrY > 0) lastValues.gyrY = bufGyroY[nGyrY - 1];
  if (nGyrZ > 0) lastValues.gyrZ = bufGyroZ[nGyrZ - 1];
  if (nMagX > 0) lastValues.magX = bufMagX[nMagX - 1];
  if (nMagY > 0) lastValues.magY = bufMagY[nMagY - 1];
  if (nMagZ > 0) lastValues.magZ = bufMagZ[nMagZ - 1];
  if (newBeatDetected) {
    lastValues.heartRate = lastHeartRate;
    lastValues.ibi = lastIBI;
  }
  lastValues.nPpg = nPpgG;
  lastValues.nEda = nEda;
  lastValues.nTemp = nTemp;
  lastValues.nAcc = nAccX;
  lastValues.nGyr = nGyrX;
  lastValues.nMag = nMagX;
  lastValues.nHR = nHR;
  lastValues.nIBI = nIBI;

  // Construir JSON
  jsonDoc.clear();

  // Metadata del paquete
  jsonDoc["ts"] = millis();  // Timestamp del dispositivo (ms desde boot)
  jsonDoc["seq"] = packetSequence++;
  jsonDoc["type"] = "emotibit";

  // PPG - Fotopletismografía (para ritmo cardíaco, SpO2)
  // Unidades: ADC counts (valores crudos del sensor MAX30101)
  if (nPpgG > 0 || nPpgR > 0 || nPpgIR > 0) {
    JsonObject ppg = jsonDoc["ppg"].to<JsonObject>();
    ppg["hz"] = SAMPLE_RATE_PPG;
    if (nPpgG > 0) {
      ppg["ts_g"] = tsPpgG;
      addArrayToJson(ppg, "g", bufPpgGreen, nPpgG, 0);  // Valores enteros grandes
    }
    if (nPpgR > 0) {
      ppg["ts_r"] = tsPpgR;
      addArrayToJson(ppg, "r", bufPpgRed, nPpgR, 0);
    }
    if (nPpgIR > 0) {
      ppg["ts_ir"] = tsPpgIR;
      addArrayToJson(ppg, "ir", bufPpgIR, nPpgIR, 0);
    }
  }

  // EDA - Actividad Electrodérmica (conductancia de piel)
  // Unidades: microSiemens (uS)
  if (nEda > 0) {
    JsonObject eda = jsonDoc["eda"].to<JsonObject>();
    eda["hz"] = SAMPLE_RATE_EDA;
    eda["ts"] = tsEda;
    addArrayToJson(eda, "uS", bufEda, nEda, 4);  // microSiemens, 4 decimales
  }

  // Temperatura de piel (termopila MLX90632)
  // Unidades: Celsius
  if (nTemp > 0) {
    JsonObject temp = jsonDoc["temp"].to<JsonObject>();
    temp["hz"] = SAMPLE_RATE_TEMP;
    temp["ts"] = tsTemp;
    addArrayToJson(temp, "c", bufTemp, nTemp, 2);  // Celsius, 2 decimales
  }

  // Acelerómetro (BMI160)
  // Unidades: g (gravedad, 1g = 9.81 m/s²)
  if (nAccX > 0 || nAccY > 0 || nAccZ > 0) {
    JsonObject acc = jsonDoc["acc"].to<JsonObject>();
    acc["hz"] = SAMPLE_RATE_IMU;
    if (nAccX > 0) {
      acc["ts"] = tsAccX;
      addArrayToJson(acc, "x", bufAccelX, nAccX, 4);
      addArrayToJson(acc, "y", bufAccelY, nAccY, 4);
      addArrayToJson(acc, "z", bufAccelZ, nAccZ, 4);
    }
  }

  // Giroscopio (BMI160)
  // Unidades: dps (degrees per second)
  if (nGyrX > 0 || nGyrY > 0 || nGyrZ > 0) {
    JsonObject gyr = jsonDoc["gyr"].to<JsonObject>();
    gyr["hz"] = SAMPLE_RATE_IMU;
    if (nGyrX > 0) {
      gyr["ts"] = tsGyrX;
      addArrayToJson(gyr, "x", bufGyroX, nGyrX, 2);
      addArrayToJson(gyr, "y", bufGyroY, nGyrY, 2);
      addArrayToJson(gyr, "z", bufGyroZ, nGyrZ, 2);
    }
  }

  // Magnetómetro (BMM150)
  // Unidades: uT (microTesla)
  if (nMagX > 0 || nMagY > 0 || nMagZ > 0) {
    JsonObject mag = jsonDoc["mag"].to<JsonObject>();
    mag["hz"] = SAMPLE_RATE_IMU;
    if (nMagX > 0) {
      mag["ts"] = tsMagX;
      addArrayToJson(mag, "x", bufMagX, nMagX, 1);
      addArrayToJson(mag, "y", bufMagY, nMagY, 1);
      addArrayToJson(mag, "z", bufMagZ, nMagZ, 1);
    }
  }

  // Heart Rate (BPM) e Inter-Beat Interval (ms)
  // NOTA: Estos son datos APERIÓDICOS - solo se generan cuando se detecta un latido
  // Unidades: BPM (beats per minute), IBI en milisegundos
  if (newBeatDetected) {
    JsonObject hr = jsonDoc["hr"].to<JsonObject>();
    hr["ts"] = lastBeatTimestamp;
    hr["bpm"] = serialized(String(lastHeartRate, 1));  // BPM con 1 decimal
    hr["ibi"] = (int)lastIBI;  // IBI en ms (entero)
  }

  // Serializar y publicar
  String payload;
  serializeJson(jsonDoc, payload);

  if (client.publish(topic_data.c_str(), payload.c_str(), false)) {
    packetsOK++;
    totalBytesSent += payload.length();

    // Log compacto
    Serial.printf("[%s] #%lu | %4d B | PPG:%d/%d/%d EDA:%d T:%d ACC:%d GYR:%d MAG:%d HR:%d\n",
                  getTimeStr().c_str(),
                  packetSequence - 1,
                  payload.length(),
                  nPpgG, nPpgR, nPpgIR,
                  nEda, nTemp, nAccX, nGyrX, nMagX, nHR);
  } else {
    packetsFail++;
    logError("DATA", "Fallo pub seq=%lu (%d bytes)", packetSequence - 1, payload.length());
  }
}

// ============================================================
//                    PUBLICAR HEARTBEAT/STATUS
// ============================================================

int voltageToPercent(float voltage) {
  if (voltage >= 4.2) return 100;
  if (voltage <= 3.0) return 0;
  if (voltage >= 4.0) return 80 + (int)((voltage - 4.0) * 100);
  if (voltage >= 3.8) return 40 + (int)((voltage - 3.8) * 200);
  if (voltage >= 3.6) return 15 + (int)((voltage - 3.6) * 125);
  return (int)((voltage - 3.0) * 25);
}

void publicarHeartbeat() {
  if (!client.connected()) return;

  wifiRSSI = WiFi.RSSI();

  // Leer batería
  float batBuf[8];
  size_t nVolt = emotibit.readData(EmotiBit::DataType::BATTERY_VOLTAGE, batBuf, 8);
  if (nVolt > 0) {
    lastBatteryVoltage = batBuf[nVolt - 1];
    lastBatteryPercent = voltageToPercent(lastBatteryVoltage);
  } else {
    size_t nPct = emotibit.readData(EmotiBit::DataType::BATTERY_PERCENT, batBuf, 8);
    if (nPct > 0) {
      lastBatteryPercent = (int)batBuf[nPct - 1];
    }
  }

  jsonDoc.clear();
  jsonDoc["ts"] = millis();
  jsonDoc["type"] = "emotibit";
  jsonDoc["status"] = "online";
  jsonDoc["rssi"] = wifiRSSI;
  jsonDoc["seq"] = packetSequence;
  jsonDoc["heap"] = ESP.getFreeHeap();
  jsonDoc["uptime"] = millis() / 1000;

  // Info de tasas de muestreo para el receptor
  JsonObject rates = jsonDoc["rates"].to<JsonObject>();
  rates["ppg"] = SAMPLE_RATE_PPG;
  rates["eda"] = SAMPLE_RATE_EDA;
  rates["imu"] = SAMPLE_RATE_IMU;
  rates["temp"] = SAMPLE_RATE_TEMP;

  if (lastBatteryVoltage > 0) {
    jsonDoc["batV"] = serialized(String(lastBatteryVoltage, 2));
  }
  if (lastBatteryPercent >= 0) {
    jsonDoc["bat"] = lastBatteryPercent;
  }

  String payload;
  serializeJson(jsonDoc, payload);

  if (client.publish(topic_status.c_str(), payload.c_str(), true)) {
    logInfo("STATUS", "RSSI:%d dBm | Heap:%d | Bat:%.2fV (%d%%)",
            wifiRSSI, ESP.getFreeHeap(), lastBatteryVoltage, lastBatteryPercent);
  }
}

// ============================================================
//                    LOG RESUMEN PERIODICO
// ============================================================

void printLogSummary() {
  printSeparator('=', 70);
  Serial.printf("[%s] RESUMEN - Ultimos %d segundos\n", getTimeStr().c_str(), LOG_INTERVAL_MS / 1000);
  printSeparator('-', 70);

  Serial.println("  TRANSMISION:");
  Serial.printf("    Paquetes OK: %lu | Fallos: %lu | Ratio: %.1f%%\n",
                packetsOK, packetsFail,
                packetsOK + packetsFail > 0 ? 100.0 * packetsOK / (packetsOK + packetsFail) : 0);
  Serial.printf("    Bytes enviados: %lu | Promedio: %lu B/pkt\n",
                totalBytesSent, packetsOK > 0 ? totalBytesSent / packetsOK : 0);

  Serial.println("  SISTEMA:");
  Serial.printf("    WiFi RSSI: %d dBm | MQTT reconex: %lu\n", wifiRSSI, mqttReconnects);
  Serial.printf("    Heap libre: %d bytes | Bateria: %.2fV (%d%%)\n",
                ESP.getFreeHeap(), lastBatteryVoltage, lastBatteryPercent);

  printSeparator('-', 70);
  Serial.println("  ULTIMOS VALORES:");
  Serial.printf("    PPG:  G=%.0f R=%.0f IR=%.0f (n=%d)\n",
                lastValues.ppgGreen, lastValues.ppgRed, lastValues.ppgIR, lastValues.nPpg);
  Serial.printf("    EDA:  %.4f uS (n=%d)\n", lastValues.eda, lastValues.nEda);
  Serial.printf("    TEMP: %.2f C (n=%d)\n", lastValues.temp, lastValues.nTemp);
  Serial.printf("    ACC:  X=%.3f Y=%.3f Z=%.3f g (n=%d)\n",
                lastValues.accX, lastValues.accY, lastValues.accZ, lastValues.nAcc);
  Serial.printf("    GYR:  X=%.2f Y=%.2f Z=%.2f dps (n=%d)\n",
                lastValues.gyrX, lastValues.gyrY, lastValues.gyrZ, lastValues.nGyr);
  Serial.printf("    MAG:  X=%.1f Y=%.1f Z=%.1f uT (n=%d)\n",
                lastValues.magX, lastValues.magY, lastValues.magZ, lastValues.nMag);
  Serial.printf("    HR:   %.1f BPM | IBI: %.0f ms (n=%d/%d)\n",
                lastValues.heartRate, lastValues.ibi, lastValues.nHR, lastValues.nIBI);

  printSeparator('=', 70);
  Serial.println();

  // Reset contadores
  packetsOK = 0;
  packetsFail = 0;
  totalBytesSent = 0;
}

// ============================================================
//                    BOTONES EMOTIBIT
// ============================================================

void onShortButtonPress() {
  if (emotibit.getPowerMode() == EmotiBit::PowerMode::NORMAL_POWER) {
    emotibit.setPowerMode(EmotiBit::PowerMode::WIRELESS_OFF);
    logInfo("BUTTON", "Modo: WIRELESS_OFF");
  } else {
    emotibit.setPowerMode(EmotiBit::PowerMode::NORMAL_POWER);
    logInfo("BUTTON", "Modo: NORMAL_POWER");
  }
}

void onLongButtonPress() {
  logInfo("BUTTON", "Entrando en modo SLEEP...");
  emotibit.sleep();
}

// ============================================================
//                    SETUP
// ============================================================

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(2000);

  printHeader("EmotiBit MQTT v3.2 (HR Pro)");
  Serial.printf("  Build: %s %s\n", __DATE__, __TIME__);
  Serial.printf("  Intervalo datos: %d ms\n", PUBLISH_INTERVAL_MS);
  Serial.printf("  Intervalo status: %d ms\n", HEARTBEAT_INTERVAL_MS);
  printSeparator('-', 50);
  Serial.println("  TASAS DE MUESTREO:");
  Serial.printf("    PPG: %.1f Hz | EDA: %.1f Hz\n", SAMPLE_RATE_PPG, SAMPLE_RATE_EDA);
  Serial.printf("    IMU: %.1f Hz | Temp: %.1f Hz\n", SAMPLE_RATE_IMU, SAMPLE_RATE_TEMP);
  printSeparator('=', 50);
  Serial.println();

  // ========== INICIALIZAR EMOTIBIT ==========
  // EmotiBit maneja WiFi internamente usando config.txt en la SD
  // El archivo config.txt debe contener:
  // {"WifiCredentials": [{"ssid": "galgo-iot", "password": "goodlife"}]}

  logInfo("INIT", "Inicializando EmotiBit...");
  logInfo("INIT", "WiFi se configura desde config.txt en SD card");

  String inoFilename = __FILE__;
  inoFilename.replace("/", "\\");
  if (inoFilename.lastIndexOf("\\") != -1) {
    inoFilename = inoFilename.substring(inoFilename.lastIndexOf("\\") + 1, inoFilename.indexOf("."));
  }

  // setup() inicializa sensores Y conecta a WiFi usando credenciales de SD
  emotibit.setup(inoFilename);
  emotibit.setPowerMode(EmotiBit::PowerMode::NORMAL_POWER);
  emotibit.attachShortButtonPress(&onShortButtonPress);
  emotibit.attachLongButtonPress(&onLongButtonPress);

  logInfo("INIT", "EmotiBit inicializado OK");

  // Obtener MAC después de que WiFi esté configurado
  deviceMAC = getDeviceMAC();
  logInfo("INIT", "MAC: %s", deviceMAC.c_str());

  // Configurar topics MQTT
  topic_data = "ETSIIAB/emotibit/" + deviceMAC + "/data";
  topic_status = "ETSIIAB/emotibit/" + deviceMAC + "/status";

  // Esperar a que EmotiBit conecte WiFi
  logInfo("WIFI", "Esperando conexion WiFi...");
  int wifiWait = 0;
  while (WiFi.status() != WL_CONNECTED && wifiWait < 60) {
    delay(500);
    Serial.print(".");
    wifiWait++;
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiRSSI = WiFi.RSSI();
    logInfo("WIFI", "Conectado!");
    logInfo("WIFI", "  SSID: %s", WiFi.SSID().c_str());
    logInfo("WIFI", "  IP:   %s", WiFi.localIP().toString().c_str());
    logInfo("WIFI", "  RSSI: %d dBm", wifiRSSI);
  } else {
    logError("WIFI", "No conectado despues de %d segundos", wifiWait / 2);
  }

  // Configurar MQTT
  client.setServer(mqtt_broker, mqtt_port);
  client.setBufferSize(8192);
  ensureMqtt();

  // Publicar status inicial
  publicarHeartbeat();

  // Info final
  printHeader("CONFIGURACION LISTA");
  Serial.printf("  Topic datos:  %s\n", topic_data.c_str());
  Serial.printf("  Topic status: %s\n", topic_status.c_str());
  Serial.printf("  Broker MQTT:  %s:%d\n", mqtt_broker, mqtt_port);
  printSeparator('=', 50);
  Serial.println();

  logInfo("INIT", "Sistema listo - comenzando transmision");
  Serial.println();
}

// ============================================================
//                    LOOP
// ============================================================

void loop() {
  // CRÍTICO: update() lee los sensores y llena los buffers internos
  // Debe llamarse lo más frecuentemente posible
  emotibit.update();

  // Mantener conexión MQTT
  ensureMqtt();
  client.loop();

  const uint32_t now = millis();

  // Publicar datos de sensores
  if (now - lastPublish >= PUBLISH_INTERVAL_MS) {
    lastPublish = now;
    publicarDatos();
  }

  // Publicar heartbeat/status
  if (now - lastHeartbeat >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeat = now;
    publicarHeartbeat();
  }

  // Log resumen periódico
  if (now - lastLogSummary >= LOG_INTERVAL_MS) {
    lastLogSummary = now;
    printLogSummary();
  }
}
