#include <Arduino.h>
#include <MQUnifiedsensor.h>

#define BOARD_TYPE          "ESP-32"
#define ADC_BIT_RES         12
#define VOLTAGE_RES         3.3

#define PIN_MQ135           34 // ADC1
#define PIN_MQ137           35 // ADC1

#define RATIO_MQ135_AIR     3.6
#define RATIO_MQ137_AIR     3.54

MQUnifiedsensor MQ135(BOARD_TYPE, VOLTAGE_RES, ADC_BIT_RES, PIN_MQ135, "MQ-135");
MQUnifiedsensor MQ137(BOARD_TYPE, VOLTAGE_RES, ADC_BIT_RES, PIN_MQ137, "MQ-137");

const unsigned long CAL_INTERVAL_MS = 250;
const int CAL_SAMPLES = 20;
const unsigned long PRINT_INTERVAL_MS = 100;

unsigned long lastCalMillis = 0;
int calSampleCount = 0;
const float R0_135 = 0.847f;
const float R0_137 = 1.563f;
float r0_135_sum = 0.0f;
float r0_137_sum = 0.0f;
bool calibrationDone = false;

unsigned long lastPrintMillis = 0;

void setup() {
  Serial.begin(115200);
  unsigned long startWait = millis();
  while (!Serial && (millis() - startWait < 1000)) {
    // Tunggu serial siap tanpa memblokir lebih dari 1 detik
  }

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  MQ135.setRegressionMethod(1); // 1 = Eksponensial: ppm = a * (Rs/R0)^b
  MQ135.setA(110.47);
  MQ135.setB(-2.862);
  MQ135.setRL(1.0); // Ubah ke 10.0 jika resistor SMD pada modul tertulis '103'
  MQ135.init();

  MQ137.setRegressionMethod(1);
  MQ137.setA(47.419);
  MQ137.setB(-3.417);
  MQ137.setRL(1.0); // Ubah ke 10.0 jika resistor SMD pada modul tertulis '103'
  MQ137.init();

  Serial.print("Kalibrasi R0 ESP32");
  lastCalMillis = millis();

  MQ135.setR0(R0_135);
  MQ137.setR0(R0_137);
  calibrationDone = true;
  Serial.println(" dilewati, pakai R0 tersimpan.");
}

void loop() {
  unsigned long now = millis();

  // Fase 1: Kalibrasi non-blocking setiap 250 ms sebanyak 20 sampel
  if (!calibrationDone) {
    if (now - lastCalMillis >= CAL_INTERVAL_MS) {
      lastCalMillis = now;

      MQ135.update();
      MQ137.update();
      r0_135_sum += MQ135.calibrate(RATIO_MQ135_AIR);
      r0_137_sum += MQ137.calibrate(RATIO_MQ137_AIR);
      calSampleCount++;

      Serial.print(".");

      if (calSampleCount >= CAL_SAMPLES) {
        MQ135.setR0(r0_135_sum / CAL_SAMPLES);
        MQ137.setR0(r0_137_sum / CAL_SAMPLES);
        calibrationDone = true;
        lastPrintMillis = now;

        Serial.println("\nKalibrasi selesai!");
        Serial.printf("[%lu ms] R0 MQ-135: %.3f | R0 MQ-137: %.3f\n",
                      now, MQ135.getR0(), MQ137.getR0());
      }
    }
    return;
  }

  // Fase 2: Pembacaan & serial print setiap 100 ms dengan millis()
  if (now - lastPrintMillis >= PRINT_INTERVAL_MS) {
    lastPrintMillis = now;

    MQ135.update();
    MQ137.update();

    float ppm_co2 = MQ135.readSensor();
    float ppm_nh3 = MQ137.readSensor();

    uint32_t mv_135 = analogReadMilliVolts(PIN_MQ135);
    uint32_t mv_137 = analogReadMilliVolts(PIN_MQ137);

    Serial.printf("[%lu ms] MQ-135: %.2f ppm (%.0f mV) | MQ-137 (NH3): %.2f ppm (%.0f mV)\n",
                  now, ppm_co2, (float)mv_135, ppm_nh3, (float)mv_137);
  }
}