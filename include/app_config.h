#pragma once

#include <Arduino.h>

// ================= Slot Count =================
static constexpr uint8_t SLOT_COUNT = 4;

// ================= I2C =================
static constexpr uint8_t I2C_SDA = 21;
static constexpr uint8_t I2C_SCL = 22;

// Catatan: pin SPI VSPI default ESP32 (SCK=18, MISO=19, MOSI=23) dipakai
// Adafruit MAX31856 secara bawaan; tidak perlu konstanta sendiri.

// ================= MAX31856 CS =================
static constexpr uint8_t MAX31856_CS[SLOT_COUNT] = {5, 17, 16, 4};

// ================= ADS1115 =================
static constexpr uint8_t ADS_ADDR_ACS = 0x48;
static constexpr uint8_t ADS_ADDR_PRES = 0x49;

// ================= MQTT Topics =================
// Topik dibangun runtime: {TOPIC_PREFIX}{mqttClientId}/{telemetry|control|status|event}
// mqttClientId berasal dari secrets.h (per-device), jadi tiap unit unik.
// Contoh clientId "esp32_001" -> "/aira/sca3/esp32_001/telemetry"
static constexpr const char *TOPIC_PREFIX = "/aira/sca3/";

// ================= Job Limits =================
static constexpr uint32_t MAX_DURATION_S = 86400UL; // 24 jam

// ================= Runtime Config =================
struct AppConfig
{
    const char *wifiSsid;
    const char *wifiPass;

    const char *mqttHost;
    uint16_t mqttPort;
    const char *mqttClientId;
    const char *mqttUser;
    const char *mqttPass;

    float maxTempC;
    float maxCurrentA;
    float maxPressureBar;
    uint32_t sensorStaleTimeoutMs;

    float maxTotalCurrentA;
    float startMarginA;
    float slotNominalCurrentA[SLOT_COUNT];

    uint32_t telemetryIntervalRunningMs;
    uint32_t heartbeatIntervalIdleMs;
};

extern const AppConfig g_cfg;

// ================= Hardware Output Pins =================
extern const uint8_t SSR_PINS[SLOT_COUNT];

// ================= Analog Conversion Constants =================
extern const float ADS_LSB_V;
extern const float ADC_VREF;
extern const float ACS_SENSITIVITY_V_PER_A;
extern const float PRESS_V_MIN;
extern const float PRESS_V_MAX;
extern const float PRESS_RANGE_BAR;
