// Board wiring and site configuration. Edit WIFI_* / MQTT_HOST before flashing.
#pragma once

// ---- network ----
#ifdef WOKWI
#define WIFI_SSID "Wokwi-GUEST"
#define WIFI_PASS ""
#define MQTT_HOST "broker.hivemq.com"  // public test broker reachable from Wokwi
#else
#define WIFI_SSID "your-ssid"
#define WIFI_PASS "your-password"
#define MQTT_HOST "192.168.1.10"       // laptop running mosquitto
#endif
#define MQTT_PORT 1883
#define DEVICE_ID "twindrip-01"

// ---- pins (ADC1 only: ADC2 is unusable while Wi-Fi is on) ----
#define PIN_PROBE1 34
#define PIN_PROBE2 35
#define PIN_HX711_DOUT 16
#define PIN_HX711_SCK 4
#define PIN_DHT 15
#define PIN_PUMP 26        // logic-level MOSFET gate, 100k pull-down on the board
#define PIN_FLOW 27        // YF-S401 hall flow sensor
#define PIN_FLOAT 25       // reservoir float switch to GND: LOW = water present
#define PIN_ALARM_LED 2
#define PIN_BUZZER 13
#define PIN_BUTTON 0       // BOOT button: long press clears latched faults

// ---- calibration defaults (overwritten from NVS after pilot calibration) ----
#define PROBE_DRY_RAW 3000.0f   // ADC counts in air-dry test soil
#define PROBE_WET_RAW 1300.0f   // ADC counts in saturated test soil
#define PROBE_RAIL_LOW 100      // below: short / missing supply
#define PROBE_RAIL_HIGH 3950    // above: open probe (input bias pulls to rail)
#define LOAD_SCALE 420.0f       // HX711 counts per gram (calibrate with a known mass)
#define FLOW_PULSES_PER_ML 5.88f  // YF-S401 ~5880 pulses/L, verify with a graduated cylinder
#define PUMP_EXPECTED_ML_S 10.0f
#define NO_FLOW_TIMEOUT_MS 3000

// ---- logging ----
#define LOG_CAPACITY 720        // 6 h of 30 s records kept in RAM while offline
