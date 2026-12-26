// TwinDrip - ESP32 firmware.
//
// Three FreeRTOS tasks, so the network can never stall irrigation:
//   controlTask (core 1, prio 3): every 30 s read sensors -> TwinDripController
//   pumpTask    (core 1, prio 4): executes one metered pulse, flow-verified
//   commTask    (core 0, prio 1): Wi-Fi + MQTT, store-and-forward upload, commands
//
// Safety: pump pin is driven LOW before anything else and has a hardware
// pull-down; after any reset the controller enforces a soak-length cooldown and
// needs fresh valid readings. Learned twin parameters survive power loss (NVS).
#include <Arduino.h>
#include <ArduinoJson.h>
#include <DHTesp.h>
#include <HX711.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
#include <time.h>

#include "config.h"
#include "controller.h"
#include "ringlog.h"

static td::TwinDripController ctl;
static td::Params params = td::defaultParams();
static RingLog<LOG_CAPACITY> logbuf;
static Preferences nvs;
static HX711 scale;
static DHTesp dht;
static WiFiClient net;
static PubSubClient mqtt(net);

static QueueHandle_t pumpQ;                 // float ml requests
static volatile uint32_t flowPulses = 0;    // ISR counter
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static float deliveredSinceStep = 0;        // guarded by mux
static bool noFlowFlag = false;             // guarded by mux
static volatile bool pumpRunning = false;

static float probeDry[2] = {PROBE_DRY_RAW, PROBE_DRY_RAW};
static float probeWet[2] = {PROBE_WET_RAW, PROBE_WET_RAW};
static uint32_t lastCmdId = 0;

// ------------------------------------------------------------------ sensors --
static void IRAM_ATTR onFlowPulse() { flowPulses++; }

static int medianAdc(int pin) {
  int s[15];
  for (int i = 0; i < 15; i++) { s[i] = analogRead(pin); delayMicroseconds(200); }
  for (int i = 1; i < 15; i++)  // insertion sort, 15 samples
    for (int j = i; j > 0 && s[j - 1] > s[j]; j--) { int t = s[j]; s[j] = s[j - 1]; s[j - 1] = t; }
  return s[7];
}

// Calibrated relative moisture index (0 dry .. 100 wet). Out-of-range raw
// values are mapped to 130, which the core treats as a RANGE fault.
static float readProbe(int idx, int pin) {
  int raw = medianAdc(pin);
  if (raw < PROBE_RAIL_LOW || raw > PROBE_RAIL_HIGH) return 130.0f;
  return 100.0f * (probeDry[idx] - raw) / (probeDry[idx] - probeWet[idx]);
}

// ------------------------------------------------------------------- pump ----
static void pumpTask(void*) {
  float ml;
  for (;;) {
    if (xQueueReceive(pumpQ, &ml, portMAX_DELAY) != pdTRUE) continue;
    if (digitalRead(PIN_FLOAT) == HIGH) continue;  // reservoir empty: never start
    uint32_t start = millis();
    uint32_t p0 = flowPulses;
    uint32_t maxMs = (uint32_t)(ml / PUMP_EXPECTED_ML_S * 2000.0f) + NO_FLOW_TIMEOUT_MS;
    bool noFlow = false;
    pumpRunning = true;
    digitalWrite(PIN_PUMP, HIGH);
    float done = 0;
    for (;;) {
      vTaskDelay(pdMS_TO_TICKS(100));
#ifdef FLOW_SIM
      flowPulses += (uint32_t)(PUMP_EXPECTED_ML_S * FLOW_PULSES_PER_ML / 10.0f);
#endif
      done = (flowPulses - p0) / FLOW_PULSES_PER_ML;
      uint32_t el = millis() - start;
      if (done >= ml) break;
      if (el > NO_FLOW_TIMEOUT_MS && done < 1.0f) { noFlow = true; break; }  // dry run / blocked
      if (el > maxMs) break;                                                 // slow line: give up
      if (digitalRead(PIN_FLOAT) == HIGH) break;                             // ran dry mid-pulse
    }
    digitalWrite(PIN_PUMP, LOW);
    pumpRunning = false;
    portENTER_CRITICAL(&mux);
    deliveredSinceStep += done;
    noFlowFlag = noFlowFlag || noFlow;
    portEXIT_CRITICAL(&mux);
    Serial.printf("[pump] requested %.0f mL, delivered %.0f mL%s\n", ml, done, noFlow ? " NO FLOW" : "");
  }
}

// ---------------------------------------------------------------- control ----
static void saveTwin() {
  nvs.putFloat("a", ctl.twin().a());
  nvs.putFloat("g", ctl.twin().g());
  nvs.putInt("nD", ctl.twin().dryUpdates());
  nvs.putInt("nG", ctl.twin().gainUpdates());
}

static void controlTask(void*) {
  esp_task_wdt_add(NULL);
  TickType_t wake = xTaskGetTickCount();
  int lastSavedUpdates = ctl.twin().dryUpdates();
  for (;;) {
    td::Inputs in;
    in.t_s = millis() / 1000.0f;
    in.probe[0] = readProbe(0, PIN_PROBE1);
    in.probe[1] = readProbe(1, PIN_PROBE2);
    in.load_ok = scale.wait_ready_timeout(300);
    in.load_g = in.load_ok ? (float)scale.read_average(5) / LOAD_SCALE : 0;
    TempAndHumidity th = dht.getTempAndHumidity();
    in.env_ok = dht.getStatus() == DHTesp::ERROR_NONE;
    in.temp_c = th.temperature;
    in.rh_pct = th.humidity;
    in.reservoir_ok = digitalRead(PIN_FLOAT) == LOW;
    portENTER_CRITICAL(&mux);
    in.delivered_ml = deliveredSinceStep;
    deliveredSinceStep = 0;
    in.no_flow = noFlowFlag;
    noFlowFlag = false;
    portEXIT_CRITICAL(&mux);

    td::Outputs o = ctl.step(in);
    if (o.pulse_ml > 0 && !pumpRunning) xQueueSend(pumpQ, &o.pulse_ml, 0);

    bool alarm = o.alarms & (td::A_SENSOR_FAULT | td::A_MODALITY_CONFLICT | td::A_TWIN_ONLY |
                             td::A_RESERVOIR_EMPTY | td::A_NO_FLOW | td::A_NO_RESPONSE);
    digitalWrite(PIN_ALARM_LED, alarm);
    if (o.alarms & (td::A_SAFE_STOP | td::A_NO_FLOW)) tone(PIN_BUZZER, 2000, 200);

    Record r = {};
    r.t_s = (uint32_t)in.t_s;
    r.estimate = o.estimate; r.twin = o.twin; r.vpd = o.vpd_kpa; r.pulse_ml = o.pulse_ml;
    r.p1 = o.src[0]; r.p2 = o.src[1]; r.load = o.src[2];
    r.a = ctl.twin().a(); r.g = ctl.twin().g();
    r.alarms = o.alarms; r.mode = o.mode;
    r.f1 = o.faults[0]; r.f2 = o.faults[1]; r.fl = o.faults[2];
    logbuf.push(r);
    // Seq is persisted every 20 records; boot skips ahead 20 so numbers never repeat.
    if (logbuf.nextSeq() % 20 == 0) nvs.putUInt("seq", logbuf.nextSeq());

    // Persist learning roughly hourly (bounded flash wear).
    if (ctl.twin().dryUpdates() != lastSavedUpdates) {
      saveTwin();
      lastSavedUpdates = ctl.twin().dryUpdates();
    }
    // BOOT button held at a control tick: operator acknowledged and inspected.
    if (digitalRead(PIN_BUTTON) == LOW) {
      for (int i = 0; i < td::NSRC; i++) ctl.clearSource(i);
      ctl.clearLatched();
      Serial.println("[ctl] faults cleared by operator");
    }
    Serial.printf("[ctl] mode=%d est=%.1f twin=%.1f p1=%.1f p2=%.1f load=%.1f vpd=%.2f "
                  "faults=%d/%d/%d alarms=0x%02x pulse=%.0f\n",
                  o.mode, o.estimate, o.twin, o.src[0], o.src[1], o.src[2], o.vpd_kpa,
                  o.faults[0], o.faults[1], o.faults[2], o.alarms, o.pulse_ml);
    esp_task_wdt_reset();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS((uint32_t)(params.dt_s * 1000)));
  }
}

// ------------------------------------------------------------------- comms ---
static void onCommand(char* topic, byte* payload, unsigned int len) {
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) return;
  uint32_t id = doc["id"] | 0;
  uint32_t expires = doc["expires"] | 0;
  time_t now = time(nullptr);
  // Replay protection: ids must increase; commands carry an expiry so a command
  // queued by the broker during an outage is never executed late.
  if (id <= lastCmdId) return;
  if (now > 1700000000 && expires && (uint32_t)now > expires) return;
  lastCmdId = id;
  nvs.putUInt("cmd", lastCmdId);

  const char* cmd = doc["cmd"] | "";
  if (!strcmp(cmd, "clear_source")) ctl.clearSource(doc["src"] | 0);
  else if (!strcmp(cmd, "clear_latched")) ctl.clearLatched();
  else if (!strcmp(cmd, "recommission_load")) ctl.recommissionLoadCell();
  else if (!strcmp(cmd, "set_band")) ctl.setBand(doc["low"] | 45.0f, doc["high"] | 60.0f);
  else if (!strcmp(cmd, "manual_pulse") && ctl.mode() != td::MODE_SAFE_STOP) {
    float ml = doc["ml"] | 0.0f;
    if (ml > 0 && ml <= 300 && !pumpRunning) xQueueSend(pumpQ, &ml, 0);
  }
  Serial.printf("[mqtt] command %u %s\n", id, cmd);
}

static void commTask(void*) {
  char topicTel[64], topicCmd[64], topicState[64];
  snprintf(topicTel, sizeof topicTel, "twindrip/%s/telemetry", DEVICE_ID);
  snprintf(topicCmd, sizeof topicCmd, "twindrip/%s/cmd", DEVICE_ID);
  snprintf(topicState, sizeof topicState, "twindrip/%s/online", DEVICE_ID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  configTime(5 * 3600, 0, "pool.ntp.org");  // PKT, only used for command expiry
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onCommand);
  mqtt.setBufferSize(512);
  uint32_t lastTry = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      if (millis() - lastTry > 10000) { WiFi.reconnect(); lastTry = millis(); }
    } else if (!mqtt.connected()) {
      if (millis() - lastTry > 5000) {
        lastTry = millis();
        if (mqtt.connect(DEVICE_ID, topicState, 1, true, "0")) {
          mqtt.publish(topicState, "1", true);
          mqtt.subscribe(topicCmd, 1);
          Serial.printf("[mqtt] connected, %d records to upload\n", logbuf.pending());
        }
      }
    } else {
      mqtt.loop();
      Record r;
      // Drain the backlog a few records per loop so commands stay responsive.
      for (int k = 0; k < 10 && logbuf.peek(&r); k++) {
        char js[400];
        snprintf(js, sizeof js,
                 "{\"seq\":%u,\"t\":%u,\"mode\":%u,\"est\":%.2f,\"twin\":%.2f,\"p1\":%.2f,"
                 "\"p2\":%.2f,\"load\":%.2f,\"vpd\":%.3f,\"pulse\":%.0f,\"a\":%.4f,\"g\":%.5f,"
                 "\"faults\":[%u,%u,%u],\"alarms\":%u,\"backlog\":%d}",
                 r.seq, r.t_s, r.mode, r.estimate, r.twin, r.p1, r.p2, r.load, r.vpd, r.pulse_ml,
                 r.a, r.g, r.f1, r.f2, r.fl, r.alarms, logbuf.pending() - 1);
        if (!mqtt.publish(topicTel, js)) break;  // keep it for the next attempt
        logbuf.pop();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ------------------------------------------------------------------- setup ---
void setup() {
  pinMode(PIN_PUMP, OUTPUT);
  digitalWrite(PIN_PUMP, LOW);  // first thing: pump off
  Serial.begin(115200);
  pinMode(PIN_ALARM_LED, OUTPUT);
  pinMode(PIN_FLOAT, INPUT_PULLUP);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_FLOW, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW), onFlowPulse, FALLING);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  scale.begin(PIN_HX711_DOUT, PIN_HX711_SCK);
  dht.setup(PIN_DHT, DHTesp::DHT22);

  nvs.begin("twindrip", false);
  for (int i = 0; i < 2; i++) {
    char k[8];
    snprintf(k, sizeof k, "dry%d", i); probeDry[i] = nvs.getFloat(k, PROBE_DRY_RAW);
    snprintf(k, sizeof k, "wet%d", i); probeWet[i] = nvs.getFloat(k, PROBE_WET_RAW);
  }
  lastCmdId = nvs.getUInt("cmd", 0);
  logbuf.begin(nvs.getUInt("seq", 0) + 20);

  ctl.init(params, millis() / 1000.0f);
  if (nvs.isKey("a")) {  // resume learned model after a reset / power cut
    ctl.twin().restore(nvs.getFloat("a"), nvs.getFloat("g"), nvs.getInt("nD"), nvs.getInt("nG"));
  }
  Serial.printf("[boot] reset reason %d, twin a=%.3f g=%.4f (%d/%d updates)\n",
                (int)esp_reset_reason(), ctl.twin().a(), ctl.twin().g(),
                ctl.twin().dryUpdates(), ctl.twin().gainUpdates());

  esp_task_wdt_init(60, true);  // a stalled control loop reboots the board
  pumpQ = xQueueCreate(1, sizeof(float));
  xTaskCreatePinnedToCore(pumpTask, "pump", 4096, nullptr, 4, nullptr, 1);
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(commTask, "comm", 8192, nullptr, 1, nullptr, 0);
}

void loop() { vTaskDelete(nullptr); }
