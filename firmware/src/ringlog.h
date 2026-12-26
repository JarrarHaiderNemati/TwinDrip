// Store-and-forward log: records are kept while Wi-Fi/MQTT is down and uploaded
// in order with sequence numbers on reconnection (server de-duplicates by seq).
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

struct Record {
  uint32_t seq;
  uint32_t t_s;
  float estimate, twin, p1, p2, load, vpd, pulse_ml, a, g;
  uint16_t alarms;
  uint8_t mode, f1, f2, fl;
};

template <int N>
class RingLog {
 public:
  void begin(uint32_t nextSeq) {
    mtx_ = xSemaphoreCreateMutex();
    next_ = nextSeq;
  }
  void push(Record r) {
    xSemaphoreTake(mtx_, portMAX_DELAY);
    r.seq = next_++;
    buf_[head_] = r;
    head_ = (head_ + 1) % N;
    if (count_ < N) count_++;  // oldest record is overwritten when full
    xSemaphoreGive(mtx_);
  }
  bool peek(Record* out) {
    xSemaphoreTake(mtx_, portMAX_DELAY);
    bool ok = count_ > 0;
    if (ok) *out = buf_[(head_ - count_ + N) % N];
    xSemaphoreGive(mtx_);
    return ok;
  }
  void pop() {
    xSemaphoreTake(mtx_, portMAX_DELAY);
    if (count_ > 0) count_--;
    xSemaphoreGive(mtx_);
  }
  int pending() const { return count_; }
  uint32_t nextSeq() const { return next_; }

 private:
  Record buf_[N];
  int head_ = 0, count_ = 0;
  uint32_t next_ = 0;
  SemaphoreHandle_t mtx_;
};
