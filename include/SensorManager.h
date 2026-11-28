#pragma once

#include <Adafruit_BNO08x.h>

#include "CsvStorage.h"
#include "Quaternion.h"

enum class SensorPollResult {
  SampleReady,
  NoSample,
  InvalidQuaternion,
  RetryDelay,
  ReturnFromLoop,
};

class SensorManager {
 public:
  explicit SensorManager(CsvStorage &storage);

  bool begin();
  SensorPollResult poll(Quaternion &sample, bool &baselineRestarted);
  bool isReady() const { return sensorReady_; }

 private:
  bool connectSensor();
  bool readQuaternion(Quaternion &q);

  static constexpr int kSdaPin = 8;
  static constexpr int kSclPin = 9;
  static constexpr uint8_t kBno08xAddress = 0x4B;
  static constexpr uint32_t kReportIntervalUs = 50000;
  static constexpr uint32_t kRetryIntervalMs = 2000;

  CsvStorage &storage_;
  Adafruit_BNO08x bno08x_;
  sh2_SensorValue_t sensorValue_{};
  bool sensorReady_ = false;
  uint32_t lastSensorAttemptMs_ = 0;
};
