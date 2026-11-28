#include "SensorManager.h"

#include <Wire.h>
#include <math.h>

constexpr int SensorManager::kSdaPin;
constexpr int SensorManager::kSclPin;
constexpr uint8_t SensorManager::kBno08xAddress;
constexpr uint32_t SensorManager::kReportIntervalUs;
constexpr uint32_t SensorManager::kRetryIntervalMs;

SensorManager::SensorManager(CsvStorage &storage)
    : storage_(storage), bno08x_(-1) {}

bool SensorManager::begin() {
  Wire.begin(kSdaPin, kSclPin);
  return connectSensor();
}

bool SensorManager::connectSensor() {
  lastSensorAttemptMs_ = millis();
  storage_.printStatus("connecting");

  if (!bno08x_.begin_I2C(kBno08xAddress, &Wire)) {
    storage_.printStatus("error_sensor_not_found");
    return false;
  }

  if (!bno08x_.enableReport(SH2_ROTATION_VECTOR, kReportIntervalUs)) {
    storage_.printStatus("error_enable_report");
    return false;
  }

  sensorReady_ = true;
  storage_.printStatus("sensor_connected");
  return true;
}

bool SensorManager::readQuaternion(Quaternion &q) {
  q = {sensorValue_.un.rotationVector.real,
       sensorValue_.un.rotationVector.i,
       sensorValue_.un.rotationVector.j,
       sensorValue_.un.rotationVector.k};

  const float normSquared = dot(q, q);
  if (!isfinite(normSquared) || normSquared < 0.25f || normSquared > 2.25f) {
    return false;
  }
  return normalize(q);
}

SensorPollResult SensorManager::poll(Quaternion &sample,
                                     bool &baselineRestarted) {
  baselineRestarted = false;

  if (!sensorReady_) {
    if (millis() - lastSensorAttemptMs_ >= kRetryIntervalMs) {
      sensorReady_ = connectSensor();
      baselineRestarted = sensorReady_;
    }
    return SensorPollResult::RetryDelay;
  }

  if (bno08x_.wasReset()) {
    storage_.printStatus("sensor_reset");
    if (!bno08x_.enableReport(SH2_ROTATION_VECTOR, kReportIntervalUs)) {
      storage_.printStatus("error_reenable_report");
      sensorReady_ = false;
      lastSensorAttemptMs_ = millis();
      return SensorPollResult::ReturnFromLoop;
    }
    baselineRestarted = true;
  }

  if (bno08x_.getSensorEvent(&sensorValue_) &&
      sensorValue_.sensorId == SH2_ROTATION_VECTOR) {
    if (!readQuaternion(sample)) {
      storage_.printStatus("error_invalid_quaternion");
      return SensorPollResult::InvalidQuaternion;
    }
    return SensorPollResult::SampleReady;
  }

  return SensorPollResult::NoSample;
}
