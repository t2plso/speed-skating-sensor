#include "MeasurementManager.h"

#include <math.h>
#include <stdio.h>

constexpr uint16_t MeasurementManager::kBaselineSampleCount;

Quaternion MeasurementManager::sensorToLeftSkateQuaternion(
    const Quaternion &sensorQ) {
  // Apply the same proper cyclic basis rotation to the quaternion vector part.
  return {sensorQ.w, sensorQ.y, sensorQ.z, sensorQ.x};
}

const char *MeasurementManager::modeName() const {
  if (!sensorReady_) {
    return "sensor_unavailable";
  }
  if (baselineCaptureInProgress_ || !baselineReady_) {
    return "calibrating";
  }
  if (measurementsRunning_) {
    return "recording";
  }
  return measurementHasStarted_ ? "paused" : "ready";
}

void MeasurementManager::startBaselineCapture(bool explicitRecalibrationCommand) {
  // The first sample after a new baseline must initialize the delta reference.
  previousQuaternionReady_ = false;
  measurementsRunning_ = false;
  measurementHasStarted_ = false;
  baselineCaptureInProgress_ = true;
  lastCommandName_ = explicitRecalibrationCommand ? "R" : "calibration";
  baselineSamples_ = 0;
  baselineSum_ = {0.0f, 0.0f, 0.0f, 0.0f};
  baselineReady_ = false;
  storage_.printStatus("baseline_started", 0);
  storage_.endMeasurementSession();
}

void MeasurementManager::startMeasurements() {
  lastCommandName_ = "start";
  if (!baselineReady_) {
    storage_.printStatus("error_baseline_not_ready");
  } else if (measurementsRunning_) {
    storage_.printStatus("measurements_already_running");
  } else {
    storage_.beginMeasurementSession();
    measurementsRunning_ = true;
    measurementHasStarted_ = true;
    previousQuaternionReady_ = false;
    storage_.printStatus("measurements_started");
  }
}

void MeasurementManager::pauseMeasurements() {
  lastCommandName_ = "pause";
  if (!measurementsRunning_) {
    storage_.printStatus("measurements_already_paused");
  } else {
    measurementsRunning_ = false;
    previousQuaternionReady_ = false;
    storage_.printStatus("measurements_paused");
    storage_.endMeasurementSession();
  }
}

void MeasurementManager::processSample(const Quaternion &current) {
  if (!baselineReady_) {
    addBaselineSample(current);
  } else if (measurementsRunning_) {
    printRelativeRotation(current);
  }
}

void MeasurementManager::addBaselineSample(Quaternion sample) {
  // q and -q represent the same orientation; align signs before averaging.
  if (baselineSamples_ == 0) {
    baselineReference_ = sample;
  } else if (dot(sample, baselineReference_) < 0.0f) {
    sample.w = -sample.w;
    sample.x = -sample.x;
    sample.y = -sample.y;
    sample.z = -sample.z;
  }

  baselineSum_.w += sample.w;
  baselineSum_.x += sample.x;
  baselineSum_.y += sample.y;
  baselineSum_.z += sample.z;
  ++baselineSamples_;
  storage_.printStatus("baseline_collecting", baselineSamples_);

  if (baselineSamples_ >= kBaselineSampleCount) {
    baseline_ = baselineSum_;
    if (!normalize(baseline_)) {
      storage_.printStatus("error_baseline_average");
      startBaselineCapture();
      return;
    }

    baselineReady_ = true;
    baselineCaptureInProgress_ = false;
    storage_.printStatus("baseline_saved", kBaselineSampleCount);
    storage_.printStatus("ready_send_s_to_start");
  }
}

void MeasurementManager::printRelativeRotation(const Quaternion &current) {
  // Keep quaternion signs continuous: q and -q represent the same orientation.
  Quaternion adjustedCurrent = current;
  if (previousQuaternionReady_ &&
      dot(adjustedCurrent, previousQuaternion_) < 0.0f) {
    adjustedCurrent.w = -adjustedCurrent.w;
    adjustedCurrent.x = -adjustedCurrent.x;
    adjustedCurrent.y = -adjustedCurrent.y;
    adjustedCurrent.z = -adjustedCurrent.z;
  }

  // Existing measurement: orientation relative to the captured baseline.
  Quaternion relative = multiply(conjugate(baseline_), adjustedCurrent);
  if (!normalize(relative)) {
    storage_.printStatus("error_relative_quaternion");
    return;
  }

  if (relative.w < 0.0f) {
    relative.w = -relative.w;
    relative.x = -relative.x;
    relative.y = -relative.y;
    relative.z = -relative.z;
  }
  const Quaternion leftSkateRelative =
      sensorToLeftSkateQuaternion(relative);

  const Quaternion leftSkateCurrent =
      sensorToLeftSkateQuaternion(adjustedCurrent);

  const float relativeVectorNorm =
      sqrtf(leftSkateRelative.x * leftSkateRelative.x +
            leftSkateRelative.y * leftSkateRelative.y +
            leftSkateRelative.z * leftSkateRelative.z);
  const float angleDegrees =
      2.0f * atan2f(relativeVectorNorm, leftSkateRelative.w) * (180.0f / PI);

  float axisX = 0.0f, axisY = 0.0f, axisZ = 0.0f;
  if (relativeVectorNorm > 1.0e-6f) {
    axisX = leftSkateRelative.x / relativeVectorNorm;
    axisY = leftSkateRelative.y / relativeVectorNorm;
    axisZ = leftSkateRelative.z / relativeVectorNorm;
  }

  // Incremental rotation: qDelta = conjugate(qPrevious) * qCurrent.
  bool deltaReady = false;
  float deltaAngleDegrees = 0.0f;
  float deltaAxisX = 0.0f, deltaAxisY = 0.0f, deltaAxisZ = 0.0f;
  float skateDeltaAxisX = 0.0f, skateDeltaAxisY = 0.0f, skateDeltaAxisZ = 0.0f;

  if (previousQuaternionReady_) {
    Quaternion delta = multiply(conjugate(previousQuaternion_), adjustedCurrent);
    if (normalize(delta)) {
      if (delta.w < 0.0f) {
        delta.w = -delta.w;
        delta.x = -delta.x;
        delta.y = -delta.y;
        delta.z = -delta.z;
      }

      const Quaternion leftSkateDelta = sensorToLeftSkateQuaternion(delta);

      const float deltaVectorNorm =
          sqrtf(leftSkateDelta.x * leftSkateDelta.x +
                leftSkateDelta.y * leftSkateDelta.y +
                leftSkateDelta.z * leftSkateDelta.z);
      deltaAngleDegrees =
          2.0f * atan2f(deltaVectorNorm, leftSkateDelta.w) * (180.0f / PI);

      if (deltaVectorNorm > 1.0e-6f) {
        deltaAxisX = leftSkateDelta.x / deltaVectorNorm;
        deltaAxisY = leftSkateDelta.y / deltaVectorNorm;
        deltaAxisZ = leftSkateDelta.z / deltaVectorNorm;
      }
      skateDeltaAxisX = deltaAxisX;
      skateDeltaAxisY = deltaAxisY;
      skateDeltaAxisZ = deltaAxisZ;
      deltaReady = true;
    }
  }

  char row[256];
  if (deltaReady) {
    snprintf(row, sizeof(row),
             "%lu,ok,%.2f,%.4f,%.4f,%.4f,,"
             "%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f",
             static_cast<unsigned long>(millis()), angleDegrees,
             axisX, axisY, axisZ,
             leftSkateCurrent.w, leftSkateCurrent.x,
             leftSkateCurrent.y, leftSkateCurrent.z,
             deltaAngleDegrees, skateDeltaAxisX, skateDeltaAxisY, skateDeltaAxisZ);
  } else {
    snprintf(row, sizeof(row),
             "%lu,ok,%.2f,%.4f,%.4f,%.4f,,"
             "%.6f,%.6f,%.6f,%.6f,,,,",
             static_cast<unsigned long>(millis()), angleDegrees,
             axisX, axisY, axisZ,
             leftSkateCurrent.w, leftSkateCurrent.x,
             leftSkateCurrent.y, leftSkateCurrent.z);
  }
  storage_.writeLine(row);

  previousQuaternion_ = adjustedCurrent;
  previousQuaternionReady_ = true;
}
