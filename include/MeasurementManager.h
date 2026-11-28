#pragma once

#include "CsvStorage.h"
#include "Quaternion.h"

class MeasurementManager {
 public:
  explicit MeasurementManager(CsvStorage &storage) : storage_(storage) {}

  void startBaselineCapture(bool explicitRecalibrationCommand = false);
  void setSensorReady(bool ready) { sensorReady_ = ready; }
  void startMeasurements();
  void pauseMeasurements();
  void processSample(const Quaternion &current);

  bool isBaselineReady() const { return baselineReady_; }
  bool commandInProgress() const {
    return baselineCaptureInProgress_ || measurementsRunning_;
  }
  const char *modeName() const;
  const char *lastCommandName() const { return lastCommandName_; }

 private:
  void addBaselineSample(Quaternion sample);
  void printRelativeRotation(const Quaternion &current);
  static void sensorToSkateAxes(float sensorX, float sensorY, float sensorZ,
                                float &skateX, float &skateY, float &skateZ);

  static constexpr uint16_t kBaselineSampleCount = 40;

  CsvStorage &storage_;
  Quaternion baseline_ = {1.0f, 0.0f, 0.0f, 0.0f};
  Quaternion baselineSum_ = {0.0f, 0.0f, 0.0f, 0.0f};
  Quaternion baselineReference_ = {1.0f, 0.0f, 0.0f, 0.0f};
  // Previous valid orientation, used to calculate motion between adjacent samples.
  Quaternion previousQuaternion_ = {1.0f, 0.0f, 0.0f, 0.0f};
  bool previousQuaternionReady_ = false;
  uint16_t baselineSamples_ = 0;
  bool baselineReady_ = false;
  bool measurementsRunning_ = false;
  bool baselineCaptureInProgress_ = false;
  bool sensorReady_ = false;
  bool measurementHasStarted_ = false;
  const char *lastCommandName_ = "none";
};
