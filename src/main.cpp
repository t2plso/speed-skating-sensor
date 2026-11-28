#include <Arduino.h>

#include "CsvStorage.h"
#include "MeasurementManager.h"
#include "SensorManager.h"
#include "WebServerManager.h"

namespace {
constexpr uint32_t kSerialBaud = 115200;

CsvStorage csvStorage;
SensorManager sensorManager(csvStorage);
MeasurementManager measurementManager(csvStorage);
WebServerManager webServerManager(csvStorage);

void processControlCommand(WebCommand command) {
  switch (command) {
    case WebCommand::StartMeasurements:
      measurementManager.startMeasurements();
      break;
    case WebCommand::PauseMeasurements:
      measurementManager.pauseMeasurements();
      break;
    case WebCommand::Recalibrate:
      if (sensorManager.isReady()) {
        measurementManager.startBaselineCapture(true);
      } else {
        csvStorage.printStatus("error_sensor_not_ready");
      }
      break;
  }
}
}  // namespace

void setup() {
  Serial.begin(kSerialBaud);
  delay(1000);

  if (!csvStorage.begin()) {
    return;
  }

  webServerManager.begin();
  const bool sensorReady = sensorManager.begin();
  measurementManager.setSensorReady(sensorReady);
  if (sensorReady) {
    measurementManager.startBaselineCapture();
  }
  webServerManager.updateMeasurementStatus(
      measurementManager.modeName(), measurementManager.lastCommandName(),
      measurementManager.commandInProgress(), csvStorage.activeSessionName());
}

void loop() {
  webServerManager.poll();

  WebCommand webCommand;
  while (webServerManager.receiveCommand(webCommand)) {
    processControlCommand(webCommand);
  }

  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());
    if (command == 's' || command == 'S') {
      processControlCommand(WebCommand::StartMeasurements);
      Serial.flush();
    } else if (command == 'p' || command == 'P') {
      processControlCommand(WebCommand::PauseMeasurements);
      Serial.flush();
    } else if (command == 'r' || command == 'R') {
      processControlCommand(WebCommand::Recalibrate);
    } else if (command == 'c' || command == 'C') {
      csvStorage.handleClearCommand();
      Serial.flush();
    } else if (command == 'm' || command == 'M') {
      csvStorage.printLittleFsUsage();
    }
  }

  Quaternion current;
  bool baselineRestarted = false;
  const SensorPollResult pollResult =
      sensorManager.poll(current, baselineRestarted);
  measurementManager.setSensorReady(sensorManager.isReady());
  if (baselineRestarted) {
    measurementManager.startBaselineCapture();
  }
  webServerManager.updateMeasurementStatus(
      measurementManager.modeName(), measurementManager.lastCommandName(),
      measurementManager.commandInProgress(), csvStorage.activeSessionName());

  switch (pollResult) {
    case SensorPollResult::RetryDelay:
      delay(10);
      return;
    case SensorPollResult::ReturnFromLoop:
    case SensorPollResult::InvalidQuaternion:
      return;
    case SensorPollResult::NoSample:
      delay(1);
      return;
    case SensorPollResult::SampleReady:
      measurementManager.processSample(current);
      break;
  }

  delay(1);
}
