#pragma once

#include <WebServer.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "CsvStorage.h"

enum class WebCommand : uint8_t {
  StartMeasurements,
  PauseMeasurements,
  Recalibrate,
};

class WebServerManager {
 public:
  explicit WebServerManager(CsvStorage &storage);

  void begin();
  void poll();
  bool receiveCommand(WebCommand &command);
  void updateMeasurementStatus(const char *mode, const char *lastCommand,
                               bool commandInProgress,
                               const String &sessionFilename);

 private:
  static void webServerTask(void *parameter);
  static const char *wifiModeName(wifi_mode_t mode);

  void handleRoot();
  void handleCsvDownload();
  void handleStatus();
  void handleFileList();
  void handleDeleteFile();
  void enqueueCommand(WebCommand command);
  void handleWifiEvent(WiFiEvent_t event, WiFiEventInfo_t info);
  void printWifiDiagnostics(const char *event);

  static constexpr uint32_t kStatusIntervalMs = 5000;
  static constexpr uint32_t kClientPollIntervalMs = 1000;
  static constexpr UBaseType_t kCommandQueueLength = 8;
  static constexpr uint8_t kApChannel = 6;
  static constexpr char kApSsid[] = "SkatingSensor";
  static constexpr char kApPassword[] = "SkateSensor123";

  CsvStorage &storage_;
  WebServer server_;
  QueueHandle_t commandQueue_ = nullptr;
  bool apReady_ = false;
  bool httpServerStarted_ = false;
  bool webServerTaskCreated_ = false;
  bool wifiPowerSaveDisabled_ = false;
  bool clientCountReady_ = false;
  SemaphoreHandle_t statusMutex_ = nullptr;
  char measurementMode_[24] = "starting";
  char lastMeasurementCommand_[24] = "none";
  char activeSessionFilename_[40] = {};
  bool measurementCommandInProgress_ = false;
  uint8_t previousClientCount_ = 0;
  uint32_t lastStatusMs_ = 0;
  uint32_t lastClientPollMs_ = 0;
  uint32_t lastProbeLogMs_ = 0;
};
