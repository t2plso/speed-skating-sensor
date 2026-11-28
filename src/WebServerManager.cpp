#include "WebServerManager.h"

#include <esp_wifi.h>
#include <stdio.h>

constexpr uint32_t WebServerManager::kStatusIntervalMs;
constexpr uint32_t WebServerManager::kClientPollIntervalMs;
constexpr UBaseType_t WebServerManager::kCommandQueueLength;
constexpr uint8_t WebServerManager::kApChannel;
constexpr char WebServerManager::kApSsid[];
constexpr char WebServerManager::kApPassword[];

WebServerManager::WebServerManager(CsvStorage &storage)
    : storage_(storage), server_(80) {}

const char *WebServerManager::wifiModeName(wifi_mode_t mode) {
  switch (mode) {
    case WIFI_MODE_NULL: return "off";
    case WIFI_MODE_STA: return "station";
    case WIFI_MODE_AP: return "access_point";
    case WIFI_MODE_APSTA: return "station+access_point";
    default: return "unknown";
  }
}

void WebServerManager::printWifiDiagnostics(const char *event) {
  const wifi_mode_t mode = WiFi.getMode();
  const String ssid = apReady_ ? WiFi.softAPSSID() : String("unavailable");
  const String ip = apReady_ ? WiFi.softAPIP().toString()
                             : String("unavailable");
  const int32_t actualChannel = apReady_ ? WiFi.channel() : 0;
  const uint8_t clients = apReady_ ? WiFi.softAPgetStationNum() : 0;
  char channelText[12];
  if (actualChannel > 0) {
    snprintf(channelText, sizeof(channelText), "%ld",
             static_cast<long>(actualChannel));
  } else {
    snprintf(channelText, sizeof(channelText), "unknown");
  }

  Serial.printf(
      "Wi-Fi event=%s ap=%s http=%s task=%s power_save=%s "
      "queue=%s ssid=%s mode=%s ip=%s channel=%s",
      event, apReady_ ? "started" : "stopped",
      httpServerStarted_ ? "begin_called" : "not_started",
      webServerTaskCreated_ ? "created" : "not_created",
      wifiPowerSaveDisabled_ ? "disabled" : "enabled_or_unknown",
      commandQueue_ != nullptr ? "created" : "unavailable",
      ssid.c_str(), wifiModeName(mode), ip.c_str(), channelText);
  if (apReady_) {
    Serial.printf(" clients=%u\n", static_cast<unsigned>(clients));
  } else {
    Serial.println(" clients=unavailable");
  }

  storage_.printStatus(event);
}

void WebServerManager::handleWifiEvent(WiFiEvent_t event,
                                       WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_AP_PROBEREQRECVED:
      if (millis() - lastProbeLogMs_ >= 2000) {
        Serial.printf("Wi-Fi probe detected, RSSI=%d dBm\n",
                      info.wifi_ap_probereqrecved.rssi);
        lastProbeLogMs_ = millis();
      }
      break;

    case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
      Serial.printf("Wi-Fi station associated, AID=%u\n",
                    static_cast<unsigned>(info.wifi_ap_staconnected.aid));
      break;

    case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
      Serial.printf("Wi-Fi station disconnected, AID=%u, reason=%u\n",
                    static_cast<unsigned>(info.wifi_ap_stadisconnected.aid),
                    static_cast<unsigned>(info.wifi_ap_stadisconnected.reason));
      break;

    case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED:
      Serial.println("Wi-Fi DHCP assigned an address to a station");
      break;

    default:
      break;
  }
}

void WebServerManager::begin() {
  lastStatusMs_ = millis();
  commandQueue_ = xQueueCreate(kCommandQueueLength, sizeof(WebCommand));
  if (commandQueue_ == nullptr) {
    storage_.printStatus("error_web_command_queue");
  }
  statusMutex_ = xSemaphoreCreateMutex();
  if (statusMutex_ == nullptr) {
    storage_.printStatus("error_web_status_mutex");
  }

  if (!WiFi.mode(WIFI_AP)) {
    printWifiDiagnostics("error_wifi_mode");
    return;
  }
  WiFi.onEvent([this](WiFiEvent_t event, WiFiEventInfo_t info) {
    handleWifiEvent(event, info);
  });

  if (esp_wifi_set_ps(WIFI_PS_NONE) == ESP_OK) {
    wifiPowerSaveDisabled_ = true;
  } else {
    printWifiDiagnostics("error_wifi_power_save");
  }

  const IPAddress apIp(192, 168, 4, 1);
  const IPAddress apGateway(192, 168, 4, 1);
  const IPAddress apSubnet(255, 255, 255, 0);
  if (!WiFi.softAPConfig(apIp, apGateway, apSubnet)) {
    printWifiDiagnostics("error_wifi_config");
    return;
  }

  if (!WiFi.softAP(kApSsid, kApPassword, kApChannel)) {
    printWifiDiagnostics("error_wifi_ap");
    return;
  }
  apReady_ = true;
  previousClientCount_ = WiFi.softAPgetStationNum();
  clientCountReady_ = true;
  lastClientPollMs_ = millis();

  const IPAddress ip = WiFi.softAPIP();
  if (ip[0] == 0 && ip[1] == 0 && ip[2] == 0 && ip[3] == 0) {
    printWifiDiagnostics("error_wifi_ip");
    return;
  }

  server_.on("/", HTTP_GET, [this]() { handleRoot(); });
  server_.on("/download", HTTP_GET, [this]() { handleCsvDownload(); });
  server_.on("/api/status", HTTP_GET, [this]() { handleStatus(); });
  server_.on("/api/files", HTTP_GET, [this]() { handleFileList(); });
  server_.on("/api/delete", HTTP_POST, [this]() { handleDeleteFile(); });
  server_.on("/api/start", HTTP_POST,
             [this]() { enqueueCommand(WebCommand::StartMeasurements); });
  server_.on("/api/pause", HTTP_POST,
             [this]() { enqueueCommand(WebCommand::PauseMeasurements); });
  server_.on("/command/R", HTTP_POST,
             [this]() { enqueueCommand(WebCommand::Recalibrate); });
  server_.begin();
  httpServerStarted_ = true;
  if (xTaskCreate(webServerTask, "webServer", 6144, this, 1, nullptr) != pdPASS) {
    printWifiDiagnostics("error_wifi_web_task");
    return;
  }
  webServerTaskCreated_ = true;

  printWifiDiagnostics("ready");
}

void WebServerManager::poll() {
  if (apReady_ &&
      millis() - lastClientPollMs_ >= kClientPollIntervalMs) {
    const uint8_t currentClientCount = WiFi.softAPgetStationNum();
    if (!clientCountReady_ || currentClientCount != previousClientCount_) {
      char clientEvent[48];
      if (clientCountReady_) {
        snprintf(clientEvent, sizeof(clientEvent), "clients_%u_to_%u",
                 static_cast<unsigned>(previousClientCount_),
                 static_cast<unsigned>(currentClientCount));
      } else {
        snprintf(clientEvent, sizeof(clientEvent), "clients_initial_%u",
                 static_cast<unsigned>(currentClientCount));
      }
      printWifiDiagnostics(clientEvent);
      previousClientCount_ = currentClientCount;
      clientCountReady_ = true;
    }
    lastClientPollMs_ = millis();
  }

  if (millis() - lastStatusMs_ >= kStatusIntervalMs) {
    printWifiDiagnostics("periodic_status");
    lastStatusMs_ = millis();
  }
}

bool WebServerManager::receiveCommand(WebCommand &command) {
  return commandQueue_ != nullptr &&
         xQueueReceive(commandQueue_, &command, 0) == pdPASS;
}

void WebServerManager::updateMeasurementStatus(
    const char *mode, const char *lastCommand, bool commandInProgress,
    const String &sessionFilename) {
  if (statusMutex_ == nullptr) {
    return;
  }

  xSemaphoreTake(statusMutex_, portMAX_DELAY);
  snprintf(measurementMode_, sizeof(measurementMode_), "%s", mode);
  snprintf(lastMeasurementCommand_, sizeof(lastMeasurementCommand_), "%s",
           lastCommand);
  snprintf(activeSessionFilename_, sizeof(activeSessionFilename_), "%s",
           sessionFilename.c_str());
  measurementCommandInProgress_ = commandInProgress;
  xSemaphoreGive(statusMutex_);
}

void WebServerManager::webServerTask(void *parameter) {
  WebServerManager *manager = static_cast<WebServerManager *>(parameter);
  for (;;) {
    manager->server_.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void WebServerManager::handleRoot() {
  server_.send(200, "text/html; charset=utf-8",
              "<!doctype html><html><head><meta name='viewport' "
              "content='width=device-width,initial-scale=1'>"
              "<style>body{font:18px sans-serif;max-width:520px;margin:2em auto;"
              "padding:0 1em}button{width:100%;padding:1em;margin:.4em 0;"
              "font-size:1em}.file{padding:.7em 0;border-bottom:1px solid #ccc}"
              "#result{min-height:1.5em}</style></head><body>"
              "<h1>Speed Skating Sensor</h1>"
              "<p id='mode'>Mode: loading</p>"
              "<p id='command'>Command: —</p>"
              "<p id='session'>Session: no active recording</p>"
              "<button onclick=\"sendCommand('/api/start')\">Start</button>"
              "<button onclick=\"sendCommand('/api/pause')\">Pause</button>"
              "<button onclick=\"downloadLatest()\">"
              "Download latest CSV</button><p id='result'></p>"
              "<hr><button onclick=\"sendCommand('/command/R')\">"
              "Recalibrate (R)</button>"
              "<h2>Measurement files</h2><div id='files'>Loading CSV files...</div>"
              "<script>async function sendCommand(path){const r="
              "document.getElementById('result');try{const v=await fetch(path,"
              "{method:'POST'});r.textContent=await v.text()}catch(e){"
              "r.textContent='Could not send command'}}"
              "async function refreshStatus(){try{const s=await(await fetch("
              "'/api/status')).json();const modes={sensor_unavailable:"
              "'Sensor unavailable',calibrating:'Calibrating',ready:'Ready',"
              "recording:'Recording',paused:'Paused'};"
              "document.getElementById('mode').textContent='Mode: '+"
              "(modes[s.mode]||s.mode);document.getElementById('command')"
              ".textContent='Last command: '+s.last_command+"
              "(s.command_in_progress?' (in progress)':' (complete)');"
              "document.getElementById('session').textContent='Session: '+"
              "(s.session||'no active recording')}catch(e){}}"
              "async function refreshFiles(){try{const d=await(await fetch("
              "'/api/files')).json();const box=document.getElementById('files');"
              "box.replaceChildren();if(!d.files.length){box.textContent="
              "'No measurement files yet';return}d.files.forEach(f=>{"
              "const row=document.createElement('div');row.className='file';"
              "const label=document.createElement('span');label.textContent="
              "f.name+' ('+f.size+' bytes)'+(f.active?' — recording':'');"
              "row.appendChild(label);const link=document.createElement('a');"
              "link.href='/download?file='+encodeURIComponent(f.name);"
              "link.textContent=' Download';row.appendChild(link);"
              "if(f.deletable&&!f.active){const b=document.createElement('button');"
              "b.textContent='Delete';b.onclick=()=>deleteFile(f.name);"
              "row.appendChild(b)}box.appendChild(row)})}catch(e){}}"
              "async function deleteFile(name){if(!confirm('Delete '+name+'?'))"
              "return;const r=await fetch('/api/delete?file='+"
              "encodeURIComponent(name),{method:'POST'});document.getElementById("
              "'result').textContent=await r.text();refreshFiles()}"
              "function downloadLatest(){window.location.href='/download'}"
              "refreshStatus();refreshFiles();setInterval(refreshStatus,1000);"
              "setInterval(refreshFiles,5000);</script>"
              "</body></html>");
}

void WebServerManager::enqueueCommand(WebCommand command) {
  if (commandQueue_ == nullptr) {
    server_.send(503, "text/plain; charset=utf-8",
                 "Command queue unavailable.");
    return;
  }

  if (xQueueSend(commandQueue_, &command, 0) != pdPASS) {
    server_.send(503, "text/plain; charset=utf-8",
                 "Command queue is full. Please try again.");
    return;
  }

  server_.send(202, "text/plain; charset=utf-8",
               "Command queued.");
}

void WebServerManager::handleStatus() {
  if (statusMutex_ == nullptr) {
    server_.send(503, "application/json", "{\"error\":\"status_unavailable\"}");
    return;
  }

  char mode[sizeof(measurementMode_)];
  char command[sizeof(lastMeasurementCommand_)];
  char session[sizeof(activeSessionFilename_)];
  bool commandInProgress;
  xSemaphoreTake(statusMutex_, portMAX_DELAY);
  snprintf(mode, sizeof(mode), "%s", measurementMode_);
  snprintf(command, sizeof(command), "%s", lastMeasurementCommand_);
  snprintf(session, sizeof(session), "%s", activeSessionFilename_);
  commandInProgress = measurementCommandInProgress_;
  xSemaphoreGive(statusMutex_);

  char response[192];
  snprintf(response, sizeof(response),
           "{\"mode\":\"%s\",\"last_command\":\"%s\","
           "\"command_in_progress\":%s,\"session\":\"%s\"}",
           mode, command, commandInProgress ? "true" : "false", session);
  server_.send(200, "application/json; charset=utf-8", response);
}

void WebServerManager::handleFileList() {
  if (!storage_.isReady()) {
    server_.send(503, "application/json", "{\"error\":\"storage_unavailable\"}");
    return;
  }
  const String response = storage_.listCsvFilesJson();
  server_.send(200, "application/json; charset=utf-8", response);
}

void WebServerManager::handleDeleteFile() {
  const String filename = server_.arg("file");
  const CsvDeleteResult result = storage_.deleteMeasurementFile(filename);
  switch (result) {
    case CsvDeleteResult::Deleted:
      server_.send(200, "text/plain; charset=utf-8", "File deleted.");
      break;
    case CsvDeleteResult::StorageUnavailable:
      server_.send(503, "text/plain; charset=utf-8", "Storage unavailable.");
      break;
    case CsvDeleteResult::InvalidFilename:
      server_.send(400, "text/plain; charset=utf-8", "Invalid file name.");
      break;
    case CsvDeleteResult::ActiveSession:
      server_.send(409, "text/plain; charset=utf-8",
                   "The active recording cannot be deleted.");
      break;
    case CsvDeleteResult::DownloadInProgress:
      server_.send(409, "text/plain; charset=utf-8",
                   "Wait for the download to finish.");
      break;
    case CsvDeleteResult::FileUnavailable:
      server_.send(404, "text/plain; charset=utf-8", "File not found.");
      break;
    case CsvDeleteResult::DeleteFailed:
      server_.send(500, "text/plain; charset=utf-8", "Could not delete file.");
      break;
  }
}

void WebServerManager::handleCsvDownload() {
  const String filename = server_.hasArg("file")
                             ? server_.arg("file")
                             : storage_.latestCsvFilename();
  CsvDownloadStream reader;
  const CsvDownloadResult result = storage_.beginDownload(filename, reader);
  if (result == CsvDownloadResult::StorageUnavailable) {
    server_.send(503, "text/plain", "CSV storage is not available.");
    return;
  }
  if (result == CsvDownloadResult::InvalidFilename) {
    server_.send(400, "text/plain", "Invalid CSV filename.");
    return;
  }
  if (result != CsvDownloadResult::Ready) {
    server_.send(404, "text/plain", "Could not open CSV file.");
    return;
  }

  const String filenameOnly = filename;
  const String disposition = String("attachment; filename=\"") + filenameOnly + "\"";
  server_.sendHeader("Content-Disposition", disposition);
  server_.streamFile(reader, "text/csv; charset=utf-8");
  reader.close();
}
