#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <esp_wifi.h>

// Keep the existing hardware, report, and Serial Monitor settings.
constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;
constexpr uint8_t BNO08X_ADDRESS = 0x4B;
constexpr uint32_t REPORT_INTERVAL_US = 50000;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint16_t BASELINE_SAMPLE_COUNT = 40;
constexpr uint32_t SENSOR_RETRY_MS = 2000;
constexpr uint32_t WIFI_STATUS_INTERVAL_MS = 5000;
constexpr uint32_t WIFI_CLIENT_POLL_INTERVAL_MS = 1000;
constexpr uint8_t WIFI_AP_CHANNEL = 6;
constexpr size_t CSV_FREE_SPACE_RESERVE_BYTES = 8192;
constexpr uint32_t CSV_CLEAR_CONFIRM_WINDOW_MS = 10000;
constexpr char CSV_PATH[] = "/measurements.csv";
constexpr char WIFI_AP_SSID[] = "SkatingSensor";
constexpr char WIFI_AP_PASSWORD[] = "SkateSensor123";
constexpr char CSV_HEADER[] =
    "time_ms,status,angle_deg,axis_x,axis_y,axis_z,baseline_samples,"
    "q_w,q_x,q_y,q_z,delta_angle_deg,delta_axis_x,delta_axis_y,delta_axis_z";

Adafruit_BNO08x bno08x(-1);
sh2_SensorValue_t sensorValue;
WebServer server(80);

struct Quaternion {
  float w;
  float x;
  float y;
  float z;
};

Quaternion baseline = {1.0f, 0.0f, 0.0f, 0.0f};
Quaternion baselineSum = {0.0f, 0.0f, 0.0f, 0.0f};
Quaternion baselineReference = {1.0f, 0.0f, 0.0f, 0.0f};
// Previous valid orientation, used to calculate motion between adjacent samples.
Quaternion previousQuaternion = {1.0f, 0.0f, 0.0f, 0.0f};
bool previousQuaternionReady = false;
uint16_t baselineSamples = 0;
bool baselineReady = false;
bool measurementsRunning = false;
bool sensorReady = false;
bool littleFsReady = false;
bool storageErrorReported = false;
bool csvWriteDisabled = false;
bool csvDownloadInProgress = false;
bool csvClearArmed = false;
bool wifiApReady = false;
bool httpServerStarted = false;
bool webServerTaskCreated = false;
bool wifiPowerSaveDisabled = false;
bool wifiClientCountReady = false;
uint8_t previousWifiClientCount = 0;
uint32_t lastSensorAttemptMs = 0;
uint32_t lastWifiStatusMs = 0;
uint32_t lastWifiClientPollMs = 0;
uint32_t lastWifiProbeLogMs = 0;
uint32_t csvClearArmedAtMs = 0;
SemaphoreHandle_t filesystemMutex = nullptr;

float dot(const Quaternion &a, const Quaternion &b) {
  return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

bool normalize(Quaternion &q) {
  const float normSquared = dot(q, q);
  if (!isfinite(normSquared) || normSquared < 1.0e-12f) {
    return false;
  }

  const float inverseNorm = 1.0f / sqrtf(normSquared);
  q.w *= inverseNorm;
  q.x *= inverseNorm;
  q.y *= inverseNorm;
  q.z *= inverseNorm;
  return isfinite(q.w) && isfinite(q.x) && isfinite(q.y) && isfinite(q.z);
}

Quaternion conjugate(const Quaternion &q) {
  return {q.w, -q.x, -q.y, -q.z};
}

// Hamilton product, with scalar-first components (w, x, y, z).
Quaternion multiply(const Quaternion &a, const Quaternion &b) {
  return {
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

void sensorToSkateAxes(float sensorX, float sensorY, float sensorZ,
                       float &skateX, float &skateY, float &skateZ) {
  skateX = sensorY;
  skateY = sensorZ;
  skateZ = sensorX;
}

void writeCsvLine(const char *line) {
  Serial.println(line);

  if (!littleFsReady || csvWriteDisabled) {
    return;
  }

  xSemaphoreTake(filesystemMutex, portMAX_DELAY);
  File file = LittleFS.open(CSV_PATH, FILE_APPEND);
  if (!file) {
    xSemaphoreGive(filesystemMutex);
    csvWriteDisabled = true;
    if (!storageErrorReported) {
      Serial.printf("%lu,storage_open_error,,,,,,,,,,,,,\n",
                    static_cast<unsigned long>(millis()));
      storageErrorReported = true;
    }
    return;
  }

  const size_t lineLength = strlen(line);
  const size_t totalBytes = LittleFS.totalBytes();
  const size_t usedBytes = LittleFS.usedBytes();
  const size_t freeBytes = totalBytes > usedBytes ? totalBytes - usedBytes : 0;
  if (freeBytes < lineLength + CSV_FREE_SPACE_RESERVE_BYTES) {
    file.close();
    xSemaphoreGive(filesystemMutex);
    csvWriteDisabled = true;
    if (!storageErrorReported) {
      Serial.printf("%lu,storage_full,,,,,,,,,,,,,\n",
                    static_cast<unsigned long>(millis()));
      storageErrorReported = true;
    }
    return;
  }

  const size_t written = file.println(line);
  file.close();
  xSemaphoreGive(filesystemMutex);
  if (written != lineLength + 2) {
    csvWriteDisabled = true;
    if (!storageErrorReported) {
      Serial.printf("%lu,storage_write_error,,,,,,,,,,,,,\n",
                    static_cast<unsigned long>(millis()));
      storageErrorReported = true;
    }
  }
}

void printStatus(const char *status, int samples = -1) {
  char row[128];
  if (samples >= 0) {
    snprintf(row, sizeof(row), "%lu,%s,,,,,%d,,,,,,,,",
             static_cast<unsigned long>(millis()), status, samples);
  } else {
    snprintf(row, sizeof(row), "%lu,%s,,,,,,,,,,,,,",
             static_cast<unsigned long>(millis()), status);
  }
  writeCsvLine(row);
}

void printLittleFsUsage() {
  if (!littleFsReady) {
    printStatus("littlefs_unavailable");
    return;
  }

  xSemaphoreTake(filesystemMutex, portMAX_DELAY);
  const size_t totalBytes = LittleFS.totalBytes();
  const size_t usedBytes = LittleFS.usedBytes();
  xSemaphoreGive(filesystemMutex);

  const size_t freeBytes = totalBytes > usedBytes ? totalBytes - usedBytes : 0;
  char status[100];
  snprintf(status, sizeof(status), "littlefs_total_%u_used_%u_free_%u",
           static_cast<unsigned>(totalBytes),
           static_cast<unsigned>(usedBytes),
           static_cast<unsigned>(freeBytes));
  printStatus(status);
}

void initializeCsvStorage() {
  // Never format automatically: preserve existing measurements if mounting fails.
  littleFsReady = LittleFS.begin(false);
  if (!littleFsReady) {
    Serial.println(CSV_HEADER);
    printStatus("error_littlefs_mount");
    return;
  }

  const bool needsHeader = !LittleFS.exists(CSV_PATH);
  File file = LittleFS.open(CSV_PATH, FILE_APPEND);
  if (!file) {
    Serial.println(CSV_HEADER);
    printStatus("error_csv_open");
    littleFsReady = false;
    return;
  }

  if (needsHeader || file.size() == 0) {
    file.println(CSV_HEADER);
  }
  file.close();

  // Put the header on Serial Monitor too, once per boot.
  Serial.println(CSV_HEADER);
  printStatus("storage_ready");
}

void handleRoot() {
  server.send(200, "text/html; charset=utf-8",
              "<!doctype html><html><head><meta name='viewport' "
              "content='width=device-width,initial-scale=1'></head><body>"
              "<h1>Speed Skating Sensor</h1>"
              "<p><a href='/download'>Download measurements.csv</a></p>"
              "</body></html>");
}

void handleCsvDownload() {
  if (!littleFsReady) {
    server.send(503, "text/plain", "CSV storage is not available.");
    return;
  }

  xSemaphoreTake(filesystemMutex, portMAX_DELAY);
  const bool fileExists = LittleFS.exists(CSV_PATH);
  File file = LittleFS.open(CSV_PATH, FILE_READ);
  const size_t snapshotSize = file ? file.size() : 0;
  if (fileExists && file && snapshotSize > 0) {
    csvDownloadInProgress = true;
  }
  xSemaphoreGive(filesystemMutex);

  if (!fileExists || !file || snapshotSize == 0) {
    server.send(500, "text/plain", "Could not open CSV file.");
    return;
  }

  // The HTTP server runs in its own task. Lock only each filesystem read so
  // the sensor loop can append new rows while this fixed-size snapshot streams.
  class LockedCsvReader : public Stream {
   public:
    LockedCsvReader(File &source, size_t snapshotBytes,
                    SemaphoreHandle_t mutex)
        : source_(source), remaining_(snapshotBytes), mutex_(mutex),
          snapshotSize_(snapshotBytes) {}

    int available() override {
      xSemaphoreTake(mutex_, portMAX_DELAY);
      const int availableBytes = source_.available();
      xSemaphoreGive(mutex_);
      if (availableBytes <= 0) return 0;
      return static_cast<int>(min(static_cast<size_t>(availableBytes), remaining_));
    }

    int read() override {
      char byte;
      return readBytes(&byte, 1) == 1
                 ? static_cast<uint8_t>(byte)
                 : -1;
    }

    int peek() override {
      xSemaphoreTake(mutex_, portMAX_DELAY);
      const int value = remaining_ > 0 ? source_.peek() : -1;
      xSemaphoreGive(mutex_);
      return value;
    }

    size_t readBytes(char *buffer, size_t length) override {
      xSemaphoreTake(mutex_, portMAX_DELAY);
      const size_t count = min(length, remaining_);
      const size_t bytesRead = count > 0
                                   ? source_.read(reinterpret_cast<uint8_t *>(buffer), count)
                                   : 0;
      remaining_ -= bytesRead;
      xSemaphoreGive(mutex_);
      return bytesRead;
    }

    size_t write(uint8_t) override { return 0; }
    size_t size() const { return snapshotSize_; }
    String name() const { return String(CSV_PATH); }

   private:
    File &source_;
    size_t remaining_;
    SemaphoreHandle_t mutex_;
    size_t snapshotSize_;
  } reader(file, snapshotSize, filesystemMutex);

  server.sendHeader("Content-Disposition",
                    "attachment; filename=\"measurements.csv\"");
  server.streamFile(reader, "text/csv; charset=utf-8");

  xSemaphoreTake(filesystemMutex, portMAX_DELAY);
  file.close();
  csvDownloadInProgress = false;
  xSemaphoreGive(filesystemMutex);
}

void clearCsvAfterConfirmation() {
  if (!littleFsReady) {
    printStatus("error_littlefs_unavailable");
    return;
  }

  xSemaphoreTake(filesystemMutex, portMAX_DELAY);
  if (csvDownloadInProgress) {
    xSemaphoreGive(filesystemMutex);
    printStatus("error_download_in_progress");
    return;
  }

  const bool removed = !LittleFS.exists(CSV_PATH) || LittleFS.remove(CSV_PATH);
  File file;
  if (removed) {
    file = LittleFS.open(CSV_PATH, FILE_WRITE);
  }
  const bool headerWritten = file &&
      file.println(CSV_HEADER) == strlen(CSV_HEADER) + 2;
  file.close();
  xSemaphoreGive(filesystemMutex);

  if (!removed || !headerWritten) {
    printStatus("error_csv_clear");
    return;
  }

  csvWriteDisabled = false;
  storageErrorReported = false;
  printStatus("csv_cleared_logging_resumed");
}

void webServerTask(void *parameter) {
  (void)parameter;
  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

const char *wifiModeName(wifi_mode_t mode) {
  switch (mode) {
    case WIFI_MODE_NULL: return "off";
    case WIFI_MODE_STA: return "station";
    case WIFI_MODE_AP: return "access_point";
    case WIFI_MODE_APSTA: return "station+access_point";
    default: return "unknown";
  }
}

void printWifiDiagnostics(const char *event) {
  const wifi_mode_t mode = WiFi.getMode();
  const String ssid = wifiApReady ? WiFi.softAPSSID() : String("unavailable");
  const String ip = wifiApReady ? WiFi.softAPIP().toString()
                                : String("unavailable");
  const int32_t actualChannel = wifiApReady ? WiFi.channel() : 0;
  const uint8_t clients = wifiApReady ? WiFi.softAPgetStationNum() : 0;
  char channelText[12];
  if (actualChannel > 0) {
    snprintf(channelText, sizeof(channelText), "%ld",
             static_cast<long>(actualChannel));
  } else {
    snprintf(channelText, sizeof(channelText), "unknown");
  }

  Serial.printf(
      "Wi-Fi event=%s ap=%s http=%s task=%s power_save=%s "
      "ssid=%s mode=%s ip=%s channel=%s",
      event, wifiApReady ? "started" : "stopped",
      httpServerStarted ? "begin_called" : "not_started",
      webServerTaskCreated ? "created" : "not_created",
      wifiPowerSaveDisabled ? "disabled" : "enabled_or_unknown",
      ssid.c_str(), wifiModeName(mode), ip.c_str(), channelText);
  if (wifiApReady) {
    Serial.printf(" clients=%u\n", static_cast<unsigned>(clients));
  } else {
    Serial.println(" clients=unavailable");
  }

  printStatus(event);
}

void handleWifiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_AP_PROBEREQRECVED:
      if (millis() - lastWifiProbeLogMs >= 2000) {
        Serial.printf("Wi-Fi probe detected, RSSI=%d dBm\n",
                      info.wifi_ap_probereqrecved.rssi);
        lastWifiProbeLogMs = millis();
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

void initializeWifiDownload() {
  lastWifiStatusMs = millis();

  if (!WiFi.mode(WIFI_AP)) {
    printWifiDiagnostics("error_wifi_mode");
    return;
  }
  WiFi.onEvent(handleWifiEvent);

  if (esp_wifi_set_ps(WIFI_PS_NONE) == ESP_OK) {
    wifiPowerSaveDisabled = true;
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

  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL)) {
    printWifiDiagnostics("error_wifi_ap");
    return;
  }
  wifiApReady = true;
  previousWifiClientCount = WiFi.softAPgetStationNum();
  wifiClientCountReady = true;
  lastWifiClientPollMs = millis();

  const IPAddress ip = WiFi.softAPIP();
  if (ip[0] == 0 && ip[1] == 0 && ip[2] == 0 && ip[3] == 0) {
    printWifiDiagnostics("error_wifi_ip");
    return;
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/download", HTTP_GET, handleCsvDownload);
  server.begin();
  httpServerStarted = true;
  if (xTaskCreate(webServerTask, "webServer", 6144, nullptr, 1, nullptr) != pdPASS) {
    printWifiDiagnostics("error_wifi_web_task");
    return;
  }
  webServerTaskCreated = true;

  printWifiDiagnostics("ready");
}

bool readQuaternion(Quaternion &q) {
  q = {sensorValue.un.rotationVector.real,
       sensorValue.un.rotationVector.i,
       sensorValue.un.rotationVector.j,
       sensorValue.un.rotationVector.k};

  const float normSquared = dot(q, q);
  if (!isfinite(normSquared) || normSquared < 0.25f || normSquared > 2.25f) {
    return false;
  }
  return normalize(q);
}

void startBaselineCapture() {
  // The first sample after a new baseline must initialize the delta reference.
  previousQuaternionReady = false;
  measurementsRunning = false;
  baselineSamples = 0;
  baselineSum = {0.0f, 0.0f, 0.0f, 0.0f};
  baselineReady = false;
  printStatus("baseline_started", 0);
}

void addBaselineSample(Quaternion q) {
  // q and -q represent the same orientation; align signs before averaging.
  if (baselineSamples == 0) {
    baselineReference = q;
  } else if (dot(q, baselineReference) < 0.0f) {
    q.w = -q.w;
    q.x = -q.x;
    q.y = -q.y;
    q.z = -q.z;
  }

  baselineSum.w += q.w;
  baselineSum.x += q.x;
  baselineSum.y += q.y;
  baselineSum.z += q.z;
  ++baselineSamples;
  printStatus("baseline_collecting", baselineSamples);

  if (baselineSamples >= BASELINE_SAMPLE_COUNT) {
    baseline = baselineSum;
    if (!normalize(baseline)) {
      printStatus("error_baseline_average");
      startBaselineCapture();
      return;
    }

    baselineReady = true;
    printStatus("baseline_saved", BASELINE_SAMPLE_COUNT);
    printStatus("ready_send_s_to_start");
  }
}

void printRelativeRotation(const Quaternion &current) {
  // Keep quaternion signs continuous: q and -q represent the same orientation.
  Quaternion adjustedCurrent = current;
  if (previousQuaternionReady && dot(adjustedCurrent, previousQuaternion) < 0.0f) {
    adjustedCurrent.w = -adjustedCurrent.w;
    adjustedCurrent.x = -adjustedCurrent.x;
    adjustedCurrent.y = -adjustedCurrent.y;
    adjustedCurrent.z = -adjustedCurrent.z;
  }

  // Existing measurement: orientation relative to the captured baseline.
  Quaternion relative = multiply(conjugate(baseline), adjustedCurrent);
  if (!normalize(relative)) {
    printStatus("error_relative_quaternion");
    return;
  }

  if (relative.w < 0.0f) {
    relative.w = -relative.w;
    relative.x = -relative.x;
    relative.y = -relative.y;
    relative.z = -relative.z;
  }

  const float relativeVectorNorm =
      sqrtf(relative.x * relative.x + relative.y * relative.y +
            relative.z * relative.z);
  const float angleDegrees =
      2.0f * atan2f(relativeVectorNorm, relative.w) * (180.0f / PI);

  float axisX = 0.0f, axisY = 0.0f, axisZ = 0.0f;
  if (relativeVectorNorm > 1.0e-6f) {
    axisX = relative.x / relativeVectorNorm;
    axisY = relative.y / relativeVectorNorm;
    axisZ = relative.z / relativeVectorNorm;
  }
  float skateAxisX, skateAxisY, skateAxisZ;
  sensorToSkateAxes(axisX, axisY, axisZ,
                    skateAxisX, skateAxisY, skateAxisZ);

  // Incremental rotation: qDelta = conjugate(qPrevious) * qCurrent.
  bool deltaReady = false;
  float deltaAngleDegrees = 0.0f;
  float deltaAxisX = 0.0f, deltaAxisY = 0.0f, deltaAxisZ = 0.0f;
  float skateDeltaAxisX = 0.0f, skateDeltaAxisY = 0.0f, skateDeltaAxisZ = 0.0f;

  if (previousQuaternionReady) {
    Quaternion delta = multiply(conjugate(previousQuaternion), adjustedCurrent);
    if (normalize(delta)) {
      if (delta.w < 0.0f) {
        delta.w = -delta.w;
        delta.x = -delta.x;
        delta.y = -delta.y;
        delta.z = -delta.z;
      }

      const float deltaVectorNorm =
          sqrtf(delta.x * delta.x + delta.y * delta.y +
                delta.z * delta.z);
      deltaAngleDegrees =
          2.0f * atan2f(deltaVectorNorm, delta.w) * (180.0f / PI);

      if (deltaVectorNorm > 1.0e-6f) {
        deltaAxisX = delta.x / deltaVectorNorm;
        deltaAxisY = delta.y / deltaVectorNorm;
        deltaAxisZ = delta.z / deltaVectorNorm;
      }
      sensorToSkateAxes(deltaAxisX, deltaAxisY, deltaAxisZ,
                        skateDeltaAxisX, skateDeltaAxisY, skateDeltaAxisZ);
      deltaReady = true;
    }
  }

  char row[256];
  if (deltaReady) {
    snprintf(row, sizeof(row),
             "%lu,ok,%.2f,%.4f,%.4f,%.4f,,"
             "%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f",
             static_cast<unsigned long>(millis()), angleDegrees,
             skateAxisX, skateAxisY, skateAxisZ,
             adjustedCurrent.w, adjustedCurrent.x,
             adjustedCurrent.y, adjustedCurrent.z,
             deltaAngleDegrees, skateDeltaAxisX, skateDeltaAxisY, skateDeltaAxisZ);
  } else {
    snprintf(row, sizeof(row),
             "%lu,ok,%.2f,%.4f,%.4f,%.4f,,"
             "%.6f,%.6f,%.6f,%.6f,,,,",
             static_cast<unsigned long>(millis()), angleDegrees,
             skateAxisX, skateAxisY, skateAxisZ,
             adjustedCurrent.w, adjustedCurrent.x,
             adjustedCurrent.y, adjustedCurrent.z);
  }
  writeCsvLine(row);

  previousQuaternion = adjustedCurrent;
  previousQuaternionReady = true;
}
bool connectSensor() {
  lastSensorAttemptMs = millis();
  printStatus("connecting");

  if (!bno08x.begin_I2C(BNO08X_ADDRESS, &Wire)) {
    printStatus("error_sensor_not_found");
    return false;
  }

  if (!bno08x.enableReport(SH2_ROTATION_VECTOR, REPORT_INTERVAL_US)) {
    printStatus("error_enable_report");
    return false;
  }

  sensorReady = true;
  printStatus("sensor_connected");
  startBaselineCapture();
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);

  filesystemMutex = xSemaphoreCreateMutex();
  if (filesystemMutex == nullptr) {
    Serial.println(CSV_HEADER);
    Serial.printf("%lu,error_filesystem_mutex,,,,,,,,,,,,,\n",
                  static_cast<unsigned long>(millis()));
    return;
  }

  initializeCsvStorage();
  initializeWifiDownload();

  Wire.begin(SDA_PIN, SCL_PIN);
  connectSensor();
}

void loop() {
  if (wifiApReady &&
      millis() - lastWifiClientPollMs >= WIFI_CLIENT_POLL_INTERVAL_MS) {
    const uint8_t currentClientCount = WiFi.softAPgetStationNum();
    if (!wifiClientCountReady || currentClientCount != previousWifiClientCount) {
      char clientEvent[48];
      if (wifiClientCountReady) {
        snprintf(clientEvent, sizeof(clientEvent), "clients_%u_to_%u",
                 static_cast<unsigned>(previousWifiClientCount),
                 static_cast<unsigned>(currentClientCount));
      } else {
        snprintf(clientEvent, sizeof(clientEvent), "clients_initial_%u",
                 static_cast<unsigned>(currentClientCount));
      }
      printWifiDiagnostics(clientEvent);
      previousWifiClientCount = currentClientCount;
      wifiClientCountReady = true;
    }
    lastWifiClientPollMs = millis();
  }

  if (millis() - lastWifiStatusMs >= WIFI_STATUS_INTERVAL_MS) {
    printWifiDiagnostics("periodic_status");
    lastWifiStatusMs = millis();
  }

  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());
    if (command == 's' || command == 'S') {
      if (!baselineReady) {
        printStatus("error_baseline_not_ready");
      } else if (measurementsRunning) {
        printStatus("measurements_already_running");
      } else {
        measurementsRunning = true;
        previousQuaternionReady = false;
        printStatus("measurements_started");
      }
      Serial.flush();
    } else if (command == 'p' || command == 'P') {
      if (!measurementsRunning) {
        printStatus("measurements_already_paused");
      } else {
        measurementsRunning = false;
        previousQuaternionReady = false;
        printStatus("measurements_paused");
      }
      Serial.flush();
    } else if (command == 'r' || command == 'R') {
      if (sensorReady) {
        startBaselineCapture();
      } else {
        printStatus("error_sensor_not_ready");
      }
    } else if (command == 'c' || command == 'C') {
      if (csvClearArmed &&
          millis() - csvClearArmedAtMs <= CSV_CLEAR_CONFIRM_WINDOW_MS) {
        csvClearArmed = false;
        clearCsvAfterConfirmation();
      } else {
        csvClearArmed = true;
        csvClearArmedAtMs = millis();
        printStatus("clear_armed_send_c_again_within_10s");
      }
    } else if (command == 'm' || command == 'M') {
      printLittleFsUsage();
    }
  }

  if (!sensorReady) {
    if (millis() - lastSensorAttemptMs >= SENSOR_RETRY_MS) {
      connectSensor();
    }
    delay(10);
    return;
  }

  if (bno08x.wasReset()) {
    printStatus("sensor_reset");
    if (!bno08x.enableReport(SH2_ROTATION_VECTOR, REPORT_INTERVAL_US)) {
      printStatus("error_reenable_report");
      sensorReady = false;
      lastSensorAttemptMs = millis();
      return;
    }
    startBaselineCapture();
  }

  if (bno08x.getSensorEvent(&sensorValue) &&
      sensorValue.sensorId == SH2_ROTATION_VECTOR) {
    Quaternion current;
    if (!readQuaternion(current)) {
      printStatus("error_invalid_quaternion");
      return;
    }

    if (!baselineReady) {
      addBaselineSample(current);
    } else if (measurementsRunning) {
      printRelativeRotation(current);
    }
  }

  delay(1);
}
