#include "CsvStorage.h"

#include <stdio.h>
#include <string.h>

constexpr char CsvStorage::kCsvPath[];
constexpr char CsvStorage::kMeasurementPrefix[];
constexpr char CsvStorage::kCsvHeader[];

CsvDownloadStream::~CsvDownloadStream() { close(); }

int CsvDownloadStream::available() {
  if (owner_ == nullptr) {
    return 0;
  }

  xSemaphoreTake(owner_->filesystemMutex_, portMAX_DELAY);
  const int availableBytes = file_.available();
  xSemaphoreGive(owner_->filesystemMutex_);
  if (availableBytes <= 0) {
    return 0;
  }
  return static_cast<int>(min(static_cast<size_t>(availableBytes), remaining_));
}

int CsvDownloadStream::read() {
  char byte;
  return readBytes(&byte, 1) == 1 ? static_cast<uint8_t>(byte) : -1;
}

int CsvDownloadStream::peek() {
  if (owner_ == nullptr) {
    return -1;
  }

  xSemaphoreTake(owner_->filesystemMutex_, portMAX_DELAY);
  const int value = remaining_ > 0 ? file_.peek() : -1;
  xSemaphoreGive(owner_->filesystemMutex_);
  return value;
}

size_t CsvDownloadStream::readBytes(char *buffer, size_t length) {
  if (owner_ == nullptr) {
    return 0;
  }

  xSemaphoreTake(owner_->filesystemMutex_, portMAX_DELAY);
  const size_t count = min(length, remaining_);
  const size_t bytesRead = count > 0
                               ? file_.read(reinterpret_cast<uint8_t *>(buffer), count)
                               : 0;
  remaining_ -= bytesRead;
  xSemaphoreGive(owner_->filesystemMutex_);
  return bytesRead;
}

void CsvDownloadStream::close() {
  if (owner_ == nullptr) {
    file_.close();
    filename_ = "";
    return;
  }

  CsvStorage *owner = owner_;
  xSemaphoreTake(owner->filesystemMutex_, portMAX_DELAY);
  file_.close();
  owner->csvDownloadInProgress_ = false;
  xSemaphoreGive(owner->filesystemMutex_);

  owner_ = nullptr;
  filename_ = "";
  remaining_ = 0;
  snapshotSize_ = 0;
}

String CsvStorage::baseFilename(const String &filename) {
  const int slash = filename.lastIndexOf('/');
  return slash >= 0 ? filename.substring(slash + 1) : filename;
}

bool CsvStorage::parseSessionId(const String &filename, uint32_t &sessionId) {
  const String base = baseFilename(filename);
  const size_t prefixLength = strlen(kMeasurementPrefix);
  if (!base.startsWith(kMeasurementPrefix) || !base.endsWith(".csv") ||
      base.length() <= prefixLength + 4) {
    return false;
  }

  const size_t digitsEnd = base.length() - 4;
  uint32_t parsed = 0;
  for (size_t i = prefixLength; i < digitsEnd; ++i) {
    const char digit = base[i];
    if (digit < '0' || digit > '9') {
      return false;
    }
    parsed = parsed * 10 + static_cast<uint32_t>(digit - '0');
  }
  sessionId = parsed;
  return true;
}

bool CsvStorage::isManagedCsvFilename(const String &filename) {
  if (filename.indexOf('/') >= 0 || filename.indexOf('\\') >= 0) {
    return false;
  }
  if (filename == baseFilename(String(kCsvPath))) {
    return true;
  }
  uint32_t ignoredId = 0;
  return parseSessionId(filename, ignoredId);
}

void CsvStorage::scanNextSessionId() {
  uint32_t highestSessionId = 0;
  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) {
    nextSessionId_ = 1;
    return;
  }

  File entry = root.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      uint32_t sessionId = 0;
      if (parseSessionId(String(entry.name()), sessionId) &&
          sessionId > highestSessionId) {
        highestSessionId = sessionId;
      }
    }
    entry.close();
    entry = root.openNextFile();
  }
  root.close();

  nextSessionId_ = highestSessionId == UINT32_MAX ? 1 : highestSessionId + 1;
}

bool CsvStorage::begin() {
  filesystemMutex_ = xSemaphoreCreateMutex();
  if (filesystemMutex_ == nullptr) {
    Serial.println(kCsvHeader);
    Serial.printf("%lu,error_filesystem_mutex,,,,,,,,,,,,,\n",
                  static_cast<unsigned long>(millis()));
    return false;
  }

  // Never format automatically: preserve existing measurements if mounting fails.
  littleFsReady_ = LittleFS.begin(false);
  if (!littleFsReady_) {
    Serial.println(kCsvHeader);
    printStatus("error_littlefs_mount");
    return true;
  }

  const bool needsHeader = !LittleFS.exists(kCsvPath);
  File file = LittleFS.open(kCsvPath, FILE_APPEND);
  if (!file) {
    Serial.println(kCsvHeader);
    printStatus("error_csv_open");
    littleFsReady_ = false;
    return true;
  }

  if (needsHeader || file.size() == 0) {
    file.println(kCsvHeader);
  }
  file.close();
  scanNextSessionId();

  // Put the header on Serial Monitor too, once per boot.
  Serial.println(kCsvHeader);
  printStatus("storage_ready");
  return true;
}

bool CsvStorage::beginMeasurementSession() {
  if (!littleFsReady_) {
    printStatus("error_littlefs_unavailable");
    return false;
  }
  if (csvWriteDisabled_) {
    printStatus("error_csv_write_disabled");
    return false;
  }

  char filename[40] = {};
  bool created = false;
  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  uint32_t candidateId = nextSessionId_;
  while (candidateId != 0) {
    snprintf(filename, sizeof(filename), "/measurement_%06lu.csv",
             static_cast<unsigned long>(candidateId));
    if (!LittleFS.exists(filename)) {
      break;
    }
    ++candidateId;
  }

  const size_t freeBytes = LittleFS.totalBytes() > LittleFS.usedBytes()
                               ? LittleFS.totalBytes() - LittleFS.usedBytes()
                               : 0;
  if (candidateId != 0 &&
      freeBytes >= strlen(kCsvHeader) + 2 + kFreeSpaceReserveBytes) {
    File file = LittleFS.open(filename, FILE_WRITE);
    if (file) {
      const size_t written = file.println(kCsvHeader);
      file.close();
      created = written == strlen(kCsvHeader) + 2;
      if (created) {
        strlcpy(activeSessionName_, filename, sizeof(activeSessionName_));
        nextSessionId_ = candidateId == UINT32_MAX ? 1 : candidateId + 1;
        storageErrorReported_ = false;
      } else {
        LittleFS.remove(filename);
      }
    }
  }
  xSemaphoreGive(filesystemMutex_);

  if (!created) {
    csvWriteDisabled_ = true;
    if (!storageErrorReported_) {
      Serial.printf("%lu,measurement_file_create_error,,,,,,,,,,,,,\n",
                    static_cast<unsigned long>(millis()));
      storageErrorReported_ = true;
    }
  }
  return created;
}

void CsvStorage::endMeasurementSession() {
  if (filesystemMutex_ == nullptr) {
    activeSessionName_[0] = '\0';
    return;
  }
  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  activeSessionName_[0] = '\0';
  xSemaphoreGive(filesystemMutex_);
}

String CsvStorage::activeSessionName() {
  if (filesystemMutex_ == nullptr) {
    return String();
  }
  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  const String filename = activeSessionName_;
  xSemaphoreGive(filesystemMutex_);
  return filename;
}

String CsvStorage::latestCsvFilename() {
  if (!littleFsReady_) {
    return String(baseFilename(String(kCsvPath)));
  }
  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  if (activeSessionName_[0] != '\0') {
    const String active = baseFilename(String(activeSessionName_));
    xSemaphoreGive(filesystemMutex_);
    return active;
  }

  uint32_t candidateId = nextSessionId_;
  while (candidateId > 1) {
    --candidateId;
    char filename[40];
    snprintf(filename, sizeof(filename), "/measurement_%06lu.csv",
             static_cast<unsigned long>(candidateId));
    if (LittleFS.exists(filename)) {
      xSemaphoreGive(filesystemMutex_);
      return baseFilename(String(filename));
    }
  }
  xSemaphoreGive(filesystemMutex_);
  return String(baseFilename(String(kCsvPath)));
}

String CsvStorage::listCsvFilesJson() {
  if (!littleFsReady_) {
    return String("{\"files\":[]}");
  }

  String json = "{\"files\":[";
  bool first = true;
  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  File root = LittleFS.open("/");
  File entry = root ? root.openNextFile() : File();
  while (entry) {
    if (!entry.isDirectory()) {
      const String filename = baseFilename(String(entry.name()));
      if (isManagedCsvFilename(filename)) {
        if (!first) {
          json += ',';
        }
        first = false;
        uint32_t parsedSessionId = 0;
        const bool isSession = parseSessionId(filename, parsedSessionId);
        const bool isActive = isSession &&
            filename == baseFilename(String(activeSessionName_));
        json += "{\"name\":\"";
        json += filename;
        json += "\",\"size\":";
        json += String(static_cast<unsigned long>(entry.size()));
        json += ",\"deletable\":";
        json += isSession ? "true" : "false";
        json += ",\"active\":";
        json += isActive ? "true" : "false";
        json += '}';
      }
    }
    entry.close();
    entry = root.openNextFile();
  }
  root.close();
  xSemaphoreGive(filesystemMutex_);
  json += "]}";
  return json;
}

CsvDeleteResult CsvStorage::deleteMeasurementFile(const String &filename) {
  if (!littleFsReady_) {
    return CsvDeleteResult::StorageUnavailable;
  }
  if (!isManagedCsvFilename(filename) ||
      filename == baseFilename(String(kCsvPath))) {
    return CsvDeleteResult::InvalidFilename;
  }

  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  if (filename == baseFilename(String(activeSessionName_))) {
    xSemaphoreGive(filesystemMutex_);
    return CsvDeleteResult::ActiveSession;
  }
  if (csvDownloadInProgress_) {
    xSemaphoreGive(filesystemMutex_);
    return CsvDeleteResult::DownloadInProgress;
  }

  char path[48];
  snprintf(path, sizeof(path), "/%s", filename.c_str());
  if (!LittleFS.exists(path)) {
    xSemaphoreGive(filesystemMutex_);
    return CsvDeleteResult::FileUnavailable;
  }
  const bool removed = LittleFS.remove(path);
  xSemaphoreGive(filesystemMutex_);

  if (!removed) {
    return CsvDeleteResult::DeleteFailed;
  }
  char status[80];
  snprintf(status, sizeof(status), "measurement_file_deleted_%s",
           filename.c_str());
  printStatus(status);
  return CsvDeleteResult::Deleted;
}

void CsvStorage::writeLine(const char *line) {
  Serial.println(line);

  if (!littleFsReady_ || csvWriteDisabled_) {
    return;
  }

  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  const char *path = activeSessionName_[0] != '\0'
                         ? activeSessionName_
                         : kCsvPath;
  File file = LittleFS.open(path, FILE_APPEND);
  if (!file) {
    xSemaphoreGive(filesystemMutex_);
    csvWriteDisabled_ = true;
    if (!storageErrorReported_) {
      Serial.printf("%lu,storage_open_error,,,,,,,,,,,,,\n",
                    static_cast<unsigned long>(millis()));
      storageErrorReported_ = true;
    }
    return;
  }

  const size_t lineLength = strlen(line);
  const size_t totalBytes = LittleFS.totalBytes();
  const size_t usedBytes = LittleFS.usedBytes();
  const size_t freeBytes = totalBytes > usedBytes ? totalBytes - usedBytes : 0;
  if (freeBytes < lineLength + kFreeSpaceReserveBytes) {
    file.close();
    xSemaphoreGive(filesystemMutex_);
    csvWriteDisabled_ = true;
    if (!storageErrorReported_) {
      Serial.printf("%lu,storage_full,,,,,,,,,,,,,\n",
                    static_cast<unsigned long>(millis()));
      storageErrorReported_ = true;
    }
    return;
  }

  const size_t written = file.println(line);
  file.close();
  xSemaphoreGive(filesystemMutex_);
  if (written != lineLength + 2) {
    csvWriteDisabled_ = true;
    if (!storageErrorReported_) {
      Serial.printf("%lu,storage_write_error,,,,,,,,,,,,,\n",
                    static_cast<unsigned long>(millis()));
      storageErrorReported_ = true;
    }
  }
}

void CsvStorage::printStatus(const char *status, int samples) {
  char row[128];
  if (samples >= 0) {
    snprintf(row, sizeof(row), "%lu,%s,,,,,%d,,,,,,,,",
             static_cast<unsigned long>(millis()), status, samples);
  } else {
    snprintf(row, sizeof(row), "%lu,%s,,,,,,,,,,,,,",
             static_cast<unsigned long>(millis()), status);
  }
  writeLine(row);
}

void CsvStorage::printLittleFsUsage() {
  if (!littleFsReady_) {
    printStatus("littlefs_unavailable");
    return;
  }

  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  const size_t totalBytes = LittleFS.totalBytes();
  const size_t usedBytes = LittleFS.usedBytes();
  xSemaphoreGive(filesystemMutex_);

  const size_t freeBytes = totalBytes > usedBytes ? totalBytes - usedBytes : 0;
  char status[100];
  snprintf(status, sizeof(status), "littlefs_total_%u_used_%u_free_%u",
           static_cast<unsigned>(totalBytes),
           static_cast<unsigned>(usedBytes),
           static_cast<unsigned>(freeBytes));
  printStatus(status);
}

void CsvStorage::handleClearCommand() {
  if (csvClearArmed_ &&
      millis() - csvClearArmedAtMs_ <= kClearConfirmWindowMs) {
    csvClearArmed_ = false;
    clearCsvAfterConfirmation();
  } else {
    csvClearArmed_ = true;
    csvClearArmedAtMs_ = millis();
    printStatus("clear_armed_send_c_again_within_10s");
  }
}

void CsvStorage::clearCsvAfterConfirmation() {
  if (!littleFsReady_) {
    printStatus("error_littlefs_unavailable");
    return;
  }

  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  if (csvDownloadInProgress_) {
    xSemaphoreGive(filesystemMutex_);
    printStatus("error_download_in_progress");
    return;
  }

  const bool removed = !LittleFS.exists(kCsvPath) || LittleFS.remove(kCsvPath);
  File file;
  if (removed) {
    file = LittleFS.open(kCsvPath, FILE_WRITE);
  }
  const bool headerWritten = file &&
      file.println(kCsvHeader) == strlen(kCsvHeader) + 2;
  file.close();
  xSemaphoreGive(filesystemMutex_);

  if (!removed || !headerWritten) {
    printStatus("error_csv_clear");
    return;
  }

  csvWriteDisabled_ = false;
  storageErrorReported_ = false;
  printStatus("csv_cleared_logging_resumed");
}

CsvDownloadResult CsvStorage::beginDownload(const String &filename,
                                            CsvDownloadStream &stream) {
  if (!littleFsReady_) {
    return CsvDownloadResult::StorageUnavailable;
  }
  if (!isManagedCsvFilename(filename)) {
    return CsvDownloadResult::InvalidFilename;
  }

  stream.close();
  char path[48];
  snprintf(path, sizeof(path), "/%s", filename.c_str());
  xSemaphoreTake(filesystemMutex_, portMAX_DELAY);
  const bool fileExists = LittleFS.exists(path);
  File file = LittleFS.open(path, FILE_READ);
  const size_t snapshotSize = file ? file.size() : 0;
  if (!fileExists || !file || snapshotSize == 0) {
    xSemaphoreGive(filesystemMutex_);
    return CsvDownloadResult::FileUnavailable;
  }

  stream.owner_ = this;
  stream.file_ = file;
  stream.filename_ = String("/") + filename;
  stream.remaining_ = snapshotSize;
  stream.snapshotSize_ = snapshotSize;
  csvDownloadInProgress_ = true;
  xSemaphoreGive(filesystemMutex_);
  return CsvDownloadResult::Ready;
}
