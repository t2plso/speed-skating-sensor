#pragma once

#include <Arduino.h>
#include <LittleFS.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

class CsvStorage;

class CsvDownloadStream : public Stream {
 public:
  CsvDownloadStream() = default;
  ~CsvDownloadStream() override;

  int available() override;
  int read() override;
  int peek() override;
  size_t readBytes(char *buffer, size_t length) override;
  size_t write(uint8_t) override { return 0; }
  size_t size() const { return snapshotSize_; }
  String name() const { return filename_; }
  void close();

 private:
  friend class CsvStorage;
  CsvStorage *owner_ = nullptr;
  File file_;
  String filename_;
  size_t remaining_ = 0;
  size_t snapshotSize_ = 0;
};

enum class CsvDownloadResult {
  Ready,
  StorageUnavailable,
  FileUnavailable,
  InvalidFilename,
};

enum class CsvDeleteResult {
  Deleted,
  StorageUnavailable,
  InvalidFilename,
  ActiveSession,
  DownloadInProgress,
  FileUnavailable,
  DeleteFailed,
};

class CsvStorage {
 public:
  CsvStorage() = default;

  // Returns false only when the filesystem mutex cannot be created.
  bool begin();
  bool isReady() const { return littleFsReady_; }

  void writeLine(const char *line);
  void printStatus(const char *status, int samples = -1);
  void printLittleFsUsage();
  void handleClearCommand();

  bool beginMeasurementSession();
  void endMeasurementSession();
  String activeSessionName();
  String latestCsvFilename();
  String listCsvFilesJson();
  CsvDeleteResult deleteMeasurementFile(const String &filename);

  CsvDownloadResult beginDownload(const String &filename,
                                  CsvDownloadStream &stream);

 private:
  friend class CsvDownloadStream;

  void clearCsvAfterConfirmation();

  static constexpr size_t kFreeSpaceReserveBytes = 8192;
  static constexpr uint32_t kClearConfirmWindowMs = 10000;
  static constexpr char kCsvPath[] = "/measurements.csv";
  static constexpr char kMeasurementPrefix[] = "measurement_";
  static constexpr char kCsvHeader[] =
      "time_ms,status,angle_deg,axis_x,axis_y,axis_z,baseline_samples,"
      "q_w,q_x,q_y,q_z,delta_angle_deg,delta_axis_x,delta_axis_y,delta_axis_z";

  SemaphoreHandle_t filesystemMutex_ = nullptr;
  bool littleFsReady_ = false;
  bool storageErrorReported_ = false;
  bool csvWriteDisabled_ = false;
  bool csvDownloadInProgress_ = false;
  bool csvClearArmed_ = false;
  uint32_t csvClearArmedAtMs_ = 0;
  uint32_t nextSessionId_ = 1;
  char activeSessionName_[40] = {};

  static bool parseSessionId(const String &filename, uint32_t &sessionId);
  static bool isManagedCsvFilename(const String &filename);
  static String baseFilename(const String &filename);
  void scanNextSessionId();
};
