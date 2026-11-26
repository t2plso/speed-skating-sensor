#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <math.h>

// Keep the existing hardware, report, and Serial Monitor settings.
constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;
constexpr uint8_t BNO08X_ADDRESS = 0x4B;
constexpr uint32_t REPORT_INTERVAL_US = 50000;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint16_t BASELINE_SAMPLE_COUNT = 40;
constexpr uint32_t SENSOR_RETRY_MS = 2000;

Adafruit_BNO08x bno08x(-1);
sh2_SensorValue_t sensorValue;

struct Quaternion {
  float w;
  float x;
  float y;
  float z;
};

Quaternion baseline = {1.0f, 0.0f, 0.0f, 0.0f};
Quaternion baselineSum = {0.0f, 0.0f, 0.0f, 0.0f};
Quaternion baselineReference = {1.0f, 0.0f, 0.0f, 0.0f};
uint16_t baselineSamples = 0;
bool baselineReady = false;
bool sensorReady = false;
uint32_t lastSensorAttemptMs = 0;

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

void printStatus(const char *status, int samples = -1) {
  Serial.print(millis());
  Serial.print(',');
  Serial.print(status);
  Serial.print(",,,,,");
  if (samples >= 0) {
    Serial.println(samples);
  } else {
    Serial.println();
  }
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

  if (baselineSamples >= BASELINE_SAMPLE_COUNT) {
    baseline = baselineSum;
    if (!normalize(baseline)) {
      printStatus("error_baseline_average");
      startBaselineCapture();
      return;
    }

    baselineReady = true;
    printStatus("baseline_saved", BASELINE_SAMPLE_COUNT);
  }
}

void printRelativeRotation(const Quaternion &current) {
  // qRelative = conjugate(qBaseline) * qCurrent.
  // The resulting axis is in the baseline sensor coordinate frame.
  Quaternion relative = multiply(conjugate(baseline), current);
  if (!normalize(relative)) {
    printStatus("error_relative_quaternion");
    return;
  }

  // q and -q are equivalent. Keep w >= 0 to report the shortest angle, 0..180°.
  if (relative.w < 0.0f) {
    relative.w = -relative.w;
    relative.x = -relative.x;
    relative.y = -relative.y;
    relative.z = -relative.z;
  }

  const float vectorNorm = sqrtf(relative.x * relative.x +
                                relative.y * relative.y +
                                relative.z * relative.z);
  const float angleDegrees =
      2.0f * atan2f(vectorNorm, relative.w) * (180.0f / PI);

  float axisX = 0.0f;
  float axisY = 0.0f;
  float axisZ = 0.0f;
  if (vectorNorm > 1.0e-6f) {
    axisX = relative.x / vectorNorm;
    axisY = relative.y / vectorNorm;
    axisZ = relative.z / vectorNorm;
  }

  Serial.print(millis());
  Serial.print(",ok,");
  Serial.print(angleDegrees, 2);
  Serial.print(',');
  Serial.print(axisX, 4);
  Serial.print(',');
  Serial.print(axisY, 4);
  Serial.print(',');
  Serial.print(axisZ, 4);
  Serial.println(',');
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
  Serial.println("time_ms,status,angle_deg,axis_x,axis_y,axis_z,baseline_samples");

  Wire.begin(SDA_PIN, SCL_PIN);
  connectSensor();
}

void loop() {
  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());
    if (command == 'r' || command == 'R') {
      if (sensorReady) {
        startBaselineCapture();
      } else {
        printStatus("error_sensor_not_ready");
      }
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
    } else {
      printRelativeRotation(current);
    }
  }
}
