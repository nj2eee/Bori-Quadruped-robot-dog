#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "SparkFun_BNO080_Arduino_Library.h"
#include "configuration.h"
#include "actuator.h"
#include "FeetContactDetector.h"

// USB-serial protocol for the ROS 2 adapter on the Raspberry Pi.
// JointState positions are passed through as radians only after the host has
// loaded a verified per-joint calibration. No ROS 1/rosserial dependency.
namespace {
constexpr uint32_t kCommandTimeoutMs = 250;
constexpr size_t kMaxLineLength = 255;

const char* const kJointNames[NUM_MOTORS] = {
    "hip1_fl", "hip2_fl", "knee_fl",
    "hip1_fr", "hip2_fr", "knee_fr",
    "hip1_bl", "hip2_bl", "knee_bl",
    "hip1_br", "hip2_br", "knee_br"};
const int kServoPins[NUM_MOTORS] = {2, 1, 0, 5, 4, 3, 8, 7, 6, 11, 10, 9};
const int kFootPins[4] = {23, 22, 21, 20};
const int kServoPowerPin = 14;

Actuator* servomotors[NUM_MOTORS];
BNO080 imuSensor;
FeetContactDetector stanceFl(kFootPins[0]);
FeetContactDetector stanceFr(kFootPins[1]);
FeetContactDetector stanceBl(kFootPins[2]);
FeetContactDetector stanceBr(kFootPins[3]);

char serialLine[kMaxLineLength + 1];
size_t serialLineLength = 0;
bool serialLineOverflow = false;
bool actuatorsEnabled = false;
bool imuReady = false;
bool haveOrientation = false;
uint32_t lastOrientationMs = 0;
bool haveCommand = false;
uint32_t lastCommandMs = 0;
uint32_t lastSequence = 0;
uint32_t watchdogTrips = 0;
uint32_t lastPublishMs = 0;
uint32_t lastStatusMs = 0;
uint32_t imuSamples = 0;
float imuQuaternionX = 0.0f;
float imuQuaternionY = 0.0f;
float imuQuaternionZ = 0.0f;
float imuQuaternionW = 1.0f;
float gyroXSum = 0.0f;
float gyroYSum = 0.0f;
float gyroZSum = 0.0f;
float accelXSum = 0.0f;
float accelYSum = 0.0f;
float accelZSum = 0.0f;
}

static bool parseFloatToken(const char* token, float* value) {
  if (token == nullptr || token[0] == '\0') return false;
  char* end = nullptr;
  const float parsed = strtof(token, &end);
  if (end == token || *end != '\0' || !isfinite(parsed)) return false;
  *value = parsed;
  return true;
}

static bool parseUnsignedToken(const char* token, uint32_t* value) {
  if (token == nullptr || token[0] == '\0' || token[0] == '-') return false;
  char* end = nullptr;
  const unsigned long parsed = strtoul(token, &end, 10);
  if (end == token || *end != '\0' || parsed > 0xFFFFFFFFUL) return false;
  *value = static_cast<uint32_t>(parsed);
  return true;
}

static uint8_t calibratedCount() {
  uint8_t count = 0;
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    if (servomotors[i] != nullptr && servomotors[i]->isServoCalibrated()) ++count;
  }
  return count;
}

static void disarmActuators(bool watchdogTrip) {
  // Remove power first, then detach the PWM outputs.
  digitalWrite(kServoPowerPin, LOW);
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    if (servomotors[i] != nullptr) servomotors[i]->disconnect();
  }
  if (actuatorsEnabled && watchdogTrip) ++watchdogTrips;
  actuatorsEnabled = false;
  haveCommand = false;
}

static void sendError(const char* reason) {
  Serial.print("ERR,");
  Serial.println(reason);
}

static void handleCalibration(char** tokens, uint8_t count) {
  // CAL,index,min_cal,max_cal,min_pulse_us,max_pulse_us,min_pos,max_pos,min_limit,max_limit
  if (count != 10) {
    sendError("CAL_FIELDS");
    return;
  }
  if (actuatorsEnabled) {
    sendError("CAL_WHILE_ENABLED");
    return;
  }
  uint32_t index = 0;
  float values[8];
  if (!parseUnsignedToken(tokens[1], &index) || index >= NUM_MOTORS) {
    sendError("CAL_INDEX");
    return;
  }
  for (uint8_t i = 0; i < 8; ++i) {
    if (!parseFloatToken(tokens[i + 2], &values[i])) {
      sendError("CAL_VALUE");
      return;
    }
  }
  if (!servomotors[index]->configureCalibration(
          values[0], values[1], values[2], values[3], values[4], values[5],
          values[6], values[7])) {
    sendError("CAL_RANGE");
    return;
  }
  haveCommand = false;
  Serial.print("ACK,CAL,");
  Serial.println(index);
}

static void handleJointCommand(char** tokens, uint8_t count) {
  if (count != static_cast<uint8_t>(NUM_MOTORS + 2)) {
    sendError("SET_FIELDS");
    return;
  }
  if (calibratedCount() != NUM_MOTORS) {
    sendError("NOT_CALIBRATED");
    return;
  }
  uint32_t sequence = 0;
  if (!parseUnsignedToken(tokens[1], &sequence)) {
    sendError("SET_SEQUENCE");
    return;
  }
  float positions[NUM_MOTORS];
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    if (!parseFloatToken(tokens[i + 2], &positions[i]) ||
        !servomotors[i]->acceptsPosition(positions[i])) {
      sendError("SET_POSITION_RANGE");
      return;
    }
  }
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) servomotors[i]->setPosition(positions[i]);
  haveCommand = true;
  lastCommandMs = millis();
  lastSequence = sequence;
  Serial.print("ACK,SET,");
  Serial.println(sequence);
}

static void handleSerialLine(char* line) {
  char* tokens[NUM_MOTORS + 3];
  uint8_t count = 0;
  char* token = strtok(line, ",");
  while (token != nullptr && count < (NUM_MOTORS + 3)) {
    tokens[count++] = token;
    token = strtok(nullptr, ",");
  }
  if (token != nullptr || count == 0) {
    sendError("LINE_FIELDS");
    return;
  }

  if (strcmp(tokens[0], "PING") == 0 && count == 1) {
    Serial.println("PONG,1");
  } else if (strcmp(tokens[0], "CAL") == 0) {
    handleCalibration(tokens, count);
  } else if (strcmp(tokens[0], "SET") == 0) {
    handleJointCommand(tokens, count);
  } else if (strcmp(tokens[0], "ENABLE") == 0 && count == 1) {
    if (!haveOrientation || millis()-lastOrientationMs > 150 ||
        calibratedCount() != NUM_MOTORS || !haveCommand ||
        (millis() - lastCommandMs) > kCommandTimeoutMs) {
      sendError("ENABLE_NOT_READY");
      return;
    }
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) servomotors[i]->connect();
    digitalWrite(kServoPowerPin, HIGH);
    actuatorsEnabled = true;
    Serial.println("ACK,ENABLE");
  } else if (strcmp(tokens[0], "DISABLE") == 0 && count == 1) {
    disarmActuators(false);
    Serial.println("ACK,DISABLE");
  } else {
    sendError("UNKNOWN_COMMAND");
  }
}

static void receiveSerial() {
  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\n') {
      if (serialLineOverflow) {
        sendError("LINE_TOO_LONG");
      } else {
        serialLine[serialLineLength] = '\0';
        if (serialLineLength > 0) handleSerialLine(serialLine);
      }
      serialLineLength = 0;
      serialLineOverflow = false;
    } else if (incoming != '\r') {
      if (serialLineLength < kMaxLineLength) {
        serialLine[serialLineLength++] = incoming;
      } else {
        serialLineOverflow = true;
      }
    }
  }
}

static void sampleImu() {
  if (!imuReady || !imuSensor.dataAvailable()) return;

  // Mount the IMU aligned with base_link. Only new orientation reports
  // refresh the watchdog, never accelerometer-only or control packets.
  if (imuSensor.shtpHeader[2] != CHANNEL_GYRO) return;
  float x = imuSensor.getQuatI(), y = imuSensor.getQuatJ();
  float z = imuSensor.getQuatK(), w = imuSensor.getQuatReal();
  float norm2 = x*x + y*y + z*z + w*w;
  if (!isfinite(norm2) || norm2 < 0.81f || norm2 > 1.21f) return;
  haveOrientation = true;
  lastOrientationMs = millis();
  imuQuaternionX = x;
  imuQuaternionY = y;
  imuQuaternionZ = z;
  imuQuaternionW = w;
  gyroXSum += imuSensor.getFastGyroX();
  gyroYSum += imuSensor.getFastGyroY();
  gyroZSum += imuSensor.getFastGyroZ();
  accelXSum += imuSensor.getLinAccelX();
  accelYSum += imuSensor.getLinAccelY();
  accelZSum += imuSensor.getLinAccelZ();
  ++imuSamples;
}

static void printFloat(float value) {
  Serial.print(value, 6);
}

static void publishRobotData() {
  const uint32_t now = millis();
  if ((now - lastPublishMs) < (1000 / PUBLISH_DATA_FREQ)) return;
  lastPublishMs = now;

  if (imuSamples > 0) {
    const float divisor = static_cast<float>(imuSamples);
    Serial.print("IMU,");
    printFloat(imuQuaternionX); Serial.print(',');
    printFloat(imuQuaternionY); Serial.print(',');
    printFloat(imuQuaternionZ); Serial.print(',');
    printFloat(imuQuaternionW); Serial.print(',');
    printFloat(gyroXSum / divisor); Serial.print(',');
    printFloat(gyroYSum / divisor); Serial.print(',');
    printFloat(gyroZSum / divisor); Serial.print(',');
    printFloat(accelXSum / divisor); Serial.print(',');
    printFloat(accelYSum / divisor); Serial.print(',');
    printFloat(accelZSum / divisor); Serial.println();
  }
  imuSamples = 0;
  gyroXSum = gyroYSum = gyroZSum = 0.0f;
  accelXSum = accelYSum = accelZSum = 0.0f;

  Serial.print("CONTACT,");
  Serial.print(stanceFl.getStance() ? 1 : 0); Serial.print(',');
  Serial.print(stanceFr.getStance() ? 1 : 0); Serial.print(',');
  Serial.print(stanceBl.getStance() ? 1 : 0); Serial.print(',');
  Serial.println(stanceBr.getStance() ? 1 : 0);
}

static void publishStatus() {
  const uint32_t now = millis();
  if ((now - lastStatusMs) < 1000) return;
  lastStatusMs = now;
  Serial.print("STATUS,");
  Serial.print(actuatorsEnabled ? 1 : 0); Serial.print(',');
  Serial.print(calibratedCount()); Serial.print(',');
  Serial.print(watchdogTrips); Serial.print(',');
  Serial.println(lastSequence);
}

// Existing optional INA226 at 0x40 with a 1 milliohm Kelvin shunt.
static bool packPresent = false;
static bool readPack(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(0x40);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x40, 2) != 2) return false;
  value = uint16_t(Wire.read()) << 8;
  value |= Wire.read();
  return true;
}

static void publishPack() {
  static uint32_t last = 0;
  if (!packPresent || millis() - last < 50) return;
  last = millis();
  uint16_t bus, shunt, flags;
  if (!readPack(0x06, flags) || !(flags & 8) || !readPack(2, bus) || !readPack(1, shunt)) return;
  Serial.print("POWER,");
  Serial.print(bus * .00125f, 4);
  Serial.print(',');
  Serial.println(int16_t(shunt) * .0025f, 4);
}

void setup() {
  // Set the power gate low before initializing any peripherals.
  pinMode(kServoPowerPin, OUTPUT);
  digitalWrite(kServoPowerPin, LOW);
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    servomotors[i] = new Actuator(kJointNames[i], kServoPins[i]);
  }

  Serial.begin(115200);
  const uint32_t serialWaitStarted = millis();
  while (!Serial && (millis() - serialWaitStarted) < 1000) {}

  Wire.begin();
  Wire.setClock(200000);  // Retain the existing BNO080 I2C clock.
  // SmartElex BNO085 can be strapped to either I2C address.
  imuReady = imuSensor.begin(0x4B) || imuSensor.begin(0x4A);
  if (imuReady) {
    imuSensor.enableGyroIntegratedRotationVector(BNO080_SAMPLERATE_DELAY_MS);
    imuSensor.enableLinearAccelerometer(BNO080_SAMPLERATE_DELAY_MS);
  }

  uint16_t maker, part;
  packPresent = readPack(0xFE, maker) && maker == 0x5449 &&
                readPack(0xFF, part) && (part & 0xFFF0) == 0x2260;
  lastPublishMs = millis();
  lastStatusMs = millis();
  Serial.println("READY,1");
}

void loop() {
  const uint32_t nowUs = micros();
  static uint32_t previousUs = nowUs;
  const float dt = static_cast<float>(nowUs - previousUs) / 1000000.0f;
  previousUs = nowUs;

  receiveSerial();
  if (actuatorsEnabled && ((millis() - lastCommandMs) > kCommandTimeoutMs ||
                           millis()-lastOrientationMs > 150)) {
    disarmActuators(true);
  }
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) servomotors[i]->run(dt);
  sampleImu();
  publishRobotData();
  publishPack();
  publishStatus();
}
