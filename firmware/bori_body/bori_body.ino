#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "SparkFun_BNO080_Arduino_Library.h"
#include "configuration.h"
#include "st_bus.h"
#include "FeetContactDetector.h"

// USB-serial protocol for the ROS 2 adapter on the Raspberry Pi.
// JointState positions are passed through as radians only after the host has
// loaded a verified per-joint calibration. No ROS 1/rosserial dependency.
namespace {
constexpr uint32_t kCommandTimeoutMs = 250;
constexpr size_t kMaxLineLength = 255;

const int kFootPins[4] = {23, 22, 21, 20};
const int kServoPowerPin = 14;

st::Calibration limits[NUM_MOTORS];
uint16_t targets[NUM_MOTORS], startPositions[NUM_MOTORS];
constexpr unsigned kRunSense=3;
bool running=false;
uint32_t poweredAt=0, lastBus=0;
uint8_t nextServo=0;

static void transmit(const st::Frame &f){
  Serial1.write(f.b,f.n);
  Serial1.flush(); // transmitterEnable releases the bus after the last stop bit
}

static bool readRegisters(uint8_t id,uint8_t reg,uint8_t len,uint8_t *out){
  if(len>15) return false;
  Serial1.clear();
  st::Frame f(id,2);
  f.add(reg); f.add(len); f.finish(); transmit(f);
  uint8_t rx[21];
  unsigned n=0;
  const uint32_t start=micros();
  while(n<len+6u && micros()-start<1800){
    int v=Serial1.read();
    if(v>=0) rx[n++]=v;
  }
  if(n!=len+6u || !st::valid(rx,n,id))return false;
  memcpy(out,rx+5,len);
  return true;
}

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
    if (limits[i].valid()) ++count;
  }
  return count;
}

// Apply the same tilt interlock before raising the gate and while running.
static bool orientationSafe() {
  return haveOrientation && millis()-lastOrientationMs <= 150 &&
         1.f-2.f*(imuQuaternionX*imuQuaternionX+imuQuaternionY*imuQuaternionY) > .70f;
}

static void disarmActuators(bool watchdogTrip) {
  digitalWrite(kServoPowerPin, LOW);
  running=false;
  digitalWrite(13,watchdogTrip);
  if (actuatorsEnabled && watchdogTrip) ++watchdogTrips;
  actuatorsEnabled = false;
  haveCommand = false;
}

static void sendError(const char* reason) {
  Serial.print("ERR,");
  Serial.println(reason);
}

static void busFault(const char *reason){
  disarmActuators(true);
  sendError(reason);
}

static void busStep(){
  if(!actuatorsEnabled) return;
  if(!digitalRead(kRunSense)) return busFault("STOP_OPEN");
  const uint32_t now=millis();
  if(now-poweredAt<500 || now-lastBus<10) return;
  lastBus=now;
  uint8_t data[15],mode,torque;
  uint8_t id=nextServo+1;
  if(!running && nextServo==0){
    transmit(st::torque(false));
    delayMicroseconds(100);
  }
  if(!running && (!readRegisters(id,33,1,&mode) || mode!=0))
    return busFault("ID_OR_MODE");
  if(!readRegisters(id,40,1,&torque) || torque!=(running?1:0))
    return busFault("TORQUE_STATE");
  if(!readRegisters(id,56,15,data)) return busFault("NO_FEEDBACK");
  int pos=data[0]+256*data[1];
  if(pos>4095 || data[6]<105 || data[6]>120 || data[7]>=60 || data[9])
    return busFault("SERVO_STATUS");
  if(abs(pos-int(targets[nextServo]))>(running?400:100))
    return busFault("TRACKING");
  Serial.printf("ST,%u,%d,%u,%u,%u\n",unsigned(id),pos,unsigned(data[6]),
                unsigned(data[7]),unsigned(data[13]+256*data[14]));
  if(!running) startPositions[nextServo]=pos;
  nextServo=(nextServo+1)%NUM_MOTORS;
  if(!running && nextServo!=0) return;
  if(!digitalRead(kRunSense)) return busFault("STOP_OPEN");
  if(!running){
    for(unsigned i=0;i<NUM_MOTORS;i++)
      if(abs(int(startPositions[i])-int(targets[i]))>100) return busFault("START_MOVED");
  }
  transmit(st::goals(targets));
  if(!running){
    delayMicroseconds(150);
    if(!digitalRead(kRunSense)) return busFault("STOP_OPEN");
    transmit(st::torque(true));
    running=true;
    Serial.println("ACTIVE,1");
  }
}

static void handleCalibration(char** tokens, uint8_t count) {
  // STCAL,index,lo_rad,hi_rad,first_tick,last_tick
  if (count != 6) {
    sendError("CAL_FIELDS");
    return;
  }
  if (actuatorsEnabled) {
    sendError("CAL_WHILE_ENABLED");
    return;
  }
  uint32_t index = 0;
  float values[4];
  if (!parseUnsignedToken(tokens[1], &index) || index >= NUM_MOTORS) {
    sendError("CAL_INDEX");
    return;
  }
  for (uint8_t i = 0; i < 4; ++i) {
    if (!parseFloatToken(tokens[i + 2], &values[i])) {
      sendError("CAL_VALUE");
      return;
    }
  }
  if (!limits[index].set(values[0],values[1],values[2],values[3])) {
    sendError("CAL_RANGE");
    return;
  }
  haveCommand = false;
  Serial.print("ACK,STCAL,");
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
        !limits[i].accepts(positions[i])) {
      sendError("SET_POSITION_RANGE");
      return;
    }
  }
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) targets[i]=limits[i].ticks(positions[i]);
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
    Serial.println("PONG,ST3215-HS");
  } else if (strcmp(tokens[0], "STCAL") == 0) {
    handleCalibration(tokens, count);
  } else if (strcmp(tokens[0], "SET") == 0) {
    handleJointCommand(tokens, count);
  } else if (strcmp(tokens[0], "ENABLE") == 0 && count == 1) {
    if (!orientationSafe() ||
        calibratedCount() != NUM_MOTORS || !haveCommand ||
        (millis() - lastCommandMs) > kCommandTimeoutMs) {
      sendError("ENABLE_NOT_READY");
      return;
    }
    if(actuatorsEnabled || digitalRead(kRunSense)) {sendError("ARM_STATE");return;}
    digitalWrite(13,LOW);
    poweredAt=millis();
    nextServo=0;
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
  for (unsigned budget=256; budget && Serial.available()>0; --budget) {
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
  const float scale = 1.f / sqrtf(norm2);
  x *= scale;
  y *= scale;
  z *= scale;
  w *= scale;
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

void setup() {
  // Set the power gate low before initializing any peripherals.
  pinMode(kServoPowerPin, OUTPUT);
  digitalWrite(kServoPowerPin, LOW);
  pinMode(13,OUTPUT);
  pinMode(kRunSense,INPUT_PULLDOWN);
  Serial1.begin(1000000);
  Serial1.transmitterEnable(2);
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

  lastPublishMs = millis();
  lastStatusMs = millis();
  Serial.println("READY,ST3215-HS");
}

void loop() {
  receiveSerial();
  if (actuatorsEnabled && (!orientationSafe() ||
                           millis()-lastCommandMs > kCommandTimeoutMs)) {
    disarmActuators(true);
  }
  busStep();
  sampleImu();
  publishRobotData();
  publishStatus();
}
