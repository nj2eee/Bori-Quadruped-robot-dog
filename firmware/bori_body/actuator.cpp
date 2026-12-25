#include "actuator.h"
#include "configuration.h"
#include <math.h>

namespace {
constexpr float kMinServoPulseUs = 500.0f;
constexpr float kMaxServoPulseUs = 2500.0f;

float mapVariable(float value, float inMin, float inMax,
                  float outMin, float outMax) {
  return (value - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}
}

Actuator::Actuator(const char* nameValue, int pin)
    : name(nameValue),
      pwmPin(pin),
      setPositionValue(0.0f),
      currentPosition(0.0f),
      previousPosition(0.0f),
      currentVelocity(0.0f),
      previousVelocity(0.0f),
      minCalAngle(0.0f),
      maxCalAngle(0.0f),
      minServoUs(0.0f),
      maxServoUs(0.0f),
      minPositionAngle(0.0f),
      maxPositionAngle(0.0f),
      minLimitAngle(0.0f),
      maxLimitAngle(0.0f),
      servoCalibrated(false) {}

bool Actuator::configureCalibration(float minCal, float maxCal,
                                    float minUs, float maxUs,
                                    float minPosAngle, float maxPosAngle,
                                    float minLimit, float maxLimit) {
  if (!isfinite(minCal) || !isfinite(maxCal) || !isfinite(minUs) ||
      !isfinite(maxUs) || !isfinite(minPosAngle) || !isfinite(maxPosAngle) ||
      !isfinite(minLimit) || !isfinite(maxLimit)) {
    return false;
  }
  if (minCal >= maxCal || minUs == maxUs || minPosAngle > maxPosAngle ||
      minLimit >= maxLimit || minLimit < minCal || maxLimit > maxCal ||
      minUs < kMinServoPulseUs || minUs > kMaxServoPulseUs ||
      maxUs < kMinServoPulseUs || maxUs > kMaxServoPulseUs) {
    return false;
  }
  if (servo.attached()) {
    return false;
  }

  minCalAngle = minCal;
  maxCalAngle = maxCal;
  minServoUs = minUs;
  maxServoUs = maxUs;
  minPositionAngle = minPosAngle;
  maxPositionAngle = maxPosAngle;
  minLimitAngle = minLimit;
  maxLimitAngle = maxLimit;
  setPositionValue = (minLimitAngle + maxLimitAngle) * 0.5f;
  currentPosition = setPositionValue;
  previousPosition = setPositionValue;
  currentVelocity = 0.0f;
  previousVelocity = 0.0f;
  servoCalibrated = true;
  return true;
}

bool Actuator::acceptsPosition(float position) const {
  return servoCalibrated && isfinite(position) &&
         position >= minLimitAngle && position <= maxLimitAngle;
}

void Actuator::connect() {
  if (!servoCalibrated || servo.attached()) {
    return;
  }
  servo.attach(pwmPin, static_cast<int>(kMinServoPulseUs),
               static_cast<int>(kMaxServoPulseUs));
  writeServoPosition();
}

void Actuator::disconnect() {
  if (servo.attached()) {
    servo.detach();
  }
}

void Actuator::setPosition(float position) {
  if (acceptsPosition(position)) {
    setPositionValue = position;
  }
}

void Actuator::writeServoPosition() {
  // Fail closed: never emit raw JointState values as microsecond pulses.
  if (!servoCalibrated || !servo.attached()) {
    return;
  }
  const float clamped = constrain(setPositionValue, minLimitAngle, maxLimitAngle);
  const float pulseUs = mapVariable(clamped, minCalAngle, maxCalAngle,
                                    minServoUs, maxServoUs);
  servo.writeMicroseconds(static_cast<int>(pulseUs + 0.5f));
}

void Actuator::run(float dt) {
  writeServoPosition();
  currentPosition = setPositionValue;
  if (dt > 0.0f && isfinite(dt)) {
    currentVelocity = (1.0f - VELOCITY_FILTER) * previousVelocity +
                      VELOCITY_FILTER * (currentPosition - previousPosition) / dt;
    previousVelocity = currentVelocity;
    previousPosition = currentPosition;
  }
}
