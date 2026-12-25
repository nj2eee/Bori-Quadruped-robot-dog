#ifndef PAVLOV_MINI_ACTUATOR_H
#define PAVLOV_MINI_ACTUATOR_H

#include <Arduino.h>
#include <Servo.h>

class Actuator {
 public:
  Actuator(const char* name, int pwmPin);

  bool configureCalibration(float minCalAngle, float maxCalAngle,
                            float minServoUs, float maxServoUs,
                            float minPositionAngle, float maxPositionAngle,
                            float minLimitAngle, float maxLimitAngle);
  bool isServoCalibrated() const { return servoCalibrated; }
  bool acceptsPosition(float position) const;
  void connect();
  void disconnect();
  void setPosition(float position);
  void run(float dt);

  // Open-loop estimate only: this is the last setpoint, not encoder feedback.
  float getPosition() const { return currentPosition; }
  float getVelocity() const { return currentVelocity; }
  const char* getName() const { return name; }

 private:
  void writeServoPosition();

  const char* name;
  int pwmPin;
  Servo servo;
  float setPositionValue;
  float currentPosition;
  float previousPosition;
  float currentVelocity;
  float previousVelocity;
  float minCalAngle;
  float maxCalAngle;
  float minServoUs;
  float maxServoUs;
  float minPositionAngle;
  float maxPositionAngle;
  float minLimitAngle;
  float maxLimitAngle;
  bool servoCalibrated;
};

#endif
