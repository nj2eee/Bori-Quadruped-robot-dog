// BORI Rev A, Teensy 4.0. Bench only. Disconnect servo feeds, motors and J1.
// No ARM operation, PWM outputs, EEPROM writes or motion protocol.
#include <Arduino.h>
#include <Wire.h>
constexpr uint8_t monitor = 0x40;
constexpr uint8_t armPin = 14, beeper = 12, faultLed = 13;
constexpr uint8_t feet[] = {23, 22, 21, 20};

bool readRegister(uint8_t address, uint16_t &value) {
  Wire.beginTransmission(monitor);
  Wire.write(address);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(monitor, uint8_t(2)) != 2) return false;
  value = (uint16_t(Wire.read()) << 8) | Wire.read();
  return true;
}

void setup() {
  digitalWrite(armPin, LOW);
  pinMode(armPin, OUTPUT);
  for (unsigned i = 0; i < 12; ++i) pinMode(i, INPUT);
  pinMode(beeper, OUTPUT);
  pinMode(faultLed, OUTPUT);
  digitalWrite(faultLed, HIGH);
  digitalWrite(beeper, HIGH);
  delay(120);
  digitalWrite(beeper, LOW);
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  analogReadResolution(10);
}

void loop() {
  uint16_t maker, part, bus, shunt;
  bool ok = readRegister(0xfe, maker) && maker == 0x5449 &&
            readRegister(0xff, part) && (part >> 4) == 0x226 &&
            readRegister(2, bus) && readRegister(1, shunt);
  digitalWrite(faultLed, ok ? LOW : HIGH);
  if (ok) {
    Serial.print("bus_mV="); Serial.print(bus * 1.25f, 2);
    Serial.print(" shunt_uV="); Serial.print(int16_t(shunt) * 2.5f, 1);
  } else Serial.print("INA226 missing or wrong ID");
  Serial.print(" Hall_FL_FR_BL_BR=");
  for (auto pin : feet) { Serial.print(analogRead(pin)); Serial.print(' '); }
  Serial.println();
  delay(500);
}
