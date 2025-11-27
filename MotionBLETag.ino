#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include "nrf.h"
#include "nrf_power.h"

// =========================
//  MPU6050 DEFINITIONS
// =========================
#define MPU_ADDR           0x68
#define MPU_INT_PIN        6
#define LED_PIN            LED_BUILTIN

volatile bool motionDetected = false;

// ================ BLE ================
BLEService motionService("180A");    // Custom simple service
BLECharacteristic motionChar("2A57",
                              CHR_PROPS_READ |
                              CHR_PROPS_NOTIFY);

char motionString[20];

// =====================================================
//                      MPU I2C
// =====================================================
void writeByte(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission(true);
}

uint8_t readByte(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1);
  return Wire.read();
}

// =====================================================
//            Motion Interrupt ISR
// =====================================================
void wakeISR() {
  motionDetected = true;
}

// =====================================================
//          Configure MPU for motion detect
// =====================================================
void configureMPU() {
  writeByte(0x6B, 0x00);    // exit sleep
  writeByte(0x1C, 0x01);    // accel FS ±2g
  writeByte(0x1F, 10);      // MOT_THR
  writeByte(0x20, 40);      // MOT_DUR
  writeByte(0x69, 0x15);    // MOT_DETECT_CTRL
  writeByte(0x38, 0x40);    // INT_ENABLE
}

// =====================================================
//      Simple RMS-based motion classification
// =====================================================
String classifyMotion() {
  int16_t ax, ay, az;
  float axg, ayg, azg, rms;

  // Read raw accel
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6);

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();

  axg = ax / 16384.0;
  ayg = ay / 16384.0;
  azg = az / 16384.0;

  rms = sqrt(axg*axg + ayg*ayg + azg*azg) - 1.0;  // remove gravity

  rms = abs(rms);

  if (rms < 0.03)
    return "Still";
  else if (rms < 0.1)
    return "Light";
  else
    return "Active";
}

// =====================================================
//                    Sleep Mode
// =====================================================
void enterSleep() {
  attachInterrupt(digitalPinToInterrupt(MPU_INT_PIN), wakeISR, FALLING);
  sd_power_system_off();
}

// =====================================================
//                    BLE Setup
// =====================================================
void setupBLE() {
  Bluefruit.begin();
  Bluefruit.setName("MotionTag");

  motionService.begin();
  motionChar.setProperties(CHR_PROPS_NOTIFY | CHR_PROPS_READ);
  motionChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  motionChar.setMaxLen(20);
  motionChar.begin();

  Bluefruit.Advertising.addService(motionService);
  Bluefruit.Advertising.start();
}

// =====================================================
//                       SETUP
// =====================================================
void setup() {
  delay(1000);
  Serial.begin(115200);
  Wire.begin();

  pinMode(LED_PIN, OUTPUT);
  pinMode(MPU_INT_PIN, INPUT_PULLUP);

  setupBLE();
  configureMPU();

  Serial.println("System ready.");
}

// =====================================================
//                        LOOP
// =====================================================
void loop() {

  static unsigned long lastActivity = millis();

  if (motionDetected) {
    motionDetected = false;

    digitalWrite(LED_PIN, HIGH);
    delay(100);

    // classify movement
    String m = classifyMotion();
    snprintf(motionString, sizeof(motionString), "%s", m.c_str());
    motionChar.notify((uint8_t*)motionString, strlen(motionString));

    Serial.print("Movement: ");
    Serial.println(m);

    digitalWrite(LED_PIN, LOW);
    lastActivity = millis();
  }

  // no movement → enter deep sleep
  if (millis() - lastActivity > 30000) {
    Serial.println("Entering sleep...");
    enterSleep();
    Serial.println("Woke up!");
    lastActivity = millis();
  }
}