#include <Wire.h>
#include <ArduinoBLE.h>
#include "SparkFun_BMI270_Arduino_Library.h"

BMI270 imu;

// =====================================================
// PINY
// =====================================================

constexpr int PIN_SWITCH = D1;
constexpr int PIN_BUTTON = D2;

constexpr uint8_t IMU_ADDRESS = 0x68;

// =====================================================
// BLE UUID
// =====================================================

const char* SERVICE_UUID =
  "7A200000-2A1B-4C3D-8E5F-123456789ABC";

const char* DATA_UUID =
  "7A200001-2A1B-4C3D-8E5F-123456789ABC";

const char* RATE_UUID =
  "7A200002-2A1B-4C3D-8E5F-123456789ABC";

// =====================================================
// BLE
// =====================================================

BLEService demoService(SERVICE_UUID);

// 20-bajtowy pakiet danych
BLECharacteristic dataCharacteristic(
  DATA_UUID,
  BLENotify,
  20
);

// 1 bajt: częstotliwość 1-100 Hz
BLEByteCharacteristic rateCharacteristic(
  RATE_UUID,
  BLERead | BLEWrite
);

// =====================================================
// USTAWIENIA
// =====================================================

uint8_t refreshHz = 10;

uint32_t lastSendUs = 0;
uint16_t sequenceNumber = 0;

// =====================================================
// HELPERY DO PAKOWANIA LITTLE-ENDIAN
// =====================================================

void putU16(uint8_t* p, uint16_t value) {
  p[0] = value & 0xFF;
  p[1] = (value >> 8) & 0xFF;
}

void putI16(uint8_t* p, int16_t value) {
  putU16(p, (uint16_t)value);
}

void putU32(uint8_t* p, uint32_t value) {
  p[0] = value & 0xFF;
  p[1] = (value >> 8) & 0xFF;
  p[2] = (value >> 16) & 0xFF;
  p[3] = (value >> 24) & 0xFF;
}

int16_t clampToInt16(float value) {
  if (value > 32767.0f) return 32767;
  if (value < -32768.0f) return -32768;
  return (int16_t)value;
}

// =====================================================
// UNIKALNA NAZWA URZĄDZENIA
// =====================================================

String createDeviceName() {
  String address = BLE.address();

  // np. "aa:bb:cc:dd:ee:ff"
  address.replace(":", "");

  if (address.length() >= 4) {
    String suffix = address.substring(address.length() - 4);
    suffix.toUpperCase();

    return "ZPI-" + suffix;
  }

  return "ZPI-SENSOR";
}

// =====================================================
// WYSYŁANIE PAKIETU
// =====================================================

void sendSensorPacket() {

  if (imu.getSensorData() != BMI2_OK) {
    return;
  }

  uint8_t packet[20];

  uint32_t timestamp = millis();

  // mg
  int16_t ax = clampToInt16(imu.data.accelX * 1000.0f);
  int16_t ay = clampToInt16(imu.data.accelY * 1000.0f);
  int16_t az = clampToInt16(imu.data.accelZ * 1000.0f);

  // 0.1 deg/s
  int16_t gx = clampToInt16(imu.data.gyroX * 10.0f);
  int16_t gy = clampToInt16(imu.data.gyroY * 10.0f);
  int16_t gz = clampToInt16(imu.data.gyroZ * 10.0f);

  bool buttonPressed =
    digitalRead(PIN_BUTTON) == LOW;

  bool switchOn =
    digitalRead(PIN_SWITCH) == LOW;

  uint8_t flags = 0;

  if (buttonPressed) {
    flags |= 0b00000001;
  }

  if (switchOn) {
    flags |= 0b00000010;
  }

  /*
      PAKIET 20 BAJTÓW

      0-3   timestamp ms
      4-5   sequence number

      6-7   accel X [mg]
      8-9   accel Y [mg]
      10-11 accel Z [mg]

      12-13 gyro X [0.1 deg/s]
      14-15 gyro Y
      16-17 gyro Z

      18    flags:
            bit 0 = button
            bit 1 = switch

      19    refresh rate Hz
  */

  putU32(&packet[0], timestamp);
  putU16(&packet[4], sequenceNumber);

  putI16(&packet[6], ax);
  putI16(&packet[8], ay);
  putI16(&packet[10], az);

  putI16(&packet[12], gx);
  putI16(&packet[14], gy);
  putI16(&packet[16], gz);

  packet[18] = flags;
  packet[19] = refreshHz;

  dataCharacteristic.writeValue(packet, sizeof(packet));

  sequenceNumber++;
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("==============================");
  Serial.println("ZPI SENSOR DEMO");
  Serial.println("==============================");

  // GPIO
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_SWITCH, INPUT_PULLUP);

  // IMU
  Wire.begin();

  Serial.print("BMI270... ");

  if (imu.beginI2C(IMU_ADDRESS) != BMI2_OK) {
    Serial.println("ERROR");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("OK");

  // BLE
  Serial.print("BLE... ");

  if (!BLE.begin()) {
    Serial.println("ERROR");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("OK");

  String deviceName = createDeviceName();

  BLE.setLocalName(deviceName.c_str());
  BLE.setDeviceName(deviceName.c_str());

  BLE.setAdvertisedService(demoService);

  demoService.addCharacteristic(dataCharacteristic);
  demoService.addCharacteristic(rateCharacteristic);

  BLE.addService(demoService);

  rateCharacteristic.writeValue(refreshHz);

  BLE.advertise();

  Serial.println();
  Serial.print("Device name: ");
  Serial.println(deviceName);

  Serial.print("BLE address: ");
  Serial.println(BLE.address());

  Serial.print("Default refresh rate: ");
  Serial.print(refreshHz);
  Serial.println(" Hz");

  Serial.println();
  Serial.println("Czekam na polaczenie...");
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  BLEDevice central = BLE.central();

  if (!central) {
    return;
  }

  Serial.println();
  Serial.println("=== CONNECTED ===");
  Serial.print("Central: ");
  Serial.println(central.address());

  lastSendUs = micros();

  while (central.connected()) {

    BLE.poll();

    // -----------------------------------------
    // Zmiana refresh rate przez komputer
    // -----------------------------------------

    if (rateCharacteristic.written()) {

      uint8_t requestedRate =
        rateCharacteristic.value();

      if (requestedRate >= 1 &&
          requestedRate <= 100) {

        refreshHz = requestedRate;

        rateCharacteristic.writeValue(refreshHz);

        Serial.print("Nowy refresh rate: ");
        Serial.print(refreshHz);
        Serial.println(" Hz");
      }
    }

    // -----------------------------------------
    // Wysyłanie danych
    // -----------------------------------------

    uint32_t intervalUs =
      1000000UL / refreshHz;

    uint32_t nowUs = micros();

    if ((uint32_t)(nowUs - lastSendUs) >= intervalUs) {

      lastSendUs = nowUs;

      sendSensorPacket();
    }

    delay(1);
  }

  Serial.println("=== DISCONNECTED ===");
  Serial.println("Czekam na kolejne polaczenie...");
}
