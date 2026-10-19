#include <Wire.h>
#include "SparkFun_BMI270_Arduino_Library.h"
#include <ArduinoBLE.h>

typedef int8_t   i8;
typedef uint8_t  u8;
typedef int16_t  i16;
typedef uint16_t u16;
typedef int32_t  i32;
typedef uint32_t u32;
typedef int64_t  i64;
typedef uint64_t u64;
typedef float  f32;
typedef double f64;

typedef u32  b32;
#define true 1
#define false 0

BMI270 imu;

const uint8_t BMI270_ADDR = 0x68;

/*WARNING(bartek):
 * te structy sa w little endian. Zeby to poprawnie odczytac w kotlinie
 * trzeba bedzie tam przekonwertowac to na big endian */
struct __attribute__((packed)) imu_data
{
    i16 accelX;
    i16 accelY;
    i16 accelZ;
    i16 gyroX;
    i16 gyroY;
    i16 gyroZ;
};

struct __attribute__((packed)) data_packet
{
    u32 timestamp;
    u8 refreshHz;
    struct imu_data imuData;
};
/**/

static_assert(
        sizeof(struct data_packet) == 17,
        "Nieprawidlowy rozmiar struct data_packet");
static_assert(
        sizeof(struct imu_data) == 12,
        "Nieprawidlowy rozmiar struct imu_data");

struct plex
{
    struct data_packet packet;
    u32 lastMeasureTimeUs;
};

struct plex plex = {0};

const char* SERVICE_UUID =
  "7A200000-2A1B-4C3D-8E5F-123456789ABC";

const char* DATA_UUID =
  "7A200001-2A1B-4C3D-8E5F-123456789ABC";

const char* RATE_UUID =
  "7A200002-2A1B-4C3D-8E5F-123456789ABC";

BLEService sensorService = sensorService(SERVICE_UUID);

BLEService bleService(SERVICE_UUID);
BLECharacteristic dataCharacteristic(
    DATA_UUID,
    BLENotify,
    sizeof(struct data_packet));

BLECharacteristic rateCharacteristic(
    RATE_UUID,
    BLEWrite,
    sizeof(plex.packet.refreshHz));

void setup() {
    Serial.begin(115200);
    while(!Serial)
    {
        delay(10);
    }
    Wire.begin(); 

    if(!BLE.begin())
    {
        while(1);
    }
    BLE.setLocalName("czujnik");
    BLE.setAdvertisedService(sensorService);
    BLE.addService(sensorService);
    BLE.advertise();

    int result = imu.beginI2C(BMI270_ADDR);
    if(result != BMI2_OK)
    {
        Serial.println("Blad inicjalizacji bmi270");
        while(1);
    }
    Serial.println("inicjalizacja przeszla pomyslnie");

    plex.packet.refreshHz = 10;
}

void loop() {
    u32 intervalUs = 1000000 / plex.packet.refreshHz;
    u32 timeNowUs = micros();
    u32 elapsedUs = (timeNowUs - plex.lastMeasureTimeUs);

    BLEDevice ble = BLE.central();
#if 1
    if(ble.connected())
#else
    if(true)
#endif
    {
        // BLE.poll();
        if(elapsedUs >= intervalUs)
        {
            plex.lastMeasureTimeUs = micros();
            Wire.beginTransmission(BMI270_ADDR);
            /*NOTE(bartek): 
             * 0x0c to adres poczatku rejestru, w ktorym przechowywane sa
             * wyniki pomiarow */
#define DATA_START_ADDR 0x0c
            Wire.write(DATA_START_ADDR); 
            /**/

            Wire.endTransmission(false);

            /*NOTE(bartek): 12 bajtow, bo po 2 bajty na 6 osi */
            u32 bytesToWrite = sizeof(plex.packet.imuData);
            Wire.requestFrom(BMI270_ADDR, (u8)bytesToWrite);
            /**/

            u32 bytesWritten = 0;
            u8 *imuPointer = (u8 *)&plex.packet.imuData;
            while (Wire.available() && bytesWritten < bytesToWrite)
            {
                imuPointer[bytesWritten++] = Wire.read();
            }

            plex.packet.timestamp = (u32)millis();

            dataCharacteristic.writeValue((u8 *)&plex.packet, sizeof(plex.packet));
        }
#if 1
        char buf[128];
        snprintf(buf, sizeof(buf),
                "akcelerometr: %d,%d,%d\nżyroskop: %d,%d,%d\nlastMeasure: %u\n",
                plex.packet.imuData.accelX,
                plex.packet.imuData.accelY,
                plex.packet.imuData.accelZ,
                plex.packet.imuData.gyroX,
                plex.packet.imuData.gyroY,
                plex.packet.imuData.gyroZ,
                plex.lastMeasureTimeUs);

        Serial.print(buf);
#endif
    }
}
