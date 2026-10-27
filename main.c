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
#define ACC_RANGE_ADDR = 0x41;
#define GYRO_RANGE_ADDR = 0x43;

#define ACC_RANGE_2G 0x00
#define ACC_RANGE_4G 0x01
#define ACC_RANGE_8G 0x02
#define ACC_RANGE_16G 0x03

#define GYRO_RANGE_2000DPS 0x00
#define GYRO_RANGE_1000DPS 0x01
#define GYRO_RANGE_500DPS 0x02
#define GYRO_RANGE_250DPS 0x03
#define GYRO_RANGE_125DPS 0x04

typedef u8 ranges_t;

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
    u32 timestampUs;
    u8 refreshHz;
    ranges_t sensorRanges;
    struct imu_data imuData;
};

static_assert(
        sizeof(struct data_packet) == 18,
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

BLEService bleService(SERVICE_UUID);
BLECharacteristic dataCharacteristic(
    DATA_UUID,
    BLENotify,
    sizeof(struct data_packet));

BLECharacteristic rateCharacteristic(
    RATE_UUID,
    BLEWrite,
    sizeof(plex.packet.refreshHz));

#define SecondsToMicro(s) ((s) * 1000000)

void setup()
{
    Serial.begin(115200);
    Wire.begin(); 
    Wire.setClock(400000);

    b32 success = false;
    if(BLE.begin())
    {
        Serial.println("BLE: ok");

        BLE.setLocalName("czujnik");
        BLE.setAdvertisedService(bleService);
        bleService.addCharacteristic(dataCharacteristic);
        bleService.addCharacteristic(rateCharacteristic);
        BLE.addService(bleService);
        BLE.advertise();

        int result = imu.beginI2C(BMI270_ADDR);
        if(result == BMI2_OK)
        {
            Serial.println("BMI270: ok");
            plex.packet.refreshHz = 10;

            /*WARNING(bartek): ten blok jest scisle ze soba samym zwiazany,
             * jakiekolwiek zmiany musza byc wprowadzane na caly ten blok */
            {
                u8 chosenAccRange = ACC_RANGE_4G;
                Wire.beginTransmission(BMI270_ADDR);
                Wire.write(ACC_RANGE_ADDR);
                Wire.write(chosenAccRange);
                Wire.endTransmission();

                u8 chosenGyroRange = GYRO_RANGE_1000DPS;
                Wire.beginTransmission(BMI270_ADDR);
                Wire.write(GYRO_RANGE_ADDR);
                Wire.write(chosenGyroRange);
                Wire.endTransmission();

                plex.packet.sensorRanges = ((u8)chosenAccRange << 4) | ((u8)chosenGyroRange);
            }
            /**/

            success = true;
        }
        else
        {
            Serial.println("BMI270: blad");
        }
    }
    else
    {
        Serial.println("BLE: blad");
    }

    if(success == false)
    {
        while(1);
    }
    return;
}

void loop() {
    BLEDevice ble = BLE.central();
#if 0
    if(true)
    {
#else
    if(ble.connected())
    {
        BLE.poll();
        if(rateCharacteristic.written())
        {
            u8 newHz = 0;
            rateCharacteristic.readValue(&newHz, sizeof(newHz));
            if(newHz > 0)
            {
                plex.packet.refreshHz = newHz;
            }
        }
#endif

        u32 intervalUs = 1000000 / plex.packet.refreshHz;
        u32 timeNowUs = micros();
        u32 elapsedUs = (timeNowUs - plex.lastMeasureTimeUs);

        if(elapsedUs >= intervalUs)
        {
            plex.lastMeasureTimeUs = timeNowUs;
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

            plex.packet.timestampUs = micros();

            dataCharacteristic.writeValue((u8 *)&plex.packet, sizeof(plex.packet));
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
}
