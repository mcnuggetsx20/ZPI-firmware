#include <Wire.h>
#include "SparkFun_BMI270_Arduino_Library.h"
#include <ArduinoBLE.h>
#include "utility/ATT.h"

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

#define BLE_INVALID_HANDLE 0xffff
#define BLE_DEFAULT_MTU 23

const uint8_t BMI270_ADDR = 0x68;
#define ACC_RANGE_ADDR 0x41
#define GYRO_RANGE_ADDR 0x43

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

#define MAX_READS_PER_FRAME 247 / sizeof(struct data_packet)
#define BLE_SEND_INTERVAL_US 15000
struct __attribute__((packed)) data_packet
{
    u32 timestampUs;
    u8 readsPerFrame;
    ranges_t sensorRanges;
    struct imu_data[MAX_READS_PER_FRAME] imuData;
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
    u32 imuDataCursor;
    u32 lastMeasureTimeUs;
    u32 lastSendTimeUs;

    u16 connectionHandle;
    u16 negotiatedMtu;
    u16 maxNotificationBytes;

    BLEDevice bleCentral;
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

static i32
CharToHexDigit(char c)
{
    i32 result = -1;
    if(c >= '0' && c <= '9')
    {
        result = c - '0';
    }
    else if((c >= 'a' && c <= 'f') || 
            (c >= 'A' && c <= 'F'))
    {
        result = c - 'a' + 10;
    }
    return result;
}

static u16
GetConnectionHandle(BLEDevice &central)
{
    String mac = central.address();

    if(mac.length() != 17)
    {
        return BLE_INVALID_HANDLE;
    }

    u8 rawAddress[6];

    for(u32 i = 0; i < 6; ++i)
    {
        u32 offset = i * 3;

        if(i != 5 && mac[offset + 2] != ':')
        {
            return BLE_INVALID_HANDLE;
        }

        i32 hi = HexDigit(mac[offset]);
        i32 lo = HexDigit(mac[offset + 1]);

        if(hi < 0 || lo < 0)
        {
            return BLE_INVALID_HANDLE;
        }

        rawAddress[5 - i] = (u8)((hi << 4) | lo);
    }

    /*
     * Typ adresu BLE:
     * 0 - Public
     * 1 - Random
     * 2/3 - Identity
     *
     * Sprawdzamy wszystkie warianty.
     */
    for(u8 addressType = 0; addressType < 4; ++addressType)
    {
        u16 handle = ATT.connectionHandle(
            addressType,
            rawAddress);

        if(handle != BLE_INVALID_HANDLE)
        {
            return handle;
        }
    }

    return BLE_INVALID_HANDLE;
}

static void
plex_ResetConnectionMtu()
{
    plex.connectionHandle = BLE_INVALID_HANDLE;
    plex.negotiatedMtu = BLE_DEFAULT_MTU;
    plex.maxNotificationBytes = BLE_DEFAULT_MTU - 3;
}

static void
plex_UpdateConnectionMtu()
{
    if(plex.connectionHandle == BLE_INVALID_HANDLE)
    {
        plex.connectionHandle = GetConnectionHandle(plex.bleCentral);
        if(plex.connectionHandle == BLE_INVALID_HANDLE)
        {
            return;
        }
    }

    u16 currentMtu = ATT.mtu(plex.connectionHandle);
    if(currentMtu < BLE_DEFAULT_MTU)
    {
        currentMtu = BLE_DEFAULT_MTU;
    }

    if(currentMtu != negotiatedMtu)
    {
        plex.negotiatedMtu = currentMtu;
        plex.maxNotificationBytes = BLE_DEFAULT_MTU - 3;
    }
}

void setup()
{
    Serial.begin(115200);
    Wire.begin(); 
    Wire.setClock(400000);

    plex_ResetConnectionMtu();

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
    BLE.poll();
    plex.bleCentral = BLE.central();
    if(plex.bleCentral.connected())
    {
        plex_UpdateConnectionMtu();

        if(rateCharacteristic.written())
        {
            u8 newReadsPerFrame = 0;
            rateCharacteristic.readValue(&newReadsPerFrame, sizeof(newReadsPerFrame));
            if(newReadsPerFrame > 0)
            {
                plex.packet.readsPerFrame = newReadsPerFrame;
            }
        }

        u32 intervalUs = BLE_SEND_INTERVAL_US / plex.packet.readsPerFrame;
        u32 timeNowUs = micros();
        u32 elapsedSinceLastMeasure = (timeNowUs - plex.lastMeasureTimeUs);

        if(elapsedSinceLastMeasure >= intervalUs)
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
            u8 *imuPointer = (u8 *)&plex.packet.imuData + plex.imuDataCursor;
            plex.imuDataCursor++;
            while (Wire.available() && bytesWritten < bytesToWrite)
            {
                imuPointer[bytesWritten++] = Wire.read();
            }

            plex.packet.timestampUs = micros();

#if 0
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
        u32 elapsedSinceLastSend = timeNowUs - plex.lastSendTimeUs;
        if(elapsedSinceLastSend >= BLE_SEND_INTERVAL_US)
        {
            plex.lastSendTimeUs = timeNowUs;
            dataCharacteristic.writeValue((u8 *)&plex.packet, sizeof(plex.packet));
        }
    }
    else
    {
        if(plex.connectionHandle != BLE_INVALID_HANDLE)
        {
            plex_ResetConnectionMtu();
        }
    }
}
