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

#define ArrayCount(arr) (sizeof((arr)) / sizeof((arr)[0]))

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

#define bk_Max(a, b) ((a) > (b) ? (a) : (b))
#define bk_Min(a, b) ((a) < (b) ? (a) : (b))

struct __attribute__((packed)) imu_data
{
    i16 gyroX;
    i16 gyroY;
    i16 gyroZ;
    i16 accelX;
    i16 accelY;
    i16 accelZ;
};

#define _HEADER_CONT\
    u32 timestampUs;\
    u8 readsPerFrame;\
    ranges_t sensorRanges;\

struct __attribute__((packed)) data_header
{
    _HEADER_CONT
};

#define BLE_SEND_INTERVAL_US 15000
struct __attribute__((packed)) data_packet
{
    union
    {
        struct __attribute__((packed))
        {
            _HEADER_CONT
        };
        struct data_header header;
    };
    struct imu_data imuData[32];
};

static_assert(
        sizeof(struct data_packet) ==  4 + 1 + 1 + 32 * sizeof(struct imu_data),
        "Nieprawidlowy rozmiar struct data_packet");

static_assert(
        sizeof(struct imu_data) == 12,
        "Nieprawidlowy rozmiar struct imu_data");

struct plex
{
    struct data_packet packet;
    u32 lastSendTimeUs;

    u8 userReadsPerFrame;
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
    sizeof(plex.packet.readsPerFrame));

#define SecondsToMicro(s) ((s) * 1000000)

i32 CharToHexDigit(char c)
{
    i32 result = -1;
    if(c >= '0' && c <= '9')
    {
        result = c - '0';
    }
    else if(c >= 'a' && c <= 'f')
    {
        result = c - 'a' + 10;
    }
    else if(c >= 'A' && c <= 'F')
    {
        result = c - 'A' + 10;
    }

    return result;
}

u16 GetConnectionHandle(BLEDevice &central)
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

        i32 hi = CharToHexDigit(mac[offset]);
        i32 lo = CharToHexDigit(mac[offset + 1]);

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

b32 plex_SetODR(u8 readsPerFrame)
{
    if(readsPerFrame == 0)
    {
        return false;
    }

    u32 requiredHz =
        ((u32)readsPerFrame * 1000000UL +
         BLE_SEND_INTERVAL_US - 1) / BLE_SEND_INTERVAL_US;

    u8 accODR;
    u8 gyroODR;
    u16 selectedHz;

    if(requiredHz <= 25)
    {
        selectedHz = 25;
        accODR = BMI2_ACC_ODR_25HZ;
        gyroODR = BMI2_GYR_ODR_25HZ;
    }
    else if(requiredHz <= 50)
    {
        selectedHz = 50;
        accODR = BMI2_ACC_ODR_50HZ;
        gyroODR = BMI2_GYR_ODR_50HZ;
    }
    else if(requiredHz <= 100)
    {
        selectedHz = 100;
        accODR = BMI2_ACC_ODR_100HZ;
        gyroODR = BMI2_GYR_ODR_100HZ;
    }
    else if(requiredHz <= 200)
    {
        selectedHz = 200;
        accODR = BMI2_ACC_ODR_200HZ;
        gyroODR = BMI2_GYR_ODR_200HZ;
    }
    else if(requiredHz <= 400)
    {
        selectedHz = 400;
        accODR = BMI2_ACC_ODR_400HZ;
        gyroODR = BMI2_GYR_ODR_400HZ;
    }
    else if(requiredHz <= 800)
    {
        selectedHz = 800;
        accODR = BMI2_ACC_ODR_800HZ;
        gyroODR = BMI2_GYR_ODR_800HZ;
    }
    else if(requiredHz <= 1600)
    {
        selectedHz = 1600;
        accODR = BMI2_ACC_ODR_1600HZ;
        gyroODR = BMI2_GYR_ODR_1600HZ;
    }
    else
    {
        return false;
    }

    i8 accResult = imu.setAccelODR(accODR);
    i8 gyroResult = imu.setGyroODR(gyroODR);

    if(accResult != BMI2_OK || gyroResult != BMI2_OK)
    {
        Serial.println("BMI270: ODR configuration failed");
        return false;
    }

    Serial.print("BMI270 ODR: ");
    Serial.print(selectedHz);
    Serial.println(" Hz");

    return true;
}

void plex_ResetConnectionMtu()
{
    plex.connectionHandle = BLE_INVALID_HANDLE;
    plex.negotiatedMtu = 0;
    plex.maxNotificationBytes = 0;
}

b32 plex_UpdateConnectionMtu()
{
    if(plex.connectionHandle == BLE_INVALID_HANDLE)
    {
        plex.connectionHandle = GetConnectionHandle(plex.bleCentral);
        if(plex.connectionHandle == BLE_INVALID_HANDLE)
        {
            return false;
        }
    }

    u16 currentMtu = ATT.mtu(plex.connectionHandle);
    if(currentMtu < BLE_DEFAULT_MTU)
    {
        currentMtu = BLE_DEFAULT_MTU;
    }
    
    /*NOTE(bartek): ograniczamy mtu do bezpiecznych wartosci dyktowanych przez BMI270 */
    if(currentMtu > 247)
    {
        currentMtu = 247;
    }

    b32 result = false;
    if(currentMtu != plex.negotiatedMtu)
    {
        plex.negotiatedMtu = currentMtu;
        plex.maxNotificationBytes = currentMtu - 3;
        result = true;
    }
    return result;
}

void plex_ResetBuffer()
{
    plex.lastSendTimeUs = 0;

    Wire.beginTransmission(BMI270_ADDR);
    Wire.write(0x7E); // Adres rejestru komend BMI270 (CMD)
    Wire.write(0xB0); // Komenda FIFO_FLUSH
    Wire.endTransmission();
}

void plex_Setup()
{
}

#define BMI270_FIFO_DATA_ADDR 0x26

void setup()
{
    Serial.begin(115200);
    Wire.begin(); 
    Wire.setClock(400000);

#define SWITCH_PIN 1
#define BUTTON_PIN 2
    pinMode(SWITCH_PIN, INPUT_PULLUP);

    plex = (struct plex){0};
    plex_ResetConnectionMtu();

    b32 success = false;
    if(BLE.begin())
    {
        Serial.println("BLE: ok");

        BLE.setLocalName("GIMU");
        BLE.setAdvertisedService(bleService);
        bleService.addCharacteristic(dataCharacteristic);
        bleService.addCharacteristic(rateCharacteristic);
        BLE.addService(bleService);
        BLE.advertise();

        int result = imu.beginI2C(BMI270_ADDR);
        if(result == BMI2_OK)
        {
            Serial.println("BMI270: ok");
            plex.packet.readsPerFrame = 1;
            if(plex_SetODR(plex.userReadsPerFrame) == false)
            {
                Serial.println("nie mozna ustawic odr na 1");
                while(1);
            }

            /*WARNING(bartek): ten blok jest scisle ze soba samym zwiazany,
             * jakiekolwiek zmiany musza byc wprowadzane na caly ten blok */
            success = true;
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

            /*SECTION(bartek): ustawiamy kolejke fifo dla pomiarow */
            {
                // Wylaczamy advanced power save.
                // 0x02 = normal mode + FIFO self wake-up.
                Wire.beginTransmission(BMI270_ADDR);
                Wire.write(0x7C);
                Wire.write(0x02);

                if(Wire.endTransmission() == 0)
                {
                    delayMicroseconds(500);

                    BMI270_FIFOConfig config = {};

                    // Acc + Gyro, bez header mode.
                    config.flags =
                        BMI2_FIFO_ACC_EN |
                        BMI2_FIFO_GYR_EN;

                    // Bez dodatkowego downsamplingu.
                    config.accelDownSample = BMI2_FIFO_DOWN_SAMPLE_1;
                    config.gyroDownSample = BMI2_FIFO_DOWN_SAMPLE_1;

                    // Filtrowane dane, zgodne z wybranym ODR.
                    config.accelFilter = true;
                    config.gyroFilter = true;

                    config.selfWakeUp = false;

                    // Nie uzywamy przerwania watermark.
                    config.watermark = 1;

                    if(imu.setFIFOConfig(config) != BMI2_OK)
                    {
                        success = false;
                        Serial.println("FIFOConfig: blad");
                    }

                    // plex_ResetBuffer();
                }
                else
                {
                    success = false;
                    Serial.println("FIFO: blad");
                }
            }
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
        Serial.println("blad w setupie");
        while(1);
    }

    return;
}

void loop()
{
#define IsSwitchOff() (digitalRead(SWITCH_PIN) == LOW)
    b32 deepSleep = IsSwitchOff();
    if(deepSleep)
    {
        Serial.println("idziemy w kime");
        Wire.beginTransmission(BMI270_ADDR);
#define PWR_CTRL_ADDR 0x7D
        Wire.write(PWR_CTRL_ADDR);
        Wire.write(0x00);
        Wire.endTransmission();

        if(plex.bleCentral.connected())
        {
            plex.bleCentral.disconnect();
            delay(100);
        }
        BLE.end();

        while(IsSwitchOff()) 
        {
            delay(1000);
        }

        /*NOTE(bartek): tutaj wybudzamy, bo while sie skonczyl.
         * funkcja NVIC_SystemReset() totalnie resetuje uklad,
         * co sprawia ze setup() wykona sie ponownie*/
        NVIC_SystemReset();
        return;
    }

    BLE.poll();
    plex.bleCentral = BLE.central();

    if(plex.bleCentral.connected())
    {
        Serial.println("dziala bt");
        b32 mtuChanged = plex_UpdateConnectionMtu();
        u32 maxReads = 0;
        if(plex.maxNotificationBytes >= sizeof(plex.packet.header))
        {
            maxReads = (plex.maxNotificationBytes - sizeof(plex.packet.header)) / sizeof(struct imu_data);
        }

        if(mtuChanged && plex.userReadsPerFrame > maxReads)
        {
            if(maxReads > 0 && plex_SetODR(maxReads))
            {
                plex.userReadsPerFrame = maxReads; 
                plex_ResetBuffer();
            }
        }

        if(rateCharacteristic.written())
        {
            u8 newReadsPerFrame = 0;
            rateCharacteristic.readValue(&newReadsPerFrame, sizeof(newReadsPerFrame));
            if(newReadsPerFrame > 0 && newReadsPerFrame <= maxReads && newReadsPerFrame <= ArrayCount(plex.packet.imuData))
            {
                if(plex_SetODR(newReadsPerFrame))
                {
                    plex.userReadsPerFrame = newReadsPerFrame;
                    plex_ResetBuffer();
                }
            }
        }

        if(!dataCharacteristic.subscribed())
        {
            plex.lastSendTimeUs = 0;
            return;
        }

        u32 timeNowUs = micros();
        if(plex.lastSendTimeUs == 0)
        {
            plex_ResetBuffer();
            plex.lastSendTimeUs = timeNowUs;
            return;
        }
        u32 elapsedSinceLastSend = timeNowUs - plex.lastSendTimeUs;
        if(elapsedSinceLastSend >= BLE_SEND_INTERVAL_US)
        {
            u16 fifoBytes = 0;
            u32 sampleSize = sizeof(struct imu_data);

            if(maxReads > 0 && imu.getFIFOLengthBytes(&fifoBytes) == BMI2_OK && fifoBytes >= sampleSize)
            {
                u32 maxPacketBytes = bk_Min(maxReads * sampleSize, (u32)sizeof(plex.packet.imuData));
                u32 clampedBytes = bk_Min((u32)fifoBytes, maxPacketBytes);
                u32 bytesToWrite = (clampedBytes / sampleSize) * sampleSize;

                if(bytesToWrite > 0)
                {
                    Wire.beginTransmission(BMI270_ADDR);
                    Wire.write(BMI270_FIFO_DATA_ADDR);

                    if(Wire.endTransmission(false) == 0)
                    {
                        plex.packet.timestampUs = micros();
                        u32 bytesRead = Wire.requestFrom(BMI270_ADDR, (size_t)bytesToWrite);

                        u8 *imuPointer = (u8 *)(plex.packet.imuData);
                        u32 bytesWritten = 0;

                        while(Wire.available() && bytesWritten < bytesRead && bytesWritten < bytesToWrite)
                        {
                            imuPointer[bytesWritten++] = Wire.read();
                        }

                        if(bytesWritten % sampleSize != 0)
                        {
                            Serial.println("FIFO: rozjazd ramki, reset kolejki");
                            plex_ResetBuffer();
                            plex.lastSendTimeUs = timeNowUs;
                        }
                        else
                        {
                            if(bytesWritten >= sampleSize)
                            {
                                u32 writtenSampleCount = bytesWritten / sampleSize;
                                plex.packet.readsPerFrame = (u8)writtenSampleCount;
                                u32 packetSize = sizeof(plex.packet.header) + bytesWritten;
                                assert(packetSize <= sizeof(plex.packet));
                                assert(packetSize <= plex.maxNotificationBytes);

                                i32 characteristicBytesWritten = dataCharacteristic.writeValue((u8 *)&plex.packet, packetSize);
                                if(characteristicBytesWritten != (i32)packetSize)
                                {
                                }
                            }
                            else
                            {
                                Serial.println("FIFO: niepelny odczyt");
                            }

                            if(timeNowUs - plex.lastSendTimeUs >= 2 * BLE_SEND_INTERVAL_US)
                            {
                                plex.lastSendTimeUs = timeNowUs;
                            }
                            else
                            {
                                plex.lastSendTimeUs += BLE_SEND_INTERVAL_US;
                            }
                        }
                    }
                }
            }
        }
    }
    else
    {
        Serial.println("nie dziala bt");
        plex.lastSendTimeUs = 0;
        if(plex.connectionHandle != BLE_INVALID_HANDLE)
        {
            plex_ResetConnectionMtu();
        }
    }
}
