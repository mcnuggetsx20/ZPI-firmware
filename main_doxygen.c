/**
 * @file main.c
 * @brief Firmware kontrolera BMI270 przesyłającego surowe pomiary IMU przez BLE.
 *
 * @details
 * Firmware inicjalizuje czujnik BMI270 przez I2C, udostępnia usługę BLE
 * i wysyła powiadomienia z sześcioma osiami IMU. Klient BLE może zmieniać
 * docelową częstotliwość pomiarów, zapisując jeden bajt do charakterystyki RATE.
 *
 * @par Protokół BLE
 * - Nazwa urządzenia: `czujnik`.
 * - Usługa: `7A200000-2A1B-4C3D-8E5F-123456789ABC`.
 * - DATA (Notify): `7A200001-2A1B-4C3D-8E5F-123456789ABC`.
 * - RATE (Write): `7A200002-2A1B-4C3D-8E5F-123456789ABC`.
 *
 * @par Format powiadomienia DATA (18 bajtów)
 * Pakiet jest wysyłany jako surowy obraz @ref data_packet, bez serializacji
 * do formatu tekstowego. W aktualnym środowisku liczby wielobajtowe są
 * reprezentowane w porządku little-endian; klient powinien go jawnie ustawić.
 *
 * | Bajty | Rozmiar | Pole | Reprezentacja |
 * |------:|--------:|------|---------------|
 * | 0–3   | 4 B | timestampUs  | `uint32_t`, little-endian |
 * | 4     | 1 B | refreshHz    | `uint8_t` |
 * | 5     | 1 B | sensorRanges | `uint8_t`: ACC w nibblu górnym, GYRO w dolnym |
 * | 6–7   | 2 B | accelX       | `int16_t`, little-endian |
 * | 8–9   | 2 B | accelY       | `int16_t`, little-endian |
 * | 10–11 | 2 B | accelZ       | `int16_t`, little-endian |
 * | 12–13 | 2 B | gyroX        | `int16_t`, little-endian |
 * | 14–15 | 2 B | gyroY        | `int16_t`, little-endian |
 * | 16–17 | 2 B | gyroZ        | `int16_t`, little-endian |
 *
 * @par Konfiguracja zakresów w tym wydaniu
 * W @ref setup() ustawiane są `ACC_RANGE_4G` (±4 g) i
 * `GYRO_RANGE_1000DPS` (±1000 °/s). Pole `sensorRanges` zawiera zakodowane
 * wartości rejestrów zakresów, a nie fizyczne wartości zakresów.
 * Dla tych dwóch ustawień ma ono wartość `0x11`.
 *
 * @warning Format ma **18 bajtów**. Poprzednia wersja firmware wysyłała
 * 17 bajtów bez `sensorRanges`. Odbiornik Android musi uwzględnić nowy bajt
 * przy sprawdzaniu długości i dekodowaniu pozycji wszystkich osi IMU.
 *
 * @note Pomiary akcelerometru i żyroskopu są surowymi wartościami LSB;
 * sam firmware nie przelicza ich na jednostki fizyczne.
 *
 * @note Mimo rozszerzenia `.c` program korzysta z C++ (klasy bibliotek
 * Arduino, `static_assert`) i powinien być kompilowany jako C++.
 */

#include <Wire.h>
#include "SparkFun_BMI270_Arduino_Library.h"
#include <ArduinoBLE.h>

/**
 * @name Typy o ustalonej szerokości
 * @brief Skróty wykorzystywane przez firmware do opisu danych i protokołu.
 * @{
 */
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
/** @} */

/** @brief Typ pomocniczy używany jako wartość logiczna (32 bity). */
typedef u32  b32;
/** @brief Definicja wartości prawdziwej używana w tym pliku. */
#define true 1
/** @brief Definicja wartości fałszywej używana w tym pliku. */
#define false 0

/** @brief Obiekt biblioteki SparkFun obsługujący czujnik BMI270. */
BMI270 imu;

/** @brief 7-bitowy adres czujnika BMI270 na magistrali I2C. */
const uint8_t BMI270_ADDR = 0x68;
/** @brief Adres rejestru konfiguracji zakresu akcelerometru BMI270. */
#define ACC_RANGE_ADDR 0x41
/** @brief Adres rejestru konfiguracji zakresu żyroskopu BMI270. */
#define GYRO_RANGE_ADDR 0x43

/** @brief Kod zakresu przyspieszenia ±2 g. */
#define ACC_RANGE_2G 0x00
/** @brief Kod zakresu przyspieszenia ±4 g (ustawienie początkowe). */
#define ACC_RANGE_4G 0x01
/** @brief Kod zakresu przyspieszenia ±8 g. */
#define ACC_RANGE_8G 0x02
/** @brief Kod zakresu przyspieszenia ±16 g. */
#define ACC_RANGE_16G 0x03

/** @brief Kod zakresu prędkości kątowej ±2000 °/s. */
#define GYRO_RANGE_2000DPS 0x00
/** @brief Kod zakresu prędkości kątowej ±1000 °/s (ustawienie początkowe). */
#define GYRO_RANGE_1000DPS 0x01
/** @brief Kod zakresu prędkości kątowej ±500 °/s. */
#define GYRO_RANGE_500DPS 0x02
/** @brief Kod zakresu prędkości kątowej ±250 °/s. */
#define GYRO_RANGE_250DPS 0x03
/** @brief Kod zakresu prędkości kątowej ±125 °/s. */
#define GYRO_RANGE_125DPS 0x04

/**
 * @brief Jednobajtowe kodowanie zakresów pracy akcelerometru i żyroskopu.
 *
 * @details
 * Bits 7–4: kod zakresu akcelerometru (`ACC_RANGE_*`).
 * Bits 3–0: kod zakresu żyroskopu (`GYRO_RANGE_*`).
 *
 * @code
 * sensorRanges = (accRange << 4) | gyroRange;
 * accRange  = (sensorRanges >> 4) & 0x0F;
 * gyroRange = sensorRanges & 0x0F;
 * @endcode
 *
 * Dla aktualnej konfiguracji (`ACC_RANGE_4G = 1`,
 * `GYRO_RANGE_1000DPS = 1`) zakodowana wartość wynosi `0x11`.
 */
typedef u8 ranges_t;

/**
 * @struct imu_data
 * @brief Surowe pomiary sześciu osi BMI270 (12 bajtów).
 *
 * @details
 * Najpierw trzy osie akcelerometru, następnie trzy osie żyroskopu.
 * Każdy pomiar jest 16-bitową liczbą całkowitą ze znakiem.
 * Wartości są kopiowane wprost z kolejnych rejestrów od adresu `0x0C`.
 * `packed` eliminuje bajty wyrównania struktury.
 *
 * @note Jednostką pól jest LSB czujnika, nie g ani °/s.
 */
struct __attribute__((packed)) imu_data
{
    i16 accelX; /**< Przyspieszenie w osi X, surowy odczyt [LSB]. */
    i16 accelY; /**< Przyspieszenie w osi Y, surowy odczyt [LSB]. */
    i16 accelZ; /**< Przyspieszenie w osi Z, surowy odczyt [LSB]. */
    i16 gyroX; /**< Prędkość kątowa wokół osi X, surowy odczyt [LSB]. */
    i16 gyroY; /**< Prędkość kątowa wokół osi Y, surowy odczyt [LSB]. */
    i16 gyroZ; /**< Prędkość kątowa wokół osi Z, surowy odczyt [LSB]. */
};

/**
 * @struct data_packet
 * @brief Pakiet powiadomienia BLE DATA o długości dokładnie 18 bajtów.
 *
 * @details
 * Struktura ma atrybut `packed`, aby jej reprezentacja w pamięci
 * odpowiadała formatowi przesyłanemu przez `writeValue()`.
 * Układ pól i offsety opisano również na stronie pliku @ref main.c.
 */
struct __attribute__((packed)) data_packet
{
    u32 timestampUs; /**< Znacznik `micros()` po odczycie z BMI270 [µs], zawijany co ~71,6 min. */
    u8 refreshHz; /**< Zadana częstotliwość cykli odczytu [Hz]; początkowo 10. */
    ranges_t sensorRanges; /**< Górne 4 bity: ACC; dolne 4 bity: GYRO; zob. @ref ranges_t. */
    struct imu_data imuData; /**< Sześć surowych odczytów IMU (12 bajtów). */
};

/** @brief Kontrola formatu: całe powiadomienie musi mieć 18 bajtów. */
static_assert(
        sizeof(struct data_packet) == 18,
        "Nieprawidlowy rozmiar struct data_packet");
/** @brief Kontrola formatu: blok sześciu osi musi mieć 12 bajtów. */
static_assert(
        sizeof(struct imu_data) == 12,
        "Nieprawidlowy rozmiar struct imu_data");

/**
 * @struct plex
 * @brief Bieżący stan procesu pomiarowego.
 *
 * @details Przechowuje najnowszy pakiet oraz czas ostatniego rozpoczęcia
 * odczytu. Czas służy do wyznaczenia następnego okresu próbkowania.
 */
struct plex
{
    struct data_packet packet; /**< Pakiet aktualizowany i wysyłany przez BLE. */
    u32 lastMeasureTimeUs; /**< `micros()` na początku ostatniego cyklu pomiarowego [µs]. */
};

/** @brief Globalny stan kontrolera, wyzerowany przed `setup()`. */
struct plex plex = {0};

/** @brief UUID nadrzędnej usługi GATT kontrolera IMU. */
const char* SERVICE_UUID =
  "7A200000-2A1B-4C3D-8E5F-123456789ABC";

/** @brief UUID charakterystyki GATT powiadamiającej o nowych pakietach @ref data_packet. */
const char* DATA_UUID =
  "7A200001-2A1B-4C3D-8E5F-123456789ABC";

/** @brief UUID charakterystyki GATT przyjmującej jedno-bajtową częstotliwość od klienta. */
const char* RATE_UUID =
  "7A200002-2A1B-4C3D-8E5F-123456789ABC";

/** @brief Usługa BLE reklamowana i udostępniana przez kontroler. */
BLEService bleService(SERVICE_UUID);
/**
 * @brief Charakterystyka typu Notify zawierająca aktualny @ref data_packet.
 *
 * @details Jej długość określona jest jako `sizeof(struct data_packet)`:
 * w tej wersji 18 bajtów. Powiadomienie jest wysyłane po każdym odczycie IMU.
 */
BLECharacteristic dataCharacteristic(
    DATA_UUID,
    BLENotify,
    sizeof(struct data_packet));

/**
 * @brief Charakterystyka typu Write pozwalająca ustawić częstotliwość pomiaru.
 *
 * @details
 * Klient BLE przesyła jeden bajt `u8`. W @ref loop() ignorowana jest
 * wartość 0; dla wartości 1–255 zmienia się @ref data_packet::refreshHz.
 * Zapis zmienia okres harmonogramu, lecz nie stanowi gwarancji
 * fizycznej częstotliwości odczytu ani dostarczenia pakietów.
 */
BLECharacteristic rateCharacteristic(
    RATE_UUID,
    BLEWrite,
    sizeof(plex.packet.refreshHz));

/**
 * @brief Przelicza liczbę sekund na mikrosekundy.
 * @param s Czas w sekundach.
 * @return Czas w mikrosekundach.
 * @note Makro zdefiniowano, ale bieżący kod go nie wywołuje.
 */
#define SecondsToMicro(s) ((s) * 1000000)

/**
 * @brief Inicjalizuje UART, I2C, BLE oraz czujnik BMI270.
 *
 * @details
 * 1. Uruchamia `Serial` z prędkością 115200 oraz I2C z zegarem 400 kHz.
 * 2. Inicjalizuje BLE, dodaje charakterystyki DATA (Notify) i RATE (Write),
 *    rejestruje usługę i rozpoczyna reklamowanie pod nazwą `czujnik`.
 * 3. Uruchamia BMI270 przez `imu.beginI2C(BMI270_ADDR)`.
 * 4. Przy poprawnej inicjalizacji ustawia `refreshHz = 10`.
 * 5. Zapisuje bezpośrednio w rejestrach BMI270 zakresy `±4 g` i `±1000 °/s`.
 * 6. Koduje oba zakresy do jednego bajtu `sensorRanges`, który jest wysyłany
 *    w każdym pakiecie DATA.
 *
 * @warning Trzy operacje w bloku oznaczonym `WARNING(bartek)`
 * (ustawienie ACC, ustawienie GYRO i wyliczenie `sensorRanges`)
 * muszą pozostać ze sobą zgodne. Zmiana tylko fragmentu bloku sprawi,
 * że raportowany zakres może nie odpowiadać konfiguracji sensora.
 *
 * @warning Kod nie weryfikuje wyników `Wire.endTransmission()` dla zapisów
 * zakresów. `sensorRanges` informuje o wartościach *zadanych*,
 * a nie o zakresie potwierdzonym odczytem z rejestrów BMI270.
 *
 * @warning Błąd inicjalizacji BLE lub BMI270 zatrzymuje firmware
 * w nieskończonej pętli (`while(1)`).
 */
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

/**
 * @brief Obsługuje połączenie BLE, harmonogram IMU i wysyłanie pomiarów.
 *
 * @details
 * Przy połączonym urządzeniu centralnym:
 * - obsługuje zdarzenia BLE (`BLE.poll()`);
 * - sprawdza, czy klient zapisał nowy `refreshHz` do RATE (ignoruje `0`);
 * - liczy czas między pomiarami jako `1000000 / refreshHz` mikrosekund;
 * - po upływie okresu odczytuje 12 bajtów od rejestru BMI270 `0x0C`;
 * - ustawia znacznik czasu `timestampUs` na `micros()` po odczycie I2C;
 * - wysyła @ref data_packet przez charakterystykę DATA (Notify).
 *
 * @par Zależność czasu od przepełnienia
 * Obliczanie `timeNowUs - lastMeasureTimeUs` na `u32` jest odporne
 * na zawijanie `micros()` dla zwykłych, krótkich okresów pomiarowych.
 * Sam licznik `timestampUs` zawija się mniej więcej co 71,6 minuty.
 *
 * @par Bloki testowe
 * - `#if 0` przy `if(true)` oznacza, że obecnie odczyt jest ograniczony
 *   do aktywnego połączenia (`ble.connected()`).
 * - `#if 0` przy `Serial.print(buf)` oznacza, że szczegółowe logowanie
 *   odczytów na UART jest obecnie wyłączone.
 *
 * @warning Aktualny kod nie odrzuca niepełnego odczytu I2C. Jeśli
 * `Wire.requestFrom()` zwróci mniej niż 12 bajtów, częściowe dane
 * mogą zostać wysłane razem z wartościami z poprzedniego pomiaru.
 *
 * @note `refreshHz` opisuje zadany okres odczytu, a nie faktyczną
 * częstotliwość powiadomień odebranych przez Androida.
 */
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
    }
}
