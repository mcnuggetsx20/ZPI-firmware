/**
 * @file main.c
 * @brief Firmware mikrokontrolera do akwizycji danych z czujnika IMU BMI270 i transmisji przez BLE.
 *
 * @details
 * Moduł odpowiada za konfigurację czujnika BMI270 (akcelerometr + żyroskop) w trybie FIFO
 * po magistrali I2C, rozgłaszanie usługi BLE pod nazwą `"GIMU Device"`, dynamiczną negocjację
 * parametru MTU oraz okresowe przesyłanie paczek próbek IMU za pomocą notyfikacji GATT.
 * Obsługuje również zdalną zmianę liczby próbek w ramce (`readsPerFrame`) z automatycznym
 * doborem częstotliwości próbkowania (ODR) czujnika oraz sprzętowe usypianie układu
 * na podstawie stanu przełącznika (`SWITCH_PIN`).
 */

#include <Wire.h>
#include "SparkFun_BMI270_Arduino_Library.h"
#include <ArduinoBLE.h>
#include "utility/ATT.h"

/**
 * @defgroup types_and_macros Podstawowe typy i makra pomocnicze
 * @brief Aliasy typów całkowitych, zmiennoprzecinkowych, logicznych oraz makra ogólnego przeznaczenia.
 * @{
 */

typedef int8_t   i8;   /**< 8-bitowa liczba całkowita ze znakiem. */
typedef uint8_t  u8;   /**< 8-bitowa liczba całkowita bez znaku. */
typedef int16_t  i16;  /**< 16-bitowa liczba całkowita ze znakiem. */
typedef uint16_t u16;  /**< 16-bitowa liczba całkowita bez znaku. */
typedef int32_t  i32;  /**< 32-bitowa liczba całkowita ze znakiem. */
typedef uint32_t u32;  /**< 32-bitowa liczba całkowita bez znaku. */
typedef int64_t  i64;  /**< 64-bitowa liczba całkowita ze znakiem. */
typedef uint64_t u64;  /**< 64-bitowa liczba całkowita bez znaku. */
typedef float  f32;    /**< 32-bitowa liczba zmiennoprzecinkowa pojedynczej precyzji. */
typedef double f64;    /**< 64-bitowa liczba zmiennoprzecinkowa podwójnej precyzji. */

typedef u32  b32;      /**< 32-bitowy typ logiczny (0 = fałsz, wartość niezerowa = prawda). */

/** @brief Wartość logiczna prawdy dla typu ::b32. */
#define true 1
/** @brief Wartość logiczna fałszu dla typu ::b32. */
#define false 0

/**
 * @brief Oblicza liczbę elementów statycznie alokowanej tablicy.
 * @param arr Nazwa tablicy o znanym rozmiarze w czasie kompilacji.
 */
#define ArrayCount(arr) (sizeof((arr)) / sizeof((arr)[0]))

/** @} */

/** @brief Globalna instancja sterownika czujnika IMU BMI270. */
BMI270 imu;

/**
 * @defgroup ble_constants Stałe warstwy BLE/ATT
 * @brief Parametry pomocnicze obsługiwane na poziomie warstwy ATT.
 * @{
 */

/** @brief Wartość oznaczająca nieprawidłowy lub nieustalony uchwyt połączenia BLE ATT. */
#define BLE_INVALID_HANDLE 0xffff

/** @brief Domyślny rozmiar MTU protokołu BLE (23 bajty = 20 bajtów ładunku ATT). */
#define BLE_DEFAULT_MTU 23

/** @} */

/**
 * @defgroup bmi270_config Konfiguracja i rejestry czujnika BMI270
 * @brief Adres I2C, rejestry konfiguracji zakresów oraz wartości nastaw akcelerometru i żyroskopu.
 * @{
 */

/** @brief 7-bitowy adres magistrali I2C czujnika BMI270. */
const uint8_t BMI270_ADDR = 0x68;

/** @brief Adres rejestru konfiguracji zakresu pomiarowego akcelerometru (ACC_RANGE). */
#define ACC_RANGE_ADDR 0x41

/** @brief Adres rejestru konfiguracji zakresu pomiarowego żyroskopu (GYR_RANGE). */
#define GYRO_RANGE_ADDR 0x43

/** @brief Zakres pomiarowy akcelerometru: +/- 2g. */
#define ACC_RANGE_2G 0x00
/** @brief Zakres pomiarowy akcelerometru: +/- 4g. */
#define ACC_RANGE_4G 0x01
/** @brief Zakres pomiarowy akcelerometru: +/- 8g. */
#define ACC_RANGE_8G 0x02
/** @brief Zakres pomiarowy akcelerometru: +/- 16g. */
#define ACC_RANGE_16G 0x03

/** @brief Zakres pomiarowy żyroskopu: +/- 2000 deg/s. */
#define GYRO_RANGE_2000DPS 0x00
/** @brief Zakres pomiarowy żyroskopu: +/- 1000 deg/s. */
#define GYRO_RANGE_1000DPS 0x01
/** @brief Zakres pomiarowy żyroskopu: +/- 500 deg/s. */
#define GYRO_RANGE_500DPS 0x02
/** @brief Zakres pomiarowy żyroskopu: +/- 250 deg/s. */
#define GYRO_RANGE_250DPS 0x03
/** @brief Zakres pomiarowy żyroskopu: +/- 125 deg/s. */
#define GYRO_RANGE_125DPS 0x04

/**
 * @brief Spakowane pole zakresów pomiarowych czujników.
 * @details Górny półbajt (bity 7..4) przechowuje kod zakresu akcelerometru (`ACC_RANGE_*`),
 *          a dolny półbajt (bity 3..0) kod zakresu żyroskopu (`GYRO_RANGE_*`).
 */
typedef u8 ranges_t;

/** @} */

/**
 * @defgroup ble_protocol Protokół transmisji i struktury danych
 * @brief Układ binarny ramek przesyłanych przez notyfikacje BLE oraz stan globalny aplikacji.
 * @{
 */

/**
 * @brief Pojedyncza próbka pomiarowa odczytana z bufora FIFO czujnika BMI270.
 * @details Struktura spakowana (12 bajtów, kolejność bajtów little-endian).
 *          Kolejność pól odpowiada sprzętowej kolejności zapisu w FIFO BMI270
 *          przy włączonych flagach `BMI2_FIFO_ACC_EN | BMI2_FIFO_GYR_EN`.
 */
struct __attribute__((packed)) imu_data
{
    i16 gyroX;   /**< Surowy odczyt żyroskopu w osi X. */
    i16 gyroY;   /**< Surowy odczyt żyroskopu w osi Y. */
    i16 gyroZ;   /**< Surowy odczyt żyroskopu w osi Z. */
    i16 accelX;  /**< Surowy odczyt akcelerometru w osi X. */
    i16 accelY;  /**< Surowy odczyt akcelerometru w osi Y. */
    i16 accelZ;  /**< Surowy odczyt akcelerometru w osi Z. */
};

/**
 * @brief Wspólna definicja pól nagłówka pakietu danych IMU (6 bajtów).
 * @details Rozwijana w ::data_header oraz w anonimowej unii wewnątrz ::data_packet.
 */
#define _HEADER_CONT\
    u32 timestampUs;\
    u8 readsPerFrame;\
    ranges_t sensorRanges;\

/**
 * @brief Nagłówek ramki telemetrycznej wysyłanej przez BLE (6 bajtów).
 */
struct __attribute__((packed)) data_header
{
    _HEADER_CONT
};

/** @brief Docelowy okres wysyłania notyfikacji BLE w mikrosekundach (15 ms, ok. 66,67 Hz). */
#define BLE_SEND_INTERVAL_US 15000

/**
 * @brief Kompletny bufor pakietu danych IMU przesyłanego w pojedynczej notyfikacji BLE.
 * @details Rozmiar całkowity wynosi 390 bajtów (6 B nagłówka + 32 * 12 B próbek).
 *          Rzeczywisty rozmiar pojedynczej transmisji to `6 + readsPerFrame * 12` bajtów
 *          i jest ograniczony wynegocjowanym MTU połączenia.
 */
struct __attribute__((packed)) data_packet
{
    union
    {
        struct __attribute__((packed))
        {
            /** @brief Znacznik czasu odczytu FIFO w mikrosekundach (`micros()`). */
            /** @brief Liczba próbek ::imu_data zawartych w bieżącej ramce. */
            /** @brief Zakodowane zakresy pomiarowe akcelerometru i żyroskopu (::ranges_t). */
            _HEADER_CONT
        };
        struct data_header header; /**< Dostęp do nagłówka pakietu jako wyodrębnionej struktury. */
    };
    struct imu_data imuData[32];   /**< Bufor próbek IMU mieszczący maksymalnie 32 odczyty. */
};

static_assert(
        sizeof(struct data_packet) ==  4 + 1 + 1 + 32 * sizeof(struct imu_data),
        "Nieprawidlowy rozmiar struct data_packet");

static_assert(
        sizeof(struct imu_data) == 12,
        "Nieprawidlowy rozmiar struct imu_data");

/**
 * @brief Główna struktura stanu firmware'u agregująca pakiet danych oraz parametry sesji BLE.
 */
struct plex
{
    struct data_packet packet;  /**< Bufor przygotowywanego pakietu danych IMU. */
    u32 lastSendTimeUs;         /**< Znacznik czasu (`micros()`) ostatniego wysłania ramki BLE; 0 oznacza brak synchronizacji. */

    u16 connectionHandle;       /**< Uchwyt bieżącego połączenia BLE w warstwie ATT lub ::BLE_INVALID_HANDLE. */
    u16 negotiatedMtu;          /**< Aktualnie wynegocjowany rozmiar MTU (ograniczony do zakresu 23..247). */
    u16 maxNotificationBytes;   /**< Maksymalny rozmiar ładunku notyfikacji ATT (`negotiatedMtu - 3`). */

    BLEDevice bleCentral;       /**< Obiekt reprezentujący aktualnie połączone urządzenie centralne BLE. */
};

/** @brief Globalna instancja stanu systemu. */
struct plex plex = {0};

/** @} */

/**
 * @defgroup ble_gatt Definicje usługi i charakterystyk BLE GATT
 * @brief Identyfikatory UUID oraz obiekty usługi i charakterystyk biblioteki ArduinoBLE.
 * @{
 */

/** @brief UUID głównej usługi BLE urządzenia GIMU. */
const char* SERVICE_UUID =
  "7A200000-2A1B-4C3D-8E5F-123456789ABC";

/** @brief UUID charakterystyki notyfikacyjnej przesyłającej pakiety ::data_packet. */
const char* DATA_UUID =
  "7A200001-2A1B-4C3D-8E5F-123456789ABC";

/** @brief UUID charakterystyki zapisu służącej do zmiany parametru `readsPerFrame` (1 bajt). */
const char* RATE_UUID =
  "7A200002-2A1B-4C3D-8E5F-123456789ABC";

/** @brief Usługa GATT rozgłaszana przez urządzenie. */
BLEService bleService(SERVICE_UUID);

/** @brief Charakterystyka GATT (BLENotify) do strumieniowania pakietów danych IMU. */
BLECharacteristic dataCharacteristic(
    DATA_UUID,
    BLENotify,
    sizeof(struct data_packet));

/** @brief Charakterystyka GATT (BLEWrite) do ustawiania liczby próbek na ramkę (`readsPerFrame`). */
BLECharacteristic rateCharacteristic(
    RATE_UUID,
    BLEWrite,
    sizeof(plex.packet.readsPerFrame));

/**
 * @brief Przelicza czas w sekundach na mikrosekundy.
 * @param s Liczba sekund.
 */
#define SecondsToMicro(s) ((s) * 1000000)

/** @} */

/**
 * @defgroup plex_functions Funkcje sterujące i narzędziowe
 * @brief Funkcje obsługujące parsowanie adresów BLE, negocjację MTU, konfigurację ODR i czyszczenie FIFO.
 * @{
 */

/**
 * @brief Konwertuje pojedynczy znak szesnastkowy ASCII na odpowiadającą mu wartość liczbową.
 *
 * @param c Znak z przedziału `'0'..'9'`, `'a'..'f'` lub `'A'..'F'`.
 * @return Wartość z przedziału `0..15` w przypadku poprawnego znaku, albo `-1` dla znaku niepoprawnego.
 */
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

/**
 * @brief Odszukuje uchwyt połączenia ATT dla podanego urządzenia centralnego BLE.
 *
 * @details Parsuje tekstowy adres MAC w formacie `"XX:XX:XX:XX:XX:XX"` do 6-bajtowej tablicy
 *          w kolejności odwróconej (little-endian wymaganej przez stos ATT), a następnie
 *          odpytuje `ATT.connectionHandle()` dla wszystkich 4 typów adresów BLE (0..3).
 *
 * @param central Referencja do obiektu połączonego urządzenia centralnego `BLEDevice`.
 * @return Uchwyt połączenia ATT w przypadku powodzenia, lub ::BLE_INVALID_HANDLE przy błędzie
 *         parsowania adresu albo braku aktywnego uchwytu.
 */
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

/**
 * @brief Dobiera i ustawia częstotliwość próbkowania (ODR) akcelerometru oraz żyroskopu BMI270.
 *
 * @details Wyznacza minimalną wymaganą częstotliwość na podstawie wzoru
 *          `ceil(readsPerFrame * 1_000_000 / BLE_SEND_INTERVAL_US)` i zaokrągla ją w górę
 *          do najbliższego obsługiwanego progu BMI270 (25, 50, 100, 200, 400, 800 lub 1600 Hz).
 *
 * @param readsPerFrame Docelowa liczba próbek zbieranych w jednym okresie ::BLE_SEND_INTERVAL_US.
 * @return ::true jeśli konfiguracja ODR dla obu czujników zakończyła się powodzeniem,
 *         ::false gdy `readsPerFrame == 0`, wymagana częstotliwość przekracza 1600 Hz
 *         lub zapis konfiguracji do BMI270 zwrócił błąd.
 */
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

/**
 * @brief Resetuje zapisany uchwyt połączenia oraz parametry MTU w globalnej strukturze ::plex.
 * @post `plex.connectionHandle == BLE_INVALID_HANDLE`, `plex.negotiatedMtu == 0`,
 *       `plex.maxNotificationBytes == 0`.
 */
void plex_ResetConnectionMtu()
{
    plex.connectionHandle = BLE_INVALID_HANDLE;
    plex.negotiatedMtu = 0;
    plex.maxNotificationBytes = 0;
}

/**
 * @brief Aktualizuje wynegocjowany rozmiar MTU oraz maksymalny rozmiar ładunku notyfikacji BLE.
 *
 * @details Jeśli uchwyt połączenia nie został jeszcze pobrany, wywołuje ::GetConnectionHandle().
 *          Odczytana wartość `ATT.mtu()` jest przycinana do przedziału `[BLE_DEFAULT_MTU, 247]`.
 *          W przypadku zmiany MTU aktualizuje `plex.negotiatedMtu` oraz
 *          `plex.maxNotificationBytes = currentMtu - 3`.
 *
 * @return ::true jeśli wartość MTU uległa zmianie względem poprzednio zapisanej,
 *         ::false w przeciwnym razie lub gdy nie udało się uzyskać uchwytu połączenia.
 */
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

/**
 * @brief Zeruje znacznik czasu ostatniej transmisji oraz opróżnia sprzętowy bufor FIFO czujnika BMI270.
 * @details Wysyła po magistrali I2C komendę `FIFO_FLUSH` (`0xB0`) do rejestru komend `CMD` (`0x7E`).
 */
void plex_ResetBuffer()
{
    plex.lastSendTimeUs = 0;

    Wire.beginTransmission(BMI270_ADDR);
    Wire.write(0x7E); // Adres rejestru komend BMI270 (CMD)
    Wire.write(0xB0); // Komenda FIFO_FLUSH
    Wire.endTransmission();
}

/**
 * @brief Funkcja pomocnicza zarezerwowana na dodatkową inicjalizację struktury ::plex.
 * @note Obecnie pusta (placeholder).
 */
void plex_Setup()
{
}

/** @} */

/**
 * @defgroup arduino_entry Punkt wejścia i główna pętla Arduino
 * @brief Standardowe funkcje cyklu życia programu na platformie Arduino.
 * @{
 */

/**
 * @brief Inicjalizuje interfejsy sprzętowe, stos BLE oraz czujnik BMI270.
 *
 * @details Kolejność uruchamiania:
 *          1. Uruchomienie portu szeregowego (`115200` baud) oraz magistrali I2C (`400 kHz`).
 *          2. Konfiguracja pinu przełącznika zasilania (`SWITCH_PIN = 1`, `INPUT_PULLUP`) i definicja `BUTTON_PIN = 2`.
 *          3. Wyzerowanie globalnego stanu ::plex oraz parametrów MTU.
 *          4. Inicjalizacja BLE, ustawienie nazwy lokalnej `"GIMU Device"`, rejestracja usługi
 *             i charakterystyk GATT oraz rozpoczęcie rozgłaszania.
 *          5. Inicjalizacja BMI270 po I2C, ustawienie początkowego `readsPerFrame = 1` i ODR,
 *             zapis zakresów pomiarowych (+/- 4g, +/- 1000 deg/s) oraz zakodowanie ich w `sensorRanges`.
 *          6. Wyłączenie trybu advanced power save (`0x7C <- 0x02`) i konfiguracja bufora FIFO
 *             (akcelerometr + żyroskop, bez nagłówków, bez dodatkowego downsamplingu, dane filtrowane),
 *             zakończona wywołaniem ::plex_ResetBuffer().
 *
 * @warning W przypadku błędu inicjalizacji BLE, BMI270, ODR lub FIFO funkcja zatrzymuje
 *          wykonywanie programu w nieskończonej pętli `while(1)`.
 */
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

        BLE.setLocalName("GIMU Device");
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
            if(plex_SetODR(plex.packet.readsPerFrame) == false)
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

                    plex_ResetBuffer();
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

/**
 * @brief Główna pętla obsługująca usypianie układu, zarządzanie sesją BLE i wysyłanie próbek IMU.
 *
 * @details Realizowane zadania w każdej iteracji:
 *          1. **Obsługa uśpienia (`IsSwitchOff()`):** gdy `SWITCH_PIN` jest w stanie `LOW`,
 *             wyłącza sensory BMI270 (`PWR_CTRL_ADDR = 0x7D <- 0x00`), zatrzymuje BLE (`BLE.end()`),
 *             czeka na zmianę stanu przełącznika, a następnie wykonuje pełny reset mikrokontrolera
 *             poprzez `NVIC_SystemReset()`.
 *          2. **Obsługa połączenia BLE:** wywołuje `BLE.poll()`, aktualizuje MTU (::plex_UpdateConnectionMtu())
 *             oraz wylicza maksymalną liczbę próbek w ramce (`maxReads`). Jeśli po zmianie MTU bieżąca
 *             wartość `readsPerFrame` przekracza `maxReads`, automatycznie ją zmniejsza i przelicza ODR.
 *          3. **Zmiana `readsPerFrame`:** po zapisie do ::rateCharacteristic waliduje nową wartość
 *             względem `maxReads` oraz rozmiaru tablicy `imuData`, aktualizuje ODR i czyści FIFO.
 *          4. **Akwizycja i wysyłka danych:** gdy klient subskrybuje ::dataCharacteristic i minął
 *             interwał ::BLE_SEND_INTERVAL_US, sprawdza liczbę bajtów w FIFO BMI270, wykonuje odczyt
 *             blokowy z rejestru `BMI270_FIFO_DATA_ADDR` (`0x26`), zapisuje znacznik `micros()`,
 *             wysyła notyfikację BLE, opróżnia FIFO i przesuwa `lastSendTimeUs`.
 *          5. **Obsługa rozłączenia:** przy braku połączenia zeruje `lastSendTimeUs` i resetuje stan MTU.
 */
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

        if(mtuChanged && plex.packet.readsPerFrame > maxReads)
        {
            if(maxReads > 0 && plex_SetODR(maxReads))
            {
                plex.packet.readsPerFrame = maxReads; 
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
                    plex.packet.readsPerFrame = newReadsPerFrame;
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
            u32 bytesToRead = sizeof(struct imu_data) * plex.packet.readsPerFrame;
            u16 fifoBytes = 0;

            if(imu.getFIFOLengthBytes(&fifoBytes) != BMI2_OK || fifoBytes < bytesToRead)
            {
                return;
            }

            Wire.beginTransmission(BMI270_ADDR);

#define BMI270_FIFO_DATA_ADDR 0x26
            Wire.write(BMI270_FIFO_DATA_ADDR);

            if(Wire.endTransmission(false) == 0)
            {
                plex.packet.timestampUs = micros();
                u32 bytesRead = Wire.requestFrom(BMI270_ADDR, (size_t)bytesToRead);

                if(bytesRead == bytesToRead)
                {
                    u32 bytesToWrite = bytesToRead;
                    u32 bytesWritten = 0;
                    /*NOTE(bartek): zapisujemy pod kursor*/
                    u8 *imuPointer = (u8 *)(plex.packet.imuData);

                    while(Wire.available() && bytesWritten < bytesToWrite)
                    {
                        imuPointer[bytesWritten++] = Wire.read();
                    }
                    
                    if(bytesWritten == bytesToWrite)
                    {
                        u32 packetSize = sizeof(plex.packet.header) + bytesWritten;
                        assert(packetSize <= sizeof(plex.packet));
                        assert(packetSize <= plex.maxNotificationBytes);

                        i32 characteristicBytesWritten = dataCharacteristic.writeValue((u8 *)&plex.packet, packetSize);
                        if(characteristicBytesWritten != (i32)packetSize)
                        {
                            /*TODO(bartek): jakis blad tutaj */
                        }
                    }
                    else
                    {
                        Serial.println("FIFO: niepelny odczyt");
                    }
                }
                else
                {
                    Serial.println("FIFO: niepelny odczyt z magistrali I2C");
                }

                plex_ResetBuffer();
                plex.lastSendTimeUs += BLE_SEND_INTERVAL_US;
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

/** @} */
