#include <Wire.h>

const uint8_t BMI270_ADDR = 0x68; // Domyślny adres I2C czujnika (SDA=D4, SCL=D5 dla XIAO)[cite: 128, 156]
const uint8_t DATA_START_REG = 0x0C; // Adres rejestru DATA_8, początek pomiarów[cite: 78]

void setup() {
  Serial.begin(115200);
  Wire.begin(); 

  // KRYTYCZNA UWAGA: BMI270 w przeciwieństwie do starszych czujników
  // wymaga wysłania pliku konfiguracyjnego (ok. 8 KB) do rejestru 0x5E po każdym restarcie[cite: 18].
  // Dodatkowo należy włączyć odpowiednie tryby zasilania w rejestrach 0x7C i 0x7D[cite: 20].
  // Bez wgrania tej konfiguracji, poniższy odczyt zawsze zwróci zera.
  // W docelowym, autorskim kodzie musisz zaimplementować pętlę przesyłającą ten plik.
  //
  int result = imu.beginI2C(BMI270_ADDR);
  if(result != BMI2_OK)
  {

  }
}

void loop() {
  uint8_t buffer[12];
  
  // 1. Inicjalizacja transmisji z konkretnym urządzeniem na magistrali
  Wire.beginTransmission(BMI270_ADDR);
  
  // 2. Wskazanie rejestru, od którego chcemy zacząć czytać
  Wire.write(DATA_START_REG); 
  
  // 3. Zakończenie nadawania adresu, ale utrzymanie kontroli nad linią (false)[cite: 130]
  Wire.endTransmission(false);
  
  // 4. Żądanie zwrotu 12 bajtów z układu (6 osi * 2 bajty na każdą)
  Wire.requestFrom(BMI270_ADDR, (uint8_t)12);
  
  // 5. Pobranie danych strumieniem do lokalnej tablicy
  int i = 0;
  while (Wire.available() && i < 12) {
    buffer[i++] = Wire.read();
  }
  
  // 6. Składanie 8-bitowych części w pełne liczby 16-bitowe
  if (i == 12) {
    // Kolejność w rejestrach to zawsze LSB, a zaraz po nim MSB[cite: 28, 29]
    int16_t acc_x = (buffer[1] << 8) | buffer[0]; // DATA_9 (MSB) i DATA_8 (LSB)[cite: 78]
    int16_t acc_y = (buffer[3] << 8) | buffer[2]; // DATA_11 i DATA_10[cite: 78]
    int16_t acc_z = (buffer[5] << 8) | buffer[4]; // DATA_13 i DATA_12[cite: 79]
    
    int16_t gyr_x = (buffer[7] << 8) | buffer[6]; // DATA_15 i DATA_14[cite: 79]
    int16_t gyr_y = (buffer[9] << 8) | buffer[8]; // DATA_17 i DATA_16[cite: 80]
    int16_t gyr_z = (buffer[11] << 8) | buffer[10]; // DATA_19 i DATA_18[cite: 80]
    
    Serial.print("ACC X: "); Serial.print(acc_x);
    Serial.print(" GYR X: "); Serial.println(gyr_x);
  }
  
  delay(100);
}
