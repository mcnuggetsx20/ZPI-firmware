#define START_PIN 2
#define END_PIN 12

bool lastState[END_PIN + 1];

void setup() {
    Serial.begin(115200);
    Serial.println("Rozpoczynam skanowanie pinów...");
    
    for (int i = START_PIN; i <= END_PIN; i++) {
        pinMode(i, INPUT_PULLUP);
        lastState[i] = digitalRead(i);
    }
}

void loop() {
    for (int i = START_PIN; i <= END_PIN; i++) {
        bool currentState = digitalRead(i);
        
        if (currentState != lastState[i]) {
            Serial.print("Zmiana stanu na pinie: ");
            Serial.println(i);
            lastState[i] = currentState;
            
            // Prosty debouncing (eliminacja drgań styków)
            delay(50);
        }
    }
}
