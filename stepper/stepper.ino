#define DIR_PIN 8   
#define PUL_PIN 9   

void setup() {
    pinMode(DIR_PIN, OUTPUT);
    pinMode(PUL_PIN, OUTPUT);
    digitalWrite(DIR_PIN, HIGH); 
}

void loop() {
    // Move forward
    digitalWrite(DIR_PIN, HIGH); 
    for (int i = 0; i < 200; i++) { 
        digitalWrite(PUL_PIN, HIGH);
        delayMicroseconds(10);  
        digitalWrite(PUL_PIN, LOW);
        delayMicroseconds(10);
    }
//    delay(1000);
//
//    // Move backward
//    digitalWrite(DIR_PIN, LOW); 
//    for (int i = 0; i < 200; i++) {
//        digitalWrite(PUL_PIN, HIGH);
//        //delayMicroseconds(800);
//        digitalWrite(PUL_PIN, LOW);
//        //delayMicroseconds(800);
//    }
//    delay(1000);
}
