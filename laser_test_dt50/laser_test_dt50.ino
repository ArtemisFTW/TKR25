const int sensorPin = A1;//38-935
const float referenceVoltage = 5.0;  // After voltage divider
const float maxDistance = 20000.0;  // DT50 max range in mm
const int adcMax = 1023 ;  // 10-bit ADC for Arduino Uno

void setup() {
    Serial.begin(9600);
    Serial.println("DT50 Sensor Reading...");
    pinMode(sensorPin,INPUT);
}

void loop() {
    int sensorValue = analogRead(sensorPin); 
    Serial.print("Raw sens 1: ");
    Serial.print(sensorValue);
    Serial.print(" || mapped sens 1: ");
    sensorValue=map(sensorValue,60,906,0,1023);
    Serial.print(sensorValue);
    //sensorValue=float(sensorValue);

//calculate voltage
float volt_raw= map(sensorValue,0,1023,0.0033,);
//float volt_sensor=volt_raw*2;
float distance= map(volt_raw,0,)*maxDistance;
    
    Serial.print(" || volt_raw: ");
    Serial.print(volt_raw);
    //Serial.print(" || volt_sensor: ");
    //Serial.print(volt_sensor);
    Serial.print(" | Distance: ");
    Serial.print(distance);
    Serial.println(" mm");
    delay(500);
}

//at 200 4.1mv at 7953 4.66v
