#define max_distance 15500

//50.85mv-4.8v 20mm-15500mm

const int sensorPin = A1;//38-935
//const int sensorPin =A2;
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
    //float voltage = (sensorValue / float(adcMax)) * referenceVoltage;
    //float distance = map(sensorValue, 0, adcMax, 0, maxDistance);
    int sens=map(sensorValue,26,1000,0,1023);
    long distance=map(sens,0,1023,20,max_distance);
    distance=smooth(distance);
    //distance=distance-100;
    

//    Serial.print(" || mapped sens 1: ");
//    sensorValue=map(sensorValue,17,990,0,1023);
//    Serial.print(sensorValue);
//    sensorValue=float(sensorValue);
//
////calculate voltage
//float volt_raw= (sensorValue/1023)*4.8;
//float volt_sensor=volt_raw*2.0416;
//float distance= (volt_sensor/9.8)*max_distance;
//    
//    Serial.print(" || volt_raw: ");
//    Serial.print(volt_raw);
//    Serial.print(" || volt_sensor: ");
//    Serial.print(volt_sensor);
    Serial.print("Raw sens 1: ");
    Serial.print(sensorValue);
    Serial.print(" | Distance: ");
    Serial.print(distance);
    Serial.println(" mm");
    delay(500);
}

float smooth(long dist){
float fin=0;
int samples=10;
for(int i=0;i<samples;i++){
  fin+=dist;
}
fin=fin/float(samples);
return fin;
}
