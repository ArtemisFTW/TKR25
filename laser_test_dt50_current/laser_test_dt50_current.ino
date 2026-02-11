const int analogPin = A0;
float voltage = 0.0;
float current = 0.0;
float distance = 0.0;

void setup() {
  Serial.begin(9600);
}

void loop() {
  int adcValue = analogRead(analogPin);
  voltage = adcValue * (5.0 / 1023.0);  // Convert ADC to voltage
  current = voltage / 250.0 * 1000.0; // Convert voltage to current in mA


  Serial.print("voltage (0-5v): ");Serial.println(voltage);
//  // Map current to distance (example: 4 mA = 0 cm, 20 mA = 1000 cm)
//  distance = map(current_mA * 100, 400, 2000, 0, 1000) / 100.0;
//
//  Serial.print("Voltage: "); Serial.print(voltage); Serial.print(" V, ");
//  Serial.print("Current: "); Serial.print(current_mA); Serial.print(" mA, ");
//  Serial.print("Distance: "); Serial.print(distance); Serial.println(" cm");

  delay(500);
}
