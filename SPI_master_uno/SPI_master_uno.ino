  #include <SPI.h>
  
  int SS_PIN = 53;
  
  void setup() {
    Serial.begin(115200);
    pinMode(SS_PIN, OUTPUT);
  
    SPI.begin();
    SPI.setClockDivider(SPI_CLOCK_DIV8); 
    SPI.setDataMode(SPI_MODE0);  
    digitalWrite(SS_PIN, HIGH);  
  }
  
  void loop() {
    volatile uint16_t i;
  
    digitalWrite(SS_PIN, LOW);  // Select Slave
    delayMicroseconds(10);      // Ensure stability
  
    byte lowByte = SPI.transfer(0x00);  // Request HIGH byte
    delayMicroseconds(5);
    byte highByte = SPI.transfer(0x00);   // Request LOW byte
  
    digitalWrite(SS_PIN, HIGH);  // Deselect Slave
  
    i = (uint16_t)((highByte << 8) | lowByte);  // Reconstruct 16-bit value
  
    Serial.print("High Byte: "); Serial.print(highByte);
    Serial.print(" || Low Byte: "); Serial.print(lowByte);
    Serial.print(" || Value: "); Serial.println(i);
    
    delay(100);  // Small delay for readability
  }
