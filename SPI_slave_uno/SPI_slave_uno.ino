#include <SPI.h>

volatile uint16_t count = 0;
volatile uint16_t lastcount=0;
volatile uint16_t Slavereceived = 0;  // Variable to store received data
volatile int Slavetosend = 50;   // Data to send back to the master
int highbyte = 0, lowbyte = 0;

void ai1(){
  int StateA = digitalRead(2);
  int StateB = digitalRead(3);
  if (StateA == StateB){
    count++; 
  }
  else {
    count--;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(MISO, OUTPUT);  
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  lastcount=digitalRead(2);
  attachInterrupt(digitalPinToInterrupt(3), ai1, CHANGE);
  SPCR |= _BV(SPE);       
  SPI.attachInterrupt(); 
   SPI.setClockDivider(SPI_CLOCK_DIV8); 
  SPI.setDataMode(SPI_MODE0);  
  SPDR = count;     
}

ISR (SPI_STC_vect) {  // SPI interrupt routine
  Slavereceived = SPDR;
  static bool data = true;
  
  if (data) {
    SPDR = (count >> 8) & 0xFF;  
    highbyte =  (count >> 8) & 0xFF;  
    data = false;        // Preload SPDR for the NEXT transmission
  } else {
    SPDR = count & 0xFF;
    lowbyte = count & 0xff;
    data = true;         // Different value if non-zero received
  }
  //count++ ;
}

void loop() {
  if (count != lastcount) {
    lastcount = count;
  }
  
  Serial.print(" || Highbyte: ");
  Serial.print(highbyte);
  Serial.print(" || Lowbyte: ");
  Serial.print(lowbyte);
  Serial.print(" Value: ");
  Serial.print(count);
  delay(100);
  Serial.print(" || SPDR: ");
  Serial.println(Slavereceived);

}
