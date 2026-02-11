#include <SPI.h>
#include "RF24.h"

RF24 myRadio(9,10);

byte addresses[][6] = {"0"};

struct package {
  int count=0;
};

typedef struct package Package;
Package data;

void setup() {
  Serial.begin(115200);
  delay(1000);
  myRadio.begin();
  myRadio.setChannel(115);
  myRadio.setPALevel(RF24_PA_MAX);
  myRadio.setDataRate(RF24_250KBPS);
  myRadio.openReadingPipe(1, addresses[0]);
  myRadio.startListening();
}

void loop() {
  if (myRadio.available()) {
    myRadio.read(&data, sizeof(data));
    Serial.print("\nData received: ");
      Serial.print(data.count);
      Serial.print("\t");
    }
  }
