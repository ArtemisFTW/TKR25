#include <SPI.h>  
#include "RF24.h"

RF24 myRadio (22, 23);

byte addresses[][6] = {"0"};

struct package
{
  int count=0;
};


typedef struct package Package;
Package data;

void setup()
{
  Serial.begin(115200);
  delay(1000);
  myRadio.begin();  
  myRadio.setChannel(115); 
  myRadio.setPALevel(RF24_PA_MAX);
  myRadio.setDataRate( RF24_250KBPS ) ; 
  myRadio.openWritingPipe(addresses[0]);
  delay(1000);
}

void loop()
{
  boolean a = myRadio.write(&data, sizeof(data));
  if(a){Serial.print("\nData sent:");
    Serial.print(data.count);
    Serial.print("\t");
  //Serial.println(data.count);
  data.count++;
  }
}
