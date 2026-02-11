#include <MPU6050_light.h>
#include<SPI.h>
#include <Wire.h>
#include <math.h>

MPU6050 mpu(Wire);

int EncAX = 2;
int EncBX = 8;
int EncAY = 3;
int EncBY = 9;
long countX = 0, countY = 0;
long lastcountX, lastcountY;
float X_distance, Y_distance;
float Xchange, Ychange;
float Xlastchange = 0, Ylastchange = 0;
float X_final = 0, Y_final = 0;
float theta;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.setAddress(0X68);
  mpu.calcOffsets();

  pinMode(EncAX, INPUT);
  pinMode(EncBX, INPUT);
  attachInterrupt(digitalPinToInterrupt(EncAX), RevRead1 , RISING);
  lastcountX = digitalRead(EncAX);

  pinMode(EncAY, INPUT);
  pinMode(EncBY, INPUT);
  attachInterrupt(digitalPinToInterrupt(EncAY), RevRead2 , RISING);
  lastcountY = digitalRead(EncAY);

  pinMode(MISO,OUTPUT);
  SPCR|=_BV(SPE); // spi in slave mode
  SPI.attachInterrupt();
}

////////////////////////////////////////ISR for spi//////////////////////////////
ISR(SPI_STC_vect) {  
// SPI Interrupt Service Routine
en
}

/////////////////////////////////////////////////////////////////////////////
void loop() {
  if (countX != lastcountX) {
    lastcountX = countX;
  }
  if (countY != lastcountY) {
    lastcountY = countY;
  }

  X_distance = (countX * 0.5013761111);
  Y_distance = (countY * 0.5013761111);

  theta = radians(mpu.getAngleZ());

  Ychange = (X_distance * cos(theta)) - (Y_distance * sin(theta));
  Xchange = (X_distance * sin(theta)) + (Y_distance * cos(theta));

  if (Xlastchange != Xchange) {
    if (Xchange < Xlastchange) {
      X_final = X_final - Xchange;
    }
    else {
      X_final = X_final + Xchange;
    }
    Xlastchange = Xchange;
  }

  if (Ylastchange != Ychange) {
    if (Ychange < Ylastchange) {
      Y_final = Y_final - Ychange;
    }
    else {
      Y_final = Y_final + Ychange;
    }
    Ylastchange = Ychange;
  }

  Serial.print("||X:");
  Serial.print(X_final);
  Serial.print("||Y:");
  Serial.print(Y_final);
  Serial.print("||countX:");
  Serial.print(countX);
  Serial.print("||countY:");
  Serial.print(countY);
  Serial.print("||deltaX:");
  Serial.print(Xchange);
  Serial.print("||deltaY:");
  Serial.println(Ychange);
}

void RevRead1() {
  if (digitalRead(EncAX) != digitalRead(EncBX)) {
    countX++;
  }
  else {
    countX--;
  }
}

void RevRead2() {
  if (digitalRead(EncAY) != digitalRead(EncBY)) {
    countY++;
  }
  else {
    countY--;
  }
}

//try spi communication between mega and uno.. interrupt pin 2 on mega not working.. mega= master, uno=slave.. pins for spi 50,51,52 and one digital pin
//#include <SPI.h>
//
//volatile int encoderValue = 0;  // 16-bit encoder count
//volatile bool sendHighByte = true;
//
//void setup() {
//    Serial.begin(115200);
//    SPI.begin();  // Initialize SPI
//    pinMode(MISO, OUTPUT); // Set MISO as output (Slave)
//    SPCR |= _BV(SPE);  // Enable SPI in Slave mode
//    SPI.attachInterrupt(); // Enable SPI interrupt
//}
//
//// SPI Interrupt Service Routine (ISR) - Automatically called when Master requests data
//ISR(SPI_STC_vect) {  
//    if (sendHighByte) {
//        SPDR = (encoderValue >> 8) & 0xFF;  // Send HIGH byte
//    } else {
//        SPDR = encoderValue & 0xFF;         // Send LOW byte
//    }
//    
//    sendHighByte = !sendHighByte; // Toggle between high and low byte
//}
//
//void loop() {
//    encoderValue++;  // Simulated encoder value (Replace with real encoder readings)
//    Serial.print("Encoder Value: ");
//    Serial.println(encoderValue);
//    delay(10);  // Simulating real-time updates
//}
