#include <PS5BT.h>
#include <usbhub.h>
#include <SPI.h>

USB Usb;
//USBHub Hub1(&Usb); // Some dongles have a hub inside
BTD Btd(&Usb); // You have to create the Bluetooth Dongle instance like so
//#define
/* You can create the instance of the PS5BT class in two ways */
// This will start an inquiry and then pair with the PS5 controller - you only have to do this once
// You will need to hold down the PS and Share button at the same time, the PS5 controller will then start to blink rapidly indicating that it is in pairing mode
PS5BT PS5(&Btd, PAIR);

// After that you can simply create the instance like so and then press the PS button on the device
//PS5BT PS5(&Btd);

bool printAngle = false, printTouch = false;
uint16_t lastMessageCounter = -1;
uint8_t player_led_mask = 0;
bool microphone_led = false;
uint32_t ps_timer;

int xj1, yj1, xj2, yj2, r2, l2;
int counter = 0;
char data = '0';

int pwm1=5;
int dir1=4;
int pwm2=6;
int dir2=7;

int speed1=0;
int speed2=0;

void setup() {
  Serial.begin(9600);
  if (Usb.Init() == -1) {
    while (1); // Halt
  }

  pinMode(pwm1,OUTPUT);
  pinMode(pwm2,OUTPUT);
  pinMode(dir1,OUTPUT);
  pinMode(dir2,OUTPUT);
}

void loop(){
 Usb.Task();

 if (PS5.connected() && lastMessageCounter != PS5.getMessageCounter()) {
    if (Serial.available()) {
      data = Serial.read();
    }

    if (data == '0') {
      PS5.setLed(57, 255, 20);
    }
    else if (data == '1') {
      PS5.setLed(255, 40, 40);
    }
    if (counter == 0) {
      counter = 1;
      PS5.setPlayerLed(0b00000100);
    }
    lastMessageCounter = PS5.getMessageCounter();
    xj1 = PS5.getAnalogHat(LeftHatX);
    yj1 = PS5.getAnalogHat(LeftHatY);
    xj2 = PS5.getAnalogHat(RightHatX);
    yj2 = PS5.getAnalogHat(RightHatY);
//    r2 = PS5.getAnalogButton(R2);
//    l2 = PS5.getAnalogButton(L2);
    speed1=map(xj1,0,255,-255,255);
    speed2=map(xj2,0,255,-255,255);
    motorrun(pwm1,dir1,speed1);
    motorrun(pwm2,dir2,speed2);
   
  }
}

void delay_ms(int ms) {
  long int   currentTime = millis();
  while (millis() - currentTime < ms) {
    Usb.Task();
  }
}

void motorrun(int pwmpin,int dirpin,int sped){
  if(sped>0){
    digitalWrite(dirpin,HIGH);
    analogWrite(pwmpin,sped);
  }
  else{
    digitalWrite(dirpin,LOW);
    analogWrite(pwmpin,-sped);
  }
}
  
  
