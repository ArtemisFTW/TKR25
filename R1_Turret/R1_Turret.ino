#include<Wire.h>
#include<Servo.h>

Servo flywheel;
Servo roller;

int bldc_stat = 0;
int feed = 0;

float speed1 = 10, speed2 = 10;
float mult = 0.50;

int bldc1 = 0;
int bldc2 = 0;

int count_RX = 0;

int amp1 = 3;   ///amp1 is black mounted
int le_amp1 = 38;
int re_amp1 = 40;

int amp2 = 6;   //amp2 is ylw mounted // 3 38 40 for r2
int le_amp2 = 34;
int re_amp2 = 36;

int feed_up = 0;
int feed_down = 0;

#define BAUD 9600
#define BAUDRATE  ((F_CPU/(BAUD*16UL)-1))
#define pwm_range 115
#define PS_L1 0
#define PS_R1 1
#define PS_L2 2
#define PS_R2 3
#define PS_L3 4
#define PS_R3 5
#define PS_TRIANGLE 6
#define PS_SQUARE 7
#define PS_CROSS 8
#define PS_CIRCLE 9
#define PS_UP 10
#define PS_LEFT 11
#define PS_DOWN 12
#define PS_RIGHT 13
#define PS_START 14
#define PS_SELECT 15

int prevMillis = 0;
int xj1Offset = 0, yj1Offset = 0, xj2Offset = 0, yj2Offset = 0, calibrateFlag = 0, prevComp = 0;

int xj1 = 0, yj1 = 0, xj2 = 0, yj2 = 0, potL2 = 0, potR2 = 0, pot3 = 0, pot4 = 0; //analog values(serially received from remote)
int butt[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};  //digital values(serially received from remote)

uint8_t RX[16] = {100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100};
int RX_range = 200, RX_raw = 255, RX_ad = 255, RX_count = 0;
uint8_t TX[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
int flag[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
uint8_t TX_raw = 200, TX_ad = 201, TX_flag = 0;

bool ps_setup() {
  UBRR3H = BAUDRATE >> 8;
  UBRR3L = BAUDRATE;
  UCSR3B = 0b10011000;
  UCSR3C = 0b00000110;
}

ISR(USART3_RX_vect) {
  RX_count = 1;
  RX_raw = UDR3;
  if ((RX_raw > 200) && (RX_raw < 255)) {
    RX_ad = RX_raw;
    if ((RX_raw > 230) && (RX_raw < 247))
    {
      uint8_t r_temp0 = (RX_raw - 231);
      butt[r_temp0] = 1;
    }
  }
  else if ((RX_raw >= 0) && (RX_raw < 201)) {
    uint8_t r_temp1 = (RX_ad - 201);
    if (r_temp1 < 16)
    {
      RX[r_temp1] = RX_raw;
    }
  }
}

bool ps_read() {
  RX_count = 0;
  xj1 = map(RX[0], 0, RX_range, (-pwm_range), pwm_range);
  yj1 = map(RX[1], 0, RX_range, pwm_range, (-pwm_range));
  xj2 = map(RX[2], 0, RX_range, (-pwm_range), pwm_range);
  yj2 = map(RX[3], 0, RX_range, pwm_range, (-pwm_range));
  potR2 = map(RX[4], 0, RX_range, 0, 255);
  potL2 = map(RX[5], 0, RX_range, 0, 255);

  if (butt[PS_START] == 1) {
    Serial.println("Start");
    butt[PS_START] = 0;
  }

  if (butt[PS_SELECT] == 1) {
    Serial.println("Select");
    butt[PS_SELECT] = 0;
  }

  if (butt[PS_UP] == 1) {
    Serial.println("Speed reset");
    speed1 = 10;
    speed2 = 10;
    butt[PS_UP] = 0;
  }

  if (butt[PS_DOWN] == 1) {
    butt[PS_DOWN] = 0;
  }

  if (butt[PS_LEFT] == 1) {
    butt[PS_LEFT] = 0;
  }

  if (butt[PS_RIGHT] == 1) {
    butt[PS_RIGHT] = 0;
  }

  if (butt[PS_SQUARE] == 1) {
    //Serial.println("square");
    speed1 += mult;
    if (speed1 > 20) {
      speed1 = 10;
    }
    butt[PS_SQUARE] = 0;
  }

  if (butt[PS_CIRCLE] == 1) {
    //Serial.println("circle");
    speed2 += mult;
    if (speed2 > 20) {
      speed2 = 10;
    }
    butt[PS_CIRCLE] = 0;
  }

  if (butt[PS_TRIANGLE] == 1) {
    speed1 -= mult;
    if (speed1 < 10) {
      speed1 = 10;
    }
    butt[PS_TRIANGLE] = 0;
  }

  if (butt[PS_CROSS] == 1) {
    speed2 -= mult;
    if (speed2 < 10) {
      speed2 = 10;
    }
    butt[PS_CROSS] = 0;
  }

  if (butt[PS_L1] == 1) {
    Serial.println("L1");
    if (feed == 0) {
      feed = 1;
    }
    else {
      feed = 0;
    }
    butt[PS_L1] = 0;
  }

  if (butt[PS_R1] == 1) {
    //Serial.println("R1");
    if (bldc_stat == 0) {
      bldc_stat = 1;
    }
    else {
      bldc_stat = 0;
    }
    butt[PS_R1] = 0;
  }

  if (butt[PS_L2] == 1) {
    butt[PS_L2] = 0;
  }

  if (butt[PS_R2] == 1) {
    //speed1=map(potR2,0,255,1000,2000);
    butt[PS_R2] = 0;
  }

  if (butt[PS_L3] == 1) {
    Serial.println("L3");
    butt[PS_L3] = 0;
  }

  if (butt[PS_R3] == 1) {
    Serial.println("R3");
    butt[PS_R3] = 0;
  }
}


void setup() {
  // put your setup code here, to run once:
  ps_setup();
  Serial.begin(9600);
  delay(1000);
  flywheel.attach(9);    //FLYWHEEL
  roller.attach(8);     //ROLLER
  flywheel.writeMicroseconds(1000);
  roller.writeMicroseconds(1000);
  delay(3000);

  pinMode(amp1, OUTPUT);
  pinMode(re_amp1, OUTPUT);
  pinMode(le_amp1, OUTPUT);

  pinMode(amp2, OUTPUT);
  pinMode(re_amp2, OUTPUT);
  pinMode(le_amp2, OUTPUT);
}

void loop() {
  // put your main code here, to run repeatedly:

  ///////////////////controls/////////////////////
  /*L1-Feeder toggle
   * R1- BLDC toggle
   * Square-bldc1 inc
   * Circle-bldc2 inc
   * Triangle-bldc1 dec
   * Cross-bldc2 dec
   * Up- bldc reset (both)
   */  
  dis_ps();
  if (count_RX < 15) {
    ps_read();
    feeder();
    bldc();
  }
}

void bldc() {
  if (bldc_stat == 0) {
    Serial.println("Shooting stopped");
    flywheel.writeMicroseconds(1000);
    roller.writeMicroseconds(1000);
    //speed1=10;
    //speed2=10;
  }
  else {
    bldc1 = speed1 * 100;
    bldc2 = speed2 * 100;
    Serial.print("Flywheel: "); Serial.print(bldc1); Serial.print("|| Roller: "); Serial.println(bldc2);
    flywheel.writeMicroseconds(bldc1);
    roller.writeMicroseconds(bldc2);
//    digitalWrite(re_amp2, LOW);
//    digitalWrite(re_amp1, LOW);
//    digitalWrite(le_amp2, HIGH);
//    digitalWrite(le_amp1, HIGH);
//    //analogWrite(amp2, 175);
//    //analogWrite(amp1, 175);
    
  }
}


void dis_ps() {
  if (RX_count == 0) {
    count_RX++;
  }
  if (RX_count == 1) {
    count_RX = 0;
  }
  if (count_RX >= 25) {
    Serial.println("PS disconnected");
    //Serial.println("Feeder stopped");
    flywheel.writeMicroseconds(1000);
    roller.writeMicroseconds(1000);
    digitalWrite(re_amp2, LOW);
    digitalWrite(le_amp2, LOW);
    digitalWrite(re_amp1, LOW);
    digitalWrite(le_amp1, LOW);
    analogWrite(amp2, 0);
    analogWrite(amp1, 0);
  }
}

void feeder() {
  if (feed == 1) {
    //Serial.println("Feeder started");
    analogWrite(amp1, 190);  // speed for DC Motor 1
  digitalWrite(le_amp1, HIGH);
  digitalWrite(re_amp1, LOW);

  analogWrite(amp2, 190);  // speed for DC Motor 2
  digitalWrite(le_amp2, HIGH);
  digitalWrite(re_amp2, LOW);
  }
  else {
    Serial.println("Feeder stopped");
    digitalWrite(re_amp2, LOW);
    digitalWrite(le_amp2, LOW);
    digitalWrite(re_amp1, LOW);
    digitalWrite(le_amp1, LOW);
    analogWrite(amp2, 0);
    analogWrite(amp1, 0);
  }
}
//analogWrite(amp1, 170);  // speed for DC Motor 1
//  digitalWrite(le_amp1, HIGH);
//  digitalWrite(re_amp1, LOW);
//
//  analogWrite(amp2, 170);  // speed for DC Motor 2
//  digitalWrite(le_amp2, HIGH);
//  digitalWrite(re_amp2, LOW);
