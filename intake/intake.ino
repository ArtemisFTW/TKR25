// DC Motor 1 (Black-mounted)
int amp1 =11;           // PWM
int le_amp1 = 12;       // DIR
int re_amp1 = 13;       // DIR

// DC Motor 2 (Yellow-mounted)
int amp2 = 5;           // PWM
int le_amp2 = 6;       // DIR
int re_amp2 = 7;       // DIR

void setup() {
  // put your setup code here, to run once:

  // Setup DC motor pins
  pinMode(amp1, OUTPUT);
  pinMode(re_amp1, OUTPUT);
  pinMode(le_amp1, OUTPUT);

  pinMode(amp2, OUTPUT);
  pinMode(re_amp2, OUTPUT);
  pinMode(le_amp2, OUTPUT);
}

void loop() {
  // put your main code here, to run repeatedly:
  analogWrite(amp1, 100);  // speed for DC Motor 1
  digitalWrite(le_amp1, LOW);
  digitalWrite(re_amp1, HIGH);
  analogWrite(amp2, 100);  // speed for DC Motor 2
  digitalWrite(le_amp2, LOW);
  digitalWrite(re_amp2, HIGH);
  delay(3000);
  
  analogWrite(amp1, 100);  // speed for DC Motor 1
  digitalWrite(le_amp1, HIGH);
  digitalWrite(re_amp1, LOW);
  analogWrite(amp2, 100);  // speed for DC Motor 2
  digitalWrite(le_amp2, HIGH);
  digitalWrite(re_amp2, LOW);
  delay(3000);

}
