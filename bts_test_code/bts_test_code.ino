int amp1 = 6;   ///amp1 is black mounted
int le_amp1 = 34;
int re_amp1 = 36;

int amp2 = 7;   //amp2 is ylw mounted
int le_amp2 = 45;
int re_amp2 = 46;
void setup() {
  // put your setup code here, to run once:
 pinMode(amp1,OUTPUT);
  pinMode(re_amp1,OUTPUT);
  pinMode(le_amp1,OUTPUT);

  pinMode(amp2,OUTPUT);
  pinMode(re_amp2,OUTPUT);
  pinMode(le_amp2,OUTPUT);
}

void loop() {
  // put your main code here, to run repeatedly:
  digitalWrite(re_amp2,LOW);
    digitalWrite(le_amp2,HIGH);
    digitalWrite(re_amp1,LOW);
    digitalWrite(le_amp1,HIGH);
    analogWrite(amp2,170);
    analogWrite(amp1,170);
}
