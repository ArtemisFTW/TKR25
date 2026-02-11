int l_en = 3;
int l_dir1 = 4;
int l_dir2 = 5;
int r_en = 6;
int r_dir1 = 7;
int r_dir2 = 8;
void setup() {
  // put your setup code here, to run once:
  pinMode(l_en, OUTPUT);
  pinMode(l_dir1, OUTPUT);
  pinMode(l_dir2, OUTPUT);
  pinMode(r_en, OUTPUT);
  pinMode(r_dir1, OUTPUT);
  pinMode(r_dir2, OUTPUT);
}

void loop() {
  // put your main code here, to run repeatedly:
  //FORWARD
  digitalWrite(l_dir1, LOW);
  digitalWrite(l_dir2, HIGH);
  digitalWrite(r_dir1, HIGH);
  digitalWrite(r_dir2, LOW);
  analogWrite(l_en, 120);
  analogWrite(r_en, 120);
  delay(1000);

  //BACKWARD
//  digitalWrite(l_dir1, LOW);
//  digitalWrite(l_dir2, HIGH);
//  digitalWrite(r_dir1, LOW);
//  digitalWrite(r_dir2, HIGH);
//  analogWrite(l_en, 255);
//  analogWrite(r_en, 255);
//  delay(1000);
}
