// Uno slave for 4WD Green Line Follower Robot (left pair -> ENA/IN1/IN2, right pair -> ENB/IN3/IN4).
// Pi -> Uno: P | M,left,right,duration_ms | S | D     Uno -> Pi: PONG | D,<cm>
#define ENA 5
#define IN1 7
#define IN2 8
#define IN3 9
#define IN4 10
#define ENB 6
#define TRIG 12
#define ECHO 11

const int LEFT_POLARITY  = 1;   // set -1 if the left wheels spin backwards
const int RIGHT_POLARITY = 1;   // set -1 if the right wheels spin backwards
const int STOP_CM = 20;

unsigned long stopAt = 0, lastPing = 0;
bool moving = false, obstacle = false;
int dist = 200, hits = 0;
char buf[40];
byte n = 0;

void setMotor(int a, int b, int en, int spd) {
  spd = constrain(spd, -255, 255);
  digitalWrite(a, spd > 0);
  digitalWrite(b, spd < 0);
  analogWrite(en, abs(spd));
}
void drive(int l, int r) {
  setMotor(IN1, IN2, ENA, l * LEFT_POLARITY);
  setMotor(IN3, IN4, ENB, r * RIGHT_POLARITY);
}
void stopMotors() { drive(0, 0); moving = false; }

int readCm() {
  digitalWrite(TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long d = pulseIn(ECHO, HIGH, 12000);
  if (d == 0) return 200;
  return (int)(d * 0.034 / 2);
}

void handleLine() {
  buf[n] = 0;
  if (buf[0] == 'P') Serial.println("PONG");
  else if (buf[0] == 'S') stopMotors();
  else if (buf[0] == 'D') { Serial.print("D,"); Serial.println(dist); }
  else if (buf[0] == 'M') {
    strtok(buf, ",");
    char *a = strtok(NULL, ",");
    char *b = strtok(NULL, ",");
    char *c = strtok(NULL, ",");
    if (a && b && c) {
      long dur = atol(c);
      if (dur <= 0 || dur > 2000 || obstacle) { stopMotors(); return; }
      stopAt = millis() + dur;
      moving = true;
      drive(atoi(a), atoi(b));
    }
  }
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  Serial.begin(115200);
  stopMotors();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { handleLine(); n = 0; }
    else if (ch != '\r' && n < sizeof(buf) - 1) buf[n++] = ch;
  }
  if (millis() - lastPing >= 60) {
    lastPing = millis();
    dist = readCm();
    hits = (dist < STOP_CM) ? min(hits + 1, 3) : 0;
    obstacle = (hits >= 2);
    if (obstacle) stopMotors();          // never auto-resumes
  }
  if (moving && (long)(millis() - stopAt) >= 0) stopMotors();
}
