// Uno safety & motor slave for 4WD Green Line Follower Robot
// Wiring: ENA=D5, ENB=D6, IN1=D7, IN2=D8, IN3=D9, IN4=D10, ECHO=D11, TRIG=D12
//
// Serial Protocol (115200 baud, '\n'-terminated):
//   P                      -> PONG
//   M,<left>,<right>,<ms>  -> OK,M,<l>,<r>,<ms> | ERR,LATCHED | ERR,BAD_ARGS | ERR,BAD_PWM | ERR,BAD_DUR
//   S                      -> OK,S       (immediate stop)
//   E                      -> OK,ESTOP   (latched emergency stop until R)
//   R                      -> OK,RESET | ERR,RESET_BLOCKED (clears latch only if HC-SR04 is healthy & >= 20 cm)
//   D                      -> D,<cm>,<STATE>  (STATE: OK | FAULT_OBSTACLE | FAULT_SENSOR | FAULT_ESTOP)

#ifndef UNIT_TEST
#include <Arduino.h>
#endif

#define ENA 5
#define IN1 7
#define IN2 8
#define IN3 9
#define IN4 10
#define ENB 6
#define TRIG 12
#define ECHO 11

const int LEFT_POLARITY  = 1;   // Set -1 if left wheels spin backwards
const int RIGHT_POLARITY = 1;   // Set -1 if right wheels spin backwards
const int STOP_CM = 20;
const int MAX_VALID_CM = 400;
const int MAX_PWM_ABS = 175;    // Caps RMS voltage on 6V BO motors powered by 3S 18650 via L298N
const unsigned long MAX_PULSE_MS = 500;
const unsigned long PING_INTERVAL_MS = 60;
const byte OBSTACLE_HITS_REQ = 2;
const byte SENSOR_FAULT_HITS_REQ = 3;

enum FaultState {
  FAULT_NONE = 0,
  FAULT_OBSTACLE = 1,
  FAULT_SENSOR = 2,
  FAULT_ESTOP = 3
};

unsigned long stopAt = 0;
unsigned long lastPing = 0;
bool moving = false;
bool rxOverflow = false;
FaultState fault = FAULT_NONE;
int dist = -1;
byte obstacleHits = 0;
byte sensorFaultHits = 0;
char buf[48];
byte n = 0;

const char* faultName(FaultState f) {
  switch (f) {
    case FAULT_OBSTACLE: return "FAULT_OBSTACLE";
    case FAULT_SENSOR:   return "FAULT_SENSOR";
    case FAULT_ESTOP:    return "FAULT_ESTOP";
    default:             return "OK";
  }
}

void setMotor(int a, int b, int en, int spd) {
  spd = constrain(spd, -MAX_PWM_ABS, MAX_PWM_ABS);
  digitalWrite(a, spd > 0 ? HIGH : LOW);
  digitalWrite(b, spd < 0 ? HIGH : LOW);
  analogWrite(en, abs(spd));
}

void drive(int l, int r) {
  setMotor(IN1, IN2, ENA, l * LEFT_POLARITY);
  setMotor(IN3, IN4, ENB, r * RIGHT_POLARITY);
}

void stopMotors() {
  drive(0, 0);
  moving = false;
}

// Returns distance in cm, or -1 on missing echo / out-of-range fault (never fails open).
int readCm() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long d = pulseIn(ECHO, HIGH, 25000);
  if (d == 0) return -1;
  long cm = (long)(d * 0.0343 / 2.0);
  if (cm <= 0 || cm > MAX_VALID_CM) return -1;
  return (int)cm;
}

bool parseStrictLong(const char* s, long* out) {
  if (!s || *s == '\0') return false;
  const char* p = s;
  if (*p == '-') p++;
  if (*p < '0' || *p > '9') return false;
  int digits = 0;
  while (*p != '\0') {
    if (*p < '0' || *p > '9' || digits >= 6) return false;
    digits++;
    p++;
  }
  char* endp = NULL;
  long val = strtol(s, &endp, 10);
  if (endp == s || *endp != '\0') return false;
  *out = val;
  return true;
}

bool splitThreeArgs(char* s, const char** a, const char** b, const char** c) {
  char* comma1 = strchr(s, ',');
  if (!comma1) return false;
  *comma1 = '\0';
  char* comma2 = strchr(comma1 + 1, ',');
  if (!comma2) return false;
  *comma2 = '\0';
  if (strchr(comma2 + 1, ',') != NULL) return false;
  *a = s;
  *b = comma1 + 1;
  *c = comma2 + 1;
  return true;
}

void updateSafetyFromPing(int cm) {
  if (cm < 0) {
    if (sensorFaultHits < 10) sensorFaultHits++;
    obstacleHits = 0;
    dist = -1;
    if (sensorFaultHits >= SENSOR_FAULT_HITS_REQ) {
      fault = FAULT_SENSOR;
      stopMotors();
    }
    return;
  }

  sensorFaultHits = 0;
  dist = cm;
  if (cm < STOP_CM) {
    if (obstacleHits < 10) obstacleHits++;
    if (obstacleHits >= OBSTACLE_HITS_REQ) {
      fault = FAULT_OBSTACLE;
      stopMotors();
    }
  } else {
    obstacleHits = 0;
  }
}

void handleLine() {
  buf[n] = 0;
  if (n == 0) return;
  if (strlen(buf) != n) {  // embedded NUL would hide trailing bytes from the parser
    stopMotors();
    Serial.println("ERR,UNKNOWN");
    return;
  }

  if (buf[0] == 'P' && buf[1] == '\0') {
    Serial.println("PONG");
  } else if (buf[0] == 'S' && buf[1] == '\0') {
    stopMotors();
    Serial.println("OK,S");
  } else if (buf[0] == 'E' && buf[1] == '\0') {
    fault = FAULT_ESTOP;
    stopMotors();
    Serial.println("OK,ESTOP");
  } else if (buf[0] == 'R' && buf[1] == '\0') {
    int cm = readCm();
    if (cm >= STOP_CM) {
      fault = FAULT_NONE;
      obstacleHits = 0;
      sensorFaultHits = 0;
      dist = cm;
      Serial.println("OK,RESET");
    } else {
      dist = cm;
      stopMotors();
      Serial.println("ERR,RESET_BLOCKED");
    }
  } else if (buf[0] == 'D' && buf[1] == '\0') {
    Serial.print("D,");
    Serial.print(fault == FAULT_SENSOR ? -1 : dist);
    Serial.print(",");
    Serial.println(faultName(fault));
  } else if (buf[0] == 'M' && buf[1] == ',') {
    if (fault != FAULT_NONE) {
      stopMotors();
      Serial.print("ERR,LATCHED,");
      Serial.println(faultName(fault));
      return;
    }
    if (dist < STOP_CM) {
      stopMotors();
      Serial.println("ERR,BLOCKED");
      return;
    }
    const char* a = NULL;
    const char* b = NULL;
    const char* c = NULL;
    long l = 0, r = 0, dur = 0;
    if (!splitThreeArgs(buf + 2, &a, &b, &c) ||
        !parseStrictLong(a, &l) || !parseStrictLong(b, &r) || !parseStrictLong(c, &dur)) {
      stopMotors();
      Serial.println("ERR,BAD_ARGS");
      return;
    }
    if (l < -255 || l > 255 || r < -255 || r > 255) {
      stopMotors();
      Serial.println("ERR,BAD_PWM");
      return;
    }
    if (dur <= 0 || (unsigned long)dur > MAX_PULSE_MS) {
      stopMotors();
      Serial.println("ERR,BAD_DUR");
      return;
    }
    stopAt = millis() + (unsigned long)dur;
    moving = true;
    drive((int)l, (int)r);
    Serial.print("OK,M,");
    Serial.print(constrain((int)l, -MAX_PWM_ABS, MAX_PWM_ABS));
    Serial.print(",");
    Serial.print(constrain((int)r, -MAX_PWM_ABS, MAX_PWM_ABS));
    Serial.print(",");
    Serial.println(dur);
  } else {
    stopMotors();
    Serial.println("ERR,UNKNOWN");
  }
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  Serial.begin(115200);
  stopMotors();
  rxOverflow = false;
  lastPing = millis();
  updateSafetyFromPing(readCm());
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (rxOverflow) {
      if (ch == '\n') {
        rxOverflow = false;
        n = 0;
      }
      continue;
    }
    if (ch == '\n') {
      handleLine();
      n = 0;
    } else if (ch != '\r') {
      if (n < sizeof(buf) - 1) {
        buf[n++] = ch;
      } else {
        // Overflow guard: discard remainder of oversized frame across UART chunks
        stopMotors();
        n = 0;
        rxOverflow = true;
        Serial.println("ERR,OVERFLOW");
      }
    }
  }
  unsigned long now = millis();
  if (now - lastPing >= PING_INTERVAL_MS) {
    lastPing = now;
    updateSafetyFromPing(readCm());
  }
  unsigned long afterPing = millis();
  if (moving && (long)(afterPing - stopAt) >= 0) {
    stopMotors();
  }
}
