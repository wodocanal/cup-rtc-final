#include <Arduino.h>

struct Motor {
  uint8_t rpwm, lpwm, encA, encB;
  volatile int32_t ticks;
  volatile uint8_t previous;
  int16_t command;
};

Motor motors[4] = {
  {PA0, PA1, PA4, PA5, 0, 0, 0},
  {PA2, PA3, PA6, PA7, 0, 0, 0},
  {PB6, PB7, PB12, PB13, 0, 0, 0},
  {PB8, PB9, PB14, PB15, 0, 0, 0},
};

// Measured signs. Positive is clockwise wheel rotation.
static const int8_t encoderSign[4] = {-1, -1, -1, +1};
static const int8_t motorSign[4] = {+1, -1, +1, -1};
static const uint32_t CONTROL_PERIOD_MS = 20;
static const uint32_t TELEMETRY_PERIOD_MS = 50;
static const uint32_t COMMAND_TIMEOUT_MS = 500;
static const float NOMINAL_TICKS_PER_SECOND = 4387.0f;

float targetTicksPerSecond[4] = {0, 0, 0, 0};
float measuredTicksPerSecond[4] = {0, 0, 0, 0};
float integral[4] = {0, 0, 0, 0};
int32_t lastControlTicks[4] = {0, 0, 0, 0};
bool holdHeading = false;
// Heading displacement expressed as the equivalent differential wheel travel in ticks.
float differentialTravel = 0;
float filteredTurnRate = 0;
const int8_t turnSign[4] = {-1, 1, -1, 1};
uint32_t lastCommandMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastTelemetryMs = 0;

static const int8_t qlut[16] = {
  0, -1, +1, 0, +1, 0, 0, -1,
 -1, 0, 0, +1, 0, +1, -1, 0
};

void encoderUpdate(uint8_t n) {
  uint8_t now = (digitalRead(motors[n].encA) ? 2 : 0) |
                (digitalRead(motors[n].encB) ? 1 : 0);
  motors[n].ticks += qlut[(motors[n].previous << 2) | now];
  motors[n].previous = now;
}
void isr0(){encoderUpdate(0);} void isr1(){encoderUpdate(1);}
void isr2(){encoderUpdate(2);} void isr3(){encoderUpdate(3);}
void (*const encoderIsr[4])() = {isr0, isr1, isr2, isr3};

void setElectricalPwm(uint8_t n, int16_t value) {
  value = constrain(value, -255, 255);
  motors[n].command = value;
  if (value >= 0) {
    analogWrite(motors[n].lpwm, 0);
    analogWrite(motors[n].rpwm, value);
  } else {
    analogWrite(motors[n].rpwm, 0);
    analogWrite(motors[n].lpwm, -value);
  }
}

void setClockwisePwm(uint8_t n, int16_t value) {
  setElectricalPwm(n, value * motorSign[n]);
}

void stopAll() {
  holdHeading = false;
  differentialTravel = filteredTurnRate = 0;
  for (uint8_t i = 0; i < 4; ++i) {
    targetTicksPerSecond[i] = 0;
    integral[i] = 0;
    setElectricalPwm(i, 0);
  }
}

void copyTicks(int32_t result[4]) {
  noInterrupts();
  for (uint8_t i = 0; i < 4; ++i) result[i] = motors[i].ticks;
  interrupts();
}

void printTicks() {
  int32_t raw[4];
  copyTicks(raw);
  Serial.print(F("ticks,"));
  for (uint8_t i = 0; i < 4; ++i) {
    if (i) Serial.print(',');
    Serial.print(raw[i]);
  }
  Serial.println();
}

void printState() {
  int32_t raw[4];
  copyTicks(raw);
  Serial.print(F("state,"));
  Serial.print(millis());
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.print(',');
    Serial.print(raw[i] * encoderSign[i]);
  }
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.print(',');
    Serial.print((int32_t)measuredTicksPerSecond[i]);
  }
  Serial.println();
}

void updateController(uint32_t now) {
  if ((uint32_t)(now - lastControlMs) < CONTROL_PERIOD_MS) return;
  float dt = (now - lastControlMs) / 1000.0f;
  lastControlMs = now;
  int32_t ticks[4];
  copyTicks(ticks);
  const float feedForward = 255.0f / NOMINAL_TICKS_PER_SECOND;
  const float kp = 0.045f;
  const float ki = 0.12f;

  for (uint8_t i = 0; i < 4; ++i) {
    int32_t delta = ticks[i] - lastControlTicks[i];
    lastControlTicks[i] = ticks[i];
    measuredTicksPerSecond[i] = encoderSign[i] * delta / dt;
  }
  if (now - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopAll();
    return;
  }
  float correction = 0;
  if (holdHeading) {
    float turnRate = 0, peak = 0;
    for (uint8_t i = 0; i < 4; ++i) {
      turnRate += turnSign[i] * measuredTicksPerSecond[i] * 0.25f;
      peak = max(peak, fabsf(targetTicksPerSecond[i]));
    }
    filteredTurnRate += dt / (0.08f + dt) * (turnRate - filteredTurnRate);
    // Limit only the auxiliary steering authority to prevent windup during slip.
    float authority = 0.35f * peak;
    differentialTravel = constrain(differentialTravel + turnRate * dt, -authority/2, authority/2);
    correction = constrain(-2 * differentialTravel - 0.18f * filteredTurnRate, -authority, authority);
  }
  for (uint8_t i = 0; i < 4; ++i) {
    float target = targetTicksPerSecond[i] + turnSign[i] * correction;
    if (target == 0) {
      integral[i] = 0;
      setElectricalPwm(i, 0);
      continue;
    }
    float error = target - measuredTicksPerSecond[i];
    float candidate = constrain(integral[i] + error * dt, -1800.0f, 1800.0f);
    float trial = target * feedForward + kp * error + ki * candidate;
    if (fabs(trial) <= 255 || trial * error < 0) integral[i] = candidate;
    float pwm = target * feedForward + kp * error + ki * integral[i];
    setClockwisePwm(i, (int16_t)constrain(pwm, -255.0f, 255.0f));
  }
}

void parseCommand(String line) {
  line.trim();
  if (!line.length()) return;
  char op[12] = {0};
  int a = 0, b = 0, c = 0, d = 0;
  char extra;
  int count = sscanf(line.c_str(), "%11s %d %d %d %d %c", op, &a, &b, &c, &d, &extra);
  if (!strcmp(op, "help")) {
    Serial.println(F("Commands: set/hold t0 t1 t2 t3 | ticks | state | zero | stop"));
    Serial.println(F("set values are clockwise ticks/sec, integer wheel targets"));
    return;
  }
  if (!strcmp(op, "ticks")) { printTicks(); return; }
  if (!strcmp(op, "state")) { printState(); return; }
  if (!strcmp(op, "zero")) {
    noInterrupts();
    for (uint8_t i = 0; i < 4; ++i) motors[i].ticks = 0;
    interrupts();
    copyTicks(lastControlTicks);
    printState();
    return;
  }
  if (!strcmp(op, "stop")) { stopAll(); lastCommandMs = millis(); return; }
  if ((!strcmp(op, "set") || !strcmp(op, "hold")) && count == 5) {
    bool hold = !strcmp(op, "hold") && (a || b || c || d);
    if (!hold || !holdHeading) differentialTravel = filteredTurnRate = 0;
    holdHeading = hold;
    targetTicksPerSecond[0] = a;
    targetTicksPerSecond[1] = b;
    targetTicksPerSecond[2] = c;
    targetTicksPerSecond[3] = d;
    lastCommandMs = millis();
    return;
  }
  Serial.println(F("ERR,unknown_command"));
}

void setup() {
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(motors[i].rpwm, OUTPUT);
    pinMode(motors[i].lpwm, OUTPUT);
    setElectricalPwm(i, 0);
    pinMode(motors[i].encA, INPUT_PULLUP);
    pinMode(motors[i].encB, INPUT_PULLUP);
    motors[i].previous = (digitalRead(motors[i].encA) ? 2 : 0) |
                         (digitalRead(motors[i].encB) ? 1 : 0);
    attachInterrupt(digitalPinToInterrupt(motors[i].encA), encoderIsr[i], CHANGE);
    attachInterrupt(digitalPinToInterrupt(motors[i].encB), encoderIsr[i], CHANGE);
  }
  Serial.begin(115200);
  uint32_t now = millis();
  lastCommandMs = now;
  lastControlMs = now;
  lastTelemetryMs = now;
  copyTicks(lastControlTicks);
  Serial.println(F("FROB mecanum controller ready"));
  Serial.println(F("ticks_per_wheel_rev,1316"));
}

void loop() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      parseCommand(line);
      line = "";
    } else if (line.length() < 100) {
      line += c;
    }
  }
  uint32_t now = millis();
  updateController(now);
  if ((uint32_t)(now - lastTelemetryMs) >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = now;
    printState();
  }
}
