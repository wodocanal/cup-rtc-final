#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <cerrno>
#include "network.h"
#include "page.h"
#include "motor.h"

WebServer server(80);
Preferences settings;
int speedPercent = 25;
int32_t goal = 0;
bool hasGoal = false;
bool storageOK = false;
bool accessPoint = false;
uint32_t offlineSince = 0;
String apName;
uint32_t bootAt = 0;
bool startupRunDone = false;

void respond(int code, const char* text) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "text/plain; charset=utf-8", text);
}

void state() {
  const MotorState s = motorSnapshot();
  String result;
  result.reserve(300);
  result = "{\"ticks\":" + String(s.ticks) + ",\"invalid\":" + String(s.invalid);
  result += ",\"a\":" + String(s.a) + ",\"b\":" + String(s.b);
  result += ",\"mode\":\"" + String(s.mode == 1 ? "manual" : s.mode == 2 ? "target" : "idle") + "\"";
  result += ",\"speed\":" + String(speedPercent) + ",\"target\":" + (hasGoal ? String(goal) : String("null"));
  result += ",\"epoch\":" + String(s.epoch) + ",\"note\":\"" + s.note + "\"}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", result);
}

bool number(const String &value, int64_t low, int64_t high, int64_t &parsed) {
  if (!value.length() || value.length() > 12) return false;
  char* end;
  errno = 0;
  parsed = strtoll(value.c_str(), &end, 10);
  return errno == 0 && *end == 0 && parsed >= low && parsed <= high;
}

void command() {
  if (server.header("X-Winder") != "1") return respond(403, "Требуется команда с панели");
  const String op = server.arg("op");
  if (op == "stop") {
    motorStop();
    return respond(200, "OK");
  }
  int64_t generation, value;
  const MotorState s = motorSnapshot();
  if (!number(server.arg("epoch"), 0, UINT32_MAX, generation) || generation != s.epoch)
    return respond(409, "Состояние изменилось. Повторите команду.");
  if (op == "pulse") {
    if (!motorPulse(generation)) return respond(409, "Движение завершено");
  } else if (s.mode) {
    return respond(409, "Сначала остановите катушку");
  } else if (op == "left" || op == "right" || op == "run") {
    if (op == "run" && !hasGoal) return respond(400, "Сначала сохраните цель");
    if (op == "run" && goal == s.ticks) return respond(200, "OK");
    int direction = op == "run" ? (goal > s.ticks ? 1 : -1) : (op == "right" ? 1 : -1);
    if (!motorStart(direction, op == "run", goal, speedPercent, generation))
      return respond(409, "Движение недоступно");
  } else if (op == "zero") {
    if (!motorZero()) return respond(409, "Обнуление недоступно");
  } else if (op == "save" || op == "capture") {
    value = s.ticks;
    if (op == "save" && !number(server.arg("v"), INT32_MIN, INT32_MAX, value))
      return respond(400, "Введите целое число тиков");
    if (!storageOK || settings.putInt("target", value) != 4) return respond(503, "Ошибка записи цели");
    goal = value;
    hasGoal = true;
  } else if (op == "clear") {
    if (hasGoal && (!storageOK || !settings.remove("target"))) return respond(503, "Ошибка удаления цели");
    hasGoal = false;
  } else if (op == "speed") {
    if (!number(server.arg("v"), 10, 50, value)) return respond(400, "Скорость от 10 до 50 %");
    if (!storageOK || settings.putUChar("speed", value) != 1) return respond(503, "Ошибка записи скорости");
    speedPercent = value;
  } else {
    return respond(400, "Неизвестная команда");
  }
  respond(200, "OK");
}

void fallback() {
  WiFi.mode(WIFI_AP_STA);
  accessPoint = WiFi.softAP(apName.c_str(), AP_KEY);
  if (accessPoint) Serial.printf("AP %s http://%s/\n", apName.c_str(), WiFi.softAPIP().toString().c_str());
}

void setup() {
  bootAt = millis();
  motorInit();
  Serial.begin(115200);
  storageOK = settings.begin("winder", false);
  if (storageOK) {
    hasGoal = settings.isKey("target");
    goal = settings.getInt("target", 0);
    speedPercent = constrain(settings.getUChar("speed", 25), 10, 50);
  }
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("rope-winder");
  WiFi.setSleep(false);
  apName = "RopeWinder-" + WiFi.macAddress().substring(12);
  apName.replace(":", "");
  WiFi.begin(LAB_SSID, LAB_KEY);
  uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < 12000) delay(50);
  if (WiFi.status() != WL_CONNECTED) fallback();
  else Serial.printf("STA http://%s/\n", WiFi.localIP().toString().c_str());
  MDNS.begin("rope-winder");
  MDNS.addService("http", "tcp", 80);
  const char* headers[] = {"X-Winder"};
  server.collectHeaders(headers, 1);
  server.on("/", HTTP_GET, [](){server.send_P(200, "text/html; charset=utf-8", PAGE);});
  server.on("/api/state", HTTP_GET, state);
  server.on("/api/cmd", HTTP_POST, command);
  server.begin();
}

void loop() {
  if (Serial.available() && Serial.read() == '?') {
    Serial.printf("STA %s AP %s %s\n", WiFi.localIP().toString().c_str(),
                  accessPoint ? apName.c_str() : "off", WiFi.softAPIP().toString().c_str());
  }
  server.handleClient();
  // Initial unwinding cycle.  The target is relative to the encoder position
  // at the moment the cycle starts, so a reboot never assumes a stale zero.
  if (!startupRunDone && millis() - bootAt >= 10000) {
    const MotorState s = motorSnapshot();
    if (!s.mode) {
      const int32_t startupTarget = s.ticks - 6000;
      if (motorStart(-1, true, startupTarget, speedPercent, s.epoch)) {
        startupRunDone = true;
        Serial.printf("Startup unwind: %ld ticks\n", (long)startupTarget);
      }
    }
  }
  if (!accessPoint && WiFi.status() != WL_CONNECTED) {
    if (!offlineSince) offlineSince = millis();
    if (millis() - offlineSince > 12000) {
      fallback();
      offlineSince = millis();
    }
  } else offlineSince = 0;
  delay(1);
}
