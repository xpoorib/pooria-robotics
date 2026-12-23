/*
 * arduino_uno_bridge.ino - POORIA Robotics companion firmware for Arduino Uno R3.
 *
 * NOTE: This is C++ Arduino companion firmware speaking the POORIA Robotics
 * JSON-lines protocol v1 over USB Serial (115200 8N1). POORIA itself does NOT
 * execute natively on ATmega328P microcontrollers.
 *
 * Safety:
 *   - Fixed 192-byte line buffer (safe for 2 KB SRAM)
 *   - Watchdog stops PWM pins if no command arrives within WATCHDOG_MS
 *   - Hard duty clamp (MAX_DUTY_RAW = 217 ~= 85% of 255)
 *   - Latched E-stop until explicit "estop.reset"
 *
 * Status: Implemented; NOT tested on physical hardware in CI.
 */

#include <Arduino.h>

static const unsigned long BAUD_RATE = 115200UL;
static const unsigned long WATCHDOG_MS = 500UL;
static const uint8_t MAX_DUTY_RAW = 217; // 85% cap of 255

static char lineBuf[192];
static uint8_t lineLen = 0;
static unsigned long lastCmdMs = 0;
static bool estopLatched = false;

static const uint8_t PWM_PINS[] = { 3, 5, 6, 9, 10, 11 };

static void applySafeStop() {
  for (uint8_t i = 0; i < sizeof(PWM_PINS); i++) {
    analogWrite(PWM_PINS[i], 0);
  }
}

static bool extractInt(const char *s, const char *key, long *out) {
  const char *p = strstr(s, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == ':') p++;
  char *end = NULL;
  long v = strtol(p, &end, 10);
  if (end == p) return false;
  *out = v;
  return true;
}

static bool extractFloat(const char *s, const char *key, float *out) {
  const char *p = strstr(s, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == ':') p++;
  char *end = NULL;
  double v = strtod(p, &end);
  if (end == p) return false;
  *out = (float)v;
  return true;
}

static void replyOk(long id, const char *resultJson) {
  Serial.print(F("{\"id\":"));
  Serial.print(id);
  Serial.print(F(",\"ok\":true,\"result\":"));
  Serial.print(resultJson);
  Serial.println(F("}"));
}

static void replyErr(long id, const char *cat, const char *msg) {
  Serial.print(F("{\"id\":"));
  Serial.print(id);
  Serial.print(F(",\"ok\":false,\"category\":\""));
  Serial.print(cat);
  Serial.print(F("\",\"error\":\""));
  Serial.print(msg);
  Serial.println(F("\"}"));
}

static void handleLine(const char *line) {
  long id = 0;
  extractInt(line, "\"id\"", &id);
  lastCmdMs = millis();

  if (strstr(line, "\"op\":\"ping\"") || strstr(line, "\"op\": \"ping\"")) {
    replyOk(id, estopLatched ? "{\"board\":\"arduino-uno\",\"estop\":true}" : "{\"board\":\"arduino-uno\",\"estop\":false}");
  } else if (strstr(line, "\"op\":\"estop.reset\"")) {
    if (strstr(line, "\"confirm\":true") || strstr(line, "\"confirm\": true")) {
      estopLatched = false;
      replyOk(id, "true");
    } else {
      replyErr(id, "safety", "confirm=true required");
    }
  } else if (strstr(line, "\"op\":\"estop\"")) {
    estopLatched = true;
    applySafeStop();
    replyOk(id, "true");
  } else if (strstr(line, "\"op\":\"gpio.mode\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 19) {
      replyErr(id, "validation", "pin 0..19 required");
      return;
    }
    if (strstr(line, "\"input_pullup\"")) pinMode((uint8_t)pin, INPUT_PULLUP);
    else if (strstr(line, "\"input\"")) pinMode((uint8_t)pin, INPUT);
    else pinMode((uint8_t)pin, OUTPUT);
    replyOk(id, "true");
  } else if (strstr(line, "\"op\":\"gpio.write\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 19) {
      replyErr(id, "validation", "pin 0..19 required");
      return;
    }
    bool high = strstr(line, "\"value\":true") || strstr(line, "\"value\": true");
    if (estopLatched && high) {
      replyErr(id, "estop", "blocked by estop");
      return;
    }
    digitalWrite((uint8_t)pin, high ? HIGH : LOW);
    replyOk(id, "true");
  } else if (strstr(line, "\"op\":\"gpio.read\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 19) {
      replyErr(id, "validation", "pin 0..19 required");
      return;
    }
    replyOk(id, digitalRead((uint8_t)pin) == HIGH ? "true" : "false");
  } else if (strstr(line, "\"op\":\"analog.read\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 5) {
      replyErr(id, "validation", "ADC pin A0..A5 (0..5) required");
      return;
    }
    float norm = (float)analogRead((uint8_t)pin) / 1023.0f;
    char nb[16];
    dtostrf(norm, 1, 4, nb);
    replyOk(id, nb);
  } else if (strstr(line, "\"op\":\"pwm.duty\"")) {
    long pin = -1;
    float duty = 0.0f;
    if (!extractInt(line, "\"pin\"", &pin) || !extractFloat(line, "\"duty\"", &duty)) {
      replyErr(id, "validation", "pin and duty required");
      return;
    }
    if (estopLatched) {
      analogWrite((uint8_t)pin, 0);
      replyErr(id, "estop", "blocked by estop");
      return;
    }
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 0.85f) duty = 0.85f;
    uint8_t raw = (uint8_t)(duty * 255.0f);
    if (raw > MAX_DUTY_RAW) raw = MAX_DUTY_RAW;
    analogWrite((uint8_t)pin, raw);
    char nb[16];
    dtostrf(duty, 1, 4, nb);
    replyOk(id, nb);
  } else {
    replyErr(id, "unsupported", "unknown op");
  }
}

void setup() {
  Serial.begin(BAUD_RATE);
  applySafeStop();
  lastCmdMs = millis();
  Serial.println(F("{\"ready\":true,\"board\":\"arduino-uno\",\"protocol\":1}"));
}

void loop() {
  if (!estopLatched && (millis() - lastCmdMs) > WATCHDOG_MS) {
    estopLatched = true;
    applySafeStop();
  }
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;
      replyErr(0, "protocol", "line overflow");
    }
  }
}
