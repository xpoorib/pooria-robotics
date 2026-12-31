/*
 * esp32_bridge.ino - POORIA Robotics companion firmware for ESP32 DevKit v1.
 *
 * NOTE: This is C++ Arduino/ESP32 companion firmware speaking a subset of the
 * POORIA Robotics JSON-lines protocol v1 over USB Serial (115200 8N1).
 * There is no Wi-Fi TCP listener or host serial RPC adapter in this sketch.
 * POORIA itself does NOT execute natively on ESP32 MCUs.
 *
 * Safety:
 *   - Watchdog stops all outputs if idle > WATCHDOG_MS
 *   - Hard PWM duty cap (MAX_DUTY = 0.85)
 *   - Latched E-stop until explicit "estop.reset" with confirm=true
 *
 * Status: Implemented; NOT tested on physical hardware in CI.
 */

#include <Arduino.h>

static const unsigned long BAUD_RATE = 115200UL;
static const unsigned long WATCHDOG_MS = 1000UL;
static const float MAX_DUTY = 0.85f;
static const int PWM_FREQ_HZ = 5000;
static const int PWM_RES_BITS = 8;

static char lineBuf[256];
static size_t lineLen = 0;
static unsigned long lastCmdMs = 0;
static bool estopLatched = false;

static void safeStopOutputs() {
  for (int ch = 0; ch < 8; ch++) {
    ledcWrite(ch, 0);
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
  Serial.printf("{\"id\":%ld,\"ok\":true,\"result\":%s}\n", id, resultJson);
}

static void replyErr(long id, const char *cat, const char *msg) {
  Serial.printf("{\"id\":%ld,\"ok\":false,\"category\":\"%s\",\"error\":\"%s\"}\n", id, cat, msg);
}

static void handleLine(const char *line) {
  long id = 0;
  extractInt(line, "\"id\"", &id);
  lastCmdMs = millis();

  if (strstr(line, "\"op\":\"ping\"")) {
    replyOk(id, estopLatched ? "{\"board\":\"esp32-devkit\",\"estop\":true}" : "{\"board\":\"esp32-devkit\",\"estop\":false}");
  } else if (strstr(line, "\"op\":\"estop.reset\"")) {
    if (strstr(line, "\"confirm\":true")) {
      estopLatched = false;
      replyOk(id, "true");
    } else {
      replyErr(id, "safety", "confirm=true required");
    }
  } else if (strstr(line, "\"op\":\"estop\"")) {
    estopLatched = true;
    safeStopOutputs();
    replyOk(id, "true");
  } else if (strstr(line, "\"op\":\"gpio.mode\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 39) {
      replyErr(id, "validation", "pin 0..39 required");
      return;
    }
    if (strstr(line, "\"input_pullup\"")) pinMode((uint8_t)pin, INPUT_PULLUP);
    else if (strstr(line, "\"input\"")) pinMode((uint8_t)pin, INPUT);
    else pinMode((uint8_t)pin, OUTPUT);
    replyOk(id, "true");
  } else if (strstr(line, "\"op\":\"gpio.write\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 39) {
      replyErr(id, "validation", "pin 0..39 required");
      return;
    }
    bool high = strstr(line, "\"value\":true") != NULL;
    if (estopLatched && high) {
      replyErr(id, "estop", "blocked by estop");
      return;
    }
    digitalWrite((uint8_t)pin, high ? HIGH : LOW);
    replyOk(id, "true");
  } else if (strstr(line, "\"op\":\"gpio.read\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 39) {
      replyErr(id, "validation", "pin 0..39 required");
      return;
    }
    replyOk(id, digitalRead((uint8_t)pin) == HIGH ? "true" : "false");
  } else if (strstr(line, "\"op\":\"analog.read\"")) {
    long pin = -1;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 32 || pin > 39) {
      replyErr(id, "validation", "use ADC1 pin 32..39");
      return;
    }
    float norm = (float)analogRead((uint8_t)pin) / 4095.0f;
    char nb[16];
    snprintf(nb, sizeof nb, "%.4f", norm);
    replyOk(id, nb);
  } else if (strstr(line, "\"op\":\"pwm.open\"")) {
    long pin = -1, freq = PWM_FREQ_HZ;
    if (!extractInt(line, "\"pin\"", &pin) || pin < 0 || pin > 33) {
      replyErr(id, "validation", "valid PWM pin required");
      return;
    }
    extractInt(line, "\"freq_hz\"", &freq);
    int ch = (int)(pin % 8);
    ledcSetup(ch, (uint32_t)freq, PWM_RES_BITS);
    ledcAttachPin((uint8_t)pin, ch);
    ledcWrite(ch, 0);
    replyOk(id, "true");
  } else if (strstr(line, "\"op\":\"pwm.duty\"")) {
    long pin = -1;
    float duty = 0.0f;
    if (!extractInt(line, "\"pin\"", &pin) || !extractFloat(line, "\"duty\"", &duty)) {
      replyErr(id, "validation", "pin and duty required");
      return;
    }
    int ch = (int)(pin % 8);
    if (estopLatched) {
      ledcWrite(ch, 0);
      replyErr(id, "estop", "blocked by estop");
      return;
    }
    if (duty < 0.0f) duty = 0.0f;
    if (duty > MAX_DUTY) duty = MAX_DUTY;
    ledcWrite(ch, (uint32_t)(duty * 255.0f));
    char nb[16];
    snprintf(nb, sizeof nb, "%.4f", duty);
    replyOk(id, nb);
  } else {
    replyErr(id, "unsupported", "unknown op");
  }
}

void setup() {
  Serial.begin(BAUD_RATE);
  for (int ch = 0; ch < 8; ch++) {
    ledcSetup(ch, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcWrite(ch, 0);
  }
  lastCmdMs = millis();
  Serial.println("{\"ready\":true,\"board\":\"esp32-devkit\",\"protocol\":1}");
}

void loop() {
  if (!estopLatched && (millis() - lastCmdMs) > WATCHDOG_MS) {
    estopLatched = true;
    safeStopOutputs();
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
