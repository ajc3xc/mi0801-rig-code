// PT100 sensor node v5 for the ESP32-S3 dev kit (v4 plus LED2 on GPIO 8). FreeRTOS tasks, so the display never waits for the Pi.
//
// Tasks:
//   sampleTask     priority 3, core 1  reads the MAX31865 once per second, keeps the steady window,
//                                      hands each sample to the comms loop through a queue
//   indicatorTask  priority 2, core 0  drives the RGB LED (solid or 1 Hz flash), pin 9 (steady flag,
//                                      or forced by the Pi) and LED2 on GPIO 8 (on or off, set by the Pi).
//                                      Only this task touches the LEDs.
//   buttonTask     priority 2, core 0  debounces BOOT; SHORT and LONG go to a queue
//   loop()         comms, priority 1   the only task that touches the USB serial port
//
// Sensor: MAX31865 via software SPI on CS 10, SDI 11, SDO 12, CLK 13. Breakout VIN on 3V3, GND on GND.
//   4-wire PT100 on RTD+ / F+ / RTD- / F-. Rref 430 ohm.
// BOOT button (GPIO 0), RGB LED (GPIO 48), pin-9 light (GPIO 9), LED2 (GPIO 8, external LED + resistor to GND).
//
// Serial protocol, 115200 baud, one command per line:
//   out: BOOT,<reset reason>                       on start and on HELLO
//        R,<time_ms>,<code>,<R_ohm>,<T_C>,<fault_hex>   once per second
//        BTN,<time_ms>,SHORT | LONG
//   in:  HELLO                                     prints BOOT again
//        LED <r> <g> <b>                           solid colour, each 0-255 (stops any flashing)
//        LED FLASH <r> <g> <b>                     flash that colour at 1 Hz
//        LED OFF
//        LED2 1 | LED2 0                           LED2 on or off; replies LED2_SET,<0|1>
//        EQ AUTO                                  pin 9 follows the steady flag (power-on default)
//        EQ 0 | EQ 1                               pin 9 forced off or on
//        STEADY <window_s> <limit_C>               steady window (5 to 600 s) and spread limit
//                                                  (default 60 s and 0.1 C)
//        SIM SHORT | SIM LONG                      test hook: acts as a button press

#include <Adafruit_MAX31865.h>
#include <Adafruit_NeoPixel.h>
#include "esp_system.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// Print only when the USB output buffer has room. Lines are dropped rather than blocking.
void say(const char* fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0 && n < (int)sizeof(buf) && Serial.availableForWrite() >= n) {
    Serial.write((const uint8_t*)buf, n);
  }
}

#define CS_PIN 10
#define SDI_PIN 11
#define SDO_PIN 12
#define CLK_PIN 13
#define RREF 430.0
#define RNOMINAL 100.0

#define BOOT_PIN 0
#define LED_PIN 48
#define EQ_PIN 9
#define LED2_PIN 8                 // second indicator, driven only from loop() (comms task)

#define SAMPLE_MS 1000
#define DEBOUNCE_MS 50UL
#define LONG_MS 3000UL
#define RING_MAX 600
#define WINDOW_MIN 5
#define WINDOW_MAX 600

Adafruit_MAX31865 thermo(CS_PIN, SDI_PIN, SDO_PIN, CLK_PIN);
Adafruit_NeoPixel pixel(1, LED_PIN, NEO_GRB + NEO_KHZ800);

struct Sample {
  uint32_t t_ms;
  uint16_t code;
  float R;
  float T;
  uint8_t fault;
};

struct LedCmd {
  uint8_t r, g, b;
  bool flash;
};

enum EqMode { EQ_AUTO, EQ_FORCE_OFF, EQ_FORCE_ON };

// Shared state. stateMux guards everything below it.
SemaphoreHandle_t stateMux;
QueueHandle_t sampleQ;          // Sample, from sampleTask to the comms loop
QueueHandle_t btnQ;             // char 'S' or 'L', from buttonTask (and SIM) to the comms loop

float ring[RING_MAX];           // last temperatures for the steady test
int ringHead = 0;               // next write position
int ringCount = 0;              // samples stored, capped at RING_MAX
int windowS = 60;               // steady window, samples (1 per second)
float limitC = 0.1f;            // steady spread limit
bool steadyFlag = false;        // true when the window is full and its spread is under the limit
EqMode eqMode = EQ_AUTO;
LedCmd ledShared = {0, 0, 0, false};
bool ledChanged = true;
bool led2Want = false;          // LED2 (GPIO 8) on or off, set by the Pi with LED2 1 / LED2 0

// Called with stateMux held.
void ringPush(float T) {
  ring[ringHead] = T;
  ringHead = (ringHead + 1) % RING_MAX;
  if (ringCount < RING_MAX) ringCount++;
}

// Called with stateMux held. True when the window is at least 95 % full and its spread is under the limit.
bool steadyNow() {
  int have = ringCount < windowS ? ringCount : windowS;
  if (have < (int)(0.95f * windowS)) return false;
  float mn = 1e9f, mx = -1e9f;
  for (int k = 0; k < have; k++) {
    int idx = (ringHead - 1 - k + RING_MAX) % RING_MAX;
    if (ring[idx] < mn) mn = ring[idx];
    if (ring[idx] > mx) mx = ring[idx];
  }
  return (mx - mn) < limitC;
}

const char* resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default: return "OTHER";
  }
}

// ---------- tasks ----------

void sampleTask(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_MS));
    Sample s;
    s.t_ms = millis();
    s.code = thermo.readRTD();
    s.R = RREF * s.code / 32768.0;
    s.T = thermo.temperature(RNOMINAL, RREF);
    s.fault = thermo.readFault();
    if (s.fault) thermo.clearFault();

    xSemaphoreTake(stateMux, portMAX_DELAY);
    ringPush(s.T);
    steadyFlag = steadyNow();
    xSemaphoreGive(stateMux);

    xQueueSend(sampleQ, &s, 0);     // never block sampling; drop if the comms loop is behind
  }
}

void indicatorTask(void*) {
  LedCmd cur = {0, 0, 0, false};
  bool flashOn = true;
  TickType_t lastToggle = xTaskGetTickCount();
  for (;;) {
    xSemaphoreTake(stateMux, portMAX_DELAY);
    bool changed = ledChanged;
    if (changed) {
      cur = ledShared;
      ledChanged = false;
    }
    bool steady = steadyFlag;
    EqMode eq = eqMode;
    bool led2 = led2Want;
    xSemaphoreGive(stateMux);

    // pin 9: automatic (steady flag) unless the Pi forced it
    bool pin = (eq == EQ_FORCE_ON) || (eq == EQ_AUTO && steady);
    digitalWrite(EQ_PIN, pin ? HIGH : LOW);

    // LED2 on GPIO 8: follows the Pi's flag, written every cycle so it can never get stuck
    digitalWrite(LED2_PIN, led2 ? HIGH : LOW);

    // RGB LED: solid, or 1 Hz flash (500 ms on, 500 ms off)
    TickType_t now = xTaskGetTickCount();
    if (changed) {
      flashOn = true;
      lastToggle = now;
      pixel.setPixelColor(0, pixel.Color(cur.r, cur.g, cur.b));
      pixel.show();
    } else if (cur.flash && (now - lastToggle) >= pdMS_TO_TICKS(500)) {
      flashOn = !flashOn;
      lastToggle = now;
      pixel.setPixelColor(0, flashOn ? pixel.Color(cur.r, cur.g, cur.b) : 0);
      pixel.show();
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void buttonTask(void*) {
  bool btnPrev = HIGH;
  unsigned long pressStart = 0;
  bool longSent = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(20));
    bool btn = digitalRead(BOOT_PIN);
    if (btnPrev == HIGH && btn == LOW) {
      pressStart = millis();
      longSent = false;
    }
    if (btn == LOW && !longSent && millis() - pressStart >= LONG_MS) {
      longSent = true;
      char e = 'L';
      xQueueSend(btnQ, &e, 0);
    }
    if (btnPrev == LOW && btn == HIGH) {
      if (!longSent && millis() - pressStart >= DEBOUNCE_MS) {
        char e = 'S';
        xQueueSend(btnQ, &e, 0);
      }
    }
    btnPrev = btn;
  }
}

// ---------- comms (loop) ----------

void setLed(uint8_t r, uint8_t g, uint8_t b, bool flash) {
  xSemaphoreTake(stateMux, portMAX_DELAY);
  ledShared.r = r;
  ledShared.g = g;
  ledShared.b = b;
  ledShared.flash = flash;
  ledChanged = true;
  xSemaphoreGive(stateMux);
}

void handleCommand(const String& line) {
  if (line == "HELLO") {
    say("BOOT,%s\n", resetReason());
  } else if (line.startsWith("LED FLASH ")) {
    int r = 0, g = 0, b = 0;
    sscanf(line.c_str(), "LED FLASH %d %d %d", &r, &g, &b);
    setLed(r, g, b, true);
  } else if (line == "LED OFF") {
    setLed(0, 0, 0, false);
  } else if (line == "LED2 1" || line == "LED2 0") {
    bool on = (line == "LED2 1");
    xSemaphoreTake(stateMux, portMAX_DELAY);
    led2Want = on;                  // indicatorTask applies it within 50 ms
    xSemaphoreGive(stateMux);
    say("LED2_SET,%d\n", on ? 1 : 0);
  } else if (line.startsWith("LED ")) {
    int r = 0, g = 0, b = 0;
    sscanf(line.c_str(), "LED %d %d %d", &r, &g, &b);
    setLed(r, g, b, false);
  } else if (line == "EQ AUTO") {
    xSemaphoreTake(stateMux, portMAX_DELAY);
    eqMode = EQ_AUTO;
    xSemaphoreGive(stateMux);
  } else if (line == "EQ 0") {
    xSemaphoreTake(stateMux, portMAX_DELAY);
    eqMode = EQ_FORCE_OFF;
    xSemaphoreGive(stateMux);
  } else if (line == "EQ 1") {
    xSemaphoreTake(stateMux, portMAX_DELAY);
    eqMode = EQ_FORCE_ON;
    xSemaphoreGive(stateMux);
  } else if (line.startsWith("STEADY ")) {
    int w = 60;
    float l = 0.1f;
    if (sscanf(line.c_str(), "STEADY %d %f", &w, &l) == 2) {
      if (w < WINDOW_MIN) w = WINDOW_MIN;
      if (w > WINDOW_MAX) w = WINDOW_MAX;
      xSemaphoreTake(stateMux, portMAX_DELAY);
      windowS = w;
      limitC = l;
      ringCount = 0;                // start the new window fresh
      steadyFlag = false;
      xSemaphoreGive(stateMux);
      say("STEADY_SET,%d,%.3f\n", w, l);
    }
  } else if (line == "SIM SHORT") {
    char e = 'S';
    xQueueSend(btnQ, &e, 0);
  } else if (line == "SIM LONG") {
    char e = 'L';
    xQueueSend(btnQ, &e, 0);
  }
}

String cmd;

void readCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      cmd.trim();
      if (cmd.length()) handleCommand(cmd);
      cmd = "";
    } else if (c != '\r') {
      cmd += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  pinMode(BOOT_PIN, INPUT_PULLUP);
  pinMode(EQ_PIN, OUTPUT);
  digitalWrite(EQ_PIN, LOW);
  pinMode(LED2_PIN, OUTPUT);
  digitalWrite(LED2_PIN, LOW);
  pixel.begin();
  pixel.setBrightness(80);
  pixel.clear();
  pixel.show();                     // LED off until the Pi sends a colour
  if (!thermo.begin(MAX31865_4WIRE)) {
    Serial.println("# MAX31865 begin failed: check SPI wiring");
  }

  stateMux = xSemaphoreCreateMutex();
  sampleQ = xQueueCreate(8, sizeof(Sample));
  btnQ = xQueueCreate(8, sizeof(char));

  xTaskCreatePinnedToCore(sampleTask, "sample", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(indicatorTask, "indicator", 3072, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(buttonTask, "button", 2048, NULL, 2, NULL, 0);

  say("BOOT,%s\n", resetReason());
}

void loop() {
  readCommands();

  Sample s;
  while (xQueueReceive(sampleQ, &s, 0) == pdTRUE) {
    say("R,%lu,%u,%.3f,%.3f,%02X\n", (unsigned long)s.t_ms, s.code, s.R, s.T, s.fault);
  }

  char e;
  while (xQueueReceive(btnQ, &e, 0) == pdTRUE) {
    say("BTN,%lu,%s\n", (unsigned long)millis(), e == 'L' ? "LONG" : "SHORT");
  }

  delay(5);
}
