// =====================================================================
// Module firmware (one per actuated module, a1..c3)
//
// Features:
//   - Hall-referenced positioning: the module can move to any opening
//     between 0 % (closed, Hall home) and 100 % (full open). Position is
//     estimated from drive time measured from the Hall reference, and the
//     estimate is reset to 0 every time the module re-homes.
//   - Soft start / soft stop: PWM is ramped up and down.
//   - Stall / missing-Hall protection: homing has a timeout; opening checks
//     that the magnet actually leaves the Hall sensor. Either failure stops
//     the motor and latches motorFault until a new close (mode 1) command.
//   - Staged actuation in microphone mode: each module waits its own
//     startDelayMs before starting a sound-triggered motion, so the
//     start-up current peaks of different modules do not coincide.
//     (Staging of commanded motions is done by the controller, main.ino.)
//
// main.ino and sub.ino share the ESP-NOW packet layout and must be built
// from the same release.
// =====================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include "driver/i2s.h"
#include "esp_idf_version.h"
#include <math.h>

// =====================================================
// Motor pins (Adafruit ESP32-S3 Feather mapping)
// =====================================================
// Adafruit HUZZAH32 ESP32 Feather mapping, as drawn in the wiring diagram:
// #define AIN1 14
// #define AIN2 27
// #define PWMA 21
// #define STBY 12
#define AIN1 5
#define AIN2 11
#define PWMA 8
#define STBY 12

// =====================================================
// Hall sensor (closed / home reference)
// =====================================================
// #define HALL_PIN 33
#define HALL_PIN 10
#define HALL_ACTIVE LOW

// =====================================================
// INMP441 microphone pins
// =====================================================
// #define I2S_WS      13
// #define I2S_SD      32
// #define I2S_SCK     15
#define I2S_WS      13   // LRCLK / WS
#define I2S_SD      6    // INMP441 DOUT
#define I2S_SCK     9    // BCLK / SCK
#define I2S_PORT    I2S_NUM_0

// =====================================================
// Motion parameters (overwritten by every packet from main.ino)
// =====================================================
int motorSpeed = 200;                 // cruise PWM duty, 0..255
unsigned long openDurationMs = 5000UL; // full-speed drive time for 0 % -> 100 %
unsigned long rampMs = 1500UL;        // soft-start / soft-stop ramp length
unsigned long startDelayMs = 0UL;     // staged-actuation slot (microphone mode)
float homeTimeoutFactor = 1.5;        // homing timeout = factor * openDurationMs + rampMs + 3 * APPROACH_MS
int micOpenPercent = 100;             // opening used by microphone mode

// Fixed motion constants
const int MIN_DUTY = 70;              // lowest duty that still turns the motor; tune on hardware
const unsigned long APPROACH_MS = 1500UL;     // near home, slow to MIN_DUTY for this much travel
const unsigned long HALL_RELEASE_MS = 3000UL; // magnet must leave the sensor within this time
const unsigned long MOTION_STEP_MS = 5UL;     // control-loop period during motion

// =====================================================
// Position state
// =====================================================
float positionFrac = 0.0;   // 0.0 = closed (Hall home), 1.0 = full open
bool positionKnown = false; // false until the first successful homing
bool motorFault = false;    // latched on stall / Hall fault; cleared by mode 1

// =====================================================
// Audio sampling
// =====================================================
#define SAMPLE_RATE     16000
#define BUFFER_SAMPLES  512

int32_t i2sBuffer[BUFFER_SAMPLES];

// =====================================================
// ESP-NOW packet (must match main.ino exactly)
// =====================================================
typedef struct struct_message {
  int mode;
  int motorSpeed;
  unsigned long openDurationMs;
  unsigned long calibrationTimeMs;
  float nearSpeechThreshold;
  int enterActiveFrames;
  int exitActiveFrames;
  int targetPercent;          // mode 4 target; mode 3 opening level
  unsigned long rampMs;
  unsigned long startDelayMs;
  float homeTimeoutFactor;
} struct_message;

struct_message incomingMessage;
struct_message receivedMessage;     // written only by the receive callback
volatile bool messageWaiting = false;
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

// =====================================================
// Control modes
// =====================================================
enum ControlMode {
  MODE_NONE = 0,
  MODE_CLOSE = 1,     // home to the Hall reference (also clears a fault)
  MODE_OPEN = 2,      // go to 100 %
  MODE_MIC = 3,       // sound-responsive: open to targetPercent / close
  MODE_POSITION = 4   // go to targetPercent (0..100)
};

int currentMode = MODE_NONE;

enum Direction {
  DIR_CLOSE = 0,
  DIR_OPEN = 1
};

// =====================================================
// Debug print timing
// =====================================================
const unsigned long PRINT_INTERVAL_MS = 200;
unsigned long lastPrintTime = 0;

// =====================================================
// Microphone calibration
// =====================================================
bool calibrating = false;
unsigned long calibStartTime = 0;
unsigned long calibrationTimeMs = 2000UL;

float baseline = 0.0;
const float BASELINE_ALPHA = 0.01;
const float STARTUP_BASELINE_ALPHA = 0.05;
float nearSpeechThreshold = 3.0;

bool nearSpeech = false;
int nearCount = 0;
int silentCount = 0;
const int NEAR_FRAMES_TO_TRIGGER = 6;
const int SILENT_FRAMES_TO_RESET = 6;
bool stableNearSpeech = false;

int speechCount = 0;
int silenceCount = 0;
int enterActiveFrames = 15;
int exitActiveFrames = 60;
bool speechActive = false;

// =====================================================
// Helpers
// =====================================================
bool hallTriggered() {
  return digitalRead(HALL_PIN) == HALL_ACTIVE;
}

int positionPercent() {
  return (int)roundf(positionFrac * 100.0f);
}

bool isClosed() {
  return positionKnown && positionFrac <= 0.001f;
}

void printPosition() {
  Serial.print("Position: ");
  if (positionKnown) {
    Serial.print(positionPercent());
    Serial.println(" %");
  } else {
    Serial.println("unknown (not homed)");
  }
}

// =====================================================
// Low-level motor drive
// =====================================================
void motorStop() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  ledcWrite(PWMA, 0);
}

// Forward closes the mechanism, reverse opens it.
void motorDrive(Direction dir, int duty) {
  duty = constrain(duty, 0, 255);
  if (dir == DIR_CLOSE) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }
  ledcWrite(PWMA, duty);
}

void enterFault(const char *reason) {
  motorStop();
  motorFault = true;
  positionKnown = false;
  Serial.print("!!! MOTOR FAULT: ");
  Serial.println(reason);
  Serial.println("!!! Motion disabled. Check the mechanism, then send mode 1 to re-home.");
}

// Speed fraction for a ramped move.
// up:   linear acceleration over rampMs.
// down: chosen so a linear deceleration over rampMs ends exactly at the
//       target: remaining = f^2 * rampMs / 2  ->  f = sqrt(2 * remaining / rampMs).
float rampFraction(unsigned long elapsedMs, float remainingEquivMs) {
  if (rampMs == 0) {
    return 1.0f;
  }
  float up = (float)elapsedMs / (float)rampMs;
  float down = sqrtf(2.0f * fmaxf(remainingEquivMs, 0.0f) / (float)rampMs);
  float f = fminf(1.0f, fminf(up, down));
  return f;
}

int fractionToDuty(float f) {
  int duty = (int)roundf(f * motorSpeed);
  if (duty < MIN_DUTY) {
    duty = MIN_DUTY;
  }
  if (duty > motorSpeed) {
    duty = motorSpeed;
  }
  return duty;
}

// Drive for a given amount of "full-speed-equivalent" time with soft start
// and soft stop. Travel is accounted as the integral of duty / motorSpeed
// over time. This is an open-loop approximation (motor speed is not exactly
// proportional to duty); the error is cleared at the next homing.
// Updates positionFrac. Returns false if a fault occurred.
bool driveTimed(Direction dir, float equivMs) {
  if (equivMs <= 0) {
    return true;
  }

  const bool startedAtHome = hallTriggered();
  const unsigned long start = millis();
  unsigned long last = start;
  float done = 0.0f;

  while (done < equivMs) {
    unsigned long now = millis();
    unsigned long dt = now - last;
    last = now;

    float f = rampFraction(now - start, equivMs - done);
    int duty = fractionToDuty(f);
    motorDrive(dir, duty);
    done += ((float)duty / (float)motorSpeed) * (float)dt;

    // Opening from home: the magnet must leave the sensor. If it does not,
    // the linkage is jammed or the motor is not turning.
    if (dir == DIR_OPEN && startedAtHome && hallTriggered() &&
        (now - start) > HALL_RELEASE_MS) {
      enterFault("Hall sensor did not release while opening (stall or jam)");
      return false;
    }

    // Closing to an intermediate position but reached home early:
    // stop and take the Hall reference.
    if (dir == DIR_CLOSE && hallTriggered()) {
      motorStop();
      positionFrac = 0.0f;
      positionKnown = true;
      Serial.println("Reached Hall reference while closing; position reset to 0 %");
      return true;
    }

    delay(MOTION_STEP_MS);
  }

  motorStop();

  float deltaFrac = done / (float)openDurationMs;
  if (dir == DIR_OPEN) {
    positionFrac += deltaFrac;
  } else {
    positionFrac -= deltaFrac;
  }
  positionFrac = constrain(positionFrac, 0.0f, 1.0f);
  return true;
}

// Close until the Hall sensor triggers. Soft start, cruise, then slow
// approach for the last APPROACH_MS of estimated travel. A timeout stops the
// motor and latches a fault if the Hall sensor is never reached.
bool driveHome() {
  if (hallTriggered()) {
    motorStop();
    positionFrac = 0.0f;
    positionKnown = true;
    return true;
  }

  // Allow full travel plus margin, the ramp, and the slow approach
  // (MIN_DUTY runs well below cruise speed).
  const unsigned long timeoutMs =
    (unsigned long)(homeTimeoutFactor * (float)openDurationMs) + rampMs + 3UL * APPROACH_MS;
  const float expectedEquivMs =
    positionKnown ? positionFrac * (float)openDurationMs : -1.0f;

  Serial.print("Homing (timeout ");
  Serial.print(timeoutMs);
  Serial.println(" ms)...");

  const unsigned long start = millis();
  unsigned long last = start;
  float done = 0.0f;

  while (!hallTriggered()) {
    unsigned long now = millis();
    unsigned long dt = now - last;
    last = now;

    if (now - start > timeoutMs) {
      enterFault("Hall sensor not reached before homing timeout (stall or sensor fault)");
      return false;
    }

    float f;
    if (expectedEquivMs >= 0.0f) {
      float remaining = expectedEquivMs - done;
      f = (remaining <= (float)APPROACH_MS) ? 0.0f  // slow approach
                                            : rampFraction(now - start, remaining - APPROACH_MS);
    } else {
      // Unknown start position: soft start, then cruise until the sensor.
      f = rampFraction(now - start, 1.0e9f);
    }
    int duty = fractionToDuty(f);
    motorDrive(DIR_CLOSE, duty);
    done += ((float)duty / (float)motorSpeed) * (float)dt;

    delay(MOTION_STEP_MS);
  }

  motorStop();
  positionFrac = 0.0f;
  positionKnown = true;
  Serial.println("Hall reference reached: position 0 %");
  return true;
}

// Move to an opening between 0 and 100 %. Homes first if the position is
// not known. 0 % always homes to the Hall sensor (re-referencing).
bool goToPercent(int percent) {
  if (motorFault) {
    Serial.println("Motion refused: motor fault latched. Send mode 1 to re-home.");
    return false;
  }

  percent = constrain(percent, 0, 100);

  if (percent == 0) {
    bool ok = driveHome();
    printPosition();
    return ok;
  }

  if (!positionKnown) {
    Serial.println("Position unknown: homing first");
    if (!driveHome()) {
      return false;
    }
  }

  float target = percent / 100.0f;
  float deltaEquivMs = (target - positionFrac) * (float)openDurationMs;

  if (fabsf(deltaEquivMs) < 50.0f) {
    Serial.println("Already at target");
    printPosition();
    return true;
  }

  Serial.print("Moving to ");
  Serial.print(percent);
  Serial.println(" %");

  bool ok = (deltaEquivMs > 0)
              ? driveTimed(DIR_OPEN, deltaEquivMs)
              : driveTimed(DIR_CLOSE, -deltaEquivMs);
  printPosition();
  return ok;
}

// =====================================================
// I2S microphone
// =====================================================
void setupI2S() {
  const i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
#if ESP_IDF_VERSION_MAJOR >= 4
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
#else
    .communication_format = I2S_COMM_FORMAT_I2S,
#endif
    .intr_alloc_flags = 0,
    .dma_buf_count = 4,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  const i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD
  };

  esp_err_t err = i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  if (err != ESP_OK) {
    Serial.printf("i2s_driver_install failed: %d\n", err);
    while (true) {
      delay(1000);
    }
  }

  err = i2s_set_pin(I2S_PORT, &pin_config);
  if (err != ESP_OK) {
    Serial.printf("i2s_set_pin failed: %d\n", err);
    while (true) {
      delay(1000);
    }
  }

  i2s_zero_dma_buffer(I2S_PORT);
}

float readRMS() {
  size_t bytesRead = 0;

  esp_err_t result = i2s_read(
    I2S_PORT,
    (void*)i2sBuffer,
    sizeof(i2sBuffer),
    &bytesRead,
    portMAX_DELAY
  );

  if (result != ESP_OK) {
    Serial.printf("i2s_read error: %d\n", result);
    return 0.0;
  }

  int samplesRead = bytesRead / sizeof(int32_t);
  if (samplesRead <= 0) {
    return 0.0;
  }

  long mean = 0;
  for (int i = 0; i < samplesRead; i++) {
    int32_t sample = i2sBuffer[i] >> 8;
    mean += sample / samplesRead;
  }

  double sumSquares = 0.0;
  for (int i = 0; i < samplesRead; i++) {
    int32_t sample = (i2sBuffer[i] >> 8) - mean;
    sumSquares += (double)sample * (double)sample;
  }

  return sqrt(sumSquares / samplesRead);
}

void updateStartupCalibration(float rms) {
  if (baseline == 0.0) {
    baseline = rms;
    return;
  }
  if (rms < 2.0 * baseline) {
    baseline = (1.0 - STARTUP_BASELINE_ALPHA) * baseline
             + STARTUP_BASELINE_ALPHA * rms;
  }
}

void updateBaseline(float rms, bool currentNearSpeech) {
  if (!currentNearSpeech && rms < 1.2 * baseline) {
    baseline = (1.0 - BASELINE_ALPHA) * baseline
             + BASELINE_ALPHA * rms;
  }
}

bool detectStableNearSpeech(float rms) {
  if (baseline <= 1.0) {
    return false;
  }

  float gain = rms / (baseline + 1e-6);
  nearSpeech = (gain > nearSpeechThreshold);
  updateBaseline(rms, nearSpeech);

  if (nearSpeech) {
    nearCount++;
    silentCount = 0;
  } else {
    silentCount++;
    nearCount = 0;
  }

  if (nearCount >= NEAR_FRAMES_TO_TRIGGER) {
    stableNearSpeech = true;
  }
  if (silentCount >= SILENT_FRAMES_TO_RESET) {
    stableNearSpeech = false;
  }
  return stableNearSpeech;
}

void updateSpeechActivity(bool stableNear) {
  if (stableNear) {
    speechCount++;
    silenceCount = 0;
  } else {
    silenceCount++;
    speechCount = 0;
  }

  if (!speechActive && speechCount >= enterActiveFrames) {
    speechActive = true;
  }
  if (speechActive && silenceCount >= exitActiveFrames) {
    speechActive = false;
  }
}

// Audio captured while the motor ran contains motor noise. Discard it and
// restart the short-term counters so the module does not react to itself.
void flushAudioAfterMotion() {
  i2s_zero_dma_buffer(I2S_PORT);
  nearCount = 0;
  silentCount = 0;
  stableNearSpeech = false;
}

void updateModuleStateByAudio() {
  if (motorFault) {
    return;
  }

  const bool wantOpen = speechActive;
  const bool atOpenTarget =
    positionKnown && abs(positionPercent() - micOpenPercent) <= 1;

  if (wantOpen && atOpenTarget) {
    return;
  }
  if (!wantOpen && isClosed()) {
    return;
  }

  Serial.println("----------------------------------------");
  Serial.print("Sound state change -> ");
  Serial.println(wantOpen ? "OPEN" : "CLOSED");
  Serial.println("----------------------------------------");

  // Staged actuation: wait this module's slot so start-up current peaks of
  // modules that heard the same sound do not coincide.
  if (startDelayMs > 0) {
    Serial.print("Staged start: waiting ");
    Serial.print(startDelayMs);
    Serial.println(" ms");
    delay(startDelayMs);
  }

  goToPercent(wantOpen ? micOpenPercent : 0);
  flushAudioAfterMotion();
}

void resetMicMode() {
  Serial.println("Mode 3: microphone mode");

  baseline = 0.0;
  nearSpeech = false;
  nearCount = 0;
  silentCount = 0;
  stableNearSpeech = false;
  speechCount = 0;
  silenceCount = 0;
  speechActive = false;

  calibrating = true;
  calibStartTime = millis();

  Serial.print("Background calibration for ");
  Serial.print(calibrationTimeMs);
  Serial.println(" ms");
}

// =====================================================
// ESP-NOW receive: copy only, act in loop()
// =====================================================
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(struct_message)) {
    return;
  }
  portENTER_CRITICAL(&rxMux);
  memcpy(&receivedMessage, data, sizeof(struct_message));
  messageWaiting = true;
  portEXIT_CRITICAL(&rxMux);
}

bool takeReceivedMessage(struct_message &out) {
  bool got = false;
  portENTER_CRITICAL(&rxMux);
  if (messageWaiting) {
    memcpy(&out, &receivedMessage, sizeof(struct_message));
    messageWaiting = false;
    got = true;
  }
  portEXIT_CRITICAL(&rxMux);
  return got;
}

void applyIncomingSettings(const struct_message &msg) {
  motorSpeed = constrain(msg.motorSpeed, MIN_DUTY, 255);
  openDurationMs = max(1000UL, msg.openDurationMs);
  calibrationTimeMs = msg.calibrationTimeMs;
  nearSpeechThreshold = msg.nearSpeechThreshold;
  enterActiveFrames = max(1, msg.enterActiveFrames);
  exitActiveFrames = max(1, msg.exitActiveFrames);
  rampMs = min(msg.rampMs, openDurationMs / 2);
  startDelayMs = msg.startDelayMs;
  homeTimeoutFactor = constrain(msg.homeTimeoutFactor, 1.1f, 3.0f);
  if (msg.mode == MODE_MIC) {
    micOpenPercent = constrain(msg.targetPercent, 1, 100);
  }

  Serial.print("Settings -> motorSpeed: ");
  Serial.print(motorSpeed);
  Serial.print(" | openDurationMs: ");
  Serial.print(openDurationMs);
  Serial.print(" | rampMs: ");
  Serial.print(rampMs);
  Serial.print(" | startDelayMs: ");
  Serial.print(startDelayMs);
  Serial.print(" | homeTimeoutFactor: ");
  Serial.print(homeTimeoutFactor, 2);
  Serial.print(" | threshold: ");
  Serial.print(nearSpeechThreshold, 2);
  Serial.print(" | enter/exit frames: ");
  Serial.print(enterActiveFrames);
  Serial.print("/");
  Serial.println(exitActiveFrames);
}

void applyMode(int mode, int targetPercent) {
  if (mode < MODE_CLOSE || mode > MODE_POSITION) {
    Serial.print("Unknown mode: ");
    Serial.println(mode);
    return;
  }

  currentMode = mode;
  calibrating = false;

  Serial.println();
  Serial.println("========================================");
  Serial.print("New mode: ");
  Serial.println(currentMode);
  Serial.println("========================================");

  if (mode == MODE_CLOSE) {
    if (motorFault) {
      Serial.println("Mode 1 clears the latched fault and retries homing");
      motorFault = false;
    }
    speechActive = false;
    goToPercent(0);
  } else if (mode == MODE_OPEN) {
    speechActive = true;
    goToPercent(100);
  } else if (mode == MODE_POSITION) {
    goToPercent(targetPercent);
  } else if (mode == MODE_MIC) {
    resetMicMode();
  }
}

// =====================================================
// Microphone mode loop
// =====================================================
void runMicMode() {
  unsigned long now = millis();

  if (calibrating) {
    float rms = readRMS();
    updateStartupCalibration(rms);

    if (millis() - lastPrintTime > PRINT_INTERVAL_MS) {
      Serial.print("[mic calib] RMS: ");
      Serial.print((int)rms);
      Serial.print(" | baseline: ");
      Serial.println((int)baseline);
      lastPrintTime = millis();
    }

    if (now - calibStartTime >= calibrationTimeMs) {
      calibrating = false;
      nearCount = 0;
      silentCount = 0;
      speechCount = 0;
      silenceCount = 0;
      stableNearSpeech = false;
      speechActive = false;

      Serial.print("Calibration done, baseline = ");
      Serial.println((int)baseline);
    }
    return;
  }

  float rms = readRMS();
  bool stableNear = detectStableNearSpeech(rms);
  updateSpeechActivity(stableNear);
  updateModuleStateByAudio();

  if (millis() - lastPrintTime > PRINT_INTERVAL_MS) {
    float gain = rms / (baseline + 1e-6);
    Serial.print("[mic] RMS: ");
    Serial.print((int)rms);
    Serial.print(" | baseline: ");
    Serial.print((int)baseline);
    Serial.print(" | gain: ");
    Serial.print(gain, 2);
    Serial.print(" | stableNear: ");
    Serial.print(stableNear ? "T" : "F");
    Serial.print(" | speech/silence: ");
    Serial.print(speechCount);
    Serial.print("/");
    Serial.print(silenceCount);
    Serial.print(" | active: ");
    Serial.print(speechActive ? "T" : "F");
    Serial.print(" | pos: ");
    Serial.print(positionKnown ? positionPercent() : -1);
    Serial.println(motorFault ? " % FAULT" : " %");
    lastPrintTime = millis();
  }

  delay(50);
}

// =====================================================
// Setup / loop
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(HALL_PIN, INPUT_PULLUP);
  digitalWrite(STBY, HIGH);

  ledcAttach(PWMA, 1000, 8);   // Arduino-ESP32 core 3.x
  motorStop();
  delay(200);

  setupI2S();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  Serial.println();
  Serial.println("=== ESP-NOW module ===");
  Serial.print("MAC address: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) {
      delay(1000);
    }
  }
  esp_now_register_recv_cb(onReceive);

  // No automatic motion at power-up. The position is
  // treated as unknown; the first open/position command homes first.
  motorStop();
  currentMode = MODE_NONE;
  if (hallTriggered()) {
    positionFrac = 0.0f;
    positionKnown = true;
  }
  printPosition();
  Serial.println("Mode 0: idle, waiting for commands (1 close, 2 open, 3 mic, 4 position)");
}

void loop() {
  if (takeReceivedMessage(incomingMessage)) {
    applyIncomingSettings(incomingMessage);
    applyMode(incomingMessage.mode, incomingMessage.targetPercent);
  }

  if (currentMode == MODE_MIC) {
    runMicMode();
  } else {
    delay(20);
  }
}
