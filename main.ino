// =====================================================================
// Controller firmware (central ESP32, serial -> ESP-NOW)
//
// Features:
//   - Position command:   "a1 4 50"  moves a1 to 50 % open
//                         "all 4 30" moves every module to 30 % open
//   - Staged actuation: motion commands (modes 1, 2, 4) are queued and
//     released so that
//       - at most maxConcurrentMotors modules are estimated to be moving,
//       - successive motor starts are at least minStartSpacingMs apart
//         (so soft-start current peaks never overlap),
//       - a module is not sent a new motion while its previous one is
//         estimated to be running.
//     Modules send no completion message, so "moving" is an estimate from
//     openDurationMs, rampMs and the last commanded position.
//     Microphone mode (3) is sent immediately; each module receives a
//     startDelayMs slot (index * micStageDelayMs) that it waits before any
//     sound-triggered motion.
//
// main.ino and sub.ino share the ESP-NOW packet layout and must be built
// from the same release.
// =====================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

typedef struct struct_message {
  int mode;
  int motorSpeed;
  unsigned long openDurationMs;
  unsigned long calibrationTimeMs;
  float nearSpeechThreshold;
  int enterActiveFrames;
  int exitActiveFrames;
  int targetPercent;
  unsigned long rampMs;
  unsigned long startDelayMs;
  float homeTimeoutFactor;
} struct_message;

struct_message outgoingMessage;

// =====================================================
// Parameters sent to every module
// =====================================================
int motorSpeed = 200;
unsigned long openDurationMs = 20000UL;   // full-speed time for 0 % -> 100 %
unsigned long calibrationTimeMs = 2000UL;
float nearSpeechThreshold = 1.5;
int enterActiveFrames = 15;
int exitActiveFrames = 500;
unsigned long rampMs = 1500UL;            // soft start / soft stop
float homeTimeoutFactor = 1.5;            // homing timeout multiplier
int micOpenPercent = 100;                 // opening used in microphone mode

// =====================================================
// Staged-actuation parameters (controller side)
// Set maxConcurrentMotors from the power budget:
//   floor((supply current - logic/margin) / measured running current per motor)
// =====================================================
int maxConcurrentMotors = 3;
unsigned long minStartSpacingMs = 1500UL;  // >= rampMs: one motor in its start-up transient at a time (power_budget.xlsx)
unsigned long micStageDelayMs = 500UL;    // per-module slot in microphone mode (module i waits i * this)

const char *moduleNames[] = {
  "a1", "a2", "a3",
  "b1", "b2", "b3",
  "c1", "c2", "c3"
};

uint8_t moduleAddresses[][6] = {
  {0x70, 0x04, 0x1D, 0xCD, 0x7F, 0x2C}, // a1
  {0x70, 0x04, 0x1D, 0xCE, 0x0C, 0xEC}, // a2
  {0x70, 0x04, 0x1D, 0xCD, 0xFD, 0x54}, // a3
  {0x70, 0x04, 0x1D, 0xCE, 0x00, 0x78}, // b1
  {0x70, 0x04, 0x1D, 0xCD, 0xFD, 0x6C}, // b2
  {0xB4, 0x8A, 0x0A, 0x57, 0x1A, 0x5C}, // b3
  {0xE0, 0x5A, 0x1B, 0x4C, 0x78, 0xD0}, // c1
  {0x40, 0x22, 0xD8, 0x7D, 0x24, 0x6C}, // c2
  {0xB4, 0x8A, 0x0A, 0x56, 0x40, 0x3C}  // c3
};

const int submoduleCount =
  sizeof(moduleAddresses) / sizeof(moduleAddresses[0]);
const int MAX_MODULES = 16;

// =====================================================
// Staging state
// =====================================================
unsigned long busyUntil[MAX_MODULES];   // estimated end of current motion (millis)
int lastTargetPercent[MAX_MODULES];     // -1 = unknown
unsigned long lastMotorStart = 0;
bool anyMotorStarted = false;

struct QueuedCommand {
  int moduleIndex;
  int mode;
  int targetPercent;
};

const int QUEUE_SIZE = 64;
QueuedCommand commandQueue[QUEUE_SIZE];
int queueCount = 0;

// =====================================================
// Messaging
// =====================================================
void fillOutgoingMessage(int mode, int targetPercent, unsigned long startDelay) {
  outgoingMessage.mode = mode;
  outgoingMessage.motorSpeed = motorSpeed;
  outgoingMessage.openDurationMs = openDurationMs;
  outgoingMessage.calibrationTimeMs = calibrationTimeMs;
  outgoingMessage.nearSpeechThreshold = nearSpeechThreshold;
  outgoingMessage.enterActiveFrames = enterActiveFrames;
  outgoingMessage.exitActiveFrames = exitActiveFrames;
  outgoingMessage.targetPercent = targetPercent;
  outgoingMessage.rampMs = rampMs;
  outgoingMessage.startDelayMs = startDelay;
  outgoingMessage.homeTimeoutFactor = homeTimeoutFactor;
}

void printSettings() {
  Serial.print("motorSpeed: ");
  Serial.print(motorSpeed);
  Serial.print(" | openDurationMs: ");
  Serial.print(openDurationMs);
  Serial.print(" | rampMs: ");
  Serial.print(rampMs);
  Serial.print(" | maxConcurrentMotors: ");
  Serial.print(maxConcurrentMotors);
  Serial.print(" | minStartSpacingMs: ");
  Serial.print(minStartSpacingMs);
  Serial.print(" | micStageDelayMs: ");
  Serial.print(micStageDelayMs);
  Serial.print(" | threshold: ");
  Serial.print(nearSpeechThreshold, 2);
  Serial.print(" | enter/exit frames: ");
  Serial.print(enterActiveFrames);
  Serial.print("/");
  Serial.println(exitActiveFrames);
}

void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.print("Delivery status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "success" : "failed");
}

bool sendToModule(int moduleIndex) {
  esp_err_t result = esp_now_send(
    moduleAddresses[moduleIndex],
    reinterpret_cast<uint8_t *>(&outgoingMessage),
    sizeof(outgoingMessage)
  );

  Serial.print("Mode ");
  Serial.print(outgoingMessage.mode);
  if (outgoingMessage.mode == 4) {
    Serial.print(" (");
    Serial.print(outgoingMessage.targetPercent);
    Serial.print(" %)");
  }
  Serial.print(" -> ");
  Serial.print(moduleNames[moduleIndex]);
  Serial.print(": ");

  if (result == ESP_OK) {
    Serial.println("queued");
  } else {
    Serial.print("failed, error code ");
    Serial.println(result);
  }
  delay(20);
  return result == ESP_OK;
}

// =====================================================
// Motion-time estimate (no feedback from modules)
// =====================================================
int targetForMode(int mode, int targetPercent) {
  if (mode == 1) return 0;
  if (mode == 2) return 100;
  return constrain(targetPercent, 0, 100);
}

unsigned long estimateMotionMs(int moduleIndex, int target) {
  int from = lastTargetPercent[moduleIndex];
  // Unknown start: assume a full homing plus the move.
  float travelFrac = (from < 0)
                       ? 1.0f + target / 100.0f
                       : fabsf((float)(target - from)) / 100.0f;
  // Cruise time plus ramp, with 25 % margin for slow approach / load.
  return (unsigned long)(1.25f * (travelFrac * (float)openDurationMs + (float)rampMs));
}

int countBusyModules(unsigned long now) {
  int busy = 0;
  for (int i = 0; i < submoduleCount; i++) {
    if ((long)(busyUntil[i] - now) > 0) busy++;
  }
  return busy;
}

bool moduleBusy(int moduleIndex, unsigned long now) {
  return (long)(busyUntil[moduleIndex] - now) > 0;
}

// =====================================================
// Queue
// =====================================================
bool enqueueMotion(int moduleIndex, int mode, int targetPercent) {
  if (queueCount >= QUEUE_SIZE) {
    Serial.println("Queue full, command dropped");
    return false;
  }
  commandQueue[queueCount].moduleIndex = moduleIndex;
  commandQueue[queueCount].mode = mode;
  commandQueue[queueCount].targetPercent = targetPercent;
  queueCount++;
  return true;
}

void removeQueued(int idx) {
  for (int i = idx; i < queueCount - 1; i++) {
    commandQueue[i] = commandQueue[i + 1];
  }
  queueCount--;
}

// Drop any queued motion for a module (used when it is put into mic mode).
void cancelQueuedFor(int moduleIndex) {
  for (int i = queueCount - 1; i >= 0; i--) {
    if (commandQueue[i].moduleIndex == moduleIndex) {
      removeQueued(i);
    }
  }
}

// Release at most one queued motion per call, respecting the limits.
// Commands for the same module keep their order.
void serviceQueue() {
  if (queueCount == 0) return;

  unsigned long now = millis();
  if (anyMotorStarted && (now - lastMotorStart) < minStartSpacingMs) return;
  if (countBusyModules(now) >= maxConcurrentMotors) return;

  bool seen[MAX_MODULES] = {false};
  for (int i = 0; i < queueCount; i++) {
    int m = commandQueue[i].moduleIndex;
    if (seen[m]) continue;          // an earlier command for m is still waiting
    seen[m] = true;
    if (moduleBusy(m, now)) continue;

    QueuedCommand cmd = commandQueue[i];
    int target = targetForMode(cmd.mode, cmd.targetPercent);

    fillOutgoingMessage(cmd.mode, target, 0);
    sendToModule(m);

    busyUntil[m] = now + estimateMotionMs(m, target);
    lastTargetPercent[m] = target;
    lastMotorStart = now;
    anyMotorStarted = true;
    removeQueued(i);
    return;
  }
}

void sendMicMode(int moduleIndex, int slot) {
  cancelQueuedFor(moduleIndex);
  fillOutgoingMessage(3, micOpenPercent, (unsigned long)slot * micStageDelayMs);
  sendToModule(moduleIndex);
  lastTargetPercent[moduleIndex] = -1;  // position now follows sound
  busyUntil[moduleIndex] = millis();
}

// =====================================================
// Serial command parsing
// =====================================================
int findModuleIndex(const String &name) {
  for (int i = 0; i < submoduleCount; i++) {
    if (name.equalsIgnoreCase(moduleNames[i])) return i;
  }
  return -1;
}

void printSerialHelp() {
  Serial.println();
  Serial.println("=== Serial commands ===");
  Serial.println("Single:   a1 2");
  Serial.println("Position: a1 4 50      (move a1 to 50 % open)");
  Serial.println("All:      all 3   /   all 4 30");
  Serial.println("Batch:    a1 2; b2 1; c3 4 60; a3 3");
  Serial.println("Other:    status   clear   help");
  Serial.println();
  Serial.println("Mode 1 = close (home to Hall sensor, clears a module fault)");
  Serial.println("Mode 2 = open (100 %)");
  Serial.println("Mode 3 = microphone listening");
  Serial.println("Mode 4 = go to position, 0..100 %");
  Serial.println("Motion commands are staged; see 'status'.");
  Serial.println("Shortcuts 1, 2, and 3 control all modules.");
  Serial.println("Set the Serial Monitor line ending to Newline.");
  Serial.println();
}

void printStatus() {
  unsigned long now = millis();
  Serial.print("Queued motions: ");
  Serial.print(queueCount);
  Serial.print(" | estimated moving: ");
  Serial.println(countBusyModules(now));
  for (int i = 0; i < submoduleCount; i++) {
    Serial.print("  ");
    Serial.print(moduleNames[i]);
    Serial.print(": last target ");
    if (lastTargetPercent[i] < 0) Serial.print("unknown");
    else { Serial.print(lastTargetPercent[i]); Serial.print(" %"); }
    if (moduleBusy(i, now)) {
      Serial.print(" | moving, ~");
      Serial.print((busyUntil[i] - now) / 1000);
      Serial.print(" s left");
    }
    Serial.println();
  }
  printSettings();
}

// Dispatch one mode to one module (or all, if moduleIndex < 0).
bool dispatch(int moduleIndex, int mode, int targetPercent) {
  if (mode == 3) {
    if (moduleIndex < 0) {
      for (int i = 0; i < submoduleCount; i++) sendMicMode(i, i);
    } else {
      sendMicMode(moduleIndex, moduleIndex);
    }
    return true;
  }

  bool ok = true;
  if (moduleIndex < 0) {
    for (int i = 0; i < submoduleCount; i++) {
      ok = enqueueMotion(i, mode, targetPercent) && ok;
    }
  } else {
    ok = enqueueMotion(moduleIndex, mode, targetPercent);
  }
  return ok;
}

bool processOneCommand(String command) {
  command.trim();
  if (command.length() == 0) return true;

  if (command.equalsIgnoreCase("help")) {
    printSerialHelp();
    return true;
  }
  if (command.equalsIgnoreCase("status")) {
    printStatus();
    return true;
  }
  if (command.equalsIgnoreCase("clear")) {
    queueCount = 0;
    Serial.println("Queue cleared (motions already sent are not stopped)");
    return true;
  }

  if (command.length() == 1 && command.charAt(0) >= '1' && command.charAt(0) <= '3') {
    return dispatch(-1, command.charAt(0) - '0', 0);
  }

  // target mode [percent]
  int sp1 = command.indexOf(' ');
  if (sp1 < 0) {
    Serial.print("Invalid command: ");
    Serial.println(command);
    return false;
  }
  String target = command.substring(0, sp1);
  String rest = command.substring(sp1 + 1);
  rest.trim();

  String modeText = rest;
  String percentText = "";
  int sp2 = rest.indexOf(' ');
  if (sp2 >= 0) {
    modeText = rest.substring(0, sp2);
    percentText = rest.substring(sp2 + 1);
    percentText.trim();
  }
  target.trim();
  modeText.trim();

  if (modeText.length() != 1 || modeText.charAt(0) < '1' || modeText.charAt(0) > '4') {
    Serial.print("Invalid mode in command: ");
    Serial.println(command);
    return false;
  }
  int mode = modeText.charAt(0) - '0';

  int percent = 0;
  if (mode == 4) {
    if (percentText.length() == 0) {
      Serial.print("Mode 4 needs a percentage, e.g. a1 4 50: ");
      Serial.println(command);
      return false;
    }
    percent = percentText.toInt();
    if (percent < 0 || percent > 100 || (percent == 0 && percentText != "0")) {
      Serial.print("Percentage must be 0..100: ");
      Serial.println(command);
      return false;
    }
  } else if (percentText.length() > 0) {
    Serial.print("Only mode 4 takes a percentage: ");
    Serial.println(command);
    return false;
  }

  if (target.equalsIgnoreCase("all")) {
    return dispatch(-1, mode, percent);
  }

  int moduleIndex = findModuleIndex(target);
  if (moduleIndex < 0) {
    Serial.print("Unknown module in command: ");
    Serial.println(command);
    return false;
  }
  return dispatch(moduleIndex, mode, percent);
}

void processCommandLine(String commandLine) {
  commandLine.trim();
  if (commandLine.length() == 0) return;

  Serial.println("Executing command line...");

  int startIndex = 0;
  int commandNumber = 0;
  int successCount = 0;

  while (startIndex <= (int)commandLine.length()) {
    int separatorIndex = commandLine.indexOf(';', startIndex);
    String command;
    if (separatorIndex < 0) {
      command = commandLine.substring(startIndex);
      startIndex = commandLine.length() + 1;
    } else {
      command = commandLine.substring(startIndex, separatorIndex);
      startIndex = separatorIndex + 1;
    }
    command.trim();
    if (command.length() == 0) continue;

    commandNumber++;
    Serial.print("[");
    Serial.print(commandNumber);
    Serial.print("] ");
    Serial.println(command);

    if (processOneCommand(command)) successCount++;
  }

  Serial.print("Finished: ");
  Serial.print(successCount);
  Serial.print("/");
  Serial.print(commandNumber);
  Serial.print(" commands accepted, ");
  Serial.print(queueCount);
  Serial.println(" motion(s) waiting in the staging queue.");
}

// =====================================================
// Setup / loop
// =====================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(100);
  delay(1000);

  for (int i = 0; i < MAX_MODULES; i++) {
    busyUntil[i] = 0;
    lastTargetPercent[i] = -1;
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  Serial.println();
  Serial.println("=== ESP-NOW controller ===");
  Serial.print("Controller MAC address: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed.");
    while (true) delay(1000);
  }
  esp_now_register_send_cb(onSent);

  for (int i = 0; i < submoduleCount; i++) {
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, moduleAddresses[i], 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    esp_err_t result = esp_now_add_peer(&peerInfo);
    if (result != ESP_OK && result != ESP_ERR_ESPNOW_EXIST) {
      Serial.print("Failed to add peer ");
      Serial.print(moduleNames[i]);
      Serial.print(", error code ");
      Serial.println(result);
      while (true) delay(1000);
    }
  }

  Serial.println("Controller ready.");
  printSerialHelp();
  printSettings();
}

void loop() {
  if (Serial.available() > 0) {
    String commandLine = Serial.readStringUntil('\n');
    processCommandLine(commandLine);
  }
  serviceQueue();
}
