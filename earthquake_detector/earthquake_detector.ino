/*
 * Earthquake detector - ESP32
 *
 * Sensors:
 *   GY-87  (MPU6050 accelerometer, I2C @ 0x68) - measures ground acceleration
 *   SW-420 (vibration switch, digital out)     - counts shake pulses
 *   MQ-2   (smoke/gas module, analog out)       - independently detects smoke
 *
 * Output:
 *   DFPlayer Mini (UART2) - loops SD file 1 (0001.mp3) for an earthquake alarm and
 *                           SD file 2 (0002.mp3) for a smoke alarm until stopped.
 *   Buzzer module - repeating beep pattern while alarm is active.
 *
 * Input:
 *   Stop button (to GND) - clears the alarm and re-arms the detector.
 *
 * Detection uses a short-term / long-term average (STA/LTA) ratio on the
 * accelerometer, which is the standard way seismographs separate a real event
 * from slow drift, combined with an SW-420 pulse-rate check. Sustained danger
 * windows can also vote directly, but all evidence must persist long enough to
 * reject a single bump, door slam, or brief handling event.
 */

#include <Wire.h>

// ---------------------------------------------------------------- pin map ---
constexpr uint8_t PIN_SDA       = 21;  // GY-87 SDA
constexpr uint8_t PIN_SCL       = 22;  // GY-87 SCL
constexpr uint8_t PIN_SW420     = 4;   // SW-420 DO
constexpr uint8_t PIN_DF_RX     = 16;  // ESP32 RX  <- DFPlayer TX
constexpr uint8_t PIN_DF_TX     = 17;  // ESP32 TX  -> 1k -> DFPlayer RX
constexpr uint8_t PIN_STOP      = 15;  // stop/reset button -> GND
constexpr uint8_t PIN_LED       = 2;   // blinks until ready, solid during alarm
constexpr uint8_t PIN_BUZZER    = 18;  // buzzer module IN
constexpr uint8_t PIN_SMOKE     = 34;  // MQ-2 DO or AO through 10k/15k divider

// true  = MQ-2 DO wired: digital, active LOW, trip point set by the module pot.
// false = MQ-2 AO wired: analog mV with learned clean-air baseline.
constexpr bool SMOKE_USE_DO = true;

// ------------------------------------------------------------ MPU6050 regs --
constexpr uint8_t MPU_ADDR         = 0x68;
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;
constexpr uint8_t ACCEL_CONFIG_VALUE = 0x08;    // +/-4g range
constexpr float   ACCEL_LSB_PER_G    = 8192.0f;
constexpr int32_t ACCEL_CLIP_RAW     = 32500;   // near int16 rail

// -------------------------------------------------------------- tuning -----
constexpr uint32_t SAMPLE_INTERVAL_MS = 10;    // 100 Hz accelerometer sampling
constexpr uint32_t WARMUP_MS          = 3000;  // settle time before arming
constexpr uint16_t MPU_GOOD_READS_TO_ARM = 20;
constexpr uint8_t  MPU_FAILURES_TO_FAULT = 5;
constexpr uint32_t MPU_RETRY_MS           = 2000;
constexpr uint8_t  MPU_QUALITY_SLOTS      = 10;
constexpr uint32_t MPU_QUALITY_SLOT_MS    = 100;

// MQ-2 analog smoke input. The module heater needs time to stabilize after
// power-up. GPIO34 is ADC1 and input-only, which is ideal for this signal.
// The values below are measured at GPIO34, after the required 10k/15k divider.
constexpr uint32_t SMOKE_SAMPLE_INTERVAL_MS = 100;
constexpr uint32_t SMOKE_WARMUP_MS          = 20000;
constexpr uint32_t SMOKE_CONFIRM_MS         = 3000;
constexpr uint16_t SMOKE_ABSOLUTE_MV        = 1600;
constexpr uint16_t SMOKE_RISE_MV            = 300;
constexpr uint16_t SMOKE_CLEAR_HYSTERESIS_MV = 100;
constexpr uint16_t SMOKE_MIN_MARGIN_MV      = 200;  // threshold floor above baseline
constexpr uint16_t SMOKE_DO_LOW_MV          = 1000; // DO mode: below this = smoke
constexpr uint16_t SMOKE_MIN_VALID_MV       = 50;
constexpr float SMOKE_WARMUP_BASELINE_ALPHA = 0.02f;
constexpr float SMOKE_CLEAN_BASELINE_ALPHA  = 0.0005f;

// Baseline (gravity vector) tracker. Slow enough that a quake cannot be
// absorbed into it, fast enough to follow a permanent re-mounting/tilt.
constexpr float ALPHA_BASELINE = 0.002f;

// While warming up, chase the gravity vector ~25x faster so the baseline is
// already correct by the time the detector arms. Without this the slow alpha
// needs ~15 s to converge and the first samples read as a huge fake event.
constexpr float ALPHA_BASELINE_FAST = 0.05f;

// The MPU6050 returns stale data for a few ms after wake-up. Throw those away
// rather than seeding the baseline from them.
constexpr uint16_t SETTLE_SAMPLES = 20;

constexpr float ALPHA_STA = 0.25f;   // ~40 ms window
constexpr float ALPHA_LTA = 0.005f;  // ~2 s window
constexpr float LTA_FLOOR = 0.002f;  // g, stops ratio blowing up when still

constexpr float STA_MIN_G   = 0.045f;  // absolute floor: below this, ignore
constexpr float STA_LTA_MIN = 4.0f;    // ratio that counts as an event

// Local shaking severity, expressed as peak ground acceleration (PGA). This is
// NOT Richter magnitude: a single accelerometer does not know the earthquake's
// source distance or attenuation. Reaching this value directly votes DANGER
// and can trigger the alarm even when the SW-420 timing does not overlap.
constexpr float DANGER_PGA_G = 0.10f;
constexpr uint32_t PGA_WINDOW_MS = 1000;

// A peak alone is only a label. A direct DANGER vote requires enough samples
// above the threshold throughout each half-second window. This rejects isolated
// knocks even if they repeat roughly once per second.
constexpr uint32_t DANGER_EVIDENCE_WINDOW_MS = 500;
constexpr float    DANGER_MIN_HIGH_DUTY       = 0.25f;
constexpr uint16_t DANGER_MIN_VALID_SAMPLES   = 25;

// The ordinary accelerometer + SW-420 path is windowed too. Without this,
// repeated taps inside the evidence grace period could bypass the sustained
// danger filter and look like a continuous event.
constexpr uint32_t SENSOR_EVIDENCE_WINDOW_MS = 500;
constexpr float    SENSOR_MIN_HIGH_DUTY       = 0.25f;
constexpr uint16_t SENSOR_MIN_VALID_SAMPLES   = 25;

// Once the STA goes hot the LTA must stop updating, or a sustained shake pulls
// the background estimate up to meet it and the ratio collapses back to 1 while
// the ground is still moving. Released after this long so a genuinely noisy new
// environment can eventually be re-learned instead of locking the detector out.
constexpr uint32_t LTA_FREEZE_MAX_MS = 30000;

// SW-420: pulses counted per 250 ms slot, 4 slots = 1 s rolling window.
constexpr uint8_t  SW_SLOTS          = 4;
constexpr uint32_t SW_SLOT_MS        = 250;
constexpr uint16_t SW_PULSES_TRIGGER = 12;  // pulses/second

// How the two sensors vote.
//   true  -> AND: the accelerometer AND the SW-420 must both agree. Far fewer
//            false alarms, but a badly set SW-420 pot means it never fires.
//   false -> OR: either sensor alone can trigger. More sensitive, more jumpy.
constexpr bool REQUIRE_BOTH_SENSORS = true;

// Require one second of continuing windowed evidence before sounding. A
// one-off peak may display DANGER, but it cannot satisfy either duty window.
// Short gaps are tolerated so uneven real shaking does not restart confirmation
// on every quiet fraction of a second.
constexpr uint32_t TRIGGER_HOLD_MS = 1000;
constexpr uint32_t EVIDENCE_GAP_GRACE_MS = 300;
constexpr uint32_t REARM_DELAY_MS  = 3000;  // quiet period after a stop press
constexpr float    REARM_QUIET_G   = 0.02f; // restart delay above this motion
constexpr uint16_t REARM_SW_MAX    = 2;     // or above this many switch edges

// Live numbers on the serial port, for setting the thresholds above.
// Turn this off once the detector is tuned - it is only noise after that.
constexpr bool     DEBUG_TELEMETRY = true;
constexpr uint32_t TELEMETRY_MS    = 500;
constexpr uint32_t READY_BLINK_MS  = 250;  // LED toggle interval before arming

// DFPlayer Mini. Tracks are played by their position on the SD card (command
// 0x03), the same way the module's own next/previous buttons step through
// them. This clone ignores the track number of the /mp3/NNNN command and
// plays the same file for every alarm. Position = the order the files were
// copied onto the card: copy 0001.mp3 first, then 0002.mp3. If the alarms
// come out swapped, swap the two numbers below.
constexpr uint8_t  DF_VOLUME          = 25;  // 0..30
constexpr uint16_t DF_TRACK_EARTHQUAKE = 1;  // 1st file on card: 0001.mp3
constexpr uint16_t DF_TRACK_SMOKE      = 2;  // 2nd file on card: 0002.mp3
// The player reports "track finished" (0x3D), often twice. Ignore reports
// this soon after a play command so one finish does not restart twice.
constexpr uint32_t DF_REPLAY_GUARD_MS = 500;
// Restart each alarm track this long after it starts: a little under its
// full length, so the whole message plays and loops with no gap. Also keeps
// the loop going if the "finished" (0x3D) frame never arrives.
constexpr uint32_t DF_LOOP_EARTHQUAKE_MS = 17800;  // 0001.mp3 is 18.3 s
constexpr uint32_t DF_LOOP_SMOKE_MS      = 21200;  // 0002.mp3 is 21.7 s
// The player ignores commands while it reads the SD card after power-up. It
// announces itself with 0x3F; if that frame never arrives, assume ready here.
constexpr uint32_t DF_BOOT_MS         = 2000;
constexpr uint32_t DF_CMD_GAP_MS      = 30;  // it drops back-to-back commands
constexpr uint32_t DF_DETECT_MS       = 3000;  // no reply this long = not detected

// Polarity is configurable because some modules are labelled active-low but
// behave active-high. This unit sounded continuously with HIGH idle, so invert
// it: LOW is silent and HIGH sounds.
constexpr bool BUZZER_ACTIVE_LOW = false;
constexpr uint8_t BUZZER_ON_LEVEL  = BUZZER_ACTIVE_LOW ? LOW : HIGH;
constexpr uint8_t BUZZER_OFF_LEVEL = BUZZER_ACTIVE_LOW ? HIGH : LOW;
constexpr uint32_t BUZZER_ON_MS  = 300;
constexpr uint32_t BUZZER_OFF_MS = 200;

// ------------------------------------------------------------- state -------
float baseX = 0, baseY = 0, baseZ = 1.0f;
float sta = 0, lta = 0, lastRatio = 0;
float currentDevG = 0, peakPgaG = 0;
uint32_t pgaWindowStartedMs = 0;
uint32_t dangerWindowStartedMs = 0;
float dangerWindowSumSq = 0;
uint16_t dangerWindowSamples = 0;
uint16_t dangerWindowHighSamples = 0;
float lastDangerDuty = 0;
float lastDangerRmsG = 0;
uint32_t sensorWindowStartedMs = 0;
uint16_t sensorWindowSamples = 0;
uint16_t sensorWindowHighSamples = 0;
float lastSensorDuty = 0;
bool lastSensorWindowHit = false;
uint32_t ltaFrozenSinceMs = 0;  // 0 = LTA is tracking normally
bool  baselineSeeded = false;
uint16_t settleCount = 0;
uint32_t lastTelemetryMs = 0;
bool  lastAccelHit = false, lastSwHit = false, lastDangerHit = false;
bool  peakPgaSaturated = false;
int16_t lastRawX = 0, lastRawY = 0, lastRawZ = 0;

bool mpuConfigured = false;
bool mpuHealthy = false;
uint16_t mpuGoodReads = 0;
uint8_t mpuReadFailures = 0;
uint32_t lastMpuRetryMs = 0;
uint16_t mpuAttemptSlot[MPU_QUALITY_SLOTS] = {0};
uint16_t mpuSuccessSlot[MPU_QUALITY_SLOTS] = {0};
uint8_t mpuQualitySlotIndex = 0;
uint16_t mpuQualityAttempts = 0;
uint16_t mpuQualitySuccesses = 0;
uint32_t lastMpuQualitySlotMs = 0;
float lastMpuReadQuality = 0;

uint32_t swPulses = 0;
uint32_t swTotal = 0;  // lifetime edge count, protected by swMux
portMUX_TYPE swMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t swSlot[SW_SLOTS] = {0};
uint8_t  swSlotIndex = 0;
uint32_t swWindowTotal = 0;
uint32_t lastSlotMs = 0;
bool swVerified = false;

uint32_t lastSmokeSampleMs = 0;
uint32_t smokeWarmupStartedMs = 0;
uint32_t smokeValidStartedMs = 0;
uint32_t smokeConditionSinceMs = 0;
uint16_t smokeMillivolts = 0;
uint16_t smokeThresholdMv = SMOKE_ABSOLUTE_MV;
float smokeBaselineMv = 0;
bool smokeBaselineSeeded = false;
bool smokeReady = false;
bool smokeFault = false;
bool smokeHigh = false;
bool smokeConfirmed = false;

uint32_t lastSampleMs = 0;
uint32_t conditionSinceMs = 0;  // 0 = detection condition not currently met
uint32_t lastQuakeEvidenceMs = 0;
uint32_t armedAtMs = 0;

bool     alarmActive = false;
enum AlarmCause : uint8_t { ALARM_NONE, ALARM_EARTHQUAKE, ALARM_SMOKE };
AlarmCause alarmCause = ALARM_NONE;
uint16_t dfTrack = 0;        // track looping now, 0 = none
uint32_t dfPlayedAtMs = 0;
uint16_t dfLoggedTrack = 0;      // last track announced on Serial, 0 = none
uint32_t dfLastSendMs = 0;
bool     dfReady = false;
bool     dfVolumePending = true;  // volume is sent once the player is ready
bool     dfStopPending = false;
bool     dfCountPending = true;   // ask how many files the SD card holds
bool     dfDetected = false;      // any valid frame received from the player
uint32_t dfLastQueryMs = 0;       // when the last file-count query went out
bool     dfPlayPending = false;
uint8_t  dfRx[10];
uint8_t  dfRxLen = 0;
uint32_t buzzerMarkMs = 0;
bool     buzzerSounding = false;

uint32_t lastButtonChangeMs = 0;
bool     lastButtonState = HIGH;

void IRAM_ATTR onVibration() {
  portENTER_CRITICAL_ISR(&swMux);
  swPulses++;
  swTotal++;
  portEXIT_CRITICAL_ISR(&swMux);
}

// ------------------------------------------------------------ I2C helpers --
void beginI2cBus() {
  // 100 kHz is ample for six acceleration bytes at 100 Hz and is more tolerant
  // of breadboard wiring than Fast-mode I2C.
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(20);
}

void recoverI2cBus() {
  Wire.end();

  // Release SDA and pulse SCL so a slave stuck mid-byte can finish. Then emit
  // a STOP condition before recreating the ESP32 I2C driver. A hard short still
  // fails cleanly and remains in SENSOR FAULT.
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(5);
  for (uint8_t i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
    digitalWrite(PIN_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_SCL, HIGH);
    delayMicroseconds(5);
  }

  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(5);
  digitalWrite(PIN_SDA, HIGH);
  delayMicroseconds(5);

  beginI2cBus();
}

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuReadReg(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

bool mpuReadAccel(float &gx, float &gy, float &gz, bool &saturated) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

  int16_t rawX = (Wire.read() << 8) | Wire.read();
  int16_t rawY = (Wire.read() << 8) | Wire.read();
  int16_t rawZ = (Wire.read() << 8) | Wire.read();
  lastRawX = rawX;
  lastRawY = rawY;
  lastRawZ = rawZ;

  saturated = abs((int32_t)rawX) >= ACCEL_CLIP_RAW ||
              abs((int32_t)rawY) >= ACCEL_CLIP_RAW ||
              abs((int32_t)rawZ) >= ACCEL_CLIP_RAW;

  gx = rawX / ACCEL_LSB_PER_G;
  gy = rawY / ACCEL_LSB_PER_G;
  gz = rawZ / ACCEL_LSB_PER_G;
  return true;
}

bool mpuInit() {
  if (!mpuWrite(REG_PWR_MGMT_1, 0x80)) return false;  // device reset
  delay(100);
  if (!mpuWrite(REG_PWR_MGMT_1, 0x01)) return false;  // wake, PLL with X gyro
  delay(10);
  if (!mpuWrite(REG_CONFIG, 0x03)) return false;      // DLPF 44 Hz
  if (!mpuWrite(REG_SMPLRT_DIV, 0x09)) return false; // 100 Hz
  if (!mpuWrite(REG_ACCEL_CONFIG, ACCEL_CONFIG_VALUE)) return false;

  uint8_t who = 0, config = 0, divider = 0, accelConfig = 0;
  if (!mpuReadReg(REG_WHO_AM_I, who) || who != MPU_ADDR) return false;
  if (!mpuReadReg(REG_CONFIG, config) || (config & 0x07) != 0x03) return false;
  if (!mpuReadReg(REG_SMPLRT_DIV, divider) || divider != 0x09) return false;
  if (!mpuReadReg(REG_ACCEL_CONFIG, accelConfig) ||
      (accelConfig & 0x18) != ACCEL_CONFIG_VALUE) return false;
  return true;
}

void resetMpuReadQuality(uint32_t now) {
  for (uint8_t i = 0; i < MPU_QUALITY_SLOTS; i++) {
    mpuAttemptSlot[i] = 0;
    mpuSuccessSlot[i] = 0;
  }
  mpuQualitySlotIndex = 0;
  mpuQualityAttempts = 0;
  mpuQualitySuccesses = 0;
  lastMpuReadQuality = 0;
  lastMpuQualitySlotMs = now;
}

void recordMpuReadQuality(uint32_t now, bool success) {
  uint32_t slotsElapsed = (now - lastMpuQualitySlotMs) /
                          MPU_QUALITY_SLOT_MS;
  if (slotsElapsed >= MPU_QUALITY_SLOTS) {
    for (uint8_t i = 0; i < MPU_QUALITY_SLOTS; i++) {
      mpuAttemptSlot[i] = 0;
      mpuSuccessSlot[i] = 0;
    }
    mpuQualityAttempts = 0;
    mpuQualitySuccesses = 0;
    mpuQualitySlotIndex =
      (mpuQualitySlotIndex + slotsElapsed) % MPU_QUALITY_SLOTS;
  } else {
    for (uint32_t i = 0; i < slotsElapsed; i++) {
      mpuQualitySlotIndex =
        (mpuQualitySlotIndex + 1) % MPU_QUALITY_SLOTS;
      mpuQualityAttempts -= mpuAttemptSlot[mpuQualitySlotIndex];
      mpuQualitySuccesses -= mpuSuccessSlot[mpuQualitySlotIndex];
      mpuAttemptSlot[mpuQualitySlotIndex] = 0;
      mpuSuccessSlot[mpuQualitySlotIndex] = 0;
    }
  }
  lastMpuQualitySlotMs += slotsElapsed * MPU_QUALITY_SLOT_MS;

  mpuAttemptSlot[mpuQualitySlotIndex]++;
  mpuQualityAttempts++;
  if (success) {
    mpuSuccessSlot[mpuQualitySlotIndex]++;
    mpuQualitySuccesses++;
  }
  lastMpuReadQuality = mpuQualityAttempts
    ? (float)mpuQualitySuccesses / mpuQualityAttempts : 0;
}

void enterMpuFault(uint32_t now, const __FlashStringHelper *reason) {
  mpuConfigured = false;
  mpuHealthy = false;
  mpuGoodReads = 0;
  mpuReadFailures = 0;
  lastMpuRetryMs = now;
  conditionSinceMs = 0;
  lastQuakeEvidenceMs = 0;
  lastAccelHit = false;
  lastDangerHit = false;
  lastSensorWindowHit = false;
  dangerWindowSumSq = 0;
  dangerWindowSamples = 0;
  dangerWindowHighSamples = 0;
  dangerWindowStartedMs = now;
  sensorWindowSamples = 0;
  sensorWindowHighSamples = 0;
  sensorWindowStartedMs = now;
  resetMpuReadQuality(now);
  Serial.println(reason);
}

// -------------------------------------------------------------- alarm ------
void startAlarm(AlarmCause cause) {
  uint32_t now = millis();
  alarmActive = true;
  alarmCause = cause;
  buzzerMarkMs = now;
  buzzerSounding = true;
  dfPlay(cause == ALARM_SMOKE ? DF_TRACK_SMOKE : DF_TRACK_EARTHQUAKE);
  digitalWrite(PIN_BUZZER, BUZZER_ON_LEVEL);
  digitalWrite(PIN_LED, HIGH);
  if (cause == ALARM_SMOKE)
    Serial.println(F("*** SMOKE DETECTED - alarm on ***"));
  else
    Serial.println(F("*** EARTHQUAKE DETECTED - alarm on ***"));
}

void stopAlarm() {
  alarmActive = false;
  alarmCause = ALARM_NONE;
  buzzerSounding = false;
  dfTrack = 0;
  dfLoggedTrack = 0;
  dfPlayPending = false;
  dfStopPending = true;
  digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
  digitalWrite(PIN_LED, LOW);

  // Wipe the detector state so the leftover shaking that is still in the
  // averages cannot immediately re-fire the alarm.
  sta = lta = 0;
  currentDevG = peakPgaG = 0;
  pgaWindowStartedMs = millis();
  dangerWindowStartedMs = millis();
  dangerWindowSumSq = 0;
  dangerWindowSamples = 0;
  dangerWindowHighSamples = 0;
  lastDangerDuty = 0;
  lastDangerRmsG = 0;
  lastDangerHit = false;
  sensorWindowStartedMs = millis();
  sensorWindowSamples = 0;
  sensorWindowHighSamples = 0;
  lastSensorDuty = 0;
  lastSensorWindowHit = false;
  lastAccelHit = false;
  lastSwHit = false;
  peakPgaSaturated = false;
  lastRatio = 0;
  ltaFrozenSinceMs = 0;
  baselineSeeded = false;
  settleCount = 0;
  conditionSinceMs = 0;
  lastQuakeEvidenceMs = 0;
  smokeConditionSinceMs = 0;
  smokeHigh = false;
  smokeConfirmed = false;
  swWindowTotal = 0;
  for (uint8_t i = 0; i < SW_SLOTS; i++) swSlot[i] = 0;
  portENTER_CRITICAL(&swMux);
  swPulses = 0;
  portEXIT_CRITICAL(&swMux);

  armedAtMs = millis() + REARM_DELAY_MS;
  Serial.println(F("Detector reset - waiting for continuous quiet"));
}

// ------------------------------------------------------------ DFPlayer -----
// 10-byte frame: 7E FF 06 cmd 00 hi lo checksum(2) EF. No feedback requested.
void dfSend(uint8_t cmd, uint16_t param) {
  uint8_t f[10] = {0x7E, 0xFF, 0x06, cmd, 0x00,
                   (uint8_t)(param >> 8), (uint8_t)param, 0, 0, 0xEF};
  uint16_t sum = 0;
  for (uint8_t i = 1; i < 7; i++) sum += f[i];
  sum = -sum;
  f[7] = sum >> 8;
  f[8] = sum;
  Serial2.write(f, sizeof f);
}

// Loop SD file N until stopAlarm(). serviceDfPlayer() sends the command.
void dfPlay(uint16_t track) {
  dfTrack = track;
  dfStopPending = false;
  dfPlayPending = true;
}

// Read frames from the player, then send at most one queued command, spaced
// DF_CMD_GAP_MS apart, without blocking the sensor loop.
void serviceDfPlayer(uint32_t now) {
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (dfRxLen == 0 && b != 0x7E) continue;  // wait for a frame start
    dfRx[dfRxLen++] = b;
    if (dfRxLen < sizeof dfRx) continue;
    if (dfRx[9] != 0xEF) {
      // Misaligned: keep whatever follows the next 0x7E instead of throwing
      // away the start of the frame that comes after.
      uint8_t i = 1;
      while (i < sizeof dfRx && dfRx[i] != 0x7E) i++;
      memmove(dfRx, dfRx + i, sizeof dfRx - i);
      dfRxLen = sizeof dfRx - i;
      continue;
    }
    dfRxLen = 0;

    uint8_t cmd = dfRx[3];
    uint16_t param = (dfRx[5] << 8) | dfRx[6];
    if (!dfDetected) {
      dfDetected = true;
      Serial.println(F("DFPlayer: detected"));
    }
    if (cmd == 0x3F) {  // player online (power-up or its own reset)
      dfReady = true;
      dfVolumePending = true;
      dfCountPending = true;
      if (dfTrack) dfPlayPending = true;
      if (param & 0x02)  // bit 1 = SD card present
        Serial.println(F("DFPlayer: SD card found"));
      else
        Serial.println(F("DFPlayer: no SD card found - alarm will be silent"));
    } else if (cmd == 0x3A) {
      Serial.println(F("DFPlayer: SD card inserted"));
      dfCountPending = true;
    } else if (cmd == 0x3B) {
      Serial.println(F("DFPlayer: SD card removed - alarm will be silent"));
    } else if (cmd == 0x48) {
      // Counts every mp3 on the card, in every folder, so it can say "too few"
      // but not prove 0001/0002 sit in the right folder.
      Serial.printf("DFPlayer: %u files on SD card\n", param);
      if (param < 2)
        Serial.println(F("DFPlayer: need 2 files: 0001.mp3 (earthquake) copied first, then 0002.mp3 (smoke)"));
    } else if (cmd == 0x3D && dfTrack &&
               now - dfPlayedAtMs >= DF_REPLAY_GUARD_MS) {
      dfPlayPending = true;
    } else if (cmd == 0x40) {
      const char *why =
        param == 1 ? "no SD card or card not readable (must be FAT32, max 32 GB)" :
        param == 6 ? "file not found - need 2 files on the SD card" :
        param == 8 ? "SD card read failed" :
        param == 3 || param == 4 ? "serial data garbled - check RX/TX wiring" :
        "unknown";
      Serial.printf("DFPlayer error %u: %s\n", param, why);
    }
  }

  if (!dfReady && now >= DF_BOOT_MS) dfReady = true;
  // No frame at all after a query: the player is unpowered or TX/RX are
  // miswired. Say so, then ask again so a fixed wire is picked up live.
  if (!dfDetected && dfLastQueryMs && now - dfLastQueryMs >= DF_DETECT_MS) {
    Serial.println(F("DFPlayer: NOT detected - check 5V, GND, GPIO17->1k->RX, TX->GPIO16"));
    dfCountPending = true;
    dfLastQueryMs = 0;
  }
  if (dfTrack && !dfPlayPending && now - dfPlayedAtMs >= (dfTrack == DF_TRACK_SMOKE ? DF_LOOP_SMOKE_MS
                                                   : DF_LOOP_EARTHQUAKE_MS))
    dfPlayPending = true;

  if (!dfReady || now - dfLastSendMs < DF_CMD_GAP_MS) return;
  if (dfVolumePending) {
    dfSend(0x06, DF_VOLUME);
    dfVolumePending = false;
  } else if (dfCountPending) {
    dfSend(0x48, 0);  // query SD file count; reply handled above
    dfCountPending = false;
    dfLastQueryMs = now;
  } else if (dfStopPending) {
    dfSend(0x16, 0);
    dfStopPending = false;
  } else if (dfPlayPending) {
    dfSend(0x03, dfTrack);  // play the Nth file on the card
    if (dfPlayedAtMs == 0 || dfTrack != dfLoggedTrack)
      Serial.printf("DFPlayer: playing SD file %u (%s)\n", dfTrack,
                    dfTrack == DF_TRACK_SMOKE ? "smoke" : "earthquake");
    dfLoggedTrack = dfTrack;
    dfPlayPending = false;
    dfPlayedAtMs = now;
  } else {
    return;
  }
  dfLastSendMs = now;
}

// Hold the configured silent level whenever idle. During an alarm, repeat a
// 300 ms beep / 200 ms silence pattern without delaying sensor sampling.
void serviceBuzzer() {
  uint32_t now = millis();
  if (!alarmActive) {
    digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
    buzzerSounding = false;
    buzzerMarkMs = now;
    return;
  }

  if (buzzerSounding) {
    if (now - buzzerMarkMs >= BUZZER_ON_MS) {
      digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
      buzzerSounding = false;
      buzzerMarkMs = now;
    }
  } else if (now - buzzerMarkMs >= BUZZER_OFF_MS) {
    digitalWrite(PIN_BUZZER, BUZZER_ON_LEVEL);
    buzzerSounding = true;
    buzzerMarkMs = now;
  }
}

// Sample the MQ-2 without delaying the 100 Hz earthquake path. Smoke is an
// independent alarm source: it does not depend on the MPU6050 or SW-420 being
// healthy. The lower of an absolute threshold and a clean-air baseline rise is
// used so both a large fixed reading and a meaningful local increase are caught.
void updateSmokeDetector(uint32_t now) {
  if (now - lastSmokeSampleMs < SMOKE_SAMPLE_INTERVAL_MS) return;
  lastSmokeSampleMs = now;

  if (SMOKE_USE_DO) {
    // The module's comparator does the thresholding; DO goes LOW on gas.
    // Read it as analog: the module's own DO pull-up in series with the
    // divider can leave clean-air HIGH near 2.1 V, below the ESP32's digital
    // HIGH level, so digitalRead would report smoke. A cut DO wire reads
    // ~0 V through the 15k to GND and alarms as smoke too, failing loud.
    uint32_t measuredMv = analogReadMilliVolts(PIN_SMOKE);
    smokeMillivolts = measuredMv > UINT16_MAX
      ? UINT16_MAX : (uint16_t)measuredMv;
    smokeThresholdMv = SMOKE_DO_LOW_MV;
    if (!smokeReady) {
      if (now - smokeWarmupStartedMs < SMOKE_WARMUP_MS) return;
      smokeReady = true;
      Serial.println(F("MQ-2 ready (DO mode)"));
    }
    smokeHigh = smokeMillivolts < SMOKE_DO_LOW_MV;
    confirmSmoke(now);
    return;
  }

  uint32_t measuredMv = analogReadMilliVolts(PIN_SMOKE);
  smokeMillivolts = measuredMv > UINT16_MAX
    ? UINT16_MAX : (uint16_t)measuredMv;

  if (smokeMillivolts < SMOKE_MIN_VALID_MV) {
    smokeHigh = false;
    smokeConfirmed = false;
    smokeConditionSinceMs = 0;
    smokeReady = false;
    smokeBaselineSeeded = false;
    smokeValidStartedMs = 0;

    if (!smokeFault &&
        now - smokeWarmupStartedMs >= SMOKE_WARMUP_MS) {
      smokeFault = true;
      Serial.println(F("MQ-2 SENSOR FAULT - check AO divider and power"));
    }
    return;
  }

  if (smokeFault) {
    smokeFault = false;
    smokeBaselineSeeded = false;
    Serial.println(F("MQ-2 responding - restarting warm-up"));
  }

  if (!smokeBaselineSeeded) {
    smokeBaselineMv = smokeMillivolts;
    smokeBaselineSeeded = true;
    smokeValidStartedMs = now;
  } else if (!smokeReady) {
    smokeBaselineMv += SMOKE_WARMUP_BASELINE_ALPHA *
                       (smokeMillivolts - smokeBaselineMv);
  }

  if (!smokeReady) {
    if (now - smokeValidStartedMs < SMOKE_WARMUP_MS) return;
    smokeReady = true;
    Serial.printf("MQ-2 ready - clean-air baseline %.0f mV\n",
                  smokeBaselineMv);
    if (smokeBaselineMv >= SMOKE_ABSOLUTE_MV - SMOKE_MIN_MARGIN_MV)
      Serial.println(F("MQ-2 baseline near/above absolute threshold - check AO (not DO) is wired, or turn the module pot down"));
  }

  // The absolute threshold only helps when clean air reads well below it. If
  // the warm baseline already sits near/above it, min() would put the
  // threshold under clean air and alarm on nothing, so keep a floor above
  // the baseline.
  uint32_t baselineMv = (uint32_t)(smokeBaselineMv + 0.5f);
  uint32_t relativeThreshold = baselineMv + SMOKE_RISE_MV;
  smokeThresholdMv = (uint16_t)max(
    min((uint32_t)SMOKE_ABSOLUTE_MV, relativeThreshold),
    baselineMv + SMOKE_MIN_MARGIN_MV);

  if (smokeHigh) {
    smokeHigh = smokeMillivolts + SMOKE_CLEAR_HYSTERESIS_MV >=
                smokeThresholdMv;
  } else {
    smokeHigh = smokeMillivolts >= smokeThresholdMv;
  }

  // Adapt only while clearly below the alarm point. The very slow armed
  // alpha follows sensor aging but cannot quickly absorb a developing fire.
  if (!smokeHigh && !alarmActive &&
      smokeMillivolts + SMOKE_CLEAR_HYSTERESIS_MV < smokeThresholdMv) {
    smokeBaselineMv += SMOKE_CLEAN_BASELINE_ALPHA *
                       (smokeMillivolts - smokeBaselineMv);
  }
  confirmSmoke(now);
}

// Smoke must stay high for SMOKE_CONFIRM_MS before the alarm starts.
void confirmSmoke(uint32_t now) {
  if (!smokeHigh) {
    smokeConditionSinceMs = 0;
    smokeConfirmed = false;
    return;
  }

  if (smokeConditionSinceMs == 0) smokeConditionSinceMs = now;
  if (!smokeConfirmed &&
      now - smokeConditionSinceMs >= SMOKE_CONFIRM_MS) {
    smokeConfirmed = true;
    // Fire outranks an earthquake alarm already ringing: switch to 0002.
    if (alarmCause != ALARM_SMOKE) startAlarm(ALARM_SMOKE);
  }
}

// ------------------------------------------------------------ detection ----
void updateDangerEvidence(float devG, uint32_t now) {
  if (dangerWindowStartedMs == 0) dangerWindowStartedMs = now;

  dangerWindowSumSq += devG * devG;
  dangerWindowSamples++;
  // A rail value is diagnostic evidence, not proof of an earthquake. A stuck
  // or damaged axis can sit at the rail while the measured change is near zero.
  if (devG >= DANGER_PGA_G) dangerWindowHighSamples++;

  if (now - dangerWindowStartedMs < DANGER_EVIDENCE_WINDOW_MS) return;

  if (dangerWindowSamples > 0) {
    lastDangerDuty = (float)dangerWindowHighSamples / dangerWindowSamples;
    lastDangerRmsG = sqrtf(dangerWindowSumSq / dangerWindowSamples);
  } else {
    lastDangerDuty = 0;
    lastDangerRmsG = 0;
  }

  lastDangerHit = dangerWindowSamples >= DANGER_MIN_VALID_SAMPLES &&
                  lastDangerDuty >= DANGER_MIN_HIGH_DUTY;

  dangerWindowStartedMs = now;
  dangerWindowSumSq = 0;
  dangerWindowSamples = 0;
  dangerWindowHighSamples = 0;
}

void resetDangerEvidence(uint32_t now) {
  dangerWindowStartedMs = now;
  dangerWindowSumSq = 0;
  dangerWindowSamples = 0;
  dangerWindowHighSamples = 0;
  lastDangerDuty = 0;
  lastDangerRmsG = 0;
  lastDangerHit = false;
}

void updateSensorEvidence(bool rawSensorHit, bool valid, bool armed,
                          uint32_t now) {
  if (!valid || !armed) {
    sensorWindowStartedMs = now;
    sensorWindowSamples = 0;
    sensorWindowHighSamples = 0;
    lastSensorDuty = 0;
    lastSensorWindowHit = false;
    return;
  }

  if (sensorWindowStartedMs == 0) sensorWindowStartedMs = now;
  sensorWindowSamples++;
  if (rawSensorHit) sensorWindowHighSamples++;

  if (now - sensorWindowStartedMs < SENSOR_EVIDENCE_WINDOW_MS) return;

  lastSensorDuty = sensorWindowSamples
    ? (float)sensorWindowHighSamples / sensorWindowSamples : 0;
  lastSensorWindowHit =
    sensorWindowSamples >= SENSOR_MIN_VALID_SAMPLES &&
    lastSensorDuty >= SENSOR_MIN_HIGH_DUTY;

  sensorWindowStartedMs = now;
  sensorWindowSamples = 0;
  sensorWindowHighSamples = 0;
}

// Returns true while this sample looks like seismic motion.
bool accelIndicatesQuake(float gx, float gy, float gz, bool warmingUp,
                         bool saturated) {
  if (settleCount < SETTLE_SAMPLES) {
    settleCount++;
    return false;
  }

  if (!baselineSeeded) {
    baseX = gx; baseY = gy; baseZ = gz;
    baselineSeeded = true;
    return false;
  }

  // Deviation from the slow-moving gravity vector: catches horizontal shaking
  // that a plain |a| magnitude check would miss.
  float dx = gx - baseX, dy = gy - baseY, dz = gz - baseZ;
  float dev = sqrtf(dx * dx + dy * dy + dz * dz);
  currentDevG = dev;
  peakPgaG = max(peakPgaG, dev);
  peakPgaSaturated = peakPgaSaturated || saturated;
  if (warmingUp)
    resetDangerEvidence(millis());
  else
    updateDangerEvidence(dev, millis());

  float alphaBase = warmingUp ? ALPHA_BASELINE_FAST : ALPHA_BASELINE;
  baseX += alphaBase * dx;
  baseY += alphaBase * dy;
  baseZ += alphaBase * dz;

  sta += ALPHA_STA * (dev - sta);

  // Hold the background estimate still while the foreground is hot, so a long
  // shake cannot raise its own reference and cancel itself out.
  uint32_t now = millis();
  bool elevated = sta > STA_MIN_G;
  if (!elevated) {
    ltaFrozenSinceMs = 0;
  } else if (ltaFrozenSinceMs == 0) {
    ltaFrozenSinceMs = now;
  }
  bool frozen = elevated && (now - ltaFrozenSinceMs < LTA_FREEZE_MAX_MS);
  if (!frozen) lta += ALPHA_LTA * (dev - lta);

  // Hand the detector an LTA that already equals the room's noise floor, so the
  // ratio starts at 1 the instant it arms instead of climbing there over 2 s.
  if (warmingUp) { lta = sta; ltaFrozenSinceMs = 0; }

  lastRatio = sta / max(lta, LTA_FLOOR);
  return (sta > STA_MIN_G) && (lastRatio > STA_LTA_MIN);
}

const char *localShakingLevel(float pgaG) {
  if (pgaG >= DANGER_PGA_G) return "DANGER";
  if (pgaG >= 0.04f) return "STRONG";
  if (pgaG >= 0.01f) return "LIGHT";
  return "QUIET";
}

// Rolling 1 s pulse count from the SW-420.
void updateVibrationWindow(uint32_t now) {
  uint32_t slotsElapsed = (now - lastSlotMs) / SW_SLOT_MS;
  if (slotsElapsed == 0) return;
  lastSlotMs += slotsElapsed * SW_SLOT_MS;

  portENTER_CRITICAL(&swMux);
  uint32_t pulses = swPulses;
  swPulses = 0;
  portEXIT_CRITICAL(&swMux);

  // Catch up after a delayed loop instead of letting stale pulse buckets live
  // longer than one second. Attribute accumulated pulses to the newest slot.
  uint32_t slotsToReplace = min(slotsElapsed, (uint32_t)SW_SLOTS);
  for (uint32_t i = 0; i < slotsToReplace; i++) {
    swWindowTotal -= swSlot[swSlotIndex];
    swSlot[swSlotIndex] = (i + 1 == slotsToReplace) ? pulses : 0;
    swWindowTotal += swSlot[swSlotIndex];
    swSlotIndex = (swSlotIndex + 1) % SW_SLOTS;
  }
}

uint32_t readSwTotal() {
  portENTER_CRITICAL(&swMux);
  uint32_t total = swTotal;
  portEXIT_CRITICAL(&swMux);
  return total;
}

// One-shot electrical-level check. A resting HIGH cannot distinguish a valid
// comparator output from an unplugged wire, so connectivity is proven only by
// seeing the lifetime edge total increase when the module is physically tapped.
void probeSw420() {
  pinMode(PIN_SW420, INPUT_PULLUP);
  delay(5);
  int pulledUp = digitalRead(PIN_SW420);

  pinMode(PIN_SW420, INPUT);
  delay(5);
  int floating = digitalRead(PIN_SW420);
  pinMode(PIN_SW420, INPUT_PULLUP);  // restore the running configuration

  Serial.printf("SW-420 levels: pullup=%d input=%d -> inconclusive until tapped; "
                "verify that 'tot' increases\n", pulledUp, floating);
}

void handleStopButton() {
  bool state = digitalRead(PIN_STOP);
  uint32_t now = millis();
  if (state != lastButtonState && now - lastButtonChangeMs > 50) {
    lastButtonChangeMs = now;
    lastButtonState = state;
    if (state == LOW) stopAlarm();
  }
}

// Non-blocking status LED:
//   blinking -> detector is still validating/calibrating/awaiting SW-420
//   off      -> fully armed and ready to alarm
//   solid on -> alarm active
void serviceStatusLed(uint32_t now) {
  if (alarmActive) {
    digitalWrite(PIN_LED, HIGH);
    return;
  }

  bool timeArmed = mpuHealthy && (int32_t)(now - armedAtMs) >= 0;
  bool fullyReady = timeArmed &&
    (!REQUIRE_BOTH_SENSORS || swVerified) && smokeReady;
  digitalWrite(PIN_LED, fullyReady ? LOW
                                   : ((now / READY_BLINK_MS) & 1U));
}

// ---------------------------------------------------------------- setup ----
void setup() {
  Serial.begin(115200);

  // Preload the inactive level before enabling output to minimize boot chirps.
  // With this active-high configuration, a 10 kOhm pull-down to GND also keeps
  // it silent before setup() runs.
  digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
  pinMode(PIN_BUZZER, OUTPUT);
  Serial2.begin(9600, SERIAL_8N1, PIN_DF_RX, PIN_DF_TX);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_STOP, INPUT_PULLUP);
  pinMode(PIN_SMOKE, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SMOKE, ADC_11db);
  // Pull-up rather than a bare input: if the DO wire ever falls off, the pin
  // parks at a steady HIGH instead of floating and generating phantom pulses.
  pinMode(PIN_SW420, INPUT_PULLUP);

  beginI2cBus();
  mpuConfigured = mpuInit();
  lastMpuRetryMs = millis();
  resetMpuReadQuality(millis());
  if (!mpuConfigured)
    Serial.println(F("MPU6050 SENSOR FAULT - retrying every 2 s"));

  probeSw420();
  attachInterrupt(digitalPinToInterrupt(PIN_SW420), onVibration, CHANGE);

  armedAtMs = millis() + WARMUP_MS;
  smokeWarmupStartedMs = millis();
  lastSlotMs = millis();
  pgaWindowStartedMs = millis();
  dangerWindowStartedMs = millis();
  Serial.printf("Buzzer GPIO %u: active-%s, idle level %u, read %d\n",
                PIN_BUZZER, BUZZER_ACTIVE_LOW ? "LOW" : "HIGH",
                BUZZER_OFF_LEVEL, digitalRead(PIN_BUZZER));
  Serial.printf("MQ-2 %s GPIO %u - warming for %lu s\n",
                SMOKE_USE_DO ? "DO" : "AO", PIN_SMOKE,
                (unsigned long)(SMOKE_WARMUP_MS / 1000));
  Serial.println(F("Earthquake + smoke detector starting - validating sensors..."));
}

// ----------------------------------------------------------------- loop ----
void loop() {
  uint32_t now = millis();

  handleStopButton();
  updateVibrationWindow(now);
  updateSmokeDetector(now);

  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;

    // Start a fresh PGA bucket before reading this sample so the first sample
    // in the new bucket cannot be accidentally discarded.
    if (now - pgaWindowStartedMs >= PGA_WINDOW_MS) {
      pgaWindowStartedMs = now;
      peakPgaG = 0;
      peakPgaSaturated = false;
    }

    if (!mpuConfigured && now - lastMpuRetryMs >= MPU_RETRY_MS) {
      lastMpuRetryMs = now;
      recoverI2cBus();
      mpuConfigured = mpuInit();
      mpuGoodReads = 0;
      mpuReadFailures = 0;
      resetMpuReadQuality(now);
      if (mpuConfigured)
        Serial.println(F("MPU6050 responding - validating consecutive reads"));
      else
        Serial.println(F("MPU6050 retry failed - SENSOR FAULT"));
    }

    float gx = 0, gy = 0, gz = 0;
    bool saturated = false;
    bool readAttempted = mpuConfigured;
    bool accelReadOk = readAttempted &&
                       mpuReadAccel(gx, gy, gz, saturated);
    if (readAttempted) recordMpuReadQuality(now, accelReadOk);

    if (accelReadOk) {
      mpuReadFailures = 0;
      if (!mpuHealthy && mpuGoodReads < MPU_GOOD_READS_TO_ARM)
        mpuGoodReads++;

      if (!mpuHealthy && mpuGoodReads >= MPU_GOOD_READS_TO_ARM) {
        mpuHealthy = true;
        baselineSeeded = false;
        settleCount = 0;
        sta = lta = lastRatio = 0;
        armedAtMs = now + WARMUP_MS;
        Serial.println(F("MPU6050 healthy - waiting for quiet calibration"));
      }
    } else if (mpuConfigured) {
      mpuGoodReads = 0;
      if (mpuReadFailures < MPU_FAILURES_TO_FAULT) mpuReadFailures++;
      if (mpuReadFailures >= MPU_FAILURES_TO_FAULT) {
        enterMpuFault(now,
          F("MPU6050 consecutive read failures - SENSOR FAULT"));
      }
    }

    bool armed = mpuHealthy && (int32_t)(now - armedAtMs) >= 0;
    lastAccelHit = accelReadOk &&
      accelIndicatesQuake(gx, gy, gz, !armed, saturated);
    lastSwHit = swWindowTotal >= SW_PULSES_TRIGGER;
    if (!swVerified && readSwTotal() > 0) {
      swVerified = true;
      Serial.println(F("SW-420 verified - edge observed"));
    }

    // Rearming means REARM_DELAY_MS of continuous quiet, not merely waiting
    // that long. Pressing stop during an ongoing shake therefore cannot teach
    // the shake itself as the new background. Each noisy sample restarts the
    // countdown and keeps the fast baseline warm-up active.
    bool quietForRearm = accelReadOk && currentDevG < REARM_QUIET_G &&
                         swWindowTotal <= REARM_SW_MAX;
    if (!alarmActive && mpuHealthy && !armed && !quietForRearm) {
      armedAtMs = now + REARM_DELAY_MS;
    }
    armed = mpuHealthy && (int32_t)(now - armedAtMs) >= 0;

    // The SW-420 count is a 1 s rolling window, so it stays true across the gaps
    // between individual accelerometer hits - that overlap is what makes the AND
    // vote workable rather than a coincidence detector.
    bool rawSensorVote = mpuHealthy &&
      (REQUIRE_BOTH_SENSORS
        ? (swVerified && lastAccelHit && lastSwHit)
        : (lastAccelHit || (swVerified && lastSwHit)));
    updateSensorEvidence(rawSensorVote, accelReadOk, armed, now);
    bool quakeNow = mpuHealthy &&
                    (lastDangerHit || lastSensorWindowHit);

    if (quakeNow) lastQuakeEvidenceMs = now;

    bool evidenceContinuing = quakeNow ||
      (conditionSinceMs != 0 &&
       now - lastQuakeEvidenceMs <= EVIDENCE_GAP_GRACE_MS);

    if (!alarmActive && armed && evidenceContinuing) {
      if (conditionSinceMs == 0) conditionSinceMs = now;
      if (now - conditionSinceMs >= TRIGGER_HOLD_MS)
        startAlarm(ALARM_EARTHQUAKE);
    } else if (!evidenceContinuing || !armed) {
      conditionSinceMs = 0;
    }
  }

  serviceDfPlayer(now);
  serviceBuzzer();
  serviceStatusLed(now);

  if (DEBUG_TELEMETRY && now - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = now;
    uint32_t confirmMs = alarmActive && alarmCause == ALARM_EARTHQUAKE
                         ? TRIGGER_HOLD_MS
                         : conditionSinceMs ? now - conditionSinceMs : 0;
    uint32_t smokeConfirmMs = smokeConfirmed ? SMOKE_CONFIRM_MS
                              : smokeConditionSinceMs
                                ? now - smokeConditionSinceMs : 0;
    const char *detectorState;
    if (alarmActive && alarmCause == ALARM_SMOKE)
      detectorState = "SMOKE ALARM";
    else if (alarmActive && !mpuHealthy && !swVerified)
      detectorState = "ALARM + MPU FAULT + SW UNVERIFIED";
    else if (alarmActive && !mpuHealthy)
      detectorState = "ALARM + MPU FAULT";
    else if (alarmActive && !swVerified)
      detectorState = "ALARM + SW UNVERIFIED";
    else if (alarmActive)
      detectorState = "ALARM";
    else if (smokeFault)
      detectorState = "SMOKE SENSOR FAULT";
    else if (!smokeReady)
      detectorState = "SMOKE WARMING";
    else if (!mpuConfigured)
      detectorState = "SENSOR FAULT";
    else if (!mpuHealthy)
      detectorState = "MPU VALIDATING";
    else if (!swVerified)
      detectorState = "SW UNVERIFIED";
    else if ((int32_t)(now - armedAtMs) < 0)
      detectorState = "waiting for quiet";
    else
      detectorState = "armed";

    Serial.printf("pga~ %.3f g%s %-6s (danger %.2f) | danger duty %3.0f%% rms %.3f | sensor duty %3.0f%% | mpu q %3.0f%% | raw %6d %6d %6d | sta %.4f | lta %.4f%c | ratio %5.1f | sw %3lu tot %5lu pin %d | %c%c%c%c | quake %.1f/%.1fs | smoke %4u/%4u mV %c %.1f/%.1fs | %s\n",
                  peakPgaG, peakPgaSaturated ? " SAT" : "",
                  localShakingLevel(peakPgaG), DANGER_PGA_G,
                  lastDangerDuty * 100.0f, lastDangerRmsG,
                  lastSensorDuty * 100.0f,
                  lastMpuReadQuality * 100.0f,
                  lastRawX, lastRawY, lastRawZ,
                  sta, lta, ltaFrozenSinceMs ? '*' : ' ', lastRatio,
                  (unsigned long)swWindowTotal, (unsigned long)readSwTotal(),
                  digitalRead(PIN_SW420),
                  lastAccelHit ? 'A' : '-',   // accelerometer says quake
                  lastSwHit    ? 'S' : '-',   // SW-420 says quake
                  lastDangerHit ? 'D' : '-',  // sustained danger window
                  lastSensorWindowHit ? 'V' : '-', // windowed A/S vote
                  confirmMs / 1000.0f, TRIGGER_HOLD_MS / 1000.0f,
                  smokeMillivolts, smokeThresholdMv,
                  smokeFault ? 'F' : !smokeReady ? 'W'
                               : smokeHigh ? 'S' : '-',
                  smokeConfirmMs / 1000.0f, SMOKE_CONFIRM_MS / 1000.0f,
                  detectorState);
  }
}
