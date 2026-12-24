// Plant Sound | Beetle ESP32-C6, ADS1115 and MAX98357A
// Existing plantdiff calibration loads from nonvolatile memory on boot.
// Serial b prints the stored calibration. It does not overwrite anything.
// Previously recorded calibration (reference only)
// ===== CALIBRATION BACKUP =====
// Open: 549.546814 mV
// Connected: 512.003418 mV
// Valid: 1


#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Preferences.h>
#include "driver/i2s_std.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

// =====================================================
// PIN CONFIGURATION
// =====================================================

// MAX98357A
#define I2S_BCLK 4
#define I2S_LRC  5
#define I2S_DOUT 7

// ADS1115
#define I2C_SDA 19
#define I2C_SCL 20

// Single calibration button (active LOW)
#define BTN_OPEN 21

// 128x64 I2C OLED on the same SDA/SCL as the ADS1115.
// Address is probed automatically (0x3C, then 0x3D). Choose chip manually.
constexpr bool OLED_ENABLED = true;
constexpr bool OLED_SH1106 = true;   // false for SSD1306
constexpr uint32_t OLED_BUS_HZ = 400000;

// Fine adjustment in mV. These defaults apply on every boot and after
// calibration. The stored measurements are never adjusted in place.
// Serial [ / ] adjusts open, - / + adjusts connected. r removes both
// offsets until reboot. b prints both the stored and working values.
// ===== current CALIBRATION BACKUP stored =====
// Open: 549.546814 mV
// Connected: 512.003418 mV
constexpr float OPEN_OFFSET_MV = 0.0f;
constexpr float CONNECTED_OFFSET_MV = -10.0f;
constexpr float TRIM_STEP_MV = 0.25f;
constexpr uint32_t CONFIRM_CONNECT_MS = 96;
constexpr uint32_t CONFIRM_RELEASE_MS = 40;
constexpr uint32_t CONFIRM_PITCH_MS = 56;

// Pitch settings in millivolts at the ADC input.
constexpr float ROOT_GAP_MV = 37.5f;    // Open-to-plant gap giving G4
constexpr float ROOT_SPREAD = 1.35f;     // Scale steps per doubling of the gap
constexpr float NOTE_TRIGGER_MV = 0.12f; // Sustained changes, before noise compensation
constexpr float TAP_TRIGGER_MV = 0.030f; // Minimum fast change on the filtered trace
constexpr uint32_t TAP_HOLD_MS = 240;    // Make a brief tap audible
constexpr uint32_t TAP_REARM_MS = 480;   // Suppress the rebound from a single tap
constexpr uint32_t NOTE_HOLD_MS = 220;
constexpr uint32_t SETTLE_MS = 320;

// Status LED on the original GPIO22
#define STATUS_LED 22
const bool LED_ACTIVE_LOW = false;
const uint32_t LED_PWM_HZ = 5000;
const uint8_t LED_PWM_BITS = 8;
const uint32_t LED_SLOW_PERIOD_MS = 1000;
const uint32_t LED_FAST_PERIOD_MS = 200;
const uint32_t LED_BREATHE_PERIOD_MS = 4000;

// =====================================================
// AUDIO SETTINGS
// =====================================================

#define SAMPLE_RATE 16000
#define BUFFER_FRAMES 128

const float BASE_FREQ = 392.0f;

const float VOLUME = 0.02f; // Original output level
//const float VOLUME = 0.1f; //for speaker

const float PI2 = 6.28318530718f;

// =====================================================
// SIGNAL FILTERING
// =====================================================

const float FAST_TAU = 0.050f;
const float BASELINE_TAU = 2.0f;
const float DETECT_TAU = 0.050f;

// Normalized position: open = 0, connected = 1.
// Confirm short threshold excursions separately from musical activity.
const float CONNECT_POSITION = 0.30f;
const float DISCONNECT_POSITION = 0.10f;

// Low resistance / metal rejection
const float LOW_CUTOFF_MV = 200.0f;
const float LOW_REARM_MV  = 220.0f;

const int32_t ADC_SATURATION_LIMIT = 30000;

// Activity detection
const uint32_t ACTIVITY_HOLD_MS = 500;

// Calibration
const float MIN_CAL_GAP = 0.2f; // mV; reject near-identical open/connected readings
const uint32_t AUTO_CAL_DELAY_MS = 15000;

// Button debounce
const uint32_t BUTTON_DEBOUNCE_MS = 35;


// =====================================================
// GLOBAL OBJECTS
// =====================================================

Adafruit_ADS1115 ads;

Preferences prefs;

i2s_chan_handle_t tx_handle = nullptr;


// =====================================================
// BUTTON STRUCTURE
// =====================================================

struct ButtonState {

    uint8_t pin;

    bool lastRaw;
    bool stableState;

    uint32_t lastChange;
};

ButtonState openButton = {
    BTN_OPEN, HIGH, HIGH, 0
};



// =====================================================
// GLOBAL VARIABLES
// =====================================================

// Audio buffer
int16_t audioBuffer[BUFFER_FRAMES * 2];

// ADC
int16_t rawADC = 0;

// Voltage measurements
float signalMV = 0;
float filteredMV = 0;
float detectMV = 0;
float baselineMV = 0;
float deltaMV = 0;

// Calibration
float openMV = 0;
float connectedMV = 0;

// Audio
float frequency = BASE_FREQ;
float phase = 0;
float currentVolume = 0;

// States
bool initialized = false;

bool openCaptured = false;
bool calibrationMode = false;
bool autoCalPending = false;
uint32_t autoCalStart = 0;
uint32_t lastCountdownSeconds = 0;
bool calibrated = false;

bool plantConnected = false;

bool connectionDetected = false;
bool activityDetected = false;

bool manualMode = false;

bool saturated = false;

// Timing
uint32_t lastSample = 0;
uint32_t lastPrint = 0;
uint32_t lastActivity = 0;

// LED state
bool ledPWMReady = false;
uint8_t lastLEDLevel = 0;
bool ledLevelInitialized = false;
uint8_t lastLEDMode = 255;
uint32_t ledModeStart = 0;


// =====================================================
// NON-BLOCKING STATUS LED
// =====================================================

void setLEDLevel(uint8_t brightness) {
    if (ledLevelInitialized && brightness == lastLEDLevel) return;

    lastLEDLevel = brightness;
    ledLevelInitialized = true;

    if (ledPWMReady) {
        ledcWrite(STATUS_LED,
                  LED_ACTIVE_LOW ? 255 - brightness : brightness);
    } else {
        // Fallback if PWM initialization fails (no smooth fade).
        bool on = brightness >= 128;
        digitalWrite(STATUS_LED, (on != LED_ACTIVE_LOW) ? HIGH : LOW);
    }
}

void setupStatusLED() {
    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(STATUS_LED, LED_ACTIVE_LOW ? HIGH : LOW);
    ledPWMReady = ledcAttach(STATUS_LED, LED_PWM_HZ, LED_PWM_BITS);
    if (!ledPWMReady) {
        pinMode(STATUS_LED, OUTPUT);
        Serial.println("WARNING: LED PWM unavailable; using digital fallback.");
    }
    setLEDLevel(0);
}

void updateStatusLED() {
    uint32_t now = millis();
    // LED indicates actual plant connection, not manual audio mode.
    uint8_t mode = calibrationMode ? 2 : (connectionDetected ? 1 : 0);

    if (mode != lastLEDMode) {
        lastLEDMode = mode;
        ledModeStart = now;
    }

    uint32_t elapsed = now - ledModeStart;
    uint8_t brightness;

    if (mode == 2) {
        brightness = (elapsed % LED_FAST_PERIOD_MS < LED_FAST_PERIOD_MS / 2)
                     ? 255 : 0;
    } else if (mode == 1) {
        float angle = PI2 * (elapsed % LED_BREATHE_PERIOD_MS)
                      / LED_BREATHE_PERIOD_MS;
        // Smooth, sinusoidal fade up and down.
        brightness = (uint8_t)(127.5f * (1.0f - cosf(angle)) + 0.5f);
    } else {
        brightness = (elapsed % LED_SLOW_PERIOD_MS < LED_SLOW_PERIOD_MS / 2)
                     ? 255 : 0;
    }

    setLEDLevel(brightness);
}


// =====================================================
// BUTTON INITIALIZATION
// =====================================================

void initButton(ButtonState &btn) {

    pinMode(btn.pin, INPUT_PULLUP);

    btn.lastRaw = digitalRead(btn.pin);

    btn.stableState = btn.lastRaw;

    btn.lastChange = millis();
}


// =====================================================
// BUTTON DEBOUNCING
// =====================================================

bool buttonPressed(ButtonState &btn) {

    bool raw = digitalRead(btn.pin);

    if (raw != btn.lastRaw) {

        btn.lastRaw = raw;

        btn.lastChange = millis();
    }

    if (millis() - btn.lastChange >= BUTTON_DEBOUNCE_MS &&
        raw != btn.stableState) {

        btn.stableState = raw;

        if (btn.stableState == LOW) {
            return true;
        }
    }

    return false;
}


// =====================================================
// I2S INITIALIZATION
// =====================================================

void setupI2S() {

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_0,
            I2S_ROLE_MASTER
        );

    chan_cfg.dma_desc_num = 4;

    chan_cfg.dma_frame_num = BUFFER_FRAMES;

    ESP_ERROR_CHECK(
        i2s_new_channel(
            &chan_cfg,
            &tx_handle,
            NULL
        )
    );

    i2s_std_config_t std_cfg = {

        .clk_cfg =
            I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),

        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_16BIT,
                I2S_SLOT_MODE_STEREO
            ),

        .gpio_cfg = {

            .mclk = I2S_GPIO_UNUSED,

            .bclk = (gpio_num_t)I2S_BCLK,

            .ws = (gpio_num_t)I2S_LRC,

            .dout = (gpio_num_t)I2S_DOUT,

            .din = I2S_GPIO_UNUSED,

            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    ESP_ERROR_CHECK(
        i2s_channel_init_std_mode(
            tx_handle,
            &std_cfg
        )
    );

    ESP_ERROR_CHECK(
        i2s_channel_enable(tx_handle)
    );
}


// The raw pair comes from Preferences or a successful button calibration.
// Only openMV and connectedMV contain the working offsets.
float measuredOpenMV = 0.0f, measuredConnectedMV = 0.0f;
bool connectionPending = false;
uint32_t pendingSince = 0;
uint32_t connectionEdges = 0;
int pitchCandidate = -1;
uint32_t pitchSince = 0;

void printWorkingCalibration() {
    if (!calibrated) {
        Serial.println("No active calibration.");
        return;
    }
    float gap = connectedMV - openMV;
    Serial.printf("Active open %.6f, connected %.6f mV | offsets %+.3f, %+.3f mV\n",
                  openMV, connectedMV, openMV - measuredOpenMV,
                  connectedMV - measuredConnectedMV);
    Serial.printf("Connect %.3f mV | Release %.3f mV | Connection transitions %lu\n",
                  openMV + CONNECT_POSITION * gap,
                  openMV + DISCONNECT_POSITION * gap,
                  (unsigned long)connectionEdges);
}

bool applyOffsets(float o, float c) {
    float a = measuredOpenMV + o, b = measuredConnectedMV + c;
    float limit = ads.computeVolts((int16_t)ADC_SATURATION_LIMIT) * 1000.0f;
    if (!isfinite(a) || !isfinite(b) || fabsf(a) >= limit || fabsf(b) >= limit ||
        fabsf(a - b) < MIN_CAL_GAP ||
        (b - a) * (measuredConnectedMV - measuredOpenMV) <= 0.0f) {
        Serial.println("Offset rejected: invalid range, gap or polarity.");
        return false;
    }
    openMV = a;
    connectedMV = b;
    connectionPending = false;
    return true;
}

void useMeasuredCalibration() {
    measuredOpenMV = openMV;
    measuredConnectedMV = connectedMV;
    // If rejected, the unmodified measured pair remains active.
    applyOffsets(OPEN_OFFSET_MV, CONNECTED_OFFSET_MV);
    printWorkingCalibration();
}

void trimCalibration(char cmd) {
    if (calibrationMode || !calibrated) {
        Serial.println("Trim requires a valid, completed calibration.");
        return;
    }
    float o = openMV - measuredOpenMV, c = connectedMV - measuredConnectedMV;
    switch (cmd) {
        case '[': o -= TRIM_STEP_MV; break;
        case ']': o += TRIM_STEP_MV; break;
        case '-': c -= TRIM_STEP_MV; break;
        case '+': c += TRIM_STEP_MV; break;
        case 'r': case 'R': o = c = 0.0f; break;
        default: return;
    }
    applyOffsets(o, c);
    printWorkingCalibration();
}

// =====================================================
// CALIBRATION: OPEN CIRCUIT
// =====================================================

void recordOpenVoltage() {

    if (autoCalPending) {
        Serial.println("Calibration already running; wait for automatic capture.");
        return;
    }

    if (!initialized || saturated || millis() - lastSample > 200) {

        Serial.println(
            "Cannot record: ADC data unavailable."
        );

        return;
    }

    openMV = detectMV;

    openCaptured = true;
    calibrationMode = true;
    autoCalPending = true;
    autoCalStart = millis();
    lastCountdownSeconds = (AUTO_CAL_DELAY_MS + 999) / 1000;

    calibrated = false;

    plantConnected = false;

    connectionDetected = false;

    activityDetected = false;

    baselineMV = filteredMV;

    deltaMV = 0;

    lastActivity = millis();

    prefs.putBool("valid", false);

    manualMode = false;

    Serial.println();

    Serial.println(
        "===== OPEN CIRCUIT RECORDED ====="
    );

    Serial.printf(
        "Open voltage: %.4f mV\n",
        openMV
    );

    Serial.printf("Connect probes to the plant within %lu seconds.\n",
                  (unsigned long)lastCountdownSeconds);
    Serial.println("Connected voltage will be captured automatically.");
}


// =====================================================
// CALIBRATION: CONNECTED PLANT
// =====================================================

void recordConnectedCalibration() {

    if (!initialized || saturated || millis() - lastSample > 200) {
        calibrated = false;
        plantConnected = false;
        connectionDetected = false;
        activityDetected = false;
        Serial.println("CALIBRATION FAILED: ADC data unavailable or saturated.");
        Serial.println("Disconnect the plant and press GPIO21 to retry.");
        return;
    }

    if (!openCaptured) {

        Serial.println(
            "ERROR: Record OPEN voltage first."
        );

        return;
    }

    connectedMV = detectMV;

    float difference =
        fabsf(connectedMV - openMV);

    Serial.println();

    Serial.println(
        "===== CALIBRATION ====="
    );

    Serial.printf(
        "Open voltage: %.4f mV\n",
        openMV
    );

    Serial.printf(
        "Connected voltage: %.4f mV\n",
        connectedMV
    );

    Serial.printf(
        "Difference: %.4f mV\n",
        difference
    );

    calibrated = difference >= MIN_CAL_GAP;

    if (calibrated) {

        calibrationMode = false;
        prefs.putFloat("open", openMV);

        prefs.putFloat("connected", connectedMV);

        prefs.putBool("valid", true);
        useMeasuredCalibration();

        connectionDetected = false;

        activityDetected = false;

        plantConnected = false;

        baselineMV = filteredMV;

        deltaMV = 0;

        lastActivity = millis();

        manualMode = false;

        Serial.println(
            "CALIBRATION SUCCESSFUL!"
        );

        Serial.println(
            "Plant Sound is ready."
        );
    }

    else {

        calibrated = false;
        calibrationMode = true;

        plantConnected = false;

        connectionDetected = false;

        activityDetected = false;

        prefs.putBool("valid", false);

        Serial.println(
            "CALIBRATION FAILED: Difference too small."
        );
        Serial.println("Disconnect the plant and press GPIO21 to retry.");
    }
}


// =====================================================
// NON-BLOCKING AUTOMATIC CALIBRATION TIMER
// =====================================================

void updateAutoCalibration() {
    if (!autoCalPending) return;

    uint32_t elapsed = millis() - autoCalStart;
    if (elapsed >= AUTO_CAL_DELAY_MS) {
        autoCalPending = false; // one capture per button press
        recordConnectedCalibration();
        return;
    }

    uint32_t remaining = (AUTO_CAL_DELAY_MS - elapsed + 999) / 1000;
    if (remaining != lastCountdownSeconds) {
        lastCountdownSeconds = remaining;
        Serial.printf("Auto calibration in %lu s\n", (unsigned long)remaining);
    }
}

// =====================================================
// CALIBRATION COMMAND HANDLER
// =====================================================

void handleCalibrationCommand(char cmd) {

    if (cmd == 'o' || cmd == 'O') {

        recordOpenVoltage();
    }

    else if (cmd == 'c' || cmd == 'C') {
        Serial.println("Manual CAL removed. Use GPIO21 or 'o' for automatic calibration.");
    }
}


// =====================================================
// PHYSICAL BUTTON HANDLER
// =====================================================

void handleButtons() {

    if (buttonPressed(openButton)) {

        Serial.println(
            "\n[BUTTON] OPEN PRESSED"
        );

        handleCalibrationCommand('o');
    }

}


// =====================================================
// SERIAL TERMINAL HANDLER
// =====================================================

void handleSerial() {

    while (Serial.available()) {

        char cmd = Serial.read();

        if (cmd == '\r' || cmd == '\n') {
            continue;
        }

        if (cmd == 't' || cmd == 'T') {

            if (calibrationMode) {
                Serial.println("Manual audio unavailable during calibration.");
                continue;
            }

            manualMode = !manualMode;

            Serial.println(
                manualMode
                ? "MANUAL AUDIO MODE ON"
                : "MANUAL AUDIO MODE OFF"
            );

            continue;
        }
        if (cmd && strchr("[]-+rR", cmd)) {
            trimCalibration(cmd);
            continue;
        }
        if (cmd == 'b' || cmd == 'B') {
            Serial.println("\n===== CALIBRATION BACKUP =====");
            Serial.printf("Open: %.6f mV\n",
                        prefs.getFloat("open", 0));
            Serial.printf("Connected: %.6f mV\n",
                        prefs.getFloat("connected", 0));
            Serial.printf("Valid: %d\n",
                        prefs.getBool("valid", false));
            printWorkingCalibration();
            Serial.println("==============================");
            continue;
        }

        handleCalibrationCommand(cmd);
    }
}


// Musical notes inside the original D4–C5 range.
const float NOTE_HZ[] = {293.66f, 329.63f, 392.00f, 440.00f, 523.25f};
const char *const NOTE_NAME[] = {"D4", "E4", "G4", "A4", "C5"};
const int G4_INDEX = 2;
int rootNote = G4_INDEX;
int soundingNote = G4_INDEX;
bool settling = false;
uint32_t settleStart = 0;
uint32_t lastNoteChange = 0;
float previousMV = 0;
float noiseMV = 0;

// A larger voltage gap starts lower. The fixed reference keeps this mapping
// independent of which plant was used to calibrate the connection detector.
// This is a voltage proxy, not a measurement in ohms.
int startingNote(float measuredMV) {
    float gap = fmaxf(0.01f, fabsf(measuredMV - openMV));
    int index = G4_INDEX - (int)lroundf(ROOT_SPREAD * log2f(gap / ROOT_GAP_MV));
    return constrain(index, 0, 4);
}

void setNote(int index, uint32_t now) {
    soundingNote = index;
    frequency = NOTE_HZ[index];
    lastNoteChange = now;
    pitchCandidate = -1;
}

// Compare the same filtered deviation drawn on the OLED with its recent
// average. This catches a short excursion even on a slowly drifting leaf.
// All amplitudes here are in filtered mV, not individual raw ADC counts.
struct TapDetector {
    float recent = 0.0f;
    float jitter = 0.0f;
    float threshold = TAP_TRIGGER_MV;
    float candidate = 0.0f;
    float peak = 0.0f;
    bool latched = false;
    uint32_t started = 0;
    uint32_t count = 0;

    void reset() {
        recent = jitter = candidate = peak = 0.0f;
        threshold = TAP_TRIGGER_MV;
        latched = false;  // Preserve the diagnostic count until reboot.
    }

    bool holding(uint32_t now) const {
        return latched && now - started < TAP_HOLD_MS;
    }

    // Returns +1 or -1 only at the start of a confirmed tap.
    int update(float deviation, float dt, uint32_t now) {
        float fast = deviation - recent;
        recent += (1.0f - expf(-dt / 0.14f)) * fast;
        float level = fabsf(fast);
        peak = fmaxf(peak, level);
        threshold = fmaxf(TAP_TRIGGER_MV, 5.25f * jitter);

        // Ignore the rebound and let the signal return to rest before rearming.
        // Clipping limits how much a single large tap can raise the noise floor.
        float limited = fminf(level, threshold);
        jitter += (1.0f - expf(-dt / 0.8f)) * (limited - jitter);
        if (latched) {
            if (!holding(now) && now - started >= TAP_REARM_MS &&
                level < 0.60f * threshold) latched = false;
            return 0;
        }

        // Require another filtered sample in the same direction. A decaying
        // peak can still pass, even if the contact only lasted one sample.
        if (candidate * fast > 0.0f && level >= 0.70f * threshold) {
            latched = true;
            started = now;
            ++count;
            candidate = 0.0f;
            return fast > 0.0f ? 1 : -1;
        }
        candidate = level >= threshold ? fast : 0.0f;
        return 0;
    }
} tapDetector;

// Original sustained pitch mapping with hysteresis.
int sustainedNote(float trigger) {
    int direction = (deltaMV < 0.0f) ? -1 : 1;
    if (rootNote == 0) direction = 1;
    if (rootNote == 4) direction = -1;
    float magnitude = fabsf(deltaMV);
    int oldSteps = (soundingNote - rootNote) * direction;
    int steps = 0;
    for (int i = 1; i <= 4; ++i) {
        float boundary = trigger * ((1 << i) - 1);
        if (oldSteps >= i) boundary *= 0.65f;
        if (magnitude < boundary) break;
        steps = i;
    }
    int target = rootNote + direction * steps;
    return constrain(target, 0, 4);
}

void followSignal(uint32_t now, float dt) {
    float change = fabsf(signalMV - previousMV);
    previousMV = signalMV;
    float cap = fmaxf(4.0f * NOTE_TRIGGER_MV, 5.0f * noiseMV);
    noiseMV += (1.0f - expf(-dt / 0.60f)) * (fminf(change, cap) - noiseMV);
    float trigger = fmaxf(NOTE_TRIGGER_MV, 1.5f * noiseMV);

    int tap = connectionDetected ? tapDetector.update(deltaMV, dt, now) : 0;
    if (tap || fabsf(deltaMV) >= trigger) {
        activityDetected = true;
        lastActivity = now;
    } else if (now - lastActivity >= ACTIVITY_HOLD_MS) {
        activityDetected = false;
    }

    // Check for taps before the normal note timer. When the voltage stays
    // inside the same pitch band, move one step and reflect at D4 or C5.
    if (tap) {
        int target = sustainedNote(trigger);
        if (target == soundingNote) {
            target = soundingNote + tap;
            if (target < 0 || target > 4) target = soundingNote - tap;
        }
        setNote(target, now);
        return;
    }
    if (tapDetector.holding(now) || tapDetector.candidate != 0.0f ||
        now - lastNoteChange < NOTE_HOLD_MS) return;
    int target = sustainedNote(trigger);
    // Brief excursions still go through the dedicated tap path above.
    // A sustained pitch must remain stable before switching notes.
    if (target == soundingNote) {
        pitchCandidate = -1;
    } else if (pitchCandidate != target) {
        pitchCandidate = target;
        pitchSince = now;
    } else if (now - pitchSince >= CONFIRM_PITCH_MS) {
        setNote(target, now);
    }
}

// =====================================================
// SIGNAL PROCESSING
// =====================================================

void processSignal() {

    uint32_t now = millis();

    float dt = (now - lastSample) / 1000.0f;

    lastSample = now;

    saturated =
        abs((int32_t)rawADC) >= ADC_SATURATION_LIMIT;

    if (saturated) {

        plantConnected = false;

        connectionDetected = false;

        activityDetected = false;

        connectionPending = false;
        pitchCandidate = -1;
        tapDetector.reset();
        settling = false;
        initialized = false;

        return;
    }

    if (!initialized) {

        filteredMV = signalMV;

        baselineMV = signalMV;

        detectMV = signalMV;

        connectionDetected = false;

        activityDetected = false;

        initialized = true;
    }

    // Calculate filter coefficients

    float fastAlpha =
        1.0f - expf(-dt / FAST_TAU);

    float detectAlpha =
        1.0f - expf(-dt / DETECT_TAU);

    float baselineAlpha =
        1.0f - expf(-dt / BASELINE_TAU);


    // Fast signal filtering
    float previousFiltered = filteredMV;

    filteredMV +=
        fastAlpha * (signalMV - filteredMV);


    // Connection detection filtering

    detectMV +=
        detectAlpha * (signalMV - detectMV);


    // Debounce both transitions. An isolated bad sample used to mute audio
    // and restart the initial-note settling timer for a connected plant.
    bool wasConnected = connectionDetected;
    if (calibrated && !calibrationMode) {
        float gap = connectedMV - openMV;
        float rawPosition = (signalMV - openMV) / gap;
        float filteredPosition = (detectMV - openMV) / gap;
        bool changing = wasConnected
            ? (signalMV < LOW_CUTOFF_MV ||
            rawPosition <= DISCONNECT_POSITION)

            : (signalMV >= LOW_REARM_MV &&
            detectMV >= LOW_REARM_MV &&
            rawPosition >= CONNECT_POSITION &&
            filteredPosition >= CONNECT_POSITION);
        if (!changing) {
            connectionPending = false;
        } else {
            if (!connectionPending) {
                connectionPending = true;
                pendingSince = now;
            }
            uint32_t delayMS = wasConnected ? CONFIRM_RELEASE_MS : CONFIRM_CONNECT_MS;
            if (now - pendingSince >= delayMS) {
                connectionDetected = !wasConnected;
                connectionPending = false;
                ++connectionEdges;
            } else if (wasConnected) {
                // Do not turn an opening contact into a tap or a pitch sweep.
                filteredMV = previousFiltered;
                pitchCandidate = -1;
                tapDetector.candidate = 0.0f;
                return;
            }
        }
    } else {
        connectionPending = false;
        connectionDetected = false;
    }

    // Ignore the contact transient. Measure the starting pitch only once,
    // after the fast filter has settled. Disconnect still mutes immediately.
    if (!connectionDetected || !wasConnected) tapDetector.reset();
    if (!connectionDetected && !manualMode) {
        settling = false;
        plantConnected = false;
        filteredMV = baselineMV = signalMV;
        deltaMV = 0.0f;
        noiseMV = 0.0f;
        previousMV = signalMV;
        activityDetected = false;
        rootNote = G4_INDEX;
        setNote(rootNote, now);
        return;
    }

    if (connectionDetected && !wasConnected) {
        settling = true;
        settleStart = now;
        filteredMV = signalMV;
        noiseMV = 0.0f;
    }

    if (!connectionDetected) {
        // Serial 't' without probes retains G4 as the test reference.
        settling = false;
        rootNote = G4_INDEX;
    }
    if (settling) {
        baselineMV = filteredMV;
        previousMV = signalMV;
        activityDetected = false;
        deltaMV = 0.0f;
        plantConnected = false;
        if (now - settleStart >= SETTLE_MS) {
            rootNote = startingNote(filteredMV);
            setNote(rootNote, now);
            settling = false;
            plantConnected = true;
        }
        return;
    }

    deltaMV = filteredMV - baselineMV;
    baselineMV += baselineAlpha * deltaMV;
    plantConnected = !calibrationMode && (connectionDetected || manualMode);
    followSignal(now, dt);
}


// =====================================================
// ADS1115 DIFFERENTIAL READING
// =====================================================

void updateADC() {

    if (!ads.conversionComplete()) {
        return;
    }

    // Differential measurement: A0 - A1

    rawADC = ads.getLastConversionResults();

    signalMV =
        ads.computeVolts(rawADC) * 1000.0f;


    // Start next conversion

    ads.startADCReading(
        ADS1X15_REG_CONFIG_MUX_DIFF_0_1,
        false
    );


    // Process new measurement

    processSignal();
}


// =====================================================
// AUDIO GENERATION
// =====================================================

void generateAudio() {

    float targetVolume =
        plantConnected ? VOLUME : 0.0f;

    // Hard mute: newly generated buffers contain zero samples.
    // Previously queued I2S DMA frames may still play briefly.
    if (!plantConnected) {
        currentVolume = 0.0f;
        phase = 0.0f;
    }

    float phaseStep =
        PI2 * frequency / SAMPLE_RATE;


    for (int i = 0; i < BUFFER_FRAMES; i++) {

        // Smooth fade-in only; disconnect is immediately muted.
        currentVolume +=
            0.002f * (targetVolume - currentVolume);


        // Generate sine wave

        int16_t sample = (int16_t)(
            sinf(phase) *
            32767.0f *
            currentVolume
        );


        // Stereo output

        audioBuffer[i * 2] = sample;

        audioBuffer[i * 2 + 1] = sample;


        // Update phase

        phase += phaseStep;

        if (phase >= PI2) {
            phase -= PI2;
        }
    }


    // Send audio to MAX98357A

    size_t written = 0;

    ESP_ERROR_CHECK(
        i2s_channel_write(
            tx_handle,
            audioBuffer,
            sizeof(audioBuffer),
            &written,
            1000
        )
    );
}


// =====================================================
// 128 x 64 OLED • page addressing, no extra library
// =====================================================

namespace Display {
uint8_t address = 0;
uint8_t frame[8][128] = {};
uint8_t sent[8][128] = {};
uint8_t page = 8;
uint32_t lastFrame = 0;

bool packet(uint8_t control, const uint8_t *bytes, size_t n) {
    Wire.beginTransmission(address);
    Wire.write(control);
    size_t written = Wire.write(bytes, n);
    uint8_t error = Wire.endTransmission();
    return error == 0 && written == n;
}

bool sendPage(uint8_t p) {
    const uint8_t start[] = {uint8_t(0xB0 | p), uint8_t(OLED_SH1106 ? 2 : 0), 0x10};
    if (!packet(0x00, start, sizeof(start))) return false;
    // Each packet fits even a 32-byte Wire buffer.
    for (int x = 0; x < 128; x += 24) {
        if (!packet(0x40, frame[p] + x, x == 120 ? 8 : 24)) return false;
    }
    memcpy(sent[p], frame[p], 128);
    return true;
}

void disable() {
    address = 0;
    Wire.setClock(100000);
    Serial.println("OLED unavailable. Audio and ADC remain enabled.");
}

void begin() {
    if (!OLED_ENABLED) return;
    for (uint8_t addr = 0x3C; addr <= 0x3D; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            address = addr;
            break;
        }
    }
    if (!address) { disable(); return; }

    // Panels with onboard charge pump, no separate reset pin.
    const uint8_t common[] = {
        0xAE, 0xD5, 0x80, 0xA8, 63, 0xD3, 0, 0x40, 0xA1, 0xC8,
        0xDA, 0x12, 0x81, 0x83, 0xA4, 0xA6
    };
    const uint8_t sh[]  = {0xAD, 0x8B, 0xD9, 0x22, 0xDB, 0x35};
    const uint8_t ssd[] = {0x8D, 0x14, 0x20, 0x02, 0xD9, 0xF1, 0xDB, 0x40, 0x2E};
    const uint8_t on[] = {0xAF};
    Wire.setClock(OLED_BUS_HZ);
    if (!packet(0, common, sizeof(common)) ||
        !(OLED_SH1106 ? packet(0, sh, sizeof(sh)) : packet(0, ssd, sizeof(ssd)))) {
        disable(); return;
    }
    for (uint8_t p = 0; p < 8; ++p) {
        if (!sendPage(p)) { disable(); return; }
    }
    if (!packet(0, on, sizeof(on))) { disable(); return; }
    Serial.printf("OLED: %s at 0x%02X\n", OLED_SH1106 ? "SH1106" : "SSD1306", address);
}

void pixel(int x, int y, bool white = true) {
    if ((unsigned)x >= 128 || (unsigned)y >= 64) return;
    uint8_t mask = 1u << (y & 7);
    if (white) frame[y >> 3][x] |= mask;
    else frame[y >> 3][x] &= ~mask;
}

// Compact five-column type for units, notes and prompts. LSB is the top.
const char alphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.+-mz^";
const uint8_t glyphs[][5] = {
    {62,65,65,65,62},{0,66,127,64,0},{98,81,73,73,70},{34,65,73,73,54},
    {24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,1,113,9,7},
    {54,73,73,73,54},{6,73,73,41,30},
    {126,9,9,9,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},
    {127,73,73,73,65},{127,9,9,9,1},{62,65,73,73,58},{127,8,8,8,127},
    {0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},{127,64,64,64,64},
    {127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},{127,9,9,9,6},
    {62,65,81,33,94},{127,9,25,41,70},{38,73,73,73,50},{1,1,127,1,1},
    {63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},{99,20,8,20,99},
    {3,4,120,4,3},{97,81,73,69,67},{0,96,96,0,0},{8,8,62,8,8},
    {8,8,8,8,8},{124,4,120,4,120},{68,100,84,76,68},{96,88,70,88,96}
};
static_assert(sizeof(glyphs) / sizeof(glyphs[0]) == sizeof(alphabet)-1, "font");

int width(const char *s, int zoom = 1) {
    return (6 * (int)strlen(s) - 1) * zoom;
}

void label(int x, int y, const char *s, int zoom = 1, bool white = true) {
    for (; *s; ++s, x += 6 * zoom) {
        const char *g = strchr(alphabet, *s);
        if (!g) continue;
        for (int col = 0; col < 5; ++col) {
            uint8_t bits = glyphs[g - alphabet][col];
            for (int row = 0; row < 7; ++row) {
                if (!(bits & (1u << row))) continue;
                for (int a = 0; a < zoom; ++a)
                    for (int b = 0; b < zoom; ++b)
                        pixel(x + col * zoom + a, y + row * zoom + b, white);
            }
        }
    }
}

void center(int y, const char *s, int zoom = 1) {
    label((128 - width(s, zoom)) / 2, y, s, zoom);
}

void sprout(int x, int y, int zoom = 1) {
    const uint16_t rows[] = {
        0x000F,0x003E,0x007C,0x606C,0x7868,0x7C70,0x3EC0,
        0x1AC0,0x0FC0,0x0180,0x0100,0x0100,0x07E0
    };
    for (int j = 0; j < 13; ++j)
        for (int i = 0; i < 15; ++i)
            if (rows[j] & (1u << (14-i)))
                for (int a = 0; a < zoom; ++a)
                    for (int b = 0; b < zoom; ++b)
                        pixel(x + i*zoom + a, y + j*zoom + b);
}

void badge(const char *s) {
    for (int y = 0; y < 15; ++y) {
        int edge = y < 7 ? y : 14 - y;
        int inset = edge == 0 ? 4 : edge == 1 ? 2 : edge < 4 ? 1 : 0;
        for (int x = 99 + inset; x <= 126 - inset; ++x) pixel(x,y);
    }
    label(107, 4, s, 1, false);
}

// About 7.6 seconds of filtered voltage deviation. Keep values in mV so
// every point is redrawn at the same scale, even after a large excursion.
const int COUNT = 120;
float history[COUNT];
int used = 0;
float span = 0.25f;
void graph() {
    if (used < COUNT) ++used;
    else memmove(history, history + 1, (used - 1) * sizeof(float));
    history[used - 1] = deltaMV;
    float peak = fmaxf(0.10f, NOTE_TRIGGER_MV);
    for (int i = 0; i < used; ++i) peak = fmaxf(peak, fabsf(history[i]));
    span = fmaxf(peak * 1.08f, span * 0.955f);

    const int mid = 34;
    for (int x = 2; x < 127; x += 5) pixel(x, mid);
    for (int y = 20; y <= 48; y += 14) {
        pixel(0,y); pixel(1,y); pixel(126,y); pixel(127,y);
    }
    int prev = mid;
    for (int i = 0; i < used; ++i) {
        int x = 123 - used + i;
        int y = mid - (int)lroundf(15 * history[i] / span);
        if (i == 0) prev = y;
        while (prev != y) {
            prev += prev < y ? 1 : -1;
            pixel(x, prev);
        }
        pixel(x, y);
    }
    // Solid, rounded marker at the live edge.
    for (int y = -2; y <= 2; ++y)
        for (int x = -2; x <= 2; ++x)
            if (x*x + y*y <= 5) pixel(122+x, prev+y);
}

void draw(uint32_t now) {
    memset(frame, 0, sizeof(frame));
    char buf[24];
    if (plantConnected && !calibrationMode && initialized && !saturated) {
        sprout(1,1);
        label(21,4, manualMode ? "TEST" : "LIVE");
        snprintf(buf, sizeof(buf), "%.0f Hz", frequency);
        label(92 - width(buf),4,buf);
        badge(NOTE_NAME[soundingNote]);
        graph();
        snprintf(buf, sizeof(buf), "%.2f mV", filteredMV);
        label(1,56,buf);
        // Use fewer decimals for large swings to fit both fields.
        snprintf(buf, sizeof(buf), fabsf(deltaMV) < 9.99f ? "%+.3f mV" :
                 fabsf(deltaMV) < 99.9f ? "%+.2f mV" : "%+.1f mV", deltaMV);
        int x = 127 - width(buf);
        label(x-8,56,"^"); // delta symbol
        label(x,56,buf);
        return;
    }
    used = 0;
    span = 0.25f;
    if (autoCalPending) {
        uint32_t elapsed = now - autoCalStart;
        uint32_t left = elapsed >= AUTO_CAL_DELAY_MS ? 0 : AUTO_CAL_DELAY_MS - elapsed;
        center(4, "CONNECT PLANT");
        snprintf(buf,sizeof(buf), "%lu S", (unsigned long)((left + 999) / 1000));
        center(23,buf,2);
        int fill = 110 * (AUTO_CAL_DELAY_MS - left) / AUTO_CAL_DELAY_MS;
        for (int x = 0; x < 110; ++x)
            for (int y = 0; y < 5; ++y)
                if (x < fill || y == 0 || y == 4 || x == 109 || x == 0)
                    pixel(9+x, 51+y);
        return;
    }
    sprout(49, 2, 2);
    if (saturated || !initialized) {
        center(36, saturated ? "ADC LIMIT" : "NO DATA");
        center(51, saturated ? "CHECK INPUT" : "CHECK ADS1115");
    } else if (calibrationMode || !calibrated) {
        center(36, calibrationMode ? "RETRY CALIBRATION" : "CALIBRATION");
        center(51, "UNCLIP + PRESS BTN");
    } else {
        center(35, settling ? "READING" : "READY", 2);
        center(56, settling ? "HOLD STEADY" : "CONNECT PLANT");
    }
}

// The audio loop writes 128 frames every 8 ms. Spread a refresh over eight
// iterations rather than blocking on the whole 1 KiB buffer. Skip clean pages.
void update() {
    if (!address) return;
    uint32_t now = millis();
    if (page >= 8) {
        if (now - lastFrame < 64) return;
        lastFrame = now;
        draw(now);
        page = 0;
    }
    if (memcmp(frame[page], sent[page], 128) && !sendPage(page)) {
        disable();
        return;
    }
    ++page;
}
} // namespace Display


// =====================================================
// SETUP
// =====================================================

void setup() {

    Serial.begin(115200);
    setupStatusLED();
    updateStatusLED();

    delay(1000);


    // Initialize buttons

    initButton(openButton);


    // Initialize I2C

    Wire.begin(
        I2C_SDA,
        I2C_SCL,
        100000
    );


    Display::begin();

    // Initialize ADS1115

    if (!ads.begin(0x48, &Wire)) {

        Serial.println(
            "ERROR: ADS1115 not detected!"
        );

        while (true) {
            Display::update();
            updateStatusLED();
            delay(10);
        }
    }


    // ADS1115 settings

    ads.setGain(GAIN_FOUR);

    ads.setDataRate(
        RATE_ADS1115_475SPS
    );


    // Initialize calibration storage

    prefs.begin(
        "plantdiff",
        false
    );


    // Load previous calibration

    openMV = prefs.getFloat("open", 0);

    connectedMV = prefs.getFloat("connected", 0);

    calibrated =
        prefs.getBool("valid", false) &&
        isfinite(openMV) && isfinite(connectedMV) &&
        fabsf(connectedMV - openMV) >= MIN_CAL_GAP;

    openCaptured = calibrated;
    if (calibrated) useMeasuredCalibration();


    // Initialize audio

    setupI2S();


    // Start first ADC conversion

    ads.startADCReading(
        ADS1X15_REG_CONFIG_MUX_DIFF_0_1,
        false
    );


    lastSample = millis();

    lastPrint = millis();


    // Startup messages

    Serial.println();

    Serial.println(
        "================================"
    );

    Serial.println(
        "       PLANT SOUND V4 + OLED + TRIM"
    );

    Serial.println(
        "================================"
    );

    Serial.println(
        "ADS1115 Differential Mode: A0-A1"
    );

    Serial.println(
        "MAX98357A I2S Audio Initialized"
    );

    Serial.println();

    Serial.println("CALIBRATION CONTROLS:");
    Serial.println("[ / ] open -/+ 0.25 mV, - / + connected -/+ 0.25 mV");
    Serial.println("r: clear offsets in RAM, b: print stored and active values");

    Serial.println(
        "GPIO21 Button / Serial 'o' : Start auto calibration"
    );

    Serial.println(
        "Connect plant within 15 seconds; CAL is automatic"
    );

    Serial.println(
        "Serial 't'               : Toggle manual audio"
    );

    Serial.println();


    if (calibrated) {

        Serial.println(
            "Previous calibration loaded."
        );

        Serial.printf(
            "Open: %.4f mV | Connected: %.4f mV\n",
            openMV,
            connectedMV
        );
    }

    else {

        Serial.println(
            "No valid calibration. Please calibrate."
        );
    }

    Serial.println(
        "================================"
    );
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

    // Read ADC

    updateADC();

    // Transfer one OLED page while the next ADC conversion runs.
    Display::update();


    // Process physical buttons

    handleButtons();


    // Process serial commands

    handleSerial();


    // ADC watchdog

    if (millis() - lastSample > 200) {

        plantConnected = false;

        connectionDetected = false;

        activityDetected = false;

        connectionPending = false;
        pitchCandidate = -1;
        tapDetector.reset();
        settling = false;
        initialized = false;
    }


    // Capture connected voltage when the 15-second countdown expires.
    updateAutoCalibration();

    // Update status LED without blocking audio or ADC.
    updateStatusLED();

    // Generate audio

    generateAudio();


    // Serial monitoring

    if (millis() - lastPrint >= 100) {

        lastPrint = millis();

        Serial.printf(

            "ADC: %d | "
            "Voltage: %.4f mV | "
            "Filtered: %.4f mV | "
            "Baseline: %.4f mV | "
            "Delta: %+.4f mV | "
            "Freq: %.1f Hz | "
            "FastPeak: %.4f mV | TapGate: %.4f mV | Taps: %lu | "
            "Connection: %d | Edges: %lu | "
            "Activity: %d | "
            "Manual: %d | CalMode: %d | %s\n",

            rawADC,

            signalMV,

            filteredMV,

            baselineMV,

            deltaMV,

            plantConnected ? frequency : 0.0f,
            tapDetector.peak, tapDetector.threshold, (unsigned long)tapDetector.count,

            connectionDetected, (unsigned long)connectionEdges,

            activityDetected,

            manualMode,
            calibrationMode,

            saturated ? "SATURATED" :

            !initialized ? "NO DATA" :

            calibrationMode ? (autoCalPending ? "CALIBRATING" : "CAL FAILED - RETRY") :

            !calibrated && !manualMode
                ? "CALIBRATE" :

            settling ? "SETTLING" :

            plantConnected
                ? "PLAYING" : "MUTED"
        );
        tapDetector.peak = 0.0f;
    }
}
