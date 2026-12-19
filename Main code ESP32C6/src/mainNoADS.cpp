
// #include <Arduino.h>
// #include <Preferences.h>
// #include "driver/i2s_std.h"
// #include <math.h>

// // ================= PIN CONFIGURATION =================

// #define PLANT_ADC       6

// #define I2S_BCLK        4
// #define I2S_LRC         5
// #define I2S_DOUT        7

// #define BTN_OPEN        21
// #define BTN_CONNECTED   22

// // ================= ADC CONFIGURATION =================

// constexpr int ADC_SAMPLES = 8;
// constexpr uint32_t SAMPLE_INTERVAL_US = 2000;

// #define ADC_ATTENUATION ADC_11db

// // ================= AUDIO CONFIGURATION ===============

// constexpr int AUDIO_SAMPLE_RATE = 16000;
// constexpr int AUDIO_BUFFER_SIZE = 64;

// constexpr float BASE_FREQ   = 600.0f;
// constexpr float MAX_FREQ    = 4000.0f;
// constexpr float SENSITIVITY = 150.0f;
// constexpr float VOLUME      = 0.10f;

// constexpr float TWO_PI_F = 6.28318530718f;

// // ================= SIGNAL PROCESSING =================

// constexpr float FAST_TAU     = 0.030f;
// constexpr float BASELINE_TAU = 20.0f;
// constexpr float DETECT_TAU   = 0.50f;

// constexpr float DEADBAND_MV = 2.0f;

// // ================= PLANT DETECTION ====================

// constexpr float CONNECT_THRESHOLD    = 0.65f;
// constexpr float DISCONNECT_THRESHOLD = 0.35f;

// constexpr uint32_t CONNECT_DELAY_MS    = 250;
// constexpr uint32_t DISCONNECT_DELAY_MS = 200;

// // ================= CALIBRATION ========================

// constexpr float MIN_CAL_GAP_MV = 8.0f;
// constexpr float CAL_NOISE_MULTIPLIER = 6.0f;

// constexpr uint32_t CAL_SETTLE_MS  = 300;
// constexpr uint32_t CAL_CAPTURE_MS = 1200;

// // ================= GLOBAL VARIABLES ==================

// Preferences preferences;

// float openVoltage = 0.0f;
// float connectedVoltage = 0.0f;
// float openNoise = 0.0f;

// bool openCalibrated = false;
// bool calibrated = false;
// bool plantConnected = false;

// float voltageMV = 0.0f;
// float filteredMV = 0.0f;
// float baselineMV = 0.0f;
// float detectionMV = 0.0f;

// float deltaMV = 0.0f;
// float connectionPosition = 0.0f;

// bool filtersInitialized = false;

// uint32_t lastSampleUS = 0;
// uint32_t lastPrintMS = 0;

// bool transitionPending = false;
// uint32_t transitionStartMS = 0;

// // ================= AUDIO VARIABLES ===================

// portMUX_TYPE audioMux = portMUX_INITIALIZER_UNLOCKED;

// float targetFrequency = 0.0f;

// i2s_chan_handle_t txHandle = nullptr;

// // ================= CALIBRATION VARIABLES =============

// enum CalibrationMode {
//     CAL_NONE,
//     CAL_OPEN,
//     CAL_CONNECTED
// };

// CalibrationMode calMode = CAL_NONE;

// uint32_t calStartMS = 0;

// double calMean = 0.0;
// double calM2 = 0.0;
// uint32_t calCount = 0;

// // ================= BUTTON VARIABLES ==================

// struct Button {
//     uint8_t pin;
//     bool lastReading;
//     bool stableState;
//     uint32_t lastChange;
// };

// Button openButton = {
//     BTN_OPEN, HIGH, HIGH, 0
// };

// Button connectedButton = {
//     BTN_CONNECTED, HIGH, HIGH, 0
// };

// // ================= ADC READING =======================

// float readPlantVoltage() {

//     uint32_t sum = 0;

//     for (int i = 0; i < ADC_SAMPLES; i++) {

//         sum += analogReadMilliVolts(PLANT_ADC);
//     }

//     return (float)sum / ADC_SAMPLES;
// }

// // ================= LOW PASS FILTER ===================

// float lowPass(float previous,
//               float input,
//               float dt,
//               float tau) {

//     float alpha = 1.0f - expf(-dt / tau);

//     return previous + alpha * (input - previous);
// }

// // ================= AUDIO CONTROL =====================

// void setAudioFrequency(float frequency) {

//     portENTER_CRITICAL(&audioMux);

//     targetFrequency = frequency;

//     portEXIT_CRITICAL(&audioMux);
// }

// float getAudioFrequency() {

//     float frequency;

//     portENTER_CRITICAL(&audioMux);

//     frequency = targetFrequency;

//     portEXIT_CRITICAL(&audioMux);

//     return frequency;
// }


// // ================= I2S SETUP =========================

// bool setupI2S() {

//     i2s_chan_config_t channelConfig =
//         I2S_CHANNEL_DEFAULT_CONFIG(
//             I2S_NUM_0,
//             I2S_ROLE_MASTER
//         );

//     channelConfig.dma_desc_num = 4;
//     channelConfig.dma_frame_num = AUDIO_BUFFER_SIZE;
//     channelConfig.auto_clear = true;

//     esp_err_t result = i2s_new_channel(
//         &channelConfig,
//         &txHandle,
//         nullptr
//     );

//     if (result != ESP_OK) {

//         Serial.printf(
//             "I2S channel creation failed: %s\n",
//             esp_err_to_name(result)
//         );

//         return false;
//     }

//     i2s_std_config_t config = {};

//     config.clk_cfg =
//         I2S_STD_CLK_DEFAULT_CONFIG(
//             AUDIO_SAMPLE_RATE
//         );

//     config.slot_cfg =
//         I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
//             I2S_DATA_BIT_WIDTH_16BIT,
//             I2S_SLOT_MODE_STEREO
//         );

//     config.gpio_cfg.mclk = GPIO_NUM_NC;
//     config.gpio_cfg.bclk = (gpio_num_t)I2S_BCLK;
//     config.gpio_cfg.ws   = (gpio_num_t)I2S_LRC;
//     config.gpio_cfg.dout = (gpio_num_t)I2S_DOUT;
//     config.gpio_cfg.din  = GPIO_NUM_NC;

//     config.gpio_cfg.invert_flags.mclk_inv = false;
//     config.gpio_cfg.invert_flags.bclk_inv = false;
//     config.gpio_cfg.invert_flags.ws_inv   = false;

//     result = i2s_channel_init_std_mode(
//         txHandle,
//         &config
//     );

//     if (result != ESP_OK) {

//         Serial.printf(
//             "I2S initialization failed: %s\n",
//             esp_err_to_name(result)
//         );

//         i2s_del_channel(txHandle);
//         txHandle = nullptr;

//         return false;
//     }

//     result = i2s_channel_enable(txHandle);

//     if (result != ESP_OK) {

//         Serial.printf(
//             "I2S enable failed: %s\n",
//             esp_err_to_name(result)
//         );

//         i2s_del_channel(txHandle);
//         txHandle = nullptr;

//         return false;
//     }

//     Serial.println("I2S initialized successfully.");

//     return true;
// }

// // ================= AUDIO GENERATION TASK =============


// // ================= AUDIO GENERATION TASK =============

// void audioTask(void *parameter) {

//     int16_t buffer[AUDIO_BUFFER_SIZE * 2];

//     float phase = 0.0f;
//     float amplitude = 0.0f;
//     float currentFrequency = BASE_FREQ;

//     const float fadeAlpha =
//         1.0f - expf(
//             -1.0f / (AUDIO_SAMPLE_RATE * 0.005f)
//         );

//     const float freqAlpha =
//         1.0f - expf(
//             -1.0f / (AUDIO_SAMPLE_RATE * 0.010f)
//         );

//     while (true) {

//         float frequency = getAudioFrequency();

//         float targetAmplitude =
//             (frequency > 0.0f)
//             ? 32767.0f * VOLUME
//             : 0.0f;

//         for (int i = 0; i < AUDIO_BUFFER_SIZE; i++) {

//             amplitude += fadeAlpha *
//                          (targetAmplitude - amplitude);

//             if (frequency > 0.0f) {

//                 currentFrequency += freqAlpha *
//                     (frequency - currentFrequency);
//             }

//             int16_t sample = 0;

//             if (amplitude > 1.0f) {

//                 sample = (int16_t)(
//                     sinf(phase) * amplitude
//                 );

//                 phase += TWO_PI_F *
//                          currentFrequency /
//                          AUDIO_SAMPLE_RATE;

//                 if (phase >= TWO_PI_F) {

//                     phase -= TWO_PI_F;
//                 }

//             } else {

//                 amplitude = 0.0f;
//                 phase = 0.0f;
//             }

//             buffer[i * 2] = sample;
//             buffer[i * 2 + 1] = sample;
//         }

//         size_t bytesWritten = 0;

//         esp_err_t result = i2s_channel_write(
//             txHandle,
//             buffer,
//             sizeof(buffer),
//             &bytesWritten,
//             100
//         );

//         if (result != ESP_OK) {

//             vTaskDelay(1);
//         }
//     }
// }


// // ================= SAVE CALIBRATION ==================

// void saveCalibration() {

//     preferences.putBool("valid", false);

//     preferences.putFloat("open", openVoltage);
//     preferences.putFloat("connected", connectedVoltage);
//     preferences.putFloat("noise", openNoise);

//     preferences.putBool("valid", calibrated);
// }

// // ================= LOAD CALIBRATION ==================

// void loadCalibration() {

//     calibrated = preferences.getBool("valid", false);

//     openVoltage =
//         preferences.getFloat("open", 0.0f);

//     connectedVoltage =
//         preferences.getFloat("connected", 0.0f);

//     openNoise =
//         preferences.getFloat("noise", 0.0f);

//     if (!isfinite(openVoltage) ||
//         !isfinite(connectedVoltage) ||
//         !isfinite(openNoise) ||
//         fabsf(connectedVoltage - openVoltage)
//             < MIN_CAL_GAP_MV) {

//         calibrated = false;
//     }

//     openCalibrated = calibrated;

//     if (calibrated) {

//         Serial.println("\nSaved calibration loaded.");

//         Serial.printf(
//             "Open voltage: %.3f mV\n",
//             openVoltage
//         );

//         Serial.printf(
//             "Connected voltage: %.3f mV\n",
//             connectedVoltage
//         );

//         Serial.printf(
//             "Open noise: %.3f mV\n",
//             openNoise
//         );

//     } else {

//         Serial.println("\nNo valid calibration found.");
//         Serial.println("Perform open calibration first.");
//     }
// }

// // ================= RESET SIGNAL STATE ================

// void resetSignalState() {

//     plantConnected = false;
//     transitionPending = false;
//     filtersInitialized = false;

//     deltaMV = 0.0f;
//     connectionPosition = 0.0f;

//     setAudioFrequency(0.0f);
// }

// // ================= START CALIBRATION =================

// void startCalibration(CalibrationMode mode) {

//     if (calMode != CAL_NONE) {

//         Serial.println("Calibration already running.");
//         return;
//     }

//     if (mode == CAL_CONNECTED && !openCalibrated) {

//         Serial.println(
//             "ERROR: Perform open calibration first!"
//         );

//         return;
//     }

//     resetSignalState();

//     calibrated = false;

//     preferences.putBool("valid", false);

//     calMode = mode;
//     calStartMS = millis();

//     calMean = 0.0;
//     calM2 = 0.0;
//     calCount = 0;

//     if (mode == CAL_OPEN) {

//         openCalibrated = false;

//         Serial.println("\nCalibrating OPEN CIRCUIT...");
//         Serial.println("Keep electrodes disconnected.");

//     } else {

//         Serial.println("\nCalibrating CONNECTED PLANT...");
//         Serial.println("Keep the plant undisturbed.");
//     }
// }

// // ================= FINISH CALIBRATION ================

// void finishCalibration() {

//     CalibrationMode finishedMode = calMode;

//     calMode = CAL_NONE;

//     if (calCount < 50) {

//         Serial.println(
//             "Calibration failed: insufficient samples."
//         );

//         return;
//     }

//     float average = (float)calMean;

//     float variance = (float)(
//         calM2 / (calCount - 1)
//     );

//     float noise = sqrtf(fmaxf(variance, 0.0f));

//     Serial.printf(
//         "Average: %.3f mV | Noise SD: %.3f mV\n",
//         average,
//         noise
//     );

//     if (finishedMode == CAL_OPEN) {

//         openVoltage = average;
//         openNoise = noise;

//         openCalibrated = true;

//         Serial.printf(
//             "Open calibration successful: %.3f mV\n",
//             openVoltage
//         );

//         Serial.println(
//             "Connect the plant and press C button."
//         );

//     } else {

//         float gap = fabsf(average - openVoltage);

//         float requiredGap = fmaxf(
//             MIN_CAL_GAP_MV,
//             CAL_NOISE_MULTIPLIER *
//             fmaxf(openNoise, noise)
//         );

//         Serial.printf(
//             "Calibration gap: %.3f mV\n",
//             gap
//         );

//         Serial.printf(
//             "Required gap: %.3f mV\n",
//             requiredGap
//         );

//         if (gap < requiredGap) {

//             calibrated = false;

//             Serial.println(
//                 "ERROR: Calibration difference too small "
//                 "or signal too noisy!"
//             );

//             return;
//         }

//         connectedVoltage = average;

//         calibrated = true;

//         saveCalibration();

//         Serial.println(
//             "Connected calibration successful."
//         );

//         Serial.println(
//             "Calibration saved to flash."
//         );
//     }

//     resetSignalState();
// }

// // ================= CALIBRATION PROCESS ===============

// void processCalibration(float voltage) {

//     uint32_t elapsed = millis() - calStartMS;

//     if (elapsed < CAL_SETTLE_MS) {

//         return;
//     }

//     if (elapsed < CAL_SETTLE_MS + CAL_CAPTURE_MS) {

//         calCount++;

//         double difference = voltage - calMean;

//         calMean += difference / calCount;

//         calM2 += difference * (voltage - calMean);

//     } else {

//         finishCalibration();
//     }
// }

// // ================= BUTTON DEBOUNCE ===================

// bool buttonPressed(Button &button) {

//     bool reading = digitalRead(button.pin);

//     if (reading != button.lastReading) {

//         button.lastChange = millis();
//         button.lastReading = reading;
//     }

//     if (millis() - button.lastChange >= 35) {

//         if (reading != button.stableState) {

//             button.stableState = reading;

//             if (reading == LOW) {

//                 return true;
//             }
//         }
//     }

//     return false;
// }

// void processButtons() {

//     if (buttonPressed(openButton)) {

//         startCalibration(CAL_OPEN);
//     }

//     if (buttonPressed(connectedButton)) {

//         startCalibration(CAL_CONNECTED);
//     }
// }

// // ================= SERIAL COMMANDS ===================

// void processSerial() {

//     while (Serial.available()) {

//         char command = Serial.read();

//         if (command == 'o' || command == 'O') {

//             startCalibration(CAL_OPEN);

//         } else if (command == 'c' || command == 'C') {

//             startCalibration(CAL_CONNECTED);

//         } else if (command == 'r' || command == 'R') {

//             preferences.clear();

//             calibrated = false;
//             openCalibrated = false;

//             openVoltage = 0.0f;
//             connectedVoltage = 0.0f;
//             openNoise = 0.0f;

//             calMode = CAL_NONE;

//             resetSignalState();

//             Serial.println("Calibration erased.");
//         }
//     }
// }

// // ================= PLANT DETECTION ===================

// void detectPlant() {

//     if (!calibrated) {

//         plantConnected = false;
//         transitionPending = false;
//         connectionPosition = 0.0f;

//         return;
//     }

//     float gap = connectedVoltage - openVoltage;

//     connectionPosition =
//         (detectionMV - openVoltage) / gap;

//     bool candidate;

//     if (!plantConnected) {

//         candidate =
//             connectionPosition >= CONNECT_THRESHOLD;

//     } else {

//         candidate =
//             connectionPosition > DISCONNECT_THRESHOLD;
//     }

//     if (candidate == plantConnected) {

//         transitionPending = false;

//         return;
//     }

//     if (!transitionPending) {

//         transitionPending = true;
//         transitionStartMS = millis();
//     }

//     uint32_t requiredDelay =
//         candidate
//         ? CONNECT_DELAY_MS
//         : DISCONNECT_DELAY_MS;

//     if (millis() - transitionStartMS >= requiredDelay) {

//         plantConnected = candidate;

//         transitionPending = false;

//         baselineMV = filteredMV;
//         deltaMV = 0.0f;

//         if (plantConnected) {

//             Serial.println("\nPLANT CONNECTED");

//         } else {

//             setAudioFrequency(0.0f);

//             Serial.println("\nPLANT DISCONNECTED");
//         }
//     }
// }

// // ================= SIGNAL PROCESSING =================

// void processSignal(float voltage, float dt) {

//     if (!filtersInitialized) {

//         filteredMV = voltage;
//         baselineMV = voltage;
//         detectionMV = voltage;

//         filtersInitialized = true;
//     }

//     // Fast filter for audio response

//     filteredMV = lowPass(
//         filteredMV,
//         voltage,
//         dt,
//         FAST_TAU
//     );

//     // Slow filter for plant detection

//     detectionMV = lowPass(
//         detectionMV,
//         voltage,
//         dt,
//         DETECT_TAU
//     );

//     detectPlant();

//     // Keep muted if no plant is connected

//     if (!calibrated ||
//         !plantConnected ||
//         connectionPosition <= DISCONNECT_THRESHOLD) {

//         baselineMV = filteredMV;
//         deltaMV = 0.0f;

//         setAudioFrequency(0.0f);

//         return;
//     }

//     // Track natural baseline drift

//     baselineMV = lowPass(
//         baselineMV,
//         filteredMV,
//         dt,
//         BASELINE_TAU
//     );

//     deltaMV = filteredMV - baselineMV;

//     float magnitude = fabsf(deltaMV);

//     // Ignore small ADC fluctuations

//     if (magnitude <= DEADBAND_MV) {

//         setAudioFrequency(0.0f);

//         return;
//     }

//     // Convert voltage change to sound frequency

//     float frequency =
//         BASE_FREQ +
//         (magnitude - DEADBAND_MV) * SENSITIVITY;

//     frequency = constrain(
//         frequency,
//         BASE_FREQ,
//         MAX_FREQ
//     );

//     setAudioFrequency(frequency);
// }

// // ================= SERIAL MONITOR ====================

// void printStatus() {

//     if (millis() - lastPrintMS < 200) {

//         return;
//     }

//     lastPrintMS = millis();

//     if (calMode != CAL_NONE) {

//         return;
//     }

//     int rawADC = analogRead(PLANT_ADC);

//     float frequency = getAudioFrequency();

//     const char *status;

//     if (!calibrated) {

//         status = "NOT CALIBRATED";

//     } else if (!plantConnected) {

//         status = "NO PLANT";

//     } else if (frequency <= 0.0f) {

//         status = "MUTED";

//     } else {

//         status = "PLAYING";
//     }

//     Serial.printf(
//         "ADC: %4d | "
//         "Voltage: %.3f mV | "
//         "Filtered: %.3f mV | "
//         "Baseline: %.3f mV | "
//         "Delta: %+.3f mV | "
//         "Detect: %.3f mV | "
//         "Position: %.2f | "
//         "Freq: %.1f Hz | %s\n",

//         rawADC,
//         voltageMV,
//         filteredMV,
//         baselineMV,
//         deltaMV,
//         detectionMV,
//         connectionPosition,
//         frequency,
//         status
//     );
// }

// // ================= SETUP =============================

// void setup() {

//     Serial.begin(115200);

//     delay(500);

//     pinMode(PLANT_ADC, INPUT);

//     pinMode(BTN_OPEN, INPUT_PULLUP);
//     pinMode(BTN_CONNECTED, INPUT_PULLUP);

//     analogReadResolution(12);

//     analogSetPinAttenuation(
//         PLANT_ADC,
//         ADC_ATTENUATION
//     );

//     preferences.begin("plant-c6-adc", false);

//     loadCalibration();

//     if (!setupI2S()) {

//         Serial.println("Audio initialization failed.");

//         while (true) {

//             delay(1000);
//         }
//     }

//     if (xTaskCreate(
//             audioTask,
//             "AudioTask",
//             4096,
//             NULL,
//             2,
//             NULL) != pdPASS) {

//         Serial.println("Audio task creation failed.");

//         while (true) {

//             delay(1000);
//         }
//     }

//     Serial.println("\n=================================");
//     Serial.println("     PLANT SOUND - ESP32-C6");
//     Serial.println("=================================");

//     Serial.println("o : Open circuit calibration");
//     Serial.println("c : Connected plant calibration");
//     Serial.println("r : Reset saved calibration");

//     Serial.println("ADC: GPIO6, 12-bit");
//     Serial.println("MAX98357 I2S audio enabled.");
//     Serial.println("ADS1115 not required.");

//     lastSampleUS = micros();
// }

// // ================= MAIN LOOP =========================

// void loop() {

//     processSerial();

//     processButtons();

//     uint32_t now = micros();

//     if (now - lastSampleUS >= SAMPLE_INTERVAL_US) {

//         float dt =
//             (now - lastSampleUS) / 1000000.0f;

//         lastSampleUS = now;

//         voltageMV = readPlantVoltage();

//         if (calMode != CAL_NONE) {

//             processCalibration(voltageMV);

//         } else {

//             processSignal(voltageMV, dt);
//         }
//     }

//     printStatus();

//     delay(1);
// }
