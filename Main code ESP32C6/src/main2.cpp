
#include <Arduino.h>
#include "driver/i2s_std.h"
#include <math.h>

#define I2S_BCLK 4
#define I2S_LRC  5
#define I2S_DOUT 7
#define ADC_PIN  6

#define SAMPLE_RATE 16000
#define BUFFER_FRAMES 128

// Frequency settings
const float MIN_MV = 20.0;
const float MAX_MV = 80.0;
const float MIN_FREQ = 50.0;
const float MAX_FREQ = 800.0;

const float VOLUME = 0.10;
const float FILTER_ALPHA = 0.2;
const float PI2 = 6.28318530718;

// Connection detection settings
const float CONNECT_MV = 47.8;
const float DISCONNECT_MV = 47.4;

const int WINDOW_SIZE = 20;
float voltageHistory[WINDOW_SIZE] = {0};

int historyIndex = 0;
int historyCount = 0;

float voltageSum = 0;
float averageMV = 0;

bool plantConnected = false;

i2s_chan_handle_t tx_handle = nullptr;

int16_t audioBuffer[BUFFER_FRAMES * 2];

float phase = 0;
float frequency = 800;
float filteredMV = 0;
float currentVolume = 0;

unsigned long lastPrint = 0;

void setupI2S() {

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);

    chan_cfg.dma_desc_num = 4;
    chan_cfg.dma_frame_num = BUFFER_FRAMES;

    ESP_ERROR_CHECK(
        i2s_new_channel(&chan_cfg, &tx_handle, NULL)
    );

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),

        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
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
        i2s_channel_init_std_mode(tx_handle, &std_cfg)
    );

    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
}

float readVoltage() {

    uint32_t total = 0;

    for (int i = 0; i < 8; i++) {
        total += analogReadMilliVolts(ADC_PIN);
    }

    return total / 8.0f;
}

void detectPlant(float voltage) {

    voltageSum -= voltageHistory[historyIndex];

    voltageHistory[historyIndex] = voltage;

    voltageSum += voltage;

    historyIndex = (historyIndex + 1) % WINDOW_SIZE;

    if (historyCount < WINDOW_SIZE) {
        historyCount++;
    }

    averageMV = voltageSum / historyCount;

    if (historyCount < WINDOW_SIZE) {
        plantConnected = false;
        return;
    }

    // Connection detection with hysteresis
    if (!plantConnected && averageMV >= CONNECT_MV) {
        plantConnected = true;
    }

    else if (plantConnected && averageMV <= DISCONNECT_MV) {
        plantConnected = false;
    }
}

void setup() {

    Serial.begin(115200);
    delay(1000);

    analogReadResolution(12);
    analogSetPinAttenuation(ADC_PIN, ADC_0db);

    filteredMV = readVoltage();

    setupI2S();

    Serial.println("Plant audio system started");
    Serial.println("Waiting for plant connection...");
}

void loop() {

    int rawADC = analogRead(ADC_PIN);
    float voltageMV = readVoltage();

    // Fast filter for sound frequency
    filteredMV += FILTER_ALPHA * (voltageMV - filteredMV);

    float ratio = (filteredMV - MIN_MV) /
                  (MAX_MV - MIN_MV);

    ratio = constrain(ratio, 0.0f, 1.0f);

    frequency = MIN_FREQ + ratio * (MAX_FREQ - MIN_FREQ);

    // Connection detection every 100 ms
    if (millis() - lastPrint >= 100) {

        lastPrint = millis();

        detectPlant(filteredMV);

        Serial.printf(
            "ADC: %d | Voltage: %.2f mV | Filtered: %.2f mV | Avg: %.2f mV | Freq: %.1f Hz | %s\n",
            rawADC,
            voltageMV,
            filteredMV,
            averageMV,
            plantConnected ? frequency : 0.0f,
            plantConnected ? "CONNECTED" : "MUTED"
        );
    }

    // Enable or mute audio
    float targetVolume = plantConnected ? VOLUME : 0.0f;

    float phaseStep = PI2 * frequency / SAMPLE_RATE;

    for (int i = 0; i < BUFFER_FRAMES; i++) {

        // Smooth volume transition
        currentVolume += 0.002f *
                         (targetVolume - currentVolume);

        if (!plantConnected && currentVolume < 0.0001f) {
            currentVolume = 0;
        }

        int16_t sample = (int16_t)(
            sinf(phase) * 32767.0f * currentVolume
        );

        audioBuffer[i * 2] = sample;
        audioBuffer[i * 2 + 1] = sample;

        phase += phaseStep;

        if (phase >= PI2) {
            phase -= PI2;
        }
    }

    size_t written = 0;

    ESP_ERROR_CHECK(
        i2s_channel_write(
            tx_handle,
            audioBuffer,
            sizeof(audioBuffer),
            &written,
            portMAX_DELAY
        )
    );
}
