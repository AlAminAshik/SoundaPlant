#pragma once

#include <Arduino.h>
#include <atomic>
#include <esp_heap_caps.h>

extern const uint8_t audioStart[]
    asm("_binary_audioJuice_pcm_start");

extern const uint8_t audioEnd[]
    asm("_binary_audioJuice_pcm_end");

constexpr int SAMPLE_RATE = 44100;

const int AUDIO_LENGTH = (audioEnd - audioStart) / 4;
const size_t AUDIO_SIZE = AUDIO_LENGTH * 4;

uint8_t *audioBuffer = nullptr;

std::atomic<int> remainingSamples{0};

void audioSetup()
{
    Serial.printf("Total PSRAM: %u bytes\n", ESP.getPsramSize());
    Serial.printf("Free PSRAM: %u bytes\n", ESP.getFreePsram());
    Serial.printf("Audio size: %u bytes\n", AUDIO_SIZE);

    audioBuffer = (uint8_t *)heap_caps_malloc(
        AUDIO_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!audioBuffer)
    {
        Serial.println("PSRAM allocation failed!");
        return;
    }

    memcpy(audioBuffer, audioStart, AUDIO_SIZE);

    Serial.println("Audio loaded into PSRAM.");
    Serial.printf("Free PSRAM: %u bytes\n", ESP.getFreePsram());
}

void playAudio()
{
    if (audioBuffer)
        remainingSamples = AUDIO_LENGTH;
}

int32_t audioCallback(uint8_t *data, int32_t len)
{
    if (!data || len <= 0)
        return 0;

    int remaining = remainingSamples.load();
    int count;

    do {
        count = min((int)(len / 4), remaining);
    } while (!remainingSamples.compare_exchange_weak(
        remaining, remaining - count));

    int bytes = count * 4;
    int position = (AUDIO_LENGTH - remaining) * 4;

    if (bytes > 0 && audioBuffer)
        memcpy(data, audioBuffer + position, bytes);

    if (bytes < len)
        memset(data + bytes, 0, len - bytes);

    return len;
}