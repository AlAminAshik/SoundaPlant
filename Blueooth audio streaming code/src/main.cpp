// This code loads the audioJuice.pcm file into PSRAM and plays it when the button is pressed.
// It also allows you to scan for Bluetooth devices, pair with a speaker, and unpair from a speaker using serial commands.
// The audio was created from an mp3 file using `ffmpeg -i sample.mp3 -t 5 -ar 44100 -ac 2 -c:a pcm_s16le -f s16le sample.pcm` (first 5 seconds of the mp3 file).
// it is not necessary to load audio into PSRAM, but it is done here to demonstrate how to use PSRAM for audio playback.

#include <Arduino.h>
#include "bluetooth.h"

#define BUTTON_PIN 23

void setup()
{
    Serial.begin(115200);
    Serial.setTimeout(100);

    pinMode(BUTTON_PIN, INPUT_PULLUP);

    audioSetup();
    bluetoothSetup();

    Serial.println("\nAvailable commands:");
    Serial.println("scan");
    Serial.println("pair <MAC>");
    Serial.println("unpair <MAC>");
}

void loop()
{
    if (Serial.available())
    {
        String command = Serial.readStringUntil('\n');
        bluetoothCommand(command);
    }

    bluetoothLoop();

    static bool lastReading = HIGH;
    static bool buttonState = HIGH;
    static unsigned long debounceTime = 0;

    bool reading = digitalRead(BUTTON_PIN);

    if (reading != lastReading)
        debounceTime = millis();

    if (millis() - debounceTime > 30 &&
        reading != buttonState)
    {
        buttonState = reading;

        if (buttonState == LOW)
        {
            if (audioReady)
            {
                playAudio();
                Serial.println("Playing audio...");
            }
            else
            {
                Serial.println("Speaker not ready.");
            }
        }
    }

    lastReading = reading;

    delay(5);
}