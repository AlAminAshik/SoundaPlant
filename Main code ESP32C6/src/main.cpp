
// #include <Arduino.h>
// #include "driver/i2s_std.h"

// #define I2S_BCLK 4
// #define I2S_LRC  5
// #define I2S_DOUT 6
// #define SAMPLE_RATE 44100

// extern const uint8_t audio_start[]
//     asm("_binary_audioJuice_pcm_start");

// extern const uint8_t audio_end[]
//     asm("_binary_audioJuice_pcm_end");

// i2s_chan_handle_t tx_handle = nullptr;

// size_t audioSize = audio_end - audio_start;
// size_t audioOffset = 0;

// bool playing = false;
// int volume = 2;

// int16_t audioBuffer[512];

// void setupI2S() {
//     i2s_chan_config_t chan_cfg =
//         I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);

//     ESP_ERROR_CHECK(
//         i2s_new_channel(&chan_cfg, &tx_handle, NULL)
//     );

//     i2s_std_config_t std_cfg = {
//         .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),

//         .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
//             I2S_DATA_BIT_WIDTH_16BIT,
//             I2S_SLOT_MODE_STEREO
//         ),

//         .gpio_cfg = {
//             .mclk = I2S_GPIO_UNUSED,
//             .bclk = (gpio_num_t)I2S_BCLK,
//             .ws = (gpio_num_t)I2S_LRC,
//             .dout = (gpio_num_t)I2S_DOUT,
//             .din = I2S_GPIO_UNUSED,
//             .invert_flags = {
//                 .mclk_inv = false,
//                 .bclk_inv = false,
//                 .ws_inv = false
//             }
//         }
//     };

//     ESP_ERROR_CHECK(
//         i2s_channel_init_std_mode(tx_handle, &std_cfg)
//     );

//     ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
// }

// void setup() {
//     Serial.begin(115200);
//     delay(1000);

//     setupI2S();

//     Serial.println("p: Play audio");
//     Serial.println("1: 2% volume");
//     Serial.println("2: 100% volume");
// }

// void loop() {

//     while (Serial.available()) {
//         char cmd = Serial.read();

//         if (cmd == 'p') {
//             audioOffset = 0;
//             playing = true;
//             Serial.println("Playing audio");
//         }

//         else if (cmd == '1') {
//             volume = 2;
//             Serial.println("Volume: 2%");
//         }

//         else if (cmd == '2') {
//             volume = 100;
//             Serial.println("Volume: 100%");
//         }
//     }

//     memset(audioBuffer, 0, sizeof(audioBuffer));

//     if (playing) {
//         for (int i = 0; i < 512; i++) {

//             if (audioOffset + 1 >= audioSize) {
//                 playing = false;
//                 Serial.println("Playback finished");
//                 break;
//             }

//             int16_t sample = (int16_t)(
//                 (uint16_t)audio_start[audioOffset] |
//                 ((uint16_t)audio_start[audioOffset + 1] << 8)
//             );

//             audioBuffer[i] = (int32_t)sample * volume / 100;

//             audioOffset += 2;
//         }
//     }

//     size_t written = 0;

//     i2s_channel_write(
//         tx_handle,
//         audioBuffer,
//         sizeof(audioBuffer),
//         &written,
//         portMAX_DELAY
//     );
// }
