#pragma once

#include <Arduino.h>
#include <esp32-hal-bt.h>
#include <esp_bt_main.h>
#include <esp_bt_device.h>
#include <esp_gap_bt_api.h>
#include <esp_a2dp_api.h>
#include "audio.h"

enum BTState {
    BOOTING, IDLE, SCANNING, CONNECTING,
    CONNECTED, DISCONNECTING, REMOVING
};

std::atomic<BTState> btState{BOOTING};
std::atomic<bool> audioReady{false};

esp_bd_addr_t speakerAddress = {0};

void removeBond(uint8_t *address)
{
    btState = REMOVING;

    if (esp_bt_gap_remove_bond_device(address) != ESP_OK)
    {
        Serial.println("Unpair request failed.");
        btState = IDLE;
    }
}

// Bluetooth discovery and pairing events
void gapCallback(esp_bt_gap_cb_event_t event,
                 esp_bt_gap_cb_param_t *param)
{
    switch (event)
    {
        case ESP_BT_GAP_DISC_RES_EVT:
        {
            char name[249] = "Unknown";

            for (int i = 0; i < param->disc_res.num_prop; i++)
            {
                auto &p = param->disc_res.prop[i];

                if (p.type == ESP_BT_GAP_DEV_PROP_BDNAME)
                {
                    int n = min(p.len, 248);
                    memcpy(name, p.val, n);
                    name[n] = '\0';
                }

                if (p.type == ESP_BT_GAP_DEV_PROP_EIR)
                {
                    uint8_t length = 0;
                    uint8_t *eir = (uint8_t *)p.val;

                    uint8_t *n = esp_bt_gap_resolve_eir_data(
                        eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME,
                        &length);

                    if (!n)
                        n = esp_bt_gap_resolve_eir_data(
                            eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME,
                            &length);

                    if (n)
                    {
                        memcpy(name, n, length);
                        name[length] = '\0';
                    }
                }
            }

            uint8_t *a = param->disc_res.bda;

            Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X  %s\n",
                          a[0], a[1], a[2],
                          a[3], a[4], a[5], name);
            break;
        }

        case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:

            if (param->disc_st_chg.state ==
                ESP_BT_GAP_DISCOVERY_STOPPED)
            {
                btState = IDLE;
                Serial.println("Scan complete.");
            }
            break;

        case ESP_BT_GAP_CFM_REQ_EVT:

            esp_bt_gap_ssp_confirm_reply(
                param->cfm_req.bda,
                btState == CONNECTING);
            break;

        case ESP_BT_GAP_PIN_REQ_EVT:
        {
            esp_bt_pin_code_t pin = {
                '0', '0', '0', '0'
            };

            bool accept = btState == CONNECTING &&
                          !param->pin_req.min_16_digit;

            esp_bt_gap_pin_reply(
                param->pin_req.bda, accept, 4, pin);
            break;
        }

        case ESP_BT_GAP_AUTH_CMPL_EVT:

            Serial.println(
                param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS
                ? "Authentication successful."
                : "Authentication failed.");
            break;

        case ESP_BT_GAP_REMOVE_BOND_DEV_COMPLETE_EVT:

            Serial.println(
                param->remove_bond_dev_cmpl.status ==
                ESP_BT_STATUS_SUCCESS
                ? "Device unpaired."
                : "Could not remove bond.");

            btState = IDLE;
            break;

        default:
            break;
    }
}

// Bluetooth audio connection events
void a2dpCallback(esp_a2d_cb_event_t event,
                  esp_a2d_cb_param_t *param)
{
    if (event == ESP_A2D_PROF_STATE_EVT)
    {
        if (param->a2d_prof_stat.init_state ==
            ESP_A2D_INIT_SUCCESS)
        {
            btState = IDLE;
            Serial.println("Bluetooth ready.");
        }
    }

    if (event == ESP_A2D_CONNECTION_STATE_EVT)
    {
        if (param->conn_stat.state ==
            ESP_A2D_CONNECTION_STATE_CONNECTED)
        {
            btState = CONNECTED;
            Serial.println("Speaker connected.");
        }

        if (param->conn_stat.state ==
            ESP_A2D_CONNECTION_STATE_DISCONNECTED)
        {
            audioReady = false;
            remainingSamples = 0;

            Serial.println("Speaker disconnected.");

            if (btState == DISCONNECTING)
                removeBond(speakerAddress);
            else
                btState = IDLE;
        }
    }

    if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT &&
        btState == CONNECTED)
    {
        if (param->media_ctrl_stat.status !=
            ESP_A2D_MEDIA_CTRL_ACK_SUCCESS)
            return;

        if (param->media_ctrl_stat.cmd ==
            ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY)
        {
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
        }

        if (param->media_ctrl_stat.cmd ==
            ESP_A2D_MEDIA_CTRL_START)
        {
            audioReady = true;
            Serial.println("Audio ready. Press the button.");
        }
    }
}

// Initialize Bluetooth
void bluetoothSetup()
{
    if (!btStart())
    {
        Serial.println("Bluetooth initialization failed.");
        return;
    }

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    esp_bt_dev_set_device_name("SoundaPlant");

    esp_bt_gap_register_callback(gapCallback);
    esp_a2d_register_callback(a2dpCallback);

    esp_bt_io_cap_t capability = ESP_BT_IO_CAP_NONE;

    esp_bt_gap_set_security_param(
        ESP_BT_SP_IOCAP_MODE,
        &capability, sizeof(capability));

    esp_bt_pin_code_t pin = {0};

    esp_bt_gap_set_pin(
        ESP_BT_PIN_TYPE_VARIABLE, 0, pin);

    esp_bt_gap_set_scan_mode(
        ESP_BT_NON_CONNECTABLE,
        ESP_BT_NON_DISCOVERABLE);

    ESP_ERROR_CHECK(
        esp_a2d_source_register_data_callback(audioCallback));

    ESP_ERROR_CHECK(esp_a2d_source_init());
}

// Convert MAC address string into bytes
bool parseAddress(String text, uint8_t *address)
{
    unsigned int a[6];

    if (text.length() != 17)
        return false;

    if (sscanf(text.c_str(), "%2x:%2x:%2x:%2x:%2x:%2x",
               &a[0], &a[1], &a[2],
               &a[3], &a[4], &a[5]) != 6)
        return false;

    for (int i = 0; i < 6; i++)
        address[i] = a[i];

    return true;
}

// Handle serial commands
void bluetoothCommand(String command)
{
    command.trim();

    if (command == "scan" && btState == IDLE)
    {
        btState = SCANNING;
        Serial.println("Scanning...");

        if (esp_bt_gap_start_discovery(
            ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0) != ESP_OK)
        {
            btState = IDLE;
            Serial.println("Scan failed.");
        }
    }

    else if (command.startsWith("pair ") && btState == IDLE)
    {
        if (!parseAddress(command.substring(5), speakerAddress))
        {
            Serial.println("Invalid MAC address.");
            return;
        }

        btState = CONNECTING;
        Serial.println("Connecting...");

        if (esp_a2d_source_connect(speakerAddress) != ESP_OK)
        {
            btState = IDLE;
            Serial.println("Connection request failed.");
        }
    }

    else if (command.startsWith("unpair "))
    {
        esp_bd_addr_t address;

        if (!parseAddress(command.substring(7), address))
        {
            Serial.println("Invalid MAC address.");
            return;
        }

        if (btState == CONNECTED &&
            memcmp(address, speakerAddress, 6) == 0)
        {
            btState = DISCONNECTING;
            audioReady = false;

            if (esp_a2d_source_disconnect(address) != ESP_OK)
            {
                btState = CONNECTED;
                Serial.println("Disconnect failed.");
            }
        }
        else if (btState == IDLE)
        {
            removeBond(address);
        }
        else
        {
            Serial.println("Bluetooth busy.");
        }
    }

    else
    {
        Serial.println("Invalid command or Bluetooth busy.");
    }
}

// Retry starting the audio stream until ready
void bluetoothLoop()
{
    static unsigned long previous = 0;

    if (btState == CONNECTED && !audioReady &&
        millis() - previous >= 2000)
    {
        previous = millis();

        esp_a2d_media_ctrl(
            ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
    }
}