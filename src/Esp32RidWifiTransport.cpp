#include "Esp32RidWifiTransport.h"

#include <esp_coexist.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <string.h>

int32_t Esp32RidWifiTransport::begin(uint8_t channel, int8_t maxTxPowerQuarterDbm)
{
    if (initialized)
    {
        return ESP_OK;
    }

    initStep = "netif_init";
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        return err;
    }

    initStep = "event_loop";
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        return err;
    }

    initStep = "wifi_init";
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK)
    {
        return err;
    }

    initStep = "wifi_storage";
    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK)
    {
        return err;
    }

    initStep = "wifi_mode_sta";
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK)
    {
        return err;
    }

    initStep = "wifi_start";
    err = esp_wifi_start();
    if (err != ESP_OK)
    {
        return err;
    }

    // ESP-IDF requires Wi-Fi modem sleep (WIFI_PS_MIN_MODEM) when Wi-Fi and
    // Bluetooth are both enabled so software coexistence can time-slice the
    // single 2.4 GHz radio; calling WIFI_PS_NONE aborts in the Wi-Fi task.
#if (defined(CONFIG_SW_COEXIST_ENABLE) && CONFIG_SW_COEXIST_ENABLE) || \
    (defined(CONFIG_BT_ENABLED) && CONFIG_BT_ENABLED)
    initStep = "wifi_ps_min_modem";
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
#else
    initStep = "wifi_ps_none";
    esp_wifi_set_ps(WIFI_PS_NONE);
#endif

#if defined(CONFIG_SW_COEXIST_ENABLE) && CONFIG_SW_COEXIST_ENABLE
    esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
#endif

    initStep = "wifi_channel";
    err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK)
    {
        return err;
    }

    initStep = "wifi_tx_power";
    esp_wifi_set_max_tx_power(maxTxPowerQuarterDbm);
    int8_t readPower = maxTxPowerQuarterDbm;
    if (esp_wifi_get_max_tx_power(&readPower) == ESP_OK)
    {
        actualPowerQuarterDbm = readPower;
    }

    initStep = "wifi_mac";
    err = esp_wifi_get_mac(WIFI_IF_STA, macAddress);
    if (err != ESP_OK)
    {
        return err;
    }

    initialized = true;
    initStep = "ready";
    return ESP_OK;
}

int32_t Esp32RidWifiTransport::transmitFrame(const uint8_t* frame, size_t length)
{
    if (!initialized || frame == nullptr || length < 24 || length > 1500)
    {
        return ESP_ERR_INVALID_ARG;
    }

    // en_sys_seq = false preserves our monotonically sequenced 802.11 header field
    // before any Wi-Fi association exists.
    return esp_wifi_80211_tx(WIFI_IF_STA, frame, static_cast<int>(length), false);
}

bool Esp32RidWifiTransport::getMacAddress(uint8_t outMac[6]) const
{
    if (!initialized || outMac == nullptr)
    {
        return false;
    }
    memcpy(outMac, macAddress, sizeof(macAddress));
    return true;
}

uint32_t Esp32RidWifiTransport::nowMs() const
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
}
