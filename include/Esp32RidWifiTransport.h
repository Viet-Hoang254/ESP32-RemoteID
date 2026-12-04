#pragma once

#include "RidWifiBroadcaster.h"

/**
 * @brief ESP32 2.4 GHz Wi-Fi raw 802.11 transport for OpenDroneID Beacon & NAN frames.
 *        Shares the 2.4 GHz antenna with Esp32RidBleTransport using ESP-IDF software coexistence.
 */
class Esp32RidWifiTransport : public RidWifiTransport
{
public:
    int32_t begin(uint8_t channel, int8_t maxTxPowerQuarterDbm) override;
    int32_t transmitFrame(const uint8_t* frame, size_t length) override;
    bool getMacAddress(uint8_t outMac[6]) const override;
    int8_t txPowerQuarterDbm() const override { return actualPowerQuarterDbm; }
    uint32_t nowMs() const override;
    const char* initializationStep() const { return initStep; }

private:
    bool initialized = false;
    uint8_t macAddress[6] = {};
    int8_t actualPowerQuarterDbm = RID_WIFI_TX_POWER_QDBM;
    const char* initStep = "not_started";
};
