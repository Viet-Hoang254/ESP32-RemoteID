#pragma once

#include "DroneState.h"
#include "RidAntennaConfig.h"
#include "RidAuthSource.h"
#include "RidBasicIdEncoder.h"
#include "RidLocationAgeMonitor.h"
#include "RidLocationEncoder.h"
#include "RidLocationMapper.h"
#include "RidMessagePackEncoder.h"
#include "RidOperatorIdEncoder.h"
#include "RidSelfIdEncoder.h"
#include "RidWifiFrameBuilder.h"

#include <stddef.h>
#include <stdint.h>

class RidWifiTransport
{
public:
    virtual ~RidWifiTransport() = default;
    virtual int32_t begin(uint8_t channel, int8_t maxTxPowerQuarterDbm) = 0;
    virtual int32_t transmitFrame(const uint8_t* frame, size_t length) = 0;
    virtual bool getMacAddress(uint8_t outMac[6]) const = 0;
    virtual int8_t txPowerQuarterDbm() const = 0;
    virtual uint32_t nowMs() const = 0;
};

struct RidWifiConfig
{
    bool beaconEnabled = RID_WIFI_BEACON_ENABLED != 0;
    bool nanEnabled = RID_WIFI_NAN_ENABLED != 0;
    uint8_t channel = RID_WIFI_CHANNEL;
    int8_t maxTxPowerQuarterDbm = RID_WIFI_TX_POWER_QDBM;
    uint32_t beaconIntervalMs = RID_WIFI_BEACON_INTERVAL_MS;
    uint32_t nanIntervalMs = RID_WIFI_NAN_INTERVAL_MS;
    uint32_t nanSyncIntervalMs = RID_WIFI_NAN_SYNC_INTERVAL_MS;
};

struct RidWifiDiagnostics
{
    bool initialized = false;
    bool healthy = false;
    bool beaconEnabled = false;
    bool nanEnabled = false;
    uint8_t channel = 0;
    int8_t txPowerQuarterDbm = 0;
    uint8_t mac[6] = {};
    char ssid[33] = {};
    uint8_t messageCounter = 0;
    size_t lastPackMessageCount = 0;
    uint32_t beaconTxCount = 0;
    uint32_t nanSyncTxCount = 0;
    uint32_t nanActionTxCount = 0;
    uint32_t txErrorCount = 0;
    int32_t lastError = 0;
};

/**
 * @brief Platform-independent ASTM F3411-22a Wi-Fi Beacon + Wi-Fi NAN broadcaster.
 *        Assembles 25-byte encoded Remote ID messages into an OpenDroneID Message Pack
 *        (Type 0xF) and emits IEEE 802.11 Beacon and NAN frames through RidWifiTransport.
 */
class RidWifiBroadcaster
{
public:
    RidWifiBroadcaster(
        RidWifiTransport& transport,
        const RidBasicIdV1& identity,
        const RidWifiConfig& config = RidWifiConfig()
    );

    bool setOperatorId(RidOperatorIdType type, const char* operatorId);
    bool setSelfId(RidSelfIdDescType descType, const char* description);
    void setAuthSource(RidAuthSource* source);

    bool begin(uint32_t nowMs);

    void update(
        uint32_t nowMs,
        const DroneStateV1& freshnessCheckedState,
        const RidLocationAgeInfo& locationAge = RidLocationAgeInfo(),
        const uint8_t* optionalSystemPacket = nullptr,
        bool systemPacketAuthorized = false
    );

    RidWifiDiagnostics diagnostics() const { return diag; }
    const uint8_t* lastMessagePack() const { return packBuffer; }
    size_t lastMessagePackLength() const { return packLength; }

private:
    RidWifiTransport& transport;
    RidBasicIdV1 identity;
    RidWifiConfig config;
    RidAuthSource* authSource = nullptr;

    bool basicIdValid = false;
    bool operatorIdValid = false;
    bool selfIdValid = false;
    uint8_t basicPacket[25] = {};
    uint8_t operatorPacket[25] = {};
    uint8_t selfIdPacket[25] = {};

    uint8_t packBuffer[RidMessagePackEncoder::MAX_PACK_SIZE] = {};
    size_t packLength = 0;
    uint8_t frameBuffer[RidWifiFrameBuilder::MAX_FRAME_SIZE] = {};

    uint16_t sequenceNumber = 0;
    uint8_t serviceUpdateIndicator = 0;
    size_t authPageWindowStart = 0;
    uint32_t lastBeaconTxMs = 0;
    uint32_t lastNanActionTxMs = 0;
    uint32_t lastNanSyncTxMs = 0;
    bool firstTxPending = true;

    RidWifiDiagnostics diag;

    void buildSsid();
    bool assembleMessagePack(
        const DroneStateV1& outgoingState,
        const uint8_t* optionalSystemPacket,
        bool systemPacketAuthorized
    );
};
