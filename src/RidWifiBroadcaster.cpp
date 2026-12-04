#include "RidWifiBroadcaster.h"

#include <string.h>

RidWifiBroadcaster::RidWifiBroadcaster(
    RidWifiTransport& transport,
    const RidBasicIdV1& identity,
    const RidWifiConfig& config)
    : transport(transport), identity(identity), config(config)
{
    buildSsid();
}

void RidWifiBroadcaster::buildSsid()
{
    memset(diag.ssid, 0, sizeof(diag.ssid));
    const char* prefix = RID_WIFI_SSID_PREFIX;
    const size_t prefixLen = strlen(prefix);
    size_t pos = 0;
    if (prefixLen < sizeof(diag.ssid) - 1)
    {
        memcpy(diag.ssid, prefix, prefixLen);
        pos = prefixLen;
    }

    size_t idLen = strnlen(identity.uasId, RidBasicIdV1::UAS_ID_SIZE);
    if (idLen == 0)
    {
        const char* fallback = "ESP32";
        const size_t fbLen = strlen(fallback);
        const size_t copyLen = (pos + fbLen <= 32) ? fbLen : (32 - pos);
        memcpy(diag.ssid + pos, fallback, copyLen);
    }
    else
    {
        const size_t copyLen = (pos + idLen <= 32) ? idLen : (32 - pos);
        memcpy(diag.ssid + pos, identity.uasId, copyLen);
    }
}

bool RidWifiBroadcaster::setOperatorId(RidOperatorIdType type, const char* operatorId)
{
    operatorIdValid = RidOperatorIdEncoder().encode(type, operatorId, operatorPacket);
    return operatorIdValid;
}

bool RidWifiBroadcaster::setSelfId(RidSelfIdDescType descType, const char* description)
{
    selfIdValid = RidSelfIdEncoder().encode(descType, description, selfIdPacket);
    return selfIdValid;
}

void RidWifiBroadcaster::setAuthSource(RidAuthSource* source)
{
    authSource = source;
}

bool RidWifiBroadcaster::begin(uint32_t nowMs)
{
    basicIdValid = (RidBasicIdEncoder().encode(identity, basicPacket, sizeof(basicPacket)) ==
                    RidBasicIdEncodeResult::SUCCESS);

    const int32_t err = transport.begin(config.channel, config.maxTxPowerQuarterDbm);
    diag.initialized = true;
    diag.healthy = (err == 0);
    diag.lastError = err;
    diag.beaconEnabled = config.beaconEnabled;
    diag.nanEnabled = config.nanEnabled;
    diag.channel = config.channel;
    diag.txPowerQuarterDbm = transport.txPowerQuarterDbm();
    transport.getMacAddress(diag.mac);

    lastBeaconTxMs = nowMs;
    lastNanActionTxMs = nowMs;
    lastNanSyncTxMs = nowMs;
    firstTxPending = true;
    return diag.healthy;
}

bool RidWifiBroadcaster::assembleMessagePack(
    const DroneStateV1& outgoingState,
    const uint8_t* optionalSystemPacket,
    bool systemPacketAuthorized)
{
    uint8_t messages[RidMessagePackEncoder::MAX_MESSAGES][25];
    size_t count = 0;

    // 1. Location/Vector (always primary dynamic payload)
    RidLocationEncoder().encode(RidLocationMapper().map(outgoingState), messages[count++]);

    // 2. Basic ID
    if (basicIdValid && count < RidMessagePackEncoder::MAX_MESSAGES)
    {
        memcpy(messages[count++], basicPacket, 25);
    }

    // 3. Operator ID
    if (operatorIdValid && count < RidMessagePackEncoder::MAX_MESSAGES)
    {
        memcpy(messages[count++], operatorPacket, 25);
    }

    // 4. Self-ID
    if (selfIdValid && count < RidMessagePackEncoder::MAX_MESSAGES)
    {
        memcpy(messages[count++], selfIdPacket, 25);
    }

    // 5. System (only when explicitly authorized)
    if (systemPacketAuthorized && optionalSystemPacket != nullptr &&
        optionalSystemPacket[0] == 0x42 &&
        count < RidMessagePackEncoder::MAX_MESSAGES)
    {
        memcpy(messages[count++], optionalSystemPacket, 25);
    }

    // 6. Authentication pages (fill remaining slots in the 9-message pack)
    if (authSource != nullptr && authSource->hasActiveSnapshot())
    {
        const size_t totalAuthPages = authSource->pageCount();
        const size_t availableSlots = RidMessagePackEncoder::MAX_MESSAGES - count;
        if (totalAuthPages > 0 && availableSlots > 0)
        {
            if (authPageWindowStart >= totalAuthPages)
            {
                authPageWindowStart = 0;
            }
            const size_t pagesToPack = (totalAuthPages < availableSlots) ? totalAuthPages : availableSlots;
            for (size_t i = 0; i < pagesToPack; ++i)
            {
                const size_t pageIdx = (authPageWindowStart + i) % totalAuthPages;
                if (authSource->pagePacket(pageIdx, messages[count]))
                {
                    ++count;
                }
            }
            if (totalAuthPages > availableSlots)
            {
                authPageWindowStart = (authPageWindowStart + pagesToPack) % totalAuthPages;
            }
            else
            {
                authPageWindowStart = 0;
            }
        }
    }

    size_t encodedLen = 0;
    if (!RidMessagePackEncoder().encode(messages, count, packBuffer, sizeof(packBuffer), &encodedLen))
    {
        return false;
    }

    packLength = encodedLen;
    diag.lastPackMessageCount = count;
    return true;
}

void RidWifiBroadcaster::update(
    uint32_t nowMs,
    const DroneStateV1& freshnessCheckedState,
    const RidLocationAgeInfo& locationAge,
    const uint8_t* optionalSystemPacket,
    bool systemPacketAuthorized)
{
    if (!diag.healthy || (!config.beaconEnabled && !config.nanEnabled))
    {
        return;
    }

    const bool beaconDue = config.beaconEnabled &&
        (firstTxPending || static_cast<uint32_t>(nowMs - lastBeaconTxMs) >= config.beaconIntervalMs);
    const bool nanSyncDue = config.nanEnabled &&
        (firstTxPending || static_cast<uint32_t>(nowMs - lastNanSyncTxMs) >= config.nanSyncIntervalMs);
    const bool nanActionDue = config.nanEnabled &&
        (firstTxPending || static_cast<uint32_t>(nowMs - lastNanActionTxMs) >= config.nanIntervalMs);

    if (!beaconDue && !nanSyncDue && !nanActionDue)
    {
        return;
    }

    const DroneStateV1 outgoingState = RidLocationAgeMonitor::forAdvertising(freshnessCheckedState, locationAge);
    if ((beaconDue || nanActionDue) &&
        !assembleMessagePack(outgoingState, optionalSystemPacket, systemPacketAuthorized))
    {
        ++diag.txErrorCount;
        return;
    }

    const uint64_t timestampUs = static_cast<uint64_t>(nowMs) * 1000ULL;

    if (beaconDue)
    {
        size_t frameLen = 0;
        if (RidWifiFrameBuilder::buildBeaconFrame(
                diag.mac, diag.ssid, config.channel, sequenceNumber++,
                timestampUs, diag.messageCounter, packBuffer, packLength,
                frameBuffer, sizeof(frameBuffer), &frameLen))
        {
            const int32_t err = transport.transmitFrame(frameBuffer, frameLen);
            if (err == 0)
            {
                ++diag.beaconTxCount;
                ++diag.messageCounter;
            }
            else
            {
                ++diag.txErrorCount;
                diag.lastError = err;
            }
        }
        lastBeaconTxMs = nowMs;
    }

    if (nanSyncDue)
    {
        size_t frameLen = 0;
        if (RidWifiFrameBuilder::buildNanSyncBeaconFrame(
                diag.mac, sequenceNumber++, timestampUs,
                frameBuffer, sizeof(frameBuffer), &frameLen))
        {
            const int32_t err = transport.transmitFrame(frameBuffer, frameLen);
            if (err == 0)
            {
                ++diag.nanSyncTxCount;
            }
            else
            {
                ++diag.txErrorCount;
                diag.lastError = err;
            }
        }
        lastNanSyncTxMs = nowMs;
    }

    if (nanActionDue)
    {
        size_t frameLen = 0;
        if (RidWifiFrameBuilder::buildNanActionFrame(
                diag.mac, sequenceNumber++, diag.messageCounter, serviceUpdateIndicator++,
                packBuffer, packLength, frameBuffer, sizeof(frameBuffer), &frameLen))
        {
            const int32_t err = transport.transmitFrame(frameBuffer, frameLen);
            if (err == 0)
            {
                ++diag.nanActionTxCount;
                ++diag.messageCounter;
            }
            else
            {
                ++diag.txErrorCount;
                diag.lastError = err;
            }
        }
        lastNanActionTxMs = nowMs;
    }

    firstTxPending = false;
}
