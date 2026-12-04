#pragma once

#include "RidAuthEncoder.h"

#include <stddef.h>
#include <stdint.h>

struct RidAuthInputs
{
    bool hasBasicId = false;
    uint8_t basicIdPacket[25] = {};

    bool hasLocation = false;
    uint8_t locationPacket[25] = {};

    bool hasSelfId = false;
    uint8_t selfIdPacket[25] = {};

    bool hasSystem = false;
    uint8_t systemPacket[25] = {};

    bool hasOperatorId = false;
    uint8_t operatorIdPacket[25] = {};

    uint64_t unixTimestampSeconds = 0;
    bool unixTimestampValid = false;
};

/**
 * @brief Abstract authentication page-set provider consumed by BLE/Wi-Fi broadcasters.
 */
class RidAuthSource
{
public:
    virtual ~RidAuthSource() = default;
    virtual bool update(uint32_t nowMs, const RidAuthInputs& inputs) = 0;
    virtual bool hasActiveSnapshot() const = 0;
    virtual bool isStartingNewPageSet() const = 0;
    virtual size_t pageCount() const = 0;
    virtual size_t currentPageIndex() const = 0;
    virtual bool currentPagePacket(uint8_t out[RidAuthEncoder::MESSAGE_SIZE]) const = 0;
    virtual bool pagePacket(size_t pageIndex, uint8_t out[RidAuthEncoder::MESSAGE_SIZE]) const = 0;
    virtual void advancePage(uint32_t nowMs) = 0;
};
