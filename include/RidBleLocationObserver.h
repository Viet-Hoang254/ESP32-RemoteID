#pragma once

#include "DroneState.h"
#include "RidLocationAgeMonitor.h"
#include <stddef.h>

// Optional observation only. Called on the main loop, never a GAP callback.
// Implementations cannot authorize, delay or change an advertising operation.
class RidBleLocationObserver
{
public:
    virtual ~RidBleLocationObserver() = default;
    virtual void locationPrepared(uint64_t selection, uint32_t nowMs,
                                  const DroneStateV1& outgoing,
                                  const RidLocationAgeInfo& guard,
                                  const uint8_t* packet, size_t length) = 0;
    virtual void locationStarting(uint64_t selection, uint32_t nowMs) = 0;
    virtual void locationStarted(uint64_t selection, uint32_t completedMs,
                                 bool completionTimeValid, uint32_t nowMs) = 0;
    virtual void locationAborted(uint64_t selection, uint32_t nowMs) = 0;
};
