#pragma once

#include "RidUtcEvidence.h"

struct RidLocationEventIdentity
{
    bool valid = false;
    uint8_t systemId = 0, componentId = 0;
    uint64_t observation = 0, clockGeneration = 0, lifecycleGeneration = 0;
    uint32_t bootMs = 0, firstReceivedMs = 0;
    bool operator==(const RidLocationEventIdentity& b) const
    {
        return valid && b.valid && systemId == b.systemId && componentId == b.componentId &&
            observation == b.observation && clockGeneration == b.clockGeneration &&
            lifecycleGeneration == b.lifecycleGeneration && bootMs == b.bootMs && firstReceivedMs == b.firstReceivedMs;
    }
    bool operator!=(const RidLocationEventIdentity& b) const { return !(*this == b); }
};

// Actual production Location synchronization metadata, observed without changing
// its calculation. Validity does not establish external UTC source quality.
struct RidLocationUtcAnchor
{
    bool available = false, valid = false;
    uint8_t systemId = 0, componentId = 0;
    uint64_t utcUs = 0;
    uint32_t bootMs = 0, receivedMs = 0;
    bool operator==(const RidLocationUtcAnchor& b) const
    {
        return available == b.available && valid == b.valid && systemId == b.systemId &&
            componentId == b.componentId && utcUs == b.utcUs && bootMs == b.bootMs && receivedMs == b.receivedMs;
    }
};

enum class RidGpiReception : uint8_t
{
    NONE, NEW_EVENT, DUPLICATE, CONFLICT, REORDERED, SOURCE_MISMATCH, CLOCK_UNRESOLVED, ID_EXHAUSTED
};

struct RidLocationApplicabilityInput
{
    bool observed = false, positionAccepted = false, utcValid = false;
    uint8_t systemId = 0, componentId = 0;
    uint32_t bootMs = 0, receivedMs = 0;
    uint64_t utcUs = 0;
    RidLocationUtcAnchor anchor;
    // The adapter is the sole source-observation sequence owner. Pairing uses
    // this token in RidLocationEventIdentity and adds its UTC/lifecycle context.
    uint64_t observation = 0, sourceGeneration = 0;
    // receivedMs/UTC/anchor above belong to the original event. These fields
    // describe the latest processing attempt and current revocation separately.
    uint32_t latestReceivedMs = 0;
    RidGpiReception reception = RidGpiReception::NONE;
    bool eventUsable = false;
};

// One timing-only record per genuinely new accepted GPI. No DroneState copy.
// Held by value; a later live anchor cannot amend capture-time evidence.
struct RidGpiApplicabilityEvidence
{
    RidLocationEventIdentity event;
    RidLocationApplicabilityInput location;
    RidUtcEvidenceInfo utcAtCapture;
};

// Current selected-FC continuity context, separate from the original record.
struct RidGpiApplicabilityContext
{
    bool available = false;
    bool eventStreamValid = false;
    uint8_t systemId = 0, componentId = 0;
    uint64_t clockGeneration = 0, lifecycleGeneration = 0;
    RidLocationEventIdentity event;
    RidUtcEvidenceInfo utc;
};
