#pragma once

#include "DroneState.h"
#include "RidGpiApplicability.h"

#ifndef RID_LOCATION_L4_DIAGNOSTIC
#define RID_LOCATION_L4_DIAGNOSTIC 0
#endif
static_assert(RID_LOCATION_L4_DIAGNOSTIC == 0 || RID_LOCATION_L4_DIAGNOSTIC == 1,
              "Location L4 diagnostic flag must be 0 or 1");

// Optional observation of the actual snapshot operands. None of these fields
// participates in the production age decision.
enum class RidLocationAgeFault : uint8_t { NONE, CLOCK_DOMAIN, SOURCE_OR_GENERATION, UNKNOWN };
struct RidLocationAgeCalculation
{
    bool available = false, receptionDifferenceAvailable = false;
    uint32_t anchorBootMs = 0, anchorReceivedMs = 0, anchorAgeMs = 0;
    int64_t bootDifferenceMs = 0; // SYSTEM minus GPI, exactly as evaluated.
    int64_t receptionDifferenceMs = 0, inferredLagMs = 0, rawEstimateMs = 0;
};
struct RidLocationAgeOperands
{
    bool eventAvailable = false, sourceAvailable = false;
    uint8_t systemId = 0, componentId = 0;
    uint64_t observation = 0, sourceGeneration = 0;
    uint32_t bootMs = 0, firstReceivedMs = 0;
    RidLocationUtcAnchor originalAnchor;
    RidLocationAgeCalculation live, original;
    bool positionClockInvalid = false, historyAvailable = false, historyElapsedAmbiguous = false;
    bool staleObserved = false, receiveExpired = false;
    uint32_t historyBeforeMs = 0, historyAtMs = 0, historyBoundMs = 0;
    RidLocationAgeFault fault = RidLocationAgeFault::NONE;
};

// Observed transport ages, not a sensor time-of-applicability guarantee.
struct RidLocationAgeInfo
{
    // Live adapter revocation epoch supplied by the caller. It does not change
    // the age algorithm or assert UTC accuracy; frozen BLE selections retain it.
    bool utcGenerationAvailable = false;
    uint64_t utcGeneration = 0;
    bool receiveAgeAvailable = false;
    uint32_t receiveAgeMs = 0;
    bool timestampAgeAvailable = false;
    uint32_t timestampAgeEstimateMs = 0;
    bool clockAmbiguous = false;
    bool timestampStale = false;
    bool gpiSuppressed = false;
    uint32_t positionBootMs = 0;
    bool anchorAvailable = false;
    uint32_t anchorAgeMs = 0;
};

// Side-channel observer of the SAME selected FC's SYSTEM_TIME/GPI messages.
// Does not change MavlinkAdapter, DroneState, synchronization, or ARM state.
class RidLocationAgeMonitor
{
public:
    static constexpr uint32_t MAX_DYNAMIC_AGE_MS = 1000;
    // Provisional age-estimate horizon, independent of production UTC holdover.
    static constexpr uint32_t BOOT_ESTIMATE_HORIZON_MS = 5000;
    void observeSystemTime(uint32_t fcBootMs, uint32_t receivedMs);
    void observePosition(uint32_t fcBootMs, uint32_t receivedMs);
    // Production path: source-event identity and original reception/anchor from
    // the adapter. Rejected or duplicate processing cannot renew this record.
    void observePosition(const RidLocationApplicabilityInput& event);
    RidLocationAgeInfo snapshot(uint32_t nowMs, RidLocationAgeOperands* operands = nullptr);
    // Used on a BY-VALUE selected-event copy only. Follow current SYSTEM_TIME,
    // never its newer GPI, while retaining this event's anchor/age history.
    RidLocationAgeInfo selectedSnapshot(uint32_t nowMs, const RidLocationAgeMonitor& live);
    bool describes(const RidLocationApplicabilityInput& event) const;
    // Records hard input faults even if a later GPI in the same UART batch
    // clears the latest-event flags. Never increments for negative-age pending.
    bool sameSelectionEpoch(const RidLocationAgeMonitor& other) const
    { return !selectionEpochExhausted && !other.selectionEpochExhausted && selectionEpoch == other.selectionEpoch; }
    static DroneStateV1 forAdvertising(const DroneStateV1& source, const RidLocationAgeInfo& age);

private:
    bool systemSeen = false, positionSeen = false;
    uint32_t systemBootMs = 0, systemRxMs = 0;
    uint32_t positionBootMs = 0, positionRxMs = 0;
    bool positionClockInvalid = false;
    bool staleObserved = false;
    bool staleReferenceAvailable = false;
    uint32_t staleReferenceBootMs = 0;
    bool immutableEvent = false, receiveExpired = false;
    uint64_t observation = 0, sourceGeneration = 0;
    RidLocationUtcAnchor originalAnchor;
    bool estimateHistoryAvailable = false;
    uint32_t estimateHistoryMs = 0, estimateHistoryAtMs = 0;
    // Source binding also verifies a selected-event copy; snapshot's age
    // decisions remain unchanged. diagnosticFault is attribution only.
    bool positionSourceAvailable = false;
    uint8_t positionSystemId = 0, positionComponentId = 0;
    RidLocationAgeFault diagnosticFault = RidLocationAgeFault::NONE;
    uint64_t selectionEpoch = 0;
    bool selectionEpochExhausted = false;
    void revokeSelections();
};
