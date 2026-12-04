#include "RidLocationAgeMonitor.h"

namespace
{
void captureOperands(RidLocationAgeCalculation& out, uint32_t anchorBoot, uint32_t anchorRx,
                     uint32_t anchorAge, int64_t bootDifference, int64_t estimate, uint32_t positionRx)
{
    out.available = true; out.anchorBootMs = anchorBoot; out.anchorReceivedMs = anchorRx;
    out.anchorAgeMs = anchorAge; out.bootDifferenceMs = bootDifference; out.rawEstimateMs = estimate;
    const uint32_t r = static_cast<uint32_t>(positionRx - anchorRx);
    out.receptionDifferenceAvailable = r != UINT32_C(0x80000000);
    out.receptionDifferenceMs = r <= INT32_MAX ? static_cast<int64_t>(r) : static_cast<int64_t>(r) - (INT64_C(1) << 32);
    out.inferredLagMs = out.receptionDifferenceMs + bootDifference;
}
}

void RidLocationAgeMonitor::observeSystemTime(uint32_t fcBootMs, uint32_t receivedMs)
{
    // A backward FC clock (except normal uint32 rollover) invalidates the
    // relationship to a position received before that clock change.
    if (systemSeen && static_cast<uint32_t>(fcBootMs - systemBootMs) > INT32_MAX)
    {
        revokeSelections();
        positionClockInvalid = positionSeen;
        diagnosticFault = RidLocationAgeFault::CLOCK_DOMAIN;
        staleObserved = false;
        staleReferenceAvailable = false;
    }
    systemSeen = true;
    systemBootMs = fcBootMs;
    systemRxMs = receivedMs;
}

void RidLocationAgeMonitor::observePosition(uint32_t fcBootMs, uint32_t receivedMs)
{
    // The legacy boot-only interface also retains first RX on exact repeats.
    if (positionSeen && fcBootMs == positionBootMs) return;
    // Re-receiving an already-known stale timestamp must not make it fresh.
    if (!positionSeen) staleObserved = false;
    else if (fcBootMs != positionBootMs)
    {
        const uint32_t behindKnownClock = static_cast<uint32_t>(staleReferenceBootMs - fcBootMs);
        // Even without a new anchor, a replay still behind a previously
        // observed FC clock cannot erase evidence that it is already old.
        staleObserved = staleReferenceAvailable && behindKnownClock <= INT32_MAX &&
            behindKnownClock > MAX_DYNAMIC_AGE_MS;
    }
    positionSeen = true;
    positionBootMs = fcBootMs;
    positionRxMs = receivedMs;
    positionClockInvalid = false;
    diagnosticFault = RidLocationAgeFault::NONE;
    positionSourceAvailable = false;
}

void RidLocationAgeMonitor::observePosition(const RidLocationApplicabilityInput& event)
{
    if (event.reception != RidGpiReception::NEW_EVENT && event.reception != RidGpiReception::DUPLICATE)
    {
        if (event.reception != RidGpiReception::NONE) revokeSelections();
        positionClockInvalid = positionSeen;
        diagnosticFault = event.reception == RidGpiReception::SOURCE_MISMATCH || event.reception == RidGpiReception::ID_EXHAUSTED
            ? RidLocationAgeFault::SOURCE_OR_GENERATION
            : event.reception == RidGpiReception::CLOCK_UNRESOLVED || event.reception == RidGpiReception::REORDERED
                ? RidLocationAgeFault::CLOCK_DOMAIN : RidLocationAgeFault::UNKNOWN;
        return;
    }
    if (!event.observed || !event.observation || !event.eventUsable)
    {
        receiveExpired = true;
        return;
    }
    if (immutableEvent && event.observation == observation && event.sourceGeneration == sourceGeneration)
        return; // In particular, do not clear a clock-invalid or expiry latch.
    if (event.reception != RidGpiReception::NEW_EVENT) { positionClockInvalid = positionSeen; diagnosticFault = RidLocationAgeFault::UNKNOWN; return; }
    if (immutableEvent && event.sourceGeneration == sourceGeneration &&
        (event.observation <= observation || event.bootMs <= positionBootMs))
    { positionClockInvalid = positionSeen; diagnosticFault = RidLocationAgeFault::SOURCE_OR_GENERATION; return; }
    // A genuine source event is the only operation that can replace original RX.
    if (!immutableEvent || event.sourceGeneration != sourceGeneration)
    { positionSeen = false; staleObserved = staleReferenceAvailable = false; }
    receiveExpired = false;
    estimateHistoryAvailable = false;
    observePosition(event.bootMs, event.receivedMs);
    immutableEvent = true; observation = event.observation; sourceGeneration = event.sourceGeneration;
    originalAnchor = event.anchor;
    positionSourceAvailable = true; positionSystemId = event.systemId; positionComponentId = event.componentId;
}

void RidLocationAgeMonitor::revokeSelections()
{
    if (selectionEpoch == UINT64_MAX) selectionEpochExhausted = true;
    else ++selectionEpoch;
}

bool RidLocationAgeMonitor::describes(const RidLocationApplicabilityInput& e) const
{
    return positionSeen && immutableEvent && positionSourceAvailable &&
        observation == e.observation && sourceGeneration == e.sourceGeneration &&
        positionSystemId == e.systemId && positionComponentId == e.componentId &&
        positionBootMs == e.bootMs && positionRxMs == e.receivedMs && originalAnchor == e.anchor;
}

RidLocationAgeInfo RidLocationAgeMonitor::selectedSnapshot(uint32_t nowMs, const RidLocationAgeMonitor& live)
{
    if (live.systemSeen && (!systemSeen || systemBootMs != live.systemBootMs || systemRxMs != live.systemRxMs))
        observeSystemTime(live.systemBootMs, live.systemRxMs);
    return snapshot(nowMs);
}

RidLocationAgeInfo RidLocationAgeMonitor::snapshot(uint32_t nowMs, RidLocationAgeOperands* operands)
{
    if (operands)
    {
        *operands = RidLocationAgeOperands();
        operands->eventAvailable = positionSeen && immutableEvent;
        operands->sourceAvailable = positionSourceAvailable;
        operands->systemId = positionSystemId; operands->componentId = positionComponentId;
        operands->observation = observation; operands->sourceGeneration = sourceGeneration;
        operands->bootMs = positionBootMs; operands->firstReceivedMs = positionRxMs;
        operands->originalAnchor = originalAnchor; operands->positionClockInvalid = positionClockInvalid;
        operands->fault = diagnosticFault;
        operands->historyAvailable = estimateHistoryAvailable;
        operands->historyBeforeMs = estimateHistoryMs; operands->historyAtMs = estimateHistoryAtMs;
    }
    RidLocationAgeInfo age;
    age.receiveAgeAvailable = positionSeen;
    age.receiveAgeMs = static_cast<uint32_t>(nowMs - positionRxMs);
    age.positionBootMs = positionBootMs;
    age.anchorAvailable = systemSeen;
    age.anchorAgeMs = static_cast<uint32_t>(nowMs - systemRxMs);
    age.clockAmbiguous = positionSeen && positionClockInvalid;
    if (systemSeen && positionSeen && !positionClockInvalid &&
        age.anchorAgeMs < BOOT_ESTIMATE_HORIZON_MS)
    {
        const uint32_t difference = static_cast<uint32_t>(systemBootMs - positionBootMs);
        // Signed modular subtraction without an implementation-defined cast.
        const int64_t bootDifference = difference <= INT32_MAX
            ? static_cast<int64_t>(difference) : static_cast<int64_t>(difference) - (INT64_C(1) << 32);
        const int64_t estimate = bootDifference + age.anchorAgeMs;
        if (operands) captureOperands(operands->live, systemBootMs, systemRxMs, age.anchorAgeMs, bootDifference, estimate, positionRxMs);
        if (difference == UINT32_C(0x80000000) || estimate < 0 || estimate > UINT32_MAX)
            age.clockAmbiguous = true;
        else
        {
            age.timestampAgeAvailable = true;
            age.timestampAgeEstimateMs = static_cast<uint32_t>(estimate);
            if (age.timestampAgeEstimateMs > MAX_DYNAMIC_AGE_MS)
            {
                staleObserved = true;
                staleReferenceAvailable = true;
                staleReferenceBootMs = systemBootMs + age.anchorAgeMs;
            }
        }
    }
    if (immutableEvent && positionSeen)
    {
        // Keep all live-anchor clock/staleness checks above. Additionally bound
        // this event by its captured anchor, never a later anchor substituted
        // while UART or asynchronous advertising processes cached state.
        const uint32_t originalAge = static_cast<uint32_t>(nowMs - originalAnchor.receivedMs);
        if (originalAnchor.available && originalAge < BOOT_ESTIMATE_HORIZON_MS)
        {
            const uint32_t d = static_cast<uint32_t>(originalAnchor.bootMs - positionBootMs);
            const int64_t delta = d <= INT32_MAX ? static_cast<int64_t>(d)
                : static_cast<int64_t>(d) - (INT64_C(1) << 32);
            const int64_t estimate = delta + originalAge;
            if (operands) captureOperands(operands->original, originalAnchor.bootMs, originalAnchor.receivedMs, originalAge, delta, estimate, positionRxMs);
            if (d == UINT32_C(0x80000000) || estimate < 0 || estimate > UINT32_MAX)
            { age.clockAmbiguous = true; age.timestampAgeAvailable = false; }
            else
            {
                const uint32_t originalEstimate = static_cast<uint32_t>(estimate);
                if (!age.timestampAgeAvailable || originalEstimate > age.timestampAgeEstimateMs)
                    age.timestampAgeEstimateMs = originalEstimate;
                age.timestampAgeAvailable = true;
                if (originalEstimate > MAX_DYNAMIC_AGE_MS) staleObserved = true;
            }
        }
        else age.timestampAgeAvailable = false; // No backfilled capture evidence.
        // Do not forget a stronger age bound learned from an intervening live
        // anchor either. Advance it with local elapsed time, never renew it.
        if (estimateHistoryAvailable)
        {
            const uint32_t elapsed = static_cast<uint32_t>(nowMs - estimateHistoryAtMs);
            if (operands) operands->historyElapsedAmbiguous = elapsed > INT32_MAX;
            if (elapsed > INT32_MAX) { age.clockAmbiguous = true; age.timestampAgeAvailable = false; }
            else
            {
                estimateHistoryMs = UINT32_MAX - estimateHistoryMs < elapsed
                    ? UINT32_MAX : estimateHistoryMs + elapsed;
                estimateHistoryAtMs = nowMs;
                if (estimateHistoryMs > MAX_DYNAMIC_AGE_MS) staleObserved = true;
                if (age.timestampAgeAvailable && estimateHistoryMs > age.timestampAgeEstimateMs)
                    age.timestampAgeEstimateMs = estimateHistoryMs;
            }
        }
        if (age.timestampAgeAvailable && !age.clockAmbiguous)
        {
            estimateHistoryAvailable = true; estimateHistoryMs = age.timestampAgeEstimateMs;
            estimateHistoryAtMs = nowMs;
            if (estimateHistoryMs > MAX_DYNAMIC_AGE_MS)
            {
                const uint32_t reference = positionBootMs + estimateHistoryMs;
                if (!staleReferenceAvailable || static_cast<uint32_t>(reference - staleReferenceBootMs) <= INT32_MAX)
                    staleReferenceBootMs = reference;
                staleReferenceAvailable = true;
            }
        }
        if (age.receiveAgeMs >= MAX_DYNAMIC_AGE_MS) receiveExpired = true;
    }
    age.timestampStale = positionSeen && (staleObserved || receiveExpired);
    age.gpiSuppressed = age.timestampStale || age.clockAmbiguous;
    if (operands)
    {
        operands->historyBoundMs = estimateHistoryMs;
        operands->staleObserved = staleObserved; operands->receiveExpired = receiveExpired;
    }
    return age;
}

DroneStateV1 RidLocationAgeMonitor::forAdvertising(const DroneStateV1& source, const RidLocationAgeInfo& age)
{
    DroneStateV1 copy = source;
    if (age.gpiSuppressed)
    {
        // Only this outgoing snapshot changes. Other telemetry and the stored
        // takeoff reference remain untouched. Existing encoders emit unknowns.
        copy.positionValid = false;
        copy.horizontalSpeedValid = false;
        copy.trackDirectionValid = false;
        copy.verticalSpeedValid = false;
        copy.heightValid = false;
        copy.locationTimestampValid = false;
        copy.timestampAccuracyValid = false;
    }
    return copy;
}
