#include "RidSystemLocationPairing.h"
#include "RidLocationMapper.h"
#include "RidLocationEncoder.h"
#include "RidSystemMapper.h"
#include <string.h>
#include <limits>

namespace
{
constexpr uint32_t HALF = UINT32_C(0x7fffffff);
using Reason = RidSystemPairingReason;
bool signedMagnitude(bool negative, uint64_t magnitude, int64_t& out)
{
    out = 0; // Internal placeholder only when the returned availability is false.
    const uint64_t negativeLimit = UINT64_C(1) << 63;
    const uint64_t limit = negative ? negativeLimit : negativeLimit - 1;
    if (magnitude > limit) return false;
    if (negative && magnitude == negativeLimit) out = std::numeric_limits<int64_t>::min();
    else out = negative ? -static_cast<int64_t>(magnitude) : static_cast<int64_t>(magnitude);
    return true;
}
bool fresh(uint32_t now, uint32_t rx, uint32_t limit)
{
    const uint32_t age = static_cast<uint32_t>(now - rx);
    return limit > 0 && limit <= HALF && age <= HALF && age < limit;
}
bool samePolicy(const RidSystemTimestampGatePolicy& a, const RidSystemTimestampGatePolicy& b)
{
    return a.quality == b.quality && a.maxSystemReceptionAgeMs == b.maxSystemReceptionAgeMs &&
        a.maxGpiReceptionAgeMs == b.maxGpiReceptionAgeMs &&
        a.maxSampleAgeEstimateMs == b.maxSampleAgeEstimateMs && a.maxBootSeparationMs == b.maxBootSeparationMs &&
        a.maxDifferentialDelayMs == b.maxDifferentialDelayMs && a.labMinDifferentialDelayMs == b.labMinDifferentialDelayMs;
}
bool usable(const RidUtcEvidenceInfo& e)
{
    return e.policyValid && e.systemTimeObserved && e.utcReferenceValid && e.receptionTimeValid &&
        e.receptionAgeAvailable && e.state == RidUtcEvidenceState::CONSISTENT &&
        e.issue == RidUtcEvidenceIssue::NONE && e.mutuallyConsistent && e.usableForClockConsistency &&
        e.consistentObservations >= 2 && !e.clockDiscontinuityDetected && !e.rebootSuspected &&
        !e.rolloverConsistentWithObservations && e.sourceQuality == RidUtcSourceQuality::UNVERIFIED;
}
bool sameTakeoff(const RidTakeoffPosition& a, const RidTakeoffPosition& b)
{
    return a.positionValid == b.positionValid && a.latitudeDeg == b.latitudeDeg &&
        a.longitudeDeg == b.longitudeDeg && a.positionTimingValid == b.positionTimingValid &&
        a.positionUpdatedMs == b.positionUpdatedMs && a.recordedMs == b.recordedMs &&
        a.altitudeValid == b.altitudeValid && (!a.altitudeValid || a.altitudeHAEM == b.altitudeHAEM) &&
        a.altitudeTimingValid == b.altitudeTimingValid && a.altitudeUpdatedMs == b.altitudeUpdatedMs;
}
// Independently check the original SYSTEM_TIME/GPI fields captured alongside
// the adapter-produced Location UTC. Never consume System gate UTC here.
bool matchesLocationUtc(const RidLocationUtcAnchor& a, uint32_t boot, uint64_t locationUtc, uint32_t limit)
{
    if (!a.available || !a.valid) return false;
    const uint32_t distance = boot >= a.bootMs ? boot - a.bootMs : a.bootMs - boot;
    if (distance > HALF || distance > limit) return false;
    const uint64_t delta = static_cast<uint64_t>(distance) * UINT64_C(1000);
    if (boot >= a.bootMs)
        return delta <= UINT64_MAX - a.utcUs && locationUtc == a.utcUs + delta;
    return delta <= a.utcUs && locationUtc == a.utcUs - delta;
}
} // namespace

bool RidSystemPairingUtcFailure::signedDifference(uint64_t system, uint64_t location, int64_t& out)
{
    return system >= location ? signedMagnitude(false, system - location, out)
                              : signedMagnitude(true, location - system, out);
}

bool RidSystemPairingUtcFailure::anchorOffsetDifference(const RidSystemPairingUtcAnchor& system,
    const RidSystemPairingUtcAnchor& location, int64_t& out)
{
    out = 0;
    if (!system.available || !location.available) return false;
    // Each boot field is uint32: widening before multiplication cannot overflow.
    // Signed magnitudes avoid narrowing either full uint64 UTC/boot offset.
    const uint64_t sBootUs = static_cast<uint64_t>(system.bootMs) * UINT64_C(1000);
    const uint64_t lBootUs = static_cast<uint64_t>(location.bootMs) * UINT64_C(1000);
    const bool sNegative = system.utcUs < sBootUs, lNegative = location.utcUs < lBootUs;
    const uint64_t s = sNegative ? sBootUs - system.utcUs : system.utcUs - sBootUs;
    const uint64_t l = lNegative ? lBootUs - location.utcUs : location.utcUs - lBootUs;
    if (sNegative == lNegative)
        return sNegative ? signedDifference(l, s, out) : signedDifference(s, l, out);
    const uint64_t limit = sNegative ? (UINT64_C(1) << 63) : (UINT64_C(1) << 63) - 1;
    if (s > limit || l > limit - s) return false;
    return signedMagnitude(sNegative, s + l, out);
}

RidSystemLocationPairing::RidSystemLocationPairing(const RidSystemTimestampGatePolicy& p,
    const RidBlePublicationClock* clock) : policy(p), processingClock(clock) {}

void RidSystemLocationPairing::invalidate(Reason reason)
{
    if (active && captured.selection > closedSelection) closedSelection = captured.selection;
    active = starting = committed = false;
    captured = RidSystemLocationCandidate(); // No retained usable packet after invalidation.
    lastReason = reason;
    lastEvaluation = RidSystemPairingEvaluation();
    lastEvaluation.reason = reason;
}

bool RidSystemLocationPairing::increment(uint64_t& value)
{
    if (value == UINT64_MAX) { idsExhausted = true; invalidate(Reason::ID_EXHAUSTED); return false; }
    ++value;
    return true;
}

bool RidSystemLocationPairing::processingTime(uint32_t snapshot, uint32_t& processed)
{
    processed = processingClock ? processingClock->publicationNowMs() : snapshot;
    if (!processingClock) return true; // Existing standalone/current-tick API.
    if (static_cast<uint32_t>(processed - snapshot) > HALF ||
        (processingSeen && static_cast<uint32_t>(processed - lastProcessingMs) > HALF))
    {
        observation.usable = false;
        invalidate(Reason::MONOTONIC_AMBIGUOUS);
        return false;
    }
    processingSeen = true;
    lastProcessingMs = processed;
    return true;
}

bool RidSystemLocationPairing::advance(uint32_t now)
{
    if (idsExhausted) return false;
    if (clockSeen && static_cast<uint32_t>(now - lastNowMs) > HALF)
    {
        observation.usable = false;
        invalidate(Reason::MONOTONIC_AMBIGUOUS);
        return false;
    }
    uint32_t processed = 0;
    if (!processingTime(now, processed)) return false;
    clockSeen = true;
    lastNowMs = now;
    if (gpiSeen && !fresh(processed, observation.id.firstReceivedMs, policy.maxGpiReceptionAgeMs))
        observation.expired = true; // Latched across a complete millis cycle.
    return true;
}

void RidSystemLocationPairing::observeContext(uint8_t sys, uint8_t comp,
    const RidTakeoffSnapshot& tracker, const RidUtcEvidenceInfo& utc, uint32_t now)
{
    if (!advance(now)) return;
    const bool changedSource = contextSeen && (sys != sourceSystem || comp != sourceComponent);
    if (changedSource)
    {
        invalidate(Reason::SOURCE_CHANGED);
        if (!increment(clockGeneration)) return;
        gpiSeen = referenceSeen = false;
        observation = Observation();
    }
    const bool usableNow = usable(utc) && fresh(now, utc.referenceReceivedMs, policy.maxSystemReceptionAgeMs);
    const bool backwardReference = referenceSeen && utc.systemTimeObserved && utc.receptionTimeValid &&
        utc.referenceBootMs < lastReferenceBootMs;
    if ((contextSeen && usableNow != utcUsable) || backwardReference)
    {
        if (!increment(clockGeneration)) return;
        observation.usable = false;
        invalidate(Reason::CLOCK_SESSION_CHANGED);
        if (backwardReference) gpiSeen = false; // New FC boot domain; UTC gate must recover first.
    }
    if (utc.systemTimeObserved && utc.receptionTimeValid)
    {
        referenceSeen = true;
        lastReferenceBootMs = utc.referenceBootMs;
    }
    const bool lockedNow = tracker.isLocked();
    if (contextSeen && (lockedNow != locked || (lockedNow && !sameTakeoff(liveTakeoff, tracker.takeoffPosition()))))
    {
        if (!increment(lifecycleGeneration)) return;
        observation.usable = false;
        invalidate(Reason::LIFECYCLE_CHANGED);
    }
    sourceSystem = sys; sourceComponent = comp;
    contextSeen = true; locked = lockedNow; utcUsable = usableNow;
    liveTakeoff = tracker.takeoffPosition(); liveUtc = utc;
    if (active) evaluate(captured.handle, now);
}

void RidSystemLocationPairing::observeGpi(const RidLocationApplicabilityInput& input,
    const DroneStateV1& state, const RidUtcEvidenceInfo& e)
{
    const uint32_t boot = input.bootMs, rx = input.latestReceivedMs;
    if (!advance(rx) || !contextSeen) return;
    if (!input.eventUsable || input.reception == RidGpiReception::CONFLICT ||
        input.reception == RidGpiReception::REORDERED || input.reception == RidGpiReception::SOURCE_MISMATCH ||
        input.reception == RidGpiReception::CLOCK_UNRESOLVED || input.reception == RidGpiReception::ID_EXHAUSTED)
    {
        observation.usable = false;
        invalidate(input.reception == RidGpiReception::CONFLICT ? Reason::GPI_CONFLICT :
                   input.reception == RidGpiReception::REORDERED ? Reason::GPI_REORDERED : Reason::LOCATION_POSITION_INVALID);
        return;
    }
    if (!input.observed || !input.positionAccepted || input.systemId != sourceSystem || input.componentId != sourceComponent ||
        input.utcValid != state.locationTimestampValid || input.utcUs != state.locationTimestampUtcUs ||
        !e.positionTimeObserved || !e.positionReceptionTimeValid || e.positionBootMs != boot ||
        e.positionReceivedMs != rx || state.positionUpdatedMs != rx || !state.positionValid)
    {
        observation.usable = false; invalidate(Reason::LOCATION_POSITION_INVALID); return;
    }
    if (input.reception == RidGpiReception::DUPLICATE)
    {
        // An actual duplicate reception is recorded, but not a new source event.
        // Different content for the same boot tag is ambiguous, not a fresh fix.
        if (!gpiSeen || input.observation != observation.id.observation ||
            input.sourceGeneration != observation.original.sourceGeneration || boot != observation.id.bootMs ||
            state.latitudeDeg != observation.latitude || state.longitudeDeg != observation.longitude ||
            state.locationTimestampValid != observation.original.utcValid ||
            (state.locationTimestampValid && state.locationTimestampUtcUs != observation.original.utcUs))
        { observation.usable = false; invalidate(Reason::GPI_CONFLICT); }
        observation.latestRxMs = rx;
        return;
    }
    if (gpiSeen && input.sourceGeneration == observation.original.sourceGeneration &&
        (boot <= observation.id.bootMs || input.observation <= observation.id.observation))
    { observation.usable = false; invalidate(Reason::GPI_REORDERED); return; }
    if (input.reception != RidGpiReception::NEW_EVENT || !input.observation) return;
    gpiSeen = true;
    observation = Observation();
    observation.id.valid = true;
    observation.id.systemId = sourceSystem; observation.id.componentId = sourceComponent;
    observation.id.observation = input.observation;
    observation.id.clockGeneration = clockGeneration; observation.id.lifecycleGeneration = lifecycleGeneration;
    observation.id.bootMs = boot; observation.id.firstReceivedMs = input.receivedMs;
    observation.latestRxMs = rx; observation.latitude = state.latitudeDeg; observation.longitude = state.longitudeDeg;
    observation.original = input;
    observation.utcAtCapture = e;
    observation.provenanceValid = state.locationTimestampValid &&
        matchesLocationUtc(input.anchor, boot, state.locationTimestampUtcUs, policy.maxBootSeparationMs);
    observation.usable = utcUsable;
}

RidGpiApplicabilityEvidence RidSystemLocationPairing::applicabilityEvidence() const
{
    RidGpiApplicabilityEvidence e;
    e.event = observation.id; e.location = observation.original; e.utcAtCapture = observation.utcAtCapture;
    return e;
}

RidGpiApplicabilityContext RidSystemLocationPairing::applicabilityContext() const
{
    RidGpiApplicabilityContext c;
    c.available = contextSeen; c.eventStreamValid = observation.usable;
    c.systemId = sourceSystem; c.componentId = sourceComponent;
    c.clockGeneration = clockGeneration; c.lifecycleGeneration = lifecycleGeneration; c.utc = liveUtc;
    c.event = observation.id;
    return c;
}

void RidSystemLocationPairing::update(const RidSystemPreparation& preparation, const DroneStateV1& state,
    const RidLocationAgeInfo& guard, uint32_t now)
{
    if (!advance(now)) return;
    livePreparation = preparation.result();
    policyMatches = samePolicy(policy, preparation.timestampPolicy());
    stateSeen = true; livePositionValid = state.positionValid; liveTimestampValid = state.locationTimestampValid;
    liveGuard = guard;
    if (active) evaluate(captured.handle, now);
}

Reason RidSystemLocationPairing::check(uint32_t now) const
{
    if (!contextSeen || !stateSeen) return Reason::OBSERVATION_UNAVAILABLE;
    if (!policyMatches || captured.checkpoint.qualityPolicy != policy.quality) return Reason::POLICY_MISMATCH;
    if (policy.quality == RidSystemUtcQualityPolicy::STRICT && !captured.checkpoint.utcSourceExternallyVerified)
        return Reason::SOURCE_QUALITY_UNVERIFIED;
    if (captured.event.systemId != sourceSystem || captured.event.componentId != sourceComponent) return Reason::SOURCE_CHANGED;
    if (captured.event.clockGeneration != clockGeneration) return Reason::CLOCK_SESSION_CHANGED;
    if (captured.event.lifecycleGeneration != lifecycleGeneration || !sameTakeoff(captured.takeoff, liveTakeoff))
        return Reason::LIFECYCLE_CHANGED;
    if (!locked || !liveTakeoff.positionValid) return Reason::NO_LOCKED_TAKEOFF;
    if (!usable(liveUtc)) return Reason::UTC_EVIDENCE_INVALID;
    if (!fresh(now, liveUtc.referenceReceivedMs, policy.maxSystemReceptionAgeMs) ||
        !fresh(now, captured.locationAnchorReceivedMs, policy.maxSystemReceptionAgeMs) ||
        !fresh(now, captured.checkpoint.timing.systemReceivedMs, policy.maxSystemReceptionAgeMs)) return Reason::UTC_STALE;
    if (!livePositionValid) return Reason::LOCATION_POSITION_INVALID;
    if (!liveTimestampValid) return Reason::LOCATION_TIMESTAMP_UNAVAILABLE;
    if (!liveGuard.receiveAgeAvailable) return Reason::LOCATION_GUARD_UNAVAILABLE;
    if (liveGuard.clockAmbiguous) return Reason::LOCATION_CLOCK_AMBIGUOUS;
    if (liveGuard.timestampStale || liveGuard.gpiSuppressed) return Reason::LOCATION_STALE;
    if (!fresh(now, captured.event.firstReceivedMs, policy.maxGpiReceptionAgeMs)) return Reason::EVENT_EXPIRED;
    const uint32_t elapsed = static_cast<uint32_t>(now - captured.capturedMs);
    const uint32_t sinceGate = static_cast<uint32_t>(now - captured.checkpoint.timing.nowMs);
    if (elapsed > HALF || sinceGate > HALF) return Reason::MONOTONIC_AMBIGUOUS;
    if (static_cast<uint64_t>(captured.locationGuard.receiveAgeMs) + elapsed >= policy.maxGpiReceptionAgeMs)
        return Reason::EVENT_EXPIRED;
    if (captured.locationGuard.timestampAgeAvailable &&
        static_cast<uint64_t>(captured.locationGuard.timestampAgeEstimateMs) + elapsed > RidLocationAgeMonitor::MAX_DYNAMIC_AGE_MS)
        return Reason::LOCATION_STALE;
    // Age the original accepted screening result; never rerun the gate with an
    // old GPI disguised as live, and never re-anchor or retime the stored UTC.
    if (!fresh(now, captured.checkpoint.timing.firstGpiReceivedMs, policy.maxGpiReceptionAgeMs)) return Reason::EVENT_EXPIRED;
    if (captured.checkpoint.timing.policyAgeMs < 0 ||
        static_cast<uint64_t>(captured.checkpoint.timing.policyAgeMs) + sinceGate >= policy.maxSampleAgeEstimateMs ||
        (policy.quality == RidSystemUtcQualityPolicy::EXPLICIT_LAB &&
         static_cast<uint32_t>(now - captured.event.firstReceivedMs) >= policy.maxSampleAgeEstimateMs))
        return Reason::SAMPLE_EXPIRED;
    return Reason::NONE;
}

RidSystemPairingEvaluation RidSystemLocationPairing::evaluate(uint64_t handle, uint32_t now)
{
    if (!advance(now)) return lastEvaluation;
    RidSystemPairingEvaluation result;
    result.handle = handle;
    if (!active) { result.reason = lastReason; lastEvaluation = result; return result; }
    if (handle != captured.handle) { result.reason = Reason::SELECTION_MISMATCH; return result; }
    // Preserve caller/snapshot ordering in advance(now). Never feed the fresh
    // processing tick back into that timeline; provider retirement may still
    // carry the same saved snapshot. All candidate ages are checked at P.
    const Reason why = check(processingClock ? lastProcessingMs : now);
    if (why != Reason::NONE) { invalidate(why); return lastEvaluation; }
    result.candidateValid = true; result.locationCommitted = committed;
    result.eligible = committed;
    result.reason = committed ? Reason::NONE : Reason::AWAITING_LOCATION_START;
    if (committed) { result.packetLength = sizeof(result.packet); memcpy(result.packet, captured.systemPacket, sizeof(result.packet)); }
    lastEvaluation = result;
    return result;
}

void RidSystemLocationPairing::capture(uint64_t selection, const RidLocationEventIdentity& expected,
    uint32_t now, const DroneStateV1& outgoing, const RidLocationAgeInfo& guard, const uint8_t* packet, size_t length)
{
    if (!advance(now)) return;
    if (selection == 0 || selection < highestSelection || selection <= closedSelection) return;
    highestSelection = selection;
    if (active && captured.selection == selection && (starting || committed))
    { invalidate(Reason::SELECTION_LOCKED); return; }
    const auto reject = [&](Reason why) { closedSelection = selection; invalidate(why); };
    if (!expected.valid || expected != observation.id || !observation.usable)
    { reject(Reason::LOCATION_EVENT_MISMATCH); return; }
    if (observation.expired) { reject(Reason::EVENT_EXPIRED); return; }
    if (!outgoing.positionValid) { reject(Reason::LOCATION_POSITION_INVALID); return; }
    if (!outgoing.locationTimestampValid) { reject(Reason::LOCATION_TIMESTAMP_UNAVAILABLE); return; }
    if (guard.clockAmbiguous) { reject(Reason::LOCATION_CLOCK_AMBIGUOUS); return; }
    if (guard.timestampStale || guard.gpiSuppressed) { reject(Reason::LOCATION_STALE); return; }
    if (!guard.receiveAgeAvailable) { reject(Reason::LOCATION_GUARD_UNAVAILABLE); return; }
    if (outgoing.positionUpdatedMs != observation.latestRxMs || guard.positionBootMs != expected.bootMs ||
        outgoing.latitudeDeg != observation.latitude || outgoing.longitudeDeg != observation.longitude ||
        guard.receiveAgeMs != static_cast<uint32_t>(now - expected.firstReceivedMs))
    { reject(Reason::LOCATION_EVENT_MISMATCH); return; }
    if (!observation.original.utcValid || !observation.provenanceValid || outgoing.locationTimestampUtcUs != observation.original.utcUs)
    { reject(Reason::UTC_PROVENANCE_UNAVAILABLE); return; }
    uint8_t canonical[25];
    RidLocationEncoder().encode(RidLocationMapper().map(outgoing), canonical);
    if (packet == nullptr || length != sizeof(canonical) || memcmp(packet, canonical, sizeof(canonical)) != 0)
    { reject(Reason::LOCATION_PAYLOAD_MISMATCH); return; }
    if (active && captured.selection == selection && captured.event == expected &&
        memcmp(captured.locationPacket, packet, sizeof(canonical)) == 0)
    { evaluate(captured.handle, now); return; } // No age/checkpoint renewal.
    const auto& p = livePreparation;
    const auto& t = p.gate.timing;
    if (!p.prepared || !p.encoderSuccess || !p.encoderAttempted || !p.mapperAttempted ||
        !p.mappedPositionValid || !p.mappedTimestampValid || p.block != RidSystemPreparationBlock::NONE ||
        p.packetLength != 25 || p.packet[0] != 0x42)
    { reject(Reason::SYSTEM_NOT_PREPARED); return; }
    if (!p.gate.timestampValid || !p.gate.immutableEvidenceValidated || p.gate.applicabilityEvent != expected ||
        p.gate.rejection != RidSystemTimestampRejection::NONE ||
        p.gate.evidenceState != RidUtcEvidenceState::CONSISTENT || !t.systemReceptionAgeAvailable ||
        !t.originalGpiAvailable || !t.policyAgeAvailable || t.policyAgeMs < 0 ||
        t.nowMs != p.evaluatedMs || !p.gpiObserved || !p.gpiReceptionTimeValid ||
        p.gpiBootMs != expected.bootMs || p.gpiReceivedMs != expected.firstReceivedMs ||
        t.gpiBootMs != expected.bootMs || t.gpiReceivedMs != expected.firstReceivedMs ||
        t.firstGpiReceivedMs != expected.firstReceivedMs ||
        t.systemUtcUs != observation.original.anchor.utcUs || t.systemBootMs != observation.original.anchor.bootMs ||
        t.systemReceivedMs != observation.original.anchor.receivedMs)
    { reject(Reason::TIMESTAMP_CHECKPOINT_INVALID); return; }
    if (p.gate.timestampUtcUs != observation.original.utcUs)
    {
        recordUtcFailure(selection, now, p);
        reject(Reason::UTC_APPLICABILITY_MISMATCH);
        return;
    }
    RidSystemSource timestamp;
    timestamp.timestampValid = true; timestamp.timestampUtcUs = observation.original.utcUs;
    const auto mapped = RidSystemMapper().map(timestamp);
    const uint32_t encodedCode = uint32_t(p.packet[20]) | uint32_t(p.packet[21]) << 8 |
        uint32_t(p.packet[22]) << 16 | uint32_t(p.packet[23]) << 24;
    if (!mapped.timestampValid || mapped.timestampCode != p.gate.timestampCode || encodedCode != p.gate.timestampCode ||
        p.gate.sourceQuality != RidUtcSourceQuality::UNVERIFIED || p.gate.utcSourceExternallyVerified ||
        (policy.quality == RidSystemUtcQualityPolicy::EXPLICIT_LAB && !p.gate.laboratoryPolicyUsed))
    { reject(Reason::TIMESTAMP_CHECKPOINT_INVALID); return; }
    if (active) { ++replacementCount; active = starting = committed = false; }
    if (!increment(captureSequence)) return;
    captured = RidSystemLocationCandidate();
    captured.handle = captureSequence; captured.selection = selection; captured.event = expected;
    captured.capturedMs = now; captured.latestGpiReceivedMs = observation.latestRxMs;
    captured.sourceGeneration = observation.original.sourceGeneration;
    captured.applicabilityValid = true; captured.applicabilityUtcUs = observation.original.utcUs;
    captured.locationAnchorUtcUs = observation.original.anchor.utcUs; captured.locationAnchorBootMs = observation.original.anchor.bootMs;
    captured.locationAnchorReceivedMs = observation.original.anchor.receivedMs; captured.locationGuard = guard;
    captured.takeoff = liveTakeoff; captured.checkpoint = p.gate;
    memcpy(captured.locationPacket, packet, 25); memcpy(captured.systemPacket, p.packet, 25);
    active = true; starting = committed = false;
    evaluate(captured.handle, now);
}

void RidSystemLocationPairing::recordUtcFailure(uint64_t selection, uint32_t now,
    const RidSystemPreparationResult& p)
{
    RidSystemPairingUtcFailure next;
    next.available = true;
    next.count = utcFailure.count;
    if (next.count != UINT64_MAX) ++next.count;
    next.countSaturated = utcFailure.countSaturated || utcFailure.count == UINT64_MAX;
    next.capturedMs = now; next.selection = selection;
    next.reason = Reason::UTC_APPLICABILITY_MISMATCH; // Known capture-stage failure.
    next.locationEvent = observation.id;
    next.locationLatestReceivedMs = observation.latestRxMs;
    next.locationUtcValid = observation.original.utcValid;
    next.locationUtcUs = observation.original.utcUs; // Exact right-hand comparison operand.
    next.systemUtcValid = p.gate.timestampValid;
    next.systemUtcUs = p.gate.timestampUtcUs; // Exact left-hand comparison operand.
    next.locationAnchor.available = observation.original.anchor.available;
    next.locationAnchor.valid = observation.original.anchor.valid;
    next.locationAnchor.utcUs = observation.original.anchor.utcUs;
    next.locationAnchor.bootMs = observation.original.anchor.bootMs;
    next.locationAnchor.receivedMs = observation.original.anchor.receivedMs;
    const auto& t = p.gate.timing;
    next.systemAnchor.available = t.systemTimeAvailable && t.systemReceptionTimeAvailable;
    next.systemAnchor.valid = next.systemAnchor.available && p.gate.timestampValid;
    next.systemAnchor.utcUs = t.systemUtcUs; // Original gate input, never current liveUtc.
    next.systemAnchor.bootMs = t.systemBootMs;
    next.systemAnchor.receivedMs = t.systemReceivedMs;
    next.systemGpiBootAvailable = t.gpiTimeAvailable;
    next.systemGpiReceptionAvailable = t.gpiReceptionTimeAvailable;
    next.systemFirstReceptionAvailable = t.originalGpiAvailable;
    next.systemGpiBootMs = t.gpiBootMs; next.systemGpiReceivedMs = t.gpiReceivedMs;
    next.systemFirstReceivedMs = t.firstGpiReceivedMs;
    next.utcDeltaAvailable = RidSystemPairingUtcFailure::signedDifference(next.systemUtcUs, next.locationUtcUs, next.utcDeltaUs);
    next.offsetDeltaAvailable = RidSystemPairingUtcFailure::anchorOffsetDifference(next.systemAnchor, next.locationAnchor, next.offsetDeltaUs);
    next.anchorsIdenticalAvailable = next.locationAnchor.available && next.systemAnchor.available;
    next.anchorsIdentical = next.anchorsIdenticalAvailable &&
        next.locationAnchor.utcUs == next.systemAnchor.utcUs && next.locationAnchor.bootMs == next.systemAnchor.bootMs &&
        next.locationAnchor.receivedMs == next.systemAnchor.receivedMs;
    next.gpiTimingMatchAvailable = next.locationEvent.valid && p.gpiObserved && p.gpiReceptionTimeValid &&
        next.systemGpiBootAvailable && next.systemGpiReceptionAvailable && next.systemFirstReceptionAvailable;
    // Checkpoint identifies the immutable original reception; later duplicate
    // receptions are printed separately and cannot renew the original age.
    next.gpiTimingMatches = next.gpiTimingMatchAvailable &&
        p.gpiBootMs == observation.id.bootMs && p.gpiReceivedMs == observation.id.firstReceivedMs &&
        t.gpiBootMs == observation.id.bootMs && t.gpiReceivedMs == observation.id.firstReceivedMs &&
        t.firstGpiReceivedMs == observation.id.firstReceivedMs;
    utcFailure = next; // Only a later failed comparison replaces this history.
}

void RidSystemLocationPairing::locationPrepared(uint64_t selection, uint32_t now,
    const DroneStateV1& outgoing, const RidLocationAgeInfo& guard, const uint8_t* packet, size_t length)
{ capture(selection, observation.id, now, outgoing, guard, packet, length); }

void RidSystemLocationPairing::recordAckFailure(RidSystemAckFailureBranch branch, uint64_t selection,
    uint32_t completed, bool timeValid, uint32_t now, uint32_t snapshot)
{
    RidSystemPairingAckFailure f;
    f.available=true;f.count=ackFailure.count;
    if(f.count==UINT64_MAX)f.countSaturated=true;else ++f.count;
    f.handle=captured.handle;f.selection=selection;f.event=captured.event;f.branch=branch;
    f.starting=starting;f.committed=committed;f.requestAvailable=starting||committed;
    f.requestedMs=startRequestedMs;f.evaluatedMs=now;
    f.snapshotMs=snapshot;f.processingClockUsed=processingClock!=nullptr;
    if(branch==RidSystemAckFailureBranch::STARTING_STATE)
    {
        if(starting)f.failedChecks|=ACK_ALREADY_STARTING;
        if(committed)f.failedChecks|=ACK_ALREADY_COMMITTED;
    }
    else
    {
        f.callbackAvailable=true;f.callbackTimeValid=timeValid;f.completedMs=completed;
        if(!starting)f.failedChecks|=ACK_NOT_STARTING;
        if(committed)f.failedChecks|=ACK_ALREADY_COMMITTED;
        if(!timeValid)f.failedChecks|=ACK_TIME_UNAVAILABLE;
        f.requestDeltaAvailable=timeValid&&f.requestAvailable;
        f.evaluationDeltaAvailable=timeValid;
        if(f.requestDeltaAvailable)
        {
            f.completionMinusRequestMs=static_cast<uint32_t>(completed-startRequestedMs);
            if(f.completionMinusRequestMs>HALF)f.failedChecks|=ACK_BEFORE_REQUEST;
        }
        if(f.evaluationDeltaAvailable)
        {
            f.evaluationMinusCompletionMs=static_cast<uint32_t>(now-completed);
            if(f.evaluationMinusCompletionMs>HALF)f.failedChecks|=ACK_COMPLETION_FUTURE;
        }
    }
    ackFailure=f;
}

const char* RidSystemLocationPairing::ackBranchName(RidSystemAckFailureBranch b)
{
    return b==RidSystemAckFailureBranch::STARTING_STATE?"STARTING_STATE":
        b==RidSystemAckFailureBranch::STARTED_STATE_OR_TIME?"STARTED_STATE_OR_TIME":"UNKNOWN";
}

void RidSystemLocationPairing::locationStarting(uint64_t selection, uint32_t now)
{
    if (!active || selection != captured.selection) return;
    const auto r = evaluate(captured.handle, now);
    if (!r.candidateValid) return;
    if (starting || committed)
    { recordAckFailure(RidSystemAckFailureBranch::STARTING_STATE,selection,0,false,
        processingClock?lastProcessingMs:now,now);invalidate(Reason::ACK_INVALID);return; }
    starting = true; startRequestedMs = now;
}

void RidSystemLocationPairing::locationStarted(uint64_t selection, uint32_t completed,
    bool timeValid, uint32_t now)
{
    if (!active || selection != captured.selection) return; // Stale completion cannot commit another selection.
    uint32_t processed = 0;
    if (!processingTime(now, processed)) return;
    if (!starting || committed || !timeValid || static_cast<uint32_t>(completed - startRequestedMs) > HALF ||
        static_cast<uint32_t>(processed - completed) > HALF)
    { recordAckFailure(RidSystemAckFailureBranch::STARTED_STATE_OR_TIME,selection,completed,timeValid,processed,now);invalidate(Reason::ACK_INVALID);return; }
    const auto r = evaluate(captured.handle, now);
    if (!r.candidateValid) return;
    committed = true; starting = false;
    evaluate(captured.handle, now);
}

void RidSystemLocationPairing::locationAborted(uint64_t selection, uint32_t now)
{
    if (!advance(now)) return;
    if (active && selection == captured.selection) invalidate(Reason::ABORTED);
}

const char* RidSystemLocationPairing::reasonName(Reason reason)
{
#define NAME(x) case Reason::x: return #x
    switch (reason)
    {
        NAME(NONE); NAME(NO_CANDIDATE); NAME(OBSERVATION_UNAVAILABLE); NAME(SOURCE_CHANGED);
        NAME(CLOCK_SESSION_CHANGED); NAME(LIFECYCLE_CHANGED); NAME(NO_LOCKED_TAKEOFF);
        NAME(LOCATION_POSITION_INVALID); NAME(LOCATION_TIMESTAMP_UNAVAILABLE); NAME(LOCATION_CLOCK_AMBIGUOUS);
        NAME(LOCATION_STALE); NAME(LOCATION_GUARD_UNAVAILABLE); NAME(LOCATION_EVENT_MISMATCH);
        NAME(LOCATION_PAYLOAD_MISMATCH); NAME(UTC_APPLICABILITY_MISMATCH); NAME(UTC_PROVENANCE_UNAVAILABLE);
        NAME(UTC_EVIDENCE_INVALID); NAME(UTC_STALE); NAME(SYSTEM_NOT_PREPARED); NAME(TIMESTAMP_CHECKPOINT_INVALID);
        NAME(POLICY_MISMATCH); NAME(SOURCE_QUALITY_UNVERIFIED); NAME(EVENT_EXPIRED); NAME(SAMPLE_EXPIRED);
        NAME(GPI_REORDERED); NAME(GPI_CONFLICT); NAME(MONOTONIC_AMBIGUOUS); NAME(ID_EXHAUSTED);
        NAME(SELECTION_MISMATCH); NAME(SELECTION_LOCKED); NAME(AWAITING_LOCATION_START); NAME(ACK_INVALID); NAME(ABORTED);
    }
#undef NAME
    return "UNKNOWN";
}
