#include "RidSystemTimestampGate.h"
#include "RidSystemMapper.h"

#include <limits>

namespace
{
constexpr uint32_t HALF_RANGE = UINT32_C(0x7fffffff);

bool validLimit(uint32_t limit)
{
    return limit > 0 && limit <= HALF_RANGE;
}

bool mapTimestamp(uint64_t utcUs, uint32_t& code)
{
    RidSystemSource source;
    source.timestampValid = true;
    source.timestampUtcUs = utcUs;
    const RidSystemMapped mapped = RidSystemMapper().map(source);
    code = mapped.timestampCode;
    return mapped.timestampValid; // Code zero is valid at the ASTM epoch.
}
} // namespace

RidSystemTimestampGate::RidSystemTimestampGate(const RidSystemTimestampGatePolicy& configured)
    : policy(configured)
{
    policyValid = (policy.quality == RidSystemUtcQualityPolicy::STRICT ||
                   policy.quality == RidSystemUtcQualityPolicy::EXPLICIT_LAB) &&
        validLimit(policy.maxSystemReceptionAgeMs) && validLimit(policy.maxGpiReceptionAgeMs) &&
        validLimit(policy.maxSampleAgeEstimateMs) && validLimit(policy.maxBootSeparationMs) &&
        policy.maxDifferentialDelayMs <= HALF_RANGE &&
        (policy.quality != RidSystemUtcQualityPolicy::EXPLICIT_LAB ||
         (policy.labMinDifferentialDelayMs <= 0 &&
          static_cast<int64_t>(policy.labMinDifferentialDelayMs) >= -static_cast<int64_t>(HALF_RANGE)));
}

RidSystemTimestampGateResult RidSystemTimestampGate::evaluate(const RidUtcEvidenceInfo& e,
                                                             const DroneStateV1& location,
                                                             uint32_t nowMs)
{
    RidSystemTimestampGateResult result;
    result.evidenceState = e.state;
    result.evidenceIssue = e.issue;
    result.sourceQuality = e.sourceQuality;
    result.qualityPolicy = policy.quality;
    // There is no genuine externally verified classification in Fix #6B.
    // Do not add an injectable "verified" bool or infer one from consistency.
    result.utcSourceExternallyVerified = false;
    const bool laboratory = policy.quality == RidSystemUtcQualityPolicy::EXPLICIT_LAB;
    const int32_t minimumLagMs = laboratory ? policy.labMinDifferentialDelayMs : 0;
    auto& timing = result.timing;
    timing.nowMs = nowMs;
    timing.allowedLagMinMs = minimumLagMs;
    timing.allowedLagMaxMs = policy.maxDifferentialDelayMs;
    timing.systemTimeAvailable = e.systemTimeObserved;
    if (timing.systemTimeAvailable) timing.systemBootMs = e.referenceBootMs;
    if (timing.systemTimeAvailable) timing.systemUtcUs = e.referenceUtcUs;
    timing.systemReceptionTimeAvailable = e.systemTimeObserved && e.receptionTimeValid;
    if (timing.systemReceptionTimeAvailable) timing.systemReceivedMs = e.referenceReceivedMs;
    timing.gpiTimeAvailable = e.positionTimeObserved;
    if (timing.gpiTimeAvailable) timing.gpiBootMs = e.positionBootMs;
    timing.gpiReceptionTimeAvailable = e.positionTimeObserved && e.positionReceptionTimeValid;
    if (timing.gpiReceptionTimeAvailable) timing.gpiReceivedMs = e.positionReceivedMs;
    const auto reject = [&result](RidSystemTimestampRejection reason) {
        result.rejection = reason;
        return result;
    };
    using Reject = RidSystemTimestampRejection;
    if (!policyValid) return reject(Reject::INVALID_POLICY);
    if (clockSeen && static_cast<uint32_t>(nowMs - lastNowMs) > HALF_RANGE)
        return reject(Reject::MONOTONIC_TIME_AMBIGUOUS);
    clockSeen = true;
    lastNowMs = nowMs;
    if (sampleSeen && static_cast<uint32_t>(nowMs - firstSampleRxMs) >= policy.maxGpiReceptionAgeMs)
        sampleExpired = true; // Latch stale identity, including across a full tick cycle.

    if (!e.systemTimeObserved) return reject(Reject::NO_SYSTEM_TIME);
    if (e.rebootSuspected) return reject(Reject::FC_REBOOT_AMBIGUOUS);
    if (e.rolloverConsistentWithObservations) return reject(Reject::FC_ROLLOVER_AMBIGUOUS);
    if (e.clockDiscontinuityDetected) return reject(Reject::CLOCK_DISCONTINUITY);
    switch (e.state)
    {
        case RidUtcEvidenceState::UNAVAILABLE: return reject(Reject::UTC_UNAVAILABLE);
        case RidUtcEvidenceState::OBSERVED: return reject(Reject::UTC_NOT_CONSISTENT);
        case RidUtcEvidenceState::AMBIGUOUS: return reject(Reject::UTC_AMBIGUOUS);
        case RidUtcEvidenceState::STALE: return reject(Reject::UTC_STALE);
        case RidUtcEvidenceState::CONSISTENT: break;
        default: return reject(Reject::INVALID_EVIDENCE);
    }
    if (!e.receptionTimeValid || !e.receptionAgeAvailable)
        return reject(Reject::SYSTEM_RECEPTION_INVALID);
    const uint32_t systemAge = static_cast<uint32_t>(nowMs - e.referenceReceivedMs);
    timing.systemReceptionAgeAvailable = true;
    timing.systemReceptionAgeMs = systemAge;
    if (systemAge > HALF_RANGE) return reject(Reject::SYSTEM_RECEPTION_FUTURE);
    if (systemAge >= policy.maxSystemReceptionAgeMs) return reject(Reject::UTC_STALE);
    if (!e.policyValid || !e.utcReferenceValid || !e.mutuallyConsistent ||
        !e.usableForClockConsistency || e.consistentObservations < 2 ||
        e.issue != RidUtcEvidenceIssue::NONE || e.sourceQuality != RidUtcSourceQuality::UNVERIFIED)
        return reject(Reject::INVALID_EVIDENCE);
    uint32_t unusedCode = 0;
    if (!mapTimestamp(e.referenceUtcUs, unusedCode))
        return reject(Reject::UTC_REFERENCE_OUT_OF_RANGE);
    if (anchorSeen && static_cast<uint32_t>(e.referenceReceivedMs - lastAnchorRxMs) > HALF_RANGE)
        return reject(Reject::UTC_EVIDENCE_REORDERED);
    if (anchorSeen && e.referenceBootMs < lastAnchorBootMs)
    {
        // A fresh, already-CONSISTENT Fix #6B anchor has completed its own
        // recovery sequence. End the previous GPI cache epoch, then require
        // post-confirmation reception instead of reusing a pre-recovery sample.
        sampleSeen = false;
        sampleExpired = false;
        requirePostRecoveryGpi = true;
        recoveryRxMs = e.referenceReceivedMs;
    }
    anchorSeen = true;
    lastAnchorBootMs = e.referenceBootMs;
    lastAnchorRxMs = e.referenceReceivedMs;

    if (!e.positionTimeObserved) return reject(Reject::NO_GPI);
    if (!location.positionValid) return reject(Reject::GPI_NOT_ACCEPTED);
    if (!e.positionReceptionTimeValid) return reject(Reject::GPI_RECEPTION_INVALID);
    if (location.positionUpdatedMs != e.positionReceivedMs)
        return reject(Reject::GPI_EVENT_MISMATCH);
    const uint32_t gpiAge = static_cast<uint32_t>(nowMs - e.positionReceivedMs);
    timing.gpiReceptionAgeAvailable = true;
    timing.gpiReceptionAgeMs = gpiAge;
    if (gpiAge > HALF_RANGE) return reject(Reject::GPI_RECEPTION_FUTURE);
    if (gpiAge >= policy.maxGpiReceptionAgeMs) return reject(Reject::GPI_STALE);
    if (requirePostRecoveryGpi)
    {
        const uint32_t afterRecovery = static_cast<uint32_t>(e.positionReceivedMs - recoveryRxMs);
        if (afterRecovery == 0 || afterRecovery > HALF_RANGE)
            return reject(Reject::GPI_BEFORE_CLOCK_RECOVERY);
    }

    // Refuse an unsigned 49.7-day offset or an inferred counter epoch. Work
    // only with a bounded ordinary difference in the same raw boot domain.
    const uint32_t magnitude = e.positionBootMs >= e.referenceBootMs
        ? e.positionBootMs - e.referenceBootMs : e.referenceBootMs - e.positionBootMs;
    if (magnitude > HALF_RANGE) return reject(Reject::FC_ROLLOVER_AMBIGUOUS);
    if (magnitude > policy.maxBootSeparationMs) return reject(Reject::BOOT_SEPARATION_EXCEEDED);
    if (sampleSeen && e.positionBootMs < sampleBootMs)
        return reject(Reject::GPI_REORDERED);
    if (!sampleSeen || e.positionBootMs != sampleBootMs)
    {
        sampleSeen = true;
        sampleBootMs = e.positionBootMs;
        firstSampleRxMs = e.positionReceivedMs;
        sampleExpired = false;
    }
    const uint32_t originalGpiAge = static_cast<uint32_t>(nowMs - firstSampleRxMs);
    timing.originalGpiAvailable = true;
    timing.firstGpiReceivedMs = firstSampleRxMs;
    timing.originalGpiAgeMs = originalGpiAge;
    if (sampleExpired || originalGpiAge > HALF_RANGE ||
        originalGpiAge >= policy.maxGpiReceptionAgeMs)
    {
        sampleExpired = true;
        return reject(Reject::CACHED_GPI_STALE);
    }

    result = finishTiming(result, e.referenceUtcUs, e.positionBootMs >= e.referenceBootMs,
                          magnitude, systemAge, originalGpiAge);
    if (result.timestampValid || result.rejection == Reject::SOURCE_QUALITY_UNVERIFIED)
        requirePostRecoveryGpi = false;
    return result;
}

RidSystemTimestampGateResult RidSystemTimestampGate::finishTiming(RidSystemTimestampGateResult result,
    uint64_t anchorUtc, bool gpiAfterAnchor, uint32_t magnitude, uint32_t systemAge, uint32_t originalGpiAge)
{
    using Reject = RidSystemTimestampRejection;
    const auto reject = [&result](Reject why) { result.rejection = why; return result; };
    const bool laboratory = policy.quality == RidSystemUtcQualityPolicy::EXPLICIT_LAB;
    const int32_t minimumLagMs = laboratory ? policy.labMinDifferentialDelayMs : 0;
    auto& timing = result.timing;
    // Both ages are independently fresh, so their signed difference is safe
    // even when the local uint32 reception counter crossed zero.
    const int64_t bootDelta = gpiAfterAnchor
        ? static_cast<int64_t>(magnitude) : -static_cast<int64_t>(magnitude);
    const int64_t receptionDelta = static_cast<int64_t>(systemAge) - originalGpiAge;
    const int64_t inferredLag = receptionDelta - bootDelta;
    timing.lagAvailable = true;
    timing.bootDeltaMs = bootDelta;
    timing.receptionDeltaMs = receptionDelta;
    timing.inferredLagMs = inferredLag;
    if (inferredLag < minimumLagMs) return reject(Reject::SAMPLE_FUTURE);
    if (inferredLag > policy.maxDifferentialDelayMs) return reject(Reject::BOOT_RECEPTION_MISMATCH);
    timing.laboratoryNegativeLagUsed = laboratory && inferredLag < 0;
    const int64_t sampleAgeEstimate = static_cast<int64_t>(systemAge) - bootDelta;
    timing.sampleAgeEstimateAvailable = true;
    timing.sampleAgeEstimateMs = sampleAgeEstimate;
    if (sampleAgeEstimate < 0) return reject(Reject::SAMPLE_FUTURE);
    // LAB screening must not become younger than the retained first GPI RX.
    // Neither value bounds physical GNSS measurement age or proves BUR0030.
    const int64_t policyAge = laboratory && sampleAgeEstimate < static_cast<int64_t>(originalGpiAge)
        ? static_cast<int64_t>(originalGpiAge) : sampleAgeEstimate;
    timing.policyAgeAvailable = true;
    timing.policyAgeMs = policyAge;
    if (policyAge >= policy.maxSampleAgeEstimateMs) return reject(Reject::SAMPLE_STALE);

    // Multiply the bounded magnitude in uint64, never an absolute boot offset.
    const uint64_t deltaUs = static_cast<uint64_t>(magnitude) * UINT64_C(1000);
    uint64_t applicabilityUtcUs = 0;
    if (bootDelta >= 0)
    {
        if (deltaUs > std::numeric_limits<uint64_t>::max() - anchorUtc)
            return reject(Reject::UTC_ARITHMETIC_OVERFLOW);
        applicabilityUtcUs = anchorUtc + deltaUs;
    }
    else
    {
        if (deltaUs > anchorUtc) return reject(Reject::UTC_ARITHMETIC_OVERFLOW);
        applicabilityUtcUs = anchorUtc - deltaUs;
    }
    uint32_t code = 0;
    if (!mapTimestamp(applicabilityUtcUs, code)) return reject(Reject::TIMESTAMP_OUT_OF_RANGE);
    if (policy.quality == RidSystemUtcQualityPolicy::STRICT && !result.utcSourceExternallyVerified)
        return reject(Reject::SOURCE_QUALITY_UNVERIFIED);

    result.timestampValid = true;
    result.timestampUtcUs = applicabilityUtcUs;
    result.timestampCode = code;
    result.laboratoryPolicyUsed = policy.quality == RidSystemUtcQualityPolicy::EXPLICIT_LAB;
    return result;
}

namespace
{
bool sameFrozen(const RidGpiApplicabilityEvidence& a, const RidGpiApplicabilityEvidence& b)
{
    const auto& x = a.utcAtCapture; const auto& y = b.utcAtCapture;
    return a.event == b.event && a.location.anchor == b.location.anchor &&
        a.location.observed == b.location.observed && a.location.positionAccepted == b.location.positionAccepted &&
        a.location.utcValid == b.location.utcValid && a.location.utcUs == b.location.utcUs &&
        a.location.systemId == b.location.systemId && a.location.componentId == b.location.componentId &&
        a.location.bootMs == b.location.bootMs && a.location.receivedMs == b.location.receivedMs &&
        x.state == y.state && x.issue == y.issue && x.sourceQuality == y.sourceQuality && x.policyValid == y.policyValid &&
        x.systemTimeObserved == y.systemTimeObserved && x.utcReferenceValid == y.utcReferenceValid &&
        x.receptionTimeValid == y.receptionTimeValid && x.referenceUtcUs == y.referenceUtcUs &&
        x.referenceBootMs == y.referenceBootMs && x.referenceReceivedMs == y.referenceReceivedMs &&
        x.receptionAgeAvailable == y.receptionAgeAvailable && x.receptionAgeMs == y.receptionAgeMs &&
        x.consistentObservations == y.consistentObservations && x.mutuallyConsistent == y.mutuallyConsistent &&
        x.clockDiscontinuityDetected == y.clockDiscontinuityDetected && x.rebootSuspected == y.rebootSuspected &&
        x.rolloverConsistentWithObservations == y.rolloverConsistentWithObservations &&
        x.usableForClockConsistency == y.usableForClockConsistency && x.positionTimeObserved == y.positionTimeObserved &&
        x.positionBootMs == y.positionBootMs && x.positionReceivedMs == y.positionReceivedMs &&
        x.positionReceptionTimeValid == y.positionReceptionTimeValid;
}
RidSystemTimestampRejection continuityIssue(const RidUtcEvidenceInfo& e)
{
    using R = RidSystemTimestampRejection;
    if (!e.systemTimeObserved) return R::NO_SYSTEM_TIME;
    if (e.rebootSuspected) return R::FC_REBOOT_AMBIGUOUS;
    if (e.rolloverConsistentWithObservations) return R::FC_ROLLOVER_AMBIGUOUS;
    if (e.clockDiscontinuityDetected) return R::CLOCK_DISCONTINUITY;
    if (e.state == RidUtcEvidenceState::UNAVAILABLE) return R::UTC_UNAVAILABLE;
    if (e.state == RidUtcEvidenceState::OBSERVED) return R::UTC_NOT_CONSISTENT;
    if (e.state == RidUtcEvidenceState::AMBIGUOUS) return R::UTC_AMBIGUOUS;
    if (e.state == RidUtcEvidenceState::STALE) return R::UTC_STALE;
    if (!e.receptionTimeValid || !e.receptionAgeAvailable) return R::SYSTEM_RECEPTION_INVALID;
    if (e.state != RidUtcEvidenceState::CONSISTENT || !e.policyValid || !e.utcReferenceValid ||
        !e.mutuallyConsistent || !e.usableForClockConsistency || e.consistentObservations < 2 ||
        e.issue != RidUtcEvidenceIssue::NONE || e.sourceQuality != RidUtcSourceQuality::UNVERIFIED)
        return R::INVALID_EVIDENCE;
    return R::NONE;
}
}

RidSystemTimestampGateResult RidSystemTimestampGate::evaluateCaptured(const RidGpiApplicabilityEvidence& e,
    const RidGpiApplicabilityContext& current, uint32_t now)
{
    using R = RidSystemTimestampRejection;
    RidSystemTimestampGateResult result;
    result.qualityPolicy = policy.quality; result.evidenceState = current.utc.state;
    result.evidenceIssue = current.utc.issue; result.sourceQuality = e.utcAtCapture.sourceQuality;
    auto& t = result.timing;
    t.nowMs = now; t.allowedLagMinMs = policy.quality == RidSystemUtcQualityPolicy::EXPLICIT_LAB ? policy.labMinDifferentialDelayMs : 0;
    t.allowedLagMaxMs = policy.maxDifferentialDelayMs;
    const auto reject = [&result](R why) { result.rejection = why; return result; };
    if (!policyValid) return reject(R::INVALID_POLICY);
    if (clockSeen && static_cast<uint32_t>(now - lastNowMs) > HALF_RANGE) return reject(R::MONOTONIC_TIME_AMBIGUOUS);
    clockSeen = true; lastNowMs = now;
    if (frozenSeen && static_cast<uint32_t>(now - lastFrozen.event.firstReceivedMs) >= policy.maxGpiReceptionAgeMs)
        frozenExpired = true;
    if (!e.event.valid || !e.location.observed) return reject(R::NO_GPI);
    const auto& a = e.location.anchor;
    const auto& original = e.utcAtCapture;
    if (!current.available || e.event != current.event || !e.event.observation || !e.event.clockGeneration || !e.event.lifecycleGeneration ||
        e.event.systemId != current.systemId || e.event.componentId != current.componentId ||
        e.event.clockGeneration != current.clockGeneration || e.location.systemId != e.event.systemId ||
        e.event.lifecycleGeneration != current.lifecycleGeneration ||
        e.location.componentId != e.event.componentId || e.location.bootMs != e.event.bootMs ||
        e.location.receivedMs != e.event.firstReceivedMs)
        return reject(R::APPLICABILITY_EVENT_MISMATCH);
    if (frozenSeen && lastFrozen.event.systemId == e.event.systemId && lastFrozen.event.componentId == e.event.componentId &&
        lastFrozen.event.clockGeneration == e.event.clockGeneration)
    {
        if (e.event.observation < lastFrozen.event.observation || e.event.bootMs < lastFrozen.event.bootMs)
            return reject(R::GPI_REORDERED);
        if (e.event.observation == lastFrozen.event.observation)
        {
            if (!sameFrozen(e, lastFrozen)) return reject(R::APPLICABILITY_EVIDENCE_CHANGED);
            if (frozenExpired) return reject(R::CACHED_GPI_STALE);
        }
        else if (e.event.bootMs == lastFrozen.event.bootMs) return reject(R::APPLICABILITY_EVIDENCE_CHANGED);
    }
    else if (frozenSeen && e.event.clockGeneration != lastFrozen.event.clockGeneration &&
             (static_cast<uint32_t>(e.location.receivedMs - original.referenceReceivedMs) == 0 ||
              static_cast<uint32_t>(e.location.receivedMs - original.referenceReceivedMs) > HALF_RANGE))
        return reject(R::GPI_BEFORE_CLOCK_RECOVERY);
    if (!frozenSeen || e.event != lastFrozen.event) { lastFrozen = e; frozenSeen = true; frozenExpired = false; }
    if (!e.location.positionAccepted) return reject(R::GPI_NOT_ACCEPTED);
    if (!a.available) return reject(R::NO_SYSTEM_TIME);
    if (!a.valid || !e.location.utcValid) return reject(R::UTC_UNAVAILABLE);
    if (a.systemId != e.event.systemId || a.componentId != e.event.componentId)
        return reject(R::APPLICABILITY_EVENT_MISMATCH);
    R issue = continuityIssue(original);
    if (issue != R::NONE) return reject(issue); // Never backfill missing original consistency.
    if (!current.eventStreamValid) return reject(R::GPI_NOT_ACCEPTED);
    issue = continuityIssue(current.utc);
    if (issue != R::NONE) return reject(issue);
    if (!original.positionTimeObserved || !original.positionReceptionTimeValid ||
        original.positionBootMs != e.event.bootMs || original.positionReceivedMs != e.location.receivedMs ||
        a.utcUs != original.referenceUtcUs || a.bootMs != original.referenceBootMs)
        return reject(R::APPLICABILITY_EVENT_MISMATCH);
    if (static_cast<uint32_t>(e.location.receivedMs - a.receivedMs) > HALF_RANGE ||
        static_cast<uint32_t>(a.receivedMs - original.referenceReceivedMs) > HALF_RANGE)
        return reject(R::SYSTEM_RECEPTION_FUTURE);
    const uint32_t systemAge = static_cast<uint32_t>(now - a.receivedMs);
    t.systemTimeAvailable = true; t.systemUtcUs = a.utcUs; t.systemBootMs = a.bootMs;
    t.systemReceptionTimeAvailable = true; t.systemReceivedMs = a.receivedMs;
    t.systemReceptionAgeAvailable = systemAge <= HALF_RANGE; t.systemReceptionAgeMs = systemAge;
    if (systemAge > HALF_RANGE) return reject(R::SYSTEM_RECEPTION_FUTURE);
    if (systemAge >= policy.maxSystemReceptionAgeMs ||
        static_cast<uint32_t>(now - original.referenceReceivedMs) >= policy.maxSystemReceptionAgeMs ||
        static_cast<uint32_t>(now - current.utc.referenceReceivedMs) >= policy.maxSystemReceptionAgeMs ||
        static_cast<uint32_t>(e.location.receivedMs - original.referenceReceivedMs) >= policy.maxSystemReceptionAgeMs)
        return reject(R::UTC_STALE);
    if (static_cast<uint32_t>(current.utc.referenceReceivedMs - original.referenceReceivedMs) > HALF_RANGE)
        return reject(R::UTC_EVIDENCE_REORDERED);
    if (current.utc.referenceBootMs < original.referenceBootMs) return reject(R::FC_ROLLOVER_AMBIGUOUS);
    if (current.utc.referenceUtcUs < original.referenceUtcUs) return reject(R::CLOCK_DISCONTINUITY);
    uint32_t unused = 0;
    if (!mapTimestamp(a.utcUs, unused) || !mapTimestamp(current.utc.referenceUtcUs, unused)) return reject(R::UTC_REFERENCE_OUT_OF_RANGE);
    const uint32_t age = static_cast<uint32_t>(now - e.event.firstReceivedMs);
    t.gpiTimeAvailable = true; t.gpiBootMs = e.event.bootMs;
    t.gpiReceptionTimeAvailable = true; t.gpiReceivedMs = e.location.receivedMs;
    t.gpiReceptionAgeAvailable = age <= HALF_RANGE; t.gpiReceptionAgeMs = age;
    t.originalGpiAvailable = true; t.firstGpiReceivedMs = e.event.firstReceivedMs; t.originalGpiAgeMs = age;
    if (age > HALF_RANGE) return reject(R::GPI_RECEPTION_FUTURE);
    if (age >= policy.maxGpiReceptionAgeMs) { frozenExpired = true; return reject(R::GPI_STALE); }
    const uint32_t magnitude = e.event.bootMs >= a.bootMs ? e.event.bootMs - a.bootMs : a.bootMs - e.event.bootMs;
    if (magnitude > HALF_RANGE) return reject(R::FC_ROLLOVER_AMBIGUOUS);
    if (magnitude > policy.maxBootSeparationMs) return reject(R::BOOT_SEPARATION_EXCEEDED);
    result = finishTiming(result, a.utcUs, e.event.bootMs >= a.bootMs, magnitude, systemAge, age);
    if (result.timestampValid && result.timestampUtcUs != e.location.utcUs)
    {
        result.timestampValid = false; result.timestampUtcUs = 0; result.timestampCode = 0; result.laboratoryPolicyUsed = false;
        return reject(R::APPLICABILITY_UTC_MISMATCH);
    }
    if (result.timestampValid) { result.immutableEvidenceValidated = true; result.applicabilityEvent = e.event; }
    return result;
}
