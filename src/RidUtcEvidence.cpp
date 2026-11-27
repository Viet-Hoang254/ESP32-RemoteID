#include "RidUtcEvidence.h"

#include <limits.h>

namespace
{
constexpr uint32_t HALF_RANGE = UINT32_C(0x7fffffff);

// Project sanity window for future System use, matching Fix #6A's documented
// conservative whole-second range. Passing this test is not evidence of UTC
// accuracy. No signed UTC conversion or large timestamp multiplication occurs.
constexpr uint64_t MIN_UTC_US = UINT64_C(1546300800000000);
constexpr uint64_t MAX_UTC_US = UINT64_C(3693784447999999);

uint64_t difference(uint64_t a, uint64_t b)
{
    return a >= b ? a - b : b - a;
}
} // namespace

RidUtcEvidence::RidUtcEvidence(const RidUtcEvidencePolicy& configured) : policy(configured)
{
    info.policyValid = policy.maxReceptionAgeMs > 0 &&
        policy.maxReceptionAgeMs <= HALF_RANGE &&
        policy.bootReceptionToleranceMs <= HALF_RANGE &&
        policy.utcBootToleranceUs <= uint64_t(policy.maxReceptionAgeMs) * 1000 &&
        policy.requiredObservations >= 2;
    if (!info.policyValid)
        invalidate(RidUtcEvidenceState::AMBIGUOUS, RidUtcEvidenceIssue::INVALID_POLICY, false);
}

void RidUtcEvidence::invalidate(RidUtcEvidenceState state, RidUtcEvidenceIssue issue,
                                bool discontinuity)
{
    info.state = state;
    info.issue = issue;
    info.consistentObservations = 0;
    info.clockDiscontinuityDetected = info.clockDiscontinuityDetected || discontinuity;
    candidateAvailable = false;
}

bool RidUtcEvidence::advanceReceptionClock(uint32_t nowMs)
{
    if (clockSeen && static_cast<uint32_t>(nowMs - lastNowMs) > HALF_RANGE)
    {
        invalidate(RidUtcEvidenceState::AMBIGUOUS, RidUtcEvidenceIssue::RECEPTION_TIME_ORDER, true);
        info.receptionTimeValid = false;
        return false; // Do not advance the clock using a future/out-of-order tick.
    }
    clockSeen = true;
    lastNowMs = nowMs;
    if (info.receptionTimeValid &&
        static_cast<uint32_t>(nowMs - info.referenceReceivedMs) > HALF_RANGE)
        referenceAgeAmbiguous = true;
    if (candidateAvailable && info.receptionTimeValid &&
        static_cast<uint32_t>(nowMs - info.referenceReceivedMs) >= policy.maxReceptionAgeMs)
    {
        // Latch expiration, so a full millis cycle cannot revive cached evidence.
        invalidate(RidUtcEvidenceState::STALE, RidUtcEvidenceIssue::STALE, false);
    }
    return true;
}

void RidUtcEvidence::update(uint32_t nowMs)
{
    if (info.policyValid)
        advanceReceptionClock(nowMs);
}

void RidUtcEvidence::seed(uint64_t utcUs, uint32_t bootMs, uint32_t receivedMs)
{
    info.referenceUtcUs = utcUs;
    info.referenceBootMs = bootMs;
    info.referenceReceivedMs = receivedMs;
    info.utcReferenceValid = true;
    info.receptionTimeValid = true;
    referenceAgeAmbiguous = false;
    info.consistentObservations = 1;
    candidateAvailable = true;
    if (info.clockDiscontinuityDetected)
        info.state = RidUtcEvidenceState::AMBIGUOUS;
    else
    {
        info.state = RidUtcEvidenceState::OBSERVED;
        info.issue = RidUtcEvidenceIssue::NONE;
    }
}

void RidUtcEvidence::observeSystemTime(uint64_t utcUs, uint32_t bootMs,
                                      uint32_t receivedMs, bool receptionTimeValid)
{
    info.systemTimeObserved = true;
    const bool utcInRange = utcUs >= MIN_UTC_US && utcUs <= MAX_UTC_US;
    if (!info.policyValid || !receptionTimeValid || !utcInRange)
    {
        if (receptionTimeValid && info.policyValid)
            advanceReceptionClock(receivedMs);
        info.referenceUtcUs = utcUs;
        info.referenceBootMs = bootMs;
        info.referenceReceivedMs = receivedMs;
        referenceAgeAmbiguous = false;
        info.utcReferenceValid = utcInRange;
        info.receptionTimeValid = receptionTimeValid && info.policyValid &&
            clockSeen && receivedMs == lastNowMs;
        if (!info.policyValid)
            invalidate(RidUtcEvidenceState::AMBIGUOUS, RidUtcEvidenceIssue::INVALID_POLICY, false);
        else if (!receptionTimeValid)
            invalidate(RidUtcEvidenceState::AMBIGUOUS, RidUtcEvidenceIssue::MISSING_RECEPTION_TIME, true);
        else
            invalidate(utcUs == 0 ? RidUtcEvidenceState::UNAVAILABLE : RidUtcEvidenceState::AMBIGUOUS,
                       utcUs == 0 ? RidUtcEvidenceIssue::UTC_UNAVAILABLE : RidUtcEvidenceIssue::UTC_OUT_OF_RANGE,
                       false);
        return;
    }

    if (!advanceReceptionClock(receivedMs))
        return;
    if (info.utcReferenceValid && info.receptionTimeValid &&
        utcUs == info.referenceUtcUs && bootMs == info.referenceBootMs)
        return; // Replays cannot renew even an already expired anchor.
    if (!candidateAvailable)
    {
        seed(utcUs, bootMs, receivedMs);
        return;
    }

    // Packet latency/jitter does not enter this primary continuity comparison:
    // compare the original UTC/boot pair against the previous original pair.
    const uint32_t bootDeltaMs = static_cast<uint32_t>(bootMs - info.referenceBootMs);
    const uint32_t rxDeltaMs = static_cast<uint32_t>(receivedMs - info.referenceReceivedMs);
    RidUtcEvidenceIssue issue = RidUtcEvidenceIssue::NONE;
    if (utcUs < info.referenceUtcUs)
        issue = RidUtcEvidenceIssue::UTC_BACKWARD;
    else
    {
        const uint64_t utcDeltaUs = utcUs - info.referenceUtcUs;
        const bool utcBootAgree = difference(utcDeltaUs, uint64_t(bootDeltaMs) * 1000) <=
            policy.utcBootToleranceUs;
        const bool bootRxAgree = difference(bootDeltaMs, rxDeltaMs) <= policy.bootReceptionToleranceMs;
        if (bootMs < info.referenceBootMs)
        {
            // Even agreement of all three clocks cannot prove rollover rather
            // than a reboot near the wrap boundary. Quarantine either case;
            // reseed from the original new pair, never from an old boot offset.
            info.rolloverConsistentWithObservations = bootDeltaMs <= HALF_RANGE &&
                utcDeltaUs > 0 && utcBootAgree && bootRxAgree;
            info.rebootSuspected = !info.rolloverConsistentWithObservations;
            issue = info.rolloverConsistentWithObservations
                ? RidUtcEvidenceIssue::ROLLOVER_OR_REBOOT : RidUtcEvidenceIssue::BOOT_BACKWARD_OR_REBOOT;
        }
        else if (bootDeltaMs == 0 && utcDeltaUs == 0)
            return; // Exact duplicates cannot count or renew reception freshness.
        else if (bootDeltaMs > HALF_RANGE)
        {
            info.rebootSuspected = true;
            issue = RidUtcEvidenceIssue::BOOT_BACKWARD_OR_REBOOT;
        }
        else if (bootDeltaMs == 0 || utcDeltaUs == 0 || !utcBootAgree)
            issue = RidUtcEvidenceIssue::UTC_BOOT_DELTA_MISMATCH;
        else if (!bootRxAgree)
            issue = RidUtcEvidenceIssue::BOOT_RECEPTION_DELTA_MISMATCH;
    }

    if (issue != RidUtcEvidenceIssue::NONE)
    {
        invalidate(RidUtcEvidenceState::AMBIGUOUS, issue, true);
        seed(utcUs, bootMs, receivedMs);
        return;
    }

    const uint8_t count = info.consistentObservations;
    seed(utcUs, bootMs, receivedMs);
    info.consistentObservations = count < policy.requiredObservations ? count + 1 : count;
    if (info.consistentObservations >= policy.requiredObservations)
    {
        info.state = RidUtcEvidenceState::CONSISTENT;
        info.issue = RidUtcEvidenceIssue::NONE;
        info.clockDiscontinuityDetected = false;
        info.rolloverConsistentWithObservations = false;
        info.rebootSuspected = false;
    }
}

void RidUtcEvidence::observePosition(uint32_t bootMs, uint32_t receivedMs, bool receptionTimeValid)
{
    info.positionTimeObserved = true;
    info.positionBootMs = bootMs;
    info.positionReceivedMs = receivedMs;
    info.positionReceptionTimeValid = receptionTimeValid && info.policyValid &&
        advanceReceptionClock(receivedMs);
}

RidUtcEvidenceInfo RidUtcEvidence::snapshot(uint32_t nowMs) const
{
    RidUtcEvidenceInfo result = info;
    if (clockSeen && static_cast<uint32_t>(nowMs - lastNowMs) > HALF_RANGE)
    {
        result.state = RidUtcEvidenceState::AMBIGUOUS;
        result.issue = RidUtcEvidenceIssue::RECEPTION_TIME_ORDER;
        result.clockDiscontinuityDetected = true;
        return result; // A backwards query cannot make an old anchor fresh.
    }
    if (result.systemTimeObserved && result.receptionTimeValid)
    {
        const uint32_t age = static_cast<uint32_t>(nowMs - result.referenceReceivedMs);
        result.receptionAgeAvailable = !referenceAgeAmbiguous && age <= HALF_RANGE;
        if (result.receptionAgeAvailable)
        {
            result.receptionAgeMs = age;
            if (candidateAvailable && age >= policy.maxReceptionAgeMs)
            {
                result.state = RidUtcEvidenceState::STALE;
                result.issue = RidUtcEvidenceIssue::STALE;
                result.consistentObservations = 0;
            }
        }
        else if (result.state != RidUtcEvidenceState::STALE)
        {
            result.state = RidUtcEvidenceState::AMBIGUOUS;
            result.issue = RidUtcEvidenceIssue::RECEPTION_TIME_ORDER;
        }
    }
    result.mutuallyConsistent = result.consistentObservations >= 2;
    result.usableForClockConsistency = result.policyValid && result.utcReferenceValid &&
        result.receptionTimeValid && result.receptionAgeAvailable &&
        result.receptionAgeMs < policy.maxReceptionAgeMs &&
        result.state == RidUtcEvidenceState::CONSISTENT;
    return result;
}
