#include "RidTakeoffSnapshot.h"
#include <math.h>

namespace
{
bool fresh(uint32_t nowMs, uint32_t sampleMs, bool timingValid, uint32_t maxAgeMs)
{
    // A bounded unsigned difference handles rollover. Future/ambiguous samples
    // yield a large difference and fail; limits spanning half the clock do not
    // provide a trustworthy ordering and are rejected too.
    return timingValid && maxAgeMs > 0 && maxAgeMs <= INT32_MAX &&
        static_cast<uint32_t>(nowMs - sampleMs) < maxAgeMs;
}

bool newer(uint32_t sampleMs, uint32_t previousMs)
{
    const uint32_t difference = static_cast<uint32_t>(sampleMs - previousMs);
    return difference > 0 && difference <= INT32_MAX;
}

bool elapsedAtLeast(uint32_t sampleMs, uint32_t startMs, uint32_t durationMs)
{
    const uint32_t difference = static_cast<uint32_t>(sampleMs - startMs);
    return difference <= INT32_MAX && difference >= durationMs;
}

void clearAltitude(RidTakeoffPosition& position)
{
    position.altitudeValid = false;
    position.altitudeHAEM = std::numeric_limits<float>::quiet_NaN();
    position.altitudeTimingValid = false;
    position.altitudeUpdatedMs = 0;
}
} // namespace

RidTakeoffSnapshot::RidTakeoffSnapshot(const RidTakeoffFreshnessConfig& config)
    : freshness(config)
{
}

void RidTakeoffSnapshot::expireCandidate(uint32_t nowMs)
{
    if (snapshotState != RidTakeoffSnapshotState::GROUND_CANDIDATE) return;
    if (!fresh(nowMs, candidate.positionUpdatedMs, candidate.positionTimingValid, freshness.positionMaxAgeMs))
    {
        candidate = RidTakeoffPosition();
        snapshotState = RidTakeoffSnapshotState::EMPTY;
    }
    else if (candidate.altitudeValid &&
             !fresh(nowMs, candidate.altitudeUpdatedMs, candidate.altitudeTimingValid, freshness.altitudeMaxAgeMs))
        clearAltitude(candidate);
}

void RidTakeoffSnapshot::update(const DroneStateV1& source, uint32_t nowMs,
                               const RidTakeoffTimingValidity& timing)
{
    // Position telemetry cannot reset or modify a historical locked record.
    // Only independently verified lifecycle evidence can confirm completion.
    if (isLocked())
    {
        // Even the position-input path must not hide a contradictory or
        // unknown operational status while completion is being confirmed.
        if (!source.operationalStatusValid || source.operationalStatus != RidOperationalStatus::GROUND)
            cancelResetConfirmation();
        return;
    }
    expireCandidate(nowMs);
    if (!source.operationalStatusValid) return;

    switch (source.operationalStatus)
    {
        case RidOperationalStatus::GROUND:
        {
            if (!source.positionValid ||
                !isfinite(source.latitudeDeg) || !isfinite(source.longitudeDeg) ||
                source.latitudeDeg < -90.0 || source.latitudeDeg > 90.0 ||
                source.longitudeDeg < -180.0 || source.longitudeDeg > 180.0 ||
                !fresh(nowMs, source.positionUpdatedMs, timing.positionUpdatedMsValid, freshness.positionMaxAgeMs) ||
                (resetTimeValid && !newer(source.positionUpdatedMs, resetMs)))
                return;

            const bool samePosition = hasGroundCandidate() && source.positionUpdatedMs == candidate.positionUpdatedMs;
            if (hasGroundCandidate() && !samePosition && !newer(source.positionUpdatedMs, candidate.positionUpdatedMs))
                return; // A delayed older sample must not replace a newer one.

            RidTakeoffPosition next = samePosition ? candidate : RidTakeoffPosition();
            if (!samePosition)
            {
                next.positionValid = true;
                next.latitudeDeg = source.latitudeDeg;
                next.longitudeDeg = source.longitudeDeg;
                next.recordedMs = nowMs;
                next.positionTimingValid = true;
                next.positionUpdatedMs = source.positionUpdatedMs;
                next.statusUpdatedMs = source.statusUpdatedMs;
            }
            // Altitude has its own sample/time. Never carry stale validity into
            // a replacement position or borrow HAE from an airborne update.
            clearAltitude(next);
            if (source.geodeticAltitudeValid && isfinite(source.geodeticAltitudeM) &&
                fresh(nowMs, source.geodeticAltitudeUpdatedMs, timing.geodeticAltitudeUpdatedMsValid, freshness.altitudeMaxAgeMs) &&
                (!resetTimeValid || newer(source.geodeticAltitudeUpdatedMs, resetMs)))
            {
                if (samePosition && candidate.altitudeValid &&
                    !newer(source.geodeticAltitudeUpdatedMs, candidate.altitudeUpdatedMs))
                {
                    next.altitudeHAEM = candidate.altitudeHAEM;
                    next.altitudeUpdatedMs = candidate.altitudeUpdatedMs;
                }
                else
                {
                    next.altitudeHAEM = source.geodeticAltitudeM;
                    next.altitudeUpdatedMs = source.geodeticAltitudeUpdatedMs;
                }
                next.altitudeValid = true;
                next.altitudeTimingValid = true;
            }
            candidate = next;
            snapshotState = RidTakeoffSnapshotState::GROUND_CANDIDATE;
            return;
        }
        case RidOperationalStatus::AIRBORNE:
            // Lock only the earlier ground record, even if current airborne
            // position/altitude is valid. Never use airborne data as a fallback.
            if (snapshotState == RidTakeoffSnapshotState::GROUND_CANDIDATE && candidate.positionValid)
            {
                takeoff = candidate;
                snapshotState = RidTakeoffSnapshotState::LOCKED;
                lockedMs = nowMs;
                airborneConfirmed = false;
                cancelResetConfirmation();
            }
            return;
        default:
            // UNDECLARED, EMERGENCY and unsupported enum values authorize no
            // candidate update and no inferred ground/air transition.
            return;
    }
}

void RidTakeoffSnapshot::cancelResetConfirmation()
{
    resetPending = false;
    resetStartedMs = 0;
    lastGroundEvidenceMs = 0;
    lastDisarmedEvidenceMs = 0;
}

void RidTakeoffSnapshot::updateLifecycle(const RidTakeoffLifecycleInput& input)
{
    if (!isLocked())
    {
        cancelResetConfirmation();
        return;
    }

    const bool statusFresh = input.operationalStatusValid &&
        fresh(input.nowMs, input.operationalStatusUpdatedMs,
              input.operationalStatusTimingValid, freshness.operationalStatusMaxAgeMs);
    const bool armedFresh = input.armedValid &&
        fresh(input.nowMs, input.armedUpdatedMs,
              input.armedTimingValid, freshness.armedStateMaxAgeMs);

    // Do not carry pre-lock AIRBORNE evidence into another flight lifecycle.
    // Arming need not be known to observe flight, but is mandatory to end it.
    if (statusFresh && input.operationalStatus == RidOperationalStatus::AIRBORNE &&
        (input.operationalStatusUpdatedMs == lockedMs || newer(input.operationalStatusUpdatedMs, lockedMs)))
    {
        if (!airborneConfirmed || newer(input.operationalStatusUpdatedMs, lastAirborneMs))
            lastAirborneMs = input.operationalStatusUpdatedMs;
        airborneConfirmed = true;
    }

    if (!airborneConfirmed || !statusFresh || !armedFresh ||
        input.operationalStatus != RidOperationalStatus::GROUND || input.armed ||
        !newer(input.operationalStatusUpdatedMs, lastAirborneMs) ||
        !newer(input.armedUpdatedMs, lastAirborneMs) ||
        freshness.completionConfirmationMs == 0 || freshness.completionConfirmationMs > INT32_MAX)
    {
        cancelResetConfirmation();
        return;
    }

    // A gap that lets either previously observed source expire breaks the
    // confirmation, even if new fresh messages arrive when calls resume.
    if (resetPending &&
        (!fresh(input.nowMs, lastGroundEvidenceMs, true, freshness.operationalStatusMaxAgeMs) ||
         !fresh(input.nowMs, lastDisarmedEvidenceMs, true, freshness.armedStateMaxAgeMs)))
        cancelResetConfirmation();

    if (!resetPending)
    {
        resetPending = true;
        resetStartedMs = input.nowMs;
        lastGroundEvidenceMs = input.operationalStatusUpdatedMs;
        lastDisarmedEvidenceMs = input.armedUpdatedMs;
        return;
    }

    // Out-of-order evidence interrupts confirmation; equal timestamps can
    // maintain a fresh observation but cannot advance the confirmation clock.
    if ((input.operationalStatusUpdatedMs != lastGroundEvidenceMs &&
         !newer(input.operationalStatusUpdatedMs, lastGroundEvidenceMs)) ||
        (input.armedUpdatedMs != lastDisarmedEvidenceMs &&
         !newer(input.armedUpdatedMs, lastDisarmedEvidenceMs)))
    {
        cancelResetConfirmation();
        return;
    }
    lastGroundEvidenceMs = input.operationalStatusUpdatedMs;
    lastDisarmedEvidenceMs = input.armedUpdatedMs;

    // Require new observations from BOTH sources through the end of the
    // period. Rechecking one cached GROUNDED/DISARMED pair cannot complete it.
    if (!elapsedAtLeast(input.nowMs, resetStartedMs, freshness.completionConfirmationMs) ||
        !elapsedAtLeast(lastGroundEvidenceMs, resetStartedMs, freshness.completionConfirmationMs) ||
        !elapsedAtLeast(lastDisarmedEvidenceMs, resetStartedMs, freshness.completionConfirmationMs))
        return;

    candidate = RidTakeoffPosition();
    takeoff = RidTakeoffPosition();
    snapshotState = RidTakeoffSnapshotState::EMPTY;
    airborneConfirmed = false;
    lockedMs = lastAirborneMs = 0;
    cancelResetConfirmation();
    // New position AND HAE must originate after completion, even if old
    // telemetry still happens to satisfy the ordinary receive-age limits.
    resetTimeValid = true;
    resetMs = input.nowMs;
}
