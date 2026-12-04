#include "RidSystemPreparation.h"
#include "RidSystemMapper.h"

RidSystemPreparation::RidSystemPreparation(const RidSystemTimestampGatePolicy& policy)
    : configuredPolicy(policy), timestampGate(policy)
{
}

void RidSystemPreparation::observeLocation(const RidUtcEvidenceInfo& evidence,
                                           const DroneStateV1& acceptedLocation, uint32_t nowMs)
{
    timestampGate.evaluate(evidence, acceptedLocation, nowMs);
}

const RidSystemPreparationResult& RidSystemPreparation::prepare(const RidTakeoffSnapshot& tracker,
                                                                const RidUtcEvidenceInfo& evidence,
                                                                const DroneStateV1& location,
                                                                uint32_t nowMs)
{
    resetResult(tracker, nowMs);
    latest.gpiObserved = evidence.positionTimeObserved;
    latest.gpiBootMs = evidence.positionBootMs;
    latest.gpiReceivedMs = evidence.positionReceivedMs;
    latest.gpiReceptionTimeValid = evidence.positionReceptionTimeValid;
    const uint32_t age = static_cast<uint32_t>(nowMs - evidence.positionReceivedMs);
    latest.gpiReceptionAgeAvailable = evidence.positionTimeObserved &&
        evidence.positionReceptionTimeValid && age <= UINT32_C(0x7fffffff);
    if (latest.gpiReceptionAgeAvailable) latest.gpiReceptionAgeMs = age;
    latest.gate = timestampGate.evaluate(evidence, location, nowMs);
    return finishPreparation(tracker);
}

void RidSystemPreparation::observeApplicability(const RidGpiApplicabilityEvidence& evidence,
    const RidGpiApplicabilityContext& current, uint32_t nowMs)
{
    timestampGate.evaluateCaptured(evidence, current, nowMs);
}

const RidSystemPreparationResult& RidSystemPreparation::prepare(const RidTakeoffSnapshot& tracker,
    const RidGpiApplicabilityEvidence& evidence, const RidGpiApplicabilityContext& current, uint32_t nowMs)
{
    resetResult(tracker, nowMs);
    latest.gpiObserved = evidence.event.valid && evidence.location.observed;
    latest.gpiBootMs = evidence.location.bootMs;
    latest.gpiReceivedMs = evidence.location.receivedMs;
    latest.gpiReceptionTimeValid = latest.gpiObserved;
    const uint32_t age = static_cast<uint32_t>(nowMs - evidence.event.firstReceivedMs);
    latest.gpiReceptionAgeAvailable = latest.gpiObserved && age <= UINT32_C(0x7fffffff);
    if (latest.gpiReceptionAgeAvailable) latest.gpiReceptionAgeMs = age;
    latest.gate = timestampGate.evaluateCaptured(evidence, current, nowMs);
    return finishPreparation(tracker);
}

void RidSystemPreparation::resetResult(const RidTakeoffSnapshot& tracker, uint32_t nowMs)
{
    // Clear first: a blocked mapper/encoder must not expose a prior flight's
    // packet or a retained buffer from the encoder's unchanged-on-failure API.
    latest = RidSystemPreparationResult();
    latest.evaluatedMs = nowMs;
    latest.takeoffState = tracker.state();
    const auto& takeoff = tracker.takeoffPosition(); // Never groundCandidate().
    latest.takeoffPositionValid = tracker.isLocked() && takeoff.positionValid;
    latest.takeoffAltitudeValid = tracker.isLocked() && takeoff.altitudeValid;
}

const RidSystemPreparationResult& RidSystemPreparation::finishPreparation(const RidTakeoffSnapshot& tracker)
{
    const auto& takeoff = tracker.takeoffPosition();
    if (!tracker.isLocked()) return latest;
    if (!latest.takeoffPositionValid)
    {
        latest.block = RidSystemPreparationBlock::TAKEOFF_POSITION_INVALID;
        return latest;
    }
    if (!latest.gate.timestampValid)
    {
        latest.block = RidSystemPreparationBlock::TIMESTAMP_GATE;
        return latest;
    }

    RidSystemSource source; // Established defaults: undeclared, count 1, radius 0, unknown bounds.
    source.operatorLocationType = RidOperatorLocationType::TAKEOFF;
    source.operatorPositionValid = takeoff.positionValid;
    source.operatorLatitudeDeg = takeoff.latitudeDeg;
    source.operatorLongitudeDeg = takeoff.longitudeDeg;
    source.operatorAltitudeValid = takeoff.altitudeValid;
    if (takeoff.altitudeValid) source.operatorAltitudeM = takeoff.altitudeHAEM;
    source.timestampValid = latest.gate.timestampValid;
    source.timestampUtcUs = latest.gate.timestampUtcUs; // Current GPI applicability, not snapshot capture time.
    const auto mapped = RidSystemMapper().map(source);
    latest.mapperAttempted = true;
    latest.mappedPositionValid = mapped.operatorPositionValid;
    latest.mappedAltitudeValid = mapped.operatorAltitudeValid;
    latest.mappedTimestampValid = mapped.timestampValid;
    if (!mapped.operatorPositionValid || !mapped.timestampValid)
    {
        latest.block = RidSystemPreparationBlock::MAPPER_INVALID;
        return latest;
    }
    latest.encoderAttempted = true;
    latest.encoderSuccess = RidSystemEncoder().encode(mapped, latest.packet, sizeof(latest.packet));
    if (!latest.encoderSuccess)
    {
        latest.block = RidSystemPreparationBlock::ENCODER_REJECTED;
        return latest;
    }
    latest.prepared = true;
    latest.packetLength = sizeof(latest.packet);
    latest.block = RidSystemPreparationBlock::NONE;
    return latest;
}
