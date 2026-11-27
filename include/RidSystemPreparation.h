#pragma once

#include "RidTakeoffSnapshot.h"
#include "RidSystemTimestampGate.h"
#include "RidSystemEncoder.h"

enum class RidSystemPreparationBlock : uint8_t
{
    NO_LOCKED_TAKEOFF,
    TAKEOFF_POSITION_INVALID,
    TIMESTAMP_GATE,
    MAPPER_INVALID,
    ENCODER_REJECTED,
    NONE
};

struct RidSystemPreparationResult
{
    uint32_t evaluatedMs = 0;
    RidTakeoffSnapshotState takeoffState = RidTakeoffSnapshotState::EMPTY;
    bool takeoffPositionValid = false;
    bool takeoffAltitudeValid = false;
    RidSystemTimestampGateResult gate;
    bool gpiObserved = false;
    uint32_t gpiBootMs = 0;
    uint32_t gpiReceivedMs = 0;
    bool gpiReceptionTimeValid = false;
    bool gpiReceptionAgeAvailable = false;
    uint32_t gpiReceptionAgeMs = 0;
    bool mapperAttempted = false;
    bool mappedPositionValid = false;
    bool mappedAltitudeValid = false;
    bool mappedTimestampValid = false;
    bool encoderAttempted = false;
    bool encoderSuccess = false;
    bool prepared = false;
    size_t packetLength = 0;
    uint8_t packet[RidSystemEncoder::MESSAGE_SIZE] = {};
    RidSystemPreparationBlock block = RidSystemPreparationBlock::NO_LOCKED_TAKEOFF;
};

// Diagnostic preparation only. Owns one persistent gate for the selected FC.
// Does not update the tracker or telemetry and has no BLE/Serial dependency.
// A prepared packet describes the GPI event below; outgoing BLE Location event
// association is deliberately NOT established here (Fix #9B must enforce it).
class RidSystemPreparation
{
public:
    explicit RidSystemPreparation(
        const RidSystemTimestampGatePolicy& policy = RidSystemTimestampGatePolicy());

    // Observe every selected GPI immediately after the adapter accepts it, so
    // UART batching cannot hide duplicate/reordered samples from the gate.
    // This records gate history only; it never maps or encodes a System packet.
    void observeLocation(const RidUtcEvidenceInfo& evidence,
                         const DroneStateV1& acceptedLocation, uint32_t nowMs);
    void observeApplicability(const RidGpiApplicabilityEvidence& evidence,
                              const RidGpiApplicabilityContext& current, uint32_t nowMs);
    const RidSystemPreparationResult& prepare(const RidTakeoffSnapshot& tracker,
        const RidGpiApplicabilityEvidence& evidence, const RidGpiApplicabilityContext& current, uint32_t nowMs);

    // Call after existing freshness and tracker updates, also during telemetry
    // loss. Each attempt replaces the result, clearing previous bytes on block.
    const RidSystemPreparationResult& prepare(const RidTakeoffSnapshot& tracker,
                                              const RidUtcEvidenceInfo& evidence,
                                              const DroneStateV1& location, uint32_t nowMs);
    const RidSystemPreparationResult& result() const { return latest; }
    const RidSystemTimestampGatePolicy& timestampPolicy() const { return configuredPolicy; }

private:
    const RidSystemTimestampGatePolicy configuredPolicy;
    RidSystemTimestampGate timestampGate;
    RidSystemPreparationResult latest;
    void resetResult(const RidTakeoffSnapshot& tracker, uint32_t nowMs);
    const RidSystemPreparationResult& finishPreparation(const RidTakeoffSnapshot& tracker);
};
