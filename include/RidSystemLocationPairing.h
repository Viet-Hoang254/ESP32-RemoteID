#pragma once

#include "RidBleLocationObserver.h"
#include "RidSystemPreparation.h"
#include "RidBlePublicationTiming.h"

enum class RidSystemPairingReason : uint8_t
{
    NONE, NO_CANDIDATE, OBSERVATION_UNAVAILABLE, SOURCE_CHANGED, CLOCK_SESSION_CHANGED,
    LIFECYCLE_CHANGED, NO_LOCKED_TAKEOFF, LOCATION_POSITION_INVALID,
    LOCATION_TIMESTAMP_UNAVAILABLE, LOCATION_CLOCK_AMBIGUOUS, LOCATION_STALE,
    LOCATION_GUARD_UNAVAILABLE, LOCATION_EVENT_MISMATCH, LOCATION_PAYLOAD_MISMATCH,
    UTC_APPLICABILITY_MISMATCH, UTC_PROVENANCE_UNAVAILABLE, UTC_EVIDENCE_INVALID,
    UTC_STALE, SYSTEM_NOT_PREPARED, TIMESTAMP_CHECKPOINT_INVALID, POLICY_MISMATCH,
    SOURCE_QUALITY_UNVERIFIED, EVENT_EXPIRED, SAMPLE_EXPIRED, GPI_REORDERED,
    GPI_CONFLICT, MONOTONIC_AMBIGUOUS, ID_EXHAUSTED, SELECTION_MISMATCH,
    SELECTION_LOCKED, AWAITING_LOCATION_START, ACK_INVALID, ABORTED
};

struct RidSystemPairingUtcAnchor
{
    bool available = false, valid = false;
    uint64_t utcUs = 0;
    uint32_t bootMs = 0, receivedMs = 0;
};

enum class RidSystemPairingUtcFailureStage : uint8_t { CAPTURE };

// Last failed comparison, not a current candidate or transmission permission.
// No packet bytes are retained. A missing value is distinguished from zero by
// availability; the rejected capture has not yet been assigned a new handle.
struct RidSystemPairingUtcFailure
{
    bool available = false;
    uint64_t count = 0;
    bool countSaturated = false;
    uint32_t capturedMs = 0;
    uint64_t selection = 0;
    RidSystemPairingUtcFailureStage stage = RidSystemPairingUtcFailureStage::CAPTURE;
    RidSystemPairingReason reason = RidSystemPairingReason::NONE;
    RidLocationEventIdentity locationEvent;
    uint32_t locationLatestReceivedMs = 0;
    bool locationUtcValid = false, systemUtcValid = false;
    uint64_t locationUtcUs = 0, systemUtcUs = 0;
    RidSystemPairingUtcAnchor locationAnchor, systemAnchor;
    bool systemGpiBootAvailable = false, systemGpiReceptionAvailable = false, systemFirstReceptionAvailable = false;
    uint32_t systemGpiBootMs = 0, systemGpiReceivedMs = 0, systemFirstReceivedMs = 0;
    bool utcDeltaAvailable = false, offsetDeltaAvailable = false;
    int64_t utcDeltaUs = 0, offsetDeltaUs = 0; // Both are System minus Location.
    bool anchorsIdenticalAvailable = false, anchorsIdentical = false;
    bool gpiTimingMatchAvailable = false, gpiTimingMatches = false;

    // Diagnostic arithmetic only. False means not representable as int64.
    static bool signedDifference(uint64_t systemUs, uint64_t locationUs, int64_t& out);
    static bool anchorOffsetDifference(const RidSystemPairingUtcAnchor& system,
                                       const RidSystemPairingUtcAnchor& location, int64_t& out);
};

enum class RidSystemAckFailureBranch : uint8_t { STARTING_STATE, STARTED_STATE_OR_TIME };
enum RidSystemAckFailureCheck : uint8_t
{
    ACK_NOT_STARTING=1, ACK_ALREADY_STARTING=2, ACK_ALREADY_COMMITTED=4,
    ACK_TIME_UNAVAILABLE=8, ACK_BEFORE_REQUEST=16, ACK_COMPLETION_FUTURE=32
};
// Historical evidence captured BEFORE invalidate() clears the candidate.
// No packet bytes, Serial, callbacks or acceptance decisions are added here.
struct RidSystemPairingAckFailure
{
    bool available=false, countSaturated=false;
    uint64_t count=0, handle=0, selection=0;
    RidLocationEventIdentity event;
    RidSystemAckFailureBranch branch=RidSystemAckFailureBranch::STARTED_STATE_OR_TIME;
    bool starting=false, committed=false, callbackAvailable=false, callbackTimeValid=false;
    bool requestAvailable=false, requestDeltaAvailable=false, evaluationDeltaAvailable=false;
    uint32_t requestedMs=0, completedMs=0, evaluatedMs=0;
    uint32_t snapshotMs=0; // Original caller tick; evaluatedMs is actual processing time.
    bool processingClockUsed=false;
    uint32_t completionMinusRequestMs=0, evaluationMinusCompletionMs=0;
    uint8_t failedChecks=0;
};

// Owned by the pairing manager. Exposed only through a const pointer while
// active; replacement creates a new handle. Bytes and applicability never age
// by being rewritten, and a newer live GPI is not substituted into this record.
struct RidSystemLocationCandidate
{
    uint64_t handle = 0, selection = 0;
    RidLocationEventIdentity event;
    uint32_t capturedMs = 0, latestGpiReceivedMs = 0;
    uint64_t sourceGeneration = 0; // Capture-time adapter boot/source epoch; metadata only.
    uint64_t applicabilityUtcUs = 0;
    bool applicabilityValid = false;
    uint64_t locationAnchorUtcUs = 0;
    uint32_t locationAnchorBootMs = 0, locationAnchorReceivedMs = 0;
    RidLocationAgeInfo locationGuard;
    RidTakeoffPosition takeoff;
    RidSystemTimestampGateResult checkpoint;
    uint8_t locationPacket[25] = {}, systemPacket[25] = {};
};

struct RidSystemPairingEvaluation
{
    uint64_t handle = 0;
    bool candidateValid = false, locationCommitted = false, eligible = false;
    // Fix #9B-1 NEVER grants permission to advertise System, including in LAB.
    bool systemTransmissionAuthorized = false;
    RidSystemPairingReason reason = RidSystemPairingReason::NO_CANDIDATE;
    size_t packetLength = 0;
    uint8_t packet[25] = {};
};

class RidSystemLocationPairing : public RidBleLocationObserver
{
public:
    explicit RidSystemLocationPairing(
        const RidSystemTimestampGatePolicy& policy = RidSystemTimestampGatePolicy(),
        const RidBlePublicationClock* processingClock = nullptr);
    // Observe after existing adapter/tracker updates, for every selected message
    // and every freshness pass. This does not call the tracker or UTC observer.
    void observeContext(uint8_t systemId, uint8_t componentId,
                        const RidTakeoffSnapshot& tracker, const RidUtcEvidenceInfo& utc,
                        uint32_t nowMs);
    // Called ONLY for a parsed GPI, immediately after its adapter handling.
    // Captures the independent Location UTC result, not the System gate result.
    void observeGpi(const RidLocationApplicabilityInput& input, const DroneStateV1& accepted,
                    const RidUtcEvidenceInfo& atReception);
    RidGpiApplicabilityEvidence applicabilityEvidence() const;
    RidGpiApplicabilityContext applicabilityContext() const;
    void update(const RidSystemPreparation& preparation, const DroneStateV1& state,
                const RidLocationAgeInfo& guard, uint32_t nowMs);
    const RidLocationEventIdentity& observedEvent() const { return observation.id; }
    const RidSystemLocationCandidate* candidate() const { return active ? &captured : nullptr; }
    const RidSystemPairingEvaluation& diagnostics() const { return lastEvaluation; }
    const RidSystemPairingUtcFailure& lastUtcFailure() const { return utcFailure; }
    const RidSystemPairingAckFailure& lastAckFailure() const { return ackFailure; }
    uint64_t replacements() const { return replacementCount; }
    RidSystemPairingEvaluation evaluate(uint64_t handle, uint32_t nowMs);
    void capture(uint64_t selection, const RidLocationEventIdentity& expected, uint32_t nowMs,
                 const DroneStateV1& outgoing, const RidLocationAgeInfo& guard,
                 const uint8_t* packet, size_t length);
    void locationPrepared(uint64_t selection, uint32_t nowMs, const DroneStateV1& outgoing,
                          const RidLocationAgeInfo& guard, const uint8_t* packet, size_t length) override;
    void locationStarting(uint64_t selection, uint32_t nowMs) override;
    void locationStarted(uint64_t selection, uint32_t completedMs,
                         bool completionTimeValid, uint32_t nowMs) override;
    void locationAborted(uint64_t selection, uint32_t nowMs) override;
    static const char* reasonName(RidSystemPairingReason reason);
    static const char* ackBranchName(RidSystemAckFailureBranch branch);

private:
    struct Observation
    {
        RidLocationEventIdentity id;
        bool usable = false, expired = false, provenanceValid = false;
        uint32_t latestRxMs = 0;
        double latitude = 0, longitude = 0;
        RidLocationApplicabilityInput original;
        RidUtcEvidenceInfo utcAtCapture;
    } observation;
    const RidSystemTimestampGatePolicy policy;
    // Borrowed for the lifetime of this manager. Firmware binds the transport
    // clock; standalone callers without one must supply coherent current ticks.
    const RidBlePublicationClock* const processingClock;
    bool processingSeen = false;
    uint32_t lastProcessingMs = 0;
    RidSystemPreparationResult livePreparation;
    RidUtcEvidenceInfo liveUtc;
    RidTakeoffPosition liveTakeoff;
    RidLocationAgeInfo liveGuard;
    bool contextSeen = false, stateSeen = false, locked = false, utcUsable = false;
    bool livePositionValid = false, liveTimestampValid = false, policyMatches = false;
    uint8_t sourceSystem = 0, sourceComponent = 0;
    uint64_t clockGeneration = 1, lifecycleGeneration = 1;
    uint64_t captureSequence = 0, highestSelection = 0, closedSelection = 0, replacementCount = 0;
    bool clockSeen = false, idsExhausted = false, referenceSeen = false, gpiSeen = false;
    uint32_t lastNowMs = 0, lastReferenceBootMs = 0;
    bool active = false, starting = false, committed = false;
    uint32_t startRequestedMs = 0;
    RidSystemLocationCandidate captured;
    RidSystemPairingEvaluation lastEvaluation;
    RidSystemPairingUtcFailure utcFailure; // Deliberately unaffected by invalidate().
    RidSystemPairingAckFailure ackFailure; // Last actual ACK_INVALID; survives retirement/recovery.
    RidSystemPairingReason lastReason = RidSystemPairingReason::NO_CANDIDATE;
    bool advance(uint32_t nowMs);
    bool processingTime(uint32_t snapshotMs, uint32_t& processedMs);
    bool increment(uint64_t& value);
    void invalidate(RidSystemPairingReason reason);
    RidSystemPairingReason check(uint32_t nowMs) const;
    void recordUtcFailure(uint64_t selection, uint32_t nowMs, const RidSystemPreparationResult& preparation);
    void recordAckFailure(RidSystemAckFailureBranch branch, uint64_t selection,
                          uint32_t completedMs, bool timeValid, uint32_t nowMs, uint32_t snapshotMs);
};
