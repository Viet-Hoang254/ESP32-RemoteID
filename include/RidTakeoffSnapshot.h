#pragma once

#include "DroneState.h"
#include <limits>

enum class RidTakeoffSnapshotState : uint8_t { EMPTY, GROUND_CANDIDATE, LOCKED };

struct RidTakeoffFreshnessConfig
{
    // Provisional policy matching the adapter's GPI/GPS_RAW receive timeouts.
    // Age must be strictly less than the limit; 0 or > INT32_MAX fails closed.
    uint32_t positionMaxAgeMs = 1000;
    uint32_t altitudeMaxAgeMs = 1000;

    // Provisional lifecycle policies, not ASTM requirements. Independent
    // source limits match the adapter's HEARTBEAT/EXTENDED_SYS_STATE timeouts.
    uint32_t operationalStatusMaxAgeMs = 3000;
    uint32_t armedStateMaxAgeMs = 3000;
    uint32_t completionConfirmationMs = 2000;
};

struct RidTakeoffTimingValidity
{
    // Caller must verify that the corresponding DroneState update time exists
    // and uses the same local monotonic clock/epoch as nowMs. Neither a data
    // validity flag nor a nonzero timestamp establishes this. Tick 0 is valid.
    // Current adapter timestamps are reception times, not verified GNSS ages.
    bool positionUpdatedMsValid = false;
    bool geodeticAltitudeUpdatedMsValid = false;
};

struct RidTakeoffLifecycleInput
{
    RidOperationalStatus operationalStatus = RidOperationalStatus::UNDECLARED;
    bool operationalStatusValid = false;
    bool armed = false;
    bool armedValid = false;

    // Independently verified source times in the same monotonic clock/epoch
    // as nowMs. Do not substitute DroneState's combined statusUpdatedMs.
    uint32_t operationalStatusUpdatedMs = 0;
    bool operationalStatusTimingValid = false;
    uint32_t armedUpdatedMs = 0;
    bool armedTimingValid = false;
    uint32_t nowMs = 0;
};

struct RidTakeoffPosition
{
    bool positionValid = false;
    double latitudeDeg = 0.0;
    double longitudeDeg = 0.0;
    bool altitudeValid = false;
    float altitudeHAEM = std::numeric_limits<float>::quiet_NaN();

    // recordedMs is the first local observation of this position timestamp,
    // not its applicability time. Freshness uses the original source times.
    uint32_t recordedMs = 0;
    bool positionTimingValid = false;
    uint32_t positionUpdatedMs = 0;
    bool altitudeTimingValid = false;
    uint32_t altitudeUpdatedMs = 0;
    uint32_t statusUpdatedMs = 0;
};

// EMPTY -> GROUND_CANDIDATE -> LOCKED -> EMPTY after confirmed completion.
// Reset confirmation keeps the record LOCKED and immutable until completion.
// Actual GNSS applicability age remains unresolved. Not wired to main or BLE.
class RidTakeoffSnapshot
{
public:
    explicit RidTakeoffSnapshot(const RidTakeoffFreshnessConfig& config = RidTakeoffFreshnessConfig());
    // Missing timing evidence defaults to invalid; no timestamp is inferred.
    void update(const DroneStateV1& source, uint32_t nowMs,
                const RidTakeoffTimingValidity& timing = RidTakeoffTimingValidity());
    // Call periodically, including with missing/invalid telemetry. A fresh
    // AIRBORNE observation at/after lock is required for this lifecycle. Missing
    // lifecycle input never authorizes reset. Fix #5 will wire real sources.
    void updateLifecycle(const RidTakeoffLifecycleInput& input);
    RidTakeoffSnapshotState state() const { return snapshotState; }
    bool hasGroundCandidate() const { return snapshotState != RidTakeoffSnapshotState::EMPTY; }
    bool isLocked() const { return snapshotState == RidTakeoffSnapshotState::LOCKED; }
    bool isResetPending() const { return resetPending; }

    // These are separate records: takeoffPosition remains invalid until locked.
    const RidTakeoffPosition& groundCandidate() const { return candidate; }
    const RidTakeoffPosition& takeoffPosition() const { return takeoff; }

private:
    RidTakeoffFreshnessConfig freshness;
    RidTakeoffSnapshotState snapshotState = RidTakeoffSnapshotState::EMPTY;
    RidTakeoffPosition candidate;
    RidTakeoffPosition takeoff;
    uint32_t lockedMs = 0;
    bool airborneConfirmed = false;
    uint32_t lastAirborneMs = 0;
    bool resetPending = false;
    uint32_t resetStartedMs = 0;
    uint32_t lastGroundEvidenceMs = 0;
    uint32_t lastDisarmedEvidenceMs = 0;
    bool resetTimeValid = false;
    uint32_t resetMs = 0;
    void expireCandidate(uint32_t nowMs);
    void cancelResetConfirmation();
};
