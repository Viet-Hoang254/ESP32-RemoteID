#pragma once

#include <stdint.h>

enum class RidUtcEvidenceState : uint8_t
{
    UNAVAILABLE,
    OBSERVED,
    CONSISTENT,
    AMBIGUOUS,
    STALE
};

enum class RidUtcEvidenceIssue : uint8_t
{
    NONE,
    UTC_UNAVAILABLE,
    UTC_OUT_OF_RANGE,
    MISSING_RECEPTION_TIME,
    RECEPTION_TIME_ORDER,
    UTC_BACKWARD,
    UTC_BOOT_DELTA_MISMATCH,
    BOOT_RECEPTION_DELTA_MISMATCH,
    BOOT_BACKWARD_OR_REBOOT,
    ROLLOVER_OR_REBOOT,
    STALE,
    INVALID_POLICY
};

// These MAVLink fields do not establish GNSS synchronization or UTC accuracy.
// No externally verified source-quality input is currently implemented.
enum class RidUtcSourceQuality : uint8_t { UNVERIFIED };

struct RidUtcEvidencePolicy
{
    // Independent experimental firmware policies, not ASTM requirements.
    // Compare sender UTC/boot deltas first, not packet arrival intervals. The
    // wider reception tolerance is only a secondary gross-clock-jump check;
    // neither tolerance establishes absolute accuracy or bounds network delay.
    uint32_t maxReceptionAgeMs = 5000; // Expire at >= this age.
    uint64_t utcBootToleranceUs = 100000; // Inclusive delta-error allowance.
    uint32_t bootReceptionToleranceMs = 2000; // Allow bounded delivery jitter.
    uint8_t requiredObservations = 3; // At least two; duplicates do not count.
};

struct RidUtcEvidenceInfo
{
    RidUtcEvidenceState state = RidUtcEvidenceState::UNAVAILABLE;
    RidUtcEvidenceIssue issue = RidUtcEvidenceIssue::NONE;
    RidUtcSourceQuality sourceQuality = RidUtcSourceQuality::UNVERIFIED;
    bool policyValid = true;
    bool systemTimeObserved = false;
    bool utcReferenceValid = false;
    bool receptionTimeValid = false;

    // Original SYSTEM_TIME pair, never a fabricated local UTC value. Exact
    // duplicates retain the first reception time and cannot renew this anchor.
    uint64_t referenceUtcUs = 0;
    uint32_t referenceBootMs = 0;
    uint32_t referenceReceivedMs = 0;
    bool receptionAgeAvailable = false;
    uint32_t receptionAgeMs = 0;
    uint8_t consistentObservations = 0;
    bool mutuallyConsistent = false;

    // Pending ambiguity flags clear only after a new consistent sequence.
    bool clockDiscontinuityDetected = false;
    bool rolloverConsistentWithObservations = false;
    bool rebootSuspected = false; // An indication, never proof of reboot.
    bool usableForClockConsistency = false; // Does NOT mean accurate UTC.

    // Raw latest GPI timing only: not a UTC estimate or a measurement-age
    // guarantee. Fix #6C must independently validate its relationship to the
    // SYSTEM_TIME anchor. GPI never renews that anchor or its sequence count.
    bool positionTimeObserved = false;
    uint32_t positionBootMs = 0;
    uint32_t positionReceivedMs = 0;
    bool positionReceptionTimeValid = false;
};

// Observes one selected FC; caller must filter source identity as main.cpp does.
// uint32 reception ticks use half-range ordering. update() must run at least
// once per 2^31-1 ms; the adapter calls it every freshness update. A silent
// interval of a complete counter cycle cannot be resolved from uint32 alone.
// No DroneState, Location synchronization, BLE, System mapping, or ARM changes.
// Rejected clock pairs can seed recovery, but three new coherent observations
// (including that seed under the default policy) are required before reuse.
class RidUtcEvidence
{
public:
    explicit RidUtcEvidence(const RidUtcEvidencePolicy& policy = RidUtcEvidencePolicy());
    void observeSystemTime(uint64_t utcUs, uint32_t bootMs, uint32_t receivedMs,
                           bool receptionTimeValid);
    void observePosition(uint32_t bootMs, uint32_t receivedMs, bool receptionTimeValid);
    void update(uint32_t nowMs);
    RidUtcEvidenceInfo snapshot(uint32_t nowMs) const;

private:
    RidUtcEvidencePolicy policy;
    RidUtcEvidenceInfo info;
    bool clockSeen = false;
    uint32_t lastNowMs = 0;
    bool candidateAvailable = false;
    bool referenceAgeAmbiguous = false;

    bool advanceReceptionClock(uint32_t nowMs);
    void invalidate(RidUtcEvidenceState state, RidUtcEvidenceIssue issue, bool discontinuity);
    void seed(uint64_t utcUs, uint32_t bootMs, uint32_t receivedMs);
};
