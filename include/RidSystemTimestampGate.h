#pragma once

#include "DroneState.h"
#include "RidUtcEvidence.h"
#include "RidGpiApplicability.h"

enum class RidSystemUtcQualityPolicy : uint8_t
{
    STRICT,
    EXPLICIT_LAB
};

enum class RidSystemTimestampRejection : uint8_t
{
    NONE,
    INVALID_POLICY,
    MONOTONIC_TIME_AMBIGUOUS,
    NO_SYSTEM_TIME,
    UTC_UNAVAILABLE,
    UTC_NOT_CONSISTENT,
    UTC_AMBIGUOUS,
    UTC_STALE,
    SYSTEM_RECEPTION_INVALID,
    SYSTEM_RECEPTION_FUTURE,
    CLOCK_DISCONTINUITY,
    FC_REBOOT_AMBIGUOUS,
    FC_ROLLOVER_AMBIGUOUS,
    INVALID_EVIDENCE,
    UTC_REFERENCE_OUT_OF_RANGE,
    UTC_EVIDENCE_REORDERED,
    NO_GPI,
    GPI_NOT_ACCEPTED,
    GPI_EVENT_MISMATCH,
    GPI_RECEPTION_INVALID,
    GPI_RECEPTION_FUTURE,
    GPI_STALE,
    CACHED_GPI_STALE,
    GPI_REORDERED,
    GPI_BEFORE_CLOCK_RECOVERY,
    BOOT_SEPARATION_EXCEEDED,
    SAMPLE_FUTURE,
    BOOT_RECEPTION_MISMATCH,
    SAMPLE_STALE,
    UTC_ARITHMETIC_OVERFLOW,
    TIMESTAMP_OUT_OF_RANGE,
    SOURCE_QUALITY_UNVERIFIED,
    APPLICABILITY_EVENT_MISMATCH,
    APPLICABILITY_EVIDENCE_CHANGED,
    APPLICABILITY_UTC_MISMATCH
};

struct RidSystemTimestampGatePolicy
{
    RidSystemUtcQualityPolicy quality = RidSystemUtcQualityPolicy::STRICT;
    // Independent conservative firmware policies, not new Location/BUR0030
    // policies or proof of measurement age. Freshness expires at >= the limit.
    uint32_t maxSystemReceptionAgeMs = 5000;
    uint32_t maxGpiReceptionAgeMs = 1000;
    uint32_t maxSampleAgeEstimateMs = 1000;
    uint32_t maxBootSeparationMs = 6000;
    // STRICT keeps 0..max inclusive. Only explicitly selected EXPLICIT_LAB
    // uses labMin..max; -100..100 ms is provisional firmware policy, not ASTM.
    // This is differential reception delay, not absolute measurement age.
    uint32_t maxDifferentialDelayMs = 100;
    int32_t labMinDifferentialDelayMs = -100; // LAB only; <= 0, within half-range.
};

// Observational snapshot from one evaluate() call. Availability flags distinguish
// legitimate zero ticks/deltas from missing inputs or calculations not reached.
// The enclosing result supplies the rejection reason from that same evaluation.
struct RidSystemTimestampGateTiming
{
    uint32_t nowMs = 0;
    bool systemTimeAvailable = false;
    uint32_t systemBootMs = 0;
    uint64_t systemUtcUs = 0; // Original anchor actually used, never a later substitute.
    bool systemReceptionTimeAvailable = false;
    uint32_t systemReceivedMs = 0;
    bool systemReceptionAgeAvailable = false;
    uint32_t systemReceptionAgeMs = 0;
    bool gpiTimeAvailable = false;
    uint32_t gpiBootMs = 0;
    bool gpiReceptionTimeAvailable = false;
    uint32_t gpiReceivedMs = 0;
    bool gpiReceptionAgeAvailable = false;
    uint32_t gpiReceptionAgeMs = 0;
    bool originalGpiAvailable = false;
    uint32_t firstGpiReceivedMs = 0;
    uint32_t originalGpiAgeMs = 0;
    bool lagAvailable = false;
    int64_t bootDeltaMs = 0;
    int64_t receptionDeltaMs = 0;
    int64_t inferredLagMs = 0;
    bool sampleAgeEstimateAvailable = false;
    int64_t sampleAgeEstimateMs = 0;
    int32_t allowedLagMinMs = 0; // Effective lower bound; always zero for STRICT.
    uint32_t allowedLagMaxMs = 0;
    // True when negative lag passed the LAB interval check. Later checks can
    // still reject; this flag never indicates verified UTC or acceptance.
    bool laboratoryNegativeLagUsed = false;
    bool policyAgeAvailable = false;
    int64_t policyAgeMs = 0; // LAB: max(raw estimate, original GPI reception age).
};

struct RidSystemTimestampGateResult
{
    bool timestampValid = false;
    uint64_t timestampUtcUs = 0; // Applicability UTC only when timestampValid.
    uint32_t timestampCode = 0; // Fix #6A code only when timestampValid.
    RidSystemTimestampRejection rejection = RidSystemTimestampRejection::NONE;
    RidUtcEvidenceState evidenceState = RidUtcEvidenceState::UNAVAILABLE;
    RidUtcEvidenceIssue evidenceIssue = RidUtcEvidenceIssue::NONE;
    RidUtcSourceQuality sourceQuality = RidUtcSourceQuality::UNVERIFIED;
    RidSystemUtcQualityPolicy qualityPolicy = RidSystemUtcQualityPolicy::STRICT;
    bool utcSourceExternallyVerified = false;
    bool laboratoryPolicyUsed = false; // True only for successful LAB acceptance.
    RidSystemTimestampGateTiming timing; // Read-only checkpoint operands and diagnostics.
    bool immutableEvidenceValidated = false;
    RidLocationEventIdentity applicabilityEvent;
};

// Independent gate; no UART, Serial, BLE, or System source producer. The
// production interface validates original timing evidence and reconstructs UTC
// before comparing it with the adapter's captured Location UTC. Live evidence
// cannot replace the original anchor or fill gaps in capture-time evidence.
// The legacy diagnostic interface accepts a selected FC's Fix #6B snapshot and
// corresponding freshness-checked DroneState, without interleaved updates.
// Only that legacy interface deliberately ignores State.locationTimestamp*.
// Explicit availability flags distinguish legitimate zero boot/RX ticks.
//
// Retain one instance per FC and evaluate regularly (less than 2^31 ms between
// calls). Cache history prevents repeated/reordered GPI from renewing freshness.
// After a recovered CONSISTENT anchor crosses a counter boundary, require a
// GPI received strictly after that recovery anchor, rather than reuse old data.
//
// Clock consistency and receipt-relative age estimates do not establish UTC
// accuracy or absolute measurement age. Fix #6B currently exposes UNVERIFIED
// only, so STRICT cannot pass. EXPLICIT_LAB is never enabled automatically.
// An invalid result's zeros are internal placeholders, NOT wire sentinels.
// Encoder field validation does not establish provenance or authorize transport;
// this gate does not enable encoding or transmission.
class RidSystemTimestampGate
{
public:
    explicit RidSystemTimestampGate(
        const RidSystemTimestampGatePolicy& policy = RidSystemTimestampGatePolicy());
    // Retained standalone diagnostic API. It never establishes immutable-event
    // eligibility; pairing requires evaluateCaptured()'s validated event token.
    RidSystemTimestampGateResult evaluate(const RidUtcEvidenceInfo& evidence,
                                         const DroneStateV1& location, uint32_t nowMs);
    // Production System path: original evidence is immutable; live UTC is used
    // only for continued consistency, source/session association and freshness.
    RidSystemTimestampGateResult evaluateCaptured(const RidGpiApplicabilityEvidence& evidence,
        const RidGpiApplicabilityContext& current, uint32_t nowMs);

private:
    RidSystemTimestampGatePolicy policy;
    bool policyValid = false;
    bool clockSeen = false;
    uint32_t lastNowMs = 0;
    bool anchorSeen = false;
    uint32_t lastAnchorBootMs = 0;
    uint32_t lastAnchorRxMs = 0;
    bool requirePostRecoveryGpi = false;
    uint32_t recoveryRxMs = 0;
    bool sampleSeen = false;
    uint32_t sampleBootMs = 0;
    uint32_t firstSampleRxMs = 0;
    bool sampleExpired = false;
    bool frozenSeen = false, frozenExpired = false;
    RidGpiApplicabilityEvidence lastFrozen;
    RidSystemTimestampGateResult finishTiming(RidSystemTimestampGateResult result, uint64_t anchorUtc,
        bool gpiAfterAnchor, uint32_t magnitude, uint32_t systemAge, uint32_t originalGpiAge);
};
