#include "RidSystemTimestampGate.h"
#include "RidSystemEncoder.h"
#include "RidSystemMapper.h"
#include "MavlinkAdapter.h"

#include <cstdio>
#include <cstring>
#include <limits>

namespace
{
constexpr uint64_t UTC = UINT64_C(1700000000000000);
constexpr uint64_t EPOCH = UINT64_C(1546300800000000);
constexpr uint64_t MAX_UTC = UINT64_C(3693784447999999);
unsigned assertions = 0, failures = 0, parsedFrames = 0;
using Reject = RidSystemTimestampRejection;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

RidSystemTimestampGatePolicy labPolicy()
{
    RidSystemTimestampGatePolicy policy;
    policy.quality = RidSystemUtcQualityPolicy::EXPLICIT_LAB;
    // Preserve the original 0..100 regression fixtures. New D2 tests below
    // explicitly exercise the default signed LAB interval instead.
    policy.labMinDifferentialDelayMs = 0;
    return policy;
}

RidSystemTimestampGatePolicy negativeLagLabPolicy()
{
    RidSystemTimestampGatePolicy policy;
    policy.quality = RidSystemUtcQualityPolicy::EXPLICIT_LAB;
    return policy; // Default provisional LAB interval: -100..100 ms inclusive.
}

void rejected(const RidSystemTimestampGateResult& r, Reject reason)
{
    CHECK(!r.timestampValid && r.rejection == reason);
    CHECK(r.timestampUtcUs == 0 && r.timestampCode == 0);
    CHECK(!r.utcSourceExternallyVerified && !r.laboratoryPolicyUsed);
}

void accepted(const RidSystemTimestampGateResult& r, uint64_t utcUs)
{
    CHECK(r.timestampValid && r.rejection == Reject::NONE);
    CHECK(r.timestampUtcUs == utcUs);
    CHECK(r.evidenceState == RidUtcEvidenceState::CONSISTENT);
    CHECK(!r.utcSourceExternallyVerified && r.laboratoryPolicyUsed);
    CHECK(r.sourceQuality == RidUtcSourceQuality::UNVERIFIED);
    CHECK(r.qualityPolicy == RidSystemUtcQualityPolicy::EXPLICIT_LAB);
    CHECK(r.timing.policyAgeAvailable && r.timing.policyAgeMs >= r.timing.originalGpiAgeMs);
    RidSystemSource source;
    source.timestampValid = r.timestampValid;
    source.timestampUtcUs = r.timestampUtcUs;
    // Independent operator-position fixture; the timestamp gate does not supply a TAKEOFF lock.
    source.operatorPositionValid = true;
    source.operatorLatitudeDeg = 1.0;
    source.operatorLongitudeDeg = 2.0;
    const auto mapped = RidSystemMapper().map(source);
    CHECK(mapped.timestampValid && mapped.timestampCode == r.timestampCode);
    uint8_t packet[25];
    CHECK(RidSystemEncoder().encode(mapped, packet, sizeof(packet))); // Valid gate result and mapped input.
    CHECK(packet[0] == 0x42 && packet[24] == 0);
    const uint32_t decoded = uint32_t(packet[20]) | uint32_t(packet[21]) << 8 |
        uint32_t(packet[22]) << 16 | uint32_t(packet[23]) << 24;
    CHECK(decoded == r.timestampCode);
}

struct Pipeline
{
    DroneStateV1 state;
    MavlinkAdapter adapter;
    mavlink_message_t parserBuffer = {};
    mavlink_status_t parserStatus = {};
    Pipeline() : adapter(state) {}
    void receive(const mavlink_message_t& msg, uint32_t rx)
    {
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const auto length = mavlink_msg_to_send_buffer(bytes, &msg);
        unsigned frames = 0;
        for (unsigned i = 0; i < length; ++i)
        {
            mavlink_message_t parsed;
            mavlink_status_t status;
            if (mavlink_frame_char_buffer(&parserBuffer, &parserStatus, bytes[i], &parsed, &status) == MAVLINK_FRAMING_OK)
            {
                CHECK(parsed.sysid == 1 && parsed.compid == 1);
                adapter.handleMessage(parsed, rx);
                ++frames; ++parsedFrames;
            }
        }
        CHECK(frames == 1);
    }
    void system(uint64_t utc, uint32_t boot, uint32_t rx)
    {
        mavlink_system_time_t value = {};
        value.time_unix_usec = utc;
        value.time_boot_ms = boot;
        mavlink_message_t msg;
        mavlink_msg_system_time_encode(1, 1, &msg, &value);
        receive(msg, rx);
    }
    void position(uint32_t boot, uint32_t rx, int32_t latitude = -353633513)
    {
        mavlink_global_position_int_t value = {};
        value.time_boot_ms = boot;
        value.lat = latitude;
        value.lon = 1491652409;
        value.alt = 587000;
        mavlink_message_t msg;
        mavlink_msg_global_position_int_encode(1, 1, &msg, &value);
        receive(msg, rx);
    }
    void synchronize()
    {
        system(UTC, 1000, 1000);
        system(UTC + 1000000, 2000, 2000);
        system(UTC + 2000000, 3000, 3000);
    }
    RidSystemTimestampGateResult evaluate(RidSystemTimestampGate& gate, uint32_t now)
    {
        return gate.evaluate(adapter.utcEvidence(now), state, now);
    }
};

void evidenceAndQuality()
{
    Pipeline empty;
    RidSystemTimestampGate strict, lab(labPolicy());
    rejected(empty.evaluate(lab, 0), Reject::NO_SYSTEM_TIME);
    empty.system(0, 0, 0);
    rejected(empty.evaluate(lab, 0), Reject::UTC_UNAVAILABLE);
    empty.system(UTC, 0, 0);
    rejected(empty.evaluate(lab, 0), Reject::UTC_NOT_CONSISTENT);

    Pipeline f; f.synchronize(); f.position(3100, 3100);
    auto strictResult = f.evaluate(strict, 3200);
    rejected(strictResult, Reject::SOURCE_QUALITY_UNVERIFIED);
    CHECK(strictResult.qualityPolicy == RidSystemUtcQualityPolicy::STRICT);
    RidSystemTimestampGate good(labPolicy());
    accepted(f.evaluate(good, 3200), UTC + 2100000);
    DroneStateV1 misleading = f.state;
    misleading.locationTimestampValid = false;
    misleading.locationTimestampUtcUs = std::numeric_limits<uint64_t>::max();
    RidSystemTimestampGate independent(labPolicy());
    accepted(independent.evaluate(f.adapter.utcEvidence(3200), misleading, 3200), UTC + 2100000);
    CHECK(misleading.locationTimestampUtcUs == std::numeric_limits<uint64_t>::max());

    // Perturb producer flags defensively; no verified source classification is fabricated.
    const auto original = f.adapter.utcEvidence(3200);
    const auto check = [&](RidUtcEvidenceInfo e, Reject reason) {
        for (unsigned mode = 0; mode < 2; ++mode)
        {
            auto policy = negativeLagLabPolicy();
            if (mode == 0) policy.quality = RidSystemUtcQualityPolicy::STRICT;
            RidSystemTimestampGate gate(policy);
            rejected(gate.evaluate(e, f.state, 3200), reason);
        }
    };
    auto e = original; e.state = RidUtcEvidenceState::STALE; check(e, Reject::UTC_STALE);
    e = original; e.state = RidUtcEvidenceState::AMBIGUOUS; check(e, Reject::UTC_AMBIGUOUS);
    e = original; e.receptionTimeValid = false; check(e, Reject::SYSTEM_RECEPTION_INVALID);
    e = original; e.receptionAgeAvailable = false; check(e, Reject::SYSTEM_RECEPTION_INVALID);
    e = original; e.clockDiscontinuityDetected = true; check(e, Reject::CLOCK_DISCONTINUITY);
    e = original; e.rebootSuspected = true; check(e, Reject::FC_REBOOT_AMBIGUOUS);
    e = original; e.rolloverConsistentWithObservations = true; check(e, Reject::FC_ROLLOVER_AMBIGUOUS);
    e = original; e.mutuallyConsistent = false; check(e, Reject::INVALID_EVIDENCE);
    e = original; e.usableForClockConsistency = false; check(e, Reject::INVALID_EVIDENCE);
    e = original; e.utcReferenceValid = false; check(e, Reject::INVALID_EVIDENCE);
    e = original; e.policyValid = false; check(e, Reject::INVALID_EVIDENCE);
    e = original; e.consistentObservations = 1; check(e, Reject::INVALID_EVIDENCE);
    e = original; e.issue = RidUtcEvidenceIssue::STALE; check(e, Reject::INVALID_EVIDENCE);
    e = original; e.state = static_cast<RidUtcEvidenceState>(255); check(e, Reject::INVALID_EVIDENCE);
    e = original; e.sourceQuality = static_cast<RidUtcSourceQuality>(255); check(e, Reject::INVALID_EVIDENCE);
    e = original; e.referenceReceivedMs = 3201; check(e, Reject::SYSTEM_RECEPTION_FUTURE);
    const uint64_t badUtc[] = {0, EPOCH - 1, MAX_UTC + 1, UINT64_C(0x8000000000000000), UINT64_MAX};
    for (uint64_t utc : badUtc)
    {
        e = original; e.referenceUtcUs = utc;
        check(e, Reject::UTC_REFERENCE_OUT_OF_RANGE);
    }
    std::puts("PASS evidence states/validity, STRICT default rejection and explicit unverified LAB acceptance");
}

void applicabilityAndFreshness()
{
    {
        Pipeline f; f.synchronize(); RidSystemTimestampGate gate(labPolicy());
        rejected(f.evaluate(gate, 3000), Reject::NO_GPI);
        f.position(3000, 3000, 910000000);
        rejected(f.evaluate(gate, 3000), Reject::GPI_NOT_ACCEPTED);
    }
    {
        Pipeline f; f.synchronize(); f.position(3000, 3000);
        const auto original = f.adapter.utcEvidence(3000);
        auto e = original; e.positionReceptionTimeValid = false;
        RidSystemTimestampGate gate(labPolicy());
        rejected(gate.evaluate(e, f.state, 3000), Reject::GPI_RECEPTION_INVALID);
        auto state = f.state; state.positionUpdatedMs = 2999;
        rejected(gate.evaluate(original, state, 3000), Reject::GPI_EVENT_MISMATCH);
        e = original; e.positionReceivedMs = 3001; state.positionUpdatedMs = 3001;
        rejected(gate.evaluate(e, state, 3000), Reject::GPI_RECEPTION_FUTURE);
    }
    {
        Pipeline f; f.synchronize(); f.position(3000, 3000);
        RidSystemTimestampGate gate(labPolicy());
        accepted(f.evaluate(gate, 3999), UTC + 2000000);
        rejected(f.evaluate(gate, 4000), Reject::GPI_STALE);
    }
    {
        Pipeline f; f.synchronize(); f.position(7999, 7999);
        RidSystemTimestampGate gate(labPolicy());
        const auto snapshot = f.adapter.utcEvidence(7999);
        accepted(gate.evaluate(snapshot, f.state, 7999), UTC + 6999000);
        // Recompute from raw reception time; an older snapshot cannot freeze age.
        rejected(gate.evaluate(snapshot, f.state, 8000), Reject::UTC_STALE);
        f.position(8000, 8000);
        rejected(f.evaluate(gate, 8000), Reject::UTC_STALE);
    }
    {
        Pipeline f;
        f.system(UTC, 1000, 1000); f.system(UTC + 1000000, 2000, 2000);
        f.position(2990, 2995); f.system(UTC + 2000000, 3000, 3000);
        RidSystemTimestampGate gate(labPolicy());
        accepted(f.evaluate(gate, 3050), UTC + 1990000); // GPI slightly before anchor.
    }
    {
        Pipeline f; f.synchronize(); f.position(3050, 3055);
        RidSystemTimestampGate gate(labPolicy());
        accepted(f.evaluate(gate, 3100), UTC + 2050000); // GPI slightly after anchor.
    }
    {
        Pipeline f; f.synchronize(); f.position(3101, 3100);
        RidSystemTimestampGate gate(labPolicy());
        rejected(f.evaluate(gate, 3100), Reject::SAMPLE_FUTURE);
    }
    for (uint32_t lag = 0; lag <= 101; ++lag)
    {
        Pipeline f; f.synchronize(); f.position(3000, 3000 + lag);
        RidSystemTimestampGate gate(labPolicy());
        const auto result = f.evaluate(gate, 3000 + lag);
        if (lag <= 100) accepted(result, UTC + 2000000);
        else rejected(result, Reject::BOOT_RECEPTION_MISMATCH);
    }
    {
        Pipeline f; f.synchronize(); f.position(2990, 3000);
        RidSystemTimestampGate gate(labPolicy());
        accepted(f.evaluate(gate, 3989), UTC + 1990000);
        rejected(f.evaluate(gate, 3990), Reject::SAMPLE_STALE); // RX age 990, estimated sample age 1000.
    }
    {
        Pipeline f; f.synchronize(); f.position(9000, 3000);
        RidSystemTimestampGate gate(labPolicy());
        rejected(f.evaluate(gate, 3000), Reject::SAMPLE_FUTURE); // Exactly bounded 6000 ms difference.
        f.position(9001, 3001);
        rejected(f.evaluate(gate, 3001), Reject::BOOT_SEPARATION_EXCEEDED);
    }
    std::puts("PASS GPI acceptance/provenance, earlier/later anchors and exact RX/sample/skew/boot limits");
}

void cachedAndReordered()
{
    Pipeline f; f.synchronize(); f.position(3000, 3000);
    RidSystemTimestampGate gate(labPolicy());
    accepted(f.evaluate(gate, 3000), UTC + 2000000);
    f.position(3000, 3999);
    accepted(f.evaluate(gate, 3999), UTC + 2000000);
    f.position(3000, 4000);
    rejected(f.evaluate(gate, 4000), Reject::CACHED_GPI_STALE);
    // A delayed new anchor could reduce a receipt-relative age estimate, but
    // must not revive an already expired GPI identity.
    f.system(UTC + 2100000, 3100, 4500);
    f.position(3000, 4500);
    rejected(f.evaluate(gate, 4500), Reject::CACHED_GPI_STALE);
    f.position(3100, 4501);
    accepted(f.evaluate(gate, 4501), UTC + 2100000);
    rejected(f.evaluate(gate, 4500), Reject::MONOTONIC_TIME_AMBIGUOUS);

    Pipeline reordered; reordered.synchronize(); reordered.position(3000, 3000);
    RidSystemTimestampGate ordered(labPolicy());
    accepted(reordered.evaluate(ordered, 3000), UTC + 2000000);
    reordered.position(3001, 3001);
    accepted(reordered.evaluate(ordered, 3001), UTC + 2001000);
    auto gateOnlyLocation = reordered.state;
    reordered.system(UTC + 2100000, 3100, 4000);
    reordered.position(3000, 4000); // Alternating A/B/A cannot renew A.
    // L1 rejects the replay in the adapter before the gate's own order check.
    rejected(reordered.evaluate(ordered, 4000), Reject::GPI_NOT_ACCEPTED);
    // Defensive unit input: even if an upstream caller incorrectly labels the
    // replay accepted, retain the gate's original independent rejection test.
    gateOnlyLocation.positionUpdatedMs = 4000;
    rejected(ordered.evaluate(reordered.adapter.utcEvidence(4000), gateOnlyLocation, 4000), Reject::GPI_REORDERED);
    auto oldAnchor = reordered.adapter.utcEvidence(4000);
    oldAnchor.referenceReceivedMs = 3000;
    rejected(ordered.evaluate(oldAnchor, reordered.state, 4000), Reject::UTC_EVIDENCE_REORDERED);
    std::puts("PASS cached-GPI expiration latch, A/B/A replay rejection and reception/anchor ordering");
}

void rolloverAndRecovery()
{
    {
        Pipeline f;
        f.system(UTC, 1000, UINT32_MAX - 2500);
        f.system(UTC + 1000000, 2000, UINT32_MAX - 1500);
        f.system(UTC + 2000000, 3000, UINT32_MAX - 500);
        f.position(3600, 99);
        RidSystemTimestampGate gate(labPolicy());
        accepted(f.evaluate(gate, 149), UTC + 2600000);
        f.position(3700, 199);
        accepted(f.evaluate(gate, 249), UTC + 2700000);
    }
    {
        Pipeline f;
        f.system(UTC, UINT32_MAX - 2500, 1000);
        f.system(UTC + 1000000, UINT32_MAX - 1500, 2000);
        f.system(UTC + 2000000, UINT32_MAX - 500, 3000);
        f.position(UINT32_MAX - 500, 3000);
        RidSystemTimestampGate gate(labPolicy());
        accepted(f.evaluate(gate, 3000), UTC + 2000000);
        auto gateOnlyLocation = f.state;
        f.position(499, 4000);
        // The adapter has already rejected this regressed source-event tag.
        rejected(f.evaluate(gate, 4000), Reject::GPI_NOT_ACCEPTED);
        gateOnlyLocation.positionUpdatedMs = 4000;
        rejected(gate.evaluate(f.adapter.utcEvidence(4000), gateOnlyLocation, 4000), Reject::FC_ROLLOVER_AMBIGUOUS);
        f.system(UTC + 3000000, 499, 4000);
        rejected(f.evaluate(gate, 4000), Reject::FC_ROLLOVER_AMBIGUOUS);
        f.system(UTC + 4000000, 1499, 5000);
        f.system(UTC + 5000000, 2499, 6000);
        f.position(2499, 6000);
        rejected(f.evaluate(gate, 6000), Reject::GPI_BEFORE_CLOCK_RECOVERY);
        f.position(2600, 6001);
        rejected(f.evaluate(gate, 6001), Reject::SAMPLE_FUTURE);
        // A rejected post-recovery packet must not lift the reception barrier.
        auto older = f.adapter.utcEvidence(6001);
        older.positionBootMs = 2499;
        older.positionReceivedMs = 6000;
        auto olderState = f.state;
        olderState.positionUpdatedMs = 6000;
        rejected(gate.evaluate(older, olderState, 6001), Reject::GPI_BEFORE_CLOCK_RECOVERY);
        f.position(2601, 6102);
        accepted(f.evaluate(gate, 6102), UTC + 5102000);
    }
    {
        Pipeline f; f.synchronize(); f.position(3000, 3000);
        RidSystemTimestampGate gate(labPolicy());
        accepted(f.evaluate(gate, 3000), UTC + 2000000);
        f.system(UTC + 3000000, 10, 4000);
        rejected(f.evaluate(gate, 4000), Reject::FC_REBOOT_AMBIGUOUS);
        f.system(UTC + 4000000, 1010, 5000);
        f.system(UTC + 5000000, 2010, 6000);
        f.position(2010, 6000);
        rejected(f.evaluate(gate, 6000), Reject::GPI_BEFORE_CLOCK_RECOVERY);
        f.position(2011, 6001);
        accepted(f.evaluate(gate, 6001), UTC + 5001000);
    }
    std::puts("PASS local reception rollover, FC rollover/reboot quarantine and fresh-GPI recovery barrier");
}

void epochAndRange()
{
    Pipeline epoch;
    epoch.system(EPOCH, 0, 0); epoch.position(0, 0);
    epoch.system(EPOCH + 1000, 1, 1); epoch.system(EPOCH + 2000, 2, 2);
    RidSystemTimestampGate validZero(labPolicy());
    const auto result = epoch.evaluate(validZero, 2);
    accepted(result, EPOCH);
    CHECK(result.timestampCode == 0); // Valid epoch-relative zero, not Unknown.
    RidSystemTimestampGate missing(labPolicy());
    Pipeline none;
    const auto invalid = none.evaluate(missing, 2);
    rejected(invalid, Reject::NO_SYSTEM_TIME);
    CHECK(result.timestampCode == invalid.timestampCode && result.timestampValid != invalid.timestampValid);

    Pipeline before;
    before.system(EPOCH, 0, 0); before.position(0, 0);
    before.system(EPOCH + 500, 1, 1); before.system(EPOCH + 1000, 2, 2);
    RidSystemTimestampGate below(labPolicy());
    rejected(before.evaluate(below, 2), Reject::TIMESTAMP_OUT_OF_RANGE);

    Pipeline maximum;
    maximum.system(MAX_UTC - 2000, 0, 0);
    maximum.system(MAX_UTC - 1000, 1, 1);
    maximum.system(MAX_UTC, 2, 2); maximum.position(2, 2);
    RidSystemTimestampGate upper(labPolicy());
    const auto last = maximum.evaluate(upper, 2);
    accepted(last, MAX_UTC);
    CHECK(last.timestampCode == 0x7fffffff);
    maximum.position(3, 3);
    rejected(maximum.evaluate(upper, 3), Reject::TIMESTAMP_OUT_OF_RANGE);
    std::puts("PASS explicit zero boot/RX, valid epoch code zero, below-epoch and upper-range reconstruction");
}

void timingDiagnostics()
{
    // Literal expectations independently fix the operands and each existing
    // decision. All four cases use SYSTEM_TIME boot/RX 3000 and evaluate at 3300.
    struct LagCase
    {
        uint32_t rx;
        uint32_t rxAge;
        int64_t receptionDelta;
        int64_t lag;
        Reject reason;
    };
    const LagCase cases[] = {
        {3105, 195, 105, 5, Reject::NONE},
        {3100, 200, 100, 0, Reject::NONE},
        {3099, 201, 99, -1, Reject::SAMPLE_FUTURE},
        {3201, 99, 201, 101, Reject::BOOT_RECEPTION_MISMATCH}
    };
    for (const auto& c : cases)
    {
        Pipeline f; f.synchronize(); f.position(3100, c.rx);
        RidSystemTimestampGate gate(labPolicy());
        const auto r = f.evaluate(gate, 3300);
        if (c.reason == Reject::NONE) accepted(r, UTC + 2100000);
        else rejected(r, c.reason);
        const auto& t = r.timing;
        CHECK(t.nowMs == 3300);
        CHECK(t.systemTimeAvailable && t.systemBootMs == 3000);
        CHECK(t.systemReceptionTimeAvailable && t.systemReceivedMs == 3000);
        CHECK(t.systemReceptionAgeAvailable && t.systemReceptionAgeMs == 300);
        CHECK(t.gpiTimeAvailable && t.gpiBootMs == 3100);
        CHECK(t.gpiReceptionTimeAvailable && t.gpiReceivedMs == c.rx);
        CHECK(t.gpiReceptionAgeAvailable && t.gpiReceptionAgeMs == c.rxAge);
        CHECK(t.originalGpiAvailable && t.firstGpiReceivedMs == c.rx);
        CHECK(t.originalGpiAgeMs == c.rxAge);
        CHECK(t.lagAvailable && t.bootDeltaMs == 100);
        CHECK(t.receptionDeltaMs == c.receptionDelta && t.inferredLagMs == c.lag);
        CHECK(t.allowedLagMinMs == 0 && t.allowedLagMaxMs == 100);
        CHECK(t.sampleAgeEstimateAvailable == (c.reason == Reject::NONE));
        if (t.sampleAgeEstimateAvailable) CHECK(t.sampleAgeEstimateMs == 200);
    }

    // A repeated boot tag updates latest RX but must not replace the exact
    // first-RX operand retained by the gate. A new anchor is independently traced.
    Pipeline repeated; repeated.synchronize(); repeated.position(3100, 3105);
    RidSystemTimestampGate cached(labPolicy());
    const auto first = repeated.evaluate(cached, 3200);
    accepted(first, UTC + 2100000);
    repeated.position(3100, 3150);
    const auto replay = repeated.evaluate(cached, 3250);
    accepted(replay, UTC + 2100000);
    CHECK(replay.timing.gpiReceivedMs == 3150 && replay.timing.firstGpiReceivedMs == 3105);
    CHECK(replay.timing.gpiReceptionAgeMs == 100 && replay.timing.originalGpiAgeMs == 145);
    CHECK(replay.timing.systemReceptionAgeMs == 250);
    CHECK(replay.timing.bootDeltaMs == 100 && replay.timing.receptionDeltaMs == 105);
    CHECK(replay.timing.inferredLagMs == 5 && replay.timing.sampleAgeEstimateMs == 150);
    repeated.system(UTC + 2100000, 3100, 3220);
    repeated.position(3100, 3230);
    const auto changedAnchor = repeated.evaluate(cached, 3300);
    rejected(changedAnchor, Reject::SAMPLE_FUTURE);
    CHECK(changedAnchor.timing.systemBootMs == 3100 && changedAnchor.timing.systemReceivedMs == 3220);
    CHECK(changedAnchor.timing.systemReceptionAgeMs == 80);
    CHECK(changedAnchor.timing.gpiReceivedMs == 3230 && changedAnchor.timing.firstGpiReceivedMs == 3105);
    CHECK(changedAnchor.timing.gpiReceptionAgeMs == 70 && changedAnchor.timing.originalGpiAgeMs == 195);
    CHECK(changedAnchor.timing.bootDeltaMs == 0 && changedAnchor.timing.receptionDeltaMs == -115);
    CHECK(changedAnchor.timing.lagAvailable && changedAnchor.timing.inferredLagMs == -115);
    CHECK(!changedAnchor.timing.sampleAgeEstimateAvailable);
    // Returned snapshots own their values; later evaluations cannot change them.
    CHECK(first.timing.nowMs == 3200 && first.timing.systemBootMs == 3000);
    CHECK(first.timing.gpiReceivedMs == 3105 && first.timing.sampleAgeEstimateMs == 100);
    repeated.position(3200, 3330);
    const auto recovered = repeated.evaluate(cached, 3350);
    accepted(recovered, UTC + 2200000);
    CHECK(recovered.timing.firstGpiReceivedMs == 3330);
    CHECK(recovered.timing.inferredLagMs == 10 && recovered.timing.sampleAgeEstimateMs == 30);

    Pipeline wrapped;
    wrapped.system(UTC, 1000, UINT32_MAX - 2500);
    wrapped.system(UTC + 1000000, 2000, UINT32_MAX - 1500);
    wrapped.system(UTC + 2000000, 3000, UINT32_MAX - 500);
    wrapped.position(3600, 99);
    RidSystemTimestampGate rollover(labPolicy());
    const auto r = wrapped.evaluate(rollover, 149);
    accepted(r, UTC + 2600000);
    CHECK(r.timing.nowMs == 149 && r.timing.systemReceivedMs == UINT32_MAX - 500);
    CHECK(r.timing.systemReceptionAgeMs == 650);
    CHECK(r.timing.gpiReceivedMs == 99 && r.timing.firstGpiReceivedMs == 99);
    CHECK(r.timing.gpiReceptionAgeMs == 50 && r.timing.originalGpiAgeMs == 50);
    CHECK(r.timing.bootDeltaMs == 600 && r.timing.receptionDeltaMs == 600);
    CHECK(r.timing.inferredLagMs == 0 && r.timing.sampleAgeEstimateMs == 50);
    std::puts("PASS timing snapshot: positive/zero/negative/over-limit lag, retained first RX, changed anchors and local rollover");
}

void unavailableTimingDiagnostics()
{
    Pipeline empty;
    RidSystemTimestampGate noEvidence(labPolicy());
    const auto none = empty.evaluate(noEvidence, 0);
    rejected(none, Reject::NO_SYSTEM_TIME);
    const auto& t = none.timing;
    CHECK(t.nowMs == 0 && t.allowedLagMinMs == 0 && t.allowedLagMaxMs == 100);
    CHECK(!t.systemTimeAvailable && !t.systemReceptionTimeAvailable && !t.systemReceptionAgeAvailable);
    CHECK(!t.gpiTimeAvailable && !t.gpiReceptionTimeAvailable && !t.gpiReceptionAgeAvailable);
    CHECK(!t.originalGpiAvailable && !t.lagAvailable && !t.sampleAgeEstimateAvailable);

    Pipeline f; f.synchronize(); f.position(3100, 3105);
    const auto snapshot = f.adapter.utcEvidence(3200);
    auto missingSystemRx = snapshot;
    missingSystemRx.receptionTimeValid = false;
    RidSystemTimestampGate systemRx(labPolicy());
    const auto badSystem = systemRx.evaluate(missingSystemRx, f.state, 3200);
    rejected(badSystem, Reject::SYSTEM_RECEPTION_INVALID);
    CHECK(badSystem.timing.systemTimeAvailable && badSystem.timing.systemBootMs == 3000);
    CHECK(!badSystem.timing.systemReceptionTimeAvailable && !badSystem.timing.systemReceptionAgeAvailable);
    CHECK(!badSystem.timing.gpiReceptionAgeAvailable && !badSystem.timing.originalGpiAvailable);
    CHECK(!badSystem.timing.lagAvailable && !badSystem.timing.sampleAgeEstimateAvailable);

    auto missingGpiRx = snapshot;
    missingGpiRx.positionReceptionTimeValid = false;
    RidSystemTimestampGate gpiRx(labPolicy());
    const auto badGpi = gpiRx.evaluate(missingGpiRx, f.state, 3200);
    rejected(badGpi, Reject::GPI_RECEPTION_INVALID);
    CHECK(badGpi.timing.systemReceptionAgeAvailable && badGpi.timing.systemReceptionAgeMs == 200);
    CHECK(badGpi.timing.gpiTimeAvailable && badGpi.timing.gpiBootMs == 3100);
    CHECK(!badGpi.timing.gpiReceptionTimeAvailable && !badGpi.timing.gpiReceptionAgeAvailable);
    CHECK(!badGpi.timing.originalGpiAvailable && !badGpi.timing.lagAvailable);

    RidSystemTimestampGate cached(labPolicy());
    accepted(f.evaluate(cached, 3200), UTC + 2100000);
    f.position(3100, 4105);
    const auto expired = f.evaluate(cached, 4105);
    rejected(expired, Reject::CACHED_GPI_STALE);
    CHECK(expired.timing.gpiReceptionAgeAvailable && expired.timing.gpiReceptionAgeMs == 0);
    CHECK(expired.timing.originalGpiAvailable && expired.timing.firstGpiReceivedMs == 3105);
    CHECK(expired.timing.originalGpiAgeMs == 1000 && !expired.timing.lagAvailable);
    CHECK(!expired.timing.sampleAgeEstimateAvailable);

    // Timing diagnostics cannot satisfy STRICT source quality or make an invalid
    // result usable. Valid-looking trace values must remain separate from UTC.
    Pipeline consistent; consistent.synchronize(); consistent.position(3100, 3105);
    RidSystemTimestampGate strict;
    const auto quality = consistent.evaluate(strict, 3200);
    rejected(quality, Reject::SOURCE_QUALITY_UNVERIFIED);
    CHECK(quality.timing.lagAvailable && quality.timing.inferredLagMs == 5);
    CHECK(quality.timing.sampleAgeEstimateAvailable && quality.timing.sampleAgeEstimateMs == 100);
    CHECK(quality.qualityPolicy == RidSystemUtcQualityPolicy::STRICT);

    // Explicit zero boot and RX ticks are available, not missing placeholders.
    Pipeline epoch;
    epoch.system(EPOCH, 0, 0); epoch.position(0, 0);
    epoch.system(EPOCH + 1000, 1, 1); epoch.system(EPOCH + 2000, 2, 2);
    RidSystemTimestampGate zeros(labPolicy());
    const auto validZero = epoch.evaluate(zeros, 2);
    accepted(validZero, EPOCH);
    CHECK(validZero.timing.gpiTimeAvailable && validZero.timing.gpiBootMs == 0);
    CHECK(validZero.timing.gpiReceptionTimeAvailable && validZero.timing.gpiReceivedMs == 0);
    CHECK(validZero.timing.originalGpiAvailable && validZero.timing.firstGpiReceivedMs == 0);
    CHECK(validZero.timing.lagAvailable && validZero.timing.bootDeltaMs == -2);
    CHECK(validZero.timing.receptionDeltaMs == -2 && validZero.timing.inferredLagMs == 0);
    CHECK(validZero.timing.sampleAgeEstimateAvailable && validZero.timing.sampleAgeEstimateMs == 2);
    std::puts("PASS timing availability by evaluation stage, explicit zero ticks, unchanged rejection safety and STRICT quality");
}

void recordedLaboratoryTiming()
{
    struct Recording
    {
        uint32_t now, boot, systemRx, gpiRx, systemAge, gpiAge;
        int64_t lag;
    };
    const Recording recordings[] = {
        {75000, 2986492, 74711, 74670, 289, 330, -41},
        {80000, 2991492, 79728, 79688, 272, 312, -40},
        {85000, 2996492, 84728, 84688, 272, 312, -40}
    };
    for (const auto& c : recordings)
    {
        Pipeline f;
        // Original UTC was not in the recordings: use a labeled synthetic UTC
        // anchor, while preserving the exact measured boot/RX relationships.
        f.system(UTC - 3000000, c.boot - 3000, c.systemRx - 3000);
        f.system(UTC - 2000000, c.boot - 2000, c.systemRx - 2000);
        f.system(UTC - 1000000, c.boot - 1000, c.systemRx - 1000);
        f.position(c.boot, c.gpiRx);
        RidSystemTimestampGate lab(negativeLagLabPolicy()), strict;
        // Match main's immediate GPI observation before the newer anchor arrives.
        // Negative raw sample age still rejects, even inside the LAB lag interval.
        const auto early = f.evaluate(lab, c.gpiRx);
        rejected(early, Reject::SAMPLE_FUTURE);
        CHECK(early.timing.laboratoryNegativeLagUsed);
        CHECK(early.timing.sampleAgeEstimateAvailable && early.timing.sampleAgeEstimateMs == c.lag);
        CHECK(!early.timing.policyAgeAvailable);
        rejected(f.evaluate(strict, c.gpiRx), Reject::SAMPLE_FUTURE);
        f.system(UTC, c.boot, c.systemRx);
        const auto s = f.evaluate(strict, c.now);
        rejected(s, Reject::SAMPLE_FUTURE);
        CHECK(s.timing.allowedLagMinMs == 0 && !s.timing.laboratoryNegativeLagUsed);
        CHECK(s.timing.inferredLagMs == c.lag && !s.timing.sampleAgeEstimateAvailable);
        const auto r = f.evaluate(lab, c.now);
        accepted(r, UTC);
        CHECK(r.timestampCode == 153699200); // Synthetic Unix 1700000000 minus ASTM epoch.
        const auto& t = r.timing;
        CHECK(t.nowMs == c.now && t.systemBootMs == c.boot && t.gpiBootMs == c.boot);
        CHECK(t.systemReceivedMs == c.systemRx && t.gpiReceivedMs == c.gpiRx);
        CHECK(t.originalGpiAvailable && t.firstGpiReceivedMs == c.gpiRx);
        CHECK(t.systemReceptionAgeMs == c.systemAge && t.gpiReceptionAgeMs == c.gpiAge);
        CHECK(t.originalGpiAgeMs == c.gpiAge && t.bootDeltaMs == 0);
        CHECK(t.receptionDeltaMs == c.lag && t.inferredLagMs == c.lag);
        CHECK(t.allowedLagMinMs == -100 && t.allowedLagMaxMs == 100);
        CHECK(t.laboratoryNegativeLagUsed && t.sampleAgeEstimateAvailable);
        CHECK(t.sampleAgeEstimateMs == c.systemAge);
        CHECK(t.policyAgeAvailable && t.policyAgeMs == c.gpiAge);
        CHECK(!r.utcSourceExternallyVerified && r.sourceQuality == RidUtcSourceQuality::UNVERIFIED);
    }
    std::puts("PASS all three recorded boot/RX relationships: STRICT blocks, LAB screens original RX age; synthetic UTC stays UNVERIFIED");
}

void laboratoryBoundariesAndAge()
{
    struct Boundary { uint32_t rx; int64_t lag; };
    const Boundary boundaries[] = {
        {3099, -101}, {3100, -100}, {3199, -1}, {3200, 0},
        {3201, 1}, {3300, 100}, {3301, 101}
    };
    for (const auto& c : boundaries)
    {
        Pipeline f; f.synchronize(); f.position(3200, c.rx);
        RidSystemTimestampGate lab(negativeLagLabPolicy()), strict, legacy(labPolicy());
        const auto r = f.evaluate(lab, 3500);
        CHECK(r.timing.lagAvailable && r.timing.inferredLagMs == c.lag);
        if (c.lag < -100) rejected(r, Reject::SAMPLE_FUTURE);
        else if (c.lag > 100) rejected(r, Reject::BOOT_RECEPTION_MISMATCH);
        else accepted(r, UTC + 2200000);
        CHECK(r.timing.laboratoryNegativeLagUsed == (c.lag >= -100 && c.lag < 0));
        const auto s = f.evaluate(strict, 3500);
        rejected(s, c.lag < 0 ? Reject::SAMPLE_FUTURE :
            (c.lag > 100 ? Reject::BOOT_RECEPTION_MISMATCH : Reject::SOURCE_QUALITY_UNVERIFIED));
        CHECK(!s.timing.laboratoryNegativeLagUsed && s.timing.allowedLagMinMs == 0);
        if (c.lag >= 0)
        {
            const auto old = f.evaluate(legacy, 3500);
            CHECK(old.timestampValid == r.timestampValid && old.rejection == r.rejection);
            CHECK(old.timestampUtcUs == r.timestampUtcUs && old.timestampCode == r.timestampCode);
            CHECK(old.timing.policyAgeMs == r.timing.policyAgeMs);
        }
    }

    Pipeline f; f.synchronize(); f.position(3100, 3059); // -41 ms lag.
    auto narrow = negativeLagLabPolicy(); narrow.labMinDifferentialDelayMs = -40;
    RidSystemTimestampGate belowLimit(narrow);
    const auto outside = f.evaluate(belowLimit, 3200);
    rejected(outside, Reject::SAMPLE_FUTURE);
    CHECK(outside.timing.allowedLagMinMs == -40 && !outside.timing.laboratoryNegativeLagUsed);
    f.position(3100, 3060);
    RidSystemTimestampGate atLimit(narrow);
    const auto inclusive = f.evaluate(atLimit, 3200);
    accepted(inclusive, UTC + 2100000);
    CHECK(inclusive.timing.inferredLagMs == -40 && inclusive.timing.policyAgeMs == 140);

    auto shorter = negativeLagLabPolicy(); shorter.maxSampleAgeEstimateMs = 200;
    RidSystemTimestampGate age(shorter);
    accepted(f.evaluate(age, 3259), UTC + 2100000); // Original RX age 199, raw estimate 159.
    const auto expired = f.evaluate(age, 3260);
    rejected(expired, Reject::SAMPLE_STALE);
    CHECK(expired.timing.sampleAgeEstimateMs == 160 && expired.timing.originalGpiAgeMs == 200);
    CHECK(expired.timing.policyAgeAvailable && expired.timing.policyAgeMs == 200);
    CHECK(expired.timing.laboratoryNegativeLagUsed); // Lag passed; age still blocked.

    RidSystemTimestampGate cached(negativeLagLabPolicy()), missing(negativeLagLabPolicy());
    accepted(f.evaluate(cached, 3300), UTC + 2100000);
    rejected(f.evaluate(missing, 4060), Reject::GPI_STALE); // No repeat can hide loss of telemetry.
    f.position(3100, 4059);
    const auto replay = f.evaluate(cached, 4059);
    accepted(replay, UTC + 2100000);
    CHECK(replay.timing.gpiReceptionAgeMs == 0 && replay.timing.originalGpiAgeMs == 999);
    CHECK(replay.timing.firstGpiReceivedMs == 3060 && replay.timing.inferredLagMs == -40);
    CHECK(replay.timing.sampleAgeEstimateMs == 959 && replay.timing.policyAgeMs == 999);
    f.position(3100, 4060);
    rejected(f.evaluate(cached, 4060), Reject::CACHED_GPI_STALE);
    f.system(UTC + 2100000, 3100, 4100); f.position(3100, 4101);
    rejected(f.evaluate(cached, 4101), Reject::CACHED_GPI_STALE);
    f.position(3101, 4102);
    accepted(f.evaluate(cached, 4102), UTC + 2101000);

    // Even tolerated negative lag cannot bypass UTC representability.
    Pipeline upper;
    upper.system(MAX_UTC - 2000, 0, 0); upper.system(MAX_UTC - 1000, 1, 1);
    upper.system(MAX_UTC, 2, 2); upper.position(3, 2);
    RidSystemTimestampGate limit(negativeLagLabPolicy());
    const auto beyond = upper.evaluate(limit, 102);
    rejected(beyond, Reject::TIMESTAMP_OUT_OF_RANGE);
    CHECK(beyond.timing.inferredLagMs == -1 && beyond.timing.laboratoryNegativeLagUsed);
    CHECK(beyond.timing.policyAgeMs == 100 && !beyond.timestampValid);
    std::puts("PASS signed LAB limits, unchanged positive/STRICT behavior, conservative age expiry, cached identity and UTC range guards");
}

void laboratoryPolicyValidation()
{
    Pipeline f; f.synchronize(); f.position(3100, 3100);
    const int32_t invalidMinima[] = {1, std::numeric_limits<int32_t>::min()};
    for (int32_t minimum : invalidMinima)
    {
        auto policy = negativeLagLabPolicy(); policy.labMinDifferentialDelayMs = minimum;
        RidSystemTimestampGate invalid(policy);
        rejected(f.evaluate(invalid, 3200), Reject::INVALID_POLICY);
        // Unused LAB configuration cannot alter STRICT production decisions.
        policy.quality = RidSystemUtcQualityPolicy::STRICT;
        RidSystemTimestampGate strict(policy);
        rejected(f.evaluate(strict, 3200), Reject::SOURCE_QUALITY_UNVERIFIED);
    }
    auto zero = negativeLagLabPolicy(); zero.labMinDifferentialDelayMs = 0;
    f.position(3200, 3199);
    RidSystemTimestampGate disabled(zero);
    rejected(f.evaluate(disabled, 3300), Reject::SAMPLE_FUTURE);
    CHECK(RidSystemTimestampGatePolicy().quality == RidSystemUtcQualityPolicy::STRICT);
    std::puts("PASS LAB signed-policy validation, zero-floor opt-out and unchanged STRICT default");
}

void configuration()
{
    Pipeline f; f.synchronize(); f.position(3000, 3000);
    for (unsigned which = 0; which < 7; ++which)
    {
        auto policy = labPolicy();
        if (which == 0) policy.quality = static_cast<RidSystemUtcQualityPolicy>(255);
        if (which == 1) policy.maxSystemReceptionAgeMs = 0;
        if (which == 2) policy.maxGpiReceptionAgeMs = 0;
        if (which == 3) policy.maxSampleAgeEstimateMs = 0;
        if (which == 4) policy.maxBootSeparationMs = 0;
        if (which == 5) policy.maxDifferentialDelayMs = UINT32_MAX;
        if (which == 6) policy.maxSystemReceptionAgeMs = UINT32_C(0x80000000);
        RidSystemTimestampGate invalid(policy);
        rejected(f.evaluate(invalid, 3000), Reject::INVALID_POLICY);
    }
    auto zeroLagPolicy = labPolicy(); zeroLagPolicy.maxDifferentialDelayMs = 0;
    RidSystemTimestampGate zeroLag(zeroLagPolicy);
    accepted(f.evaluate(zeroLag, 3000), UTC + 2000000);
    f.position(3001, 3002);
    rejected(f.evaluate(zeroLag, 3002), Reject::BOOT_RECEPTION_MISMATCH);

    // Exercise the inclusive boot-distance boundary with current evidence
    // configured for a longer holdover, not a fabricated CONSISTENT flag.
    RidUtcEvidencePolicy evidencePolicy; evidencePolicy.maxReceptionAgeMs = 7000;
    RidUtcEvidence evidence(evidencePolicy);
    evidence.observeSystemTime(UTC, 1000, 1000, true);
    evidence.observeSystemTime(UTC + 1000000, 2000, 2000, true);
    evidence.observeSystemTime(UTC + 2000000, 3000, 3000, true);
    evidence.observePosition(9000, 9000, true);
    DroneStateV1 location; location.positionValid = true; location.positionUpdatedMs = 9000;
    auto wider = labPolicy(); wider.maxSystemReceptionAgeMs = 7000;
    RidSystemTimestampGate bounded(wider);
    accepted(bounded.evaluate(evidence.snapshot(9000), location, 9000), UTC + 8000000);
    evidence.observePosition(9001, 9001, true);
    location.positionUpdatedMs = 9001;
    rejected(bounded.evaluate(evidence.snapshot(9001), location, 9001), Reject::BOOT_SEPARATION_EXCEEDED);
    std::puts("PASS invalid policy rejection and configurable timing limits; no verified-quality test signal");
}
} // namespace

int main()
{
    evidenceAndQuality();
    applicabilityAndFreshness();
    cachedAndReordered();
    rolloverAndRecovery();
    epochAndRange();
    configuration();
    timingDiagnostics();
    unavailableTimingDiagnostics();
    recordedLaboratoryTiming();
    laboratoryBoundariesAndAge();
    laboratoryPolicyValidation();
    std::printf("System timestamp gate: %u assertions, %u parsed MAVLink frames, %u failures\n",
                assertions, parsedFrames, failures);
    std::puts("No Arduino, BLE, Serial or runtime System producer linked. STRICT cannot pass with current UNVERIFIED quality.");
    return failures ? 1 : 0;
}
