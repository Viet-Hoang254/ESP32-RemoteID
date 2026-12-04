#include "MavlinkAdapter.h"

#include <cstdio>
#include <limits>

namespace
{
constexpr uint64_t UTC = UINT64_C(1700000000000000);
unsigned assertions = 0, failures = 0, parsedFrames = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

void quality(const RidUtcEvidenceInfo& evidence)
{
    CHECK(evidence.sourceQuality == RidUtcSourceQuality::UNVERIFIED);
    CHECK(!evidence.usableForClockConsistency ||
          (evidence.state == RidUtcEvidenceState::CONSISTENT &&
           evidence.utcReferenceValid && evidence.receptionTimeValid &&
           evidence.receptionAgeAvailable && evidence.mutuallyConsistent));
}

struct Pipeline
{
    DroneStateV1 state;
    MavlinkAdapter adapter;
    mavlink_message_t parserBuffer = {};
    mavlink_status_t parserStatus = {};
    Pipeline() : adapter(state) {}

    unsigned receive(const mavlink_message_t& message, uint32_t nowMs, bool corrupt = false)
    {
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const auto length = mavlink_msg_to_send_buffer(bytes, &message);
        if (corrupt) bytes[length - 1] ^= 0x80;
        unsigned frames = 0;
        for (unsigned i = 0; i < length; ++i)
        {
            mavlink_message_t parsed;
            mavlink_status_t status;
            if (mavlink_frame_char_buffer(&parserBuffer, &parserStatus, bytes[i], &parsed, &status) == MAVLINK_FRAMING_OK)
            {
                CHECK(parsed.sysid == 1 && parsed.compid == 1);
                adapter.handleMessage(parsed, nowMs);
                ++frames;
                ++parsedFrames;
            }
        }
        CHECK(frames == (corrupt ? 0U : 1U));
        return frames;
    }
    void system(uint64_t utcUs, uint32_t bootMs, uint32_t receivedMs, bool corrupt = false)
    {
        mavlink_system_time_t value = {};
        value.time_unix_usec = utcUs;
        value.time_boot_ms = bootMs;
        mavlink_message_t message;
        mavlink_msg_system_time_encode(1, 1, &message, &value);
        receive(message, receivedMs, corrupt);
    }
    void position(uint32_t bootMs, uint32_t receivedMs)
    {
        mavlink_global_position_int_t value = {};
        value.time_boot_ms = bootMs;
        value.lat = -353633513;
        value.lon = 1491652409;
        value.alt = 587000;
        mavlink_message_t message;
        mavlink_msg_global_position_int_encode(1, 1, &message, &value);
        receive(message, receivedMs);
    }
    void unrelated(uint32_t receivedMs)
    {
        mavlink_heartbeat_t value = {};
        value.type = MAV_TYPE_QUADROTOR;
        value.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
        value.system_status = MAV_STATE_ACTIVE;
        mavlink_message_t message;
        mavlink_msg_heartbeat_encode(1, 1, &message, &value);
        receive(message, receivedMs);
    }
    void tick(uint32_t nowMs) { adapter.updateFreshness(nowMs); }
    RidUtcEvidenceInfo evidence(uint32_t nowMs) const
    {
        const auto result = adapter.utcEvidence(nowMs);
        quality(result);
        return result;
    }
    void synchronize()
    {
        system(UTC, 1000, 1000);
        system(UTC + 1000000, 2000, 2000);
        system(UTC + 2000000, 3000, 3000);
        CHECK(evidence(3000).usableForClockConsistency);
    }
};

void initialAndProgression()
{
    Pipeline f;
    auto e = f.evidence(0);
    CHECK(e.state == RidUtcEvidenceState::UNAVAILABLE);
    CHECK(!e.systemTimeObserved && !e.utcReferenceValid && !e.receptionTimeValid);
    CHECK(!e.receptionAgeAvailable && !e.usableForClockConsistency);
    f.position(0, 0);
    e = f.evidence(0);
    CHECK(e.positionTimeObserved && e.positionReceptionTimeValid);
    CHECK(e.positionBootMs == 0 && e.positionReceivedMs == 0 && !e.systemTimeObserved);
    f.system(0, 0, 0);
    e = f.evidence(0);
    CHECK(e.state == RidUtcEvidenceState::UNAVAILABLE);
    CHECK(e.issue == RidUtcEvidenceIssue::UTC_UNAVAILABLE);
    CHECK(e.systemTimeObserved && !e.utcReferenceValid && e.receptionTimeValid);
    CHECK(e.receptionAgeAvailable && e.receptionAgeMs == 0);

    f.system(UTC, 0, 0);
    e = f.evidence(0);
    CHECK(e.state == RidUtcEvidenceState::OBSERVED && e.consistentObservations == 1);
    CHECK(e.utcReferenceValid && e.receptionTimeValid && !e.mutuallyConsistent);
    CHECK(e.referenceBootMs == 0 && e.referenceReceivedMs == 0);
    CHECK(e.referenceUtcUs == UTC && !e.usableForClockConsistency);
    f.system(UTC + 1000000, 1000, 1000);
    e = f.evidence(1000);
    CHECK(e.state == RidUtcEvidenceState::OBSERVED && e.consistentObservations == 2);
    CHECK(e.mutuallyConsistent && !e.usableForClockConsistency);
    f.system(UTC + 2000000, 2000, 2000);
    e = f.evidence(2025);
    CHECK(e.state == RidUtcEvidenceState::CONSISTENT && e.consistentObservations == 3);
    CHECK(e.usableForClockConsistency && e.receptionAgeMs == 25);
    CHECK(e.referenceUtcUs == UTC + 2000000); // No local-now substitution.
    CHECK(!e.clockDiscontinuityDetected);
    // A GPS fix would not establish the provenance of the sender's master UTC.
    mavlink_gps_raw_int_t gps = {};
    gps.fix_type = GPS_FIX_TYPE_RTK_FIXED;
    gps.time_usec = UTC + 2000000;
    mavlink_message_t message;
    mavlink_msg_gps_raw_int_encode(1, 1, &message, &gps);
    f.receive(message, 2026);
    CHECK(f.evidence(2026).sourceQuality == RidUtcSourceQuality::UNVERIFIED);
    std::puts("PASS unavailable UTC, explicit zero boot/RX validity, first observation and consistent sequence");
}

void discontinuitiesAndRecovery()
{
    {
        Pipeline f; f.synchronize();
        const uint64_t changed = UTC + 1999999; // Even a 1 us backwards UTC step is rejected.
        f.system(changed, 4000, 4000);
        auto e = f.evidence(4000);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && e.clockDiscontinuityDetected);
        CHECK(e.issue == RidUtcEvidenceIssue::UTC_BACKWARD && !e.usableForClockConsistency);
        f.system(changed + 1000000, 5000, 5000);
        e = f.evidence(5000);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && e.consistentObservations == 2);
        f.system(changed + 2000000, 6000, 6000);
        e = f.evidence(6000);
        CHECK(e.usableForClockConsistency && !e.clockDiscontinuityDetected);
        CHECK(e.referenceUtcUs == changed + 2000000 && e.referenceBootMs == 6000);
    }
    {
        Pipeline f; f.synchronize();
        f.system(UTC + UINT64_C(3600000000), 4000, 4000);
        const auto e = f.evidence(4000);
        CHECK(e.issue == RidUtcEvidenceIssue::UTC_BOOT_DELTA_MISMATCH);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && !e.usableForClockConsistency);
    }
    {
        Pipeline f; f.synchronize();
        f.system(UTC + 3000000, 4500, 4000);
        CHECK(f.evidence(4000).issue == RidUtcEvidenceIssue::UTC_BOOT_DELTA_MISMATCH);
    }
    {
        Pipeline f; f.synchronize();
        f.system(UTC + UINT64_C(3602000000), 3603000, 4000);
        CHECK(f.evidence(4000).issue == RidUtcEvidenceIssue::BOOT_RECEPTION_DELTA_MISMATCH);
    }
    {
        Pipeline f; f.synchronize();
        f.system(UTC + 1000000, 2000, 4000); // A reordered original pair.
        CHECK(f.evidence(4000).issue == RidUtcEvidenceIssue::UTC_BACKWARD);
        CHECK(!f.evidence(4000).usableForClockConsistency);
    }
    {
        Pipeline f; f.synchronize();
        f.system(UTC + 3000000, 4000, 2999); // Future/out-of-order reception metadata.
        const auto e = f.evidence(3000);
        CHECK(e.issue == RidUtcEvidenceIssue::RECEPTION_TIME_ORDER);
        CHECK(!e.receptionTimeValid && !e.usableForClockConsistency);
        f.system(UTC + 4000000, 5000, 4000);
        f.system(UTC + 5000000, 6000, 5000);
        f.system(UTC + 6000000, 7000, 6000);
        CHECK(f.evidence(6000).usableForClockConsistency);
    }
    {
        Pipeline f;
        f.system(UTC, 1000, 1000);
        f.system(UTC + 1000000, 2000, 2450);
        f.system(UTC + 2000000, 3000, 2900);
        CHECK(f.evidence(2900).usableForClockConsistency); // Ordinary delivery jitter.
    }
    std::puts("PASS backwards/forwards UTC, boot progression, reordering, jitter and quarantined recovery");
}

void stalenessAndIsolation()
{
    Pipeline f; f.synchronize();
    CHECK(f.evidence(7999).usableForClockConsistency);
    auto e = f.evidence(8000); // snapshot checks age even without updateFreshness().
    CHECK(e.state == RidUtcEvidenceState::STALE && !e.usableForClockConsistency);
    CHECK(e.receptionAgeAvailable && e.receptionAgeMs == 5000);
    f.tick(8000);
    CHECK(f.evidence(8000).consistentObservations == 0);
    f.unrelated(8001);
    f.position(8001, 8001);
    f.tick(8001);
    e = f.evidence(8001);
    CHECK(e.state == RidUtcEvidenceState::STALE);
    CHECK(e.referenceReceivedMs == 3000 && e.referenceUtcUs == UTC + 2000000);
    CHECK(e.positionReceivedMs == 8001 && e.positionBootMs == 8001);
    CHECK(f.state.positionValid && !f.state.locationTimestampValid);

    f.system(UTC + 2000000, 3000, 8002); // Replayed cached reference after expiry.
    e = f.evidence(8002);
    CHECK(e.state == RidUtcEvidenceState::STALE && e.referenceReceivedMs == 3000);
    f.system(UTC + 8000000, 9000, 9000);
    e = f.evidence(9000);
    CHECK(e.state == RidUtcEvidenceState::OBSERVED && e.consistentObservations == 1);
    CHECK(!e.usableForClockConsistency);
    f.system(UTC + 9000000, 10000, 10000);
    f.system(UTC + 10000000, 11000, 11000);
    CHECK(f.evidence(11000).usableForClockConsistency);

    Pipeline duplicate; duplicate.synchronize();
    duplicate.system(UTC + 2000000, 3000, 7000);
    CHECK(duplicate.evidence(7000).referenceReceivedMs == 3000);
    CHECK(duplicate.evidence(7000).consistentObservations == 3);
    CHECK(!duplicate.evidence(8000).usableForClockConsistency);
    // Loss-of-telemetry expiration stays latched through a full local tick cycle.
    f.tick(16000);
    f.tick(UINT32_C(0x70000000));
    f.tick(UINT32_C(0xe0000000));
    f.tick(11000);
    e = f.evidence(11000);
    CHECK(e.state == RidUtcEvidenceState::STALE && !e.usableForClockConsistency);
    CHECK(!e.receptionAgeAvailable);
    std::puts("PASS exact 5000 ms expiry, telemetry loss, replay suppression and unrelated-message isolation");
}

void missingTimingAndBoundaries()
{
    RidUtcEvidence missing;
    missing.observeSystemTime(UTC, 0, 0, false);
    auto e = missing.snapshot(0); quality(e);
    CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS);
    CHECK(e.issue == RidUtcEvidenceIssue::MISSING_RECEPTION_TIME);
    CHECK(e.utcReferenceValid && !e.receptionTimeValid && !e.receptionAgeAvailable);
    missing.observePosition(0, 0, false);
    CHECK(!missing.snapshot(0).positionReceptionTimeValid);
    missing.observeSystemTime(UTC, 0, 0, true);
    missing.observeSystemTime(UTC + 1000000, 1000, 1000, true);
    CHECK(!missing.snapshot(1000).usableForClockConsistency);
    missing.observeSystemTime(UTC + 2000000, 2000, 2000, true);
    CHECK(missing.snapshot(2000).usableForClockConsistency);

    RidUtcEvidencePolicy p;
    p.maxReceptionAgeMs = 1000;
    p.utcBootToleranceUs = 2000;
    p.bootReceptionToleranceMs = 30;
    p.requiredObservations = 2;
    for (int error = -2001; error <= 2001; ++error)
    {
        RidUtcEvidence m(p);
        m.observeSystemTime(UTC, 0, 0, true);
        const uint64_t second = error < 0 ? UTC + 100000 - uint64_t(-error)
                                         : UTC + 100000 + uint64_t(error);
        m.observeSystemTime(second, 100, 100, true);
        e = m.snapshot(100); quality(e);
        CHECK(e.usableForClockConsistency == (error >= -2000 && error <= 2000));
    }
    for (uint32_t rx = 69; rx <= 131; ++rx)
    {
        RidUtcEvidence m(p);
        m.observeSystemTime(UTC, 0, 0, true);
        m.observeSystemTime(UTC + 100000, 100, rx, true);
        e = m.snapshot(rx); quality(e);
        CHECK(e.usableForClockConsistency == (rx >= 70 && rx <= 130));
    }
    RidUtcEvidence exact(p);
    exact.observeSystemTime(UTC, 0, 0, true);
    exact.observeSystemTime(UTC + 100000, 100, 100, true);
    CHECK(exact.snapshot(1099).usableForClockConsistency);
    CHECK(!exact.snapshot(1100).usableForClockConsistency);
    CHECK(exact.snapshot(99).state == RidUtcEvidenceState::AMBIGUOUS);
    CHECK(!exact.snapshot(99).receptionAgeAvailable); // Future reference is not fresh.
    CHECK(!exact.snapshot(99).usableForClockConsistency);
    exact.update(800);
    CHECK(exact.snapshot(799).state == RidUtcEvidenceState::AMBIGUOUS);
    CHECK(!exact.snapshot(799).usableForClockConsistency);

    RidUtcEvidence duplicate;
    duplicate.observeSystemTime(UTC, 0, 0, true);
    duplicate.observeSystemTime(UTC, 0, 1000, true);
    CHECK(duplicate.snapshot(1000).consistentObservations == 1);
    CHECK(duplicate.snapshot(1000).referenceReceivedMs == 0);
    CHECK(!duplicate.snapshot(1000).usableForClockConsistency);
    duplicate.observeSystemTime(UTC, 1, 1001, true);
    CHECK(duplicate.snapshot(1001).issue == RidUtcEvidenceIssue::UTC_BOOT_DELTA_MISMATCH);
    RidUtcEvidence sameBoot;
    sameBoot.observeSystemTime(UTC, 0, 0, true);
    sameBoot.observeSystemTime(UTC + 1, 0, 1, true);
    CHECK(sameBoot.snapshot(1).issue == RidUtcEvidenceIssue::UTC_BOOT_DELTA_MISMATCH);

    RidUtcEvidencePolicy saturationPolicy;
    saturationPolicy.requiredObservations = 255;
    RidUtcEvidence saturation(saturationPolicy);
    for (uint32_t i = 0; i < 300; ++i)
    {
        saturation.observeSystemTime(UTC + uint64_t(i) * 100000, i * 100, i * 100, true);
        const auto s = saturation.snapshot(i * 100); quality(s);
        CHECK(s.consistentObservations == (i < 255 ? i + 1 : 255));
        CHECK(s.usableForClockConsistency == (i >= 254));
    }

    const uint64_t extremes[] = {1, UINT64_C(1546300799999999),
        UINT64_C(3693784448000000), UINT64_C(0x8000000000000000),
        std::numeric_limits<uint64_t>::max()};
    for (uint64_t utc : extremes)
    {
        RidUtcEvidence m;
        m.observeSystemTime(utc, UINT32_MAX, 0, true);
        e = m.snapshot(0); quality(e);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && !e.utcReferenceValid);
        CHECK(e.issue == RidUtcEvidenceIssue::UTC_OUT_OF_RANGE && !e.usableForClockConsistency);
        CHECK(e.referenceUtcUs == utc); // Keep rejected raw evidence for diagnosis.
    }
    const uint64_t endpoints[] = {UINT64_C(1546300800000000), UINT64_C(3693784447999999)};
    for (uint64_t utc : endpoints)
    {
        RidUtcEvidence m;
        m.observeSystemTime(utc, 0, 0, true);
        CHECK(m.snapshot(0).utcReferenceValid);
        CHECK(m.snapshot(0).state == RidUtcEvidenceState::OBSERVED);
    }
    // Half-range boot advances cannot silently narrow or multiply into validity.
    RidUtcEvidence hugeBoot;
    hugeBoot.observeSystemTime(UTC, 0, 0, true);
    hugeBoot.observeSystemTime(UTC + 1000000, UINT32_C(0x80000000), 1000, true);
    CHECK(!hugeBoot.snapshot(1000).usableForClockConsistency);
    CHECK(hugeBoot.snapshot(1000).issue == RidUtcEvidenceIssue::BOOT_BACKWARD_OR_REBOOT);

    for (unsigned kind = 0; kind < 5; ++kind)
    {
        RidUtcEvidencePolicy invalid;
        if (kind == 0) invalid.maxReceptionAgeMs = 0;
        if (kind == 1) invalid.maxReceptionAgeMs = UINT32_C(0x80000000);
        if (kind == 2) invalid.requiredObservations = 1;
        if (kind == 3) invalid.bootReceptionToleranceMs = UINT32_MAX;
        if (kind == 4) invalid.utcBootToleranceUs = UINT64_MAX;
        RidUtcEvidence m(invalid);
        m.observeSystemTime(UTC, 0, 0, true);
        e = m.snapshot(0); quality(e);
        CHECK(!e.policyValid && e.issue == RidUtcEvidenceIssue::INVALID_POLICY);
        CHECK(!e.usableForClockConsistency);
    }
    std::puts("PASS missing timing, exact tolerance/freshness boundaries, future ticks and 64-bit arithmetic limits");
}

void rolloverAndReboot()
{
    {
        Pipeline f;
        f.system(UTC, 1000, UINT32_MAX - 500);
        f.system(UTC + 1000000, 2000, 499);
        f.system(UTC + 2000000, 3000, 1499);
        auto e = f.evidence(1500);
        CHECK(e.usableForClockConsistency && e.receptionAgeMs == 1);
        f.position(3001, 1500);
        CHECK(f.evidence(1500).positionReceptionTimeValid);
        CHECK(!f.evidence(1498).usableForClockConsistency);
    }
    {
        Pipeline f;
        f.system(UTC, UINT32_MAX - 2500, 1000);
        f.system(UTC + 1000000, UINT32_MAX - 1500, 2000);
        f.system(UTC + 2000000, UINT32_MAX - 500, 3000);
        CHECK(f.evidence(3000).usableForClockConsistency);
        // L2-B refuses the unresolved raw counter boundary. The independent
        // observer still reports the actual fields, without certifying rollover.
        f.position(499, 4000);
        CHECK(!f.state.locationTimestampValid && !f.state.positionValid);
        CHECK(f.adapter.locationApplicability().reception == RidGpiReception::CLOCK_UNRESOLVED);
        auto e = f.evidence(4000);
        CHECK(e.referenceBootMs == UINT32_MAX - 500 && e.positionBootMs == 499);
        CHECK(e.referenceUtcUs == UTC + 2000000); // Retain pair, never reuse offset.
        f.system(UTC + 3000000, 499, 4000); // Actual arithmetic rollover in fixture.
        e = f.evidence(4000);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && !e.usableForClockConsistency);
        CHECK(e.rolloverConsistentWithObservations && !e.rebootSuspected);
        CHECK(e.issue == RidUtcEvidenceIssue::ROLLOVER_OR_REBOOT);
        f.system(UTC + 4000000, 1499, 5000);
        CHECK(!f.evidence(5000).usableForClockConsistency);
        f.system(UTC + 5000000, 2499, 6000);
        e = f.evidence(6000);
        CHECK(e.usableForClockConsistency && !e.rolloverConsistentWithObservations);
        CHECK(e.referenceUtcUs == UTC + 5000000 && e.referenceBootMs == 2499);
        f.position(2499, 6000);
        CHECK(f.state.locationTimestampUtcUs == UTC + 5000000);
    }
    {
        Pipeline f; f.synchronize();
        f.system(UTC + 3000000, 10, 4000);
        auto e = f.evidence(4000);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && e.rebootSuspected);
        CHECK(e.issue == RidUtcEvidenceIssue::BOOT_BACKWARD_OR_REBOOT);
        CHECK(!e.rolloverConsistentWithObservations && !e.usableForClockConsistency);
        f.system(UTC + 4000000, 1010, 5000);
        f.system(UTC + 5000000, 2010, 6000);
        CHECK(f.evidence(6000).usableForClockConsistency);
    }
    {
        RidUtcEvidence ambiguous;
        ambiguous.observeSystemTime(UTC, UINT32_MAX - 10, 1000, true);
        ambiguous.observeSystemTime(UTC + 1000000, 20, 2000, true);
        const auto e = ambiguous.snapshot(2000); quality(e);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && !e.usableForClockConsistency);
        CHECK(!e.rolloverConsistentWithObservations && e.rebootSuspected);
    }
    std::puts("PASS local tick rollover, quarantined FC rollover/reboot ambiguity and reseeding without boot offsets");
}

void locationPreservationAndMalformedFrames()
{
    Pipeline f;
    f.system(UTC, 1000, 1000);
    f.position(1500, 1001);
    CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 500000);
    CHECK(!f.evidence(1001).usableForClockConsistency); // Production accepts first pair, observer does not.
    f.system(UTC + 60000000, 2000, 2000);
    f.position(2500, 2001);
    CHECK(!f.state.locationTimestampValid && f.state.locationTimestampUtcUs == 0);
    CHECK(f.evidence(2001).state == RidUtcEvidenceState::AMBIGUOUS);
    CHECK(!f.evidence(2001).usableForClockConsistency);
    f.position(6000, 6999); f.tick(6999);
    CHECK(f.state.positionValid && !f.state.locationTimestampValid);
    f.position(6001, 7000); f.tick(7000);
    CHECK(f.state.positionValid && !f.state.locationTimestampValid); // Existing 5000 ms holdover unchanged.
    f.system(UTC + 66000000, 8000, 8000);
    f.system(UTC + 67000000, 9000, 9000);
    CHECK(!f.state.locationTimestampValid && !f.evidence(9000).usableForClockConsistency);
    f.system(UTC + 68000000, 10000, 10000);
    CHECK(f.evidence(10000).usableForClockConsistency && !f.state.locationTimestampValid);
    f.position(6001, 10001); f.tick(10001);
    CHECK(!f.state.locationTimestampValid); // Recovery cannot backfill the cached quarantined GPI.
    f.position(10002, 10002); f.tick(10002);
    CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 68002000);

    Pipeline corrupted; corrupted.synchronize();
    corrupted.system(UTC + 3000000, 4000, 4000, true);
    const auto e = corrupted.evidence(4000);
    CHECK(e.referenceUtcUs == UTC + 2000000 && e.referenceReceivedMs == 3000);
    CHECK(e.consistentObservations == 3);
    CHECK(!corrupted.evidence(8000).usableForClockConsistency);
    std::puts("PASS actual parser CRC rejection, immediate Location UTC quarantine and coherent recovery without cached-GPI backfill");
}
} // namespace

int main()
{
    initialAndProgression();
    discontinuitiesAndRecovery();
    stalenessAndIsolation();
    missingTimingAndBoundaries();
    rolloverAndReboot();
    locationPreservationAndMalformedFrames();
    std::printf("UTC evidence: %u assertions, %u parsed MAVLink frames, %u failures\n",
                assertions, parsedFrames, failures);
    std::puts("UTC source quality = UNVERIFIED; internal clock consistency is not UTC accuracy.");
    return failures ? 1 : 0;
}
