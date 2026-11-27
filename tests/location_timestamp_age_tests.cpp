#include "MavlinkAdapter.h"
#include "RidGpiApplicability.h"
#include "RidLocationAgeMonitor.h"
#include "RidLocationMapper.h"
#include "RidLocationEncoder.h"

#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace
{
constexpr uint64_t UTC = UINT64_C(1700000000000000);
unsigned checks = 0, unexpectedFailures = 0, safetyFailures = 0, frames = 0;

void check(bool passed, const char* expectation, int line)
{
    ++checks;
    if (!passed)
    {
        ++unexpectedFailures;
        std::printf("UNEXPECTED FAIL line %d: %s\n", line, expectation);
    }
}
#define CHECK(value) check((value), #value, __LINE__)

// These are real failing assertions, not xfails. The suite exits nonzero while
// any safety requirement fails. A later production fix may make them pass.
void safe(bool passed, const char* defect, const char* expectation)
{
    ++checks;
    if (!passed)
    {
        ++safetyFailures;
        std::printf("KNOWN-DEFECT FAIL [%s]: %s\n", defect, expectation);
    }
}

void begin(const char* name, const char* expectation)
{
    std::printf("\nCASE %s\nSAFE EXPECTATION: %s\n", name, expectation);
}

struct Pipeline
{
    DroneStateV1 state;
    MavlinkAdapter adapter;
    RidLocationAgeMonitor monitor;
    mavlink_message_t parserBuffer = {};
    mavlink_status_t parserStatus = {};
    unsigned receivedFrames = 0;
    uint32_t liveSystemBootMs = 0, liveSystemRxMs = 0;

    Pipeline() : adapter(state) {}

    void receive(const mavlink_message_t& message, uint32_t rx)
    {
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const auto length = mavlink_msg_to_send_buffer(bytes, &message);
        unsigned accepted = 0;
        for (unsigned i = 0; i < length; ++i)
        {
            mavlink_message_t parsed;
            mavlink_status_t status;
            if (mavlink_frame_char_buffer(&parserBuffer, &parserStatus, bytes[i], &parsed, &status)
                != MAVLINK_FRAMING_OK) continue;
            CHECK(parsed.sysid == message.sysid && parsed.compid == message.compid);
            adapter.handleMessage(parsed, rx);
            // Same order and original fields as main.cpp, no model substituted
            // for either the adapter or the production age monitor.
            if (parsed.msgid == MAVLINK_MSG_ID_SYSTEM_TIME)
            {
                liveSystemBootMs = mavlink_msg_system_time_get_time_boot_ms(&parsed);
                liveSystemRxMs = rx;
                monitor.observeSystemTime(liveSystemBootMs, rx);
            }
            else if (parsed.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
                monitor.observePosition(adapter.locationApplicability());
            ++accepted; ++receivedFrames; ++frames;
        }
        CHECK(accepted == 1);
    }

    void system(uint64_t utc, uint32_t boot, uint32_t rx)
    {
        mavlink_system_time_t value = {};
        value.time_unix_usec = utc; value.time_boot_ms = boot;
        mavlink_message_t message;
        mavlink_msg_system_time_encode(1, 1, &message, &value);
        receive(message, rx);
    }

    void position(uint32_t boot, uint32_t rx, int32_t latitude = -353633513,
                  int16_t northSpeed = 300, uint8_t systemId = 1, uint8_t componentId = 1)
    {
        mavlink_global_position_int_t value = {};
        value.time_boot_ms = boot; value.lat = latitude; value.lon = 1491652409;
        value.alt = 587000; value.vx = northSpeed; value.vy = 400; value.vz = -150;
        mavlink_message_t message;
        mavlink_msg_global_position_int_encode(systemId, componentId, &message, &value);
        receive(message, rx);
    }

    void synchronize()
    {
        system(UTC, 1000, 1000);
        system(UTC + 1000000, 2000, 2000);
        system(UTC + 2000000, 3000, 3000);
        CHECK(adapter.utcEvidence(3000).state == RidUtcEvidenceState::CONSISTENT);
    }

    RidLocationAgeInfo tick(uint32_t now)
    {
        adapter.updateFreshness(now);
        const auto evidence = adapter.utcEvidence(now);
        CHECK(evidence.sourceQuality == RidUtcSourceQuality::UNVERIFIED);
        return monitor.snapshot(now);
    }
};

uint16_t wireTimestamp(const DroneStateV1& state)
{
    uint8_t packet[25];
    RidLocationEncoder().encode(RidLocationMapper().map(state), packet);
    CHECK(packet[0] == 0x12 && packet[24] == 0 && (packet[23] & 0xf0) == 0);
    return uint16_t(packet[21]) | uint16_t(packet[22]) << 8;
}

void observe(const Pipeline& f, const RidLocationAgeInfo& age, uint32_t now)
{
    const auto input = f.adapter.locationApplicability();
    const auto e = f.adapter.utcEvidence(now);
    std::printf("OBSERVED now=%u boot=%u first_rx=%u latest_rx=%u rx_age=%u loc_anchor_boot=%u loc_anchor_rx=%u "
                "guard_anchor_boot=%u guard_anchor_rx=%u guard_anchor_age=%u "
                "utc_valid=%s utc_us=%llu estimate=", now, input.bootMs, input.receivedMs,
                input.latestReceivedMs, age.receiveAgeMs, input.anchor.bootMs, input.anchor.receivedMs,
                f.liveSystemBootMs, f.liveSystemRxMs, age.anchorAgeMs,
                f.state.locationTimestampValid ? "YES" : "NO",
                static_cast<unsigned long long>(f.state.locationTimestampUtcUs));
    if (age.timestampAgeAvailable) std::printf("%u", age.timestampAgeEstimateMs);
    else std::printf("NA");
    std::printf(" blocked=%s ambiguous=%s stale=%s evidence_state=%u issue=%u quality=UNVERIFIED\n",
                age.gpiSuppressed ? "YES" : "NO", age.clockAmbiguous ? "YES" : "NO",
                age.timestampStale ? "YES" : "NO", unsigned(e.state), unsigned(e.issue));
}

void normal()
{
    begin("normal", "A coherent anchor reconstructs the GPI event exactly; ageing never changes its UTC.");
    Pipeline f; f.synchronize(); f.position(3500, 3520);
    auto age = f.tick(3600); observe(f, age, 3600);
    CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 2500000);
    CHECK(age.receiveAgeMs == 80 && age.timestampAgeAvailable && age.timestampAgeEstimateMs == 100);
    CHECK(!age.clockAmbiguous && !age.gpiSuppressed);
    const auto input = f.adapter.locationApplicability();
    CHECK(input.observed && input.positionAccepted && input.utcValid);
    CHECK(input.systemId == 1 && input.componentId == 1 && input.receivedMs == 3520);
    CHECK(input.anchor.available && input.anchor.valid && input.anchor.bootMs == 3000);
    CHECK(input.anchor.utcUs == UTC + 2000000 && input.anchor.receivedMs == 3000);
    CHECK(wireTimestamp(f.state) == ((UTC + 2500000) % UINT64_C(3600000000) + 50000) / 100000);
    // Independent integer codes / little-endian golden vector for this normal
    // MAVLink fixture, including the original 0.1-second timestamp rounding.
    const uint8_t expected[25] = {
        0x12, 0x00, 0x35, 0x14, 0x03, 0x17, 0xfb, 0xeb, 0xea, 0x39, 0xcf, 0xe8, 0x58,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x59, 0x1f, 0x00, 0x00
    };
    uint8_t packet[25];
    RidLocationEncoder().encode(RidLocationMapper().map(f.state), packet);
    CHECK(std::memcmp(packet, expected, sizeof(expected)) == 0);
    age = f.tick(3700);
    CHECK(age.receiveAgeMs == 180 && age.timestampAgeEstimateMs == 200);
    CHECK(f.state.locationTimestampUtcUs == input.utcUs);
}

void negative21()
{
    begin("negative-21", "Characterize the existing conservative negative-estimate policy, not a UTC arithmetic defect or a GNSS-age proof.");
    constexpr uint64_t anchor = UINT64_C(1794237539328802);
    constexpr uint32_t boot = 11484491;
    Pipeline f;
    f.system(anchor - 2000000, boot - 2000, 96795);
    f.system(anchor - 1000000, boot - 1000, 97795);
    f.system(anchor, boot, 98795);
    f.position(boot + 501, 99275);
    const unsigned received = f.receivedFrames;
    const auto original = f.adapter.locationApplicability();
    CHECK(original.utcUs == UINT64_C(1794237539829802));
    auto age = f.tick(99275); observe(f, age, 99275);
    std::puts("MODEL OPERANDS: boot_delta=501 rx_delta=480 initial_estimate=-21 ms");
    CHECK(age.clockAmbiguous && age.gpiSuppressed && !age.timestampAgeAvailable && !age.timestampStale);
    const auto blocked = RidLocationAgeMonitor::forAdvertising(f.state, age);
    CHECK(!blocked.positionValid && !blocked.locationTimestampValid && wireTimestamp(blocked) == 65535);
    age = f.tick(99295); CHECK(age.clockAmbiguous && !age.timestampAgeAvailable);
    age = f.tick(99296); observe(f, age, 99296);
    CHECK(!age.gpiSuppressed && age.timestampAgeAvailable && age.timestampAgeEstimateMs == 0);
    age = f.tick(99309); observe(f, age, 99309);
    CHECK(age.receiveAgeMs == 34 && age.timestampAgeEstimateMs == 13 && !age.gpiSuppressed);
    CHECK(f.receivedFrames == received && f.state.locationTimestampUtcUs == original.utcUs);
    CHECK(f.adapter.locationApplicability().anchor == original.anchor);
}

void negative40()
{
    begin("negative-40", "Characterize the same 40 ms differential-delay relationship with unchanged telemetry and unchanged thresholds.");
    Pipeline f;
    f.system(UTC, 2988492, 76728);
    f.system(UTC + 1000000, 2989492, 77728);
    f.system(UTC + 2000000, 2990492, 78728);
    f.position(2991492, 79688);
    const unsigned received = f.receivedFrames;
    auto age = f.tick(79688); observe(f, age, 79688);
    std::puts("MODEL OPERANDS: boot_delta=1000 rx_delta=960 initial_estimate=-40 ms");
    CHECK(age.clockAmbiguous && !age.timestampAgeAvailable && !age.timestampStale);
    age = f.tick(79727); CHECK(age.clockAmbiguous);
    age = f.tick(79728); observe(f, age, 79728);
    CHECK(!age.gpiSuppressed && age.timestampAgeAvailable && age.timestampAgeEstimateMs == 0);
    CHECK(f.receivedFrames == received);
    // A later same-boot SYSTEM_TIME is real new evidence, not required for the
    // release above. It changes the age estimate's live anchor, not cached UTC.
    const auto original = f.adapter.locationApplicability();
    f.system(UTC + 3000000, 2991492, 79728);
    age = f.tick(79844); observe(f, age, 79844);
    CHECK(age.receiveAgeMs == 156 && age.timestampAgeEstimateMs == 116);
    CHECK(f.adapter.locationApplicability().anchor == original.anchor);
    CHECK(f.state.locationTimestampUtcUs == original.utcUs);
}

void duplicateNoAnchor()
{
    begin("duplicate-no-anchor", "Repeated receipt cannot make a sample younger than its first known reception, even without UTC.");
    Pipeline f; f.position(1000, 1000);
    const uint32_t firstRx = f.adapter.locationApplicability().receivedMs;
    f.position(1000, 1999);
    const auto age = f.tick(2001); observe(f, age, 2001);
    CHECK(!f.state.locationTimestampValid && wireTimestamp(f.state) == 65535);
    std::printf("ORIGINAL reception age=%u ms; guard source-event age=%u ms\n", 2001 - firstRx, age.receiveAgeMs);
    const auto outgoing = RidLocationAgeMonitor::forAdvertising(f.state, age);
    safe(!outgoing.positionValid, "DUPLICATE_AGE", "Original sample is 1001 ms old: duplicate reception must not keep outgoing position valid.");
}

void duplicateAdvancingAnchor()
{
    begin("duplicate-advancing-anchor", "An advancing valid FC clock must still suppress a repeated old GPI; last-RX freshness is not sufficient.");
    Pipeline f; f.synchronize(); f.position(3000, 3000);
    f.system(UTC + 3000000, 4000, 4000); f.position(3000, 4000);
    const auto age = f.tick(4001); observe(f, age, 4001);
    CHECK(age.receiveAgeMs == 1001 && age.timestampAgeEstimateMs == 1001 && age.timestampStale);
    const auto outgoing = RidLocationAgeMonitor::forAdvertising(f.state, age);
    CHECK(!outgoing.positionValid && !outgoing.locationTimestampValid);
    f.position(3000, 5001);
    CHECK(f.tick(5001).gpiSuppressed); // Existing stale latch must remain intact.
    f.position(3001, 10002);
    CHECK(f.tick(10002).gpiSuppressed); // A new but still-old tag cannot erase known staleness after anchor expiry.
}

void duplicateBoth()
{
    begin("duplicate-both", "Replayed SYSTEM_TIME and GPI must not renew either original synchronization evidence or sample age.");
    Pipeline f; f.system(UTC, 1000, 1000); f.position(1000, 1000);
    for (uint32_t now = 1900; now <= 6400; now += 900)
    { f.system(UTC, 1000, now); f.position(1000, now); f.tick(now); }
    const auto age = f.tick(6401); observe(f, age, 6401);
    const auto evidence = f.adapter.utcEvidence(6401);
    CHECK(evidence.state == RidUtcEvidenceState::STALE && evidence.referenceReceivedMs == 1000);
    const auto outgoing = RidLocationAgeMonitor::forAdvertising(f.state, age);
    safe(!outgoing.positionValid, "DUPLICATE_AGE", "Original GPI is 5401 ms old despite continuously fresh duplicate receipts.");
    safe(!outgoing.locationTimestampValid, "DUPLICATE_SYNC", "Exact SYSTEM_TIME replays must not keep the original synchronization/sample eligible indefinitely.");
}

void anchorRetiming()
{
    begin("anchor-retiming", "A later anchor must not make an existing event younger, and its duplicate must retain original UTC or be invalidated.");
    constexpr uint64_t oldUtc = UINT64_C(1794237539328802), newUtc = UINT64_C(1794237539829435);
    constexpr uint32_t boot = 11484491;
    Pipeline f;
    f.system(oldUtc - 2000000, boot - 2000, 96795);
    f.system(oldUtc - 1000000, boot - 1000, 97795);
    f.system(oldUtc, boot, 98795); f.position(boot + 501, 99275);
    const auto original = f.adapter.locationApplicability();
    const auto before = f.tick(99309); observe(f, before, 99309);
    f.system(newUtc, boot + 501, 99309);
    const auto after = f.tick(99309); observe(f, after, 99309);
    CHECK(f.adapter.utcEvidence(99309).state == RidUtcEvidenceState::CONSISTENT);
    CHECK(f.adapter.locationApplicability().anchor == original.anchor);
    CHECK(f.state.locationTimestampUtcUs == original.utcUs); // SYSTEM_TIME alone does not retime cached UTC.
    safe(after.gpiSuppressed ||
         (before.timestampAgeAvailable && after.timestampAgeAvailable &&
          after.timestampAgeEstimateMs >= before.timestampAgeEstimateMs),
         "ANCHOR_AGE_RENEWAL", "A new live anchor alone must not reduce the age used to screen the same original event (13 ms -> 0 ms today).");
    f.position(boot + 501, 99320);
    const auto duplicateAge = f.tick(99320); observe(f, duplicateAge, 99320);
    std::printf("ORIGINAL UTC=%llu duplicate UTC=%llu (recorded offset difference=-367 us)\n",
                static_cast<unsigned long long>(original.utcUs),
                static_cast<unsigned long long>(f.state.locationTimestampUtcUs));
    safe(!f.state.locationTimestampValid || f.state.locationTimestampUtcUs == original.utcUs,
         "DUPLICATE_RETIMING", "The same boot-tagged GPI must retain its original UTC or become invalid, not be assigned the newer anchor UTC.");
}

void fcRollover()
{
    begin("fc-rollover", "A 32 ms FC rollover must reconstruct UTC +32 ms correctly or quarantine ambiguity; never subtract 49.7 days.");
    const uint32_t anchorBoot = UINT32_MAX - 15;
    Pipeline f;
    f.system(UTC - 2000000, anchorBoot - 2000, 1000);
    f.system(UTC - 1000000, anchorBoot - 1000, 2000);
    f.system(UTC, anchorBoot, 3000); f.position(16, 3032);
    auto age = f.tick(3032); observe(f, age, 3032);
    const uint64_t correct = UTC + 32000;
    std::printf("ORACLE UTC=%llu actual UTC=%llu; expected continuation is only +32 ms\n",
                static_cast<unsigned long long>(correct),
                static_cast<unsigned long long>(f.state.locationTimestampUtcUs));
    safe(!f.state.locationTimestampValid || f.state.locationTimestampUtcUs == correct,
         "FC_ROLLOVER_UTC", "A valid reconstructed timestamp must equal the independent +32 ms oracle; invalid/quarantined is also safe.");
    // Three pre-boundary anchors do not prove rollover instead of a reboot at
    // this boundary. No post-boundary SYSTEM_TIME exists yet; do not guess UTC.
    CHECK(!f.state.locationTimestampValid && !f.state.positionValid);
    CHECK(f.adapter.locationApplicability().reception == RidGpiReception::CLOCK_UNRESOLVED);
    CHECK(!f.adapter.locationApplicability().observed);
    // Once a crossed SYSTEM_TIME pair arrives, the independent evidence module
    // explicitly identifies ambiguity; Location must not ignore that quarantine.
    f.system(UTC + 1000000, 984, 4000); f.position(994, 4010);
    age = f.tick(4010); observe(f, age, 4010);
    const auto e = f.adapter.utcEvidence(4010);
    CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && e.rolloverConsistentWithObservations);
    safe(!RidLocationAgeMonitor::forAdvertising(f.state, age).locationTimestampValid,
         "CLOCK_QUARANTINE", "Unresolved rollover/reboot ambiguity must not yield an eligible Location UTC timestamp.");
}

void fcReboot()
{
    begin("fc-reboot", "Reject a regressed GPI boot domain and quarantine unresolved reset evidence; later consistent recovery may restore UTC.");
    Pipeline f; f.synchronize(); f.position(3200, 3200);
    f.position(20, 3300);
    auto age = f.tick(3300); observe(f, age, 3300);
    safe(!f.state.locationTimestampValid, "OLD_BOOT_OFFSET", "A post-reset GPI must not receive a valid UTC from the pre-reset boot offset.");
    f.system(UTC + 2300000, 20, 3301);
    age = f.tick(3301); CHECK(age.clockAmbiguous);
    f.position(30, 3311);
    age = f.tick(3311); observe(f, age, 3311);
    const auto e = f.adapter.utcEvidence(3311);
    CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && e.rebootSuspected);
    safe(!RidLocationAgeMonitor::forAdvertising(f.state, age).locationTimestampValid,
         "CLOCK_QUARANTINE", "One GPI after reset must not clear UTC quarantine while independent evidence still reports reboot ambiguity.");
    f.system(UTC + 3300000, 1020, 4301);
    f.system(UTC + 4300000, 2020, 5301); f.position(2030, 5311);
    age = f.tick(5311);
    CHECK(f.adapter.utcEvidence(5311).state == RidUtcEvidenceState::CONSISTENT);
    CHECK(!age.gpiSuppressed && f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 4310000);
}

void utcJumps()
{
    begin("utc-jumps", "An unresolved forward/backward UTC discontinuity must not be advertised as a valid Location timestamp.");
    for (bool forward : {false, true})
    {
        Pipeline f; f.synchronize(); f.position(3200, 3200);
        const uint64_t nominal = UTC + 3000000;
        const uint64_t jumped = forward ? nominal + 60000000 : nominal - 60000000;
        f.system(jumped, 4000, 4000); f.position(4010, 4010);
        const auto age = f.tick(4010); observe(f, age, 4010);
        const auto e = f.adapter.utcEvidence(4010);
        CHECK(e.state == RidUtcEvidenceState::AMBIGUOUS && e.clockDiscontinuityDetected);
        safe(!RidLocationAgeMonitor::forAdvertising(f.state, age).locationTimestampValid,
             "UTC_JUMP", forward ? "Quarantine the +60-second UTC jump." : "Quarantine the -60-second UTC jump.");
    }
}

void freshnessAndLocalWrap()
{
    begin("freshness-controls", "Keep the existing 1000 ms GPI/5000 ms synchronization limits and valid uint32 ESP32 reception wrap.");
    Pipeline f; f.synchronize(); f.position(3500, 3500);
    f.tick(4499); CHECK(f.state.positionValid && f.state.locationTimestampValid);
    f.tick(4500); CHECK(!f.state.positionValid && !f.state.locationTimestampValid);
    CHECK(wireTimestamp(f.state) == 65535);
    f.position(7999, 7999); f.tick(7999); CHECK(f.state.locationTimestampValid);
    f.position(8000, 8000); f.tick(8000); CHECK(f.state.positionValid && !f.state.locationTimestampValid);
    f.system(UTC + 7000000, 8000, 8001); f.position(8001, 8002); f.tick(8002);
    CHECK(!f.state.locationTimestampValid);
    f.system(UTC + 7100000, 8100, 8101); f.position(8101, 8102); f.tick(8102);
    CHECK(!f.state.locationTimestampValid);
    f.system(UTC + 7200000, 8200, 8201); f.position(8201, 8202); f.tick(8202);
    CHECK(f.state.locationTimestampValid);
    Pipeline zero; zero.system(0, 0, 0); zero.position(0, 0); zero.tick(0);
    CHECK(zero.state.positionValid && !zero.state.locationTimestampValid && wireTimestamp(zero.state) == 65535);
    zero.system(UTC, 0, 1); zero.position(0, 1); zero.tick(1);
    CHECK(!zero.state.locationTimestampValid); // Same event cannot backfill missing UTC.
    Pipeline validZero; validZero.system(UTC, 0, 0); validZero.position(0, 0); validZero.tick(0);
    CHECK(validZero.state.locationTimestampValid && validZero.state.locationTimestampUtcUs == UTC);
    Pipeline wrap; wrap.system(UTC, 1000, UINT32_MAX - 100); wrap.position(1101, 0);
    const auto age = wrap.tick(1); observe(wrap, age, 1);
    CHECK(age.receiveAgeMs == 1 && age.timestampAgeEstimateMs == 1 && !age.clockAmbiguous);
    CHECK(wrap.state.locationTimestampValid && wrap.state.locationTimestampUtcUs == UTC + 101000);
    CHECK(wrap.adapter.locationApplicability().observed && wrap.adapter.locationApplicability().receivedMs == 0);
}

void immutableIdentityAndRecovery()
{
    begin("L1-identity-expiry", "Duplicates retain source token/first RX/UTC/anchor; only a genuinely new tag refreshes an expired event.");
    Pipeline f; f.synchronize(); f.position(3500, 3510);
    const auto first = f.adapter.locationApplicability();
    CHECK(first.observation != 0 && first.sourceGeneration != 0 && first.eventUsable);
    CHECK(first.reception == RidGpiReception::NEW_EVENT && first.receivedMs == 3510);
    f.position(3500, 3600);
    const auto duplicate = f.adapter.locationApplicability();
    CHECK(duplicate.observation == first.observation && duplicate.sourceGeneration == first.sourceGeneration);
    CHECK(duplicate.receivedMs == first.receivedMs && duplicate.latestReceivedMs == 3600);
    CHECK(duplicate.utcUs == first.utcUs && duplicate.anchor == first.anchor);
    CHECK(duplicate.reception == RidGpiReception::DUPLICATE && f.state.timeUpdatedMs == 3510);
    f.tick(4509); CHECK(f.state.positionValid);
    f.position(3500, 4510); const auto expired = f.tick(4510);
    CHECK(expired.receiveAgeMs == 1000 && expired.gpiSuppressed && !f.state.positionValid);
    f.system(UTC + 3600000, 4600, 4600); f.position(3500, 4610); f.tick(4610);
    CHECK(!f.state.positionValid && !f.state.locationTimestampValid);
    CHECK(f.adapter.locationApplicability().observation == first.observation);
    CHECK(f.adapter.locationApplicability().anchor == first.anchor);
    f.position(4700, 4700); const auto recovered = f.tick(4700);
    CHECK(f.state.positionValid && f.state.locationTimestampValid && !recovered.gpiSuppressed);
    CHECK(f.adapter.locationApplicability().observation > first.observation);
    CHECK(f.adapter.locationApplicability().receivedMs == 4700 && recovered.receiveAgeMs == 0);
}

void conflictingAndForeignEvents()
{
    begin("L1-conflicts-source", "A conflicting same-tag payload or foreign source revokes the old event; duplicates cannot clear the revocation.");
    for (bool velocityOnly : {false, true})
    {
        Pipeline f; f.synchronize(); f.position(3500, 3500);
        const auto original = f.adapter.locationApplicability();
        f.position(3500, 3600, velocityOnly ? -353633513 : -353633512, velocityOnly ? 301 : 300);
        auto age = f.tick(3600);
        CHECK(!f.state.positionValid && !f.state.locationTimestampValid && age.gpiSuppressed);
        CHECK(f.adapter.locationApplicability().reception == RidGpiReception::CONFLICT);
        CHECK(f.adapter.locationApplicability().observation == original.observation);
        CHECK(f.adapter.locationApplicability().receivedMs == original.receivedMs);
        CHECK(f.adapter.locationApplicability().utcUs == original.utcUs && f.adapter.locationApplicability().anchor == original.anchor);
        f.position(3500, 3700); f.tick(3700); CHECK(!f.state.positionValid);
        f.position(3800, 3800); age = f.tick(3800);
        CHECK(f.state.positionValid && !age.gpiSuppressed);
    }
    for (bool otherComponent : {false, true})
    {
        Pipeline f; f.synchronize(); f.position(3500, 3500);
        const auto original = f.adapter.locationApplicability();
        f.position(3501, 3600, 100000000, 300, otherComponent ? 1 : 2, otherComponent ? 2 : 1);
        const auto age = f.tick(3600);
        CHECK(!f.state.positionValid && age.gpiSuppressed);
        CHECK(f.adapter.locationApplicability().reception == RidGpiReception::SOURCE_MISMATCH);
        CHECK(f.adapter.locationApplicability().observation == original.observation);
        CHECK(f.adapter.locationApplicability().systemId == 1 && f.adapter.locationApplicability().componentId == 1);
        CHECK(f.adapter.utcEvidence(3600).positionBootMs == 3500);
        f.position(3500, 3700); f.tick(3700); CHECK(!f.state.positionValid);
        f.position(3800, 3800); CHECK(!f.tick(3800).gpiSuppressed && f.state.positionValid);
    }
}

void interveningAnchorCannotRenewAge()
{
    begin("L1-anchor-age-history", "Retain and age a stronger intervening estimate; later anchors cannot reduce it. Only a new event resets history.");
    Pipeline f; f.synchronize(); f.position(3500, 3500);
    CHECK(f.tick(3600).timestampAgeEstimateMs == 100);
    f.system(UTC + 2700000, 3700, 3600);
    CHECK(f.tick(3600).timestampAgeEstimateMs == 200);
    f.system(UTC + 2800000, 3800, 3800);
    const auto retained = f.tick(3800);
    CHECK(retained.timestampAgeAvailable && retained.timestampAgeEstimateMs == 400);
    CHECK(f.state.locationTimestampUtcUs == UTC + 2500000);
    f.position(3801, 3801);
    const auto fresh = f.tick(3801);
    CHECK(fresh.receiveAgeMs == 0 && fresh.timestampAgeEstimateMs == 0 && !fresh.gpiSuppressed);
}

void missingOriginalUtcAndLocalWrap()
{
    begin("L1-no-backfill-wrap", "Preserve explicit zero RX and immutable missing UTC; handle reception wrap without reviving an expired duplicate.");
    Pipeline missing; missing.position(0, 0);
    const auto first = missing.adapter.locationApplicability();
    missing.system(UTC, 1, 1); missing.position(0, 2);
    const auto noBackfill = missing.tick(2);
    CHECK(first.observed && first.receivedMs == 0 && !first.utcValid && !first.anchor.available);
    CHECK(!missing.state.locationTimestampValid && !noBackfill.timestampAgeAvailable);
    CHECK(missing.adapter.locationApplicability().observation == first.observation);
    CHECK(missing.adapter.locationApplicability().receivedMs == 0 && !missing.adapter.locationApplicability().anchor.available);
    missing.position(3, 3); missing.tick(3);
    CHECK(missing.state.locationTimestampValid && missing.state.locationTimestampUtcUs == UTC + 2000);

    Pipeline wrap; wrap.system(UTC, 1000, UINT32_MAX - 100); wrap.position(1000, UINT32_MAX - 100);
    const auto original = wrap.adapter.locationApplicability();
    wrap.position(1000, 0); const auto fresh = wrap.tick(1);
    CHECK(fresh.receiveAgeMs == 102 && !fresh.gpiSuppressed && wrap.state.locationTimestampValid);
    CHECK(wrap.adapter.locationApplicability().receivedMs == original.receivedMs);
    CHECK(wrap.adapter.locationApplicability().latestReceivedMs == 0);
    wrap.position(1000, 899); const auto expired = wrap.tick(899);
    CHECK(expired.receiveAgeMs == 1000 && expired.gpiSuppressed && !wrap.state.positionValid);
    wrap.position(2001, 900); const auto newEvent = wrap.tick(900);
    CHECK(newEvent.receiveAgeMs == 0 && wrap.state.positionValid && !newEvent.gpiSuppressed);
    CHECK(wrap.adapter.locationApplicability().observation > original.observation);
}

void extremeNonOverflow()
{
    begin("extreme-no-overflow", "Reject or reconstruct signed-edge values exactly; reject a full UInt64 UTC addition overflow, without invented date policies.");
    const uint64_t signedMax = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());
    for (uint64_t value : {signedMax - 1000, signedMax})
    {
        Pipeline f; f.system(value, 0, 1000);
        const uint32_t boot = value == signedMax ? 0 : 1;
        f.position(boot, 1001);
        const auto age = f.tick(1001); observe(f, age, 1001);
        CHECK(!f.state.locationTimestampValid || f.state.locationTimestampUtcUs == signedMax);
        CHECK(f.adapter.utcEvidence(1001).issue == RidUtcEvidenceIssue::UTC_OUT_OF_RANGE);
    }
    for (uint64_t value : {UINT64_MAX, UINT64_MAX - 500})
    {
        Pipeline f; f.system(value, 0, 1000); f.position(1, 1001);
        const auto age = f.tick(1001); observe(f, age, 1001);
        // Independent unsigned bound: +1000 cannot fit UInt64 at either input.
        CHECK(UINT64_MAX - value < 1000);
        safe(!f.state.locationTimestampValid, "UINT64_NARROWING", "Overflowing full-range UTC must be invalid, never wrapped into a small positive valid Unix timestamp.");
    }
}

void overflowProbe(bool addition)
{
    begin(addition ? "overflow-add" : "overflow-subtract",
          "No signed arithmetic trap: reject unsupported input or use checked UInt64 arithmetic.");
    Pipeline f;
    const uint64_t input = static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) + (addition ? 0 : UINT64_C(1));
    // Isolated by the runner. -ftrapv instruments the ACTUAL adapter, so we do
    // not assert a deterministic result after C++ signed overflow/underflow.
    std::puts(addition ? "PROBE before SYSTEM_TIME (addition boundary)" : "PROBE before SYSTEM_TIME (subtraction boundary)");
    std::fflush(stdout);
    f.system(input, addition ? 0 : 1, 1000);
    std::puts("PROBE before GLOBAL_POSITION_INT"); std::fflush(stdout);
    f.position(1, 1001);
    f.tick(1001);
    const uint64_t correct = addition ? input + 1000 : input;
    safe(!f.state.locationTimestampValid || f.state.locationTimestampUtcUs == correct,
         "SIGNED_ARITHMETIC", "If accepted without trapping, reconstructed UTC must equal the checked unsigned oracle.");
    CHECK(!f.state.locationTimestampValid && f.state.locationTimestampUtcUs == 0);
    CHECK(f.state.positionValid && !f.adapter.locationApplicability().utcValid);
    CHECK(wireTimestamp(f.state) == 65535);
}

void checkedArithmeticBoundaries()
{
    begin("L2-A-arithmetic-boundaries", "Validate full-width UTC before narrowing and bounds before addition; preserve every representable positive signed-range result exactly.");
    const uint64_t signedMax = static_cast<uint64_t>(INT64_MAX);
    struct Case { uint64_t utc; uint32_t anchorBoot, gpiBoot; bool valid; uint64_t expected; };
    const Case cases[] = {
        {UTC, 1000, 999, true, UTC - 1000}, // Negative boot difference, no rollover.
        {UTC, UINT32_MAX, UINT32_MAX - 1, true, UTC - 1000},
        {UTC, 0, 0, true, UTC}, // Boot zero is legitimate with explicit UTC evidence.
        {signedMax, 0, 0, true, signedMax},
        {signedMax - 1000, 0, 1, true, signedMax},
        {signedMax - 999, 0, 1, false, 0}, // One microsecond past signed capacity.
        {signedMax, 0, 1, false, 0},
        {signedMax, UINT32_MAX - 1, UINT32_MAX, false, 0},
        {signedMax, UINT32_MAX, UINT32_MAX, true, signedMax},
        {signedMax, UINT32_MAX, UINT32_MAX - 1, true, signedMax - 1000},
        {signedMax + 1, 1, 0, false, 0}, // A smaller result cannot rehabilitate an unrepresentable source.
        {signedMax + 1, 1, 1, false, 0},
        {UINT64_MAX, 0, 1, false, 0},
        {UINT64_MAX - 500, 0, 1, false, 0},
        {UINT64_MAX, UINT32_MAX, 0, false, 0},
        {1, UINT32_MAX, UINT32_MAX, true, 1}, // Negative UTC-minus-boot offset is allowed.
        {1, UINT32_MAX, 0, false, 0}, // Negative reconstructed UTC is not.
        {1, UINT32_MAX, UINT32_MAX - 1, false, 0}, // Exercise negative UTC arithmetic within one raw domain.
        {999, 1, 0, false, 0},
        {1000, 1, 0, false, 0}, // Preserve the existing strictly positive Unix UTC policy.
        {1001, 1, 0, true, 1},
        {1000, 1, 1, true, 1000}, // Offset zero is valid.
        {0, 0, 0, false, 0} // Existing SYSTEM_TIME unavailable-UTC convention.
    };
    for (const auto& c : cases)
    {
        Pipeline f; f.system(c.utc, c.anchorBoot, 1000); f.position(c.gpiBoot, 1001); f.tick(1001);
        const auto& event = f.adapter.locationApplicability();
        CHECK(f.state.locationTimestampValid == c.valid && event.utcValid == c.valid);
        CHECK(f.state.locationTimestampUtcUs == c.expected && event.utcUs == c.expected);
        // L2-B rejects this unqualified boot-domain crossing before accepting
        // any position. Its UTC rejection assertion above is unchanged. The
        // adjacent within-domain case still executes negative UTC arithmetic.
        if (c.utc == 1 && c.anchorBoot == UINT32_MAX && c.gpiBoot == 0)
        {
            CHECK(!event.observed && !f.state.positionValid && !event.eventUsable);
            CHECK(event.reception == RidGpiReception::CLOCK_UNRESOLVED && event.latestReceivedMs == 1001);
            CHECK(f.state.timeUpdatedMs == 0 && wireTimestamp(f.state) == 65535);
            continue;
        }
        CHECK(event.anchor.available && event.anchor.utcUs == c.utc);
        CHECK(event.anchor.valid == (c.utc != 0 && c.utc <= signedMax));
        CHECK(event.observed && event.observation == 1 && event.positionAccepted && event.eventUsable);
        CHECK(event.receivedMs == 1001 && event.latestReceivedMs == 1001 && event.bootMs == c.gpiBoot);
        CHECK(f.state.positionValid && f.state.horizontalSpeedValid && f.state.verticalSpeedValid);
        CHECK(f.state.timeUpdatedMs == (c.valid ? 1001U : 0U));
        const uint16_t expectedCode = c.valid
            ? static_cast<uint16_t>((c.expected % UINT64_C(3600000000) + 50000) / 100000) : 65535;
        CHECK(wireTimestamp(f.state) == expectedCode);
    }
}

void invalidArithmeticCannotBackfill()
{
    begin("L2-A-invalid-event-immutability", "Arithmetic failure clears only the new event UTC; later valid anchors and duplicates cannot retime, backfill or refresh it.");
    for (bool unrepresentableSource : {false, true})
    {
        Pipeline f; f.synchronize(); f.position(3500, 3500); f.tick(3500);
        const auto good = f.adapter.locationApplicability();
        f.system(unrepresentableSource ? UINT64_MAX : static_cast<uint64_t>(INT64_MAX), 3600, 3600);
        f.position(3601, 3601); f.tick(3601);
        const auto invalid = f.adapter.locationApplicability();
        CHECK(!f.state.locationTimestampValid && f.state.locationTimestampUtcUs == 0);
        CHECK(f.state.timeUpdatedMs == 3500 && f.state.positionValid);
        CHECK(invalid.observation == good.observation + 1 && invalid.sourceGeneration == good.sourceGeneration);
        CHECK(invalid.receivedMs == 3601 && invalid.latestReceivedMs == 3601 && invalid.eventUsable);
        CHECK(!invalid.utcValid && invalid.utcUs == 0 && invalid.positionAccepted);
        // L3 also rejects loss of established UTC evidence: the representable
        // INT64_MAX source is outside that observer's sanity window. Isolated
        // L2-A probes still execute the production signed-boundary arithmetic.
        CHECK(!invalid.anchor.valid && wireTimestamp(f.state) == 65535);
        f.system(UTC + 2700000, 3700, 3700);
        f.position(3601, 3701); f.tick(3701);
        const auto duplicate = f.adapter.locationApplicability();
        CHECK(!f.state.locationTimestampValid && f.state.locationTimestampUtcUs == 0);
        CHECK(duplicate.observation == invalid.observation && duplicate.receivedMs == 3601 && duplicate.latestReceivedMs == 3701);
        CHECK(!duplicate.utcValid && duplicate.utcUs == invalid.utcUs && duplicate.anchor == invalid.anchor);
        CHECK(f.state.timeUpdatedMs == 3500);
        f.system(UTC + 2800000, 3800, 3800); f.system(UTC + 2900000, 3900, 3900);
        CHECK(f.adapter.utcEvidence(3900).usableForClockConsistency && !f.state.locationTimestampValid);
        f.position(3601, 4601); const auto expired = f.tick(4601);
        CHECK(expired.receiveAgeMs == 1000 && expired.gpiSuppressed && !f.state.positionValid);
        f.position(4700, 4700); f.tick(4700);
        CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 3700000);
        CHECK(f.adapter.locationApplicability().observation > invalid.observation);
    }
}

constexpr uint32_t BEFORE_WRAP = UINT32_MAX - 15;
void synchronizeBeforeWrap(Pipeline& f, uint32_t lastRx = 3000)
{
    f.system(UTC - 2000000, BEFORE_WRAP - 2000, lastRx - 2000);
    f.system(UTC - 1000000, BEFORE_WRAP - 1000, lastRx - 1000);
    f.system(UTC, BEFORE_WRAP, lastRx);
    CHECK(f.adapter.utcEvidence(lastRx).usableForClockConsistency);
}

void recoveredRolloverDomain()
{
    begin("L2-B-recovered-domain", "A wrap-looking GPI cannot prove rollover. After three coherent post-boundary anchors, accept only a new bounded-domain event with exact UTC and new generation.");
    Pipeline f; synchronizeBeforeWrap(f); f.position(BEFORE_WRAP, 3000); f.tick(3000);
    const auto previous = f.adapter.locationApplicability();
    CHECK(previous.utcValid && previous.utcUs == UTC);
    for (uint32_t boot : {16U, 17U})
    {
        f.position(boot, 3016 + boot); f.tick(3016 + boot);
        const auto rejected = f.adapter.locationApplicability();
        CHECK(!f.state.positionValid && !f.state.locationTimestampValid);
        CHECK(rejected.observation == previous.observation && rejected.receivedMs == previous.receivedMs);
        CHECK(rejected.anchor == previous.anchor && rejected.utcUs == previous.utcUs);
        CHECK(rejected.reception == RidGpiReception::CLOCK_UNRESOLVED && !rejected.eventUsable);
    }
    // Replaying the pre-boundary SYSTEM_TIME/GPI cannot release the fence.
    f.system(UTC, BEFORE_WRAP, 3100); f.position(BEFORE_WRAP, 3101); f.tick(3101);
    CHECK(!f.state.positionValid && f.adapter.locationApplicability().observation == previous.observation);
    f.system(UTC + 1000000, 984, 4000); f.position(994, 4010); f.tick(4010);
    CHECK(f.adapter.utcEvidence(4010).rolloverConsistentWithObservations);
    CHECK(!f.state.locationTimestampValid);
    f.system(UTC + 2000000, 1984, 5000); f.position(1994, 5010); f.tick(5010);
    CHECK(!f.state.positionValid && !f.state.locationTimestampValid);
    f.system(UTC + 3000000, 2984, 6000); f.tick(6000);
    CHECK(f.adapter.utcEvidence(6000).usableForClockConsistency);
    CHECK(!f.state.locationTimestampValid); // SYSTEM_TIME alone cannot renew the event.
    f.position(2994, 6010); auto age = f.tick(6010);
    const auto recovered = f.adapter.locationApplicability();
    CHECK(recovered.observation == previous.observation + 1 && recovered.sourceGeneration > previous.sourceGeneration);
    CHECK(recovered.receivedMs == 6010 && recovered.latestReceivedMs == 6010 && recovered.bootMs == 2994);
    CHECK(recovered.utcValid && recovered.utcUs == UTC + 3010000 && f.state.locationTimestampUtcUs == UTC + 3010000);
    CHECK(recovered.anchor.utcUs == UTC + 3000000 && recovered.anchor.bootMs == 2984 && recovered.anchor.receivedMs == 6000);
    CHECK(!age.gpiSuppressed && age.receiveAgeMs == 0);
    std::printf("RECOVERED ORACLE UTC=%llu actual UTC=%llu (new anchor +10 ms, original timeline +3010 ms)\n",
                static_cast<unsigned long long>(UTC + 3010000), static_cast<unsigned long long>(f.state.locationTimestampUtcUs));
    f.position(2995, 6011); f.tick(6011);
    const auto next = f.adapter.locationApplicability();
    CHECK(next.observation == recovered.observation + 1 && next.sourceGeneration == recovered.sourceGeneration);
    CHECK(next.utcUs == UTC + 3011000);
    // A delayed pre-wrap event must not be interpreted as a new future event.
    f.position(BEFORE_WRAP, 6030); f.tick(6030);
    CHECK(!f.state.locationTimestampValid && !f.state.positionValid);
    CHECK(f.adapter.locationApplicability().observation == next.observation);
    CHECK(f.adapter.locationApplicability().receivedMs == next.receivedMs);
    f.position(2995, 6031); f.tick(6031); CHECK(!f.state.positionValid); // Duplicate cannot undo revocation.
    f.position(3016, 6032); f.tick(6032);
    const auto fresh = f.adapter.locationApplicability();
    CHECK(fresh.utcValid && fresh.utcUs == UTC + 3032000 && fresh.observation == next.observation + 1);
    f.system(UTC + 3500000, 3484, 6500); f.position(3016, 6501); f.tick(6501);
    const auto duplicate = f.adapter.locationApplicability();
    CHECK(duplicate.observation == fresh.observation && duplicate.receivedMs == fresh.receivedMs && duplicate.latestReceivedMs == 6501);
    CHECK(duplicate.anchor == fresh.anchor && duplicate.utcUs == fresh.utcUs);
    CHECK(f.state.locationTimestampUtcUs == fresh.utcUs);
    f.position(3016, 7032); age = f.tick(7032);
    CHECK(age.receiveAgeMs == 1000 && age.gpiSuppressed && !f.state.positionValid);
    CHECK(f.adapter.locationApplicability().observation == fresh.observation);
    CHECK(wireTimestamp(f.state) == 65535);
}

void anchorCrossingAndMissingEvidence()
{
    begin("L2-B-anchor-crossing-missing", "A post-wrap anchor revokes eligibility without retiming old GPI; absent or insufficient boundary evidence cannot authorize reuse.");
    Pipeline f; synchronizeBeforeWrap(f); f.position(BEFORE_WRAP, 3000);
    const auto original = f.adapter.locationApplicability();
    f.system(UTC + 1000000, 984, 4000); f.tick(4000);
    CHECK(!f.state.locationTimestampValid && !f.state.positionValid);
    CHECK(f.adapter.locationApplicability().anchor == original.anchor && f.adapter.locationApplicability().utcUs == UTC);
    f.position(BEFORE_WRAP, 4001); f.tick(4001);
    CHECK(f.adapter.locationApplicability().observation == original.observation && !f.state.positionValid);
    f.system(UTC + 2000000, 1984, 5000); f.system(UTC + 3000000, 2984, 6000);
    f.position(BEFORE_WRAP, 6001); f.tick(6001); // Even after recovery this is the wrong raw domain.
    CHECK(!f.state.locationTimestampValid && f.adapter.locationApplicability().observation == original.observation);
    f.position(2986, 6002); f.tick(6002);
    CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 3002000);

    Pipeline cold; cold.position(BEFORE_WRAP, 3000); // No original UTC exists.
    const auto missing = cold.adapter.locationApplicability();
    CHECK(!missing.utcValid && !missing.anchor.available);
    cold.system(UTC + 1000000, 984, 4000); cold.position(994, 4010); cold.tick(4010);
    CHECK(!cold.state.locationTimestampValid && !cold.state.positionValid);
    CHECK(cold.adapter.locationApplicability().observation == missing.observation);
    CHECK(!cold.adapter.locationApplicability().anchor.available); // No backfill.
    cold.system(UTC + 2000000, 1984, 5000); cold.system(UTC + 3000000, 2984, 6000);
    cold.position(2994, 6010); cold.tick(6010);
    CHECK(cold.state.locationTimestampValid && cold.state.locationTimestampUtcUs == UTC + 3010000);
    CHECK(cold.adapter.locationApplicability().sourceGeneration > missing.sourceGeneration);

    Pipeline sparse; sparse.system(UTC, BEFORE_WRAP, 3000); sparse.position(16, 3032); sparse.tick(3032);
    CHECK(!sparse.state.locationTimestampValid && !sparse.adapter.locationApplicability().observed);
    // More pre-boundary observations are not post-boundary evidence.
    sparse.system(UTC + 1000, BEFORE_WRAP + 1, 3033);
    sparse.position(BEFORE_WRAP + 2, 3034); sparse.tick(3034);
    CHECK(!sparse.state.locationTimestampValid && !sparse.adapter.locationApplicability().observed);
}

void reorderedClockAndSource()
{
    begin("L2-B-reorder-reboot-source", "Quarantine contradictory SYSTEM_TIME domains; reject delayed GPI and source changes rather than guess a rollover.");
    Pipeline delayed; synchronizeBeforeWrap(delayed); delayed.position(BEFORE_WRAP, 3000);
    const auto before = delayed.adapter.locationApplicability();
    delayed.system(UTC - 1000000, BEFORE_WRAP - 1000, 3001); delayed.position(BEFORE_WRAP + 1, 3002); delayed.tick(3002);
    CHECK(!delayed.state.locationTimestampValid && !delayed.state.positionValid);
    CHECK(delayed.adapter.locationApplicability().anchor == before.anchor && delayed.adapter.locationApplicability().observation == before.observation);

    Pipeline noFirstGpi;
    noFirstGpi.system(UTC - 2000000, 100000, 1000);
    noFirstGpi.system(UTC - 1000000, 101000, 2000); noFirstGpi.system(UTC, 102000, 3000);
    noFirstGpi.position(20, 3020); const auto resetAge = noFirstGpi.tick(3020);
    // Without earlier GPI history this could also be an old delayed sample.
    // Keep independent position handling, but neither UTC nor outgoing position
    // is eligible. The following SYSTEM_TIME regression establishes the fence.
    CHECK(!noFirstGpi.state.locationTimestampValid && !noFirstGpi.adapter.locationApplicability().utcValid);
    CHECK(resetAge.gpiSuppressed && !RidLocationAgeMonitor::forAdvertising(noFirstGpi.state, resetAge).positionValid);
    CHECK(wireTimestamp(noFirstGpi.state) == 65535);
    noFirstGpi.system(UTC + 30000, 10, 3030); noFirstGpi.position(20, 3040); noFirstGpi.tick(3040);
    CHECK(noFirstGpi.adapter.utcEvidence(3040).rebootSuspected && !noFirstGpi.state.locationTimestampValid);
    noFirstGpi.system(UTC + 1030000, 1010, 4030); noFirstGpi.system(UTC + 2030000, 2010, 5030);
    noFirstGpi.position(2011, 5031); noFirstGpi.tick(5031);
    CHECK(noFirstGpi.state.locationTimestampValid && noFirstGpi.state.locationTimestampUtcUs == UTC + 2031000);

    for (bool component : {false, true})
    {
        Pipeline foreign; synchronizeBeforeWrap(foreign); foreign.position(BEFORE_WRAP, 3000);
        const auto old = foreign.adapter.locationApplicability();
        foreign.position(16, 3032, -353633513, 300, component ? 1 : 2, component ? 2 : 1); foreign.tick(3032);
        CHECK(foreign.adapter.locationApplicability().reception == RidGpiReception::SOURCE_MISMATCH);
        CHECK(foreign.adapter.locationApplicability().observation == old.observation && !foreign.state.locationTimestampValid);
        CHECK(foreign.adapter.utcEvidence(3032).referenceBootMs == BEFORE_WRAP);
        foreign.position(16, 3033); foreign.tick(3033);
        CHECK(!foreign.state.locationTimestampValid && foreign.adapter.locationApplicability().observation == old.observation);
    }
}

void lateAnchorAndLocalWrap()
{
    begin("L2-B-late-anchor-local-wrap", "A late pre-wrap anchor cannot shift post-wrap UTC by 49.7 days. ESP32 RX rollover remains a separate supported domain.");
    Pipeline f; synchronizeBeforeWrap(f, UINT32_MAX - 10);
    f.position(16, 21); f.tick(21); CHECK(!f.state.locationTimestampValid);
    f.system(UTC + 1000000, 984, 989);
    f.system(UTC + 2000000, 1984, 1989); f.system(UTC + 3000000, 2984, 2989);
    f.position(2994, 2999); auto age = f.tick(2999);
    CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 3010000);
    CHECK(!age.clockAmbiguous && !age.gpiSuppressed && age.receiveAgeMs == 0);
    const auto first = f.adapter.locationApplicability();
    f.system(UTC, BEFORE_WRAP, 3000); f.position(2995, 3001); f.tick(3001);
    CHECK(!f.state.locationTimestampValid && !f.state.positionValid);
    CHECK(f.adapter.locationApplicability().observation == first.observation);
    CHECK(f.adapter.locationApplicability().anchor == first.anchor && f.adapter.locationApplicability().utcUs == first.utcUs);

    for (uint32_t distance : {5000U, 5001U})
    {
        Pipeline bounded; bounded.system(UTC, 10000, 1000); bounded.position(10000 + distance, 1001);
        const auto guard = bounded.tick(1001);
        CHECK(bounded.state.locationTimestampValid == (distance == 5000));
        CHECK(guard.gpiSuppressed || !bounded.state.positionValid); // Existing negative-age guard is not bypassed.
        if (distance == 5000) CHECK(bounded.state.locationTimestampUtcUs == UTC + 5000000);
        else
        {
            CHECK(bounded.adapter.locationApplicability().observed && bounded.state.positionValid);
            CHECK(!bounded.adapter.locationApplicability().utcValid && wireTimestamp(bounded.state) == 65535);
        }
    }
}

void utcQuarantineRecovery()
{
    begin("L3-UTC-quarantine-recovery", "Invalidate immediately on either UTC jump; only genuine coherent anchors plus a new GPI can restore output eligibility.");
    for (bool forward : {false, true})
    {
        Pipeline f; f.synchronize(); f.position(3200, 3200); f.tick(3200);
        const auto original = f.adapter.locationApplicability();
        const auto generation = f.adapter.locationClockGeneration();
        const uint64_t jumped = forward ? UTC + 63000000 : UTC + 3000000 - 60000000;
        f.system(jumped, 4000, 4000);
        CHECK(!f.state.locationTimestampValid && f.state.locationTimestampUtcUs == original.utcUs);
        CHECK(f.state.positionUpdatedMs == 3200 && f.state.timeUpdatedMs == 3200);
        CHECK(f.adapter.locationApplicability().anchor == original.anchor && f.adapter.locationApplicability().observation == original.observation);
        CHECK(f.adapter.locationClockGeneration() > generation);
        auto age = f.tick(4000);
        const auto outgoing = RidLocationAgeMonitor::forAdvertising(f.state, age);
        CHECK(outgoing.positionValid && !outgoing.locationTimestampValid && wireTimestamp(outgoing) == 65535);
        CHECK(f.adapter.utcEvidence(4000).clockDiscontinuityDetected);
        f.position(4100, 4100); f.tick(4100);
        const auto captured = f.adapter.locationApplicability();
        CHECK(captured.positionAccepted && !captured.utcValid && !captured.anchor.valid && captured.utcUs == 0);
        CHECK(captured.sourceGeneration == original.sourceGeneration); // UTC revocation must not reset boot-age history.
        f.position(4100, 4150); f.system(jumped, 4000, 4200); f.tick(4200);
        CHECK(f.adapter.locationApplicability().observation == captured.observation && f.adapter.locationApplicability().receivedMs == 4100);
        CHECK(f.adapter.utcEvidence(4200).consistentObservations == 1 && f.adapter.utcEvidence(4200).referenceReceivedMs == 4000);
        CHECK(!f.state.locationTimestampValid && f.adapter.locationApplicability().anchor == captured.anchor);
        f.system(UINT64_MAX, 4200, 4201); f.position(4201, 4202); f.tick(4202);
        CHECK(!f.state.locationTimestampValid && f.state.locationTimestampUtcUs == 0);
        f.system(jumped + 1000000, 5000, 5000); f.position(5100, 5100); f.tick(5100);
        const auto quarantined = f.adapter.locationApplicability();
        CHECK(!f.state.locationTimestampValid && f.adapter.utcEvidence(5100).consistentObservations == 1);
        f.system(jumped + 2000000, 6000, 6000); f.tick(6000);
        CHECK(!f.state.locationTimestampValid && !f.adapter.utcEvidence(6000).usableForClockConsistency);
        f.system(jumped + 3000000, 7000, 7000); f.tick(7000);
        CHECK(f.adapter.utcEvidence(7000).usableForClockConsistency && !f.state.locationTimestampValid);
        CHECK(f.adapter.locationApplicability().utcUs == quarantined.utcUs && f.adapter.locationApplicability().anchor == quarantined.anchor);
        f.position(3200, 7001); f.tick(7001); // Cached pre-quarantine event.
        CHECK(!f.state.locationTimestampValid && f.adapter.locationApplicability().observation == quarantined.observation);
        f.position(5100, 7002); f.tick(7002); // Cached quarantined event.
        CHECK(!f.state.locationTimestampValid && f.adapter.locationApplicability().receivedMs == quarantined.receivedMs);
        f.position(7100, 7100); age = f.tick(7100);
        const auto fresh = f.adapter.locationApplicability();
        CHECK(f.state.locationTimestampValid && fresh.utcValid && fresh.utcUs == jumped + 3100000);
        CHECK(fresh.observation == quarantined.observation + 1 && fresh.receivedMs == 7100);
        CHECK(fresh.anchor.utcUs == jumped + 3000000 && fresh.anchor.receivedMs == 7000);
        CHECK(!age.gpiSuppressed && wireTimestamp(RidLocationAgeMonitor::forAdvertising(f.state, age)) != 65535);
        CHECK(f.adapter.utcEvidence(7100).sourceQuality == RidUtcSourceQuality::UNVERIFIED);
    }
}

void utcToleranceAndStaleness()
{
    begin("L3-tolerance-staleness", "Use the observer's unchanged inclusive delta tolerance; stale anchors and cached replay cannot renew UTC or GPI.");
    const uint64_t tolerance = RidUtcEvidencePolicy().utcBootToleranceUs;
    for (bool positive : {false, true}) for (uint64_t error : {tolerance, tolerance + 1})
    {
        Pipeline f; f.synchronize(); f.position(3200, 3200);
        const uint64_t utc = positive ? UTC + 3000000 + error : UTC + 3000000 - error;
        f.system(utc, 4000, 4000); f.position(4000, 4000);
        const auto age = f.tick(4000);
        CHECK(f.state.locationTimestampValid == (error == tolerance));
        CHECK(RidLocationAgeMonitor::forAdvertising(f.state, age).locationTimestampValid == (error == tolerance));
        if (error == tolerance) CHECK(f.state.locationTimestampUtcUs == utc);
        else CHECK(wireTimestamp(f.state) == 65535);
    }
    Pipeline f; f.synchronize(); f.position(3500, 3500);
    const auto original = f.adapter.locationApplicability();
    const auto before = f.adapter.locationClockGeneration();
    f.tick(8000); CHECK(f.adapter.utcEvidence(8000).state == RidUtcEvidenceState::STALE);
    CHECK(!f.state.locationTimestampValid && f.adapter.locationClockGeneration() > before);
    f.system(UTC + 2000000, 3000, 8001); f.position(3500, 8002); f.tick(8002);
    CHECK(f.adapter.utcEvidence(8002).state == RidUtcEvidenceState::STALE);
    CHECK(!f.state.locationTimestampValid && f.adapter.locationApplicability().receivedMs == original.receivedMs);
    f.system(UTC + 8000000, 9000, 9000); f.system(UTC + 9000000, 10000, 10000);
    CHECK(!f.state.locationTimestampValid && !f.adapter.utcEvidence(10000).usableForClockConsistency);
    f.system(UTC + 10000000, 11000, 11000); f.position(3500, 11000); f.tick(11000);
    CHECK(!f.state.locationTimestampValid && f.adapter.locationApplicability().observation == original.observation);
    f.position(11001, 11001); const auto age = f.tick(11001);
    CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 10001000 && !age.gpiSuppressed);
    for (uint64_t unavailable : {UINT64_C(0), UINT64_MAX})
    {
        Pipeline lost; lost.synchronize(); lost.position(3200, 3200);
        lost.system(unavailable, 3300, 3300);
        CHECK(!lost.state.locationTimestampValid); // Loss of established evidence revokes immediately.
        lost.system(UTC + 63400000, 3400, 3400); lost.position(3401, 3401); lost.tick(3401);
        CHECK(!lost.state.locationTimestampValid && !lost.adapter.utcEvidence(3401).usableForClockConsistency);
        // An invalid pair must not erase the requirement and let the next
        // OBSERVED anchor silently install a different UTC domain.
        lost.system(UTC + 63500000, 3500, 3500); lost.system(UTC + 63600000, 3600, 3600);
        lost.position(3601, 3601); const auto recovered = lost.tick(3601);
        CHECK(lost.state.locationTimestampValid && lost.state.locationTimestampUtcUs == UTC + 63601000 && !recovered.gpiSuppressed);
    }
}

void utcRecoveryWithOtherClockEvents()
{
    begin("L3-other-clock-events", "UTC quarantine cannot bypass source, reboot/rollover or reception-wrap checks.");
    Pipeline reset; reset.synchronize(); reset.position(3200, 3200);
    const auto original = reset.adapter.locationApplicability();
    reset.system(UTC + 63000000, 4000, 4000);
    reset.position(4001, 4001, -353633513, 300, 2, 1);
    CHECK(reset.adapter.locationApplicability().reception == RidGpiReception::SOURCE_MISMATCH);
    CHECK(reset.adapter.utcEvidence(4001).consistentObservations == 1 && !reset.state.locationTimestampValid);
    reset.system(UTC + 63100000, 10, 4010); reset.position(20, 4020); reset.tick(4020);
    CHECK(reset.adapter.utcEvidence(4020).rebootSuspected && !reset.state.locationTimestampValid);
    reset.system(UTC + 64100000, 1010, 5010); reset.system(UTC + 65100000, 2010, 6010);
    reset.position(3200, 6011); reset.tick(6011);
    CHECK(!reset.state.locationTimestampValid && reset.adapter.locationApplicability().observation == original.observation);
    reset.position(2012, 6012); reset.tick(6012);
    CHECK(reset.state.locationTimestampValid && reset.state.locationTimestampUtcUs == UTC + 65102000);

    Pipeline wrap;
    wrap.system(UTC, 1000, UINT32_MAX - 2010);
    wrap.system(UTC + 1000000, 2000, UINT32_MAX - 1010);
    wrap.system(UTC + 2000000, 3000, UINT32_MAX - 10);
    wrap.position(3000, UINT32_MAX - 10);
    wrap.system(UTC + 63000000, 4000, 21); wrap.position(4001, 22); wrap.tick(22);
    CHECK(!wrap.state.locationTimestampValid);
    wrap.system(UTC + 64000000, 5000, 1021); wrap.system(UTC + 65000000, 6000, 2021);
    wrap.position(6001, 2022); const auto age = wrap.tick(2022);
    CHECK(wrap.state.locationTimestampValid && wrap.state.locationTimestampUtcUs == UTC + 65001000);
    CHECK(!age.gpiSuppressed && age.receiveAgeMs == 0);

    Pipeline rollover; synchronizeBeforeWrap(rollover); rollover.position(BEFORE_WRAP, 3000);
    rollover.system(UTC + 61000000, 984, 4000); rollover.position(994, 4010); rollover.tick(4010);
    CHECK(!rollover.state.locationTimestampValid && !rollover.state.positionValid);
    rollover.system(UTC + 62000000, 1984, 5000); rollover.system(UTC + 63000000, 2984, 6000);
    rollover.position(2994, 6010); rollover.tick(6010);
    CHECK(rollover.state.locationTimestampValid && rollover.state.locationTimestampUtcUs == UTC + 63010000);
}
} // namespace

int main(int argc, char** argv)
{
#ifdef _WIN32
    // Host-only overflow probes must not display Windows crash-report dialogs.
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX | SEM_NOOPENFILEERRORBOX);
#endif
    if (argc == 2 && std::strcmp(argv[1], "--overflow-add") == 0) overflowProbe(true);
    else if (argc == 2 && std::strcmp(argv[1], "--overflow-subtract") == 0) overflowProbe(false);
    else if (argc == 1)
    {
        normal(); negative21(); negative40(); duplicateNoAnchor(); duplicateAdvancingAnchor();
        duplicateBoth(); anchorRetiming(); fcRollover(); fcReboot(); utcJumps();
        freshnessAndLocalWrap(); extremeNonOverflow();
        immutableIdentityAndRecovery(); conflictingAndForeignEvents(); missingOriginalUtcAndLocalWrap();
        interveningAnchorCannotRenewAge();
        checkedArithmeticBoundaries(); invalidArithmeticCannotBackfill();
        recoveredRolloverDomain(); anchorCrossingAndMissingEvidence(); reorderedClockAndSource(); lateAnchorAndLocalWrap();
        utcQuarantineRecovery(); utcToleranceAndStaleness(); utcRecoveryWithOtherClockEvents();
    }
    else { std::fprintf(stderr, "Unknown test option\n"); return 2; }
    std::printf("\nLocation timestamp/age: %u checks, %u parsed MAVLink frames, %u known-defect safety failures, %u unexpected failures\n",
                checks, frames, safetyFailures, unexpectedFailures);
    std::puts("UTC source quality remains UNVERIFIED. No physical GNSS age, BUR0030 or RF compliance is established.");
    return safetyFailures || unexpectedFailures ? 1 : 0;
}
