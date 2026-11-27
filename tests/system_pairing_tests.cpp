#include "RidSystemLocationPairing.h"
#include "RidTakeoffMavlink.h"
#include "RidBleBroadcaster.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <deque>
#include <limits>
#include <vector>

namespace
{
constexpr uint64_t UTC = UINT64_C(1700000000000000); // Synthetic UTC, not a source-quality claim.
unsigned assertions = 0, failures = 0, frames = 0;
using Reason = RidSystemPairingReason;
#define CHECK(x) do { ++assertions; if (!(x)) { ++failures; std::printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)
RidSystemTimestampGatePolicy lab()
{ RidSystemTimestampGatePolicy p; p.quality = RidSystemUtcQualityPolicy::EXPLICIT_LAB; return p; }

struct Fixture
{
    struct ProcessingClock : RidBlePublicationClock
    {
        uint32_t snapshotMs=0, offsetMs=0;
        uint32_t publicationNowMs() const override {return snapshotMs+offsetMs;}
    } processing;
    DroneStateV1 state;
    MavlinkAdapter adapter;
    RidTakeoffSnapshot tracker;
    RidSystemPreparation preparation;
    RidSystemLocationPairing pairing;
    RidLocationAgeMonitor monitor;
    RidLocationAgeInfo guard;
    uint8_t packet[25] = {};
    mavlink_message_t parser = {};
    mavlink_status_t parserStatus = {};
    explicit Fixture(const RidSystemTimestampGatePolicy& p = lab(), bool liveProcessingClock = false)
        : adapter(state), preparation(p), pairing(p,liveProcessingClock?&processing:nullptr) {}
    void context(uint32_t now)
    { processing.snapshotMs=now;pairing.observeContext(1, 1, tracker, adapter.utcEvidence(now), now); }
    void receive(const mavlink_message_t& input, uint32_t now)
    {
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const unsigned length = mavlink_msg_to_send_buffer(bytes, &input);
        unsigned count = 0;
        for (unsigned i = 0; i < length; ++i)
        {
            mavlink_message_t msg; mavlink_status_t status;
            if (mavlink_frame_char_buffer(&parser, &parserStatus, bytes[i], &msg, &status) != MAVLINK_FRAMING_OK) continue;
            CHECK(msg.sysid == 1 && msg.compid == 1);
            adapter.handleMessage(msg, now);
            updateRidTakeoffFromMavlink(tracker, adapter, state, now);
            if (msg.msgid == MAVLINK_MSG_ID_SYSTEM_TIME)
                monitor.observeSystemTime(mavlink_msg_system_time_get_time_boot_ms(&msg), now);
            if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
                monitor.observePosition(adapter.locationApplicability());
            context(now);
            if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
            {
                pairing.observeGpi(adapter.locationApplicability(), state, adapter.utcEvidence(now));
                preparation.observeApplicability(pairing.applicabilityEvidence(), pairing.applicabilityContext(), now);
            }
            ++count; ++frames;
        }
        CHECK(count == 1);
    }
    void timeAt(uint32_t rx, uint32_t boot, uint64_t utc)
    {
        mavlink_system_time_t v = {}; v.time_boot_ms = boot; v.time_unix_usec = utc;
        mavlink_message_t m; mavlink_msg_system_time_encode(1, 1, &m, &v); receive(m, rx);
    }
    void time(uint32_t now) { timeAt(now, now, UTC + uint64_t(now) * 1000); }
    void heartbeat(uint32_t now, bool armed = false)
    {
        mavlink_heartbeat_t v = {}; v.type = MAV_TYPE_QUADROTOR; v.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
        v.system_status = MAV_STATE_ACTIVE; v.base_mode = armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0;
        mavlink_message_t m; mavlink_msg_heartbeat_encode(1, 1, &m, &v); receive(m, now);
    }
    void extended(uint32_t now, bool airborne = false)
    {
        mavlink_extended_sys_state_t v = {}; v.landed_state = airborne ? MAV_LANDED_STATE_IN_AIR : MAV_LANDED_STATE_ON_GROUND;
        mavlink_message_t m; mavlink_msg_extended_sys_state_encode(1, 1, &m, &v); receive(m, now);
    }
    void gps(uint32_t now)
    {
        mavlink_gps_raw_int_t v = {}; v.fix_type = GPS_FIX_TYPE_3D_FIX; v.alt_ellipsoid = 587000; v.h_acc = 1500;
        mavlink_message_t m; mavlink_msg_gps_raw_int_encode(1, 1, &m, &v); receive(m, now);
    }
    void positionAt(uint32_t rx, uint32_t boot, int32_t lat = 100000000, int32_t lon = 200000000)
    {
        mavlink_global_position_int_t v = {}; v.time_boot_ms = boot; v.lat = lat; v.lon = lon; v.alt = 321000;
        mavlink_message_t m; mavlink_msg_global_position_int_encode(1, 1, &m, &v); receive(m, rx);
    }
    void position(uint32_t now, int32_t lat = 100000000, int32_t lon = 200000000) { positionAt(now, now, lat, lon); }
    void tick(uint32_t now, RidLocationAgeOperands* operands = nullptr)
    {
        adapter.updateFreshness(now);
        updateRidTakeoffFromMavlink(tracker, adapter, state, now);
        context(now);
        preparation.prepare(tracker, pairing.applicabilityEvidence(), pairing.applicabilityContext(), now);
        guard = monitor.snapshot(now, operands); // Same single snapshot/handoff as main.
        guard.utcGenerationAvailable = true;
        guard.utcGeneration = adapter.locationClockGeneration();
        pairing.update(preparation, state, guard, now);
        RidLocationEncoder().encode(RidLocationMapper().map(RidLocationAgeMonitor::forAdvertising(state, guard)), packet);
    }
    void flight()
    {
        time(1000); time(2000); time(3000); heartbeat(3000); extended(3000); gps(3000);
        position(3000, -353633513, 1491652409);
        heartbeat(3050, true); extended(3100, true); position(3200);
        CHECK(tracker.isLocked());
    }
    uint64_t capture(uint64_t selection = 1, uint32_t now = 3300)
    {
        tick(now);
        pairing.locationPrepared(selection, now, RidLocationAgeMonitor::forAdvertising(state, guard), guard, packet, 25);
        return pairing.candidate() ? pairing.candidate()->handle : 0;
    }
    uint64_t captureCorruptedCheckpoint(uint64_t selection, uint32_t now, int32_t delta)
    {
        tick(now);
        // Host-only fault injection AFTER genuine gate validation. Never used
        // to make an acceptance pass; exercises defensive rejection/history.
        auto& corrupted = const_cast<RidSystemPreparationResult&>(preparation.result());
        if (delta >= 0) corrupted.gate.timestampUtcUs += static_cast<uint64_t>(delta);
        else corrupted.gate.timestampUtcUs -= static_cast<uint64_t>(-static_cast<int64_t>(delta));
        pairing.update(preparation, state, guard, now);
        pairing.locationPrepared(selection, now, RidLocationAgeMonitor::forAdvertising(state, guard), guard, packet, 25);
        return pairing.candidate() ? pairing.candidate()->handle : 0;
    }
    RidSystemPairingEvaluation commit(uint64_t selection, uint64_t handle, uint32_t now)
    {
        tick(now);
        pairing.locationStarting(selection, now);
        pairing.locationStarted(selection, now, true, now);
        return pairing.evaluate(handle, now);
    }
};

void blocked(const RidSystemPairingEvaluation& r)
{
    CHECK(!r.eligible && !r.systemTransmissionAuthorized && r.packetLength == 0);
    CHECK(std::all_of(r.packet, r.packet + 25, [](uint8_t v) { return v == 0; }));
}
void eligible(const RidSystemPairingEvaluation& r)
{
    CHECK(r.eligible && r.candidateValid && r.locationCommitted && r.reason == Reason::NONE);
    CHECK(!r.systemTransmissionAuthorized && r.packetLength == 25 && r.packet[0] == 0x42);
    uint8_t ad[31];
    CHECK(!RidBleLegacyFrame::encode(r.packet, r.packetLength, 0, ad, sizeof(ad))); // System stays forbidden.
}

void matchingAndNewerEvents()
{
    Fixture f; f.flight(); const auto h = f.capture(); CHECK(h != 0);
    const auto snapshot = *f.pairing.candidate();
    CHECK(snapshot.event.valid && snapshot.event.systemId == 1 && snapshot.event.componentId == 1);
    CHECK(snapshot.event.bootMs == 3200 && snapshot.event.firstReceivedMs == 3200);
    CHECK(snapshot.applicabilityValid && snapshot.applicabilityUtcUs == UTC + 3200000);
    CHECK(snapshot.checkpoint.timestampUtcUs == snapshot.applicabilityUtcUs);
    CHECK(snapshot.locationAnchorUtcUs == UTC + 3000000 && snapshot.locationAnchorBootMs == 3000);
    CHECK(snapshot.takeoff.latitudeDeg != f.state.latitudeDeg && snapshot.takeoff.altitudeHAEM == 587.0f);
    CHECK(std::memcmp(snapshot.locationPacket, f.packet, 25) == 0);
    CHECK(std::memcmp(snapshot.systemPacket, f.preparation.result().packet, 25) == 0);
    blocked(f.pairing.evaluate(h, 3300)); // Capture is not a successful advertising acknowledgement.
    eligible(f.commit(1, h, 3301));
    f.position(3350, 300000000, 400000000); f.tick(3350);
    CHECK(f.pairing.observedEvent() != snapshot.event);
    CHECK(f.pairing.candidate()->event == snapshot.event);
    CHECK(f.pairing.candidate()->checkpoint.timing.nowMs == snapshot.checkpoint.timing.nowMs);
    CHECK(f.pairing.candidate()->applicabilityUtcUs == snapshot.applicabilityUtcUs);
    eligible(f.pairing.evaluate(h, 3350));
    CHECK(std::memcmp(f.packet, snapshot.locationPacket, 25) != 0);
    f.position(4000); f.tick(4200);
    blocked(f.pairing.evaluate(h, 4200));
    CHECK(f.pairing.candidate() == nullptr);
    f.time(4300); f.position(4300); const auto next = f.capture(2, 4300);
    CHECK(next != 0 && next != h);
    blocked(f.pairing.evaluate(h, 4300));
    eligible(f.commit(2, next, 4301));
    std::puts("PASS A/B/J/L/S: immutable matching pair, newer GPI isolation, expiration and retired handles");
}

void equalBytesAndRepeatedBoot()
{
    Fixture equal; equal.flight(); const auto firstHandle = equal.capture(5, 3200);
    CHECK(firstHandle != 0);
    const auto first = *equal.pairing.candidate();
    equal.position(3201); const auto secondHandle = equal.capture(5, 3201);
    CHECK(secondHandle != 0 && secondHandle != firstHandle && equal.pairing.replacements() == 1);
    const auto second = *equal.pairing.candidate();
    CHECK(first.event != second.event && first.applicabilityUtcUs != second.applicabilityUtcUs);
    CHECK(std::memcmp(first.locationPacket, second.locationPacket, 25) == 0);
    blocked(equal.pairing.evaluate(firstHandle, 3201));
    eligible(equal.commit(5, secondHandle, 3202));

    Fixture duplicate; duplicate.flight(); const auto h = duplicate.capture();
    const auto event = duplicate.pairing.observedEvent();
    eligible(duplicate.commit(1, h, 3300));
    duplicate.positionAt(3500, 3200); duplicate.tick(3500);
    CHECK(duplicate.pairing.observedEvent() == event);
    CHECK(duplicate.pairing.candidate()->event.firstReceivedMs == 3200);
    duplicate.positionAt(4199, 3200); duplicate.tick(4199);
    eligible(duplicate.pairing.evaluate(h, 4199));
    duplicate.positionAt(4200, 3200); duplicate.tick(4200);
    blocked(duplicate.pairing.evaluate(h, 4200));
    CHECK(duplicate.pairing.candidate() == nullptr);
    CHECK(duplicate.capture(2, 4200) == 0); // New selection cannot renew the duplicate.
    std::puts("PASS C/K: identical bytes retain distinct event identities; duplicates never renew original RX age");
}

void immutableRecordedReplay()
{
    constexpr uint64_t OLD = UINT64_C(1794237539328802);
    constexpr uint64_t NEW = UINT64_C(1794237539829435);
    constexpr uint32_t BOOT = 11484491;
    Fixture f;
    f.timeAt(96795, BOOT - 2000, OLD - 2000000);
    f.timeAt(97795, BOOT - 1000, OLD - 1000000);
    f.timeAt(98795, BOOT, OLD);
    f.heartbeat(98795); f.extended(98795); f.gps(98795);
    f.positionAt(98795, BOOT, -353633513, 1491652409);
    f.heartbeat(98800, true); f.extended(98810, true);
    f.positionAt(99275, BOOT + 501);
    const auto original = f.pairing.applicabilityEvidence();
    CHECK(original.event.firstReceivedMs == 99275 && original.location.anchor.receivedMs == 98795);
    CHECK(original.location.anchor.utcUs == OLD && original.location.anchor.bootMs == BOOT);
    CHECK(original.location.utcUs == UINT64_C(1794237539829802));
    CHECK(original.utcAtCapture.state == RidUtcEvidenceState::CONSISTENT);
    f.tick(99275);
    CHECK(!f.preparation.result().gate.timestampValid);
    CHECK(f.preparation.result().gate.rejection == RidSystemTimestampRejection::SAMPLE_FUTURE);
    // Existing age checks can pass after elapsed receiver time, without any
    // new anchor or any change to the immutable evidence. No backfilling.
    const auto h = f.capture(1, 99300); CHECK(h != 0);
    const auto selected = *f.pairing.candidate();
    f.timeAt(99309, BOOT + 501, NEW); f.tick(99309);
    const auto& gate = f.preparation.result().gate;
    CHECK(gate.timestampValid && gate.immutableEvidenceValidated && gate.applicabilityEvent == original.event);
    CHECK(gate.timestampUtcUs == original.location.utcUs && gate.timestampUtcUs != NEW);
    CHECK(gate.timing.systemUtcUs == OLD && gate.timing.systemBootMs == BOOT && gate.timing.systemReceivedMs == 98795);
    CHECK(gate.timing.bootDeltaMs == 501 && gate.timing.inferredLagMs == -21);
    CHECK(gate.timing.sampleAgeEstimateMs == 13 && gate.timing.policyAgeMs == 34);
    CHECK(gate.timing.laboratoryNegativeLagUsed && !gate.utcSourceExternallyVerified);
    CHECK(f.adapter.utcEvidence(99309).referenceUtcUs == NEW);
    CHECK(f.pairing.applicabilityEvidence().location.anchor == original.location.anchor);
    CHECK(f.pairing.applicabilityEvidence().location.utcUs == original.location.utcUs);
    CHECK(f.pairing.candidate()->applicabilityUtcUs == selected.applicabilityUtcUs);
    eligible(f.commit(1, h, 99309));
    CHECK(!f.pairing.lastUtcFailure().available);
    auto backfilled = original;
    backfilled.location.anchor.utcUs = NEW; backfilled.location.anchor.bootMs = BOOT + 501;
    backfilled.location.anchor.receivedMs = 99309; backfilled.location.utcUs = NEW;
    backfilled.utcAtCapture = f.adapter.utcEvidence(99309);
    RidSystemTimestampGate independent(lab());
    const auto refused = independent.evaluateCaptured(backfilled, f.pairing.applicabilityContext(), 99309);
    CHECK(!refused.timestampValid && refused.rejection == RidSystemTimestampRejection::SYSTEM_RECEPTION_FUTURE);
    RidSystemTimestampGate strict;
    CHECK(!strict.evaluateCaptured(original, f.pairing.applicabilityContext(), 99309).timestampValid);
    std::puts("PASS recorded -367 us replay: original anchor retained, independent reconstruction, -21 ms original lag, unchanged UTC/guard/STRICT");
}

void immutableEvidenceRejections()
{
    using Reject = RidSystemTimestampRejection;
    Fixture f; f.flight(); f.tick(3300);
    const auto e = f.pairing.applicabilityEvidence();
    const auto c = f.pairing.applicabilityContext();
    const auto rejects = [&](const RidGpiApplicabilityEvidence& record, const RidGpiApplicabilityContext& live, Reject why) {
        RidSystemTimestampGate gate(lab()); const auto r = gate.evaluateCaptured(record, live, 3300);
        CHECK(!r.timestampValid && !r.immutableEvidenceValidated && r.rejection == why);
        CHECK(r.timestampUtcUs == 0 && r.timestampCode == 0 && !r.utcSourceExternallyVerified);
    };
    auto changed = e; ++changed.event.observation; rejects(changed, c, Reject::APPLICABILITY_EVENT_MISMATCH);
    auto context = c; ++context.clockGeneration; rejects(e, context, Reject::APPLICABILITY_EVENT_MISMATCH);
    context = c; ++context.lifecycleGeneration; rejects(e, context, Reject::APPLICABILITY_EVENT_MISMATCH);
    context = c; context.systemId = 2; rejects(e, context, Reject::APPLICABILITY_EVENT_MISMATCH);
    changed = e; changed.location.anchor.systemId = 2; rejects(changed, c, Reject::APPLICABILITY_EVENT_MISMATCH);
    changed = e; changed.location.anchor.available = false; rejects(changed, c, Reject::NO_SYSTEM_TIME);
    changed = e; changed.location.anchor.valid = false; rejects(changed, c, Reject::UTC_UNAVAILABLE);
    changed = e; ++changed.location.utcUs; rejects(changed, c, Reject::APPLICABILITY_UTC_MISMATCH);
    changed = e; changed.utcAtCapture.state = RidUtcEvidenceState::OBSERVED;
    rejects(changed, c, Reject::UTC_NOT_CONSISTENT);
    context = c; context.utc.state = RidUtcEvidenceState::STALE; rejects(e, context, Reject::UTC_STALE);
    context = c; context.utc.state = RidUtcEvidenceState::AMBIGUOUS; rejects(e, context, Reject::UTC_AMBIGUOUS);
    context = c; context.utc.rebootSuspected = true; rejects(e, context, Reject::FC_REBOOT_AMBIGUOUS);
    context = c; context.utc.rolloverConsistentWithObservations = true; rejects(e, context, Reject::FC_ROLLOVER_AMBIGUOUS);
    RidSystemTimestampGate cached(lab()); CHECK(cached.evaluateCaptured(e, c, 3300).timestampValid);
    changed = e; ++changed.location.anchor.receivedMs;
    CHECK(cached.evaluateCaptured(changed, c, 3300).rejection == Reject::APPLICABILITY_EVIDENCE_CHANGED);
    CHECK(cached.evaluateCaptured(e, c, 4200).rejection == Reject::CACHED_GPI_STALE);

    Fixture missing; missing.position(1000); missing.tick(1000);
    const auto noAnchor = missing.pairing.applicabilityEvidence();
    RidSystemTimestampGate noTime(lab());
    CHECK(noTime.evaluateCaptured(noAnchor, missing.pairing.applicabilityContext(), 1000).rejection == Reject::NO_SYSTEM_TIME);
    missing.time(1100); missing.time(2100); missing.time(3100); missing.tick(3100);
    CHECK(!noTime.evaluateCaptured(noAnchor, missing.pairing.applicabilityContext(), 3100).timestampValid);
    CHECK(!missing.pairing.applicabilityEvidence().location.anchor.available);
    missing.positionAt(3200, 1000); missing.tick(3200); // Same boot cannot acquire a new original anchor.
    CHECK(!missing.preparation.result().gate.timestampValid);
    missing.position(3300); missing.tick(3300);
    CHECK(missing.preparation.result().gate.timestampValid);
    Fixture early; early.time(1000); early.position(1100); early.tick(1100);
    CHECK(!early.preparation.result().gate.timestampValid);
    CHECK(early.pairing.applicabilityEvidence().utcAtCapture.state == RidUtcEvidenceState::OBSERVED);
    early.time(2000); early.time(3000); early.tick(3000);
    CHECK(!early.preparation.result().gate.timestampValid); // Consistency cannot be backfilled.
    Fixture invalid; invalid.timeAt(1000, 1000, 0); invalid.position(1100); invalid.tick(1100);
    CHECK(!invalid.preparation.result().gate.timestampValid && !invalid.pairing.applicabilityEvidence().location.anchor.valid);

    Fixture forged; forged.flight(); forged.tick(3300);
    auto& bad = const_cast<RidSystemPreparationResult&>(forged.preparation.result());
    ++bad.gate.applicabilityEvent.observation; // Equal UTC alone cannot establish identity.
    forged.pairing.update(forged.preparation, forged.state, forged.guard, 3300);
    forged.pairing.locationPrepared(1, 3300, forged.state, forged.guard, forged.packet, 25);
    CHECK(forged.pairing.diagnostics().reason == Reason::TIMESTAMP_CHECKPOINT_INVALID);
    blocked(forged.pairing.evaluate(1, 3300));
    Fixture oldApi; oldApi.flight(); oldApi.tick(3300);
    RidSystemPreparation legacy(lab());
    legacy.prepare(oldApi.tracker, oldApi.adapter.utcEvidence(3300), oldApi.state, 3300);
    CHECK(legacy.result().gate.timestampValid && !legacy.result().gate.immutableEvidenceValidated);
    oldApi.pairing.update(legacy, oldApi.state, oldApi.guard, 3300);
    oldApi.pairing.locationPrepared(1, 3300, oldApi.state, oldApi.guard, oldApi.packet, 25);
    CHECK(oldApi.pairing.diagnostics().reason == Reason::TIMESTAMP_CHECKPOINT_INVALID);
    std::puts("PASS frozen evidence rejection: missing/invalid/originally inconsistent anchors, later continuity faults, identity/provenance forgery and replay");
}

void immutableTimingBoundaries()
{
    struct Example { uint32_t rx, boot, now; int lag; bool accepted; };
    const Example cases[] = {{3200, 3300, 3350, -100, true}, {3200, 3301, 3350, -101, false},
                             {3500, 3400, 3550, 100, true}, {3501, 3400, 3550, 101, false}};
    for (const auto& example : cases)
    {
        Fixture f; f.flight(); f.positionAt(example.rx, example.boot); f.tick(example.now);
        const auto& r = f.preparation.result().gate;
        CHECK(r.timestampValid == example.accepted && !r.utcSourceExternallyVerified);
        CHECK(r.timing.lagAvailable && r.timing.inferredLagMs == example.lag);
    }
    Fixture aged; aged.flight(); aged.position(7999); aged.tick(7999);
    CHECK(aged.preparation.result().gate.timestampValid);
    aged.time(8000); aged.tick(8000);
    CHECK(!aged.preparation.result().gate.timestampValid); // New live anchor cannot renew original anchor's 5000 ms.
    CHECK(aged.pairing.applicabilityEvidence().location.anchor.receivedMs == 3000);
    std::puts("PASS unchanged original -100/+100 limits and original anchor 4999/5000 ms expiration despite fresh live SYSTEM_TIME");
}

void utcDiagnosticArithmetic()
{
    using Trace = RidSystemPairingUtcFailure;
    int64_t delta = 123;
    CHECK(Trace::signedDifference(0, 0, delta) && delta == 0); // Available zero is not missing.
    CHECK(Trace::signedDifference(1000, 500, delta) && delta == 500);
    CHECK(Trace::signedDifference(500, 1250, delta) && delta == -750);
    CHECK(Trace::signedDifference(UINT64_MAX, UINT64_MAX - 500, delta) && delta == 500);
    CHECK(Trace::signedDifference(UINT64_MAX - 500, UINT64_MAX, delta) && delta == -500);
    CHECK(Trace::signedDifference(UINT64_MAX, UINT64_MAX, delta) && delta == 0);
    const uint64_t signBit = UINT64_C(1) << 63;
    CHECK(Trace::signedDifference(signBit - 1, 0, delta) && delta == std::numeric_limits<int64_t>::max());
    CHECK(Trace::signedDifference(0, signBit, delta) && delta == std::numeric_limits<int64_t>::min());
    CHECK(!Trace::signedDifference(signBit, 0, delta) && delta == 0);
    CHECK(!Trace::signedDifference(0, UINT64_MAX, delta) && delta == 0);
    const auto anchor = [](uint64_t utc, uint32_t boot) {
        RidSystemPairingUtcAnchor a; a.available = a.valid = true; a.utcUs = utc; a.bootMs = boot; return a;
    };
    const auto original = anchor(UTC + 3000000, 3000);
    CHECK(Trace::anchorOffsetDifference(original, original, delta) && delta == 0);
    CHECK(Trace::anchorOffsetDifference(anchor(UTC + 3300000, 3300), original, delta) && delta == 0);
    CHECK(Trace::anchorOffsetDifference(anchor(UTC + 3300500, 3300), original, delta) && delta == 500);
    CHECK(Trace::anchorOffsetDifference(anchor(UTC + 3299250, 3300), original, delta) && delta == -750);
    CHECK(Trace::anchorOffsetDifference(anchor(0, 0), anchor(0, UINT32_MAX), delta) && delta == INT64_C(4294967295000));
    CHECK(Trace::anchorOffsetDifference(anchor(0, UINT32_MAX), anchor(0, 0), delta) && delta == -INT64_C(4294967295000));
    CHECK(Trace::anchorOffsetDifference(anchor(2000, 1), anchor(0, 1), delta) && delta == 2000);
    CHECK(Trace::anchorOffsetDifference(anchor(0, 1), anchor(2000, 1), delta) && delta == -2000);
    CHECK(Trace::anchorOffsetDifference(anchor(100, 1), anchor(200, 1), delta) && delta == -100);
    // Individual offsets need not fit int64; their difference can still be zero.
    CHECK(Trace::anchorOffsetDifference(anchor(UINT64_MAX, UINT32_MAX),
                                      anchor(UINT64_MAX - 1000, UINT32_MAX - 1), delta) && delta == 0);
    CHECK(!Trace::anchorOffsetDifference(anchor(UINT64_MAX, 0), anchor(0, 0), delta) && delta == 0);
    CHECK(!Trace::anchorOffsetDifference(anchor(signBit - 1, 0), anchor(0, 1), delta) && delta == 0);
    CHECK(!Trace::anchorOffsetDifference(anchor(0, 1), anchor(signBit, 0), delta) && delta == 0);
    RidSystemPairingUtcAnchor missing;
    CHECK(!Trace::anchorOffsetDifference(original, missing, delta) && delta == 0);
    Trace none;
    CHECK(!none.available && none.count == 0);
    CHECK(!none.locationAnchor.available && !none.systemAnchor.available);
    CHECK(!none.utcDeltaAvailable && !none.offsetDeltaAvailable && !none.anchorsIdenticalAvailable);
    CHECK(!none.systemGpiBootAvailable && !none.systemGpiReceptionAvailable && !none.systemFirstReceptionAvailable);
    CHECK(!none.gpiTimingMatchAvailable);
    std::puts("PASS UTC diagnostic arithmetic: positive/negative/zero, missing evidence, uint64/int64 and boot-multiplication boundaries");
}

void equalUtcDiagnosticCases()
{
    for (unsigned newer = 0; newer < 2; ++newer)
    {
        Fixture f; f.flight();
        CHECK(!f.pairing.lastUtcFailure().available && f.pairing.lastUtcFailure().count == 0);
        if (newer) f.time(3300); // Different UTC/boot pair, exactly the same UTC-minus-boot offset.
        const auto h = f.capture(); CHECK(h != 0);
        const auto& c = *f.pairing.candidate();
        CHECK(c.applicabilityUtcUs == UTC + 3200000 && c.checkpoint.timestampUtcUs == c.applicabilityUtcUs);
        CHECK(c.locationAnchorUtcUs == UTC + 3000000 && c.locationAnchorBootMs == 3000);
        CHECK(c.checkpoint.timing.systemUtcUs == UTC + 3000000);
        CHECK(c.checkpoint.timing.systemBootMs == 3000);
        eligible(f.commit(1, h, 3300));
        CHECK(!f.pairing.lastUtcFailure().available && f.pairing.lastUtcFailure().count == 0);
    }
    Fixture strict{RidSystemTimestampGatePolicy()}; strict.flight();
    CHECK(strict.capture() == 0 && !strict.pairing.lastUtcFailure().available);
    CHECK(strict.preparation.result().gate.rejection == RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
    std::puts("PASS same anchor/equal-offset anchors accept unchanged; zero UTC difference is not a failed capture; STRICT unchanged");
}

void utcFailureHistory()
{
    Fixture f; f.flight();
    const auto originalEvent = f.pairing.observedEvent();
    f.timeAt(3300, 3300, UTC + 3300500);
    CHECK(f.captureCorruptedCheckpoint(7, 3300, 500) == 0);
    CHECK(f.pairing.diagnostics().reason == Reason::UTC_APPLICABILITY_MISMATCH);
    CHECK(f.preparation.result().prepared && f.preparation.result().gate.timestampValid);
    const auto first = f.pairing.lastUtcFailure(); // Own a copy, not a reference to future failures.
    CHECK(first.available && first.count == 1 && !first.countSaturated);
    CHECK(first.capturedMs == 3300 && first.selection == 7 && first.stage == RidSystemPairingUtcFailureStage::CAPTURE);
    CHECK(first.reason == Reason::UTC_APPLICABILITY_MISMATCH && first.locationEvent == originalEvent);
    CHECK(first.locationEvent.systemId == 1 && first.locationEvent.componentId == 1);
    CHECK(first.locationEvent.bootMs == 3200 && first.locationEvent.firstReceivedMs == 3200);
    CHECK(first.locationLatestReceivedMs == 3200);
    CHECK(first.locationUtcValid && first.systemUtcValid);
    CHECK(first.locationUtcUs == UTC + 3200000 && first.systemUtcUs == UTC + 3200500);
    CHECK(first.locationAnchor.available && first.locationAnchor.valid);
    CHECK(first.locationAnchor.utcUs == UTC + 3000000 && first.locationAnchor.bootMs == 3000 && first.locationAnchor.receivedMs == 3000);
    CHECK(first.systemAnchor.available && first.systemAnchor.valid);
    CHECK(first.systemAnchor.utcUs == UTC + 3000000 && first.systemAnchor.bootMs == 3000 && first.systemAnchor.receivedMs == 3000);
    CHECK(first.systemGpiBootAvailable && first.systemGpiBootMs == 3200);
    CHECK(first.systemGpiReceptionAvailable && first.systemGpiReceivedMs == 3200);
    CHECK(first.systemFirstReceptionAvailable && first.systemFirstReceivedMs == 3200);
    CHECK(first.utcDeltaAvailable && first.utcDeltaUs == 500 && first.offsetDeltaAvailable && first.offsetDeltaUs == 0);
    CHECK(first.anchorsIdenticalAvailable && first.anchorsIdentical);
    CHECK(first.gpiTimingMatchAvailable && first.gpiTimingMatches);
    CHECK(f.pairing.candidate() == nullptr); blocked(f.pairing.evaluate(7, 3300));
    // A closed selection never becomes a new attempt just because it is polled again.
    CHECK(f.capture(7, 3300) == 0 && f.pairing.lastUtcFailure().count == 1);

    f.time(3400); // New live anchor restores equal offsets, without changing the failed snapshot.
    const auto acceptedHandle = f.capture(8, 3400); CHECK(acceptedHandle != 0);
    eligible(f.commit(8, acceptedHandle, 3400));
    CHECK(f.pairing.diagnostics().reason == Reason::NONE && f.pairing.diagnostics().eligible);
    CHECK(f.pairing.lastUtcFailure().reason == Reason::UTC_APPLICABILITY_MISMATCH);
    CHECK(f.pairing.lastUtcFailure().capturedMs == 3300 && f.pairing.lastUtcFailure().count == 1);
    CHECK(f.pairing.lastUtcFailure().systemUtcUs == first.systemUtcUs);
    CHECK(f.pairing.lastUtcFailure().locationUtcUs == first.locationUtcUs);
    CHECK(f.pairing.lastUtcFailure().systemAnchor.utcUs == first.systemAnchor.utcUs);
    CHECK(f.pairing.lastUtcFailure().locationAnchor.utcUs == first.locationAnchor.utcUs);
    CHECK(f.pairing.lastUtcFailure().locationEvent == first.locationEvent);
    f.pairing.locationAborted(8, 3401); blocked(f.pairing.evaluate(acceptedHandle, 3401));
    CHECK(f.pairing.lastUtcFailure().count == 1 && f.pairing.lastUtcFailure().utcDeltaUs == 500);

    f.position(3500); f.tick(3500);
    CHECK(f.pairing.lastUtcFailure().count == 1 && f.pairing.lastUtcFailure().locationEvent == originalEvent);
    CHECK(f.pairing.lastUtcFailure().locationUtcUs == first.locationUtcUs && f.pairing.lastUtcFailure().systemUtcUs == first.systemUtcUs);
    f.timeAt(3600, 3600, UTC + 3599250);
    CHECK(f.captureCorruptedCheckpoint(9, 3600, -750) == 0);
    const auto second = f.pairing.lastUtcFailure();
    CHECK(second.available && second.count == 2 && second.capturedMs == 3600 && second.selection == 9);
    CHECK(second.locationEvent != first.locationEvent && second.locationEvent.bootMs == 3500);
    CHECK(second.locationUtcUs == UTC + 3500000 && second.systemUtcUs == UTC + 3499250);
    CHECK(second.utcDeltaAvailable && second.utcDeltaUs == -750);
    CHECK(second.offsetDeltaAvailable && second.offsetDeltaUs == 0);
    CHECK(second.locationAnchor.utcUs == UTC + 3400000 && second.locationAnchor.bootMs == 3400);
    CHECK(second.systemAnchor.utcUs == UTC + 3400000 && second.systemAnchor.bootMs == 3400);
    CHECK(second.gpiTimingMatchAvailable && second.gpiTimingMatches);
    CHECK(f.pairing.candidate() == nullptr); blocked(f.pairing.evaluate(9, 3600));
    f.tick(3700);
    f.pairing.capture(10, f.pairing.observedEvent(), 3700, f.state, f.guard, nullptr, 25);
    CHECK(f.pairing.diagnostics().reason == Reason::LOCATION_PAYLOAD_MISMATCH);
    CHECK(f.pairing.lastUtcFailure().count == 2 && f.pairing.lastUtcFailure().capturedMs == 3600);
    CHECK(f.pairing.lastUtcFailure().systemUtcUs == second.systemUtcUs);
    CHECK(first.count == 1 && first.capturedMs == 3300 && first.utcDeltaUs == 500); // Original copied evidence stays intact.
    std::puts("PASS exact failed operands/anchors, historical persistence, later success/telemetry/abort isolation and monotonic mismatch count");
}

void timestampAndGuardFailures()
{
    Fixture mismatch; mismatch.flight();
    mismatch.timeAt(3300, 3300, UTC + 3300500); // Coherent but 500 us different from Location's original anchor.
    const auto fixed = mismatch.capture(); CHECK(fixed != 0 && mismatch.preparation.result().prepared);
    eligible(mismatch.commit(1, fixed, 3300));
    CHECK(!mismatch.pairing.lastUtcFailure().available); // Later offset cannot retime the captured event.

    for (unsigned which = 0; which < 6; ++which)
    {
        Fixture f; f.flight(); f.tick(3300);
        auto state = f.state; auto guard = f.guard;
        if (which == 0) state.locationTimestampValid = false;
        if (which == 1) state.positionValid = false;
        if (which == 2) guard.clockAmbiguous = true;
        if (which == 3) guard.timestampStale = guard.gpiSuppressed = true;
        if (which == 4) state.locationTimestampUtcUs += 1;
        if (which == 5) guard.receiveAgeAvailable = false;
        uint8_t packet[25]; RidLocationEncoder().encode(RidLocationMapper().map(state), packet);
        f.pairing.capture(1, f.pairing.observedEvent(), 3300, state, guard, packet, 25);
        CHECK(f.pairing.candidate() == nullptr);
        blocked(f.pairing.evaluate(1, 3300));
    }
    Fixture unknown; unknown.flight(); unknown.tick(3300);
    auto guard = unknown.guard; guard.clockAmbiguous = guard.gpiSuppressed = true;
    const auto outgoing = RidLocationAgeMonitor::forAdvertising(unknown.state, guard);
    uint8_t packet[25], ad[31]; RidLocationEncoder().encode(RidLocationMapper().map(outgoing), packet);
    CHECK(!outgoing.positionValid && !outgoing.locationTimestampValid);
    CHECK(RidBleLegacyFrame::encode(packet, 25, 0, ad, sizeof(ad))); // Unknown Location can be advertised.
    unknown.pairing.locationPrepared(1, 3300, outgoing, guard, packet, 25);
    unknown.pairing.locationStarting(1, 3300); unknown.pairing.locationStarted(1, 3300, true, 3300);
    blocked(unknown.pairing.evaluate(1, 3300));

    Fixture wrong; wrong.flight(); wrong.tick(3300);
    auto identity = wrong.pairing.observedEvent(); ++identity.observation;
    wrong.pairing.capture(1, identity, 3300, wrong.state, wrong.guard, wrong.packet, 25);
    CHECK(wrong.pairing.diagnostics().reason == Reason::LOCATION_EVENT_MISMATCH);
    wrong.packet[2] ^= 1;
    wrong.pairing.capture(2, wrong.pairing.observedEvent(), 3300, wrong.state, wrong.guard, wrong.packet, 25);
    CHECK(wrong.pairing.diagnostics().reason == Reason::LOCATION_PAYLOAD_MISMATCH);
    std::puts("PASS D/E/F/G/H/I: full UTC mismatch, unavailable/invalid Location, guards and Unknown advertisements cannot authorize pairing");
}

void continuityLifecycleAndPolicy()
{
    Fixture f; f.flight(); const auto h = f.capture(); const auto old = *f.pairing.candidate();
    eligible(f.commit(1, h, 3300));
    f.timeAt(3400, 3400, 0); f.tick(3400);
    blocked(f.pairing.evaluate(h, 3400));
    f.time(3500); f.time(3600); f.time(3700); f.position(3750);
    const auto fresh = f.capture(2, 3750); CHECK(fresh != 0);
    CHECK(f.pairing.candidate()->event.clockGeneration != old.event.clockGeneration);
    blocked(f.pairing.evaluate(h, 3750));
    eligible(f.commit(2, fresh, 3750));
    f.time(4000); f.extended(4000); f.heartbeat(4000);
    f.time(5000); f.heartbeat(5000); f.extended(5000);
    f.time(6000); f.heartbeat(6000); f.extended(6000);
    CHECK(!f.tracker.isLocked()); f.tick(6000); blocked(f.pairing.evaluate(fresh, 6000));
    f.gps(6100); f.position(6100, -353633513, 1491652409);
    f.heartbeat(6150, true); f.extended(6200, true); f.position(6300);
    const auto next = f.capture(3, 6300); CHECK(next != 0);
    CHECK(f.pairing.candidate()->event.lifecycleGeneration != old.event.lifecycleGeneration);
    eligible(f.commit(3, next, 6300));

    Fixture strict{RidSystemTimestampGatePolicy()}; strict.flight();
    CHECK(strict.capture() == 0);
    CHECK(strict.preparation.result().gate.rejection == RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
    blocked(strict.pairing.evaluate(1, 3300));
    Fixture laboratory; laboratory.flight(); const auto lh = laboratory.capture();
    eligible(laboratory.commit(1, lh, 3300));
    CHECK(laboratory.pairing.candidate()->checkpoint.laboratoryPolicyUsed);
    CHECK(!laboratory.pairing.diagnostics().systemTransmissionAuthorized);
    std::puts("PASS M/N/Q/R: UTC loss/recovery, multi-flight generations, STRICT and explicit LAB without transmission authorization");
}

void staleRebootRolloverAndZero()
{
    Fixture stale; stale.flight(); stale.position(7999); const auto sh = stale.capture(1, 7999);
    CHECK(sh != 0); eligible(stale.commit(1, sh, 7999));
    stale.position(8000); stale.tick(8000); // GPI age zero, original UTC anchor age exactly 5000.
    blocked(stale.pairing.evaluate(sh, 8000));
    CHECK(stale.pairing.candidate() == nullptr);

    Fixture reboot; reboot.flight(); const auto rh = reboot.capture();
    const auto oldClock = reboot.pairing.candidate()->event.clockGeneration;
    reboot.timeAt(3400, 10, UTC + 3400000); reboot.tick(3400);
    CHECK(reboot.adapter.utcEvidence(3400).rebootSuspected);
    blocked(reboot.pairing.evaluate(rh, 3400));
    reboot.timeAt(4400, 1010, UTC + 4400000); reboot.timeAt(5400, 2010, UTC + 5400000);
    reboot.positionAt(5401, 2011); const auto recovered = reboot.capture(2, 5401);
    CHECK(recovered != 0 && reboot.pairing.candidate()->event.clockGeneration != oldClock);
    eligible(reboot.commit(2, recovered, 5401));
    blocked(reboot.pairing.evaluate(rh, 5401));

    Fixture rollover;
    rollover.timeAt(1000, UINT32_MAX - 2500, UTC);
    rollover.timeAt(2000, UINT32_MAX - 1500, UTC + 1000000);
    rollover.timeAt(3000, UINT32_MAX - 500, UTC + 2000000);
    rollover.heartbeat(3000); rollover.extended(3000); rollover.gps(3000);
    rollover.positionAt(3000, UINT32_MAX - 500, -353633513, 1491652409);
    rollover.heartbeat(3050, true); rollover.extended(3100, true);
    rollover.positionAt(3200, UINT32_MAX - 300);
    const auto bh = rollover.capture(); CHECK(bh != 0);
    rollover.positionAt(3600, 99); rollover.timeAt(3600, 99, UTC + 2600000); rollover.tick(3600);
    CHECK(rollover.adapter.utcEvidence(3600).rolloverConsistentWithObservations);
    blocked(rollover.pairing.evaluate(bh, 3600));
    rollover.timeAt(4600, 1099, UTC + 3600000); rollover.timeAt(5600, 2099, UTC + 4600000);
    rollover.positionAt(5601, 2100); const auto afterWrap = rollover.capture(2, 5601);
    CHECK(afterWrap != 0); eligible(rollover.commit(2, afterWrap, 5601));

    Fixture zero;
    zero.timeAt(UINT32_MAX - 3000, 1000, UTC);
    zero.timeAt(UINT32_MAX - 2000, 2000, UTC + 1000000);
    zero.timeAt(UINT32_MAX - 1000, 3000, UTC + 2000000);
    zero.heartbeat(UINT32_MAX - 1000); zero.extended(UINT32_MAX - 1000); zero.gps(UINT32_MAX - 1000);
    zero.positionAt(UINT32_MAX - 1000, 3000, -353633513, 1491652409);
    zero.heartbeat(UINT32_MAX - 950, true); zero.extended(UINT32_MAX - 900, true);
    zero.positionAt(0, 4001); const auto zh = zero.capture(1, 0);
    CHECK(zh != 0 && zero.pairing.candidate()->event.firstReceivedMs == 0);
    eligible(zero.commit(1, zh, 0));

    Fixture reordered; reordered.flight(); const auto oh = reordered.capture();
    reordered.positionAt(3400, 3100); reordered.tick(3400);
    blocked(reordered.pairing.evaluate(oh, 3400));
    CHECK(reordered.capture(2, 3400) == 0);
    Fixture source; source.flight(); const auto sourceHandle = source.capture();
    source.pairing.observeContext(2, 1, source.tracker, source.adapter.utcEvidence(3300), 3300);
    blocked(source.pairing.evaluate(sourceHandle, 3300));
    std::puts("PASS M/session boundaries: stale UTC with fresh GPI, FC reboot/rollover recovery, reordered/source changes and valid RX tick zero");
}

void acknowledgementsAndInvalidation()
{
    for (unsigned which = 0; which < 6; ++which)
    {
        Fixture f; f.flight(); const auto h = f.capture(); CHECK(h != 0);
        f.pairing.locationStarting(1, 3300);
        if (which == 0)
        {
            auto guard = f.guard; guard.clockAmbiguous = true;
            f.pairing.update(f.preparation, f.state, guard, 3300);
            f.pairing.locationStarted(1, 3300, true, 3300);
        }
        if (which == 1) f.pairing.locationStarted(1, 3299, true, 3300);
        if (which == 2) f.pairing.locationStarted(1, 3301, true, 3300);
        if (which == 3) f.pairing.locationStarted(1, 3300, false, 3300);
        if (which == 4) { f.position(4200); f.tick(4200); f.pairing.locationStarted(1, 3300, true, 4200); }
        if (which == 5) f.pairing.locationAborted(1, 3300);
        blocked(f.pairing.evaluate(h, which == 4 ? 4200 : 3300));
        CHECK(f.pairing.candidate() == nullptr);
    }
    Fixture f; f.flight(); const auto h = f.capture();
    f.pairing.locationStarting(1, 3300);
    f.pairing.locationStarted(999, 3300, true, 3300);
    blocked(f.pairing.evaluate(h, 3300)); // Wrong acknowledgement cannot commit this candidate.
    f.pairing.locationStarted(1, 3300, true, 3300);
    eligible(f.pairing.evaluate(h, 3300));
    f.pairing.locationStarted(1, 3300, true, 3300); // Duplicate acknowledgement is not a new publication.
    blocked(f.pairing.evaluate(h, 3300));
    CHECK(f.capture(1, 3300) == 0); // A closed selection cannot resurrect.
    std::puts("PASS O/P/S: invalidated, delayed, future, missing-time and duplicate acknowledgements cannot revive candidates");
}

using Frame = std::array<uint8_t, 31>;
class FakeGap : public RidBleTransport
{
public:
    uint32_t now = 0;
    uint32_t publicationNowMs() const override { return now; }
    Frame data{};
    std::deque<RidBleTransportEvent> events;
    std::vector<Frame> starts, configs;
    std::vector<char> calls;
    int32_t begin() override { return 0; }
    int32_t configure(const uint8_t* p, size_t n) override
    {
        CHECK(n == 31); std::memcpy(data.data(), p, 31); configs.push_back(data); calls.push_back('C');
        events.push_back({RidBleEventType::CONFIGURED, 0, now, true}); return 0;
    }
    int32_t start() override { calls.push_back('A'); events.push_back({RidBleEventType::STARTED, 0, now, true}); return 0; }
    int32_t stop() override { calls.push_back('S'); events.push_back({RidBleEventType::STOPPED, 0, now, true}); return 0; }
    bool poll(RidBleTransportEvent& e) override
    {
        if (events.empty()) return false;
        e = events.front(); events.pop_front();
        if (e.type == RidBleEventType::STARTED) starts.push_back(data);
        return true;
    }
};
RidBasicIdV1 identity()
{
    RidBasicIdV1 id; id.idType = RidBasicIdType::SERIAL_NUMBER; id.uaType = RidUaType::HELICOPTER_OR_MULTIROTOR;
    std::strcpy(id.uasId, "TEST4DEV1"); return id; // DEVELOPMENT-ONLY syntax fixture.
}

void actualBleHooks()
{
    for (unsigned changedBytes = 0; changedBytes < 2; ++changedBytes)
    {
        Fixture f; f.flight(); FakeGap gap;
        RidBleBroadcaster b(gap, identity()); CHECK(b.setLocationObserver(&f.pairing)); CHECK(b.begin(3200));
        f.tick(3200); gap.now = 3200; b.update(3200, f.state, f.guard);
        CHECK(f.pairing.candidate() != nullptr); const auto first = *f.pairing.candidate();
        f.position(3201, changedBytes ? 300000000 : 100000000); f.tick(3201);
        gap.now = 3201; b.update(3201, f.state, f.guard);
        CHECK(f.pairing.candidate() != nullptr);
        CHECK(f.pairing.candidate()->event != first.event && f.pairing.candidate()->handle != first.handle);
        for (uint32_t now = 3202; now <= 3204; ++now) { f.tick(now); gap.now = now; b.update(now, f.state, f.guard); }
        CHECK(f.pairing.diagnostics().eligible && !f.pairing.diagnostics().systemTransmissionAuthorized);
        CHECK(gap.configs.size() == (changedBytes ? 2 : 1)); // Hooks add no BLE operation.
        CHECK(!b.setLocationObserver(nullptr));
    }

    Fixture f; f.flight(); FakeGap baselineGap, observedGap;
    RidBleBroadcaster baseline(baselineGap, identity(), RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001");
    RidBleBroadcaster observed(observedGap, identity(), RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001");
    CHECK(observed.setLocationObserver(&f.pairing)); CHECK(baseline.begin(3300) && observed.begin(3300));
    for (uint32_t now = 3300; now < 9300; now += 10)
    {
        if (now % 1000 == 0) { f.time(now); f.heartbeat(now, true); f.extended(now, true); }
        if (now % 500 == 0) f.position(now);
        f.tick(now); baselineGap.now = observedGap.now = now;
        baseline.update(now, f.state, f.guard); observed.update(now, f.state, f.guard);
        CHECK(baselineGap.calls == observedGap.calls);
        CHECK(baselineGap.starts == observedGap.starts);
        CHECK(baseline.diagnostics(now).successfulUpdates == observed.diagnostics(now).successfulUpdates);
        CHECK(baseline.diagnostics(now).counter == observed.diagnostics(now).counter);
    }
    CHECK(baselineGap.configs == observedGap.configs && baselineGap.starts.size() > 6);
    unsigned counts[3] = {};
    for (const auto& frame : observedGap.starts)
    {
        CHECK(frame[0] == 0x1e && frame[1] == 0x16 && frame[2] == 0xfa && frame[3] == 0xff && frame[4] == 0x0d);
        const unsigned type = frame[6] >> 4;
        CHECK(type == 0 || type == 1 || type == 5);
        if (type == 0) ++counts[0]; else if (type == 1) ++counts[1]; else if (type == 5) ++counts[2];
    }
    CHECK(counts[0] && counts[1] && counts[2]);
    std::puts("PASS C/T/U: actual equal-byte/reconfigure hooks; three-message operations, bytes, counters and rotation unchanged; no System AD");
}
void duplicateExpiryDuringBlePreparation()
{
    Fixture f; f.flight(); FakeGap gap;
    RidBleBroadcaster b(gap, identity()); CHECK(b.setLocationObserver(&f.pairing)); CHECK(b.begin(4150));
    f.tick(4150); gap.now = 4150; b.update(4150, f.state, f.guard);
    CHECK(f.pairing.candidate() != nullptr);
    const auto original = *f.pairing.candidate();
    CHECK(gap.starts.empty() && gap.configs.size() == 1);
    f.positionAt(4199, 3200); f.tick(4200);
    CHECK(f.guard.receiveAgeMs == 1000 && !f.state.positionValid);
    CHECK(f.pairing.observedEvent() == original.event);
    gap.now = 4200; b.update(4200, f.state, f.guard);
    CHECK(gap.starts.empty() && gap.configs.size() == 2);
    CHECK(b.healthy() && b.diagnostics(4200).successfulUpdates == 0);
    blocked(f.pairing.evaluate(original.handle, 4200));
    f.tick(4201); gap.now = 4201; b.update(4201, f.state, f.guard);
    f.tick(4202); gap.now = 4202; b.update(4202, f.state, f.guard);
    CHECK(gap.starts.size() == 1 && gap.starts.front()[6] == 0x12);
    for (unsigned i = 11; i <= 18; ++i) CHECK(gap.starts.front()[i] == 0);
    CHECK(gap.starts.front()[27] == 0xff && gap.starts.front()[28] == 0xff);
    CHECK(!f.pairing.diagnostics().eligible && !f.pairing.diagnostics().systemTransmissionAuthorized);
    f.positionAt(4250, 3200); f.tick(4250);
    CHECK(!f.state.positionValid && f.pairing.candidate() == nullptr);
    CHECK(f.capture(2, 4250) == 0);
    blocked(f.pairing.evaluate(original.handle, 4250));
    std::puts("PASS L1: duplicate cannot renew an event expiring during GAP configure; only Unknown Location starts and retired pairing stays invalid");
}

void invalidLocationUtcArithmetic()
{
    const uint64_t invalid[] = {static_cast<uint64_t>(INT64_MAX), static_cast<uint64_t>(INT64_MAX) + 1,
                                UINT64_MAX - 500, UINT64_MAX};
    for (uint64_t utc : invalid)
    {
        Fixture f; f.flight(); const auto handle = f.capture(); CHECK(handle != 0);
        eligible(f.commit(1, handle, 3301));
        const auto previous = *f.pairing.candidate();
        f.timeAt(3400, 3400, utc);
        f.positionAt(3410, 3410); f.tick(3410);
        const auto record = f.pairing.applicabilityEvidence();
        CHECK(record.event.valid && record.event.firstReceivedMs == 3410);
        CHECK(record.event != previous.event && record.location.positionAccepted);
        CHECK(!f.state.locationTimestampValid && f.state.locationTimestampUtcUs == 0);
        CHECK(!record.location.utcValid && record.location.utcUs == 0);
        CHECK(record.location.anchor.utcUs == utc);
        CHECK(!f.preparation.result().gate.timestampValid && !f.preparation.result().prepared);
        CHECK(!f.preparation.result().encoderAttempted && f.preparation.result().packetLength == 0);
        CHECK(std::all_of(f.preparation.result().packet, f.preparation.result().packet + 25,
                          [](uint8_t b) { return b == 0; }));
        CHECK(f.pairing.candidate() == nullptr && f.capture(2, 3410) == 0);
        blocked(f.pairing.evaluate(handle, 3410));
        f.timeAt(3500, 3500, UTC + 3500000);
        f.positionAt(3501, 3410); f.tick(3501); // Valid anchor cannot backfill the invalid event.
        const auto duplicate = f.pairing.applicabilityEvidence();
        CHECK(duplicate.event == record.event && duplicate.location.anchor == record.location.anchor);
        CHECK(!duplicate.location.utcValid && !f.preparation.result().prepared);
        CHECK(f.capture(3, 3501) == 0);
        blocked(f.pairing.evaluate(handle, 3501));
    }
    uint8_t system[25] = {0x42}, ad[31];
    CHECK(!RidBleLegacyFrame::encode(system, sizeof(system), 0, ad, sizeof(ad)));
    std::puts("PASS L2-A: invalid Location UTC arithmetic cannot prepare/pair System or revive cached evidence; System AD remains forbidden");
}

void rolloverProvenanceAndRecovery()
{
    for (bool strict : {false, true})
    {
        Fixture f(strict ? RidSystemTimestampGatePolicy() : lab());
        f.timeAt(1000, UINT32_MAX - 2500, UTC);
        f.timeAt(2000, UINT32_MAX - 1500, UTC + 1000000);
        f.timeAt(3000, UINT32_MAX - 500, UTC + 2000000);
        f.heartbeat(3000); f.extended(3000); f.gps(3000);
        f.positionAt(3000, UINT32_MAX - 500, -353633513, 1491652409);
        f.heartbeat(3050, true); f.extended(3100, true); f.positionAt(3200, UINT32_MAX - 300);
        const auto old = f.pairing.applicabilityEvidence();
        CHECK(f.tracker.isLocked() && old.location.utcValid);
        const auto handle = f.capture(1, 3300);
        if (strict)
        {
            CHECK(handle == 0 && f.preparation.result().gate.rejection == RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
        }
        else { CHECK(handle != 0); eligible(f.commit(1, handle, 3301)); }

        f.positionAt(3600, 99); f.tick(3600); // Wrap-looking GPI before any crossed SYSTEM_TIME.
        CHECK(!f.state.locationTimestampValid && !f.state.positionValid);
        CHECK(f.adapter.locationApplicability().observation == old.event.observation);
        CHECK(!f.preparation.result().prepared && f.pairing.candidate() == nullptr);
        blocked(f.pairing.evaluate(handle, 3600));
        f.timeAt(3601, 99, UTC + 2600000); f.tick(3601);
        CHECK(f.adapter.utcEvidence(3601).rolloverConsistentWithObservations);
        CHECK(!f.preparation.result().prepared && f.capture(2, 3601) == 0);
        f.timeAt(4601, 1099, UTC + 3600000); f.positionAt(4602, 1100); f.tick(4602);
        CHECK(!f.preparation.result().prepared && !f.state.locationTimestampValid);
        f.timeAt(5601, 2099, UTC + 4600000); f.tick(5601);
        CHECK(f.adapter.utcEvidence(5601).usableForClockConsistency && !f.state.locationTimestampValid);
        f.positionAt(5602, UINT32_MAX - 300); f.tick(5602); // Cached old raw domain stays rejected.
        CHECK(!f.state.locationTimestampValid && f.adapter.locationApplicability().observation == old.event.observation);

        f.positionAt(5603, 2101); f.tick(5603);
        const auto recovered = f.pairing.applicabilityEvidence();
        CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == UTC + 4602000);
        CHECK(recovered.location.utcUs == UTC + 4602000 && recovered.location.utcValid);
        CHECK(recovered.event.observation == old.event.observation + 1 && recovered.event.clockGeneration != old.event.clockGeneration);
        CHECK(recovered.location.sourceGeneration > old.location.sourceGeneration && recovered.event.firstReceivedMs == 5603);
        CHECK(recovered.location.anchor.bootMs == 2099 && recovered.location.anchor.utcUs == UTC + 4600000 && recovered.location.anchor.receivedMs == 5601);
        if (strict)
        {
            CHECK(!f.preparation.result().prepared && !f.preparation.result().gate.timestampValid);
            CHECK(f.preparation.result().gate.rejection == RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
            CHECK(f.capture(3, 5603) == 0);
            continue;
        }
        CHECK(f.preparation.result().prepared && f.preparation.result().gate.timestampUtcUs == recovered.location.utcUs);
        CHECK(f.preparation.result().gate.immutableEvidenceValidated && !f.preparation.result().gate.utcSourceExternallyVerified);
        const auto newHandle = f.capture(3, 5603); CHECK(newHandle != 0 && newHandle != handle);
        const auto candidate = *f.pairing.candidate();
        CHECK(candidate.event == recovered.event && candidate.applicabilityUtcUs == recovered.location.utcUs);
        CHECK(candidate.checkpoint.timing.systemBootMs == 2099 && candidate.checkpoint.timing.systemUtcUs == UTC + 4600000);
        uint32_t wireTime = 0;
        for (unsigned i = 0; i < 4; ++i) wireTime |= static_cast<uint32_t>(candidate.systemPacket[20 + i]) << (8 * i);
        CHECK(wireTime == static_cast<uint32_t>((UTC + 4602000) / 1000000 - UINT64_C(1546300800)));
        eligible(f.commit(3, newHandle, 5604));
        blocked(f.pairing.evaluate(handle, 5604));
        f.timeAt(5701, 2199, UTC + 4700000); f.positionAt(5702, 2101); f.tick(5702);
        const auto duplicate = f.pairing.applicabilityEvidence();
        CHECK(duplicate.event == recovered.event && duplicate.location.anchor == recovered.location.anchor);
        CHECK(duplicate.location.utcUs == recovered.location.utcUs && duplicate.event.firstReceivedMs == 5603);
        CHECK(f.preparation.result().gate.timestampUtcUs == recovered.location.utcUs);
        eligible(f.pairing.evaluate(newHandle, 5702));
        f.positionAt(5703, UINT32_MAX - 300); f.tick(5703);
        CHECK(!f.state.locationTimestampValid && f.pairing.candidate() == nullptr);
        blocked(f.pairing.evaluate(newHandle, 5703));
        f.positionAt(5704, 2101); f.tick(5704);
        CHECK(!f.state.positionValid && f.capture(4, 5704) == 0);
    }
    std::puts("PASS L2-B: unresolved rollover/reboot blocks pairing; recovered domain has exact shared UTC/anchor/new identity, STRICT stays blocked and System AD stays disabled");
}

void utcQuarantinePairing()
{
    for (bool strict : {false, true}) for (bool forward : {false, true})
    {
        Fixture f(strict ? RidSystemTimestampGatePolicy() : lab()); f.flight();
        const auto old = f.pairing.applicabilityEvidence();
        const auto handle = f.capture(1, 3300);
        if (!strict) { CHECK(handle != 0); eligible(f.commit(1, handle, 3301)); }
        const uint64_t jump = forward ? UTC + 63400000 : UTC + 3400000 - 60000000;
        f.timeAt(3400, 3400, jump); f.tick(3400);
        CHECK(!f.state.locationTimestampValid && !f.preparation.result().prepared);
        CHECK(f.pairing.candidate() == nullptr);
        blocked(f.pairing.evaluate(handle, 3400));
        CHECK(f.pairing.applicabilityEvidence().location.utcUs == old.location.utcUs);
        f.position(3401); f.tick(3401);
        const auto invalid = f.pairing.applicabilityEvidence();
        CHECK(!invalid.location.utcValid && !invalid.location.anchor.valid);
        CHECK(!f.preparation.result().gate.timestampValid && !f.preparation.result().encoderAttempted);
        CHECK(f.capture(2, 3401) == 0); // Neither STRICT nor LAB can bypass quarantine.
        f.timeAt(3500, 3500, jump + 100000); f.tick(3500);
        CHECK(!f.preparation.result().prepared);
        f.timeAt(3600, 3600, jump + 200000); f.positionAt(3601, 3401); f.tick(3601);
        CHECK(f.adapter.utcEvidence(3601).usableForClockConsistency && !f.state.locationTimestampValid);
        CHECK(f.pairing.applicabilityEvidence().location.anchor == invalid.location.anchor);
        CHECK(f.pairing.applicabilityEvidence().event == invalid.event);
        CHECK(f.capture(3, 3601) == 0);
        blocked(f.pairing.evaluate(handle, 3601));
        f.position(3603); f.tick(3603);
        CHECK(f.state.locationTimestampValid && f.state.locationTimestampUtcUs == jump + 203000);
        CHECK(f.adapter.utcEvidence(3603).sourceQuality == RidUtcSourceQuality::UNVERIFIED);
        if (strict)
        {
            CHECK(!f.preparation.result().prepared && f.preparation.result().gate.rejection == RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
            CHECK(f.capture(4, 3603) == 0);
        }
        else
        {
            CHECK(f.preparation.result().prepared && f.preparation.result().gate.timestampUtcUs == f.state.locationTimestampUtcUs);
            const auto recovered = f.capture(4, 3603); CHECK(recovered != 0 && recovered != handle);
            eligible(f.commit(4, recovered, 3604));
            blocked(f.pairing.evaluate(handle, 3604));
        }
    }
    std::puts("PASS L3: both UTC jumps invalidate committed pairing, frozen evidence cannot recover, genuine new evidence preserves STRICT/LAB and exact UTC association");
}

void utcQuarantineAsynchronousBle()
{
    for (unsigned stage = 0; stage < 5; ++stage)
    {
        Fixture f; f.flight(); FakeGap gap;
        RidBleBroadcaster b(gap, identity(), RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001");
        CHECK(b.setLocationObserver(&f.pairing)); CHECK(b.begin(3200));
        auto update = [&](uint32_t now) { f.tick(now); gap.now = now; b.update(now, f.state, f.guard); };
        uint64_t handle = 0;
        if (stage != 0)
        {
            update(3200); CHECK(f.pairing.candidate() != nullptr);
            handle = f.pairing.candidate()->handle;
            if (stage >= 2) update(3201); // STARTED completion remains queued.
            if (stage == 3) { update(3202); eligible(f.pairing.evaluate(handle, 3202)); }
        }
        f.timeAt(3210, 3210, UTC + 63210000); f.position(3211); f.tick(3211);
        CHECK(!f.state.locationTimestampValid && !f.preparation.result().prepared);
        if (stage == 4)
        {
            // No broadcaster call observes the false timestamp flag. The live
            // generation must still retire the old pending START, even when a
            // whole jump/recovery/new-GPI batch has already restored validity.
            f.timeAt(3310, 3310, UTC + 63310000); f.timeAt(3410, 3410, UTC + 63410000);
            f.position(3411); f.tick(3411);
            CHECK(f.state.locationTimestampValid && f.preparation.result().prepared);
            update(3412);
            CHECK(gap.calls.back() == 'S' && gap.starts.size() == 1);
            CHECK(b.diagnostics(3412).advertisingAgeMs < RidBleBroadcaster::DWELL_MS);
        }
        else
        {
            update(3211);
            if (stage <= 1)
            {
                CHECK(gap.starts.empty());
                if (stage == 1) CHECK(gap.configs.size() == 2); // Old CONFIGURED bytes revalidated/replaced.
                update(3212); update(3213);
                CHECK(gap.starts.size() == 1 && gap.starts[0][6] == 0x12);
                CHECK(gap.starts[0][27] == 0xff && gap.starts[0][28] == 0xff);
            }
            else
            {
                // Controller may already have started the old bytes. Cancellation
                // is asynchronous: request STOP at the first safe acknowledgement.
                CHECK(gap.calls.back() == 'S' && gap.starts.size() == 1);
                CHECK(b.diagnostics(3211).advertisingActive); // STOPPING is honestly still active.
                CHECK(b.diagnostics(3211).advertisingAgeMs < RidBleBroadcaster::DWELL_MS);
                update(3212); update(3213); update(3214);
                CHECK(gap.starts.size() == 2 && gap.starts.back()[6] == 0x02); // Existing next Basic slot.
            }
        }
        CHECK(b.healthy() && b.diagnostics(stage == 4 ? 3412 : 3214).failedUpdates == 0);
        CHECK(f.pairing.candidate() == nullptr);
        blocked(f.pairing.evaluate(handle, stage == 4 ? 3412 : 3214));
        for (const auto& frame : gap.configs)
        {
            CHECK(frame.size() == 31 && frame[0] == 0x1e && frame[1] == 0x16 && frame[2] == 0xfa && frame[3] == 0xff && frame[4] == 0x0d);
            CHECK(frame[6] == 0x02 || frame[6] == 0x12 || frame[6] == 0x52); // Never System.
        }
    }
    std::puts("PASS L3 fake GAP: pre-prepare/configure replacement, pending/active start revocation, delayed recovered callback, Unknown timestamp, unchanged Basic slot and no System AD");
}
} // namespace

int main()
{
    matchingAndNewerEvents(); equalBytesAndRepeatedBoot(); timestampAndGuardFailures();
    continuityLifecycleAndPolicy(); staleRebootRolloverAndZero(); acknowledgementsAndInvalidation(); actualBleHooks();
    utcDiagnosticArithmetic(); equalUtcDiagnosticCases(); utcFailureHistory();
    immutableRecordedReplay(); immutableEvidenceRejections(); immutableTimingBoundaries();
    duplicateExpiryDuringBlePreparation();
    invalidLocationUtcArithmetic();
    rolloverProvenanceAndRecovery();
    utcQuarantinePairing(); utcQuarantineAsynchronousBle();
    std::printf("System/Location pairing: %u assertions, %u parsed MAVLink frames, %u failures\n", assertions, frames, failures);
    std::puts("System transmission authorization is always false; no RF or UTC source-quality assurance is claimed.");
    return failures ? 1 : 0;
}
