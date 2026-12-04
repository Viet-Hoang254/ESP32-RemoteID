#include "RidTakeoffMavlink.h"

#include <cmath>
#include <cstdio>
#include <initializer_list>

namespace
{
unsigned assertions = 0, failures = 0;
#define CHECK(condition) do { ++assertions; if (!(condition)) { ++failures; \
    std::printf("FAIL line %d: %s\n", __LINE__, #condition); } } while (0)

struct Pipeline
{
    DroneStateV1 state;
    MavlinkAdapter adapter;
    RidTakeoffSnapshot tracker;
    mavlink_message_t parserBuffer = {};
    mavlink_status_t parserStatus = {};
    uint32_t nextPositionBootMs = 1;
    Pipeline() : adapter(state) {}

    void receive(const mavlink_message_t& message, uint32_t nowMs)
    {
        // Real MAVLink wire framing/parser and actual adapter/bridge/tracker.
        // Frames use the selected FC 1/1. Arduino UART and main.cpp are not
        // executed on the host; main's existing source filter is unchanged.
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const auto length = mavlink_msg_to_send_buffer(bytes, &message);
        unsigned frames = 0;
        for (unsigned i = 0; i < length; ++i)
        {
            mavlink_message_t parsed;
            mavlink_status_t status;
            if (mavlink_frame_char_buffer(&parserBuffer, &parserStatus, bytes[i], &parsed, &status) == MAVLINK_FRAMING_OK)
            {
                ++frames;
                CHECK(parsed.sysid == 1 && parsed.compid == 1);
                adapter.handleMessage(parsed, nowMs);
                updateRidTakeoffFromMavlink(tracker, adapter, state, nowMs);
            }
        }
        CHECK(frames == 1);
    }
    void tick(uint32_t nowMs)
    {
        adapter.updateFreshness(nowMs);
        updateRidTakeoffFromMavlink(tracker, adapter, state, nowMs);
    }
    void heartbeat(uint32_t nowMs, bool armed = false, uint8_t status = MAV_STATE_ACTIVE)
    {
        mavlink_heartbeat_t value = {};
        value.type = MAV_TYPE_QUADROTOR;
        value.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
        value.base_mode = armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0;
        value.system_status = status;
        mavlink_message_t msg;
        mavlink_msg_heartbeat_encode(1, 1, &msg, &value);
        receive(msg, nowMs);
    }
    void extended(uint32_t nowMs, uint8_t landed = MAV_LANDED_STATE_ON_GROUND)
    {
        mavlink_extended_sys_state_t value = {};
        value.landed_state = landed;
        mavlink_message_t msg;
        mavlink_msg_extended_sys_state_encode(1, 1, &msg, &value);
        receive(msg, nowMs);
    }
    void position(uint32_t nowMs, int32_t lat = -353633513, int32_t lon = 1491652409)
    {
        mavlink_global_position_int_t value = {};
        // Each call in these lifecycle fixtures is a genuinely new fix. Keep
        // its FC time independent of ESP reception, but do not reuse one tag.
        value.time_boot_ms = nextPositionBootMs++;
        value.lat = lat;
        value.lon = lon;
        value.alt = 321000; // MSL must never fill takeoff HAE.
        value.relative_alt = 10000;
        mavlink_message_t msg;
        mavlink_msg_global_position_int_encode(1, 1, &msg, &value);
        receive(msg, nowMs);
    }
    void gps(uint32_t nowMs, bool extension = true, uint8_t fix = GPS_FIX_TYPE_3D_FIX)
    {
        mavlink_gps_raw_int_t value = {};
        value.fix_type = fix;
        value.alt = 999000; // Independent MSL storage is not HAE.
        if (extension)
        {
            value.alt_ellipsoid = 587000;
            value.h_acc = 1500; // Preserve all four ellipsoid bytes in MAVLink 2.
        }
        mavlink_message_t msg;
        mavlink_msg_gps_raw_int_encode(1, 1, &msg, &value);
        receive(msg, nowMs);
    }
    void pressure(uint32_t nowMs)
    {
        mavlink_scaled_pressure_t value = {};
        value.press_abs = 1013.25f;
        mavlink_message_t msg;
        mavlink_msg_scaled_pressure_encode(1, 1, &msg, &value);
        receive(msg, nowMs);
    }
    void time(uint32_t nowMs)
    {
        mavlink_system_time_t value = {};
        value.time_boot_ms = nowMs;
        value.time_unix_usec = UINT64_C(1700000000000000) + uint64_t(nowMs) * 1000;
        mavlink_message_t msg;
        mavlink_msg_system_time_encode(1, 1, &msg, &value);
        receive(msg, nowMs);
    }
    void firstFlight(uint32_t startMs = 100)
    {
        heartbeat(startMs);
        extended(startMs);
        gps(startMs);
        position(startMs);
        CHECK(tracker.hasGroundCandidate());
        heartbeat(startMs + 50, true);
        extended(startMs + 100, MAV_LANDED_STATE_IN_AIR);
        CHECK(tracker.isLocked());
    }
    void startCompletion()
    {
        extended(300);
        CHECK(tracker.isLocked() && !tracker.isResetPending()); // Still armed.
        heartbeat(310);
        CHECK(tracker.isResetPending());
    }
};

void sameRecord(const RidTakeoffPosition& actual, const RidTakeoffPosition& expected)
{
    CHECK(actual.positionValid == expected.positionValid);
    CHECK(actual.latitudeDeg == expected.latitudeDeg && actual.longitudeDeg == expected.longitudeDeg);
    CHECK(actual.altitudeValid == expected.altitudeValid);
    CHECK(actual.altitudeHAEM == expected.altitudeHAEM ||
          (std::isnan(actual.altitudeHAEM) && std::isnan(expected.altitudeHAEM)));
    CHECK(actual.positionUpdatedMs == expected.positionUpdatedMs);
    CHECK(actual.altitudeUpdatedMs == expected.altitudeUpdatedMs);
    CHECK(actual.positionTimingValid == expected.positionTimingValid);
    CHECK(actual.altitudeTimingValid == expected.altitudeTimingValid);
    CHECK(actual.recordedMs == expected.recordedMs && actual.statusUpdatedMs == expected.statusUpdatedMs);
}

void sourcesAndNormalFlight()
{
    Pipeline p;
    auto timing = p.adapter.takeoffTimingValidity();
    auto lifecycle = p.adapter.takeoffLifecycle(0);
    CHECK(!timing.positionUpdatedMsValid && !timing.geodeticAltitudeUpdatedMsValid);
    CHECK(!lifecycle.armedValid && !lifecycle.armedTimingValid);
    CHECK(!lifecycle.operationalStatusValid && !lifecycle.operationalStatusTimingValid);
    p.heartbeat(10);
    p.extended(20);
    p.gps(25);
    p.position(30);
    CHECK(p.tracker.state() == RidTakeoffSnapshotState::GROUND_CANDIDATE);
    CHECK(std::abs(p.tracker.groundCandidate().latitudeDeg - (-35.3633513)) < 1e-9);
    CHECK(std::abs(p.tracker.groundCandidate().longitudeDeg - 149.1652409) < 1e-9);
    CHECK(p.tracker.groundCandidate().altitudeValid && p.tracker.groundCandidate().altitudeHAEM == 587);
    CHECK(p.tracker.groundCandidate().positionUpdatedMs == 30);
    CHECK(p.tracker.groundCandidate().altitudeUpdatedMs == 25);
    CHECK(p.tracker.groundCandidate().statusUpdatedMs == 20);
    p.heartbeat(40);
    lifecycle = p.adapter.takeoffLifecycle(40);
    CHECK(p.state.statusUpdatedMs == 40); // Shared Location state is unchanged.
    CHECK(lifecycle.operationalStatusUpdatedMs == 20 && lifecycle.armedUpdatedMs == 40);
    p.extended(50);
    lifecycle = p.adapter.takeoffLifecycle(50);
    CHECK(lifecycle.operationalStatusUpdatedMs == 50 && lifecycle.armedUpdatedMs == 40);
    p.position(60);
    const auto original = p.tracker.groundCandidate();
    CHECK(original.statusUpdatedMs == 50 && original.altitudeUpdatedMs == 25);
    p.tick(65);
    sameRecord(p.tracker.groundCandidate(), original);
    p.heartbeat(70, true);
    p.extended(80, MAV_LANDED_STATE_IN_AIR);
    CHECK(p.tracker.isLocked());
    sameRecord(p.tracker.takeoffPosition(), original);
    p.position(100, 100000000, 200000000);
    p.gps(101);
    p.extended(200, MAV_LANDED_STATE_LANDING);
    p.tick(4000);
    CHECK(p.tracker.isLocked());
    sameRecord(p.tracker.takeoffPosition(), original);
    std::puts("PASS actual MAVLink wire decode, ground/air handoff, source fields/times and immutable landing/telemetry-loss lock");
}

void missingInvalidAndStaleSources()
{
    for (unsigned scenario = 0; scenario < 5; ++scenario)
    {
        Pipeline p;
        if (scenario != 0) p.heartbeat(0, true);
        if (scenario == 1) p.extended(0, MAV_LANDED_STATE_UNDEFINED);
        if (scenario == 2) p.extended(0, MAV_LANDED_STATE_IN_AIR);
        if (scenario == 4) p.extended(0);
        p.position(10, scenario == 4 ? 1000000000 : -353633513);
        CHECK(!p.tracker.hasGroundCandidate()); // Missing/undefined/airborne/invalid coordinates.
        CHECK(!p.tracker.takeoffPosition().positionValid);
        if (scenario == 2) CHECK(!p.state.heightValid); // Startup ARMED is not a false arm edge.
    }
    for (uint32_t age : {999U, 1000U})
    {
        Pipeline p;
        p.heartbeat(0);
        p.extended(0, MAV_LANDED_STATE_IN_AIR);
        p.position(0);
        p.extended(age);
        CHECK(p.tracker.hasGroundCandidate() == (age < 1000));
        p.tick(age);
        CHECK(p.state.positionValid == (age < 1000));
    }
    for (unsigned missingHAE = 0; missingHAE < 3; ++missingHAE)
    {
        Pipeline p;
        p.heartbeat(0);
        p.extended(0);
        if (missingHAE == 1) p.gps(1, false);
        if (missingHAE == 2) p.gps(1, true, GPS_FIX_TYPE_2D_FIX);
        p.position(10);
        p.pressure(11);
        CHECK(p.tracker.groundCandidate().positionValid);
        CHECK(!p.tracker.groundCandidate().altitudeValid);
        CHECK(!p.adapter.takeoffTimingValidity().geodeticAltitudeUpdatedMsValid);
        p.extended(20, MAV_LANDED_STATE_IN_AIR);
        CHECK(p.tracker.isLocked() && !p.tracker.takeoffPosition().altitudeValid);
        CHECK(std::isnan(p.tracker.takeoffPosition().altitudeHAEM));
    }
    for (uint32_t age : {999U, 1000U})
    {
        Pipeline p;
        p.heartbeat(0);
        p.extended(0, MAV_LANDED_STATE_IN_AIR);
        p.gps(0);
        p.position(age);
        p.extended(age);
        CHECK(p.tracker.groundCandidate().positionValid);
        CHECK(p.tracker.groundCandidate().altitudeValid == (age < 1000));
        p.tick(age);
        CHECK(p.state.geodeticAltitudeValid == (age < 1000));
    }
    Pipeline recoveredHAE;
    recoveredHAE.heartbeat(0);
    recoveredHAE.extended(0);
    recoveredHAE.gps(0);
    recoveredHAE.position(1);
    CHECK(recoveredHAE.tracker.groundCandidate().altitudeValid);
    recoveredHAE.gps(2, false);
    CHECK(!recoveredHAE.adapter.takeoffTimingValidity().geodeticAltitudeUpdatedMsValid);
    CHECK(!recoveredHAE.tracker.groundCandidate().altitudeValid);
    recoveredHAE.gps(3);
    CHECK(recoveredHAE.tracker.groundCandidate().altitudeValid);
    CHECK(recoveredHAE.tracker.groundCandidate().altitudeUpdatedMs == 3);
    CHECK(recoveredHAE.tracker.groundCandidate().positionUpdatedMs == 1);
    std::puts("PASS unknown/invalid/airborne startup, invalid coordinates, 999/1000 ms boundaries and absent/stale HAE without MSL fallback");
}

void independentStatusTiming()
{
    Pipeline p;
    p.heartbeat(10);
    p.extended(20);
    p.position(30);
    p.gps(40);
    p.pressure(50);
    p.time(60);
    auto input = p.adapter.takeoffLifecycle(60);
    CHECK(input.armedUpdatedMs == 10 && input.operationalStatusUpdatedMs == 20);
    CHECK(input.armedValid && input.operationalStatusValid);
    for (uint32_t nowMs : {100U, 500U, 1000U, 1009U, 1030U}) p.tick(nowMs);
    CHECK(p.state.positionUpdatedMs == 30 && p.state.geodeticAltitudeUpdatedMs == 40);
    CHECK(!p.tracker.hasGroundCandidate());
    CHECK(p.adapter.takeoffLifecycle(3009).armedValid);
    CHECK(!p.adapter.takeoffLifecycle(3010).armedValid);
    p.extended(3010);
    CHECK(!p.adapter.takeoffLifecycle(3010).operationalStatusValid); // EXT cannot refresh HB.
    CHECK(p.adapter.takeoffLifecycle(3010).armedUpdatedMs == 10);
    p.position(3011);
    CHECK(!p.tracker.hasGroundCandidate());
    p.heartbeat(3020);
    CHECK(p.tracker.hasGroundCandidate());
    CHECK(p.adapter.takeoffLifecycle(3020).operationalStatusUpdatedMs == 3010);
    p.heartbeat(6010);
    input = p.adapter.takeoffLifecycle(6010);
    CHECK(input.armedValid && !input.operationalStatusValid); // HB cannot refresh EXT.
    CHECK(input.operationalStatusUpdatedMs == 3010);
    p.position(6011);
    CHECK(!p.tracker.hasGroundCandidate());
    p.heartbeat(6020, false, MAV_STATE_EMERGENCY);
    input = p.adapter.takeoffLifecycle(6020);
    CHECK(input.operationalStatus == RidOperationalStatus::EMERGENCY && input.operationalStatusValid);
    CHECK(input.operationalStatusUpdatedMs == 6020);
    CHECK(!p.tracker.hasGroundCandidate());

    Pipeline betweenFreshnessChecks;
    betweenFreshnessChecks.heartbeat(0);
    betweenFreshnessChecks.extended(0);
    betweenFreshnessChecks.position(3000);
    CHECK(betweenFreshnessChecks.state.operationalStatusValid); // Original per-loop policy not yet run.
    CHECK(!betweenFreshnessChecks.tracker.hasGroundCandidate()); // Bridge guards its local copy.
    betweenFreshnessChecks.tick(3000);
    CHECK(!betweenFreshnessChecks.state.operationalStatusValid);
    std::puts("PASS independent HB/EXT timestamps, unrelated-message isolation, missing/stale arming and read-only bridge status guards");
}

void consecutiveFlightsAndLoss()
{
    for (bool sameCoordinates : {false, true})
    {
        Pipeline p;
        p.firstFlight();
        p.startCompletion();
        p.heartbeat(1310);
        p.extended(1310);
        p.position(2309); // Still locked; this fresh pre-reset sample must not be reused.
        CHECK(p.tracker.isLocked());
        p.heartbeat(2310);
        CHECK(p.tracker.isLocked()); // EXT must independently corroborate the end of the period.
        p.extended(2310);
        CHECK(p.tracker.state() == RidTakeoffSnapshotState::EMPTY);
        CHECK(!p.tracker.takeoffPosition().positionValid && !p.tracker.takeoffPosition().altitudeValid);
        p.tick(2311);
        CHECK(!p.tracker.hasGroundCandidate());
        p.position(2320, sameCoordinates ? -353633513 : 100000000,
                          sameCoordinates ? 1491652409 : 200000000);
        CHECK(p.tracker.hasGroundCandidate() && !p.tracker.groundCandidate().altitudeValid);
        p.heartbeat(2400, true);
        p.extended(2410, MAV_LANDED_STATE_IN_AIR);
        CHECK(p.tracker.isLocked());
        CHECK(p.tracker.takeoffPosition().positionUpdatedMs == 2320);
        CHECK(!p.tracker.takeoffPosition().altitudeValid && std::isnan(p.tracker.takeoffPosition().altitudeHAEM));
        CHECK(std::abs(p.tracker.takeoffPosition().latitudeDeg - (sameCoordinates ? -35.3633513 : 10.0)) < 1e-9);
    }
    Pipeline loss;
    loss.firstFlight();
    const auto original = loss.tracker.takeoffPosition();
    loss.startCompletion();
    loss.tick(2310); // One cached pair cannot complete the 2000 ms period.
    CHECK(loss.tracker.isLocked());
    loss.tick(3310); // HEARTBEAT expires, pending reset must end.
    CHECK(loss.tracker.isLocked() && !loss.tracker.isResetPending());
    CHECK(!loss.adapter.takeoffLifecycle(3310).armedValid);
    sameRecord(loss.tracker.takeoffPosition(), original);
    std::puts("PASS real-stream completion, independently corroborated boundary, second flights at same/different locations, no HAE leakage or loss-induced reset");
}

void batchContradictionsAndRollover()
{
    for (bool heartbeatConflict : {false, true})
    {
        Pipeline p;
        p.firstFlight();
        p.startCompletion();
        p.heartbeat(1310);
        p.extended(1310);
        // No tick/drain boundary between contradiction and recovery. The real
        // per-message bridge must interrupt the pending period immediately.
        if (heartbeatConflict) p.heartbeat(2000, true);
        else p.extended(2000, MAV_LANDED_STATE_IN_AIR);
        CHECK(!p.tracker.isResetPending());
        p.extended(2001);
        p.heartbeat(2010);
        p.heartbeat(2310);
        p.extended(2310);
        CHECK(p.tracker.isLocked()); // Old 310+2000 deadline no longer authorizes reset.
        p.heartbeat(3010);
        p.extended(3010);
        p.heartbeat(4010);
        p.extended(4010);
        CHECK(p.tracker.state() == RidTakeoffSnapshotState::EMPTY);
    }
    for (uint32_t start : {0U, UINT32_MAX - 1000})
    {
        Pipeline p;
        p.firstFlight(start);
        p.extended(start + 200);
        p.heartbeat(start + 200);
        CHECK(p.tracker.isResetPending());
        p.heartbeat(start + 1200);
        p.extended(start + 1200);
        p.heartbeat(start + 2199);
        p.extended(start + 2199);
        CHECK(p.tracker.isLocked());
        p.heartbeat(start + 2200);
        p.extended(start + 2200);
        CHECK(p.tracker.state() == RidTakeoffSnapshotState::EMPTY);
        p.position(start + 2201);
        CHECK(p.tracker.hasGroundCandidate() && !p.tracker.groundCandidate().altitudeValid);
        CHECK(p.tracker.groundCandidate().positionUpdatedMs == start + 2201);
    }
    std::puts("PASS within-batch contradictory status isolation, valid tick zero and full real-stream lifecycle through uint32 rollover");
}
void duplicateCannotRenewGroundReference()
{
    Pipeline p; p.heartbeat(0); p.extended(0); p.gps(0); p.position(0);
    CHECK(p.tracker.hasGroundCandidate() && p.tracker.groundCandidate().positionUpdatedMs == 0);
    mavlink_global_position_int_t v = {};
    v.time_boot_ms = 1; v.lat = -353633513; v.lon = 1491652409; v.alt = 321000; v.relative_alt = 10000;
    mavlink_message_t m; mavlink_msg_global_position_int_encode(1, 1, &m, &v); p.receive(m, 900);
    CHECK(p.adapter.locationApplicability().reception == RidGpiReception::DUPLICATE);
    CHECK(p.state.positionUpdatedMs == 900); // Transport metric remains independent.
    CHECK(p.tracker.groundCandidate().positionUpdatedMs == 0);
    p.heartbeat(950, true); p.extended(1001, MAV_LANDED_STATE_IN_AIR);
    CHECK(!p.tracker.isLocked()); // The original ground fix is past its age limit.
    std::puts("PASS L1: duplicate transport RX cannot renew takeoff ground-candidate age or authorize a stale takeoff lock");
}
} // namespace

int main()
{
    sourcesAndNormalFlight();
    missingInvalidAndStaleSources();
    independentStatusTiming();
    consecutiveFlightsAndLoss();
    batchContradictionsAndRollover();
    duplicateCannotRenewGroundReference();
    std::printf("Takeoff MAVLink integration: %u assertions, %u failures (no Arduino/Serial dependency)\n", assertions, failures);
    return failures ? 1 : 0;
}
