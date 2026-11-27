#include "RidSystemPreparation.h"
#include "RidTakeoffMavlink.h"
#include "RidBleBroadcaster.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

namespace
{
constexpr uint64_t UTC = UINT64_C(1700000000000000);
unsigned assertions = 0, failures = 0, frames = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

RidSystemTimestampGatePolicy labPolicy()
{
    RidSystemTimestampGatePolicy p;
    p.quality = RidSystemUtcQualityPolicy::EXPLICIT_LAB;
    return p;
}

struct Pipeline
{
    DroneStateV1 state;
    MavlinkAdapter adapter;
    RidTakeoffSnapshot tracker;
    RidSystemPreparation preparation;
    mavlink_message_t parserBuffer = {};
    mavlink_status_t parserStatus = {};
    explicit Pipeline(const RidSystemTimestampGatePolicy& p = RidSystemTimestampGatePolicy())
        : adapter(state), preparation(p) {}

    void receive(const mavlink_message_t& message, uint32_t now)
    {
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const auto length = mavlink_msg_to_send_buffer(bytes, &message);
        unsigned parsedFrames = 0;
        for (unsigned i = 0; i < length; ++i)
        {
            mavlink_message_t parsed;
            mavlink_status_t status;
            if (mavlink_frame_char_buffer(&parserBuffer, &parserStatus, bytes[i], &parsed, &status) == MAVLINK_FRAMING_OK)
            {
                CHECK(parsed.sysid == 1 && parsed.compid == 1);
                adapter.handleMessage(parsed, now);
                updateRidTakeoffFromMavlink(tracker, adapter, state, now);
                if (parsed.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
                    preparation.observeLocation(adapter.utcEvidence(now), state, now);
                ++parsedFrames; ++frames;
            }
        }
        CHECK(parsedFrames == 1);
    }
    const RidSystemPreparationResult& tick(uint32_t now)
    {
        // Same handoff/order as main's loop after the UART batch has drained.
        adapter.updateFreshness(now);
        updateRidTakeoffFromMavlink(tracker, adapter, state, now);
        return preparation.prepare(tracker, adapter.utcEvidence(now), state, now);
    }
    void time(uint32_t now, uint64_t utc = 0)
    {
        mavlink_system_time_t v = {};
        v.time_unix_usec = utc ? utc : UTC + uint64_t(now) * 1000;
        v.time_boot_ms = now;
        mavlink_message_t m; mavlink_msg_system_time_encode(1, 1, &m, &v); receive(m, now);
    }
    void unavailableTime(uint32_t now)
    {
        mavlink_system_time_t v = {}; v.time_boot_ms = now;
        mavlink_message_t m; mavlink_msg_system_time_encode(1, 1, &m, &v); receive(m, now);
    }
    void heartbeat(uint32_t now, bool armed = false)
    {
        mavlink_heartbeat_t v = {};
        v.type = MAV_TYPE_QUADROTOR; v.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
        v.system_status = MAV_STATE_ACTIVE;
        v.base_mode = armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0;
        mavlink_message_t m; mavlink_msg_heartbeat_encode(1, 1, &m, &v); receive(m, now);
    }
    void extended(uint32_t now, bool airborne = false)
    {
        mavlink_extended_sys_state_t v = {};
        v.landed_state = airborne ? MAV_LANDED_STATE_IN_AIR : MAV_LANDED_STATE_ON_GROUND;
        mavlink_message_t m; mavlink_msg_extended_sys_state_encode(1, 1, &m, &v); receive(m, now);
    }
    void gps(uint32_t now, int32_t haeMm = 587000)
    {
        mavlink_gps_raw_int_t v = {};
        v.fix_type = GPS_FIX_TYPE_3D_FIX; v.alt = 999000;
        v.alt_ellipsoid = haeMm; v.h_acc = 1500;
        mavlink_message_t m; mavlink_msg_gps_raw_int_encode(1, 1, &m, &v); receive(m, now);
    }
    void position(uint32_t now, int32_t lat = -353633513, int32_t lon = 1491652409,
                  uint32_t originalBootMs = UINT32_MAX)
    {
        mavlink_global_position_int_t v = {};
        v.time_boot_ms = originalBootMs == UINT32_MAX ? now : originalBootMs;
        v.lat = lat; v.lon = lon; v.alt = 321000; v.relative_alt = 10000;
        mavlink_message_t m; mavlink_msg_global_position_int_encode(1, 1, &m, &v); receive(m, now);
    }
    void synchronizedGround(bool hae = true, int32_t lat = -353633513, int32_t lon = 1491652409)
    {
        time(1000); time(2000); time(3000);
        heartbeat(3000); extended(3000);
        if (hae) gps(3000);
        position(3000, lat, lon);
        CHECK(tracker.state() == RidTakeoffSnapshotState::GROUND_CANDIDATE);
    }
    void flight(bool hae = true, int32_t lat = -353633513, int32_t lon = 1491652409)
    {
        synchronizedGround(hae, lat, lon);
        heartbeat(3050, true); extended(3100, true);
        CHECK(tracker.isLocked());
        position(3200, 100000000, 200000000);
        gps(3200, 2000000); // Current airborne HAE must never replace the snapshot.
    }
    void complete()
    {
        time(4000); extended(4000); heartbeat(4000);
        CHECK(tracker.isLocked() && tracker.isResetPending());
        time(5000); heartbeat(5000); extended(5000);
        time(6000); heartbeat(6000); extended(6000);
        CHECK(tracker.state() == RidTakeoffSnapshotState::EMPTY);
    }
    void secondFlight(int32_t lat, int32_t lon)
    {
        gps(6100, 900000); position(6100, lat, lon);
        CHECK(tracker.state() == RidTakeoffSnapshotState::GROUND_CANDIDATE);
        heartbeat(6150, true); extended(6200, true);
        CHECK(tracker.isLocked());
        position(6300, 600000000, 700000000);
    }
};

uint32_t u32(const uint8_t* packet, unsigned offset)
{
    return uint32_t(packet[offset]) | uint32_t(packet[offset + 1]) << 8 |
        uint32_t(packet[offset + 2]) << 16 | uint32_t(packet[offset + 3]) << 24;
}
int64_t i32(const uint8_t* packet, unsigned offset)
{
    const uint32_t raw = u32(packet, offset);
    return raw <= INT32_MAX ? int64_t(raw) : int64_t(raw) - (INT64_C(1) << 32);
}
uint16_t u16(const uint8_t* packet, unsigned offset)
{
    return uint16_t(packet[offset]) | uint16_t(packet[offset + 1]) << 8;
}

void blocked(const RidSystemPreparationResult& r, RidSystemPreparationBlock reason)
{
    CHECK(!r.prepared && r.packetLength == 0 && r.block == reason);
    CHECK(!r.encoderSuccess);
    CHECK(std::all_of(r.packet, r.packet + 25, [](uint8_t b) { return b == 0; }));
}
void prepared(const RidSystemPreparationResult& r)
{
    CHECK(r.prepared && r.packetLength == 25 && r.block == RidSystemPreparationBlock::NONE);
    CHECK(r.takeoffState == RidTakeoffSnapshotState::LOCKED && r.takeoffPositionValid);
    CHECK(r.gate.timestampValid && r.gate.laboratoryPolicyUsed && !r.gate.utcSourceExternallyVerified);
    CHECK(r.gate.sourceQuality == RidUtcSourceQuality::UNVERIFIED);
    CHECK(r.mapperAttempted && r.mappedPositionValid && r.mappedTimestampValid);
    CHECK(r.encoderAttempted && r.encoderSuccess);
    CHECK(r.packet[0] == 0x42 && r.packet[1] == 0 && r.packet[24] == 0);
    CHECK(u16(r.packet, 10) == 1 && r.packet[12] == 0);
    CHECK(u16(r.packet, 13) == 0 && u16(r.packet, 15) == 0 && r.packet[17] == 0);
    CHECK(u32(r.packet, 20) == r.gate.timestampCode);
}

void prerequisitesAndPayload()
{
    Pipeline empty(labPolicy());
    blocked(empty.tick(0), RidSystemPreparationBlock::NO_LOCKED_TAKEOFF);
    CHECK(empty.preparation.result().gate.rejection == RidSystemTimestampRejection::NO_SYSTEM_TIME);
    CHECK(!empty.preparation.result().mapperAttempted);
    Pipeline ground(labPolicy()); ground.synchronizedGround();
    const auto candidate = ground.tracker.groundCandidate();
    const auto r = ground.tick(3000);
    blocked(r, RidSystemPreparationBlock::NO_LOCKED_TAKEOFF);
    CHECK(candidate.positionValid && !r.takeoffPositionValid && !r.takeoffAltitudeValid);
    CHECK(r.gate.timestampValid && !r.mapperAttempted && !r.encoderAttempted);

    Pipeline strict; strict.flight();
    const auto strictResult = strict.tick(3300);
    blocked(strictResult, RidSystemPreparationBlock::TIMESTAMP_GATE);
    CHECK(strictResult.gate.qualityPolicy == RidSystemUtcQualityPolicy::STRICT);
    CHECK(strictResult.gate.rejection == RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
    CHECK(!strictResult.gate.laboratoryPolicyUsed && !strictResult.gate.utcSourceExternallyVerified);

    Pipeline lab(labPolicy()); lab.flight();
    const auto record = lab.tracker.takeoffPosition();
    lab.state.locationTimestampValid = false;
    lab.state.locationTimestampUtcUs = UINT64_MAX; // Unused legacy timestamp must not influence reconstruction.
    const auto ready = lab.tick(3300);
    prepared(ready);
    CHECK(i32(ready.packet, 2) == -353633513 && i32(ready.packet, 6) == 1491652409);
    CHECK(u16(ready.packet, 18) == 3174 && ready.mappedAltitudeValid);
    CHECK(lab.state.latitudeDeg == 10 && lab.state.longitudeDeg == 20 && lab.state.geodeticAltitudeM == 2000);
    CHECK(ready.gate.timestampUtcUs == UTC + 3200000);
    CHECK(ready.gpiObserved && ready.gpiReceptionTimeValid && ready.gpiReceptionAgeAvailable);
    CHECK(ready.gpiBootMs == 3200 && ready.gpiReceivedMs == 3200 && ready.gpiReceptionAgeMs == 100);
    CHECK(record.positionUpdatedMs == 3000 && ready.gpiBootMs != record.positionUpdatedMs);
    CHECK(lab.tracker.takeoffPosition().latitudeDeg == record.latitudeDeg &&
          lab.tracker.takeoffPosition().altitudeHAEM == record.altitudeHAEM);
    const uint8_t expected[25] = {
        0x42, 0x00, 0x17, 0xfb, 0xeb, 0xea, 0x39, 0xcf, 0xe8, 0x58,
        1, 0, 0, 0, 0, 0, 0, 0, 0x66, 0x0c, 0x83, 0x43, 0x29, 0x09, 0
    };
    CHECK(std::memcmp(ready.packet, expected, 25) == 0);

    Pipeline noHAE(labPolicy()); noHAE.flight(false);
    const auto unknown = noHAE.tick(3300);
    prepared(unknown);
    CHECK(!unknown.takeoffAltitudeValid && !unknown.mappedAltitudeValid);
    CHECK(noHAE.state.geodeticAltitudeValid && noHAE.state.geodeticAltitudeM == 2000);
    CHECK(u16(unknown.packet, 18) == 0); // No airborne HAE or MSL fallback.
    std::puts("PASS locked snapshot prerequisites, immutable coordinates/HAE, STRICT/LAB and golden 25-byte payload");
}

void blockedTimestampsAndCache()
{
    Pipeline stale(labPolicy()); stale.flight(); prepared(stale.tick(3300));
    stale.position(9000, 100000000, 200000000);
    const auto lost = stale.tick(9000);
    blocked(lost, RidSystemPreparationBlock::TIMESTAMP_GATE);
    CHECK(lost.gate.evidenceState == RidUtcEvidenceState::STALE);
    CHECK(stale.tracker.isLocked());

    Pipeline ambiguous(labPolicy()); ambiguous.flight(); prepared(ambiguous.tick(3300));
    ambiguous.time(4000, UTC + 1000000);
    ambiguous.position(4000, 100000000, 200000000);
    const auto jump = ambiguous.tick(4000);
    blocked(jump, RidSystemPreparationBlock::TIMESTAMP_GATE);
    CHECK(jump.gate.evidenceState == RidUtcEvidenceState::AMBIGUOUS);

    Pipeline unavailable(labPolicy()); unavailable.flight(); prepared(unavailable.tick(3300));
    unavailable.unavailableTime(3400);
    const auto invalid = unavailable.tick(3400);
    blocked(invalid, RidSystemPreparationBlock::TIMESTAMP_GATE);
    CHECK(invalid.gate.rejection == RidSystemTimestampRejection::UTC_UNAVAILABLE);

    // Actual evidence API with no GPI observation; an existing locked record
    // cannot supply or fabricate the missing current applicability event.
    RidUtcEvidence noGpi;
    noGpi.observeSystemTime(UTC + 4000000, 4000, 4000, true);
    noGpi.observeSystemTime(UTC + 5000000, 5000, 5000, true);
    noGpi.observeSystemTime(UTC + 6000000, 6000, 6000, true);
    RidSystemPreparation missing(labPolicy());
    const auto absent = missing.prepare(stale.tracker, noGpi.snapshot(6000), DroneStateV1(), 6000);
    blocked(absent, RidSystemPreparationBlock::TIMESTAMP_GATE);
    CHECK(absent.gate.rejection == RidSystemTimestampRejection::NO_GPI);

    Pipeline cache(labPolicy()); cache.flight(); prepared(cache.tick(3300));
    cache.position(4150, 100000000, 200000000, 3200);
    prepared(cache.tick(4150));
    cache.position(4200, 100000000, 200000000, 3200);
    const auto expired = cache.tick(4200);
    blocked(expired, RidSystemPreparationBlock::TIMESTAMP_GATE);
    // L1 source freshness now rejects the original event before the gate's
    // redundant cached-age check. Packet invalidation assertions stay intact.
    CHECK(expired.gate.rejection == RidSystemTimestampRejection::GPI_NOT_ACCEPTED);
    std::puts("PASS stale/ambiguous/missing UTC/GPI and persistent gate sample history without retained packets");
}

void flightsAndEncoderFailure()
{
    for (bool unencodable : {false, true})
    {
        Pipeline p(labPolicy()); p.flight(); const auto first = p.tick(3300); prepared(first);
        p.complete();
        const auto reset = p.tick(6000);
        blocked(reset, RidSystemPreparationBlock::NO_LOCKED_TAKEOFF);
        CHECK(!p.tracker.takeoffPosition().positionValid);
        p.secondFlight(unencodable ? 0 : 400000000, unencodable ? 0 : 500000000);
        const auto second = p.tick(6400);
        if (unencodable)
        {
            // Real tracker/mapper accept (0,0), while the safe encoder rejects
            // its wire Unknown representation. Never substitute airborne data.
            blocked(second, RidSystemPreparationBlock::ENCODER_REJECTED);
            CHECK(second.mapperAttempted && second.mappedPositionValid && second.mappedTimestampValid);
            CHECK(second.encoderAttempted && !second.encoderSuccess);
        }
        else
        {
            prepared(second);
            CHECK(i32(second.packet, 2) == 400000000 && i32(second.packet, 6) == 500000000);
            CHECK(u16(second.packet, 18) == 3800);
            CHECK(second.gate.timestampUtcUs == UTC + 6300000);
            CHECK(std::memcmp(first.packet, second.packet, 25) != 0);
        }
    }
    std::puts("PASS confirmed lifecycle reset, second-flight location/HAE and encoder-failure packet invalidation");
}

using Frame = std::array<uint8_t, 31>;
class FakeGap : public RidBleTransport
{
public:
    uint32_t now=0;
    uint32_t publicationNowMs() const override { return now; }
    std::deque<RidBleTransportEvent> events;
    Frame configured{};
    std::vector<Frame> started;
    int32_t begin() override { return 0; }
    int32_t configure(const uint8_t* data, size_t length) override
    {
        CHECK(length == 31);
        std::memcpy(configured.data(), data, 31);
        events.push_back({RidBleEventType::CONFIGURED, 0}); return 0;
    }
    int32_t start() override { events.push_back({RidBleEventType::STARTED, 0}); return 0; }
    int32_t stop() override { events.push_back({RidBleEventType::STOPPED, 0}); return 0; }
    bool poll(RidBleTransportEvent& event) override
    {
        if (events.empty()) return false;
        event = events.front(); events.pop_front();
        event.completedMs=now;event.timeAvailable=true; // Coherent fake GAP completion evidence.
        if (event.type == RidBleEventType::STARTED) started.push_back(configured);
        return true;
    }
};

void noBleIntegration()
{
    Pipeline p(labPolicy()); p.flight(); const auto system = p.tick(3300); prepared(system);
    uint8_t ad[31];
    CHECK(!RidBleLegacyFrame::encode(system.packet, system.packetLength, 0, ad, sizeof(ad)));
    // Development-only existing ID syntax fixture; no assignment is claimed.
    RidBasicIdV1 id;
    id.idType = RidBasicIdType::SERIAL_NUMBER;
    id.uaType = RidUaType::HELICOPTER_OR_MULTIROTOR;
    std::strcpy(id.uasId, "TEST4DEV1");
    FakeGap baselineGap, observedGap;
    RidBleBroadcaster baseline(baselineGap, id, RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001");
    RidBleBroadcaster observed(observedGap, id, RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001");
    CHECK(baseline.begin(3300) && observed.begin(3300));
    for (uint32_t now = 3300; now < 8300; now += 10)
    {
        if (now % 1000 == 0) { p.time(now); p.heartbeat(now, true); p.extended(now, true); }
        if (now % 500 == 0) p.position(now, 100000000, 200000000);
        const auto result = p.tick(now);
        CHECK(result.prepared);
        baselineGap.now=observedGap.now=now;
        baseline.update(now, p.state);
        observed.update(now, p.state);
    }
    CHECK(baseline.healthy() && observed.healthy());
    CHECK(baselineGap.started == observedGap.started && observedGap.started.size() > 6);
    unsigned basic = 0, location = 0, operatorId = 0;
    for (const auto& frame : observedGap.started)
    {
        CHECK(frame[0] == 0x1e && frame[1] == 0x16 && frame[2] == 0xfa && frame[3] == 0xff && frame[4] == 0x0d);
        CHECK(frame[6] == 0x02 || frame[6] == 0x12 || frame[6] == 0x52);
        if (frame[6] == 0x02) ++basic;
        if (frame[6] == 0x12) ++location;
        if (frame[6] == 0x52) ++operatorId;
    }
    CHECK(basic > 0 && location > 0 && operatorId > 0);
    std::puts("PASS fake GAP contains Basic/Location/Operator only; prepared System rejected by unchanged BLE frame builder");
}
} // namespace

int main()
{
    prerequisitesAndPayload();
    blockedTimestampsAndCache();
    flightsAndEncoderFailure();
    noBleIntegration();
    std::printf("System preparation: %u assertions, %u parsed MAVLink frames, %u failures\n", assertions, frames, failures);
    std::puts("Host-only integration: no RF/hardware claim; outgoing BLE Location/System pairing remains UNENFORCED.");
    return failures ? 1 : 0;
}
