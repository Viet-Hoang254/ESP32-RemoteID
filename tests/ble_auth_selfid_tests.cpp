#include "RidBleBroadcaster.h"
#include "RidAuthProvider.h"
#include "RidSelfIdConfig.h"
#include "opendroneid.h"

#include <cstdio>
#include <cstring>
#include <vector>

namespace
{
unsigned assertions = 0, failures = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    if (failures < 25) std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

struct FakeGapTransport : public RidBleTransport
{
    uint32_t clockMs = 1000;
    uint8_t lastConfig[31] = {};
    bool hasConfig = false;
    enum Pending { NONE, CONFIG, START, STOP } pending = NONE;
    uint32_t pendingDueMs = 0;

    struct FrameRecord
    {
        uint32_t atMs;
        uint8_t frame[31];
    };
    std::vector<FrameRecord> starts;

    int32_t begin() override { return 0; }
    int32_t configure(const uint8_t* data, size_t length) override
    {
        if (length != 31) return -1;
        std::memcpy(lastConfig, data, 31);
        hasConfig = true;
        pending = CONFIG;
        pendingDueMs = clockMs + 5;
        return 0;
    }
    int32_t start() override
    {
        pending = START;
        pendingDueMs = clockMs + 5;
        return 0;
    }
    int32_t stop() override
    {
        pending = STOP;
        pendingDueMs = clockMs + 5;
        return 0;
    }
    bool poll(RidBleTransportEvent& event) override
    {
        if (pending == NONE || clockMs < pendingDueMs) return false;
        const Pending done = pending;
        pending = NONE;
        event.status = 0;
        event.completedMs = clockMs;
        event.timeAvailable = true;
        if (done == CONFIG) event.type = RidBleEventType::CONFIGURED;
        else if (done == START)
        {
            event.type = RidBleEventType::STARTED;
            FrameRecord rec;
            rec.atMs = clockMs;
            std::memcpy(rec.frame, lastConfig, 31);
            starts.push_back(rec);
        }
        else event.type = RidBleEventType::STOPPED;
        return true;
    }
    uint32_t publicationNowMs() const override { return clockMs; }
};

DroneStateV1 makeSampleState()
{
    DroneStateV1 s;
    s.operationalStatus = RidOperationalStatus::AIRBORNE;
    s.operationalStatusValid = true;
    s.latitudeDeg = 10.7725;
    s.longitudeDeg = 106.6582;
    s.positionValid = true;
    s.heightM = 50.0f;
    s.heightValid = true;
    s.horizontalSpeedMps = 8.5f;
    s.horizontalSpeedValid = true;
    s.trackDirectionDeg = 142.0f;
    s.trackDirectionValid = true;
    s.locationTimestampUtcUs = 1796342400ULL * 1000000ULL;
    s.locationTimestampValid = true;
    return s;
}
} // namespace

int main()
{
    FakeGapTransport gap;
    RidBasicIdV1 id;
    id.idType = RidBasicIdType::SERIAL_NUMBER;
    id.uaType = RidUaType::HELICOPTER_OR_MULTIROTOR;
    std::strcpy(id.uasId, "TEST4DEV1");

    RidAuthProvider auth(RidAuthType::UAS_ID_SIGNATURE, RidAuthSigningMode::HMAC_SHA256, 4000);
    CHECK(auth.begin());

    RidBleBroadcaster broadcaster(gap, id, RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001");
    CHECK(broadcaster.setSelfId(RidSelfIdDescType::TEXT, "ESP32 RemoteID UAV"));
    CHECK(broadcaster.setAuthSource(&auth));
    CHECK(broadcaster.begin(1000));
    CHECK(broadcaster.selfIdAvailable());

    DroneStateV1 state = makeSampleState();
    for (uint32_t t = 1000; t <= 12000; t += 10)
    {
        gap.clockMs = t;
        state.locationTimestampUtcUs = (1796342400ULL + (t / 1000U)) * 1000000ULL;
        broadcaster.update(t, state);
    }

    CHECK(broadcaster.healthy());

    size_t counts[6] = {0, 0, 0, 0, 0, 0};
    std::vector<std::pair<uint8_t, uint8_t>> authFrames; // (page, counter)
    ODID_UAS_Data decoded;
    odid_initUasData(&decoded);

    for (const auto& rec : gap.starts)
    {
        CHECK(rec.frame[0] == 0x1e && rec.frame[1] == 0x16 &&
              rec.frame[2] == 0xfa && rec.frame[3] == 0xff && rec.frame[4] == 0x0d);
        const uint8_t counter = rec.frame[5];
        const uint8_t wireType = rec.frame[6] >> 4;
        CHECK(wireType <= 5);
        ++counts[wireType];

        const ODID_messagetype_t dt = decodeOpenDroneID(&decoded, rec.frame + 6);
        CHECK(static_cast<uint8_t>(dt) == wireType);

        if (wireType == 2)
        {
            const uint8_t page = rec.frame[7] & 0x0F;
            authFrames.push_back({page, counter});
        }
    }

    CHECK(counts[0] >= 4); // Basic ID
    CHECK(counts[1] >= 16); // Location
    CHECK(counts[2] >= 4); // Auth (at least 2 page sets of 2 pages)
    CHECK(counts[3] >= 4); // Self-ID
    CHECK(counts[5] >= 4); // Operator ID
    CHECK(std::strcmp(decoded.SelfID.Desc, "ESP32 RemoteID UAV") == 0);
    CHECK(std::strcmp(decoded.OperatorID.OperatorId, "VN.OP2026840001") == 0);

    // Verify BUR0060: Page 0 and Page 1 of the same Auth page set have the SAME counter,
    // and the next page set has counter + 1!
    CHECK(authFrames.size() >= 4);
    CHECK(authFrames[0].first == 0 && authFrames[1].first == 1);
    CHECK(authFrames[0].second == authFrames[1].second);
    CHECK(authFrames[2].first == 0 && authFrames[3].first == 1);
    CHECK(authFrames[2].second == authFrames[3].second);
    CHECK(static_cast<uint8_t>(authFrames[0].second + 1) == authFrames[2].second);

    std::printf("BLE Auth + Self-ID: %u assertions, %u total frames (%u auth), 0x%x failures\n",
                assertions, static_cast<unsigned>(gap.starts.size()),
                static_cast<unsigned>(authFrames.size()), failures);
    return failures ? 1 : 0;
}
