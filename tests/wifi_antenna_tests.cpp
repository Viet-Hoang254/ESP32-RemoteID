#include "RidWifiBroadcaster.h"
#include "RidWifiFrameBuilder.h"
#include "RidAuthProvider.h"
#include "opendroneid.h"

#include <cstdio>
#include <cstring>
#include <vector>

namespace
{
unsigned assertions = 0, failures = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    if (failures < 25) std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

struct FakeWifiTransport : public RidWifiTransport
{
    uint32_t clockMs = 1000;
    uint8_t mac[6] = {0x24, 0x0A, 0xC4, 0x11, 0x22, 0x33};
    uint8_t configuredChannel = 0;
    int8_t configuredPower = 0;
    int32_t nextTxError = 0;

    struct TxRecord
    {
        uint32_t atMs;
        std::vector<uint8_t> frame;
    };
    std::vector<TxRecord> frames;

    int32_t begin(uint8_t channel, int8_t maxTxPowerQuarterDbm) override
    {
        configuredChannel = channel;
        configuredPower = maxTxPowerQuarterDbm;
        return 0;
    }
    int32_t transmitFrame(const uint8_t* frame, size_t length) override
    {
        if (nextTxError != 0)
        {
            const int32_t err = nextTxError;
            nextTxError = 0;
            return err;
        }
        TxRecord rec;
        rec.atMs = clockMs;
        rec.frame.assign(frame, frame + length);
        frames.push_back(rec);
        return 0;
    }
    bool getMacAddress(uint8_t outMac[6]) const override
    {
        std::memcpy(outMac, mac, 6);
        return true;
    }
    int8_t txPowerQuarterDbm() const override { return configuredPower; }
    uint32_t nowMs() const override { return clockMs; }
};

DroneStateV1 makeSampleState()
{
    DroneStateV1 s;
    s.operationalStatus = RidOperationalStatus::AIRBORNE;
    s.operationalStatusValid = true;
    s.latitudeDeg = 10.7725140;
    s.longitudeDeg = 106.6582310;
    s.positionValid = true;
    s.heightM = 50.2f;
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
    // 1. Antenna config bounds
    CHECK(RidAntennaConfig::bleLevelToDbm(0) == -12);
    CHECK(RidAntennaConfig::bleLevelToDbm(7) == 9);
    CHECK(RID_WIFI_CHANNEL == 6);
    CHECK(RID_WIFI_TX_POWER_QDBM == 78);

    // 2. Wi-Fi Broadcaster with Location + Basic + Operator + Self-ID + 2-page Auth
    FakeWifiTransport wifi;
    RidBasicIdV1 id;
    id.idType = RidBasicIdType::SERIAL_NUMBER;
    id.uaType = RidUaType::HELICOPTER_OR_MULTIROTOR;
    std::strcpy(id.uasId, "TEST4DEV1");

    RidAuthProvider auth(RidAuthType::UAS_ID_SIGNATURE, RidAuthSigningMode::HMAC_SHA256, 4000);
    CHECK(auth.begin());

    RidWifiBroadcaster broadcaster(wifi, id);
    CHECK(broadcaster.setOperatorId(RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001"));
    CHECK(broadcaster.setSelfId(RidSelfIdDescType::TEXT, "ESP32 RemoteID UAV"));
    broadcaster.setAuthSource(&auth);
    CHECK(broadcaster.begin(1000));
    CHECK(wifi.configuredChannel == 6);
    CHECK(wifi.configuredPower == 78);

    DroneStateV1 state = makeSampleState();

    // Update Auth snapshot before Wi-Fi update (as main loop does)
    RidAuthInputs authInputs;
    authInputs.hasBasicId = true;
    CHECK(RidBasicIdEncoder().encode(id, authInputs.basicIdPacket, 25) == RidBasicIdEncodeResult::SUCCESS);
    authInputs.unixTimestampValid = true;
    authInputs.unixTimestampSeconds = 1796342400ULL;
    CHECK(auth.update(1000, authInputs));

    // Simulate 1.2 seconds at 50 ms ticks
    for (uint32_t t = 1000; t <= 2200; t += 50)
    {
        wifi.clockMs = t;
        broadcaster.update(t, state);
    }

    const RidWifiDiagnostics diag = broadcaster.diagnostics();
    CHECK(diag.healthy);
    CHECK(diag.beaconTxCount == 7);     // t = 1000, 1200, 1400, 1600, 1800, 2000, 2200
    CHECK(diag.nanActionTxCount == 7);
    CHECK(diag.nanSyncTxCount == 3);    // t = 1000, 1500, 2000
    CHECK(diag.txErrorCount == 0);
    CHECK(diag.lastPackMessageCount == 6); // Location + Basic + Operator + Self-ID + Auth p0 + Auth p1
    CHECK(std::strcmp(diag.ssid, "RID-TEST4DEV1") == 0);

    // 3. Parse emitted 802.11 frames and verify OpenDroneID payloads via Core C
    size_t beaconCount = 0, nanSyncCount = 0, nanActionCount = 0;
    for (const auto& rec : wifi.frames)
    {
        const auto& f = rec.frame;
        CHECK(f.size() >= 63);
        if (f[0] == 0x80 && f[1] == 0x00)
        {
            // Check if NAN Sync Beacon (BSSID = 50:6F:9A:01:00:FF) or OpenDroneID Beacon
            if (f[16] == 0x50 && f[17] == 0x6F && f[18] == 0x9A &&
                f[19] == 0x01 && f[20] == 0x00 && f[21] == 0xFF)
            {
                ++nanSyncCount;
                CHECK(f.size() == 63);
                CHECK(f[36] == 0xDD && f[37] == 0x19 &&
                      f[38] == 0x50 && f[39] == 0x6F && f[40] == 0x9A && f[41] == 0x13);
            }
            else
            {
                ++beaconCount;
                // Find Vendor Specific IE 0xDD with OUI FA:0B:BC type 0x0D
                size_t pos = 36;
                bool foundVendorIe = false;
                while (pos + 2 <= f.size())
                {
                    const uint8_t tag = f[pos];
                    const uint8_t len = f[pos + 1];
                    CHECK(pos + 2 + len <= f.size());
                    if (tag == 0xDD && len >= 8 &&
                        f[pos + 2] == 0xFA && f[pos + 3] == 0x0B && f[pos + 4] == 0xBC && f[pos + 5] == 0x0D)
                    {
                        foundVendorIe = true;
                        const uint8_t* packPtr = &f[pos + 7];
                        const size_t packLen = len - 5;
                        CHECK(packLen == 3 + 6 * 25);

                        ODID_MessagePack_encoded packEnc;
                        std::memset(&packEnc, 0, sizeof(packEnc));
                        std::memcpy(&packEnc, packPtr, packLen);
                        ODID_UAS_Data decoded;
                        odid_initUasData(&decoded);
                        CHECK(decodeMessagePack(&decoded, &packEnc) == ODID_SUCCESS);
                        CHECK(decoded.BasicIDValid[0] == 1);
                        CHECK(decoded.LocationValid == 1);
                        CHECK(decoded.OperatorIDValid == 1);
                        CHECK(decoded.SelfIDValid == 1);
                        CHECK(decoded.AuthValid[0] == 1 && decoded.AuthValid[1] == 1);
                        CHECK(std::strcmp(decoded.OperatorID.OperatorId, "VN.OP2026840001") == 0);
                        CHECK(std::strcmp(decoded.SelfID.Desc, "ESP32 RemoteID UAV") == 0);
                    }
                    pos += 2 + len;
                }
                CHECK(foundVendorIe);
            }
        }
        else if (f[0] == 0xD0 && f[1] == 0x00)
        {
            ++nanActionCount;
            // Verify NAN Public Action + SDA + SDEA
            CHECK(f[4] == 0x51 && f[5] == 0x6F && f[6] == 0x9A &&
                  f[7] == 0x01 && f[8] == 0x00 && f[9] == 0x00);
            CHECK(f[24] == 0x04 && f[25] == 0x09 &&
                  f[26] == 0x50 && f[27] == 0x6F && f[28] == 0x9A && f[29] == 0x13);
            CHECK(f[30] == 0x03); // SDA
            const uint8_t* packPtr = &f[44];
            ODID_MessagePack_encoded packEnc;
            std::memset(&packEnc, 0, sizeof(packEnc));
            std::memcpy(&packEnc, packPtr, 3 + 6 * 25);
            ODID_UAS_Data decoded;
            odid_initUasData(&decoded);
            CHECK(decodeMessagePack(&decoded, &packEnc) == ODID_SUCCESS);
            CHECK(decoded.BasicIDValid[0] == 1 && decoded.LocationValid == 1 &&
                  decoded.OperatorIDValid == 1 && decoded.SelfIDValid == 1 &&
                  decoded.AuthValid[0] == 1 && decoded.AuthValid[1] == 1);
        }
    }

    CHECK(beaconCount == 7);
    CHECK(nanSyncCount == 3);
    CHECK(nanActionCount == 7);

    // 4. Error handling when RF TX fails
    wifi.nextTxError = -1;
    wifi.clockMs = 2400;
    broadcaster.update(2400, state);
    CHECK(broadcaster.diagnostics().txErrorCount == 1);

    // 5. Rejections on FrameBuilder
    uint8_t dummyFrame[64];
    size_t outLen = 0;
    uint8_t badPack[10] = {};
    CHECK(!RidWifiFrameBuilder::buildBeaconFrame(wifi.mac, "RID", 0, 0, 0, 0, badPack, 10, dummyFrame, sizeof(dummyFrame), &outLen));
    CHECK(!RidWifiFrameBuilder::buildBeaconFrame(wifi.mac, "RID", 14, 0, 0, 0, badPack, 10, dummyFrame, sizeof(dummyFrame), &outLen));
    CHECK(!RidWifiFrameBuilder::buildNanSyncBeaconFrame(nullptr, 0, 0, dummyFrame, sizeof(dummyFrame), &outLen));
    CHECK(!RidWifiFrameBuilder::buildNanActionFrame(wifi.mac, 0, 0, 0, badPack, 10, dummyFrame, sizeof(dummyFrame), &outLen));

    std::printf("Wi-Fi Antenna: %u assertions, %u 802.11 frames (%u beacons, %u NAN sync, %u NAN action), %u failures\n",
                assertions, static_cast<unsigned>(wifi.frames.size()),
                static_cast<unsigned>(beaconCount), static_cast<unsigned>(nanSyncCount),
                static_cast<unsigned>(nanActionCount), failures);
    return failures ? 1 : 0;
}
