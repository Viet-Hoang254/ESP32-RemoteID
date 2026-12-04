#include "RidMessagePackEncoder.h"
#include "RidBasicIdEncoder.h"
#include "RidLocationEncoder.h"
#include "RidLocationMapper.h"
#include "RidAuthEncoder.h"
#include "RidSelfIdEncoder.h"
#include "RidOperatorIdEncoder.h"
#include "opendroneid.h"

#include <cstdio>
#include <cstring>

namespace
{
unsigned assertions = 0, failures = 0, comparisons = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    if (failures < 20) std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)
} // namespace

int main()
{
    uint8_t msgs[6][25];
    // 0: Basic ID
    RidBasicIdV1 basic;
    basic.idType = RidBasicIdType::SERIAL_NUMBER;
    basic.uaType = RidUaType::HELICOPTER_OR_MULTIROTOR;
    std::strcpy(basic.uasId, "TEST4DEV1");
    CHECK(RidBasicIdEncoder().encode(basic, msgs[0], 25) == RidBasicIdEncodeResult::SUCCESS);

    // 1: Location
    DroneStateV1 state;
    state.operationalStatus = RidOperationalStatus::AIRBORNE;
    state.operationalStatusValid = true;
    state.latitudeDeg = 10.7725;
    state.longitudeDeg = 106.6582;
    state.positionValid = true;
    state.heightM = 50.0f;
    state.heightValid = true;
    RidLocationMapped mapped = RidLocationMapper().map(state);
    RidLocationEncoder().encode(mapped, msgs[1]);

    // 2: Auth page 0
    const uint8_t sig[] = {1, 2, 3, 4, 5, 6, 7, 8};
    CHECK(RidAuthEncoder().encodePage(RidAuthType::UAS_ID_SIGNATURE, 0, 123456U, sig, sizeof(sig), msgs[2]));

    // 3: Self-ID
    CHECK(RidSelfIdEncoder().encode(RidSelfIdDescType::TEXT, "ESP32 RemoteID UAV", msgs[3]));

    // 4: Operator ID
    CHECK(RidOperatorIdEncoder().encode(RidOperatorIdType::OPERATOR_ID, "VN.OP2026840001", msgs[4]));

    uint8_t packOut[RidMessagePackEncoder::MAX_PACK_SIZE];
    size_t packLen = 0;
    CHECK(RidMessagePackEncoder().encode(msgs, 5, packOut, sizeof(packOut), &packLen));
    CHECK(packLen == 3 + 5 * 25);
    CHECK(packOut[0] == 0xF2);
    CHECK(packOut[1] == 25);
    CHECK(packOut[2] == 5);

    // Compare against Core C
    ODID_MessagePack_data refData;
    odid_initMessagePackData(&refData);
    refData.SingleMessageSize = 25;
    refData.MsgPackSize = 5;
    for (int i = 0; i < 5; ++i)
    {
        std::memcpy(refData.Messages[i].rawData, msgs[i], 25);
    }
    ODID_MessagePack_encoded refEncoded;
    std::memset(&refEncoded, 0, sizeof(refEncoded));
    CHECK(encodeMessagePack(&refEncoded, &refData) == ODID_SUCCESS);
    CHECK(std::memcmp(packOut, &refEncoded, packLen) == 0);
    ++comparisons;

    ODID_UAS_Data decoded;
    odid_initUasData(&decoded);
    CHECK(decodeMessagePack(&decoded, &refEncoded) == ODID_SUCCESS);
    CHECK(decoded.BasicIDValid[0] == 1);
    CHECK(decoded.LocationValid == 1);
    CHECK(decoded.AuthValid[0] == 1);
    CHECK(decoded.SelfIDValid == 1);
    CHECK(decoded.OperatorIDValid == 1);
    CHECK(std::strcmp(decoded.OperatorID.OperatorId, "VN.OP2026840001") == 0);
    CHECK(std::strcmp(decoded.SelfID.Desc, "ESP32 RemoteID UAV") == 0);

    // Rejections
    CHECK(!RidMessagePackEncoder().encode(nullptr, 1, packOut, sizeof(packOut), &packLen));
    CHECK(!RidMessagePackEncoder().encode(msgs, 0, packOut, sizeof(packOut), &packLen));
    CHECK(!RidMessagePackEncoder().encode(msgs, 10, packOut, sizeof(packOut), &packLen));
    CHECK(!RidMessagePackEncoder().encode(msgs, 5, packOut, 3 + 5 * 25 - 1, &packLen));

    // Reject duplicate Location
    uint8_t dupLoc[2][25];
    std::memcpy(dupLoc[0], msgs[1], 25);
    std::memcpy(dupLoc[1], msgs[1], 25);
    CHECK(!RidMessagePackEncoder().encode(dupLoc, 2, packOut, sizeof(packOut), &packLen));

    // Reject nested pack (0xF2)
    uint8_t nested[1][25];
    std::memset(nested[0], 0, 25);
    nested[0][0] = 0xF2;
    CHECK(!RidMessagePackEncoder().encode(nested, 1, packOut, sizeof(packOut), &packLen));

    std::printf("Message Pack: %u assertions, %u OpenDroneID comparisons, %u failures\n",
                assertions, comparisons, failures);
    return failures ? 1 : 0;
}
