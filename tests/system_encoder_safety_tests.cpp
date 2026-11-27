#include "RidSystemEncoder.h"
#include "RidSystemMapper.h"
#include "RidSystemTimestampGate.h"
#include "opendroneid.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <limits>
#include <type_traits>
#include <utility>

namespace
{
using Packet = std::array<uint8_t, 25>;
unsigned assertions = 0, failures = 0, comparisons = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

template<class Encoder> auto uncheckedApi(int) -> decltype(
    std::declval<const Encoder&>().encode(std::declval<const RidSystemMapped&>(),
                                         static_cast<uint8_t*>(nullptr)), std::true_type());
template<class> std::false_type uncheckedApi(...);
static_assert(!decltype(uncheckedApi<RidSystemEncoder>(0))::value, "No unchecked two-argument public API");
static_assert(std::is_same<decltype(std::declval<const RidSystemEncoder&>().encode(
    std::declval<const RidSystemMapped&>(), static_cast<uint8_t*>(nullptr), size_t(25))), bool>::value,
    "Checked API must report success/failure");
static_assert(RidSystemEncoder::MESSAGE_SIZE == 25, "25-byte System packet");

RidSystemSource sourceFixture()
{
    RidSystemSource source;
    source.operatorLocationType = RidOperatorLocationType::TAKEOFF;
    source.classificationType = RidClassificationType::EUROPEAN_UNION;
    source.operatorPositionValid = true;
    source.operatorLatitudeDeg = -35.3633513;
    source.operatorLongitudeDeg = 149.1652409;
    source.areaCount = 0x1234;
    source.areaRadiusM = 1230;
    source.areaCeilingValid = source.areaFloorValid = true;
    source.areaCeilingM = 2000;
    source.areaFloorM = -100;
    source.categoryEU = 2;
    source.classEU = 3;
    source.operatorAltitudeValid = true;
    source.operatorAltitudeM = 587;
    source.timestampValid = true;
    source.timestampUtcUs = UINT64_C(1851720696000000);
    return source;
}

RidSystemMapped fixture()
{
    return RidSystemMapper().map(sourceFixture());
}

float altitude(uint16_t code)
{
    return static_cast<float>(code) * 0.5f - 1000.0f;
}

Packet valid(const RidSystemMapped& mapped)
{
    uint8_t storage[64];
    std::memset(storage, 0xa5, sizeof(storage));
    CHECK(RidSystemEncoder().encode(mapped, storage + 1, sizeof(storage) - 1));
    CHECK(storage[0] == 0xa5);
    CHECK(std::all_of(storage + 26, storage + sizeof(storage), [](uint8_t b) { return b == 0xa5; }));
    Packet packet;
    std::copy(storage + 1, storage + 26, packet.begin());
    CHECK(packet[0] == 0x42 && (packet[1] & 0xe0) == 0 && packet[24] == 0);

    // Compare packing of valid, already-mapped values in the common supported
    // range. This does not equate Core C's broader validation/rounding policies.
    ODID_System_data data;
    odid_initSystemData(&data);
    data.OperatorLocationType = static_cast<ODID_operator_location_type_t>(mapped.operatorLocationTypeCode);
    data.ClassificationType = static_cast<ODID_classification_type_t>(mapped.classificationTypeCode);
    data.OperatorLatitude = static_cast<double>(mapped.operatorLatitudeCode) / 10000000.0;
    data.OperatorLongitude = static_cast<double>(mapped.operatorLongitudeCode) / 10000000.0;
    data.AreaCount = mapped.areaCountCode;
    data.AreaRadius = static_cast<uint16_t>(mapped.areaRadiusCode) * 10;
    data.AreaCeiling = altitude(mapped.areaCeilingCode);
    data.AreaFloor = altitude(mapped.areaFloorCode);
    data.CategoryEU = static_cast<ODID_category_EU_t>(mapped.categoryCode);
    data.ClassEU = static_cast<ODID_class_EU_t>(mapped.classCode);
    data.OperatorAltitudeGeo = altitude(mapped.operatorAltitudeCode);
    data.Timestamp = mapped.timestampCode;
    ODID_System_encoded reference;
    std::memset(&reference, 0xa5, sizeof(reference));
    CHECK(encodeSystemMessage(&reference, &data) == ODID_SUCCESS);
    CHECK(sizeof(reference) == 25 && std::memcmp(packet.data(), &reference, 25) == 0);
    ++comparisons;
    return packet;
}

void invalid(const RidSystemMapped& mapped)
{
    // Every failure must leave even an existing valid packet unchanged. A
    // future caller must check false and must not transmit the retained bytes.
    const Packet oldPacket = {{
        0x42, 0x04, 0x17, 0xfb, 0xeb, 0xea, 0x39, 0xcf, 0xe8, 0x58,
        0x34, 0x12, 0x7b, 0x70, 0x17, 0x08, 0x07, 0x23, 0x66, 0x0c,
        0x78, 0x56, 0x34, 0x12, 0
    }};
    for (size_t capacity : {size_t(0), size_t(24), size_t(25), size_t(63)})
    {
        uint8_t storage[64], before[64];
        std::memset(storage, 0x5a, sizeof(storage));
        std::copy(oldPacket.begin(), oldPacket.end(), storage + 1);
        std::memcpy(before, storage, sizeof(storage));
        CHECK(!RidSystemEncoder().encode(mapped, storage + 1, capacity));
        CHECK(std::memcmp(storage, before, sizeof(storage)) == 0);
    }
}

void buffersAndGolden()
{
    const auto mapped = fixture();
    const Packet expected = {{
        0x42, 0x04, 0x17, 0xfb, 0xeb, 0xea, 0x39, 0xcf, 0xe8, 0x58,
        0x34, 0x12, 0x7b, 0x70, 0x17, 0x08, 0x07, 0x23, 0x66, 0x0c,
        0x78, 0x56, 0x34, 0x12, 0
    }};
    CHECK(valid(mapped) == expected); // Independent Table 11 golden bytes.
    RidSystemEncoder encoder;
    for (size_t capacity = 0; capacity < 25; ++capacity)
    {
        uint8_t storage[64], before[64];
        std::memset(storage, 0xa5, sizeof(storage));
        std::memcpy(before, storage, sizeof(storage));
        CHECK(!encoder.encode(mapped, storage + 1, capacity));
        CHECK(std::memcmp(storage, before, sizeof(storage)) == 0);
    }
    for (size_t capacity : {size_t(0), size_t(24), size_t(25), size_t(100), std::numeric_limits<size_t>::max()})
        CHECK(!encoder.encode(mapped, nullptr, capacity));
    uint8_t exact[25];
    CHECK(encoder.encode(mapped, exact, sizeof(exact)));
    CHECK(std::memcmp(exact, expected.data(), sizeof(exact)) == 0);
    for (size_t capacity : {size_t(25), size_t(26), size_t(63)})
    {
        uint8_t storage[64]; std::memset(storage, 0xa5, sizeof(storage));
        CHECK(encoder.encode(mapped, storage + 1, capacity));
        CHECK(storage[0] == 0xa5 && std::memcmp(storage + 1, expected.data(), 25) == 0);
        CHECK(std::all_of(storage + 26, storage + 64, [](uint8_t b) { return b == 0xa5; }));
    }
    std::puts("PASS checked-only API, null/short/exact/large buffers, golden 25-byte layout and no tail writes");
}

void timestampAndPosition()
{
    auto m = fixture();
    m.timestampCode = 0;
    const auto epoch = valid(m);
    CHECK(epoch[20] == 0 && epoch[21] == 0 && epoch[22] == 0 && epoch[23] == 0);
    m.timestampCode = 0x7fffffff;
    const auto maximum = valid(m);
    CHECK(maximum[20] == 255 && maximum[21] == 255 && maximum[22] == 255 && maximum[23] == 127);
    m.timestampCode = 0x80000000; invalid(m);
    m.timestampCode = UINT32_MAX; invalid(m);
    for (uint32_t code : {UINT32_C(0), UINT32_C(1), UINT32_C(0x12345678), UINT32_C(0x7fffffff)})
    {
        m = fixture(); m.timestampValid = false; m.timestampCode = code; invalid(m);
    }
    m = fixture(); m.operatorPositionValid = false; invalid(m);
    invalid(RidSystemMapped());
    m = fixture(); m.operatorLatitudeCode = 0; valid(m); // Equator.
    m = fixture(); m.operatorLongitudeCode = 0; valid(m); // Prime meridian.
    m.operatorLatitudeCode = 0; invalid(m); // Table 1's pair is Unknown.
    for (int32_t latitude : {-900000000, 900000000})
    { m = fixture(); m.operatorLatitudeCode = latitude; valid(m); }
    for (int32_t longitude : {-1800000000, 1800000000})
    { m = fixture(); m.operatorLongitudeCode = longitude; valid(m); }
    for (int32_t latitude : {INT32_MIN, -900000001, 900000001, INT32_MAX})
    { m = fixture(); m.operatorLatitudeCode = latitude; invalid(m); }
    for (int32_t longitude : {INT32_MIN, -1800000001, 1800000001, INT32_MAX})
    { m = fixture(); m.operatorLongitudeCode = longitude; invalid(m); }
    std::puts("PASS timestamp flag/zero/max/range, required position, zero axes, bounds and Unknown coordinate pair");
}

void optionalAndConsistency()
{
    auto m = fixture(); m.operatorAltitudeValid = false; m.operatorAltitudeCode = 0;
    const auto unknown = valid(m);
    CHECK(unknown[18] == 0 && unknown[19] == 0);
    for (uint16_t code : {uint16_t(1), uint16_t(2000), uint16_t(3174), uint16_t(65535)})
    {
        m = fixture(); m.operatorAltitudeCode = code; valid(m);
        m.operatorAltitudeValid = false; invalid(m);
    }
    m = fixture(); m.operatorAltitudeCode = 0; invalid(m);
    m = fixture(); m.areaCeilingCode = m.areaFloorCode = 0; valid(m);
    m.areaCeilingCode = 65535; valid(m);
    m.areaFloorCode = 1; valid(m);
    m.areaCeilingCode = 0; valid(m);
    m = fixture(); m.areaCeilingCode = m.areaFloorCode = 2000; valid(m);
    m.areaCeilingCode = 1999; invalid(m);
    for (uint16_t count : {uint16_t(1), uint16_t(65000)})
    { m = fixture(); m.areaCountCode = count; valid(m); }
    for (uint16_t count : {uint16_t(0), uint16_t(65001), uint16_t(65535)})
    { m = fixture(); m.areaCountCode = count; invalid(m); }

    for (unsigned code = 0; code <= 255; ++code)
    {
        m = fixture(); m.operatorLocationTypeCode = static_cast<uint8_t>(code);
        if (code <= 2) valid(m); else invalid(m);
        m = fixture(); m.classificationTypeCode = static_cast<uint8_t>(code);
        if (code == 0) { m.categoryCode = m.classCode = 0; valid(m); }
        else if (code == 1) valid(m); else invalid(m);
        m = fixture(); m.categoryCode = static_cast<uint8_t>(code);
        if (code <= 3) valid(m); else invalid(m);
        m = fixture(); m.classCode = static_cast<uint8_t>(code);
        if (code <= 7) valid(m); else invalid(m);
        m = fixture(); m.areaRadiusCode = static_cast<uint8_t>(code);
        if (code <= 250) valid(m); else invalid(m);
    }
    m = fixture(); m.classificationTypeCode = 0; invalid(m);
    m.categoryCode = 0; invalid(m);
    m.classCode = 0; valid(m);

    // Previous mapper semantics remain the producer of encoded altitude/radius.
    auto source = sourceFixture();
    source.operatorAltitudeM = 31767.5f;
    source.areaRadiusM = 2500.0f;
    auto mapped = RidSystemMapper().map(source);
    const auto maximum = valid(mapped);
    CHECK(maximum[12] == 250 && maximum[18] == 255 && maximum[19] == 255);
    source.operatorAltitudeM = std::numeric_limits<float>::quiet_NaN();
    source.areaRadiusM = 2510.0f; // Fix #7 explicitly maps this to optional default 0.
    mapped = RidSystemMapper().map(source);
    CHECK(!mapped.operatorAltitudeValid && mapped.operatorAltitudeCode == 0 && mapped.areaRadiusCode == 0);
    valid(mapped); // Optional Unknown/default does not become mandatory HAE.
    std::puts("PASS optional HAE/area Unknowns, flag consistency, canonical ranges and reserved-field rejection");
}

void encodingIsNotEligibility()
{
    RidUtcEvidence evidence;
    constexpr uint64_t utc = UINT64_C(1700000000000000);
    evidence.observeSystemTime(utc, 1000, 1000, true);
    evidence.observeSystemTime(utc + 1000000, 2000, 2000, true);
    evidence.observeSystemTime(utc + 2000000, 3000, 3000, true);
    evidence.observePosition(3000, 3000, true);
    DroneStateV1 location;
    location.positionValid = true;
    location.positionUpdatedMs = 3000;
    RidSystemTimestampGate strict;
    const auto gateResult = strict.evaluate(evidence.snapshot(3000), location, 3000);
    CHECK(!gateResult.timestampValid && !gateResult.utcSourceExternallyVerified);
    CHECK(gateResult.rejection == RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
    auto source = sourceFixture();
    source.timestampUtcUs = utc + 2000000; // Explicit host fixture, not a passed gate result.
    uint8_t packet[25];
    CHECK(RidSystemEncoder().encode(RidSystemMapper().map(source), packet, sizeof(packet)));
    CHECK(evidence.snapshot(3000).sourceQuality == RidUtcSourceQuality::UNVERIFIED);
    std::puts("PASS encoding can succeed while STRICT gate rejects; no source-quality or locked-snapshot claim");
}
} // namespace

int main()
{
    buffersAndGolden();
    timestampAndPosition();
    optionalAndConsistency();
    encodingIsNotEligibility();
    std::printf("System encoder safety: %u assertions, %u complete Core C packet comparisons, %u failures\n",
                assertions, comparisons, failures);
    std::puts("Core C comparison covers valid common representations, not intentionally stricter eligibility/range policies.");
    return failures ? 1 : 0;
}
