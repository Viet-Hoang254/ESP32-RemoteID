#include "RidSystemMapper.h"
#include "RidSystemEncoder.h"
#include "opendroneid.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

namespace
{
unsigned assertions = 0, failures = 0, comparisons = 0, referenceDifferences = 0;

void check(bool value, const std::string& label)
{
    ++assertions;
    if (!value)
    {
        ++failures;
        std::printf("FAIL: %s\n", label.c_str());
    }
}

RidSystemSource representativeSource()
{
    RidSystemSource source;
    source.operatorLocationType = RidOperatorLocationType::DYNAMIC;
    source.classificationType = RidClassificationType::EUROPEAN_UNION;
    source.operatorPositionValid = true;
    source.operatorLatitudeDeg = -35.3633513;
    source.operatorLongitudeDeg = 149.1652409;
    source.areaCount = 42;
    source.areaCeilingValid = source.areaFloorValid = true;
    source.areaCeilingM = 2000.0f;
    source.areaFloorM = -100.0f;
    source.operatorAltitudeValid = true;
    source.operatorAltitudeM = 587.0f;
    source.categoryEU = 2;
    source.classEU = 3;
    source.timestampValid = true;
    source.timestampUtcUs = UINT64_C(1700000000123456);
    return source;
}

void checkRadius(float radius, uint8_t expected, const std::string& label)
{
    RidSystemSource source = representativeSource();
    const auto baseline = RidSystemMapper().map(source);
    uint8_t baselinePacket[25];
    check(RidSystemEncoder().encode(baseline, baselinePacket, sizeof(baselinePacket)),
          label + ": checked baseline encoding succeeds");
    source.areaRadiusM = radius;
    const auto mapped = RidSystemMapper().map(source);
    check(mapped.areaRadiusCode == expected, label + ": radius code");
    check(mapped.areaRadiusCode <= 250, label + ": verified encoded range");
    check(mapped.operatorPositionValid == baseline.operatorPositionValid &&
          mapped.operatorAltitudeValid == baseline.operatorAltitudeValid &&
          mapped.timestampValid == baseline.timestampValid, label + ": other validity unchanged");
    check(source.timestampUtcUs == UINT64_C(1700000000123456) &&
          source.operatorAltitudeM == 587.0f && source.areaCount == 42,
          label + ": original source untouched");

    uint8_t guarded[27];
    std::memset(guarded, 0xa5, sizeof(guarded));
    check(RidSystemEncoder().encode(mapped, guarded + 1, 25), label + ": checked encoding succeeds");
    const uint8_t* packet = guarded + 1;
    check(guarded[0] == 0xa5 && guarded[26] == 0xa5, label + ": exactly 25 bytes written");
    check(packet[12] == expected, label + ": byte 12");
    for (unsigned byte = 0; byte < 25; ++byte)
        if (byte != 12)
            check(packet[byte] == baselinePacket[byte], label + ": unaffected byte " + std::to_string(byte));
}

void compareGrid(uint16_t radius, uint8_t expected)
{
    RidSystemSource source;
    source.areaRadiusM = static_cast<float>(radius);
    // Supply the checked encoder's independent position/timestamp prerequisites.
    source.operatorPositionValid = true;
    source.operatorLatitudeDeg = 1.0;
    source.operatorLongitudeDeg = 2.0;
    source.timestampValid = true;
    source.timestampUtcUs = UINT64_C(1546300800000000); // Valid epoch code zero.
    uint8_t packet[25];
    check(RidSystemEncoder().encode(RidSystemMapper().map(source), packet, sizeof(packet)),
          "checked grid encoding succeeds");
    ODID_System_data data;
    odid_initSystemData(&data);
    data.AreaRadius = radius;
    data.OperatorLatitude = 1.0;
    data.OperatorLongitude = 2.0;
    ODID_System_encoded reference;
    std::memset(&reference, 0xa5, sizeof(reference));
    check(encodeSystemMessage(&reference, &data) == ODID_SUCCESS, "Core C grid encoding succeeds");
    check(sizeof(reference) == 25 && packet[12] == expected, "grid code and payload length");
    check(std::memcmp(packet, &reference, 25) == 0, "complete exact-grid Core C packet");
    ++comparisons;
}
} // namespace

int main()
{
    static_assert(RidSystemEncoder::MESSAGE_SIZE == 25, "25-byte System payload");
    RidSystemSource defaults;
    check(defaults.areaRadiusM == 0.0f, "default physical radius is zero");
    check(RidSystemMapper().map(defaults).areaRadiusCode == 0, "default maps to code zero");
    const float infinity = std::numeric_limits<float>::infinity();
    struct RadiusCase { const char* name; float radius; uint8_t expected; };
    // Table 11 verifies 10 m/unit and a 2.5 km maximum. Nearest rounding
    // (half up) and invalid->default 0 are documented firmware policies.
    const RadiusCase cases[] = {
        {"zero", 0.0f, 0}, {"negative zero remains valid zero", -0.0f, 0},
        {"smallest positive float", std::numeric_limits<float>::denorm_min(), 0},
        {"fraction 0.1 m", 0.1f, 0}, {"fraction 1 m", 1.0f, 0},
        {"below first half step", 4.9f, 0},
        {"float immediately below 5 m", std::nextafter(5.0f, -infinity), 0},
        {"first half step", 5.0f, 1},
        {"float immediately above 5 m", std::nextafter(5.0f, infinity), 1},
        {"fraction below one unit", 9.99f, 1}, {"one unit", 10.0f, 1},
        {"below second half step", 14.9f, 1},
        {"float immediately below 15 m", std::nextafter(15.0f, -infinity), 1},
        {"second half step", 15.0f, 2},
        {"float immediately above 15 m", std::nextafter(15.0f, infinity), 2},
        {"normal fractional radius", 123.4f, 12}, {"normal half step", 125.0f, 13},
        {"normal radius", 1000.0f, 100},
        {"code 248", 2480.0f, 248}, {"one unit below maximum", 2490.0f, 249},
        {"float below final half step", std::nextafter(2495.0f, -infinity), 249},
        {"final half step", 2495.0f, 250},
        {"float above final half step", std::nextafter(2495.0f, infinity), 250},
        {"fraction just below maximum", 2499.9f, 250},
        {"float below maximum", std::nextafter(2500.0f, -infinity), 250},
        {"exact ASTM maximum", 2500.0f, 250},
        {"float above maximum is invalid before rounding", std::nextafter(2500.0f, infinity), 0},
        {"one unit above maximum / code 251 not supported", 2510.0f, 0},
        {"code 252 not supported", 2520.0f, 0}, {"code 253 not supported", 2530.0f, 0},
        {"code 254 not supported", 2540.0f, 0}, {"code 255 not supported", 2550.0f, 0},
        {"above uint8 capacity", 2560.0f, 0},
        {"very large finite float", std::numeric_limits<float>::max(), 0},
        {"negative fraction", -0.001f, 0}, {"negative radius", -10.0f, 0},
        {"lowest finite float", std::numeric_limits<float>::lowest(), 0},
        {"NaN", std::numeric_limits<float>::quiet_NaN(), 0},
        {"positive infinity", infinity, 0}, {"negative infinity", -infinity, 0}
    };
    for (const auto& c : cases) checkRadius(c.radius, c.expected, c.name);

    for (uint16_t code = 0; code <= 250; ++code)
        compareGrid(static_cast<uint16_t>(code * 10), static_cast<uint8_t>(code));

    // Every positive half-step rounds up under our selected policy, while
    // the nearest float on either side must remain on its respective side.
    for (unsigned lower = 0; lower < 250; ++lower)
    {
        const float half = static_cast<float>(lower * 10 + 5);
        checkRadius(std::nextafter(half, -infinity), static_cast<uint8_t>(lower), "half-step below");
        checkRadius(half, static_cast<uint8_t>(lower + 1), "half-step tie");
        checkRadius(std::nextafter(half, infinity), static_cast<uint8_t>(lower + 1), "half-step above");
    }

    // The pinned secondary reference permits 2550 m and floors integer-meter
    // input. These differences do not override Table 11 or our stated policy.
    for (uint16_t code = 251; code <= 255; ++code)
    {
        const uint16_t radius = static_cast<uint16_t>(code * 10);
        ODID_System_data data; odid_initSystemData(&data); data.AreaRadius = radius;
        ODID_System_encoded reference;
        check(encodeSystemMessage(&reference, &data) == ODID_SUCCESS, "Core C permits wider range");
        check(reference.AreaRadius == code, "Core C uses codes beyond Table 11 range");
        RidSystemSource source; source.areaRadiusM = radius;
        check(RidSystemMapper().map(source).areaRadiusCode == 0, "project omits out-of-range value as default");
        ++referenceDifferences;
    }
    ODID_System_data data; odid_initSystemData(&data); data.AreaRadius = 15;
    ODID_System_encoded reference;
    check(encodeSystemMessage(&reference, &data) == ODID_SUCCESS && reference.AreaRadius == 1,
          "Core C integer division floors 15 m");
    RidSystemSource source; source.areaRadiusM = 15.0f;
    check(RidSystemMapper().map(source).areaRadiusCode == 2, "firmware nearest policy maps 15 m to 2");
    ++referenceDifferences;

    std::printf("System Area Radius: %u assertions, %u exact-grid Core C packet comparisons, %u documented reference differences, %u failures\n",
                assertions, comparisons, referenceDifferences, failures);
    std::puts("Policy: 0..2500 m, 10 m/unit, nearest with halves up; invalid input -> optional field default 0.");
    std::puts("Default 0 is not a new Unknown sentinel; no separate radius-validity flag exists.");
    return failures ? 1 : 0;
}
