#include "RidSystemMapper.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace
{
unsigned assertions = 0, failures = 0;

void check(bool condition, const std::string& label)
{
    ++assertions;
    if (!condition)
    {
        ++failures;
        std::printf("FAIL: %s\n", label.c_str());
    }
}

struct AltitudeCase
{
    const char* name;
    float altitudeM;
    bool valid;
    uint16_t expectedCode;
};
} // namespace

int main()
{
    const float infinity = std::numeric_limits<float>::infinity();
    // Explicit expected codes follow the requested altitude policy. The same
    // public mapper exercises the shared helper for all three altitude fields.
    const AltitudeCase cases[] = {
        {"normal 587 m", 587.0f, true, 3174},
        {"round down", 587.125f, true, 3174},
        {"half-step rounds up", 587.25f, true, 3175},
        {"maximum", 31767.5f, true, 65535},
        {"old maximum", 31767.0f, true, 65534},
        {"nearest float below maximum", std::nextafter(31767.5f, -infinity), true, 65535},
        {"above maximum", 31768.0f, true, 0},
        {"nearest float above maximum", std::nextafter(31767.5f, infinity), true, 0},
        {"lower boundary", -1000.0f, true, 0},
        {"below lower boundary", -1000.5f, true, 0},
        {"nearest float below lower boundary", std::nextafter(-1000.0f, -infinity), true, 0},
        {"lowest representable known altitude", -999.5f, true, 1},
        {"nearest float above lower boundary", std::nextafter(-1000.0f, infinity), true, 1},
        {"valid near lower boundary", -999.99f, true, 1},
        {"invalid source flag", 587.0f, false, 0},
        {"invalid source flag at maximum", 31767.5f, false, 0},
        {"NaN", std::numeric_limits<float>::quiet_NaN(), true, 0},
        {"positive infinity", infinity, true, 0},
        {"negative infinity", -infinity, true, 0},
        {"largest finite float", std::numeric_limits<float>::max(), true, 0},
        {"lowest finite float", std::numeric_limits<float>::lowest(), true, 0}
    };
    RidSystemMapper mapper;
    for (const auto& c : cases)
    {
        RidSystemSource source;
        source.operatorAltitudeM = source.areaCeilingM = source.areaFloorM = c.altitudeM;
        source.operatorAltitudeValid = source.areaCeilingValid = source.areaFloorValid = c.valid;
        const RidSystemMapped mapped = mapper.map(source);
        check(mapped.operatorAltitudeCode == c.expectedCode, std::string(c.name) + ": operator code");
        check(mapped.operatorAltitudeValid == (c.expectedCode != 0), std::string(c.name) + ": operator validity");
        check(mapped.areaCeilingCode == c.expectedCode, std::string(c.name) + ": ceiling code");
        check(mapped.areaFloorCode == c.expectedCode, std::string(c.name) + ": floor code");
    }

    // Validity flags and field values remain independent of one another.
    for (unsigned mask = 0; mask < 8; ++mask)
    {
        RidSystemSource source;
        source.operatorAltitudeM = 587.0f;
        source.areaCeilingM = 31767.5f;
        source.areaFloorM = -999.5f;
        source.operatorAltitudeValid = (mask & 1) != 0;
        source.areaCeilingValid = (mask & 2) != 0;
        source.areaFloorValid = (mask & 4) != 0;
        const auto mapped = mapper.map(source);
        check(mapped.operatorAltitudeCode == ((mask & 1) ? 3174 : 0), "independent operator code");
        check(mapped.operatorAltitudeValid == ((mask & 1) != 0), "independent operator validity");
        check(mapped.areaCeilingCode == ((mask & 2) ? 65535 : 0), "independent ceiling flag");
        check(mapped.areaFloorCode == ((mask & 4) ? 1 : 0), "independent floor flag");
    }
    RidSystemSource mixed;
    mixed.operatorAltitudeValid = mixed.areaCeilingValid = mixed.areaFloorValid = true;
    mixed.operatorAltitudeM = 587.0f;
    mixed.areaCeilingM = 31768.0f;
    mixed.areaFloorM = -1000.0f;
    auto mapped = mapper.map(mixed);
    check(mapped.operatorAltitudeCode == 3174 && mapped.operatorAltitudeValid, "bad area altitudes preserve operator altitude");
    check(mapped.areaCeilingCode == 0, "out-of-range ceiling is unknown independently");
    check(mapped.areaFloorCode == 0, "lower-bound floor is unknown independently");
    mixed.operatorAltitudeM = 31768.0f;
    mixed.areaCeilingM = mixed.areaFloorM = 587.0f;
    mixed.areaFloorValid = false;
    mapped = mapper.map(mixed);
    check(mapped.operatorAltitudeCode == 0 && !mapped.operatorAltitudeValid, "out-of-range operator altitude is invalid");
    check(mapped.areaCeilingCode == 3174, "invalid operator altitude preserves ceiling");
    check(mapped.areaFloorCode == 0, "invalid floor flag preserves unknown");

    std::printf("System altitude: %u assertions across 21 altitude cases and independent field checks, %u failures\n",
                assertions, failures);
    return failures ? 1 : 0;
}
