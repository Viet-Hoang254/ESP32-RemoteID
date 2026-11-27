#include "RidSystemMapper.h"
#include "RidSystemEncoder.h"
#include "opendroneid.h"

#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

namespace
{
unsigned assertions = 0, failures = 0, comparisons = 0;

// Independent fixtures from ASTM F3411-22a Table 11, bytes 20-23:
// UTC applicability time, whole seconds since 2019-01-01, UInt32 LE.
// The 0x7FFFFFFF cap and fractional-second truncation are firmware policy.
constexpr uint64_t EPOCH_US = 1546300800000000ULL;
constexpr uint64_t POLICY_MAX_UTC_US = 3693784447000000ULL;

void check(bool condition, const std::string& label)
{
    ++assertions;
    if (!condition)
    {
        ++failures;
        std::printf("FAIL: %s\n", label.c_str());
    }
}

struct TimestampCase
{
    const char* name;
    uint64_t utcUs;
    bool sourceValid;
    uint32_t expectedCode;
    bool expectedValid;
};

void checkCase(const TimestampCase& c)
{
    RidSystemSource source;
    source.timestampUtcUs = c.utcUs;
    source.timestampValid = c.sourceValid;
    // Valid operator-position fixture for the checked encoder, independent of time mapping.
    source.operatorPositionValid = true;
    source.operatorLatitudeDeg = 1.0;
    source.operatorLongitudeDeg = 2.0;
    const RidSystemMapped mapped = RidSystemMapper().map(source);
    const std::string label(c.name);
    check(mapped.timestampCode == c.expectedCode, label + ": code");
    check(mapped.timestampValid == c.expectedValid, label + ": explicit validity");
    check(source.timestampUtcUs == c.utcUs, label + ": original UTC unchanged");
    check(source.timestampValid == c.sourceValid, label + ": source validity unchanged");

    // Ignoring the source validity flag must never fabricate a usable timestamp.
    source.timestampValid = false;
    const RidSystemMapped invalid = RidSystemMapper().map(source);
    check(!invalid.timestampValid && invalid.timestampCode == 0,
          label + ": false source flag overrides any numeric value");

    if (!c.expectedValid)
        return; // Invalid internal placeholders are not wire-format sentinels.

    uint8_t guarded[27];
    std::memset(guarded, 0xa5, sizeof(guarded));
    check(RidSystemEncoder().encode(mapped, guarded + 1, 25), label + ": checked encoding succeeds");
    const uint8_t* packet = guarded + 1;
    check(guarded[0] == 0xa5 && guarded[26] == 0xa5,
          label + ": exactly 25 bytes written");
    check(packet[0] == 0x42 && packet[24] == 0,
          label + ": System header and reserved byte unchanged");

    // Pinned Core C only checks byte packing here; it neither converts Unix
    // time nor settles the System Unknown encoding or our upper-range policy.
    ODID_System_data referenceSource;
    odid_initSystemData(&referenceSource);
    referenceSource.Timestamp = c.expectedCode;
    referenceSource.OperatorLatitude = 1.0;
    referenceSource.OperatorLongitude = 2.0;
    ODID_System_encoded reference;
    std::memset(&reference, 0xa5, sizeof(reference));
    check(encodeSystemMessage(&reference, &referenceSource) == ODID_SUCCESS,
          label + ": Core C encoding succeeds");
    check(sizeof(reference) == 25, label + ": Core C payload length");
    check(std::memcmp(packet, &reference, 25) == 0,
          label + ": packet matches independent Core C packing");
    ++comparisons;
}
} // namespace

int main()
{
    static_assert(RidSystemEncoder::MESSAGE_SIZE == 25, "25-byte System message");
    const uint64_t u64max = std::numeric_limits<uint64_t>::max();
    const TimestampCase cases[] = {
        {"Unix zero", 0, true, 0, false},
        {"Unix first microsecond", 1, true, 0, false},
        {"one second before epoch", EPOCH_US - 1000000, true, 0, false},
        {"one microsecond before epoch", EPOCH_US - 1, true, 0, false},
        {"exact epoch / valid zero", EPOCH_US, true, 0, true},
        {"epoch plus one microsecond", EPOCH_US + 1, true, 0, true},
        {"fraction below half second", EPOCH_US + 499999, true, 0, true},
        {"half second truncates", EPOCH_US + 500000, true, 0, true},
        {"last fraction in epoch second", EPOCH_US + 999999, true, 0, true},
        {"one second after epoch", EPOCH_US + 1000000, true, 1, true},
        {"one second plus fraction", EPOCH_US + 1999999, true, 1, true},
        // Do not silently reserve the Location 16-bit Unknown in System's
        // internal numeric range while its 32-bit wire meaning is unresolved.
        {"internal code 0xFFFF", EPOCH_US + 65535000000ULL, true, 65535, true},
        {"above 16-bit range", EPOCH_US + 65536000000ULL, true, 65536, true},
        {"normal UTC with fractions", 1700000000123456ULL, true, 153699200, true},
        {"2026-11-09 UTC", 1794182400000000ULL, true, 247881600, true},
        {"Unix signed 32-bit endpoint", 2147483647000000ULL, true, 601182847, true},
        {"beyond Unix signed 32-bit endpoint", 2147483648000000ULL, true, 601182848, true},
        {"byte-order pattern", 1851720696000000ULL, true, 0x12345678, true},
        {"one microsecond below upper second", POLICY_MAX_UTC_US - 1, true, 0x7ffffffe, true},
        {"conservative maximum", POLICY_MAX_UTC_US, true, 0x7fffffff, true},
        {"last fraction of maximum second", POLICY_MAX_UTC_US + 999999, true, 0x7fffffff, true},
        {"one second beyond maximum", POLICY_MAX_UTC_US + 1000000, true, 0, false},
        {"old UInt32 maximum / year 2155", 5841268095000000ULL, true, 0, false},
        {"UInt32 wraparound must not become zero valid", 5841268096000000ULL, true, 0, false},
        {"UInt32 wraparound must not become one valid", 5841268097000000ULL, true, 0, false},
        {"large 64-bit input", 0x8000000000000000ULL, true, 0, false},
        {"UINT64_MAX microseconds", u64max, true, 0, false},
        {"near UINT64_MAX", u64max - 999999, true, 0, false},
        {"invalid source at valid epoch zero", EPOCH_US, false, 0, false},
        {"invalid source with contemporary UTC", 1794182400000000ULL, false, 0, false},
        {"invalid source with maximum UTC", POLICY_MAX_UTC_US, false, 0, false},
        {"default missing time", 0, false, 0, false}
    };
    for (const auto& c : cases)
        checkCase(c);

    RidSystemSource source;
    source.timestampUtcUs = EPOCH_US;
    source.timestampValid = true;
    const auto validZero = RidSystemMapper().map(source);
    source.timestampValid = false;
    const auto invalidZero = RidSystemMapper().map(source);
    check(validZero.timestampCode == invalidZero.timestampCode &&
          validZero.timestampValid && !invalidZero.timestampValid,
          "numeric zero alone cannot determine timestamp validity");

    // A literal golden byte sequence verifies Table 11's UInt32 LE ordering.
    source.timestampValid = true;
    source.timestampUtcUs = 1851720696000000ULL;
    source.operatorPositionValid = true;
    source.operatorLatitudeDeg = 1.0;
    source.operatorLongitudeDeg = 2.0;
    uint8_t packet[25];
    check(RidSystemEncoder().encode(RidSystemMapper().map(source), packet, sizeof(packet)),
          "checked golden timestamp encoding succeeds");
    const uint8_t expected[] = {0x78, 0x56, 0x34, 0x12};
    check(std::memcmp(packet + 20, expected, 4) == 0,
          "timestamp bytes 20-23 are 78 56 34 12");

    std::printf("System timestamp: %u assertions, %u Core C comparisons, %u failures\n",
                assertions, comparisons, failures);
    std::puts("Unknown encoding: REQUIRES STANDARD VERIFICATION; invalid codes are internal only.");
    return failures ? 1 : 0;
}
