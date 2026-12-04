#include "RidSelfIdEncoder.h"
#include "RidSelfIdConfig.h"
#include "opendroneid.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <string>

namespace
{
using Packet = std::array<uint8_t, 25>;
unsigned assertions = 0, failures = 0, comparisons = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    if (failures < 20) std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

Packet compare(RidSelfIdDescType descType, const std::string& text)
{
    RidSelfIdEncoder encoder;
    uint8_t guarded[27];
    std::memset(guarded, 0xa5, sizeof(guarded));
    CHECK(encoder.encode(descType, text.c_str(), guarded + 1));
    CHECK(guarded[0] == 0xa5 && guarded[26] == 0xa5);

    Packet packet;
    std::copy(guarded + 1, guarded + 26, packet.begin());
    CHECK(packet[0] == 0x32);
    CHECK(packet[1] == static_cast<uint8_t>(descType));
    CHECK(std::memcmp(packet.data() + 2, text.data(), text.size()) == 0);
    CHECK(std::all_of(packet.begin() + 2 + text.size(), packet.end(), [](uint8_t v) { return v == 0; }));

    ODID_SelfID_data data;
    odid_initSelfIDData(&data);
    data.DescType = static_cast<ODID_desctype_t>(static_cast<uint8_t>(descType));
    std::memcpy(data.Desc, text.data(), text.size());
    ODID_SelfID_encoded reference;
    std::memset(&reference, 0xa5, sizeof(reference));
    CHECK(encodeSelfIDMessage(&reference, &data) == ODID_SUCCESS);
    CHECK(sizeof(reference) == packet.size());
    CHECK(std::memcmp(packet.data(), &reference, packet.size()) == 0);

    ODID_SelfID_data decoded;
    CHECK(decodeSelfIDMessage(&decoded, &reference) == ODID_SUCCESS);
    CHECK(static_cast<uint8_t>(decoded.DescType) == static_cast<uint8_t>(descType));
    CHECK(std::strcmp(decoded.Desc, text.c_str()) == 0);
    ++comparisons;
    return packet;
}

void reject(RidSelfIdDescType type, const char* text)
{
    uint8_t guarded[27];
    std::memset(guarded, 0xa5, sizeof(guarded));
    CHECK(!RidSelfIdEncoder().encode(type, text, guarded + 1));
    CHECK(guarded[0] == 0xa5 && guarded[26] == 0xa5);
    CHECK(std::all_of(guarded + 1, guarded + 26, [](uint8_t v) { return v == 0; }));
}
} // namespace

int main()
{
    static_assert(RidSelfIdEncoder::MESSAGE_SIZE == 25, "25-byte wire payload");
    static_assert(RidSelfIdEncoder::DESCRIPTION_SIZE == 23, "23-byte description");

    CHECK(RidSelfIdConfig::DESC_TYPE == RidSelfIdDescType::TEXT);
    CHECK(std::strcmp(RidSelfIdConfig::DESCRIPTION, "ESP32 RemoteID UAV") == 0);

    compare(RidSelfIdDescType::TEXT, "DronesRus:Survey");
    compare(RidSelfIdDescType::EMERGENCY, "Battery Low Landing");
    compare(RidSelfIdDescType::EXTENDED_STATUS, "Normal Survey Flight");
    compare(static_cast<RidSelfIdDescType>(201), "Private Use Test");
    compare(static_cast<RidSelfIdDescType>(255), "12345678901234567890123");

    for (size_t length = 1; length <= 23; ++length)
    {
        compare(RidSelfIdDescType::TEXT, std::string(length, static_cast<char>('A' + length % 26)));
    }

    for (size_t pos = 0; pos < 23; ++pos)
    {
        for (unsigned val = 1; val <= 255; ++val)
        {
            std::string text(23, 'A');
            text[pos] = static_cast<char>(val);
            if (val >= 0x20 && val <= 0x7E)
                compare(RidSelfIdDescType::TEXT, text);
            else
                reject(RidSelfIdDescType::TEXT, text.c_str());
        }
    }

    reject(RidSelfIdDescType::TEXT, nullptr);
    reject(RidSelfIdDescType::TEXT, "");
    reject(RidSelfIdDescType::TEXT, "123456789012345678901234");
    for (unsigned t = 3; t <= 200; ++t)
    {
        reject(static_cast<RidSelfIdDescType>(t), "Valid Text");
    }
    CHECK(!RidSelfIdEncoder().encode(RidSelfIdDescType::TEXT, "Valid Text", nullptr));

    std::printf("Self-ID: %u assertions, %u complete 25-byte OpenDroneID comparisons, %u failures\n",
                assertions, comparisons, failures);
    return failures ? 1 : 0;
}
