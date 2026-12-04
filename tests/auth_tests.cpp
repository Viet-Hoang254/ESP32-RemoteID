#include "RidAuthEncoder.h"
#include "RidAuthProvider.h"
#include "RidAuthConfig.h"
#include "opendroneid.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <vector>

namespace
{
unsigned assertions = 0, failures = 0, comparisons = 0;
#define CHECK(value) do { ++assertions; if (!(value)) { ++failures; \
    if (failures < 25) std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (0)

void compareWithCoreC(RidAuthType type, uint32_t timestamp, const uint8_t* data, size_t length)
{
    RidAuthEncoder encoder;
    uint8_t pages[RidAuthEncoder::MAX_PAGES][RidAuthEncoder::MESSAGE_SIZE];
    size_t pagesWritten = 0;
    CHECK(encoder.encodeAllPages(type, timestamp, data, length, pages, RidAuthEncoder::MAX_PAGES, &pagesWritten));

    const uint8_t lastPageIndex = static_cast<uint8_t>(pagesWritten - 1);

    for (size_t p = 0; p < pagesWritten; ++p)
    {
        ODID_Auth_data refIn;
        odid_initAuthData(&refIn);
        refIn.AuthType = static_cast<ODID_authtype_t>(static_cast<uint8_t>(type));
        refIn.DataPage = static_cast<uint8_t>(p);
        if (p == 0)
        {
            refIn.LastPageIndex = lastPageIndex;
            refIn.Length = static_cast<uint8_t>(length);
            refIn.Timestamp = timestamp;
            const size_t copyLen = std::min(length, size_t(ODID_AUTH_PAGE_ZERO_DATA_SIZE));
            if (copyLen > 0 && data != nullptr)
                std::memcpy(refIn.AuthData, data, copyLen);
        }
        else
        {
            const size_t offset = ODID_AUTH_PAGE_ZERO_DATA_SIZE + (p - 1) * ODID_AUTH_PAGE_NONZERO_DATA_SIZE;
            const size_t copyLen = (offset < length)
                ? std::min(length - offset, size_t(ODID_AUTH_PAGE_NONZERO_DATA_SIZE))
                : 0;
            if (copyLen > 0 && data != nullptr)
                std::memcpy(refIn.AuthData, data + offset, copyLen);
        }

        ODID_Auth_encoded refEncoded;
        std::memset(&refEncoded, 0xa5, sizeof(refEncoded));
        CHECK(encodeAuthMessage(&refEncoded, &refIn) == ODID_SUCCESS);
        CHECK(std::memcmp(pages[p], &refEncoded, 25) == 0);

        ODID_Auth_data decoded;
        CHECK(decodeAuthMessage(&decoded, &refEncoded) == ODID_SUCCESS);
        CHECK(static_cast<uint8_t>(decoded.AuthType) == static_cast<uint8_t>(type));
        CHECK(decoded.DataPage == p);
        if (p == 0)
        {
            CHECK(decoded.LastPageIndex == lastPageIndex);
            CHECK(decoded.Length == length);
            CHECK(decoded.Timestamp == timestamp);
        }
        ++comparisons;
    }
}
} // namespace

int main()
{
    static_assert(RidAuthEncoder::MESSAGE_SIZE == 25, "25-byte Auth message");
    static_assert(RidAuthEncoder::ASTM_EPOCH_OFFSET == 1546300800UL, "2019-01-01 UTC epoch");

    // 1. Test AuthEncoder against OpenDroneID Core C across lengths 0..255
    compareWithCoreC(RidAuthType::NONE, 0, nullptr, 0);
    compareWithCoreC(RidAuthType::NONE, 0x12345678u, nullptr, 0);
    compareWithCoreC(RidAuthType::NETWORK_REMOTE_ID, 248679332u, nullptr, 0);

    std::vector<uint8_t> buf(255);
    for (size_t i = 0; i < buf.size(); ++i)
        buf[i] = static_cast<uint8_t>((i * 37 + 11) & 0xFF);

    for (size_t len : {size_t(1), size_t(16), size_t(17), size_t(18), size_t(20),
                        size_t(32), size_t(40), size_t(41), size_t(64), size_t(100),
                        size_t(200), size_t(255)})
    {
        compareWithCoreC(RidAuthType::UAS_ID_SIGNATURE, 100000u + static_cast<uint32_t>(len), buf.data(), len);
        compareWithCoreC(RidAuthType::OPERATOR_ID_SIGNATURE, 200000u + static_cast<uint32_t>(len), buf.data(), len);
        compareWithCoreC(RidAuthType::MESSAGE_SET_SIGNATURE, 300000u + static_cast<uint32_t>(len), buf.data(), len);
        compareWithCoreC(RidAuthType::SPECIFIC_AUTH_METHOD, 400000u + static_cast<uint32_t>(len), buf.data(), len);
    }

    // Rejections
    uint8_t out[25];
    CHECK(!RidAuthEncoder().encodePage(RidAuthType::NONE, 0, 0, buf.data(), 5, out));
    CHECK(!RidAuthEncoder().encodePage(RidAuthType::NETWORK_REMOTE_ID, 0, 0, buf.data(), 5, out));
    CHECK(!RidAuthEncoder().encodePage(static_cast<RidAuthType>(6), 0, 0, buf.data(), 5, out));
    CHECK(!RidAuthEncoder().encodePage(static_cast<RidAuthType>(9), 0, 0, buf.data(), 5, out));
    CHECK(!RidAuthEncoder().encodePage(static_cast<RidAuthType>(16), 0, 0, buf.data(), 5, out));
    CHECK(!RidAuthEncoder().encodePage(RidAuthType::UAS_ID_SIGNATURE, 0, 0, nullptr, 5, out));
    CHECK(!RidAuthEncoder().encodePage(RidAuthType::UAS_ID_SIGNATURE, 1, 0, buf.data(), 17, out));
    CHECK(!RidAuthEncoder().encodePage(RidAuthType::UAS_ID_SIGNATURE, 0, 0, buf.data(), 255, nullptr));
    CHECK(RidAuthEncoder().calculateTotalPages(256) == 0);

    // 2. Test NIST FIPS 180-4 SHA-256 vector ("abc")
    {
        const uint8_t abc[] = {'a', 'b', 'c'};
        uint8_t digest[32];
        RidAuthProvider::sha256(abc, 3, digest);
        const uint8_t expected[32] = {
            0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea,
            0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
            0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c,
            0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad
        };
        CHECK(std::memcmp(digest, expected, 32) == 0);
    }

    // 3. Test RFC 4231 Test Case 1 HMAC-SHA256
    {
        uint8_t key[20];
        std::memset(key, 0x0b, sizeof(key));
        const uint8_t msg[] = {'H', 'i', ' ', 'T', 'h', 'e', 'r', 'e'};
        uint8_t mac[32];
        RidAuthProvider::hmacSha256(key, sizeof(key), msg, sizeof(msg), mac);
        const uint8_t expected[32] = {
            0xb0, 0x34, 0x4c, 0x61, 0xd8, 0xdb, 0x38, 0x53,
            0x5c, 0xa8, 0xaf, 0xce, 0xaf, 0x0b, 0xf1, 0x2b,
            0x88, 0x1d, 0xc2, 0x00, 0xc9, 0x83, 0x3d, 0xa7,
            0x26, 0xe9, 0x37, 0x6c, 0x2e, 0x32, 0xcf, 0xf7
        };
        CHECK(std::memcmp(mac, expected, 32) == 0);
    }

    // 4. Test RidAuthProvider frozen multi-page lifecycle
    {
        RidAuthProvider provider(RidAuthType::UAS_ID_SIGNATURE, RidAuthSigningMode::HMAC_SHA256, 5000);
        CHECK(provider.begin());
        RidAuthInputs inputs;
        inputs.hasBasicId = true;
        inputs.basicIdPacket[0] = 0x02;
        inputs.basicIdPacket[1] = 0x12;
        std::memcpy(&inputs.basicIdPacket[2], "TEST4DEV1", 9);
        inputs.unixTimestampSeconds = 1796342400ULL; // 2026-12-04
        inputs.unixTimestampValid = true;

        CHECK(provider.update(1000, inputs));
        CHECK(provider.hasActiveSnapshot());
        CHECK(provider.pageCount() == 2); // 32-byte HMAC = 17B on page 0, 15B on page 1
        CHECK(provider.isStartingNewPageSet());
        CHECK(provider.signatureGeneration() == 1);

        uint8_t p0[25], p1[25];
        CHECK(provider.currentPagePacket(p0));
        CHECK((p0[1] & 0x0F) == 0 && (p0[1] >> 4) == 1);
        CHECK(p0[2] == 1); // LastPageIndex = 1
        CHECK(p0[3] == 32); // Length = 32

        provider.advancePage(1250);
        CHECK(!provider.isStartingNewPageSet());
        CHECK(provider.currentPageIndex() == 1);

        // Attempt update mid-page-set with changed timestamp -> MUST NOT mutate frozen snapshot!
        inputs.unixTimestampSeconds += 100;
        CHECK(provider.update(7000, inputs));
        CHECK(provider.signatureGeneration() == 1);
        CHECK(provider.currentPagePacket(p1));
        CHECK((p1[1] & 0x0F) == 1 && (p1[1] >> 4) == 1);

        // Verify with OpenDroneID Core C decoder
        ODID_UAS_Data uas;
        odid_initUasData(&uas);
        CHECK(decodeOpenDroneID(&uas, p0) == ODID_MESSAGETYPE_AUTH);
        CHECK(decodeOpenDroneID(&uas, p1) == ODID_MESSAGETYPE_AUTH);
        CHECK(uas.AuthValid[0] == 1 && uas.AuthValid[1] == 1);
        CHECK(uas.Auth[0].Length == 32 && uas.Auth[0].LastPageIndex == 1);

        // Complete page set -> next update after refreshInterval refreshes to generation 2
        provider.advancePage(1500);
        CHECK(provider.update(7000, inputs));
        CHECK(provider.signatureGeneration() == 2);
        CHECK(provider.isStartingNewPageSet());
    }

    // 5. Test MESSAGE_SET_SIGNATURE & SPECIFIC_AUTH_METHOD
    {
        RidAuthProvider msgSetProvider(RidAuthType::MESSAGE_SET_SIGNATURE, RidAuthSigningMode::HMAC_SHA256, 1000);
        CHECK(msgSetProvider.begin());
        RidAuthInputs inputs;
        inputs.hasBasicId = true;
        inputs.basicIdPacket[0] = 0x02;
        inputs.hasLocation = true;
        inputs.locationPacket[0] = 0x12;
        inputs.hasOperatorId = true;
        inputs.operatorIdPacket[0] = 0x52;
        CHECK(msgSetProvider.update(1000, inputs));
        CHECK(msgSetProvider.pageCount() == 2);

        RidAuthProvider samProvider(RidAuthType::SPECIFIC_AUTH_METHOD, RidAuthSigningMode::HMAC_SHA256, 1000);
        samProvider.setSamType(225);
        CHECK(samProvider.begin());
        CHECK(samProvider.update(1000, inputs));
        CHECK(samProvider.pageCount() == 2); // 1 byte SAM + 32 bytes HMAC = 33 bytes -> 2 pages
        uint8_t p0[25];
        CHECK(samProvider.pagePacket(0, p0));
        CHECK(p0[3] == 33 && p0[8] == 225);
    }

    std::printf("Auth: %u assertions, %u OpenDroneID comparisons, %u failures\n",
                assertions, comparisons, failures);
    return failures ? 1 : 0;
}
