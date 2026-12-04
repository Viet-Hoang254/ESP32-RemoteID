#include "RidAuthProvider.h"

#include <string.h>

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#define RID_AUTH_HAS_MBEDTLS 1
#include <esp_system.h>
#include <mbedtls/ecdsa.h>
#include <mbedtls/ecp.h>
#include <mbedtls/md.h>
#include <mbedtls/bignum.h>
#else
#define RID_AUTH_HAS_MBEDTLS 0
#endif

namespace
{

constexpr uint32_t SHA256_K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

inline uint32_t rotr32(uint32_t x, uint32_t n)
{
    return (x >> n) | (x << (32u - n));
}

void sha256Transform(uint32_t state[8], const uint8_t block[64])
{
    uint32_t w[64];
    for (size_t i = 0; i < 16; ++i)
    {
        w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) |
               (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
               (static_cast<uint32_t>(block[i * 4 + 2]) << 8) |
               static_cast<uint32_t>(block[i * 4 + 3]);
    }
    for (size_t i = 16; i < 64; ++i)
    {
        const uint32_t s0 = rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const uint32_t s1 = rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    uint32_t e = state[4], f = state[5], g = state[6], h = state[7];

    for (size_t i = 0; i < 64; ++i)
    {
        const uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
        const uint32_t ch = (e & f) ^ ((~e) & g);
        const uint32_t temp1 = h + S1 + ch + SHA256_K[i] + w[i];
        const uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
        const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t temp2 = S0 + maj;

        h = g; g = f; f = e; e = d + temp1;
        d = c; c = b; b = a; a = temp1 + temp2;
    }

    state[0] += a; state[1] += b; state[2] += c; state[3] += d;
    state[4] += e; state[5] += f; state[6] += g; state[7] += h;
}

#if RID_AUTH_HAS_MBEDTLS
int espRngAdapter(void* /*ctx*/, unsigned char* buf, size_t len)
{
    esp_fill_random(buf, len);
    return 0;
}
#endif

} // namespace

void RidAuthProvider::sha256(const uint8_t* data, size_t len, uint8_t digest[32])
{
    uint32_t state[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };

    uint8_t block[64];
    size_t pos = 0;
    while (pos + 64 <= len)
    {
        sha256Transform(state, data + pos);
        pos += 64;
    }

    const size_t rem = len - pos;
    memset(block, 0, sizeof(block));
    if (rem > 0 && data != nullptr)
    {
        memcpy(block, data + pos, rem);
    }
    block[rem] = 0x80;

    if (rem >= 56)
    {
        sha256Transform(state, block);
        memset(block, 0, sizeof(block));
    }

    const uint64_t bitLen = static_cast<uint64_t>(len) * 8ULL;
    for (int i = 0; i < 8; ++i)
    {
        block[63 - i] = static_cast<uint8_t>((bitLen >> (i * 8)) & 0xFF);
    }
    sha256Transform(state, block);

    for (size_t i = 0; i < 8; ++i)
    {
        digest[i * 4 + 0] = static_cast<uint8_t>((state[i] >> 24) & 0xFF);
        digest[i * 4 + 1] = static_cast<uint8_t>((state[i] >> 16) & 0xFF);
        digest[i * 4 + 2] = static_cast<uint8_t>((state[i] >> 8) & 0xFF);
        digest[i * 4 + 3] = static_cast<uint8_t>(state[i] & 0xFF);
    }
}

void RidAuthProvider::hmacSha256(
    const uint8_t* key, size_t keyLen,
    const uint8_t* data, size_t dataLen, uint8_t mac[32])
{
    uint8_t kPad[64];
    memset(kPad, 0, sizeof(kPad));
    if (keyLen > 64)
    {
        sha256(key, keyLen, kPad);
    }
    else if (key != nullptr && keyLen > 0)
    {
        memcpy(kPad, key, keyLen);
    }

    uint8_t iKeyPad[64];
    uint8_t oKeyPad[64];
    for (size_t i = 0; i < 64; ++i)
    {
        iKeyPad[i] = static_cast<uint8_t>(kPad[i] ^ 0x36);
        oKeyPad[i] = static_cast<uint8_t>(kPad[i] ^ 0x5C);
    }

    // Inner hash: SHA256(iKeyPad || data)
    uint32_t state[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };
    sha256Transform(state, iKeyPad);

    uint8_t block[64];
    size_t pos = 0;
    while (pos + 64 <= dataLen)
    {
        sha256Transform(state, data + pos);
        pos += 64;
    }
    const size_t rem = dataLen - pos;
    memset(block, 0, sizeof(block));
    if (rem > 0 && data != nullptr)
    {
        memcpy(block, data + pos, rem);
    }
    block[rem] = 0x80;
    if (rem >= 56)
    {
        sha256Transform(state, block);
        memset(block, 0, sizeof(block));
    }
    const uint64_t innerBits = (64ULL + static_cast<uint64_t>(dataLen)) * 8ULL;
    for (int i = 0; i < 8; ++i)
    {
        block[63 - i] = static_cast<uint8_t>((innerBits >> (i * 8)) & 0xFF);
    }
    sha256Transform(state, block);

    uint8_t innerDigest[32];
    for (size_t i = 0; i < 8; ++i)
    {
        innerDigest[i * 4 + 0] = static_cast<uint8_t>((state[i] >> 24) & 0xFF);
        innerDigest[i * 4 + 1] = static_cast<uint8_t>((state[i] >> 16) & 0xFF);
        innerDigest[i * 4 + 2] = static_cast<uint8_t>((state[i] >> 8) & 0xFF);
        innerDigest[i * 4 + 3] = static_cast<uint8_t>(state[i] & 0xFF);
    }

    // Outer hash: SHA256(oKeyPad || innerDigest)
    uint8_t outerBuf[64 + 32];
    memcpy(outerBuf, oKeyPad, 64);
    memcpy(outerBuf + 64, innerDigest, 32);
    sha256(outerBuf, sizeof(outerBuf), mac);
}

RidAuthProvider::RidAuthProvider(
    RidAuthType type,
    RidAuthSigningMode mode,
    uint32_t refreshMs)
    : authType(type), signingMode(mode), refreshIntervalMs(refreshMs)
{
    memcpy(privateKey, RidAuthConfig::DEV_PRIVATE_KEY, sizeof(privateKey));
}

void RidAuthProvider::setPrivateKey(const uint8_t key[32])
{
    if (key != nullptr)
    {
        memcpy(privateKey, key, sizeof(privateKey));
    }
}

void RidAuthProvider::setSamType(uint8_t sam)
{
    if (sam >= 1)
    {
        samType = sam;
    }
}

bool RidAuthProvider::begin()
{
    initialized = true;
#if RID_AUTH_HAS_MBEDTLS
    useEcdsa = (signingMode == RidAuthSigningMode::ECDSA_P256_OR_HMAC);
#else
    useEcdsa = false;
#endif
    snapshotValid = false;
    pageSetComplete = true;
    pageSetStarted = false;
    currentPage = 0;
    snapshotPageCount = 0;
    generation = 0;
    return true;
}

size_t RidAuthProvider::buildSigningInput(
    const RidAuthInputs& inputs,
    uint32_t astmTimestamp,
    uint8_t* buf,
    size_t maxLen) const
{
    size_t pos = 0;
    auto append = [&](const uint8_t* src, size_t len) -> bool {
        if (pos + len > maxLen)
        {
            return false;
        }
        memcpy(buf + pos, src, len);
        pos += len;
        return true;
    };

    switch (authType)
    {
        case RidAuthType::UAS_ID_SIGNATURE:
        case RidAuthType::SPECIFIC_AUTH_METHOD:
            if (!inputs.hasBasicId) return 0;
            if (!append(inputs.basicIdPacket, 25)) return 0;
            break;

        case RidAuthType::OPERATOR_ID_SIGNATURE:
            if (!inputs.hasOperatorId) return 0;
            if (!append(inputs.operatorIdPacket, 25)) return 0;
            break;

        case RidAuthType::MESSAGE_SET_SIGNATURE:
            // ASTM F3411-22a 5.4.5.14 BMG0150: ascending message type order (0, 1, 3, 4, 5)
            if (inputs.hasBasicId && !append(inputs.basicIdPacket, 25)) return 0;
            if (inputs.hasLocation && !append(inputs.locationPacket, 25)) return 0;
            if (inputs.hasSelfId && !append(inputs.selfIdPacket, 25)) return 0;
            if (inputs.hasSystem && !append(inputs.systemPacket, 25)) return 0;
            if (inputs.hasOperatorId && !append(inputs.operatorIdPacket, 25)) return 0;
            if (pos == 0) return 0;
            break;

        default:
            return 0;
    }

    uint8_t ts[4] = {
        static_cast<uint8_t>(astmTimestamp & 0xFF),
        static_cast<uint8_t>((astmTimestamp >> 8) & 0xFF),
        static_cast<uint8_t>((astmTimestamp >> 16) & 0xFF),
        static_cast<uint8_t>((astmTimestamp >> 24) & 0xFF)
    };
    if (!append(ts, 4)) return 0;
    return pos;
}

bool RidAuthProvider::signDigest(
    const uint8_t digest[32],
    uint8_t* sigOut,
    size_t maxSigLen,
    size_t* sigLen)
{
    if (useEcdsa)
    {
#if RID_AUTH_HAS_MBEDTLS
        if (maxSigLen < 64)
        {
            return false;
        }
        mbedtls_ecp_group grp;
        mbedtls_mpi d, r, s;
        mbedtls_ecp_group_init(&grp);
        mbedtls_mpi_init(&d);
        mbedtls_mpi_init(&r);
        mbedtls_mpi_init(&s);

        int rc = mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1);
        if (rc == 0)
        {
            rc = mbedtls_mpi_read_binary(&d, privateKey, sizeof(privateKey));
        }
        if (rc == 0)
        {
            rc = mbedtls_ecdsa_sign_det_ext(
                &grp, &r, &s, &d, digest, 32,
                MBEDTLS_MD_SHA256, espRngAdapter, nullptr);
        }
        if (rc == 0)
        {
            rc = mbedtls_mpi_write_binary(&r, sigOut, 32);
        }
        if (rc == 0)
        {
            rc = mbedtls_mpi_write_binary(&s, sigOut + 32, 32);
        }

        mbedtls_mpi_free(&s);
        mbedtls_mpi_free(&r);
        mbedtls_mpi_free(&d);
        mbedtls_ecp_group_free(&grp);

        if (rc == 0)
        {
            *sigLen = 64;
            return true;
        }
        return false;
#endif
    }

    if (maxSigLen < 32)
    {
        return false;
    }
    hmacSha256(privateKey, sizeof(privateKey), digest, 32, sigOut);
    *sigLen = 32;
    return true;
}

bool RidAuthProvider::update(uint32_t nowMs, const RidAuthInputs& inputs)
{
    if (!initialized)
    {
        return false;
    }

    // Never mutate the frozen page set while pages 1..LastPageIndex are still pending.
    if (snapshotValid && !pageSetComplete)
    {
        return true;
    }

    if (snapshotValid &&
        static_cast<uint32_t>(nowMs - lastSignedMs) < refreshIntervalMs)
    {
        return true;
    }

    const uint32_t astmTs = inputs.unixTimestampValid
        ? RidAuthEncoder::toAstmTimestamp(inputs.unixTimestampSeconds)
        : static_cast<uint32_t>(nowMs / 1000U);

    uint8_t authPayload[RidAuthEncoder::MAX_AUTH_DATA_SIZE];
    size_t authPayloadLen = 0;

    if (authType == RidAuthType::NONE || authType == RidAuthType::NETWORK_REMOTE_ID)
    {
        authPayloadLen = 0;
    }
    else
    {
        uint8_t signInput[160];
        const size_t signInputLen = buildSigningInput(inputs, astmTs, signInput, sizeof(signInput));
        if (signInputLen == 0)
        {
            return false;
        }

        uint8_t digest[32];
        sha256(signInput, signInputLen, digest);

        size_t offset = 0;
        if (authType == RidAuthType::SPECIFIC_AUTH_METHOD)
        {
            authPayload[0] = samType;
            offset = 1;
        }

        size_t sigLen = 0;
        if (!signDigest(digest, authPayload + offset, sizeof(authPayload) - offset, &sigLen))
        {
            return false;
        }
        authPayloadLen = offset + sigLen;
    }

    RidAuthEncoder encoder;
    size_t written = 0;
    if (!encoder.encodeAllPages(
            authType,
            astmTs,
            authPayloadLen > 0 ? authPayload : nullptr,
            authPayloadLen,
            frozenPages,
            RidAuthEncoder::MAX_PAGES,
            &written))
    {
        return false;
    }

    snapshotPageCount = written;
    currentPage = 0;
    lastAuthDataLen = authPayloadLen;
    lastAstmTimestamp = astmTs;
    lastSignedMs = nowMs;
    snapshotValid = true;
    pageSetComplete = false;
    pageSetStarted = false;
    ++generation;
    return true;
}

bool RidAuthProvider::currentPagePacket(uint8_t out[RidAuthEncoder::MESSAGE_SIZE]) const
{
    return pagePacket(currentPage, out);
}

bool RidAuthProvider::pagePacket(size_t pageIndex, uint8_t out[RidAuthEncoder::MESSAGE_SIZE]) const
{
    if (!snapshotValid || out == nullptr || pageIndex >= snapshotPageCount)
    {
        return false;
    }
    memcpy(out, frozenPages[pageIndex], RidAuthEncoder::MESSAGE_SIZE);
    return true;
}

void RidAuthProvider::advancePage(uint32_t /*nowMs*/)
{
    if (!snapshotValid || snapshotPageCount == 0)
    {
        return;
    }
    pageSetStarted = true;
    if (currentPage + 1 < snapshotPageCount)
    {
        ++currentPage;
    }
    else
    {
        currentPage = 0;
        pageSetComplete = true;
        pageSetStarted = false;
    }
}

RidAuthStatus RidAuthProvider::status() const
{
    RidAuthStatus s;
    s.initialized = initialized;
    s.signatureReady = snapshotValid;
    s.usingEcdsaHardware = useEcdsa;
    s.authType = authType;
    s.astmTimestamp = lastAstmTimestamp;
    s.authDataLength = lastAuthDataLen;
    s.pageCount = snapshotPageCount;
    s.currentPageIndex = currentPage;
    s.signatureGeneration = generation;
    return s;
}
