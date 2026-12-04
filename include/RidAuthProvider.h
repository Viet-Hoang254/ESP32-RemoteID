#pragma once

#include "RidAuthEncoder.h"
#include "RidAuthConfig.h"
#include "RidAuthSource.h"

#include <stddef.h>
#include <stdint.h>

enum class RidAuthSigningMode : uint8_t
{
    ECDSA_P256_OR_HMAC = 1,
    HMAC_SHA256 = 2
};

struct RidAuthStatus
{
    bool initialized = false;
    bool signatureReady = false;
    bool usingEcdsaHardware = false;
    RidAuthType authType = RidAuthType::NONE;
    uint32_t astmTimestamp = 0;
    size_t authDataLength = 0;
    size_t pageCount = 0;
    size_t currentPageIndex = 0;
    uint32_t signatureGeneration = 0;
};

/**
 * @brief Generates and manages frozen multi-page ASTM F3411-22a Authentication Message sets.
 *
 * Supports:
 * - Portable SHA-256 & HMAC-SHA256 (32-byte tag, 2 pages) on both host and ESP32.
 * - Real deterministic ECDSA P-256 (64-byte r||s signature, 4 pages) via ESP32 mbedtls.
 * - Frozen page-set snapshots so all pages 0..LastPageIndex belong to the same
 *   timestamp & signature and share the same message counter (ASTM BUR0060).
 */
class RidAuthProvider final : public RidAuthSource
{
public:
    RidAuthProvider(
        RidAuthType authType = RidAuthConfig::AUTH_TYPE,
        RidAuthSigningMode signingMode = static_cast<RidAuthSigningMode>(RID_AUTH_SIGNING_MODE),
        uint32_t refreshIntervalMs = RidAuthConfig::REFRESH_INTERVAL_MS
    );

    void setPrivateKey(const uint8_t key[32]);
    void setSamType(uint8_t samType);

    bool begin();

    /**
     * @brief Update authentication snapshot if no page set is active or if the previous
     *        page set has finished transmitting and refreshIntervalMs has elapsed.
     */
    bool update(uint32_t nowMs, const RidAuthInputs& inputs) override;

    bool hasActiveSnapshot() const override { return snapshotValid; }
    bool isStartingNewPageSet() const override { return snapshotValid && currentPage == 0 && !pageSetStarted; }
    size_t pageCount() const override { return snapshotPageCount; }
    size_t currentPageIndex() const override { return currentPage; }
    uint32_t signatureGeneration() const { return generation; }
    RidAuthStatus status() const;

    /**
     * @brief Copy the current 25-byte encoded Authentication page without advancing.
     */
    bool currentPagePacket(uint8_t out[RidAuthEncoder::MESSAGE_SIZE]) const override;

    /**
     * @brief Copy a specific page from the frozen snapshot (e.g. for Wi-Fi Message Pack).
     */
    bool pagePacket(size_t pageIndex, uint8_t out[RidAuthEncoder::MESSAGE_SIZE]) const override;

    /**
     * @brief Mark the current page as transmitted and advance to the next page.
     *        Wraps back to page 0 after the last page and marks the page set complete.
     */
    void advancePage(uint32_t nowMs) override;

    /**
     * @brief Portable SHA-256 & HMAC-SHA256 helpers (public for deterministic unit testing).
     */
    static void sha256(const uint8_t* data, size_t len, uint8_t digest[32]);
    static void hmacSha256(const uint8_t* key, size_t keyLen,
                           const uint8_t* data, size_t dataLen, uint8_t mac[32]);

private:
    RidAuthType authType;
    RidAuthSigningMode signingMode;
    uint32_t refreshIntervalMs;
    uint8_t samType = RidAuthConfig::SAM_TYPE;
    uint8_t privateKey[32] = {};
    bool initialized = false;
    bool useEcdsa = false;

    uint8_t frozenPages[RidAuthEncoder::MAX_PAGES][RidAuthEncoder::MESSAGE_SIZE] = {};
    size_t snapshotPageCount = 0;
    size_t currentPage = 0;
    size_t lastAuthDataLen = 0;
    uint32_t lastAstmTimestamp = 0;
    uint32_t lastSignedMs = 0;
    uint32_t generation = 0;
    bool snapshotValid = false;
    bool pageSetComplete = true;
    bool pageSetStarted = false;

    size_t buildSigningInput(const RidAuthInputs& inputs, uint32_t astmTimestamp,
                             uint8_t* buf, size_t maxLen) const;
    bool signDigest(const uint8_t digest[32], uint8_t* sigOut, size_t maxSigLen, size_t* sigLen);
};
