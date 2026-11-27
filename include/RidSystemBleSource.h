#pragma once

#include "RidSystemLocationPairing.h"

#ifndef RID_SYSTEM_BLE_HOST_TEST
#define RID_SYSTEM_BLE_HOST_TEST 0
#endif
static_assert(RID_SYSTEM_BLE_HOST_TEST == 0 || RID_SYSTEM_BLE_HOST_TEST == 1,
              "System mock injection is a host-test option only");
#if RID_SYSTEM_BLE_HOST_TEST && (defined(ARDUINO) || defined(ARDUINO_ARCH_ESP32) || defined(ESP32) || defined(ESP_PLATFORM))
#error "System mock injection must never be compiled for ESP32/Arduino"
#endif

enum class RidSystemTxMode : uint8_t { OFF = 0, STRICT = 1, EXPLICIT_LAB_TX = 2 };
struct RidSystemTxPolicy
{
    RidSystemTxMode mode = RidSystemTxMode::OFF;
    bool labOptIn = false; // Also requires the independent build-time permission.
};
struct RidSystemBleContext
{
    bool utcGenerationAvailable = false;
    uint64_t utcGeneration = 0;
    bool utcQuarantined = false;
    bool sourceGenerationAvailable = false;
    uint64_t sourceGeneration = 0; // Actual adapter boot/source epoch, not UTC quality.
};
enum class RidSystemBleReason : uint8_t
{
    TX_OFF, NO_SELECTION, WRONG_TOKEN, RETIRED, INVALID_POLICY,
    UTC_QUARANTINE, UTC_GENERATION_UNAVAILABLE, UTC_GENERATION_CHANGED,
    PAIRING_REJECTED, EVIDENCE_CHANGED, ID_EXHAUSTED,
    UTC_SOURCE_UNVERIFIED, PREPARATION_POLICY_MISMATCH, BUR0030_UNRESOLVED,
    TRANSPORT_NOT_INTEGRATED, SOURCE_GENERATION_UNAVAILABLE, SOURCE_GENERATION_CHANGED,
    AUTHORIZED, LAB_OPT_IN_REQUIRED
};
class RidSystemBleProvider;
// Only the real provider can create a token. A mock delegates to that provider;
// it cannot fabricate an event, handle, or selection by editing token fields.
class RidSystemBleToken
{
public:
    bool available() const { return owner != nullptr; }
private:
    friend class RidSystemBleProvider;
    const RidSystemBleProvider* owner = nullptr;
    uint64_t serial = 0, handle = 0, selection = 0;
    RidLocationEventIdentity event;
};
struct RidSystemBleEvaluation
{
    uint64_t handle = 0, selection = 0;
    bool frozenAvailable = false, pairingEligible = false;
    bool transmissionAuthorized = false;
    RidSystemTxMode mode = RidSystemTxMode::OFF;
    RidSystemBleReason reason = RidSystemBleReason::NO_SELECTION;
    RidSystemPairingReason pairingReason = RidSystemPairingReason::NO_CANDIDATE;
    RidUtcSourceQuality sourceQuality = RidUtcSourceQuality::UNVERIFIED;
    bool utcSourceExternallyVerified = false;
    bool bur0030Resolved = false;
    bool labOptIn = false, laboratoryAuthorizationUsed = false;
    bool preparationEligible = false, locationCommitted = false;
    RidSystemUtcQualityPolicy preparationPolicy = RidSystemUtcQualityPolicy::STRICT;
};
// Scheduler dependency only. Firmware attachment accepts the final production
// provider class, never an arbitrary implementation. Mock attachment is compiled
// exclusively by host tests. All asynchronous states use this same contract.
class RidSystemBleSource
{
public:
    virtual ~RidSystemBleSource() = default;
    virtual bool schedulingEnabled() const = 0;
    virtual RidSystemBleEvaluation select(const RidSystemBleContext& context,
        uint32_t nowMs, RidSystemBleToken& token) = 0;
    virtual RidSystemBleEvaluation evaluate(const RidSystemBleToken& token,
        const RidSystemBleContext& context, uint32_t nowMs) = 0;
    virtual const RidSystemLocationCandidate* candidate(const RidSystemBleToken& token) const = 0;
};
