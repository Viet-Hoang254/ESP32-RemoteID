#pragma once

#include "RidSystemBleSource.h"

// System-specific source for the scheduler. No transport, encoder,
// scheduler indices, generic page counts, counters, or Arduino dependencies.
// One immutable candidate is owned by value. Explicit acquire selects a handle;
// evaluate/update NEVER follow a newer candidate or renew the captured times.
class RidSystemBleProvider final : public RidSystemBleSource
{
public:
    explicit RidSystemBleProvider(RidSystemLocationPairing& pairing,
                                   const RidSystemTxPolicy& policy = RidSystemTxPolicy());
    ~RidSystemBleProvider() override = default;
    bool schedulingEnabled() const override;
    RidSystemBleEvaluation select(const RidSystemBleContext& context, uint32_t nowMs, RidSystemBleToken& token) override;
    RidSystemBleProvider(const RidSystemBleProvider&) = delete;
    RidSystemBleProvider& operator=(const RidSystemBleProvider&) = delete;
    RidSystemBleEvaluation acquire(uint64_t handle, const RidSystemBleContext& context,
                                   uint32_t nowMs, RidSystemBleToken& token);
    // Same check at CONFIGURING, STARTING and ADVERTISING boundaries.
    RidSystemBleEvaluation evaluate(const RidSystemBleToken& token,
                                    const RidSystemBleContext& context, uint32_t nowMs) override;
    void update(const RidSystemBleContext& context, uint32_t nowMs);
    // Read-only original evidence/bytes, NOT a transmission permission.
    const RidSystemLocationCandidate* candidate(const RidSystemBleToken& token) const override;
    const RidSystemBleEvaluation& diagnostics() const { return latest; }
    static const char* reasonName(RidSystemBleReason reason);
    static const char* modeName(RidSystemTxMode mode);

private:
    RidSystemLocationPairing& pairing;
    const RidSystemTxPolicy policy;
    RidSystemLocationCandidate frozen;
    bool frozenSeen = false, retired = false;
    uint64_t serial = 0, closedHandle = 0;
    RidSystemBleEvaluation latest;
    bool matches(const RidSystemBleToken& token) const;
    void retire();
    RidSystemBleToken token() const;
    RidSystemBleEvaluation assess(const RidSystemBleContext& context, uint32_t nowMs);
};
