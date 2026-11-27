#include "RidSystemBleProvider.h"
#include "RidSystemConfig.h"
#include "RidSystemMapper.h"
#include <string.h>

namespace
{
bool labPermission(const RidSystemTxPolicy& policy)
{
    // A runtime policy/boolean cannot enable this path in a normal firmware.
    return RID_SYSTEM_LAB_POLICY == 1 && RID_SYSTEM_BLE_TX_MODE == 2 &&
        RID_SYSTEM_BLE_LAB_TX_OPT_IN == 1 &&
        policy.mode == RidSystemTxMode::EXPLICIT_LAB_TX && policy.labOptIn;
}
RidSystemBleEvaluation configuredEvaluation(const RidSystemTxPolicy& policy)
{
    RidSystemBleEvaluation r;
    r.mode = policy.mode;
    r.labOptIn = labPermission(policy);
    return r;
}
bool labEvidence(const RidSystemLocationCandidate& c)
{
    const auto& g = c.checkpoint;
    const auto& t = g.timing;
    if (!c.event.valid || !c.takeoff.positionValid || !c.applicabilityValid ||
        !g.timestampValid || !g.immutableEvidenceValidated || !g.laboratoryPolicyUsed ||
        g.qualityPolicy != RidSystemUtcQualityPolicy::EXPLICIT_LAB ||
        g.sourceQuality != RidUtcSourceQuality::UNVERIFIED || g.utcSourceExternallyVerified ||
        g.rejection != RidSystemTimestampRejection::NONE ||
        g.evidenceState != RidUtcEvidenceState::CONSISTENT || g.evidenceIssue != RidUtcEvidenceIssue::NONE ||
        g.applicabilityEvent != c.event || g.timestampUtcUs != c.applicabilityUtcUs ||
        !t.systemTimeAvailable || !t.systemReceptionTimeAvailable || !t.systemReceptionAgeAvailable ||
        !t.gpiTimeAvailable || !t.gpiReceptionTimeAvailable || !t.gpiReceptionAgeAvailable ||
        !t.originalGpiAvailable || !t.lagAvailable || !t.sampleAgeEstimateAvailable ||
        !t.policyAgeAvailable || t.policyAgeMs < 0 ||
        t.systemUtcUs != c.locationAnchorUtcUs || t.systemBootMs != c.locationAnchorBootMs ||
        t.systemReceivedMs != c.locationAnchorReceivedMs || t.gpiBootMs != c.event.bootMs ||
        t.gpiReceivedMs != c.event.firstReceivedMs || t.firstGpiReceivedMs != c.event.firstReceivedMs)
        return false;
    // Reuse the existing Phase-1 preparation inputs and unchanged encoders.
    // This is validation of the frozen packet, never a replacement/retiming.
    RidSystemSource source;
    source.operatorLocationType = RidOperatorLocationType::TAKEOFF;
    source.operatorPositionValid = c.takeoff.positionValid;
    source.operatorLatitudeDeg = c.takeoff.latitudeDeg;
    source.operatorLongitudeDeg = c.takeoff.longitudeDeg;
    source.operatorAltitudeValid = c.takeoff.altitudeValid;
    if (c.takeoff.altitudeValid) source.operatorAltitudeM = c.takeoff.altitudeHAEM;
    source.timestampValid = true;
    source.timestampUtcUs = c.applicabilityUtcUs;
    const auto mapped = RidSystemMapper().map(source);
    uint8_t canonical[RidSystemEncoder::MESSAGE_SIZE];
    return mapped.operatorPositionValid && mapped.timestampValid && mapped.timestampCode == g.timestampCode &&
        RidSystemEncoder().encode(mapped, canonical, sizeof(canonical)) &&
        memcmp(canonical, c.systemPacket, sizeof(canonical)) == 0;
}
bool sameBinding(const RidSystemLocationCandidate& a, const RidSystemLocationCandidate& b)
{
    return a.handle == b.handle && a.selection == b.selection && a.event == b.event && a.sourceGeneration == b.sourceGeneration &&
        a.capturedMs == b.capturedMs && a.latestGpiReceivedMs == b.latestGpiReceivedMs &&
        a.applicabilityValid == b.applicabilityValid && a.applicabilityUtcUs == b.applicabilityUtcUs &&
        a.locationAnchorUtcUs == b.locationAnchorUtcUs && a.locationAnchorBootMs == b.locationAnchorBootMs &&
        a.locationAnchorReceivedMs == b.locationAnchorReceivedMs &&
        a.locationGuard.utcGenerationAvailable == b.locationGuard.utcGenerationAvailable &&
        a.locationGuard.utcGeneration == b.locationGuard.utcGeneration &&
        a.checkpoint.applicabilityEvent == b.checkpoint.applicabilityEvent &&
        a.checkpoint.timestampValid == b.checkpoint.timestampValid && a.checkpoint.timestampUtcUs == b.checkpoint.timestampUtcUs &&
        a.checkpoint.timestampCode == b.checkpoint.timestampCode && a.checkpoint.qualityPolicy == b.checkpoint.qualityPolicy &&
        a.checkpoint.sourceQuality == b.checkpoint.sourceQuality &&
        a.checkpoint.immutableEvidenceValidated == b.checkpoint.immutableEvidenceValidated &&
        a.checkpoint.laboratoryPolicyUsed == b.checkpoint.laboratoryPolicyUsed &&
        a.checkpoint.utcSourceExternallyVerified == b.checkpoint.utcSourceExternallyVerified &&
        a.checkpoint.timing.nowMs == b.checkpoint.timing.nowMs &&
        a.checkpoint.timing.systemUtcUs == b.checkpoint.timing.systemUtcUs &&
        a.checkpoint.timing.systemBootMs == b.checkpoint.timing.systemBootMs &&
        a.checkpoint.timing.systemReceivedMs == b.checkpoint.timing.systemReceivedMs &&
        a.checkpoint.timing.gpiBootMs == b.checkpoint.timing.gpiBootMs &&
        a.checkpoint.timing.gpiReceivedMs == b.checkpoint.timing.gpiReceivedMs &&
        a.checkpoint.timing.policyAgeAvailable == b.checkpoint.timing.policyAgeAvailable &&
        a.checkpoint.timing.policyAgeMs == b.checkpoint.timing.policyAgeMs &&
        a.checkpoint.timing.firstGpiReceivedMs == b.checkpoint.timing.firstGpiReceivedMs &&
        memcmp(a.locationPacket,b.locationPacket,25) == 0 && memcmp(a.systemPacket,b.systemPacket,25) == 0;
}
}

RidSystemBleProvider::RidSystemBleProvider(RidSystemLocationPairing& p, const RidSystemTxPolicy& configured)
    : pairing(p), policy(configured)
{
    latest = configuredEvaluation(policy);
    latest.reason = policy.mode == RidSystemTxMode::OFF ? RidSystemBleReason::TX_OFF : RidSystemBleReason::NO_SELECTION;
}

bool RidSystemBleProvider::schedulingEnabled() const
{
    return policy.mode == RidSystemTxMode::STRICT || labPermission(policy);
}

bool RidSystemBleProvider::matches(const RidSystemBleToken& t) const
{
    return frozenSeen && t.owner == this && t.serial == serial && t.handle == frozen.handle &&
        t.selection == frozen.selection && t.event == frozen.event;
}
RidSystemBleToken RidSystemBleProvider::token() const
{
    RidSystemBleToken t;
    if (frozenSeen) { t.owner=this;t.serial=serial;t.handle=frozen.handle;t.selection=frozen.selection;t.event=frozen.event; }
    return t;
}
void RidSystemBleProvider::retire()
{
    retired = true;
    if (frozenSeen && frozen.handle > closedHandle) closedHandle = frozen.handle;
}
const RidSystemLocationCandidate* RidSystemBleProvider::candidate(const RidSystemBleToken& t) const
{ return matches(t) && !retired ? &frozen : nullptr; }

RidSystemBleEvaluation RidSystemBleProvider::select(const RidSystemBleContext& c,
    uint32_t now, RidSystemBleToken& out)
{
    out = RidSystemBleToken();
    if (!schedulingEnabled())
    {
        auto r=configuredEvaluation(policy);
        r.reason=policy.mode==RidSystemTxMode::OFF?RidSystemBleReason::TX_OFF:RidSystemBleReason::INVALID_POLICY;
        return latest=r;
    }
    const auto* current=pairing.candidate();
    if (!current) { return latest=configuredEvaluation(policy); }
    return acquire(current->handle,c,now,out); // Exact committed handle; never latest preparation bytes.
}

RidSystemBleEvaluation RidSystemBleProvider::acquire(uint64_t handle, const RidSystemBleContext& c,
    uint32_t now, RidSystemBleToken& out)
{
    out = RidSystemBleToken();
    auto r=configuredEvaluation(policy);r.handle=handle;
    if (!handle || handle <= closedHandle) { r.reason=RidSystemBleReason::RETIRED;return latest=r; }
    if (frozenSeen && handle == frozen.handle)
    {
        out=token();r=evaluate(out,c,now);if(!r.pairingEligible)out=RidSystemBleToken();return r;
    }
    const auto e = pairing.evaluate(handle,now);
    const auto* current = pairing.candidate(); // evaluate can retire/clear it.
    r.pairingReason=e.reason;
    if (!e.eligible || !e.locationCommitted || !e.candidateValid || !current || current->handle != handle)
    { r.reason=RidSystemBleReason::PAIRING_REJECTED;return latest=r; }
    if (serial == UINT64_MAX) { retire();r.reason=RidSystemBleReason::ID_EXHAUSTED;return latest=r; }
    if (frozenSeen && frozen.handle > closedHandle) closedHandle=frozen.handle;
    frozen=*current;++serial;frozenSeen=true;retired=false;
    out=token();r=evaluate(out,c,now);if(!r.pairingEligible)out=RidSystemBleToken();return r;
}

RidSystemBleEvaluation RidSystemBleProvider::assess(const RidSystemBleContext& c, uint32_t now)
{
    using R=RidSystemBleReason;
    auto r=configuredEvaluation(policy);r.handle=frozen.handle;r.selection=frozen.selection;
    r.sourceQuality=frozen.checkpoint.sourceQuality;r.utcSourceExternallyVerified=frozen.checkpoint.utcSourceExternallyVerified;
    r.preparationPolicy=frozen.checkpoint.qualityPolicy;
    const auto reject=[&](R why){retire();r.reason=why;
        r.frozenAvailable=r.pairingEligible=r.preparationEligible=r.locationCommitted=false;
        r.transmissionAuthorized=r.laboratoryAuthorizationUsed=false;return r;};
    if(retired){r.reason=R::RETIRED;return r;}
    if(c.utcQuarantined)return reject(R::UTC_QUARANTINE);
    if(!c.utcGenerationAvailable || !frozen.locationGuard.utcGenerationAvailable)return reject(R::UTC_GENERATION_UNAVAILABLE);
    if(c.utcGeneration!=frozen.locationGuard.utcGeneration)return reject(R::UTC_GENERATION_CHANGED);
    if(!c.sourceGenerationAvailable)return reject(R::SOURCE_GENERATION_UNAVAILABLE);
    if(c.sourceGeneration!=frozen.sourceGeneration)return reject(R::SOURCE_GENERATION_CHANGED);
    const auto e=pairing.evaluate(frozen.handle,now);
    const auto* current=pairing.candidate();
    r.pairingReason=e.reason;
    if(!e.eligible || !e.candidateValid || !e.locationCommitted || !current || current->handle!=frozen.handle)
        return reject(R::PAIRING_REJECTED);
    if(!sameBinding(frozen,*current) || !frozen.applicabilityValid ||
        !frozen.checkpoint.timestampValid || !frozen.checkpoint.immutableEvidenceValidated ||
        frozen.checkpoint.applicabilityEvent!=frozen.event || frozen.checkpoint.timestampUtcUs!=frozen.applicabilityUtcUs ||
        e.packetLength!=25 || frozen.systemPacket[0]!=0x42 || memcmp(e.packet,frozen.systemPacket,25)!=0)
        return reject(R::EVIDENCE_CHANGED);
    r.frozenAvailable=r.pairingEligible=r.preparationEligible=r.locationCommitted=true;
    if(policy.mode==RidSystemTxMode::OFF){r.reason=R::TX_OFF;return r;}
    if(policy.mode==RidSystemTxMode::EXPLICIT_LAB_TX)
    {
        if(!labPermission(policy)){r.reason=R::LAB_OPT_IN_REQUIRED;return r;}
        if(frozen.checkpoint.qualityPolicy!=RidSystemUtcQualityPolicy::EXPLICIT_LAB)
        {r.reason=R::PREPARATION_POLICY_MISMATCH;return r;}
        if(!labEvidence(frozen) || !labEvidence(*current))return reject(R::EVIDENCE_CHANGED);
        r.laboratoryAuthorizationUsed=r.transmissionAuthorized=true;
        r.reason=R::AUTHORIZED;
        return r; // LAB exception only: never claim UTC quality or BUR0030 assurance.
    }
    if(policy.mode!=RidSystemTxMode::STRICT){r.reason=R::INVALID_POLICY;return r;}
    if(!r.utcSourceExternallyVerified || r.sourceQuality==RidUtcSourceQuality::UNVERIFIED)
    {r.reason=R::UTC_SOURCE_UNVERIFIED;return r;}
    if(frozen.checkpoint.qualityPolicy!=RidSystemUtcQualityPolicy::STRICT)
    {r.reason=R::PREPARATION_POLICY_MISMATCH;return r;}
    // STRICT still has no physical measurement-age assurance or verified UTC.
    // These are deliberately not caller-settable policy booleans.
    if(!r.bur0030Resolved){r.reason=R::BUR0030_UNRESOLVED;return r;}
    r.reason=R::TRANSPORT_NOT_INTEGRATED;
    return r; // No STRICT fallback to the separate LAB branch.
}

RidSystemBleEvaluation RidSystemBleProvider::evaluate(const RidSystemBleToken& t,
    const RidSystemBleContext& c, uint32_t now)
{
    if(!matches(t))
    {auto r=configuredEvaluation(policy);r.reason=RidSystemBleReason::WRONG_TOKEN;return latest=r;}
    return latest=assess(c,now);
}
void RidSystemBleProvider::update(const RidSystemBleContext& c, uint32_t now)
{
    if(frozenSeen)latest=assess(c,now);
    // An idle provider never auto-acquires a newer preparation/pairing result.
}

const char* RidSystemBleProvider::modeName(RidSystemTxMode mode)
{return mode==RidSystemTxMode::OFF?"OFF":mode==RidSystemTxMode::STRICT?"STRICT":
    mode==RidSystemTxMode::EXPLICIT_LAB_TX?"EXPLICIT_LAB_TX":"INVALID";}
const char* RidSystemBleProvider::reasonName(RidSystemBleReason r)
{
    switch(r)
    {
#define NAME(x) case RidSystemBleReason::x:return #x
        NAME(TX_OFF);NAME(NO_SELECTION);NAME(WRONG_TOKEN);NAME(RETIRED);NAME(INVALID_POLICY);
        NAME(UTC_QUARANTINE);NAME(UTC_GENERATION_UNAVAILABLE);NAME(UTC_GENERATION_CHANGED);
        NAME(PAIRING_REJECTED);NAME(EVIDENCE_CHANGED);NAME(ID_EXHAUSTED);NAME(UTC_SOURCE_UNVERIFIED);
        NAME(PREPARATION_POLICY_MISMATCH);NAME(BUR0030_UNRESOLVED);NAME(TRANSPORT_NOT_INTEGRATED);
        NAME(SOURCE_GENERATION_UNAVAILABLE);NAME(SOURCE_GENERATION_CHANGED);NAME(AUTHORIZED);NAME(LAB_OPT_IN_REQUIRED);
#undef NAME
    }
    return "UNKNOWN";
}
