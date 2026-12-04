#include "RidBleBroadcaster.h"
#include "RidSystemBleProvider.h"
#include "RidSystemConfig.h"

#include <string.h>

static_assert(RidLocationEncoder::MESSAGE_SIZE == 25, "Location payload must be 25 bytes");
static_assert(RidBasicIdEncoder::MESSAGE_SIZE == 25, "Basic ID payload must be 25 bytes");
static_assert(RidOperatorIdEncoder::MESSAGE_SIZE == 25, "Operator ID payload must be 25 bytes");
static_assert(RidSelfIdEncoder::MESSAGE_SIZE == 25, "Self-ID payload must be 25 bytes");
static_assert(RidAuthEncoder::MESSAGE_SIZE == 25, "Auth payload must be 25 bytes");

namespace
{
struct StaticSlot { RidBleMessageType type; uint32_t maxGapMs; };
// Static sources are interleaved with Location. Future sources/pages need not
// change the GAP state machine. Storage indices are never ASTM wire types.
const StaticSlot STATIC_SLOTS[] = {
    {RidBleMessageType::BASIC_ID, RidBleBroadcaster::BASIC_ID_MAX_GAP_MS},
    {RidBleMessageType::OPERATOR_ID, RidBleBroadcaster::OPERATOR_ID_MAX_GAP_MS},
    {RidBleMessageType::SYSTEM, RidBleBroadcaster::SYSTEM_MAX_GAP_MS},
    {RidBleMessageType::SELF_ID, RidBleBroadcaster::SELF_ID_MAX_GAP_MS},
    {RidBleMessageType::AUTH, RidBleBroadcaster::AUTH_MAX_GAP_MS}
};
constexpr size_t STATIC_SLOT_COUNT = sizeof(STATIC_SLOTS) / sizeof(STATIC_SLOTS[0]);
size_t staticIndex(RidBleMessageType type)
{
    for(size_t i=0;i<STATIC_SLOT_COUNT;++i)if(STATIC_SLOTS[i].type==type)return i;
    return 0;
}
bool forwardTime(uint32_t later, uint32_t earlier)
{ return static_cast<uint32_t>(later-earlier)<=INT32_MAX; }
bool authorized(const RidSystemBleEvaluation& e)
{
    const bool modeAllowed = e.mode == RidSystemTxMode::STRICT ||
        (RID_SYSTEM_LAB_POLICY == 1 && RID_SYSTEM_BLE_TX_MODE == 2 && RID_SYSTEM_BLE_LAB_TX_OPT_IN == 1 &&
         e.mode == RidSystemTxMode::EXPLICIT_LAB_TX && e.labOptIn && e.laboratoryAuthorizationUsed &&
         e.preparationPolicy == RidSystemUtcQualityPolicy::EXPLICIT_LAB &&
         !e.utcSourceExternallyVerified && e.sourceQuality == RidUtcSourceQuality::UNVERIFIED && !e.bur0030Resolved);
    return modeAllowed && e.transmissionAuthorized && e.frozenAvailable && e.pairingEligible &&
        e.handle && e.selection && e.reason == RidSystemBleReason::AUTHORIZED;
}
bool matchesEvent(const RidLocationEventIdentity& id, const RidLocationApplicabilityInput& e)
{
    return id.valid && e.observed && e.observation && id.systemId == e.systemId && id.componentId == e.componentId &&
        id.observation == e.observation && id.bootMs == e.bootMs && id.firstReceivedMs == e.receivedMs;
}
bool originalUtcMatches(const RidLocationApplicabilityInput& e)
{
    if (!e.anchor.available || !e.anchor.valid || !e.utcValid ||
        e.anchor.systemId != e.systemId || e.anchor.componentId != e.componentId) return false;
    const uint32_t distance = e.bootMs >= e.anchor.bootMs ? e.bootMs - e.anchor.bootMs : e.anchor.bootMs - e.bootMs;
    if (distance > INT32_MAX) return false; // Never bridge an unresolved raw boot domain.
    const uint64_t us = static_cast<uint64_t>(distance) * UINT64_C(1000);
    return e.bootMs >= e.anchor.bootMs ? us <= UINT64_MAX - e.anchor.utcUs && e.utcUs == e.anchor.utcUs + us
        : us <= e.anchor.utcUs && e.utcUs == e.anchor.utcUs - us;
}
RidBleLocationRejection contextIssue(const RidBleLocationContext& c, uint32_t now, bool crossEvent = false)
{
    using R = RidBleLocationRejection;
    if (c.utcQuarantined) return R::UTC_QUARANTINE;
    if (!c.available || !c.ageMonitor || !c.continuity.available) return R::EVIDENCE_UNAVAILABLE;
    const auto& e = c.location; const auto& utc = c.continuity.utc;
    // A newer invalid coordinate sample is local if its source/boot/UTC
    // provenance is still established. It cannot replace the selected packet.
    const bool localPositionFailure = crossEvent && e.observed && e.observation &&
        !e.positionAccepted && !e.eventUsable;
    if ((!localPositionFailure && (!e.eventUsable || !e.positionAccepted || !matchesEvent(c.continuity.event, e))) ||
        static_cast<uint32_t>(now - e.receivedMs) > INT32_MAX ||
        static_cast<uint32_t>(now - e.latestReceivedMs) > INT32_MAX ||
        (e.reception != RidGpiReception::NEW_EVENT && e.reception != RidGpiReception::DUPLICATE) ||
        !originalUtcMatches(e)) return R::EVENT_INVALID;
    if (c.continuity.systemId != e.systemId || c.continuity.componentId != e.componentId ||
        c.continuity.event.clockGeneration != c.continuity.clockGeneration ||
        c.continuity.event.lifecycleGeneration != c.continuity.lifecycleGeneration)
        return R::SOURCE_SESSION;
    if (!utc.policyValid || !utc.systemTimeObserved || !utc.utcReferenceValid || !utc.receptionTimeValid ||
        !utc.receptionAgeAvailable || utc.issue != RidUtcEvidenceIssue::NONE ||
        utc.clockDiscontinuityDetected || utc.rebootSuspected || utc.rolloverConsistentWithObservations ||
        static_cast<uint32_t>(now - utc.referenceReceivedMs) > INT32_MAX ||
        utc.receptionAgeMs != static_cast<uint32_t>(now - utc.referenceReceivedMs)) return R::CLOCK_DOMAIN;
    const bool consistent = utc.state == RidUtcEvidenceState::CONSISTENT &&
        utc.mutuallyConsistent && utc.usableForClockConsistency && (c.continuity.eventStreamValid || localPositionFailure);
    // Preserve the adapter's initial OBSERVED UTC policy for the current event.
    // Retaining a DIFFERENT older event requires consistent current evidence.
    if (!consistent && (crossEvent || utc.state != RidUtcEvidenceState::OBSERVED)) return R::CLOCK_DOMAIN;
    return R::NONE; // Internal consistency only; source quality stays UNVERIFIED.
}
bool completeLocationEvidence(const RidBleLocationContext& c, const DroneStateV1& outgoing,
    const RidLocationAgeInfo& age, uint32_t now)
{
    if (contextIssue(c, now) != RidBleLocationRejection::NONE || !age.utcGenerationAvailable ||
        !outgoing.positionValid || !outgoing.locationTimestampValid || age.gpiSuppressed ||
        !age.receiveAgeAvailable || !age.timestampAgeAvailable || age.clockAmbiguous || age.timestampStale ||
        c.location.bootMs != age.positionBootMs || static_cast<uint32_t>(now - c.location.receivedMs) != age.receiveAgeMs ||
        c.location.utcUs != outgoing.locationTimestampUtcUs || !c.ageMonitor->describes(c.location)) return false;
    // Verify the supplied guard on a copy; never advance the main monitor twice.
    RidLocationAgeMonitor check = *c.ageMonitor;
    const auto actual = check.snapshot(now);
    return check.sameSelectionEpoch(*c.ageMonitor) && !actual.gpiSuppressed && actual.timestampAgeAvailable &&
        actual.receiveAgeMs == age.receiveAgeMs && actual.timestampAgeEstimateMs == age.timestampAgeEstimateMs;
}
}

bool RidBleLegacyFrame::encode(const uint8_t* message, size_t messageLength,
                               uint8_t counter, uint8_t* out, size_t outSize)
{
    if (out == nullptr || outSize < ADVERTISING_SIZE) return false;
    memset(out, 0, ADVERTISING_SIZE);
    if (message == nullptr || messageLength != MESSAGE_SIZE) return false;
    const uint8_t wireType = message[0] >> 4;
    if ((message[0] & 0x0f) != 2 || (wireType != 0 && wireType != 1 && wireType != 5)) return false;
    const uint8_t prefix[] = {0x1e, 0x16, 0xfa, 0xff, 0x0d};
    memcpy(out, prefix, sizeof(prefix));
    out[5] = counter;
    memcpy(out + 6, message, MESSAGE_SIZE);
    return true;
}

bool RidBleLegacyFrame::encodeSystem(RidSystemBleSource& source, const RidSystemBleToken& token,
    const RidSystemBleContext& context, uint32_t now, uint8_t counter, uint8_t* out, size_t size)
{
    if(!out || size<ADVERTISING_SIZE)return false;
    memset(out,0,ADVERTISING_SIZE);
    const auto e=source.evaluate(token,context,now);
    const auto* c=source.candidate(token);
    if(!authorized(e) || !c || c->handle!=e.handle || c->selection!=e.selection ||
        !c->event.valid || !c->applicabilityValid || c->systemPacket[0]!=0x42)return false;
    const uint8_t prefix[]={0x1e,0x16,0xfa,0xff,0x0d};
    memcpy(out,prefix,sizeof(prefix));out[5]=counter;
    memcpy(out+6,c->systemPacket,MESSAGE_SIZE);
    return true;
}

namespace
{
bool encodeInternalFrame(const uint8_t* message, size_t messageLength, uint8_t expectedWireType,
                         uint8_t counter, uint8_t* out, size_t outSize)
{
    if (out == nullptr || outSize < RidBleLegacyFrame::ADVERTISING_SIZE) return false;
    memset(out, 0, RidBleLegacyFrame::ADVERTISING_SIZE);
    if (message == nullptr || messageLength != RidBleLegacyFrame::MESSAGE_SIZE) return false;
    const uint8_t wireType = message[0] >> 4;
    if ((message[0] & 0x0f) != 2 || wireType != expectedWireType) return false;
    const uint8_t prefix[] = {0x1e, 0x16, 0xfa, 0xff, 0x0d};
    memcpy(out, prefix, sizeof(prefix));
    out[5] = counter;
    memcpy(out + 6, message, RidBleLegacyFrame::MESSAGE_SIZE);
    return true;
}
} // namespace

bool RidBleLegacyFrame::encodeSelfId(const uint8_t* message, size_t messageLength,
                                     uint8_t counter, uint8_t* out, size_t outSize)
{
    return encodeInternalFrame(message, messageLength, 3, counter, out, outSize);
}

bool RidBleLegacyFrame::encodeAuth(const uint8_t* message, size_t messageLength,
                                   uint8_t counter, uint8_t* out, size_t outSize)
{
    return encodeInternalFrame(message, messageLength, 2, counter, out, outSize);
}

RidBleBroadcaster::RidBleBroadcaster(RidBleTransport& transport,
                                   const RidBasicIdV1& identity, RidBleReporter reporter)
    : transport(transport), identity(identity), reporter(reporter)
{
    publicationTiming.setDeadline(static_cast<size_t>(RidBleMessageType::LOCATION),LOCATION_MAX_GAP_MS);
    for(const auto& slot:STATIC_SLOTS)publicationTiming.setDeadline(static_cast<size_t>(slot.type),slot.maxGapMs);
    publicationTiming.setShortGapLimit(DWELL_MS); // Diagnostic threshold only, not an ASTM minimum.
}

RidBleBroadcaster::RidBleBroadcaster(RidBleTransport& transport, const RidBasicIdV1& identity,
                                   RidOperatorIdType operatorType, const char* operatorId,
                                   RidBleReporter reporter)
    : RidBleBroadcaster(transport, identity, reporter)
{
    // Cache the encoder's validated output. No caller string pointer survives
    // construction, and no BLE operation occurs until begin()/update().
    operatorIdConfigured = true;
    operatorIdValid = RidOperatorIdEncoder().encode(operatorType, operatorId, operatorPacket);
}

void RidBleBroadcaster::report(RidBleDiagnosticKind kind, RidBleOperation operation,
                              int32_t status, uint32_t nowMs, uint32_t gapMs)
{
    if (reporter != nullptr)
    {
        RidBleDiagnostic d = diagnostics(nowMs);
        d.kind = kind;
        d.operation = operation;
        d.status = status;
        if (kind == RidBleDiagnosticKind::INITIALIZATION || kind == RidBleDiagnosticKind::BASIC_ID_REJECTED ||
            kind == RidBleDiagnosticKind::OPERATOR_ID_REJECTED)
            d.payloadLength = 0;
        if (kind == RidBleDiagnosticKind::DEADLINE_MISSED) d.gapMs = gapMs;
        if (kind == RidBleDiagnosticKind::LOCATION_AGE_CHANGED) d.locationAge = latestLocationAge;
        reporter(d);
    }
}

RidBleDiagnostic RidBleBroadcaster::diagnostics(uint32_t nowMs) const
{
    RidBleDiagnostic d{};
    d.kind = RidBleDiagnosticKind::ADVERTISING;
    d.operation = RidBleOperation::START;
    d.messageType = currentType;
    d.counter = advertisingData[5];
    d.payloadLength = framePrepared ? sizeof(advertisingData) : 0;
    d.nowMs = nowMs;
    d.gapMs = lastPublicationGapMs;
    d.restartGapAvailable = restartGapAvailable;
    d.restartGapMs = restartGapMs;
    d.maxRestartGapMs = maxRestartGapMs;
    d.switchLatencyMs = switchLatencyMs;
    d.callbackDelayMs = callbackDelayMs;
    d.callbackDelayAvailable = callbackDelayAvailable;
    d.preparedAgeMs = framePrepared ? static_cast<uint32_t>(nowMs - preparedMs) : 0;
    if(state == State::ADVERTISING || state == State::STOPPING)
    {
        const uint32_t evaluated=advertisingUsesProcessingClock?transport.publicationNowMs():nowMs;
        d.advertisingAgeAvailable=forwardTime(evaluated,advertisingStartedMs) &&
            forwardTime(evaluated,lastAdvertisingEvaluationMs);
        if(d.advertisingAgeAvailable)d.advertisingAgeMs=static_cast<uint32_t>(evaluated-advertisingStartedMs);
    }
    d.successfulUpdates = successfulUpdates;
    d.failedUpdates = failedUpdates;
    d.advertisingActive = state == State::ADVERTISING || state == State::STOPPING;
    d.locationAge = currentType == RidBleMessageType::LOCATION && framePrepared
        ? currentLocationAge(nowMs) : latestLocationAge;
    d.systemRevoked=systemRevoked;
    d.systemHandle=systemSelected?selectedSystem.handle:0;
    d.systemLocationSelection=systemSelected?selectedSystem.selection:0;
    d.systemRejection=systemRejection;
    d.systemAuthorizationReason=systemEvaluationResult.reason;
    return d;
}

RidLocationAgeInfo RidBleBroadcaster::currentLocationAge(uint32_t nowMs) const
{
    RidLocationAgeInfo age = selectedEvidenceAvailable ? selectedAge : preparedLocationAge;
    const uint32_t elapsed = static_cast<uint32_t>(nowMs - (selectedEvidenceAvailable ? selectedAgeAtMs : preparedMs));
    if (age.receiveAgeAvailable) age.receiveAgeMs = UINT32_MAX - age.receiveAgeMs < elapsed ? UINT32_MAX : age.receiveAgeMs + elapsed;
    if (age.timestampAgeAvailable)
    {
        // Saturate diagnostic addition rather than hiding an old timestamp.
        age.timestampAgeEstimateMs = UINT32_MAX - age.timestampAgeEstimateMs < elapsed
            ? UINT32_MAX : age.timestampAgeEstimateMs + elapsed;
        age.timestampStale = age.timestampStale ||
            age.timestampAgeEstimateMs > RidLocationAgeMonitor::MAX_DYNAMIC_AGE_MS;
    }
    age.gpiSuppressed = age.gpiSuppressed || age.timestampStale || age.clockAmbiguous;
    return age;
}

void RidBleBroadcaster::captureLocationEvidence(const RidBleLocationContext* c, const DroneStateV1& outgoing,
    const RidLocationAgeInfo& age, uint32_t now)
{
    selectedEvidenceAvailable = false;
    selectedRejection = RidBleLocationRejection::NONE;
    if (!c || !completeLocationEvidence(*c, outgoing, age, now)) return;
    selectedEvent = c->location; selectedIdentity = c->continuity.event;
    selectedMonitor = *c->ageMonitor; // Includes original anchor and strongest learned history.
    selectedAge = age; selectedAgeAtMs = now;
    selectedEvidenceAvailable = true;
}

RidBleLocationRejection RidBleBroadcaster::revalidateLocation(const RidBleLocationContext& c,
    const DroneStateV1& source, const RidLocationAgeInfo& age, uint32_t now)
{
    using R = RidBleLocationRejection;
    if (c.utcQuarantined) return R::UTC_QUARANTINE;
    if (!preparedLocationAge.utcGenerationAvailable || !age.utcGenerationAvailable ||
        preparedLocationAge.utcGeneration != age.utcGeneration) return R::UTC_GENERATION;
    if (!selectedEvidenceAvailable) return R::EVIDENCE_UNAVAILABLE;
    if (!c.available || !c.ageMonitor || !c.continuity.available) return R::EVIDENCE_UNAVAILABLE;
    if (!selectedMonitor.sameSelectionEpoch(*c.ageMonitor)) return R::SOURCE_HISTORY;
    if (c.continuity.systemId != selectedIdentity.systemId || c.continuity.componentId != selectedIdentity.componentId ||
        c.continuity.clockGeneration != selectedIdentity.clockGeneration ||
        c.continuity.lifecycleGeneration != selectedIdentity.lifecycleGeneration ||
        c.location.sourceGeneration != selectedEvent.sourceGeneration) return R::SOURCE_SESSION;
    // Only SYSTEM_TIME is followed. A new GPI cannot change this copy's event,
    // first RX, captured UTC/anchor, accumulated history or expiry latch.
    selectedAge = selectedMonitor.selectedSnapshot(now, *c.ageMonitor);
    selectedAge.utcGenerationAvailable = preparedLocationAge.utcGenerationAvailable;
    selectedAge.utcGeneration = preparedLocationAge.utcGeneration;
    selectedAgeAtMs = now;
    if (!selectedAge.receiveAgeAvailable || selectedAge.receiveAgeMs >= RidLocationAgeMonitor::MAX_DYNAMIC_AGE_MS ||
        selectedAge.timestampStale) return R::SELECTED_EXPIRED;
    const auto issue = contextIssue(c, now, !matchesEvent(selectedIdentity, c.location));
    if (issue != R::NONE) return issue;
    const bool localPositionFailure = !matchesEvent(selectedIdentity, c.location) &&
        !c.location.positionAccepted && !c.location.eventUsable;
    if ((!source.positionValid && !localPositionFailure) || !source.locationTimestampValid) return R::EVENT_INVALID;
    if (!selectedAge.timestampAgeAvailable || selectedAge.clockAmbiguous || selectedAge.gpiSuppressed)
        return R::ORIGINAL_TIMING;
    return R::NONE;
}

bool RidBleBroadcaster::setLocationObserver(RidBleLocationObserver* observer)
{
    if (state != State::NOT_STARTED) return false;
    locationObserver = observer;
    return true;
}

bool RidBleBroadcaster::attachSystemSource(RidSystemBleSource* source)
{
    if(state!=State::NOT_STARTED)return false;
    systemSource=source;return true;
}
bool RidBleBroadcaster::setSystemProvider(RidSystemBleProvider* provider)
{ return attachSystemSource(provider); }

bool RidBleBroadcaster::setSelfId(RidSelfIdDescType descType, const char* description)
{
    if (state != State::NOT_STARTED && state != State::READY) return false;
    selfIdConfigured = true;
    selfIdValid = RidSelfIdEncoder().encode(descType, description, selfIdPacket);
    return selfIdValid;
}

bool RidBleBroadcaster::setAuthSource(RidAuthSource* source)
{
    if (state != State::NOT_STARTED && state != State::READY) return false;
    authSource = source;
    return true;
}

bool RidBleBroadcaster::systemSchedulingEnabled() const
{ return systemSource && systemSource->schedulingEnabled(); }

const char* RidBleBroadcaster::systemStateForDiagnostics() const
{
    if(!systemSelected)return "NOT_SELECTED";
    switch(state)
    {
#define NAME(x) case State::x:return #x
        NAME(NOT_STARTED);NAME(READY);NAME(CONFIGURING);NAME(READY_TO_START);
        NAME(STARTING);NAME(ADVERTISING);NAME(STOPPING);NAME(FAULT);
#undef NAME
    }
    return "UNKNOWN";
}

void RidBleBroadcaster::revokeSystem(RidBleSystemRejection reason, uint32_t now)
{
    if(systemRevoked)return;
    systemRevoked=true;systemRejection=reason;
    if(framePrepared && currentType==RidBleMessageType::SYSTEM)
        report(RidBleDiagnosticKind::SYSTEM_REVOKED,RidBleOperation::FRAME,0,now);
}

bool RidBleBroadcaster::revalidateSystem(const RidSystemBleContext* context, uint32_t now)
{
    if(systemRevoked || !systemSelected)return false;
    if(!systemSchedulingEnabled() || !context)
    {revokeSystem(RidBleSystemRejection::AUTHORIZATION,now);return false;}
    systemEvaluationResult=systemSource->evaluate(systemToken,*context,now);
    const auto* c=systemSource->candidate(systemToken);
    if(!authorized(systemEvaluationResult))
    {revokeSystem(RidBleSystemRejection::AUTHORIZATION,now);return false;}
    // Payload equality is never association. Check the original handle,
    // Location selection, complete event and all clock/UTC bindings as well.
    if(!c || c->handle!=selectedSystem.handle || c->selection!=selectedSystem.selection ||
        c->event!=selectedSystem.event || c->sourceGeneration!=selectedSystem.sourceGeneration ||
        systemEvaluationResult.handle!=selectedSystem.handle || systemEvaluationResult.selection!=selectedSystem.selection ||
        !context->sourceGenerationAvailable || context->sourceGeneration!=selectedSystem.sourceGeneration ||
        !context->utcGenerationAvailable || context->utcQuarantined ||
        context->utcGeneration!=selectedSystem.locationGuard.utcGeneration ||
        c->locationGuard.utcGeneration!=selectedSystem.locationGuard.utcGeneration ||
        c->applicabilityUtcUs!=selectedSystem.applicabilityUtcUs ||
        c->locationAnchorUtcUs!=selectedSystem.locationAnchorUtcUs ||
        c->locationAnchorBootMs!=selectedSystem.locationAnchorBootMs ||
        c->locationAnchorReceivedMs!=selectedSystem.locationAnchorReceivedMs ||
        memcmp(c->systemPacket,selectedSystem.systemPacket,25)!=0)
    {revokeSystem(RidBleSystemRejection::BINDING,now);return false;}
    return true;
}

#if RID_LOCATION_L4_DIAGNOSTIC
bool RidBleBroadcaster::setLocationDiagnostics(RidLocationL4Diagnostics* diagnostics)
{
    if (state != State::NOT_STARTED) return false;
    locationDiagnostics = diagnostics; return true;
}
const char* RidBleBroadcaster::l4StateName() const
{
    switch (state)
    {
#define L4_STATE(x) case State::x: return #x
        L4_STATE(NOT_STARTED); L4_STATE(READY); L4_STATE(CONFIGURING); L4_STATE(READY_TO_START);
        L4_STATE(STARTING); L4_STATE(ADVERTISING); L4_STATE(STOPPING); L4_STATE(FAULT);
#undef L4_STATE
    }
    return "UNKNOWN";
}
void RidBleBroadcaster::l4Record(RidLocationL4BleEvent event, uint32_t nowMs, bool available, uint32_t completed, uint32_t stopMask)
{
    if (static_cast<uint8_t>(currentType) >= 3) return; // Existing L4 publication storage has three types.
    if (locationDiagnostics)
        locationDiagnostics->ble(event, l4StateName(), static_cast<uint8_t>(currentType), locationSelection,
            advertisingData[5], nowMs, currentLocationAge(nowMs), available, completed, stopMask);
}
#endif

bool RidBleBroadcaster::begin(uint32_t nowMs)
{
    if (state != State::NOT_STARTED) return false;
    const auto result = RidBasicIdEncoder().encode(identity, basicPacket, sizeof(basicPacket));
    basicIdValid = result == RidBasicIdEncodeResult::SUCCESS;
    if (!basicIdValid)
        report(RidBleDiagnosticKind::BASIC_ID_REJECTED, RidBleOperation::BASIC_VALIDATE,
               static_cast<int32_t>(result), nowMs);
    if (operatorIdConfigured && !operatorIdValid)
        report(RidBleDiagnosticKind::OPERATOR_ID_REJECTED, RidBleOperation::OPERATOR_VALIDATE, 1, nowMs);
    const int32_t status = transport.begin();
    report(RidBleDiagnosticKind::INITIALIZATION, RidBleOperation::INITIALIZE, status, nowMs);
    state = status == 0 ? State::READY : State::FAULT;
    return status == 0;
}

bool RidBleBroadcaster::healthy() const
{
    return state != State::NOT_STARTED && state != State::FAULT;
}

RidBleOperation RidBleBroadcaster::pendingOperation() const
{
    if (state == State::STOPPING) return RidBleOperation::STOP;
    if (state == State::CONFIGURING) return RidBleOperation::CONFIGURE;
    return RidBleOperation::START;
}

void RidBleBroadcaster::fail(RidBleOperation operation, int32_t status, uint32_t nowMs)
{
    publicationTiming.stop(static_cast<size_t>(currentType),timingRequest,RidBleTimingStop::FAULT,0,nowMs);
    if(currentType==RidBleMessageType::SYSTEM)revokeSystem(RidBleSystemRejection::REVOKED,nowMs);
    if (locationObserver != nullptr) locationObserver->locationAborted(locationSelection, nowMs);
    ++failedUpdates;
    state = State::FAULT;
#if RID_LOCATION_L4_DIAGNOSTIC
    l4Record(RidLocationL4BleEvent::ERROR, nowMs);
    l4Record(RidLocationL4BleEvent::STOP_REQUEST, nowMs, false, 0, L4_STOP_FAULT);
#endif
    report(RidBleDiagnosticKind::ERROR, operation, status, nowMs);
    // Stop is best effort if controller state is uncertain. No new frames are
    // submitted after a fault; reset is required. Never wait inside the loop.
    const int32_t stopStatus = transport.stop();
    if (stopStatus != 0 && operation != RidBleOperation::STOP)
        report(RidBleDiagnosticKind::ERROR, RidBleOperation::STOP, stopStatus, nowMs);
}

void RidBleBroadcaster::update(uint32_t nowMs, const DroneStateV1& freshnessCheckedState,
                               const RidLocationAgeInfo& locationAge, const RidBleLocationContext* locationContext,
                               const RidSystemBleContext* systemContext)
{
    RidBlePublicationTiming<MESSAGE_TYPE_COUNT>::PollOnExit timingPoll(publicationTiming,transport);
    const bool suppressionChanged = latestLocationAge.gpiSuppressed != locationAge.gpiSuppressed;
    latestLocationAge = locationAge;
    if (!healthy()) return;
    // Also runs during STOPPING: revocation remains latched while an operation
    // is outstanding, including if current evidence recovers before STARTED.
    if(currentType==RidBleMessageType::SYSTEM && framePrepared)
        revalidateSystem(systemContext,nowMs);
    if (suppressionChanged)
        report(RidBleDiagnosticKind::LOCATION_AGE_CHANGED, RidBleOperation::FRAME, 0, nowMs);
    DroneStateV1 outgoingState = RidLocationAgeMonitor::forAdvertising(freshnessCheckedState, locationAge);
    if (locationContext && outgoingState.locationTimestampValid &&
        !completeLocationEvidence(*locationContext, outgoingState, locationAge, nowMs))
    {
        auto unavailable = locationAge; unavailable.gpiSuppressed = true;
        outgoingState = RidLocationAgeMonitor::forAdvertising(outgoingState, unavailable);
    }
    bool selectedEligible = false;
    RidBleLocationRejection rejection = RidBleLocationRejection::NONE;
    if (currentType == RidBleMessageType::LOCATION && framePrepared && preparedTimestampValid && locationContext)
    {
        rejection = revalidateLocation(*locationContext, freshnessCheckedState, locationAge, nowMs);
        selectedEligible = rejection == RidBleLocationRejection::NONE && !locationRevoked;
    }
    const bool legacyRevocation = !locationContext && (!outgoingState.locationTimestampValid ||
        (preparedLocationAge.utcGenerationAvailable &&
         (!locationAge.utcGenerationAvailable || preparedLocationAge.utcGeneration != locationAge.utcGeneration)));
    if (currentType == RidBleMessageType::LOCATION && framePrepared && preparedTimestampValid &&
        (legacyRevocation || (locationContext && !selectedEligible)))
    {
        // Latch revocation across an outstanding STARTED callback, even if new
        // coherent telemetry recovers before the controller acknowledges start.
#if RID_LOCATION_L4_DIAGNOSTIC
        if (!locationRevoked)
        {
            uint32_t why = !locationContext && !outgoingState.locationTimestampValid ? L4_STOP_LATEST_TIMESTAMP : L4_STOP_NONE;
            if (locationContext)
            {
                if (rejection == RidBleLocationRejection::UTC_QUARANTINE) why |= L4_STOP_UTC_QUARANTINE;
                else if (rejection == RidBleLocationRejection::UTC_GENERATION) why |= L4_STOP_UTC_GENERATION;
                else if (rejection == RidBleLocationRejection::SELECTED_EXPIRED)
                {
                    const auto own = currentLocationAge(nowMs);
                    if (own.receiveAgeAvailable && own.receiveAgeMs >= RidLocationAgeMonitor::MAX_DYNAMIC_AGE_MS) why |= L4_STOP_OWN_RX_EXPIRED;
                    if (own.timestampStale) why |= L4_STOP_OWN_TIMESTAMP_STALE;
                }
                else if (rejection == RidBleLocationRejection::ORIGINAL_TIMING) why |= L4_STOP_OWN_TIMING;
                else if (rejection == RidBleLocationRejection::EVIDENCE_UNAVAILABLE) why |= L4_STOP_EVIDENCE_MISSING;
                else if (rejection == RidBleLocationRejection::CLOCK_DOMAIN) why |= L4_STOP_CLOCK_DOMAIN;
                else if (rejection == RidBleLocationRejection::EVENT_INVALID) why |= L4_STOP_EVENT_INVALID;
                else if (rejection == RidBleLocationRejection::SOURCE_HISTORY) why |= L4_STOP_HARD_INPUT_EPOCH;
                else why |= L4_STOP_SOURCE_SESSION;
            }
            if (preparedLocationAge.utcGenerationAvailable &&
                (!locationAge.utcGenerationAvailable || preparedLocationAge.utcGeneration != locationAge.utcGeneration)) why |= L4_STOP_UTC_GENERATION;
            l4Record(RidLocationL4BleEvent::REVOKED, nowMs, false, 0, why);
        }
#endif
        if (!locationRevoked && locationObserver != nullptr)
            locationObserver->locationAborted(locationSelection, nowMs);
        if (!locationRevoked) selectedRejection = rejection;
        locationRevoked = true;
    }
#if RID_LOCATION_L4_DIAGNOSTIC
    if (selectedEligible && locationAge.gpiSuppressed && locationContext && locationContext->location.eventUsable &&
        locationContext->location.observation != selectedEvent.observation &&
        lastRetainedObservation != locationContext->location.observation)
    {
        lastRetainedObservation = locationContext->location.observation;
        l4Record(RidLocationL4BleEvent::REVALIDATED, nowMs);
    }
#endif

    // Configuration (including refreshes) and start share a bounded deadline.
    // Do not accept a late callback and start an old Location after a loop stall.
    // New timed STOP requests use P. Do not compare their origin with saved E
    // on the next call. CONFIGURE/START snapshot deadlines remain unchanged.
    const uint32_t stageNow=state==State::STOPPING && stopUsesProcessingClock?transport.publicationNowMs():nowMs;
    if(state==State::STOPPING && stopUsesProcessingClock && !forwardTime(stageNow,stageStartedMs))
    {fail(RidBleOperation::STOP,INVALID_CALLBACK_TIME,nowMs);return;}
    if ((state == State::CONFIGURING || state == State::STARTING || state == State::STOPPING) &&
        static_cast<uint32_t>(stageNow - stageStartedMs) >= GAP_OPERATION_TIMEOUT_MS)
    {
        fail(pendingOperation(), OPERATION_TIMEOUT, nowMs);
        return;
    }

    // At most one completion per call; callbacks only enqueue these small events.
    RidBleTransportEvent event;
    if (transport.poll(event))
    {
        if (event.type == RidBleEventType::QUEUE_OVERFLOW)
        {
            fail(RidBleOperation::EVENT_QUEUE, UNEXPECTED_EVENT, nowMs);
            return;
        }
        const bool expected =
            (state == State::CONFIGURING && event.type == RidBleEventType::CONFIGURED) ||
            (state == State::STARTING && event.type == RidBleEventType::STARTED) ||
            (state == State::STOPPING && event.type == RidBleEventType::STOPPED);
        if (!expected || event.status != 0)
        {
            fail(pendingOperation(), expected ? event.status : UNEXPECTED_EVENT, nowMs);
            return;
        }
        const uint32_t completedMs = event.timeAvailable ? event.completedMs : nowMs;
        const uint32_t processedMs=transport.publicationNowMs(); // After successful dequeue.
        const uint32_t requestMs=state==State::STARTING?timingRequestMs:
            state==State::STOPPING?stopRequestedMs:stageStartedMs;
        callbackDelayAvailable=event.timeAvailable && forwardTime(processedMs,completedMs) && forwardTime(processedMs,nowMs);
        callbackDelayMs=callbackDelayAvailable?static_cast<uint32_t>(processedMs-completedMs):0;
        const bool invalidCallbackTime=event.timeAvailable &&
            (!forwardTime(processedMs,nowMs) || !forwardTime(processedMs,completedMs) ||
             !forwardTime(completedMs,requestMs) ||
             (state==State::STARTING && stoppedObserved && stoppedTimeAvailable &&
              (!forwardTime(completedMs,stoppedMs) || !forwardTime(completedMs,stopRequestedMs))));
        if(state==State::STARTING)
        {
            dwellTiming=RidBleDwellTimingEvidence();
            dwellTiming.available=true;dwellTiming.messageType=currentType;dwellTiming.identity=timingRequest;
            dwellTiming.requestedMs=timingRequestMs;dwellTiming.snapshotMs=nowMs;
            dwellTiming.completedMs=event.completedMs;dwellTiming.completionAvailable=event.timeAvailable;
            dwellTiming.processedMs=processedMs;dwellTiming.callbackDelayAvailable=callbackDelayAvailable;
            dwellTiming.callbackDelayMs=callbackDelayMs;dwellTiming.processingClockUsed=event.timeAvailable;
        }
        // System retains its existing nonfatal revocation/earliest-STOP path.
        // Other invalid timed callbacks use the existing lifecycle fault STOP.
        if(invalidCallbackTime && !(state==State::STARTING && currentType==RidBleMessageType::SYSTEM))
        {
            if(state==State::STARTING)
            {
                // Preserve B3C's original raw exclusion operands/counters.
                if(!forwardTime(completedMs,timingRequestMs) || !forwardTime(processedMs,completedMs))
                    publicationTiming.record(static_cast<size_t>(currentType),timingRequest,timingRequestMs,
                        event.timeAvailable,event.completedMs,processedMs,locationRevoked,
                        event.processingTimeAvailable,event.processingMs,true,nowMs);
                dwellTiming.stopReason=RidBleTimingStop::FAULT;
            }
            fail(pendingOperation(),INVALID_CALLBACK_TIME,nowMs);return;
        }
        if (state == State::STOPPING)
        {
#if RID_LOCATION_L4_DIAGNOSTIC
            l4Record(RidLocationL4BleEvent::STOPPED, nowMs, event.timeAvailable, completedMs);
#endif
            stoppedMs = completedMs;
            stoppedTimeAvailable = event.timeAvailable;
            stoppedObserved = true;
            state = State::READY;
        }
        else if (state == State::CONFIGURING)
        {
#if RID_LOCATION_L4_DIAGNOSTIC
            l4Record(RidLocationL4BleEvent::CONFIGURED, nowMs, event.timeAvailable, completedMs);
#endif
            state = State::READY_TO_START;
        }
        else
        {
            // E remains the guard/request/Pairing timeline. C is never retimed.
            const uint32_t systemAckMs = processedMs;
            const bool invalidSystemStart=currentType==RidBleMessageType::SYSTEM &&
                (invalidCallbackTime || !revalidateSystem(systemContext,nowMs) || !event.timeAvailable ||
                 static_cast<uint32_t>(completedMs-systemStartRequestedMs)>INT32_MAX ||
                 static_cast<uint32_t>(systemAckMs-nowMs)>INT32_MAX ||
                 static_cast<uint32_t>(systemAckMs-completedMs)>INT32_MAX);
            if(invalidSystemStart)
            {
                // Controller START cannot be cancelled synchronously. Account
                // for its physical state, but never publish/consume a counter,
                // commit Location, or revive an invalid token. STOP below.
                revokeSystem(RidBleSystemRejection::COMPLETION_TIME,nowMs);
                advertisingStartedMs=completedMs;state=State::ADVERTISING;
                advertisingUsesProcessingClock=event.timeAvailable;lastAdvertisingEvaluationMs=processedMs;
                advanceStatic(RidBleMessageType::SYSTEM);nextType=RidBleMessageType::LOCATION;
            }
            else
            {
            const size_t index = static_cast<size_t>(currentType);
            const uint32_t gap = static_cast<uint32_t>(completedMs - lastPublishedMs[index]);
            lastPublicationGapMs = published[index] ? gap : 0;
            const uint32_t maxGap = currentType == RidBleMessageType::LOCATION ? LOCATION_MAX_GAP_MS
                : STATIC_SLOTS[staticIndex(currentType)].maxGapMs;
            if (published[index] && gap > maxGap)
                report(RidBleDiagnosticKind::DEADLINE_MISSED, RidBleOperation::START, 0, nowMs, gap);
            lastPublishedMs[index] = completedMs;
            published[index] = true;
            if (currentType == RidBleMessageType::AUTH && authSource != nullptr)
            {
                // ASTM F3411-22a 5.4.4.2 (BUR0060): all pages in a multi-page
                // Authentication set share the same Message Counter; advance
                // the counter only once the last page in the set completes.
                const size_t pages = authSource->pageCount();
                const size_t cur = authSource->currentPageIndex();
                authSource->advancePage(nowMs);
                if (pages == 0 || cur + 1 >= pages)
                {
                    nextCounter[index] = static_cast<uint8_t>(nextCounter[index] + 1U);
                }
            }
            else
            {
                nextCounter[index] = static_cast<uint8_t>(nextCounter[index] + 1U);
            }
            ++successfulUpdates;
            // Observe only this accepted STARTED operation's ORIGINAL callback
            // time. Missing/invalid timing never falls back to loop time here.
            publicationTiming.record(index,timingRequest,timingRequestMs,event.timeAvailable,
                event.completedMs,transport.publicationNowMs(),locationRevoked || systemRevoked,
                event.processingTimeAvailable,event.processingMs,true,nowMs);
            advertisingStartedMs = completedMs;
            advertisingUsesProcessingClock=event.timeAvailable;
            lastAdvertisingEvaluationMs=event.timeAvailable?processedMs:nowMs;
            dwellTiming.startAccepted=true;
            if (stoppedObserved)
            {
                restartGapAvailable = event.timeAvailable && stoppedTimeAvailable;
                restartGapMs = restartGapAvailable?static_cast<uint32_t>(completedMs - stoppedMs):0;
                if (restartGapAvailable && restartGapMs > maxRestartGapMs) maxRestartGapMs = restartGapMs;
                switchLatencyMs = restartGapAvailable?static_cast<uint32_t>(completedMs - stopRequestedMs):0;
                stoppedObserved = false;
            }
            if (currentType == RidBleMessageType::LOCATION) nextType = nextStaticMessage();
            else
            {
                // Always place Location between static ID slots. Advance the
                // static rotation only after its successful start completion.
                advanceStatic(currentType);
                nextType = RidBleMessageType::LOCATION;
            }
            state = State::ADVERTISING;
#if RID_LOCATION_L4_DIAGNOSTIC
            l4Record(RidLocationL4BleEvent::STARTED, nowMs, event.timeAvailable, completedMs);
#endif
            if (currentType == RidBleMessageType::LOCATION && locationObserver != nullptr && !locationRevoked)
                locationObserver->locationStarted(locationSelection, completedMs, event.timeAvailable, nowMs);
            report(RidBleDiagnosticKind::ADVERTISING, RidBleOperation::START, 0, nowMs);
            }
        }
    }

    if (state == State::READY)
    {
        if (authSource != nullptr)
        {
            RidAuthInputs authInputs;
            authInputs.hasBasicId = basicIdValid;
            if (basicIdValid) memcpy(authInputs.basicIdPacket, basicPacket, sizeof(basicPacket));
            authInputs.hasOperatorId = operatorIdValid;
            if (operatorIdValid) memcpy(authInputs.operatorIdPacket, operatorPacket, sizeof(operatorPacket));
            authInputs.hasSelfId = selfIdValid;
            if (selfIdValid) memcpy(authInputs.selfIdPacket, selfIdPacket, sizeof(selfIdPacket));
            authInputs.hasLocation = true;
            RidLocationEncoder().encode(RidLocationMapper().map(outgoingState), authInputs.locationPacket);
            authInputs.unixTimestampValid = outgoingState.locationTimestampValid;
            authInputs.unixTimestampSeconds = outgoingState.locationTimestampValid
                ? (outgoingState.locationTimestampUtcUs / 1000000ULL)
                : 0ULL;
            authSource->update(nowMs, authInputs);
        }
        // Prefer fresh Location after a delayed loop instead of catching up
        // missed slots with stale cached packets. Healthy operation alternates.
        currentType = nextType;
        systemSelected=false;systemRevoked=false;systemRejection=RidBleSystemRejection::NONE;
        systemToken=RidSystemBleToken();
        if ((!basicIdValid && !operatorIdValid && !systemSchedulingEnabled() && !selfIdValid && !authAvailable()) ||
            (published[1] && static_cast<uint32_t>(nowMs - lastPublishedMs[1]) >= 750))
            currentType = RidBleMessageType::LOCATION;
        if(currentType!=RidBleMessageType::LOCATION)currentType=selectStatic(nowMs,systemContext);
        uint8_t packet[25];
        if (currentType == RidBleMessageType::BASIC_ID) memcpy(packet, basicPacket, sizeof(packet));
        else if (currentType == RidBleMessageType::OPERATOR_ID) memcpy(packet, operatorPacket, sizeof(packet));
        else if (currentType == RidBleMessageType::SELF_ID) memcpy(packet, selfIdPacket, sizeof(packet));
        else if (currentType == RidBleMessageType::AUTH)
        {
            if (authSource == nullptr || !authSource->currentPagePacket(packet))
            {
                advanceStatic(currentType);
                currentType = RidBleMessageType::LOCATION;
                RidLocationEncoder().encode(RidLocationMapper().map(outgoingState), packet);
            }
        }
        else if(currentType==RidBleMessageType::SYSTEM)memcpy(packet,selectedSystem.systemPacket,sizeof(packet));
        else RidLocationEncoder().encode(RidLocationMapper().map(outgoingState), packet);
        bool framed = false;
        if (currentType == RidBleMessageType::SYSTEM)
        {
            framed = revalidateSystem(systemContext,nowMs) &&
              RidBleLegacyFrame::encodeSystem(*systemSource,systemToken,*systemContext,nowMs,
                  nextCounter[static_cast<size_t>(currentType)],advertisingData,sizeof(advertisingData)) &&
              revalidateSystem(systemContext,nowMs) &&
              memcmp(advertisingData+6,selectedSystem.systemPacket,25)==0;
        }
        else if (currentType == RidBleMessageType::SELF_ID)
        {
            framed = RidBleLegacyFrame::encodeSelfId(packet, sizeof(packet),
                                                     nextCounter[static_cast<size_t>(currentType)],
                                                     advertisingData, sizeof(advertisingData));
        }
        else if (currentType == RidBleMessageType::AUTH)
        {
            framed = RidBleLegacyFrame::encodeAuth(packet, sizeof(packet),
                                                   nextCounter[static_cast<size_t>(currentType)],
                                                   advertisingData, sizeof(advertisingData));
        }
        else
        {
            framed = RidBleLegacyFrame::encode(packet, sizeof(packet),
                                               nextCounter[static_cast<size_t>(currentType)],
                                               advertisingData, sizeof(advertisingData));
        }
        if(!framed && currentType==RidBleMessageType::SYSTEM)
        {
            revokeSystem(RidBleSystemRejection::AUTHORIZATION,nowMs);
            advanceStatic(currentType);nextType=nextStaticMessage();
            framePrepared=false;return; // No controller request with rejected bytes.
        }
        if (!framed)
        {
            fail(RidBleOperation::FRAME, INVALID_FRAME, nowMs);
            return;
        }
        if (currentType == RidBleMessageType::LOCATION && locationObserver != nullptr)
        {
            // Exhaustion disables observation rather than reusing an identity.
            // It does not change the existing advertiser's behavior.
            if (locationSelection == UINT64_MAX)
            {
                locationObserver->locationAborted(locationSelection, nowMs);
                locationObserver = nullptr;
            }
            else
                locationObserver->locationPrepared(++locationSelection, nowMs, outgoingState,
                                                   locationAge, packet, sizeof(packet));
        }
        state = State::CONFIGURING;
        preparedMs = nowMs;
        framePrepared = true;
        currentLocationSuppressed = locationAge.gpiSuppressed;
        currentLocationSuppressed = currentLocationSuppressed || !outgoingState.positionValid;
        preparedLocationAge = locationAge;
        preparedTimestampValid = outgoingState.locationTimestampValid;
        locationRevoked = false;
        if (currentType == RidBleMessageType::LOCATION)
            captureLocationEvidence(locationContext, outgoingState, locationAge, nowMs);
        else selectedEvidenceAvailable = false;
        stageStartedMs = nowMs;
#if RID_LOCATION_L4_DIAGNOSTIC
        if (currentType == RidBleMessageType::LOCATION && locationDiagnostics)
            locationDiagnostics->prepared(nowMs, locationSelection, packet, sizeof(packet), l4StateName(), advertisingData[5]);
        l4Record(RidLocationL4BleEvent::CONFIGURE_REQUEST, nowMs);
#endif
        const int32_t status = transport.configure(advertisingData, sizeof(advertisingData));
        if (status != 0) fail(RidBleOperation::CONFIGURE, status, nowMs);
    }
    else if (state == State::READY_TO_START)
    {
        if(currentType==RidBleMessageType::SYSTEM && !revalidateSystem(systemContext,nowMs))
        {
            // The configure completion has now been drained; replacing its
            // data is safe. Do not wait out a dwell or issue START for it.
            advanceStatic(currentType);nextType=nextStaticMessage();
            state=State::READY;framePrepared=false;return;
        }
        if (currentType == RidBleMessageType::LOCATION &&
            !(locationContext && selectedEligible && locationAge.gpiSuppressed))
        {
            uint8_t latest[25];
            RidLocationEncoder().encode(RidLocationMapper().map(outgoingState), latest);
            // Replacement after CONFIGURED is allowed; an outstanding request
            // keeps its identity until its acknowledgement. Retired selections
            // get a new identity, including byte-identical event replacement.
            if (locationContext && locationObserver && (locationRevoked ||
                (selectedEvidenceAvailable && !matchesEvent(selectedIdentity, locationContext->location))))
            {
                locationObserver->locationAborted(locationSelection, nowMs);
                if (locationSelection == UINT64_MAX) { fail(RidBleOperation::FRAME, INVALID_FRAME, nowMs); return; }
                ++locationSelection;
            }
#if RID_LOCATION_L4_DIAGNOSTIC
            if (locationDiagnostics) locationDiagnostics->prepared(nowMs, locationSelection, latest, sizeof(latest), l4StateName(), advertisingData[5]);
#endif
            // Event metadata can change even when quantized bytes are identical.
            if (locationObserver != nullptr)
                locationObserver->locationPrepared(locationSelection, nowMs, outgoingState,
                                                   locationAge, latest, sizeof(latest));
            if (memcmp(latest, advertisingData + 6, sizeof(latest)) != 0)
            {
                // Telemetry/freshness changed while GAP configured the packet.
                // Refresh without consuming a counter or extending the deadline.
                memcpy(advertisingData + 6, latest, sizeof(latest));
                preparedMs = nowMs;
                currentLocationSuppressed = locationAge.gpiSuppressed || !outgoingState.positionValid;
                preparedLocationAge = locationAge;
                preparedTimestampValid = outgoingState.locationTimestampValid;
                locationRevoked = false;
                captureLocationEvidence(locationContext, outgoingState, locationAge, nowMs);
                state = State::CONFIGURING;
#if RID_LOCATION_L4_DIAGNOSTIC
                l4Record(RidLocationL4BleEvent::CONFIGURE_REQUEST, nowMs);
#endif
                const int32_t status = transport.configure(advertisingData, sizeof(advertisingData));
                if (status != 0) fail(RidBleOperation::CONFIGURE, status, nowMs);
                return;
            }
            preparedMs = nowMs;
            preparedLocationAge = locationAge;
            preparedTimestampValid = outgoingState.locationTimestampValid;
            locationRevoked = false; // Equal bytes were revalidated against current evidence too.
            captureLocationEvidence(locationContext, outgoingState, locationAge, nowMs);
        }
        state = State::STARTING;
        timingRequest=RidBlePublicationIdentity();timingRequestMs=nowMs;
        if(timingRequestSequence!=UINT64_MAX)
        {
            timingRequest.available=true;timingRequest.request=++timingRequestSequence;
            timingRequest.plannedType=static_cast<uint8_t>(nextType);
            timingRequest.staticAvailability=(basicIdValid?1:0)|(operatorIdValid?2:0);
            timingRequest.locationSelectionAvailable=currentType==RidBleMessageType::LOCATION && locationObserver;
            timingRequest.locationSelection=locationSelection;
            if(currentType==RidBleMessageType::SYSTEM)
            {
                timingRequest.locationSelectionAvailable=true;timingRequest.locationSelection=selectedSystem.selection;
                timingRequest.systemHandleAvailable=true;timingRequest.systemHandle=selectedSystem.handle;
            }
        }
        if(currentType==RidBleMessageType::SYSTEM)systemStartRequestedMs=nowMs;
#if RID_LOCATION_L4_DIAGNOSTIC
        l4Record(RidLocationL4BleEvent::START_REQUEST, nowMs);
#endif
        if (currentType == RidBleMessageType::LOCATION && locationObserver != nullptr)
            locationObserver->locationStarting(locationSelection, nowMs);
        const int32_t status = transport.start();
        if (status != 0) fail(RidBleOperation::START, status, nowMs);
    }
    else if (state == State::ADVERTISING)
    {
        const uint32_t dwellNow=advertisingUsesProcessingClock?transport.publicationNowMs():nowMs;
        const bool timeValid=forwardTime(dwellNow,advertisingStartedMs) &&
            forwardTime(dwellNow,lastAdvertisingEvaluationMs) &&
            (!advertisingUsesProcessingClock || forwardTime(dwellNow,nowMs));
        dwellTiming.dwellSnapshotMs=nowMs;dwellTiming.dwellProcessedMs=dwellNow;
        dwellTiming.dwellAgeAvailable=timeValid;
        dwellTiming.dwellAgeMs=timeValid?static_cast<uint32_t>(dwellNow-advertisingStartedMs):0;
        if(!timeValid && !systemRevoked && !locationRevoked)
        {dwellTiming.stopReason=RidBleTimingStop::FAULT;fail(RidBleOperation::STOP,INVALID_CALLBACK_TIME,nowMs);return;}
        if(timeValid)lastAdvertisingEvaluationMs=dwellNow;
        const bool dwellExpired=timeValid && dwellTiming.dwellAgeMs>=DWELL_MS;
        if(systemRevoked || locationRevoked || dwellExpired ||
              (currentType == RidBleMessageType::LOCATION && !currentLocationSuppressed &&
               (((!locationContext || !preparedTimestampValid) && (locationAge.gpiSuppressed || !outgoingState.positionValid)) ||
                currentLocationAge(nowMs).timestampStale ||
                (preparedLocationAge.receiveAgeAvailable && currentLocationAge(nowMs).receiveAgeMs >= 1000))))
    {
        state = State::STOPPING;
        stopUsesProcessingClock=advertisingUsesProcessingClock;
        stageStartedMs=stopRequestedMs=dwellNow;
        const auto timingCause=locationRevoked?RidBleTimingStop::LOCATION_REVOKED:
            systemRevoked?RidBleTimingStop::SYSTEM_REVOKED:
            dwellExpired?RidBleTimingStop::DWELL:RidBleTimingStop::EARLY_LOCATION;
        dwellTiming.stopReason=timingCause;
        publicationTiming.stop(static_cast<size_t>(currentType),timingRequest,timingCause,
            static_cast<uint8_t>(currentType==RidBleMessageType::LOCATION?static_cast<unsigned>(selectedRejection):static_cast<unsigned>(systemRejection)),dwellNow);
#if RID_LOCATION_L4_DIAGNOSTIC
        uint32_t why = locationRevoked ? L4_STOP_LOCATION_REVOKED : L4_STOP_NONE;
        if (dwellExpired) why |= L4_STOP_DWELL;
        if (currentType == RidBleMessageType::LOCATION && !currentLocationSuppressed)
        {
            if ((!locationContext || !preparedTimestampValid) && locationAge.gpiSuppressed) why |= L4_STOP_LATEST_GUARD;
            if ((!locationContext || !preparedTimestampValid) && !outgoingState.positionValid) why |= L4_STOP_LATEST_POSITION;
            if (currentLocationAge(nowMs).timestampStale) why |= L4_STOP_OWN_TIMESTAMP_STALE;
            if (preparedLocationAge.receiveAgeAvailable && currentLocationAge(nowMs).receiveAgeMs >= 1000) why |= L4_STOP_OWN_RX_EXPIRED;
        }
        l4Record(RidLocationL4BleEvent::STOP_REQUEST, nowMs, false, 0, why);
#endif
        const int32_t status = transport.stop();
        if (status != 0) fail(RidBleOperation::STOP, status, nowMs);
    }
    }
}

RidBleMessageType RidBleBroadcaster::nextStaticMessage() const
{
    const size_t first=staticIndex(nextStaticType);
    for(size_t i=0;i<STATIC_SLOT_COUNT;++i)
    {
        const auto type=STATIC_SLOTS[(first+i)%STATIC_SLOT_COUNT].type;
        if(staticAvailable(type))return type;
    }
    return RidBleMessageType::LOCATION;
}

bool RidBleBroadcaster::staticAvailable(RidBleMessageType type) const
{
    if(type==RidBleMessageType::BASIC_ID)return basicIdValid;
    if(type==RidBleMessageType::OPERATOR_ID)return operatorIdValid;
    if(type==RidBleMessageType::SYSTEM)return systemSchedulingEnabled();
    if(type==RidBleMessageType::SELF_ID)return selfIdValid;
    if(type==RidBleMessageType::AUTH)return authAvailable();
    return false;
}
void RidBleBroadcaster::advanceStatic(RidBleMessageType type)
{nextStaticType=STATIC_SLOTS[(staticIndex(type)+1)%STATIC_SLOT_COUNT].type;}

RidBleMessageType RidBleBroadcaster::selectStatic(uint32_t now,const RidSystemBleContext* context)
{
    const size_t first=staticIndex(nextStaticType);
    for(size_t i=0;i<STATIC_SLOT_COUNT;++i)
    {
        const auto type=STATIC_SLOTS[(first+i)%STATIC_SLOT_COUNT].type;
        if(!staticAvailable(type))continue;
        if(type!=RidBleMessageType::SYSTEM)return type;
        if(!context)continue;
        systemEvaluationResult=systemSource->select(*context,now,systemToken);
        const auto* c=systemSource->candidate(systemToken);
        if(!authorized(systemEvaluationResult) || !c)continue;
        selectedSystem=*c;systemSelected=true;systemRevoked=false;
        if(revalidateSystem(context,now))return type;
        systemSelected=false; // Scan remaining statics in the SAME READY pass.
    }
    return RidBleMessageType::LOCATION;
}

const char* RidBleBroadcaster::operationName(RidBleOperation operation)
{
    switch (operation)
    {
        case RidBleOperation::INITIALIZE: return "INITIALIZE";
        case RidBleOperation::CONFIGURE: return "CONFIGURE_RAW";
        case RidBleOperation::START: return "START";
        case RidBleOperation::STOP: return "STOP";
        case RidBleOperation::EVENT_QUEUE: return "EVENT_QUEUE";
        case RidBleOperation::BASIC_VALIDATE: return "BASIC_VALIDATE";
        case RidBleOperation::FRAME: return "FRAME";
        case RidBleOperation::OPERATOR_VALIDATE: return "OPERATOR_VALIDATE";
        case RidBleOperation::SELF_ID_VALIDATE: return "SELF_ID_VALIDATE";
        default: return "UNKNOWN";
    }
}

const char* RidBleBroadcaster::messageName(RidBleMessageType type)
{
    switch (type)
    {
        case RidBleMessageType::BASIC_ID: return "BASIC_ID";
        case RidBleMessageType::LOCATION: return "LOCATION";
        case RidBleMessageType::OPERATOR_ID: return "OPERATOR_ID";
        case RidBleMessageType::SYSTEM: return "SYSTEM";
        case RidBleMessageType::SELF_ID: return "SELF_ID";
        case RidBleMessageType::AUTH: return "AUTH";
        default: return "UNKNOWN";
    }
}
