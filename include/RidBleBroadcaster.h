#pragma once

#include "DroneState.h"
#include "RidBasicIdEncoder.h"
#include "RidLocationEncoder.h"
#include "RidLocationMapper.h"
#include "RidLocationAgeMonitor.h"
#include "RidOperatorIdEncoder.h"
#include "RidSelfIdEncoder.h"
#include "RidAuthSource.h"
#include "RidBleLocationObserver.h"
#include "RidSystemBleSource.h"
#include "RidBlePublicationTiming.h"
#if RID_LOCATION_L4_DIAGNOSTIC
#include "RidLocationL4Diagnostics.h"
#endif

// Internal storage/scheduler indices. OPERATOR_ID index 2 has ASTM wire type 5.
enum class RidBleMessageType : uint8_t
{
    BASIC_ID = 0,
    LOCATION = 1,
    OPERATOR_ID = 2,
    SYSTEM = 3,
    SELF_ID = 4,
    AUTH = 5,
    COUNT = 6
};
enum class RidBleOperation : uint8_t { INITIALIZE, CONFIGURE, START, STOP, EVENT_QUEUE, BASIC_VALIDATE, FRAME, OPERATOR_VALIDATE, SELF_ID_VALIDATE };
enum class RidBleEventType : uint8_t { CONFIGURED, STARTED, STOPPED, QUEUE_OVERFLOW };

struct RidBleTransportEvent
{
    RidBleEventType type;
    int32_t status;
    uint32_t completedMs;
    bool timeAvailable;
    // Diagnostic dequeue metadata only; never replaces completion/evaluation time.
    uint32_t processingMs;
    bool processingTimeAvailable;
    RidBleTransportEvent(RidBleEventType type = RidBleEventType::CONFIGURED,
                         int32_t status = 0, uint32_t completedMs = 0, bool timeAvailable = false,
                         uint32_t processingMs = 0, bool processingTimeAvailable = false)
        : type(type), status(status), completedMs(completedMs), timeAvailable(timeAvailable),
          processingMs(processingMs), processingTimeAvailable(processingTimeAvailable) {}
};

// Accepted requests return zero; completion is delivered separately by poll().
// Transport callbacks must not access DroneState or perform encoding/printing.
class RidBleTransport : public RidBlePublicationClock
{
public:
    virtual ~RidBleTransport() = default;
    virtual int32_t begin() = 0;
    virtual int32_t configure(const uint8_t* data, size_t length) = 0;
    virtual int32_t start() = 0;
    virtual int32_t stop() = 0;
    virtual bool poll(RidBleTransportEvent& event) = 0;
};

class RidBleLegacyFrame
{
public:
    static constexpr size_t MESSAGE_SIZE = 25;
    static constexpr size_t ADVERTISING_SIZE = 31;
    static bool encode(const uint8_t* message, size_t messageLength, uint8_t counter,
                       uint8_t* out, size_t outSize);
private:
    friend class RidBleBroadcaster;
    // No raw System-payload API. Only the scheduler can request framing after
    // rechecking the provider token; generic encode() continues rejecting type 4.
    static bool encodeSystem(RidSystemBleSource& source, const RidSystemBleToken& token,
        const RidSystemBleContext& context, uint32_t nowMs, uint8_t counter,
        uint8_t* out, size_t outSize);
    static bool encodeSelfId(const uint8_t* message, size_t messageLength, uint8_t counter,
        uint8_t* out, size_t outSize);
    static bool encodeAuth(const uint8_t* message, size_t messageLength, uint8_t counter,
        uint8_t* out, size_t outSize);
};

enum class RidBleDiagnosticKind : uint8_t { INITIALIZATION, ADVERTISING, BASIC_ID_REJECTED, ERROR, DEADLINE_MISSED, LOCATION_AGE_CHANGED, OPERATOR_ID_REJECTED, SYSTEM_REVOKED };
enum class RidBleSystemRejection : uint8_t { NONE, AUTHORIZATION, BINDING, COMPLETION_TIME, REVOKED };

// One bounded historical START/dwell record. E is snapshot provenance, C is
// the original callback, P is the transport clock. Never a TX permission.
struct RidBleDwellTimingEvidence
{
    bool available=false, completionAvailable=false, callbackDelayAvailable=false;
    bool startAccepted=false, dwellAgeAvailable=false, processingClockUsed=false;
    RidBleMessageType messageType=RidBleMessageType::LOCATION;
    RidBlePublicationIdentity identity;
    uint32_t requestedMs=0, snapshotMs=0, completedMs=0, processedMs=0, callbackDelayMs=0;
    uint32_t dwellSnapshotMs=0, dwellProcessedMs=0, dwellAgeMs=0;
    RidBleTimingStop stopReason=RidBleTimingStop::NONE;
};

struct RidBleDiagnostic
{
    RidBleDiagnosticKind kind;
    RidBleOperation operation;
    RidBleMessageType messageType;
    uint8_t counter;
    size_t payloadLength;
    int32_t status;
    uint32_t nowMs;
    uint32_t gapMs;
    bool restartGapAvailable;
    uint32_t restartGapMs;
    uint32_t maxRestartGapMs;
    uint32_t switchLatencyMs;
    uint32_t callbackDelayMs;
    bool callbackDelayAvailable, advertisingAgeAvailable;
    uint32_t preparedAgeMs;
    uint32_t advertisingAgeMs;
    uint32_t successfulUpdates;
    uint32_t failedUpdates;
    bool advertisingActive;
    RidLocationAgeInfo locationAge;
    bool systemRevoked;
    uint64_t systemHandle, systemLocationSelection;
    RidBleSystemRejection systemRejection;
    RidSystemBleReason systemAuthorizationReason;
};

using RidBleReporter = void (*)(const RidBleDiagnostic& diagnostic);

// Main-loop evidence, independent of diagnostic flags and System authorization.
// ageMonitor is borrowed for this update only; selections keep value copies.
struct RidBleLocationContext
{
    bool available = false, utcQuarantined = false;
    RidLocationApplicabilityInput location;
    RidGpiApplicabilityContext continuity;
    const RidLocationAgeMonitor* ageMonitor = nullptr;
};

enum class RidBleLocationRejection : uint8_t
{
    NONE, EVIDENCE_UNAVAILABLE, UTC_QUARANTINE, UTC_GENERATION, SOURCE_SESSION,
    CLOCK_DOMAIN, EVENT_INVALID, ORIGINAL_TIMING, SELECTED_EXPIRED, SOURCE_HISTORY
};

// Platform-independent asynchronous broadcaster, driven from the Arduino loop.
class RidBleBroadcaster
{
public:
    static constexpr uint32_t DWELL_MS = 250;
    static constexpr uint32_t GAP_OPERATION_TIMEOUT_MS = 1000;
    static constexpr uint32_t LOCATION_MAX_GAP_MS = 1000;
    static constexpr uint32_t BASIC_ID_MAX_GAP_MS = 3000;
    static constexpr uint32_t OPERATOR_ID_MAX_GAP_MS = 3000;
    static constexpr uint32_t SYSTEM_MAX_GAP_MS = 3000;
    static constexpr uint32_t SELF_ID_MAX_GAP_MS = 3000;
    static constexpr uint32_t AUTH_MAX_GAP_MS = 3000;
    static constexpr int32_t OPERATION_TIMEOUT = -1;
    static constexpr int32_t UNEXPECTED_EVENT = -2;
    static constexpr int32_t INVALID_FRAME = -3;
    static constexpr int32_t INVALID_CALLBACK_TIME = -4;

    RidBleBroadcaster(RidBleTransport& transport, const RidBasicIdV1& identity,
                      RidBleReporter reporter = nullptr);
    RidBleBroadcaster(RidBleTransport& transport, const RidBasicIdV1& identity,
                      RidOperatorIdType operatorType, const char* operatorId,
                      RidBleReporter reporter = nullptr);
    bool begin(uint32_t nowMs);
    // Attach before begin(); observation never participates in BLE decisions.
    bool setLocationObserver(RidBleLocationObserver* observer);
    bool setSystemProvider(RidSystemBleProvider* provider);
    bool setSelfId(RidSelfIdDescType descType, const char* description);
    bool setAuthSource(RidAuthSource* source);
#if RID_SYSTEM_BLE_HOST_TEST
    bool setSystemTestSource(RidSystemBleSource* source) { return attachSystemSource(source); }
#endif
#if RID_LOCATION_L4_DIAGNOSTIC
    bool setLocationDiagnostics(RidLocationL4Diagnostics* diagnostics);
#endif
    // Caller must apply freshness before every invocation. No delay or waits.
    void update(uint32_t nowMs, const DroneStateV1& freshnessCheckedState,
                const RidLocationAgeInfo& locationAge = RidLocationAgeInfo(),
                const RidBleLocationContext* locationContext = nullptr,
                const RidSystemBleContext* systemContext = nullptr);
    bool healthy() const;
    bool basicIdAvailable() const { return basicIdValid; }
    bool operatorIdAvailable() const { return operatorIdValid; }
    bool selfIdAvailable() const { return selfIdValid; }
    bool authAvailable() const { return authSource != nullptr && authSource->hasActiveSnapshot(); }
    RidBleDiagnostic diagnostics(uint32_t nowMs) const;
    const uint8_t* currentAdvertisingData() const { return advertisingData; }
    // Historical selected evidence/reason, not a transmission permission API.
    const RidLocationApplicabilityInput* selectedLocationEvidence() const
    { return currentType == RidBleMessageType::LOCATION && selectedEvidenceAvailable ? &selectedEvent : nullptr; }
    RidBleLocationRejection locationRejection() const { return selectedRejection; }
    const RidSystemBleEvaluation& systemEvaluation() const { return systemEvaluationResult; }
    // Current selection/history only; this accessor never grants permission.
    const RidSystemLocationCandidate* selectedSystemForDiagnostics() const
    { return systemSelected ? &selectedSystem : nullptr; }
    const char* systemStateForDiagnostics() const;
    RidBlePublicationStats publicationStats(RidBleMessageType type)const
    {return publicationTiming.snapshot(static_cast<size_t>(type),transport.publicationNowMs());}
    const RidBleShortPublicationGap& lastShortPublicationGap()const{return publicationTiming.lastShortGap();}
    const RidBleTimingExclusionEvidence& lastTimingExclusion()const{return publicationTiming.lastExclusionEvidence();}
    const RidBleDwellTimingEvidence& dwellTimingDiagnostics()const{return dwellTiming;}
    static const char* operationName(RidBleOperation operation);
    static const char* messageName(RidBleMessageType type);

private:
    enum class State : uint8_t { NOT_STARTED, READY, CONFIGURING, READY_TO_START, STARTING, ADVERTISING, STOPPING, FAULT };
    RidBleTransport& transport;
    RidBasicIdV1 identity;
    RidBleReporter reporter;
    RidBleLocationObserver* locationObserver = nullptr;
    RidSystemBleSource* systemSource = nullptr; // Firmware accepts only final production provider.
    RidSystemBleToken systemToken;
    RidSystemLocationCandidate selectedSystem; // Frozen selection, not the latest preparation.
    RidSystemBleEvaluation systemEvaluationResult;
    bool systemSelected = false, systemRevoked = false;
    RidBleSystemRejection systemRejection = RidBleSystemRejection::NONE;
    uint32_t systemStartRequestedMs = 0;
    uint64_t locationSelection = 0;
    State state = State::NOT_STARTED;
    bool basicIdValid = false;
    bool operatorIdConfigured = false;
    bool operatorIdValid = false;
    bool selfIdConfigured = false;
    bool selfIdValid = false;
    RidAuthSource* authSource = nullptr;
    uint8_t basicPacket[25] = {};
    uint8_t operatorPacket[25] = {};
    uint8_t selfIdPacket[25] = {};
    uint8_t advertisingData[31] = {};
    static constexpr size_t MESSAGE_TYPE_COUNT = static_cast<size_t>(RidBleMessageType::COUNT);
    RidBlePublicationTiming<MESSAGE_TYPE_COUNT> publicationTiming;
    RidBlePublicationIdentity timingRequest;
    uint64_t timingRequestSequence=0;
    uint32_t timingRequestMs=0;
    uint8_t nextCounter[MESSAGE_TYPE_COUNT] = {};
    bool published[MESSAGE_TYPE_COUNT] = {};
    uint32_t lastPublishedMs[MESSAGE_TYPE_COUNT] = {};
    uint32_t stageStartedMs = 0;
    uint32_t advertisingStartedMs = 0;
    bool advertisingUsesProcessingClock = false, stopUsesProcessingClock = false;
    uint32_t lastAdvertisingEvaluationMs = 0;
    RidBleDwellTimingEvidence dwellTiming;
    uint32_t preparedMs = 0;
    bool framePrepared = false;
    bool currentLocationSuppressed = false;
    bool preparedTimestampValid = false;
    bool locationRevoked = false;
    RidLocationAgeInfo latestLocationAge;
    RidLocationAgeInfo preparedLocationAge;
    bool selectedEvidenceAvailable = false;
    RidLocationApplicabilityInput selectedEvent;
    RidLocationEventIdentity selectedIdentity;
    RidLocationAgeMonitor selectedMonitor;
    RidLocationAgeInfo selectedAge;
    uint32_t selectedAgeAtMs = 0;
    RidBleLocationRejection selectedRejection = RidBleLocationRejection::NONE;
    bool stoppedObserved = false;
    uint32_t stoppedMs = 0;
    uint32_t stopRequestedMs = 0;
    bool restartGapAvailable = false;
    uint32_t restartGapMs = 0, maxRestartGapMs = 0, switchLatencyMs = 0;
    uint32_t callbackDelayMs = 0, lastPublicationGapMs = 0;
    bool callbackDelayAvailable = false, stoppedTimeAvailable = false;
    uint32_t successfulUpdates = 0, failedUpdates = 0;
    RidBleMessageType nextType = RidBleMessageType::LOCATION;
    RidBleMessageType nextStaticType = RidBleMessageType::BASIC_ID;
    RidBleMessageType currentType = RidBleMessageType::LOCATION;
#if RID_LOCATION_L4_DIAGNOSTIC
    RidLocationL4Diagnostics* locationDiagnostics = nullptr;
    uint64_t lastRetainedObservation = 0;
    const char* l4StateName() const;
    void l4Record(RidLocationL4BleEvent event, uint32_t nowMs, bool completionAvailable = false,
                  uint32_t completedMs = 0, uint32_t stopMask = 0);
#endif

    void report(RidBleDiagnosticKind kind, RidBleOperation operation, int32_t status,
                uint32_t nowMs, uint32_t gapMs = 0);
    void fail(RidBleOperation operation, int32_t status, uint32_t nowMs);
    RidBleOperation pendingOperation() const;
    RidLocationAgeInfo currentLocationAge(uint32_t nowMs) const;
    void captureLocationEvidence(const RidBleLocationContext* context, const DroneStateV1& outgoing,
                                 const RidLocationAgeInfo& age, uint32_t nowMs);
    RidBleLocationRejection revalidateLocation(const RidBleLocationContext& context,
        const DroneStateV1& source, const RidLocationAgeInfo& age, uint32_t nowMs);
    RidBleMessageType nextStaticMessage() const;
    bool attachSystemSource(RidSystemBleSource* source);
    bool systemSchedulingEnabled() const;
    bool staticAvailable(RidBleMessageType type) const;
    RidBleMessageType selectStatic(uint32_t nowMs, const RidSystemBleContext* context);
    void advanceStatic(RidBleMessageType type);
    bool revalidateSystem(const RidSystemBleContext* context, uint32_t nowMs);
    void revokeSystem(RidBleSystemRejection reason, uint32_t nowMs);
};
