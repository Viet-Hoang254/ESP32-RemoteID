#pragma once

#include "RidLocationAgeMonitor.h"
#include <stddef.h>

// Observation only. No method returns permission to the adapter or advertiser.
enum class RidLocationL4Reason : uint8_t
{
    NONE, TEMPORARY_NEGATIVE_ESTIMATE, STALE_GPI, INVALID_OR_MISSING_TIMESTAMP,
    CLOCK_DOMAIN_AMBIGUITY, UTC_QUARANTINE, SOURCE_OR_GENERATION_MISMATCH, UNKNOWN
};
enum class RidLocationL4BleEvent : uint8_t
{
    PREPARE, CONFIGURE_REQUEST, CONFIGURED, START_REQUEST, STARTED,
    REVOKED, STOP_REQUEST, STOPPED, ERROR, REVALIDATED
};
enum RidLocationL4Stop : uint32_t
{
    L4_STOP_NONE = 0, L4_STOP_DWELL = 1, L4_STOP_LATEST_GUARD = 2,
    L4_STOP_LATEST_POSITION = 4, L4_STOP_OWN_TIMESTAMP_STALE = 8,
    L4_STOP_OWN_RX_EXPIRED = 16, L4_STOP_LOCATION_REVOKED = 32,
    L4_STOP_LATEST_TIMESTAMP = 64, L4_STOP_UTC_GENERATION = 128, L4_STOP_FAULT = 256,
    L4_STOP_UTC_QUARANTINE = 512, L4_STOP_SOURCE_SESSION = 1024,
    L4_STOP_OWN_TIMING = 2048, L4_STOP_EVIDENCE_MISSING = 4096,
    L4_STOP_CLOCK_DOMAIN = 8192, L4_STOP_EVENT_INVALID = 16384,
    L4_STOP_HARD_INPUT_EPOCH = 32768
};
enum class RidLocationL4Check : uint8_t { UNKNOWN, NO, YES };
// Frozen diagnostic classification of the encoded payload, never a permission.
enum class RidLocationL4UnknownCause : uint8_t { NONE, STARTUP, NEGATIVE_AGE, STALE, OTHER };

struct RidLocationL4EventRef
{
    bool available = false, clockAvailable = false, anchorAvailable = false, utcGenerationAvailable = false;
    uint8_t systemId = 0, componentId = 0;
    uint64_t observation = 0, sourceGeneration = 0, clockGeneration = 0, lifecycleGeneration = 0, utcGeneration = 0;
    uint32_t bootMs = 0, firstReceivedMs = 0, anchorBootMs = 0, anchorReceivedMs = 0;
};
struct RidLocationL4Guard
{
    uint32_t nowMs = 0;
    RidLocationL4EventRef event;
    RidLocationAgeInfo decision;
    RidLocationAgeOperands operands;
    RidLocationL4Reason reason = RidLocationL4Reason::UNKNOWN;
    bool timestampValid = false, utcQuarantine = false;
    uint64_t currentClockGeneration = 0, currentUtcGeneration = 0;
    RidUtcEvidenceState utcState = RidUtcEvidenceState::UNAVAILABLE;
    RidUtcEvidenceIssue utcIssue = RidUtcEvidenceIssue::NONE;
};
struct RidLocationL4Selection
{
    bool available = false, positionKnown = false, timestampKnown = false;
    uint64_t selection = 0, preparedUtcGeneration = 0;
    bool preparedUtcGenerationAvailable = false;
    RidLocationL4EventRef event;
    RidLocationL4UnknownCause unknownCause=RidLocationL4UnknownCause::NONE;
};
struct RidLocationL4BleRecord
{
    RidLocationL4BleEvent event = RidLocationL4BleEvent::ERROR;
    uint32_t nowMs = 0, completedMs = 0, startRequestedMs = 0;
    bool completionAvailable = false, startRequestAvailable = false;
    const char* state = "UNKNOWN";
    uint8_t messageType = 0, counter = 0;
    RidLocationL4Selection selected;
    RidLocationL4EventRef latest;
    RidLocationL4Reason latestReason = RidLocationL4Reason::UNKNOWN;
    RidLocationL4Check ownFresh = RidLocationL4Check::UNKNOWN, ownTiming = RidLocationL4Check::UNKNOWN;
    RidLocationL4Check utcEpochMatch = RidLocationL4Check::UNKNOWN, sourceSessionMatch = RidLocationL4Check::UNKNOWN;
    RidLocationL4Check sourceInvalidated = RidLocationL4Check::UNKNOWN;
    bool ownOriginalEstimateAvailable = false, ownLiveEstimateAvailable = false;
    int64_t ownOriginalEstimateMs = 0, ownLiveEstimateMs = 0;
    uint32_t ownAgeMs = 0, ownTimestampAgeMs = 0, stopMask = 0, revocationMask = 0;
    bool utcQuarantine = false;
};
struct RidLocationL4Publication
{
    uint64_t requested = 0, started = 0, bothKnown = 0, anyUnknown = 0;
    uint64_t unknownStartup=0, unknownNegativeAge=0, unknownStale=0, unknownOther=0;
    bool lastStartedAvailable = false, gapAvailable = false;
    uint32_t lastStartedMs = 0, gapMs = 0;
};

class RidLocationL4Diagnostics
{
public:
    static constexpr size_t TRACE_CAPACITY = 32;
    static constexpr size_t LINE_SIZE = 768;
    // Call on actual GPI reception, after the existing pairing observation.
    // Only NEW_EVENT admission can replace this historical capture.
    void observeGpi(const RidLocationApplicabilityInput& input, const RidLocationEventIdentity& identity,
                    uint64_t utcGeneration);
    void context(uint64_t clockGeneration, uint64_t utcGeneration, bool utcQuarantine,
                 bool timestampValid, const RidUtcEvidenceInfo& utc);
    void guard(uint32_t nowMs, const RidLocationAgeInfo& decision, const RidLocationAgeOperands& operands);
    void prepared(uint32_t nowMs, uint64_t selection, const uint8_t* packet, size_t length,
                  const char* state, uint8_t counter);
    // scheduler index: 0 Basic, 1 Location, 2 Operator (wire type remains 5).
    void ble(RidLocationL4BleEvent event, const char* state, uint8_t type, uint64_t selection,
             uint8_t counter, uint32_t nowMs, const RidLocationAgeInfo& ownAge,
             bool completionAvailable = false, uint32_t completedMs = 0, uint32_t stopMask = 0);
    const RidLocationL4Guard& latestGuard() const { return latest; }
    const RidLocationL4BleRecord& lastBle() const { return last; }
    const RidLocationL4Selection& pendingSelection() const { return pending; }
    const RidLocationL4Selection& configuredSelection() const { return configured; }
    const RidLocationL4Selection& activeSelection() const { return active; }
    const RidLocationL4Publication& publication(size_t type) const { return publications[type < 3 ? type : 0]; }
    uint64_t dropped() const { return dropCount; }
    uint64_t truncated() const { return truncatedCount; }
    size_t buffered() const { return count; }
    // Starts one bounded batch. New records remain queued for the next batch.
    bool beginReport(uint32_t nowMs);
    bool nextReportLine(char* out, size_t capacity);
    // Atomic newline-terminated fragments for a small UART FIFO. Requires >=96
    // output bytes; every fragment carries record ID/offset/total for decoding.
    bool nextReportChunk(char* out, size_t capacity);
    bool reporting() const { return reportStage != 0 || serialOffset < serialLength; }
    static const char* reasonName(RidLocationL4Reason reason);
    static const char* eventName(RidLocationL4BleEvent event);

private:
    struct Line { uint64_t sequence = 0; char text[LINE_SIZE] = {}; };
    Line lines[TRACE_CAPACITY];
    Line exhaustedSequence;
    size_t head = 0, count = 0;
    uint64_t sequence = 0, dropCount = 0, truncatedCount = 0, skippedReports = 0;
    RidLocationL4EventRef observed;
    RidLocationL4Guard latest;
    bool guardSeen = false;
    RidLocationL4Selection pending, configuring, configured, starting, active;
    uint32_t startRequestMs = 0, revocationMask = 0;
    bool startRequestAvailable = false;
    RidLocationL4BleRecord last;
    RidLocationL4Publication publications[3], reportPublications[3];
    bool knownLocationStarted=false;
    uint8_t reportStage = 0;
    uint32_t reportAtMs = 0;
    uint64_t reportThrough = 0, reportDrops = 0;
    char serialLine[LINE_SIZE] = {};
    size_t serialLength = 0, serialOffset = 0;
    uint64_t serialRecord = 0;
    bool currentQuarantine = false, currentTimestampValid = false;
    uint64_t currentClockGeneration = 0, currentUtcGeneration = 0;
    RidUtcEvidenceState currentUtcState = RidUtcEvidenceState::UNAVAILABLE;
    RidUtcEvidenceIssue currentUtcIssue = RidUtcEvidenceIssue::NONE;
    Line& append();
    void checkFormat(Line& line, int result);
    static void increment(uint64_t& value);
};
