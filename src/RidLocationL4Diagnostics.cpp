#include "RidLocationL4Diagnostics.h"
#include <stdio.h>
#include <string.h>

namespace
{
const char* checkName(RidLocationL4Check c)
{ return c == RidLocationL4Check::YES ? "YES" : c == RidLocationL4Check::NO ? "NO" : "UNKNOWN"; }
const char* typeName(unsigned type) { return type == 0 ? "BASIC_ID" : type == 1 ? "LOCATION" : type == 2 ? "OPERATOR_ID" : "UNKNOWN"; }
void optional(char* out, bool available, uint64_t value)
{ if (available) snprintf(out, 24, "%llu", static_cast<unsigned long long>(value)); else strcpy(out, "NA"); }
void eventText(char* out, size_t size, const RidLocationL4EventRef& e)
{
    if (!e.available) { snprintf(out, size, "UNKNOWN"); return; }
    char clock[24], life[24], sb[24], sr[24], utc[24];
    optional(clock, e.clockAvailable, e.clockGeneration); optional(life, e.clockAvailable, e.lifecycleGeneration);
    optional(sb, e.anchorAvailable, e.anchorBootMs); optional(sr, e.anchorAvailable, e.anchorReceivedMs);
    optional(utc, e.utcGenerationAvailable, e.utcGeneration);
    snprintf(out, size, "%u/%u:%llu bootGen=%llu clock=%s life=%s utcGen=%s boot=%lu rx0=%lu sys=%s/%s",
        e.systemId, e.componentId, static_cast<unsigned long long>(e.observation),
        static_cast<unsigned long long>(e.sourceGeneration), clock, life, utc,
        static_cast<unsigned long>(e.bootMs), static_cast<unsigned long>(e.firstReceivedMs), sb, sr);
}
bool sameEvent(const RidLocationL4EventRef& a, const RidLocationL4EventRef& b)
{
    return a.available == b.available && (!a.available || (a.systemId == b.systemId && a.componentId == b.componentId &&
        a.observation == b.observation && a.sourceGeneration == b.sourceGeneration && a.bootMs == b.bootMs && a.firstReceivedMs == b.firstReceivedMs));
}
void calculationText(char* out, size_t size, const RidLocationAgeCalculation& c)
{
    if (!c.available) { snprintf(out, size, "NA"); return; }
    char reception[24], lag[24];
    if (c.receptionDifferenceAvailable)
    { snprintf(reception, sizeof(reception), "%lld", static_cast<long long>(c.receptionDifferenceMs)); snprintf(lag, sizeof(lag), "%lld", static_cast<long long>(c.inferredLagMs)); }
    else { strcpy(reception, "NA"); strcpy(lag, "NA"); }
    snprintf(out, size, "sys=%lu/%lu db=%lld dr=%s lag=%s est=%lld",
        static_cast<unsigned long>(c.anchorBootMs), static_cast<unsigned long>(c.anchorReceivedMs),
        static_cast<long long>(-c.bootDifferenceMs), reception, lag, static_cast<long long>(c.rawEstimateMs));
}
RidLocationL4Reason reason(const RidLocationAgeInfo& age, const RidLocationAgeOperands& op, bool quarantine, bool timestamp)
{
    if (quarantine) return RidLocationL4Reason::UTC_QUARANTINE;
    if (op.positionClockInvalid)
        return op.fault == RidLocationAgeFault::SOURCE_OR_GENERATION ? RidLocationL4Reason::SOURCE_OR_GENERATION_MISMATCH
            : op.fault == RidLocationAgeFault::CLOCK_DOMAIN ? RidLocationL4Reason::CLOCK_DOMAIN_AMBIGUITY : RidLocationL4Reason::UNKNOWN;
    const bool half = (op.live.available && static_cast<uint32_t>(op.live.anchorBootMs - op.bootMs) == UINT32_C(0x80000000)) ||
        (op.original.available && static_cast<uint32_t>(op.original.anchorBootMs - op.bootMs) == UINT32_C(0x80000000));
    if (half || op.historyElapsedAmbiguous || (op.live.available && op.live.rawEstimateMs > UINT32_MAX) ||
        (op.original.available && op.original.rawEstimateMs > UINT32_MAX)) return RidLocationL4Reason::CLOCK_DOMAIN_AMBIGUITY;
    if (age.timestampStale)
        return op.staleObserved || (age.receiveAgeAvailable && age.receiveAgeMs >= RidLocationAgeMonitor::MAX_DYNAMIC_AGE_MS)
            ? RidLocationL4Reason::STALE_GPI : RidLocationL4Reason::UNKNOWN;
    if (age.clockAmbiguous && ((op.live.available && op.live.rawEstimateMs < 0) ||
                              (op.original.available && op.original.rawEstimateMs < 0))) return RidLocationL4Reason::TEMPORARY_NEGATIVE_ESTIMATE;
    if (age.gpiSuppressed) return RidLocationL4Reason::UNKNOWN;
    if (!timestamp) return RidLocationL4Reason::INVALID_OR_MISSING_TIMESTAMP;
    return RidLocationL4Reason::NONE;
}
bool readOnlyEstimate(uint32_t boot, uint32_t anchorBoot, uint32_t anchorRx, uint32_t now, int64_t& estimate)
{
    const uint32_t elapsed = static_cast<uint32_t>(now - anchorRx);
    const uint32_t d = static_cast<uint32_t>(anchorBoot - boot);
    if (elapsed >= RidLocationAgeMonitor::BOOT_ESTIMATE_HORIZON_MS || d == UINT32_C(0x80000000)) return false;
    const int64_t delta = d <= INT32_MAX ? static_cast<int64_t>(d) : static_cast<int64_t>(d) - (INT64_C(1) << 32);
    estimate = delta + elapsed; return true;
}
}

void RidLocationL4Diagnostics::increment(uint64_t& value) { if (value != UINT64_MAX) ++value; }
RidLocationL4Diagnostics::Line& RidLocationL4Diagnostics::append()
{
    if (sequence == UINT64_MAX) { increment(dropCount); exhaustedSequence.sequence = sequence; return exhaustedSequence; }
    if (count == TRACE_CAPACITY) { head = (head + 1) % TRACE_CAPACITY; --count; increment(dropCount); }
    Line& line = lines[(head + count++) % TRACE_CAPACITY];
    increment(sequence); line.sequence = sequence; line.text[0] = 0;
    return line;
}
void RidLocationL4Diagnostics::checkFormat(Line& line, int result)
{
    if (result < 0 || static_cast<size_t>(result) >= LINE_SIZE)
    {
        increment(truncatedCount);
        snprintf(line.text, LINE_SIZE, "[RID LOCATION L4 BLE] seq=%llu FORMAT_TRUNCATED original_record_unavailable=YES\n",
                 static_cast<unsigned long long>(line.sequence));
    }
}

void RidLocationL4Diagnostics::observeGpi(const RidLocationApplicabilityInput& in,
    const RidLocationEventIdentity& id, uint64_t utcGeneration)
{
    if (in.reception != RidGpiReception::NEW_EVENT || !in.observed || !in.eventUsable || !in.observation) return;
    if (observed.available && observed.observation == in.observation && observed.sourceGeneration == in.sourceGeneration) return;
    observed = RidLocationL4EventRef(); observed.available = true;
    observed.systemId = in.systemId; observed.componentId = in.componentId;
    observed.observation = in.observation; observed.sourceGeneration = in.sourceGeneration;
    observed.bootMs = in.bootMs; observed.firstReceivedMs = in.receivedMs; observed.utcGeneration = utcGeneration;
    observed.utcGenerationAvailable = true;
    observed.anchorAvailable = in.anchor.available;
    observed.anchorBootMs = in.anchor.bootMs; observed.anchorReceivedMs = in.anchor.receivedMs;
    observed.clockAvailable = id.valid && id.systemId == in.systemId && id.componentId == in.componentId &&
        id.observation == in.observation && id.bootMs == in.bootMs && id.firstReceivedMs == in.receivedMs;
    if (observed.clockAvailable) { observed.clockGeneration = id.clockGeneration; observed.lifecycleGeneration = id.lifecycleGeneration; }
}
void RidLocationL4Diagnostics::context(uint64_t clock, uint64_t utcGen, bool quarantine, bool timestamp, const RidUtcEvidenceInfo& utc)
{
    currentClockGeneration = clock; currentUtcGeneration = utcGen; currentQuarantine = quarantine;
    currentTimestampValid = timestamp; currentUtcState = utc.state; currentUtcIssue = utc.issue;
}
void RidLocationL4Diagnostics::guard(uint32_t now, const RidLocationAgeInfo& age, const RidLocationAgeOperands& op)
{
    RidLocationL4Guard next; next.nowMs = now; next.decision = age; next.operands = op;
    next.utcQuarantine = currentQuarantine; next.timestampValid = currentTimestampValid;
    next.currentClockGeneration = currentClockGeneration; next.currentUtcGeneration = currentUtcGeneration;
    next.utcState = currentUtcState; next.utcIssue = currentUtcIssue;
    if (op.eventAvailable && op.sourceAvailable && observed.available && observed.observation == op.observation &&
        observed.sourceGeneration == op.sourceGeneration && observed.systemId == op.systemId && observed.componentId == op.componentId &&
        observed.bootMs == op.bootMs && observed.firstReceivedMs == op.firstReceivedMs) next.event = observed;
    else if (op.eventAvailable && sameEvent(latest.event, observed) && latest.event.observation == op.observation &&
             latest.event.sourceGeneration == op.sourceGeneration) next.event = latest.event;
    else if (op.eventAvailable && op.sourceAvailable)
    {
        // Preserve known original operands even if a complete pairing identity
        // is unavailable. Never substitute the current clock/UTC generation.
        next.event.available = true; next.event.systemId = op.systemId; next.event.componentId = op.componentId;
        next.event.observation = op.observation; next.event.sourceGeneration = op.sourceGeneration;
        next.event.bootMs = op.bootMs; next.event.firstReceivedMs = op.firstReceivedMs;
        next.event.anchorAvailable = op.originalAnchor.available; next.event.anchorBootMs = op.originalAnchor.bootMs;
        next.event.anchorReceivedMs = op.originalAnchor.receivedMs;
    }
    next.reason = reason(age, op, currentQuarantine, currentTimestampValid);
    const bool changed = !guardSeen || !sameEvent(next.event, latest.event) || next.reason != latest.reason ||
        age.gpiSuppressed != latest.decision.gpiSuppressed || age.clockAmbiguous != latest.decision.clockAmbiguous ||
        age.timestampStale != latest.decision.timestampStale || next.currentUtcGeneration != latest.currentUtcGeneration;
    latest = next; guardSeen = true;
    if (!changed) return;
    char event[220], original[160], live[160], history[24], rxAge[24];
    eventText(event, sizeof(event), latest.event); calculationText(original, sizeof(original), op.original);
    calculationText(live, sizeof(live), op.live); optional(history, op.historyAvailable, op.historyBoundMs);
    optional(rxAge, age.receiveAgeAvailable, age.receiveAgeMs);
    Line& line = append();
    checkFormat(line, snprintf(line.text, LINE_SIZE,
        "[RID LOCATION L4 GUARD] seq=%llu t=%lu event={%s} liveClock=%llu liveUtcGen=%llu original={%s} live={%s} rxAge=%s hist=%s guard=%s stale=%s clock=%s reason=%s rawTS=%s utcQ=%s evidence=%u/%u\n",
        static_cast<unsigned long long>(line.sequence), static_cast<unsigned long>(now), event,
        static_cast<unsigned long long>(currentClockGeneration), static_cast<unsigned long long>(currentUtcGeneration), original, live,
        rxAge, history, age.gpiSuppressed ? "BLOCKED" : "PASS",
        age.timestampStale ? "YES" : "NO", age.clockAmbiguous ? "YES" : "NO", reasonName(next.reason), currentTimestampValid ? "YES" : "NO", currentQuarantine ? "YES" : "NO",
        static_cast<unsigned>(currentUtcState), static_cast<unsigned>(currentUtcIssue)));
}

void RidLocationL4Diagnostics::prepared(uint32_t now, uint64_t selection, const uint8_t* packet, size_t length,
    const char* state, uint8_t counter)
{
    RidLocationL4Selection next; next.available = true; next.selection = selection; next.event = latest.event;
    next.preparedUtcGenerationAvailable = latest.decision.utcGenerationAvailable;
    next.preparedUtcGeneration = latest.decision.utcGeneration;
    if (packet && length == 25 && packet[0] == 0x12)
    {
        for (unsigned i = 5; i < 13; ++i) next.positionKnown = next.positionKnown || packet[i] != 0;
        next.timestampKnown = packet[21] != 0xff || packet[22] != 0xff;
    }
    if(!next.positionKnown || !next.timestampKnown)
    {
        // Attach the preparation-time cause to THIS packet. A later unrelated
        // GPI/guard must not relabel its STARTED outcome.
        next.unknownCause=latest.reason==RidLocationL4Reason::TEMPORARY_NEGATIVE_ESTIMATE
            ? RidLocationL4UnknownCause::NEGATIVE_AGE
            : latest.reason==RidLocationL4Reason::STALE_GPI ? RidLocationL4UnknownCause::STALE
            : !knownLocationStarted && (!latest.event.available || !latest.event.anchorAvailable) &&
              (latest.reason==RidLocationL4Reason::INVALID_OR_MISSING_TIMESTAMP ||
               latest.reason==RidLocationL4Reason::UNKNOWN || latest.reason==RidLocationL4Reason::NONE)
                ? RidLocationL4UnknownCause::STARTUP : RidLocationL4UnknownCause::OTHER;
    }
    const bool changed = !pending.available || pending.selection != selection || !sameEvent(pending.event, next.event) ||
        pending.positionKnown != next.positionKnown || pending.timestampKnown != next.timestampKnown ||
        pending.unknownCause != next.unknownCause;
    pending = next;
    if (changed) ble(RidLocationL4BleEvent::PREPARE, state, 1, selection, counter, now, latest.decision);
}

void RidLocationL4Diagnostics::ble(RidLocationL4BleEvent kind, const char* state, uint8_t type, uint64_t selection,
    uint8_t counter, uint32_t now, const RidLocationAgeInfo& own, bool completionAvailable, uint32_t completed, uint32_t stopMask)
{
    if (kind == RidLocationL4BleEvent::CONFIGURE_REQUEST)
    { configuring = type == 1 ? pending : RidLocationL4Selection(); startRequestAvailable = false; }
    if (kind == RidLocationL4BleEvent::CONFIGURED) configured = configuring;
    if (kind == RidLocationL4BleEvent::START_REQUEST)
    {
        starting = type == 1 ? pending : RidLocationL4Selection(); startRequestMs = now; revocationMask = 0;
        startRequestAvailable = true;
        if (type < 3) increment(publications[type].requested);
    }
    if (kind == RidLocationL4BleEvent::REVOKED) revocationMask |= stopMask;
    if (kind == RidLocationL4BleEvent::STARTED)
    {
        active = starting;
        if (type < 3)
        {
            auto& p = publications[type]; increment(p.started);
            // No invented acknowledgement time when the transport omitted it.
            p.gapAvailable = completionAvailable && p.lastStartedAvailable;
            if (p.gapAvailable) p.gapMs = static_cast<uint32_t>(completed - p.lastStartedMs);
            p.lastStartedAvailable = completionAvailable; if (completionAvailable) p.lastStartedMs = completed;
            if (type == 1)
            {
                if (active.positionKnown && active.timestampKnown){increment(p.bothKnown);knownLocationStarted=true;}
                else
                {
                    increment(p.anyUnknown);
                    switch(active.unknownCause)
                    {
                        case RidLocationL4UnknownCause::STARTUP:increment(p.unknownStartup);break;
                        case RidLocationL4UnknownCause::NEGATIVE_AGE:increment(p.unknownNegativeAge);break;
                        case RidLocationL4UnknownCause::STALE:increment(p.unknownStale);break;
                        default:increment(p.unknownOther);break;
                    }
                }
            }
        }
    }
    RidLocationL4BleRecord r; r.event = kind; r.nowMs = now; r.state = state; r.messageType = type; r.counter = counter;
    r.completionAvailable = completionAvailable; r.completedMs = completed; r.startRequestedMs = startRequestMs;
    r.startRequestAvailable = startRequestAvailable;
    r.latest = latest.event; r.latestReason = latest.reason; r.utcQuarantine = currentQuarantine;
    r.stopMask = stopMask; r.revocationMask = revocationMask;
    r.sourceInvalidated = latest.operands.positionClockInvalid
        ? latest.operands.fault == RidLocationAgeFault::UNKNOWN ? RidLocationL4Check::UNKNOWN : RidLocationL4Check::YES
        : RidLocationL4Check::NO;
    r.selected = kind == RidLocationL4BleEvent::CONFIGURED ? configured :
        kind == RidLocationL4BleEvent::CONFIGURE_REQUEST || kind == RidLocationL4BleEvent::PREPARE ? pending :
        kind == RidLocationL4BleEvent::START_REQUEST ? starting : active.available ? active : starting;
    if (kind == RidLocationL4BleEvent::REVOKED || kind == RidLocationL4BleEvent::REVALIDATED)
    {
        if (strcmp(state, "CONFIGURING") == 0) r.selected = configuring;
        else if (strcmp(state, "READY_TO_START") == 0) r.selected = configured;
        else if (strcmp(state, "STARTING") == 0) r.selected = starting;
        else if (strcmp(state, "ADVERTISING") == 0 || strcmp(state, "STOPPING") == 0) r.selected = active;
        else r.selected = RidLocationL4Selection();
    }
    if (type != 1) r.selected = RidLocationL4Selection();
    if (r.selected.available && r.selected.selection != selection) r.selected = RidLocationL4Selection();
    if (r.selected.available && r.selected.event.available)
    {
        const uint32_t age = static_cast<uint32_t>(now - r.selected.event.firstReceivedMs);
        r.ownAgeMs = age;
        if (r.selected.event.anchorAvailable)
            r.ownOriginalEstimateAvailable = readOnlyEstimate(r.selected.event.bootMs, r.selected.event.anchorBootMs,
                r.selected.event.anchorReceivedMs, now, r.ownOriginalEstimateMs);
        if (latest.operands.live.available)
            r.ownLiveEstimateAvailable = readOnlyEstimate(r.selected.event.bootMs, latest.operands.live.anchorBootMs,
                latest.operands.live.anchorReceivedMs, now, r.ownLiveEstimateMs);
        r.ownFresh = age > INT32_MAX ? RidLocationL4Check::UNKNOWN : age < RidLocationAgeMonitor::MAX_DYNAMIC_AGE_MS ? RidLocationL4Check::YES : RidLocationL4Check::NO;
        if (own.timestampAgeAvailable)
        {
            r.ownTimestampAgeMs = own.timestampAgeEstimateMs;
            r.ownTiming = !own.clockAmbiguous && !own.timestampStale && own.timestampAgeEstimateMs <= RidLocationAgeMonitor::MAX_DYNAMIC_AGE_MS
                ? RidLocationL4Check::YES : RidLocationL4Check::NO;
        }
        if (r.selected.preparedUtcGenerationAvailable)
            r.utcEpochMatch = r.selected.preparedUtcGeneration == currentUtcGeneration && !currentQuarantine ? RidLocationL4Check::YES : RidLocationL4Check::NO;
        if (r.selected.event.clockAvailable && latest.event.clockAvailable)
            r.sourceSessionMatch = r.selected.event.systemId == latest.event.systemId && r.selected.event.componentId == latest.event.componentId &&
                r.selected.event.sourceGeneration == latest.event.sourceGeneration && r.selected.event.clockGeneration == currentClockGeneration &&
                r.selected.event.lifecycleGeneration == latest.event.lifecycleGeneration
                    ? RidLocationL4Check::YES : RidLocationL4Check::NO;
    }
    last = r;
    // Static messages need their per-type interval summary, not six trace lines
    // per slot. Location lifecycle and every fault remain explicitly recorded.
    if (type == 1 || kind == RidLocationL4BleEvent::ERROR)
    {
        char selected[220], live[220], done[24], request[24], ownRx[24], ownTs[24], originalEstimate[24], liveEstimate[24]; eventText(selected, sizeof(selected), r.selected.event);
        eventText(live, sizeof(live), r.latest); optional(done, completionAvailable, completed);
        optional(request, startRequestAvailable, startRequestMs);
        optional(ownRx, r.ownFresh != RidLocationL4Check::UNKNOWN, r.ownAgeMs);
        optional(ownTs, r.ownTiming != RidLocationL4Check::UNKNOWN, r.ownTimestampAgeMs);
        if (r.ownOriginalEstimateAvailable) snprintf(originalEstimate,sizeof(originalEstimate),"%lld",static_cast<long long>(r.ownOriginalEstimateMs)); else strcpy(originalEstimate,"NA");
        if (r.ownLiveEstimateAvailable) snprintf(liveEstimate,sizeof(liveEstimate),"%lld",static_cast<long long>(r.ownLiveEstimateMs)); else strcpy(liveEstimate,"NA");
        Line& line = append();
        checkFormat(line, snprintf(line.text, LINE_SIZE,
            "[RID LOCATION L4 BLE] seq=%llu t=%lu kind=%s state=%s msg=%s sel=%llu counter=%u selected={%s} latest={%s} latestReason=%s request=%s done=%s pos=%s ts=%s ownRxAge=%s ownFresh=%s ownTsAge=%s ownTiming=%s ownEst=%s/%s utcEpoch=%s sourceSession=%s sourceFault=%s utcQ=%s liveClock=%llu liveUtcGen=%llu stop=0x%lX revoke=0x%lX\n",
            static_cast<unsigned long long>(line.sequence), static_cast<unsigned long>(now), eventName(kind), state, typeName(type),
            static_cast<unsigned long long>(selection), counter, selected, live, reasonName(latest.reason),
            request, done, r.selected.positionKnown ? "KNOWN" : "UNKNOWN", r.selected.timestampKnown ? "KNOWN" : "UNKNOWN",
            ownRx, checkName(r.ownFresh), ownTs, checkName(r.ownTiming),
            originalEstimate, liveEstimate, checkName(r.utcEpochMatch), checkName(r.sourceSessionMatch), checkName(r.sourceInvalidated), currentQuarantine ? "YES" : "NO",
            static_cast<unsigned long long>(currentClockGeneration), static_cast<unsigned long long>(currentUtcGeneration),
            static_cast<unsigned long>(stopMask), static_cast<unsigned long>(revocationMask)));
    }
    if (kind == RidLocationL4BleEvent::STOPPED) active = RidLocationL4Selection();
}

bool RidLocationL4Diagnostics::beginReport(uint32_t now)
{
    if (reporting()) { increment(skippedReports); return false; }
    reportStage = 1; reportAtMs = now; reportThrough = sequence; reportDrops = dropCount;
    for (unsigned i = 0; i < 3; ++i) reportPublications[i] = publications[i];
    return true;
}
bool RidLocationL4Diagnostics::nextReportLine(char* out, size_t capacity)
{
    if (!out || capacity < LINE_SIZE || !reportStage) return false;
    if (reportStage == 1)
    {
        snprintf(out, capacity, "[RID LOCATION L4 BLE] REPORT t=%lu through=%llu buffered=%u dropped=%llu truncated=%llu skippedReports=%llu complete=%s bytes=%u\n",
            static_cast<unsigned long>(reportAtMs), static_cast<unsigned long long>(reportThrough), static_cast<unsigned>(count),
            static_cast<unsigned long long>(dropCount), static_cast<unsigned long long>(truncatedCount), static_cast<unsigned long long>(skippedReports),
            dropCount || truncatedCount ? "NO" : "YES", static_cast<unsigned>(sizeof(*this)));
        reportStage = 2; return true;
    }
    if (reportStage == 2 && count && lines[head].sequence <= reportThrough)
    { strcpy(out, lines[head].text); head = (head + 1) % TRACE_CAPACITY; --count; return true; }
    if (reportStage == 2) reportStage = 3;
    if (reportStage >= 3 && reportStage <= 5)
    {
        const unsigned i = reportStage++ - 3; const auto& p = reportPublications[i]; char gap[24], started[24];
        optional(gap, p.gapAvailable, p.gapMs); optional(started, p.lastStartedAvailable, p.lastStartedMs);
        snprintf(out, capacity, "[RID LOCATION L4 GAP] t=%lu msg=%s requested=%llu STARTED=%llu lastAck=%s ackGap_ms=%s locBothKnown=%llu locAnyUnknown=%llu unkStartup=%llu unkNegative=%llu unkStale=%llu unkOther=%llu RF=UNVERIFIED\n",
            static_cast<unsigned long>(reportAtMs), typeName(i), static_cast<unsigned long long>(p.requested),
            static_cast<unsigned long long>(p.started), started, gap, static_cast<unsigned long long>(p.bothKnown), static_cast<unsigned long long>(p.anyUnknown),
            static_cast<unsigned long long>(p.unknownStartup),static_cast<unsigned long long>(p.unknownNegativeAge),
            static_cast<unsigned long long>(p.unknownStale),static_cast<unsigned long long>(p.unknownOther));
        return true;
    }
    snprintf(out, capacity, "[RID LOCATION L4 BLE] END through=%llu dropped_start=%llu dropped_now=%llu truncated=%llu\n",
        static_cast<unsigned long long>(reportThrough), static_cast<unsigned long long>(reportDrops),
        static_cast<unsigned long long>(dropCount), static_cast<unsigned long long>(truncatedCount));
    reportStage = 0; return true;
}
bool RidLocationL4Diagnostics::nextReportChunk(char* out, size_t capacity)
{
    if (!out || capacity < 96) return false;
    if (serialOffset == serialLength)
    {
        if (!nextReportLine(serialLine, sizeof(serialLine))) return false;
        serialLength = strlen(serialLine); serialOffset = 0;
        if (serialLength && serialLine[serialLength-1] == '\n') --serialLength;
        increment(serialRecord);
    }
    const char* prefix = strncmp(serialLine,"[RID LOCATION L4 GUARD]",23)==0 ? "[RID LOCATION L4 GUARD]" :
        strncmp(serialLine,"[RID LOCATION L4 GAP]",21)==0 ? "[RID LOCATION L4 GAP]" : "[RID LOCATION L4 BLE]";
    const size_t amount = serialLength-serialOffset < 32 ? serialLength-serialOffset : 32;
    const int n = snprintf(out,capacity,"%s @%llu:%u/%u %.*s\n",prefix,
        static_cast<unsigned long long>(serialRecord),static_cast<unsigned>(serialOffset),static_cast<unsigned>(serialLength),
        static_cast<int>(amount),serialLine+serialOffset);
    if (n < 0 || static_cast<size_t>(n) >= capacity) return false;
    serialOffset += amount; return true;
}
const char* RidLocationL4Diagnostics::reasonName(RidLocationL4Reason r)
{
    switch (r)
    {
#define L4_REASON(x) case RidLocationL4Reason::x: return #x
        L4_REASON(NONE); L4_REASON(TEMPORARY_NEGATIVE_ESTIMATE); L4_REASON(STALE_GPI);
        L4_REASON(INVALID_OR_MISSING_TIMESTAMP); L4_REASON(CLOCK_DOMAIN_AMBIGUITY);
        L4_REASON(UTC_QUARANTINE); L4_REASON(SOURCE_OR_GENERATION_MISMATCH); L4_REASON(UNKNOWN);
#undef L4_REASON
    }
    return "UNKNOWN";
}
const char* RidLocationL4Diagnostics::eventName(RidLocationL4BleEvent e)
{
    switch (e)
    {
#define L4_EVENT(x) case RidLocationL4BleEvent::x: return #x
        L4_EVENT(PREPARE); L4_EVENT(CONFIGURE_REQUEST); L4_EVENT(CONFIGURED); L4_EVENT(START_REQUEST);
        L4_EVENT(STARTED); L4_EVENT(REVOKED); L4_EVENT(STOP_REQUEST); L4_EVENT(STOPPED); L4_EVENT(ERROR); L4_EVENT(REVALIDATED);
#undef L4_EVENT
    }
    return "UNKNOWN";
}
