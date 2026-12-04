#pragma once

#include <stdint.h>
#include <stddef.h>

// Observer-only clock, in the same UInt32 millisecond domain as GAP completions.
// Every transport must supply a live read; no application-loop time fallback.
class RidBlePublicationClock
{
public:
    virtual ~RidBlePublicationClock() = default;
    virtual uint32_t publicationNowMs() const = 0;
};

// Observer only. No permission, scheduler state, or L4 trace-buffer dependency.
enum class RidBleTimingExclusion : uint8_t
{
    NONE, MISSING_COMPLETION, MISSING_REQUEST, BEFORE_REQUEST, FUTURE_COMPLETION, DUPLICATE_OR_STALE_REQUEST
};
enum class RidBleTimingStop : uint8_t { NONE, DWELL, EARLY_LOCATION, LOCATION_REVOKED, SYSTEM_REVOKED, FAULT };
struct RidBlePublicationIdentity
{
    bool available=false, locationSelectionAvailable=false, systemHandleAvailable=false;
    uint8_t plannedType=255, staticAvailability=0; // Observation only: Basic bit 0, Operator bit 1.
    uint64_t request=0, locationSelection=0, systemHandle=0;
};
struct RidBleTimingStopInfo
{
    bool available=false;
    RidBleTimingStop reason=RidBleTimingStop::NONE;
    uint8_t detail=0;
    uint32_t requestedMs=0;
};
enum class RidBleFutureClass : uint8_t
{ NOT_APPLICABLE, PROCESSING_UNAVAILABLE, STALE_EVALUATION_CANDIDATE, AFTER_PROCESSING, AMBIGUOUS };
struct RidBleTimingDifference
{
    bool available=false, signedAvailable=false;
    uint32_t modularMs=0;
    int64_t signedMs=0; // Principal modular difference; not an absolute chronology proof.
};
struct RidBleTimingExclusionEvidence
{
    bool available=false, countSaturated=false, completionAvailable=false, processingAvailable=false, selectionRevoked=false;
    size_t messageIndex=0;
    uint64_t count=0;
    RidBlePublicationIdentity identity;
    // E retains the saved application tick; F is the authoritative observer read.
    uint32_t requestedMs=0, completedMs=0, evaluatedMs=0, processingMs=0, validatedMs=0;
    RidBleTimingExclusion reason=RidBleTimingExclusion::NONE;
    RidBleFutureClass futureClass=RidBleFutureClass::NOT_APPLICABLE;
    RidBleTimingDifference callbackMinusRequest, evaluationMinusCallback, processingMinusCallback, processingMinusEvaluation;
    RidBleTimingDifference validationMinusCallback;
};
struct RidBleTimingExclusionAnalysis
{
    static RidBleTimingDifference difference(uint32_t left,uint32_t right,bool available)
    {
        RidBleTimingDifference d;d.available=available;if(!available)return d;
        d.modularMs=static_cast<uint32_t>(left-right);
        if(d.modularMs==UINT32_C(0x80000000))return d; // Exactly half a cycle has no unique sign/order.
        d.signedAvailable=true;
        d.signedMs=d.modularMs<=INT32_MAX?static_cast<int64_t>(d.modularMs):static_cast<int64_t>(d.modularMs)-INT64_C(4294967296);
        return d;
    }
    static RidBleFutureClass classify(const RidBleTimingExclusionEvidence& e)
    {
        if(e.reason!=RidBleTimingExclusion::FUTURE_COMPLETION)return RidBleFutureClass::NOT_APPLICABLE;
        if(!e.processingAvailable)return RidBleFutureClass::PROCESSING_UNAVAILABLE;
        if(!e.identity.available || !e.completionAvailable)return RidBleFutureClass::AMBIGUOUS;
        // Establish one common forward half-cycle from the original request.
        // Pairwise signs alone cannot establish a consistent three-time order.
        const uint32_t er=static_cast<uint32_t>(e.evaluatedMs-e.requestedMs);
        const uint32_t cr=static_cast<uint32_t>(e.completedMs-e.requestedMs);
        const uint32_t pr=static_cast<uint32_t>(e.processingMs-e.requestedMs);
        if(er>INT32_MAX || cr>INT32_MAX || pr>INT32_MAX || pr<er || cr<=er)
            return RidBleFutureClass::AMBIGUOUS;
        return cr<=pr?RidBleFutureClass::STALE_EVALUATION_CANDIDATE:RidBleFutureClass::AFTER_PROCESSING;
    }
    static const char* reasonName(RidBleTimingExclusion r)
    {
        switch(r)
        {
            case RidBleTimingExclusion::NONE:return "NONE";
            case RidBleTimingExclusion::MISSING_REQUEST:return "MISSING_REQUEST";
            case RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST:return "DUPLICATE_OR_STALE_REQUEST";
            case RidBleTimingExclusion::MISSING_COMPLETION:return "MISSING_COMPLETION";
            case RidBleTimingExclusion::BEFORE_REQUEST:return "BEFORE_REQUEST";
            case RidBleTimingExclusion::FUTURE_COMPLETION:return "FUTURE_COMPLETION";
        }
        return "UNKNOWN";
    }
    static const char* className(RidBleFutureClass c)
    {
        switch(c)
        {
            case RidBleFutureClass::NOT_APPLICABLE:return "NOT_APPLICABLE";
            case RidBleFutureClass::PROCESSING_UNAVAILABLE:return "PROCESSING_UNAVAILABLE";
            case RidBleFutureClass::STALE_EVALUATION_CANDIDATE:return "STALE_EVALUATION_CANDIDATE";
            case RidBleFutureClass::AFTER_PROCESSING:return "AFTER_PROCESSING";
            case RidBleFutureClass::AMBIGUOUS:return "AMBIGUOUS";
        }
        return "UNKNOWN";
    }
};
struct RidBlePublicationStats
{
    uint64_t startedCount=0, intervalSampleCount=0, deadlineExceededCount=0, overdueEpisodeCount=0;
    uint64_t excludedCount=0, ambiguousIntervalCount=0;
    uint32_t lastStartedMs=0, lastGapMs=0, minGapMs=0, maxGapMs=0;
    uint32_t currentTimeSinceLastStartedMs=0, deadlineMs=0;
    bool lastStartedAvailable=false, lastGapAvailable=false, sinceLastAvailable=false;
    bool currentlyOverdue=false, overdueAvailable=true, timeDomainAmbiguous=false, countSaturated=false;
    RidBleTimingExclusion lastExclusion=RidBleTimingExclusion::NONE;
    uint64_t exclusionByReason[5]={}, futureByClass[4]={};
    uint64_t baselineEstablishmentCount=0, baselineResetCount=0;
    bool diagnosticCountSaturated=false;
    uint64_t reasonCount(RidBleTimingExclusion reason)const
    {const size_t i=static_cast<size_t>(reason);return i>=1&&i<=5?exclusionByReason[i-1]:0;}
    uint64_t futureCount(RidBleFutureClass c)const
    {const size_t i=static_cast<size_t>(c);return i>=1&&i<=4?futureByClass[i-1]:0;}
};
struct RidBleShortPublicationGap
{
    bool available=false, currentSelectionRevoked=false, countSaturated=false;
    size_t messageIndex=0;
    uint64_t count=0;
    uint32_t previousCompletedMs=0, currentCompletedMs=0, gapMs=0;
    RidBlePublicationIdentity previous, current;
    RidBleTimingStopInfo previousStop;
};

template<size_t Count> class RidBlePublicationTiming
{
public:
    // Poll after processing a completion, including all early-return/fault
    // paths. Read the clock on exit, after callback processing, never on entry.
    // This avoids a transient overdue episode based on a queued old ACK.
    class PollOnExit
    {
    public:
        PollOnExit(RidBlePublicationTiming& owner,const RidBlePublicationClock& clock):owner(owner),clock(clock){}
        ~PollOnExit(){owner.poll(clock.publicationNowMs());}
        PollOnExit(const PollOnExit&)=delete;
        PollOnExit& operator=(const PollOnExit&)=delete;
    private:
        RidBlePublicationTiming& owner;const RidBlePublicationClock& clock;
    };
    void setDeadline(size_t index,uint32_t limit){if(index<Count)rows[index].stats.deadlineMs=limit;}
    void setShortGapLimit(uint32_t limit){shortGapLimit=limit;}
    // evaluatedMs must come from the live observer clock. An optional saved
    // application evaluation tick is diagnostic metadata only (never a gate).
    void record(size_t index,const RidBlePublicationIdentity& id,uint32_t requestedMs,
                bool completionAvailable,uint32_t completedMs,uint32_t evaluatedMs,bool revoked=false,
                bool processingAvailable=false,uint32_t processingMs=0,
                bool savedEvaluationAvailable=false,uint32_t savedEvaluationMs=0)
    {
        if(index>=Count)return;
        auto& row=rows[index];auto& s=row.stats;
        const auto diagnose=[&](RidBleTimingExclusion reason){diagnoseExclusion(index,id,requestedMs,completionAvailable,
            completedMs,savedEvaluationAvailable?savedEvaluationMs:evaluatedMs,revoked,
            processingAvailable,processingMs,evaluatedMs,reason);};
        if(!id.available){diagnose(RidBleTimingExclusion::MISSING_REQUEST);exclude(row,RidBleTimingExclusion::MISSING_REQUEST);return;}
        if(row.requestSeen && id.request<=row.highestRequest)
        {
            // A known duplicate does not erase the original measured baseline.
            diagnose(RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST);
            increment(s.excludedCount,s.countSaturated);
            s.lastExclusion=RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST;return;
        }
        row.requestSeen=true;row.highestRequest=id.request; // Includes excluded/untimed operations.
        if(!completionAvailable){diagnose(RidBleTimingExclusion::MISSING_COMPLETION);exclude(row,RidBleTimingExclusion::MISSING_COMPLETION);return;}
        if(static_cast<uint32_t>(completedMs-requestedMs)>INT32_MAX)
        {diagnose(RidBleTimingExclusion::BEFORE_REQUEST);exclude(row,RidBleTimingExclusion::BEFORE_REQUEST);return;}
        if(static_cast<uint32_t>(evaluatedMs-completedMs)>INT32_MAX)
        {diagnose(RidBleTimingExclusion::FUTURE_COMPLETION);exclude(row,RidBleTimingExclusion::FUTURE_COMPLETION);return;}
        if(!s.lastStartedAvailable || !row.continuous)
        {
            increment(s.baselineEstablishmentCount,s.diagnosticCountSaturated);
            if(s.lastStartedAvailable)increment(s.baselineResetCount,s.diagnosticCountSaturated);
        }
        s.lastGapAvailable=false;
        if(s.lastStartedAvailable && row.continuous)
        {
            const uint32_t gap=static_cast<uint32_t>(completedMs-s.lastStartedMs);
            if(gap<=INT32_MAX)
            {
                s.lastGapMs=gap;s.lastGapAvailable=true;
                if(!s.intervalSampleCount)s.minGapMs=s.maxGapMs=gap;
                else {if(gap<s.minGapMs)s.minGapMs=gap;if(gap>s.maxGapMs)s.maxGapMs=gap;}
                increment(s.intervalSampleCount,s.countSaturated);
                if(s.deadlineMs && gap>s.deadlineMs)increment(s.deadlineExceededCount,s.countSaturated);
                if(shortGapLimit && gap<shortGapLimit)
                {
                    increment(shortGap.count,shortGap.countSaturated);
                    shortGap.available=true;shortGap.messageIndex=index;
                    shortGap.previousCompletedMs=s.lastStartedMs;shortGap.currentCompletedMs=completedMs;
                    shortGap.gapMs=gap;shortGap.previous=row.last;shortGap.current=id;
                    shortGap.previousStop=row.stop;shortGap.currentSelectionRevoked=revoked;
                }
            }
            else increment(s.ambiguousIntervalCount,s.countSaturated);
        }
        increment(s.startedCount,s.countSaturated);
        s.lastStartedMs=completedMs;s.lastStartedAvailable=true;s.timeDomainAmbiguous=false;
        row.last=id;row.stop=RidBleTimingStopInfo();row.continuous=true;row.overdueLatched=false;
    }
    void stop(size_t index,const RidBlePublicationIdentity& id,RidBleTimingStop reason,uint8_t detail,uint32_t now)
    {
        if(index>=Count || !id.available)return;
        auto& row=rows[index];
        if(row.last.available && row.last.request==id.request)
        {row.stop.available=true;row.stop.reason=reason;row.stop.detail=detail;row.stop.requestedMs=now;}
    }
    void poll(uint32_t now)
    {
        for(auto& row:rows)
        {
            auto& s=row.stats;
            if(!s.lastStartedAvailable || !row.continuous)continue;
            const uint32_t age=static_cast<uint32_t>(now-s.lastStartedMs);
            if(age>INT32_MAX)
            {row.continuous=false;s.timeDomainAmbiguous=true;row.overdueLatched=false;continue;}
            if(s.deadlineMs && age>s.deadlineMs && !row.overdueLatched)
            {increment(s.overdueEpisodeCount,s.countSaturated);row.overdueLatched=true;}
        }
    }
    RidBlePublicationStats snapshot(size_t index,uint32_t now)const
    {
        if(index>=Count)return RidBlePublicationStats();
        const auto& row=rows[index];auto s=row.stats;
        if(!s.lastStartedAvailable)return s; // No startup/System-OFF overdue.
        const uint32_t age=static_cast<uint32_t>(now-s.lastStartedMs);
        s.sinceLastAvailable=row.continuous && age<=INT32_MAX;
        s.overdueAvailable=s.sinceLastAvailable;
        s.currentlyOverdue=s.sinceLastAvailable && s.deadlineMs && age>s.deadlineMs;
        if(s.sinceLastAvailable)s.currentTimeSinceLastStartedMs=age;
        else if(age>INT32_MAX)s.timeDomainAmbiguous=true;
        return s;
    }
    const RidBleShortPublicationGap& lastShortGap()const{return shortGap;}
    const RidBleTimingExclusionEvidence& lastExclusionEvidence()const{return lastFailure;}
    static const char* stopName(RidBleTimingStop reason)
    {
        switch(reason)
        {
            case RidBleTimingStop::NONE:return "NONE";case RidBleTimingStop::DWELL:return "DWELL";
            case RidBleTimingStop::EARLY_LOCATION:return "EARLY_LOCATION";
            case RidBleTimingStop::LOCATION_REVOKED:return "LOCATION_REVOKED";
            case RidBleTimingStop::SYSTEM_REVOKED:return "SYSTEM_REVOKED";case RidBleTimingStop::FAULT:return "FAULT";
        }
        return "UNKNOWN";
    }
private:
    struct Row
    {
        RidBlePublicationStats stats;
        RidBlePublicationIdentity last;
        RidBleTimingStopInfo stop;
        uint64_t highestRequest=0;
        bool requestSeen=false,continuous=false,overdueLatched=false;
    } rows[Count];
    RidBleShortPublicationGap shortGap;
    RidBleTimingExclusionEvidence lastFailure;
    uint32_t shortGapLimit=0;
    static void increment(uint64_t& value,bool& saturated)
    {if(value==UINT64_MAX)saturated=true;else ++value;}
    void diagnoseExclusion(size_t index,const RidBlePublicationIdentity& id,uint32_t requestedMs,
        bool completionAvailable,uint32_t completedMs,uint32_t evaluatedMs,bool revoked,
        bool processingAvailable,uint32_t processingMs,uint32_t validatedMs,RidBleTimingExclusion reason)
    {
        auto& s=rows[index].stats;const size_t reasonIndex=static_cast<size_t>(reason)-1;
        increment(s.exclusionByReason[reasonIndex],s.diagnosticCountSaturated);
        RidBleTimingExclusionEvidence e;e.available=true;e.count=lastFailure.count;e.countSaturated=lastFailure.countSaturated;
        increment(e.count,e.countSaturated);e.messageIndex=index;e.identity=id;e.reason=reason;
        e.requestedMs=requestedMs;e.completedMs=completedMs;e.evaluatedMs=evaluatedMs;e.processingMs=processingMs;
        e.validatedMs=validatedMs;
        e.completionAvailable=completionAvailable;e.processingAvailable=processingAvailable;e.selectionRevoked=revoked;
        e.callbackMinusRequest=RidBleTimingExclusionAnalysis::difference(completedMs,requestedMs,completionAvailable&&id.available);
        e.evaluationMinusCallback=RidBleTimingExclusionAnalysis::difference(evaluatedMs,completedMs,completionAvailable);
        e.processingMinusCallback=RidBleTimingExclusionAnalysis::difference(processingMs,completedMs,processingAvailable&&completionAvailable);
        e.processingMinusEvaluation=RidBleTimingExclusionAnalysis::difference(processingMs,evaluatedMs,processingAvailable);
        e.validationMinusCallback=RidBleTimingExclusionAnalysis::difference(validatedMs,completedMs,completionAvailable);
        e.futureClass=RidBleTimingExclusionAnalysis::classify(e);
        if(e.futureClass!=RidBleFutureClass::NOT_APPLICABLE)
            increment(s.futureByClass[static_cast<size_t>(e.futureClass)-1],s.diagnosticCountSaturated);
        lastFailure=e;
    }
    static void exclude(Row& row,RidBleTimingExclusion reason)
    {
        increment(row.stats.excludedCount,row.stats.countSaturated);row.stats.lastExclusion=reason;
        // An accepted-but-unmeasured operation may have published. Never bridge
        // across it to invent an interval or assert a measured overdue condition.
        row.continuous=false;row.overdueLatched=false;row.stats.lastGapAvailable=false;
    }
};
