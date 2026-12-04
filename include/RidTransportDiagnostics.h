#pragma once

#ifndef RID_TRANSPORT_DIAGNOSTIC
#define RID_TRANSPORT_DIAGNOSTIC 0
#endif
static_assert(RID_TRANSPORT_DIAGNOSTIC == 0 || RID_TRANSPORT_DIAGNOSTIC == 1,
              "Transport diagnostic flag must be 0 or 1");

#if RID_TRANSPORT_DIAGNOSTIC
#include "RidLocationAgeMonitor.h"
#include <stdio.h>

struct RidTransportStats
{
    uint32_t uartServiceMaxMs=0, rxAvailableMax=0, parserDispatchMaxUs=0, negativeBlockMaxMs=0;
    uint64_t gpiNegativeCount=0, sameEventRecovered=0, supersededBeforeRecovery=0;
    uint64_t timingAmbiguous=0;
    bool lagAvailable=false, saturated=false;
    int64_t lagMinMs=0, lagMaxMs=0;
};

// Observation only: no method supplies timestamps, state or permission to RID.
// Fixed storage; counters are cumulative since construction/reset, saturating.
class RidTransportDiagnostics
{
public:
    static constexpr uint32_t REPORT_INTERVAL_MS=10000;
    const RidTransportStats& stats() const { return values; }
    void reset() { *this=RidTransportDiagnostics(); }

    // Call at loop entry (even when empty) and immediately before each parser
    // iteration. Sampling available() at loop entry is NOT physical queue HWM.
    void uartService(uint32_t nowMs)
    {
        uint32_t elapsed;
        if(serviceSeen && delta(nowMs,lastServiceMs,elapsed))maximum(values.uartServiceMaxMs,elapsed);
        serviceSeen=true;lastServiceMs=nowMs;
        if(!reportClockSeen){reportClockSeen=true;lastReportMs=nowMs;}
    }
    void availableBeforeDrain(uint32_t bytes) { maximum(values.rxAvailableMax,bytes); }
    // Per-byte parser plus complete-message dispatch wall interval. Excludes
    // UART read/wait and time spent assembling the frame across iterations.
    void parserDispatch(uint32_t startUs,uint32_t endUs)
    {uint32_t elapsed;if(delta(endUs,startUs,elapsed))maximum(values.parserDispatchMaxUs,elapsed);}

    void gpi(const RidLocationApplicabilityInput& e)
    {
        if(e.reception!=RidGpiReception::NEW_EVENT || !e.observed || !e.observation || !e.eventUsable)return;
        if(keyAvailable && same(e.systemId,e.componentId,e.sourceGeneration,e.observation,e.bootMs,e.receivedMs))return;
        if(blocked)finishBlock(e.receivedMs,false); // New accepted event, not a duplicate/rejected attempt.
        keyAvailable=true;system=e.systemId;component=e.componentId;generation=e.sourceGeneration;
        observation=e.observation;boot=e.bootMs;received=e.receivedMs;negativeCounted=recoveredOnce=false;
        if(!e.anchor.available)return;
        const uint32_t rawBoot=e.bootMs-e.anchor.bootMs,rawRx=e.receivedMs-e.anchor.receivedMs;
        if(rawBoot==UINT32_C(0x80000000) || rawRx>INT32_MAX){increment(values.timingAmbiguous);return;}
        const int64_t db=signedDelta(rawBoot);
        const int64_t lag=static_cast<int64_t>(rawRx)-db;
        observeLag(lag);
        if(lag<0)countNegative(); // Includes events that recover before the next live guard snapshot.
    }
    void guard(uint32_t now,const RidLocationAgeInfo& age,const RidLocationAgeOperands& op)
    {
        if(!keyAvailable || !op.eventAvailable || !op.sourceAvailable ||
           !same(op.systemId,op.componentId,op.sourceGeneration,op.observation,op.bootMs,op.firstReceivedMs))return;
        uint32_t elapsed;if(!delta(now,received,elapsed))return;
        const bool originalUsable=calculationUsable(op.original,op.bootMs);
        const bool liveUsable=calculationUsable(op.live,op.bootMs);
        const bool negative=(originalUsable && op.original.rawEstimateMs<0) ||
                            (liveUsable && op.live.rawEstimateMs<0);
        if(originalUsable && op.original.receptionDifferenceAvailable)observeLag(op.original.inferredLagMs);
        if(liveUsable && op.live.receptionDifferenceAvailable)observeLag(op.live.inferredLagMs);
        if(negative)countNegative();
        const bool temporary=negative && age.clockAmbiguous && age.gpiSuppressed && !age.timestampStale &&
            !op.positionClockInvalid && !op.historyElapsedAmbiguous;
        if(!blocked && !recoveredOnce && temporary){blocked=true;blockStartedMs=now;}
        if(blocked)
        {
            if(!age.gpiSuppressed){finishBlock(now,true);return;}
            if(delta(now,blockStartedMs,elapsed))maximum(values.negativeBlockMaxMs,elapsed);
        }
    }

    // Freeze one report every 10 seconds. Format at most one short line at a
    // time; caller writes ONLY when availableForWrite() can accept it in full.
    void queueReport(uint32_t now)
    {
        if(!reportClockSeen){reportClockSeen=true;lastReportMs=now;return;}
        uint32_t elapsed;
        if(!delta(now,lastReportMs,elapsed)){lastReportMs=now;return;}
        if(elapsed<REPORT_INTERVAL_MS || reportPart)return;
        lastReportMs=now;report=values;reportPart=1;lineLength=0;
    }
    const char* reportLine(size_t& length)
    {
        if(!reportPart){length=0;return nullptr;}
        if(lineLength){length=lineLength;return line;}
        int n=0;
        switch(reportPart)
        {
        case 1:n=snprintf(line,sizeof(line),"[RID TRANSPORT DIAG] uart_service_max_ms=%lu rx_available_max=%lu\n",
            (unsigned long)report.uartServiceMaxMs,(unsigned long)report.rxAvailableMax);break;
        case 2:n=snprintf(line,sizeof(line),"[RID TRANSPORT DIAG] parser_dispatch_max_us=%lu gpi_negative_count=%llu\n",
            (unsigned long)report.parserDispatchMaxUs,(unsigned long long)report.gpiNegativeCount);break;
        case 3:
            if(report.lagAvailable)n=snprintf(line,sizeof(line),"[RID TRANSPORT DIAG] lag_min_ms=%lld lag_max_ms=%lld\n",
                (long long)report.lagMinMs,(long long)report.lagMaxMs);
            else n=snprintf(line,sizeof(line),"[RID TRANSPORT DIAG] lag_min_ms=NA lag_max_ms=NA\n");
            break;
        case 4:n=snprintf(line,sizeof(line),"[RID TRANSPORT DIAG] negative_block_max_ms=%lu same_event_recovered=%llu\n",
            (unsigned long)report.negativeBlockMaxMs,(unsigned long long)report.sameEventRecovered);break;
        case 5:n=snprintf(line,sizeof(line),"[RID TRANSPORT DIAG] superseded_before_recovery=%llu ambiguous=%llu saturated=%u\n",
            (unsigned long long)report.supersededBeforeRecovery,(unsigned long long)report.timingAmbiguous,report.saturated?1:0);break;
        }
        length=lineLength=n>0 && static_cast<size_t>(n)<sizeof(line)?static_cast<size_t>(n):0;
        return length?line:nullptr;
    }
    void consumeReportLine(){if(reportPart && ++reportPart>5)reportPart=0;lineLength=0;}
private:
    RidTransportStats values,report;
    bool serviceSeen=false,keyAvailable=false,negativeCounted=false,blocked=false,recoveredOnce=false,reportClockSeen=false;
    uint8_t system=0,component=0,reportPart=0;
    uint64_t generation=0,observation=0;
    uint32_t boot=0,received=0,lastServiceMs=0,blockStartedMs=0,lastReportMs=0;
    char line[128]={};
    size_t lineLength=0;
    bool same(uint8_t s,uint8_t c,uint64_t gen,uint64_t id,uint32_t b,uint32_t rx)const
    {return system==s && component==c && generation==gen && observation==id && boot==b && received==rx;}
    static int64_t signedDelta(uint32_t d)
    {return d<=INT32_MAX?static_cast<int64_t>(d):static_cast<int64_t>(d)-(INT64_C(1)<<32);}
    bool delta(uint32_t now,uint32_t then,uint32_t& elapsed)
    {elapsed=now-then;if(elapsed<=INT32_MAX)return true;increment(values.timingAmbiguous);return false;}
    void increment(uint64_t& n){if(n!=UINT64_MAX)++n;else values.saturated=true;}
    static void maximum(uint32_t& old,uint32_t next){if(next>old)old=next;}
    void observeLag(int64_t lag)
    {
        if(!values.lagAvailable){values.lagMinMs=values.lagMaxMs=lag;values.lagAvailable=true;}
        if(lag<values.lagMinMs)values.lagMinMs=lag;
        if(lag>values.lagMaxMs)values.lagMaxMs=lag;
    }
    void countNegative(){if(!negativeCounted){increment(values.gpiNegativeCount);negativeCounted=true;}}
    bool calculationUsable(const RidLocationAgeCalculation& c,uint32_t eventBoot)
    {
        if(!c.available)return false;
        if(static_cast<uint32_t>(c.anchorBootMs-eventBoot)!=UINT32_C(0x80000000))return true;
        increment(values.timingAmbiguous);return false;
    }
    void finishBlock(uint32_t now,bool recovered)
    {
        uint32_t elapsed;
        if(!delta(now,blockStartedMs,elapsed)){blocked=false;return;}
        maximum(values.negativeBlockMaxMs,elapsed);
        if(recovered){increment(values.sameEventRecovered);recoveredOnce=true;}
        else increment(values.supersededBeforeRecovery);
        blocked=false;
    }
};
#endif
