#pragma once

// HISTORICAL REJECTED B4C POLICY: host characterization only.
// Never include this file from firmware. R1 restores the B4B scheduler; these
// definitions preserve the counterexample without enabling admission in production.

#include "RidBlePublicationTiming.h"

enum class RidBleAdmissionReason : uint8_t
{ ADMITTED, PROFILE_UNAVAILABLE, BASELINE_UNAVAILABLE, CLOCK_AMBIGUOUS, DEADLINE_EXPIRED, INSUFFICIENT_SLACK };

// Historical admission evidence only. This is not a freshness or TX permission.
struct RidBleAdmissionDecision
{
    bool available=false, ageAvailable=false, budgetAvailable=false, admitted=false, budgetSaturated=false;
    uint8_t plannedType=255, selectedType=255;
    uint32_t snapshotMs=0, processedMs=0, locationCompletedMs=0, locationAgeMs=0, slackMs=0;
    uint32_t configureMs=0, startMs=0, stopMs=0, loopMs=0, updateMs=0, locationConfigurations=0;
    uint64_t serviceBudgetMs=0;
    RidBleAdmissionReason reason=RidBleAdmissionReason::PROFILE_UNAVAILABLE;
};

// Observed service envelope, NOT a hardware latency guarantee. Keep current and
// previous deadline-sized windows so one exceptional stall cannot permanently
// starve static messages. No seed latencies: absent evidence defers to Location.
class RidBleDeadlineAdmission
{
public:
    enum Metric : uint8_t { CONFIGURE, START, STOP, LOOP, UPDATE, LOCATION_CONFIGURATIONS, METRICS };
    explicit RidBleDeadlineAdmission(uint32_t deadlineMs=1000):deadline(deadlineMs) {}
    static bool forward(uint32_t later,uint32_t earlier)
    {return static_cast<uint32_t>(later-earlier)<=INT32_MAX;}

    class UpdateScope
    {
    public:
        UpdateScope(RidBleDeadlineAdmission& owner,const RidBlePublicationClock& clock,uint32_t snapshot)
            :owner(owner),clock(clock),entered(clock.publicationNowMs())
        {owner.enter(entered,snapshot);}
        ~UpdateScope(){owner.observe(UPDATE,entered,clock.publicationNowMs());}
    private:
        RidBleDeadlineAdmission& owner;const RidBlePublicationClock& clock;uint32_t entered;
    };

    void observe(Metric metric,uint32_t requested,uint32_t processed)
    {
        if(!forward(processed,requested)){invalidate();return;}
        record(metric,static_cast<uint32_t>(processed-requested),processed);
    }
    void record(Metric metric,uint32_t value,uint32_t now)
    {
        if(!advance(now))return;
        if(!current.seen[metric] || value>current.maximum[metric])current.maximum[metric]=value;
        current.seen[metric]=true;
    }
    void invalidate(){current=Bucket();previous=Bucket();clockAvailable=false;entryAvailable=false;}

    RidBleAdmissionDecision evaluate(uint32_t snapshot,uint32_t now,bool baselineAvailable,
        uint32_t completed,uint32_t dwell)
    {
        RidBleAdmissionDecision d;d.available=true;d.snapshotMs=snapshot;d.processedMs=now;
        d.locationCompletedMs=completed;
        if(!advance(now) || !forward(now,snapshot) || (entryAvailable && !forward(now,entryMs)))
        {invalidate();d.reason=RidBleAdmissionReason::CLOCK_AMBIGUOUS;return d;}
        if(entryAvailable)record(UPDATE,static_cast<uint32_t>(now-entryMs),now);
        if(!baselineAvailable){d.reason=RidBleAdmissionReason::BASELINE_UNAVAILABLE;return d;}
        if(!forward(now,completed)){d.reason=RidBleAdmissionReason::CLOCK_AMBIGUOUS;return d;}
        d.ageAvailable=true;d.locationAgeMs=static_cast<uint32_t>(now-completed);
        d.slackMs=d.locationAgeMs<deadline?deadline-d.locationAgeMs:0;
        uint32_t values[METRICS]={};
        for(uint8_t i=0;i<METRICS;++i)
        {
            if(!current.seen[i] && !previous.seen[i])
            {d.reason=RidBleAdmissionReason::PROFILE_UNAVAILABLE;return d;}
            values[i]=current.maximum[i]>previous.maximum[i]?current.maximum[i]:previous.maximum[i];
        }
        d.configureMs=values[CONFIGURE];d.startMs=values[START];d.stopMs=values[STOP];
        d.loopMs=values[LOOP];d.updateMs=values[UPDATE];d.locationConfigurations=values[LOCATION_CONFIGURATIONS];
        const uint64_t k=d.locationConfigurations;
        // static CFG/START + dwell + STOP + K Location CFGs/START. Service
        // observations include callback queue/loop delay. One polling interval
        // covers dwell expiry. K+4 in-update transitions cover CPU service.
        // +1 per measured duration accounts for millisecond quantization (<1ms).
        // Saturate pathological observations rather than wrap a budget smaller.
        d.serviceBudgetMs=0;
        addBudget(d,k+1,uint64_t(d.configureMs)+1);
        addBudget(d,2,uint64_t(d.startMs)+1);addBudget(d,1,uint64_t(d.stopMs)+1);
        addBudget(d,1,dwell);addBudget(d,1,uint64_t(d.loopMs)+1);
        addBudget(d,k+4,uint64_t(d.updateMs)+1);
        d.budgetAvailable=true;
        if(d.locationAgeMs>=deadline)d.reason=RidBleAdmissionReason::DEADLINE_EXPIRED;
        else if(d.serviceBudgetMs>d.slackMs)d.reason=RidBleAdmissionReason::INSUFFICIENT_SLACK;
        else {d.admitted=true;d.reason=RidBleAdmissionReason::ADMITTED;}
        return d;
    }
    static const char* reasonName(RidBleAdmissionReason r)
    {
        switch(r){case RidBleAdmissionReason::ADMITTED:return "ADMITTED";
        case RidBleAdmissionReason::BASELINE_UNAVAILABLE:return "BASELINE_UNAVAILABLE";
        case RidBleAdmissionReason::CLOCK_AMBIGUOUS:return "CLOCK_AMBIGUOUS";
        case RidBleAdmissionReason::DEADLINE_EXPIRED:return "DEADLINE_EXPIRED";
        case RidBleAdmissionReason::INSUFFICIENT_SLACK:return "INSUFFICIENT_SLACK";
        default:return "PROFILE_UNAVAILABLE";}
    }
private:
    static void addBudget(RidBleAdmissionDecision& d,uint64_t count,uint64_t cost)
    {
        if(cost && count>(UINT64_MAX-d.serviceBudgetMs)/cost)
        {d.serviceBudgetMs=UINT64_MAX;d.budgetSaturated=true;}
        else d.serviceBudgetMs+=count*cost;
    }
    struct Bucket{bool seen[METRICS]={};uint32_t maximum[METRICS]={};};
    Bucket current,previous;uint32_t deadline,windowMs=0,clockMs=0,entryMs=0;
    bool clockAvailable=false,entryAvailable=false;
    bool advance(uint32_t now)
    {
        if(!clockAvailable){clockAvailable=true;clockMs=windowMs=now;return true;}
        if(!forward(now,clockMs)){invalidate();return false;}
        clockMs=now;const uint32_t elapsed=static_cast<uint32_t>(now-windowMs);
        if(elapsed>=deadline)
        {
            previous=elapsed/deadline==1?current:Bucket();current=Bucket();
            windowMs+=elapsed/deadline*deadline;
        }
        return true;
    }
    void enter(uint32_t now,uint32_t snapshot)
    {
        if(!advance(now) || !forward(now,snapshot)){invalidate();return;}
        if(entryAvailable)record(LOOP,static_cast<uint32_t>(now-entryMs),now);
        entryMs=now;entryAvailable=true;
    }
};
