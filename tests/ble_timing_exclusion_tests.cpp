#define RID_SYSTEM_BLE_SCHEDULER_FIXTURES_ONLY
#include "system_ble_scheduler_tests.cpp"
#include "RidBleTimingExclusionReport.h"
#include <string>

namespace exclusion_tests
{
using Timing=RidBlePublicationTiming<4>;
RidBlePublicationIdentity id(uint64_t n)
{RidBlePublicationIdentity r;r.available=true;r.request=n;r.locationSelectionAvailable=true;r.locationSelection=n+10;return r;}
Timing observer(){Timing t;for(size_t i=0;i<4;++i)t.setDeadline(i,i==1?1000:3000);return t;}
void accounting(const RidBlePublicationStats& s)
{
    uint64_t total=0;for(auto n:s.exclusionByReason)total+=n;
    CHECK(total==s.excludedCount);
    total=0;for(auto n:s.futureByClass)total+=n;
    CHECK(total==s.reasonCount(RidBleTimingExclusion::FUTURE_COMPLETION));
    CHECK(s.startedCount==s.intervalSampleCount+s.baselineEstablishmentCount+s.ambiguousIntervalCount);
    CHECK(s.baselineEstablishmentCount==s.baselineResetCount+(s.startedCount?1U:0U));
}
void oldEqual(const RidBlePublicationStats& a,const RidBlePublicationStats& b)
{
#define SAME(field) CHECK(a.field==b.field)
    SAME(startedCount);SAME(intervalSampleCount);SAME(deadlineExceededCount);SAME(overdueEpisodeCount);
    SAME(excludedCount);SAME(ambiguousIntervalCount);SAME(lastStartedMs);SAME(lastGapMs);SAME(minGapMs);SAME(maxGapMs);
    SAME(currentTimeSinceLastStartedMs);SAME(deadlineMs);SAME(lastStartedAvailable);SAME(lastGapAvailable);SAME(sinceLastAvailable);
    SAME(currentlyOverdue);SAME(overdueAvailable);SAME(timeDomainAmbiguous);SAME(countSaturated);SAME(lastExclusion);
#undef SAME
}
void reasons()
{
    const RidBleTimingExclusion kinds[]={RidBleTimingExclusion::MISSING_REQUEST,RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST,
        RidBleTimingExclusion::MISSING_COMPLETION,RidBleTimingExclusion::BEFORE_REQUEST,RidBleTimingExclusion::FUTURE_COMPLETION};
    for(size_t type=0;type<4;++type)for(auto reason:kinds)
    {
        auto t=observer();auto identity=id(7);
        if(reason==RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST)t.record(type,identity,10,true,11,11);
        if(reason==RidBleTimingExclusion::MISSING_REQUEST)identity.available=false;
        t.record(type,identity,10,reason!=RidBleTimingExclusion::MISSING_COMPLETION,
            reason==RidBleTimingExclusion::BEFORE_REQUEST?9:reason==RidBleTimingExclusion::FUTURE_COMPLETION?21:11,20,false,true,22);
        const auto s=t.snapshot(type,20);CHECK(s.excludedCount==1);
        for(auto other:kinds)CHECK(s.reasonCount(other)==(other==reason?1U:0U));
        const auto& e=t.lastExclusionEvidence();CHECK(e.available&&e.count==1&&e.messageIndex==type&&e.reason==reason);
        CHECK(e.identity.request==7&&e.identity.locationSelection==17&&e.requestedMs==10&&e.evaluatedMs==20&&e.processingMs==22);
        CHECK(e.processingAvailable&&e.identity.available==identity.available);
        if(reason==RidBleTimingExclusion::MISSING_REQUEST)CHECK(!e.callbackMinusRequest.available);
        if(reason==RidBleTimingExclusion::MISSING_COMPLETION)CHECK(!e.evaluationMinusCallback.available&&!e.processingMinusCallback.available);
        accounting(s);
    }
    std::puts("PASS A/F-I: all five reasons independent for all four messages; bounded immutable evidence and explicit missing/tick-zero flags");
}
void futureCases()
{
    struct Sample{uint32_t r,c,e,p;bool available;RidBleFutureClass expected;};
    const Sample cases[]={
        {900,1001,1000,1002,true,RidBleFutureClass::STALE_EVALUATION_CANDIDATE},
        {900,1001,1000,1001,true,RidBleFutureClass::STALE_EVALUATION_CANDIDATE},
        {900,1003,1000,1002,true,RidBleFutureClass::AFTER_PROCESSING},
        {900,1001,1000,0,false,RidBleFutureClass::PROCESSING_UNAVAILABLE},
        {UINT32_MAX-10,0,UINT32_MAX,1,true,RidBleFutureClass::STALE_EVALUATION_CANDIDATE},
        {UINT32_MAX-10,1,UINT32_MAX,0,true,RidBleFutureClass::AFTER_PROCESSING},
        {0,2,1,UINT32_C(0x80000001),true,RidBleFutureClass::AMBIGUOUS},
        {0,2,UINT32_C(0x80000002),3,true,RidBleFutureClass::AMBIGUOUS},
        {0,20,10,9,true,RidBleFutureClass::AMBIGUOUS}
    };
    for(const auto& sample:cases)
    {
        auto t=observer();t.record(1,id(1),sample.r,true,sample.c,sample.e,false,sample.available,sample.p);
        const auto s=t.snapshot(1,sample.e);const auto& f=t.lastExclusionEvidence();
        CHECK(s.startedCount==0&&s.excludedCount==1&&s.lastExclusion==RidBleTimingExclusion::FUTURE_COMPLETION);
        CHECK(f.futureClass==sample.expected&&s.futureCount(sample.expected)==1);
        CHECK(f.requestedMs==sample.r&&f.completedMs==sample.c&&f.evaluatedMs==sample.e&&f.processingMs==sample.p);
        CHECK(f.evaluationMinusCallback.modularMs==uint32_t(sample.e-sample.c));
        if(sample.c==0&&sample.e==UINT32_MAX)
            CHECK(f.evaluationMinusCallback.signedAvailable&&f.evaluationMinusCallback.signedMs==-1&&f.processingMinusCallback.signedMs==1);
        if(uint32_t(sample.e-sample.c)==UINT32_C(0x80000000))CHECK(!f.evaluationMinusCallback.signedAvailable);
        accounting(s);
    }
    auto zero=observer();zero.record(0,id(0),0,true,0,0,false,true,0);
    CHECK(zero.snapshot(0,0).startedCount==1&&!zero.lastExclusionEvidence().available);
    const auto half=RidBleTimingExclusionAnalysis::difference(0,UINT32_C(0x80000000),true);
    CHECK(half.available&&!half.signedAvailable&&half.modularMs==UINT32_C(0x80000000));
    std::puts("PASS D/E/J/K: false-future candidates, genuinely later-than-processing input, wrap, equality, missing processing and common-half-range ambiguity; existing exclusions unchanged");
}
void sequencesAndOldSemantics()
{
    for(size_t type=0;type<4;++type)
    {
        auto a=observer(),b=observer();
        struct Op{uint64_t id;uint32_t r,c,e;bool completion,request;};
        const Op ops[]={
            {1,0,0,0,false,true}, // Leading exclusion.
            {2,10,10,10,true,true},
            {3,20,20,20,false,true},
            {4,29,30,29,true,true}, // Consecutive exclusions: one next rebaseline.
            {5,40,40,40,true,true},
            {6,50,50,50,true,true},
            {5,50,50,60,true,true}, // Stale diagnostic ID does not break continuity.
            {7,70,70,70,true,false} // Trailing exclusion, no reset yet.
        };
        for(const auto& op:ops)
        {
            auto identity=id(op.id);identity.available=op.request;
            a.record(type,identity,op.r,op.completion,op.c,op.e);
            b.record(type,identity,op.r,op.completion,op.c,op.e,false,true,op.e+2);
            a.poll(op.e);b.poll(op.e);oldEqual(a.snapshot(type,op.e),b.snapshot(type,op.e));accounting(b.snapshot(type,op.e));
        }
        auto s=b.snapshot(type,70);CHECK(s.startedCount==3&&s.intervalSampleCount==1&&s.excludedCount==5);
        CHECK(s.baselineEstablishmentCount==2&&s.baselineResetCount==1);
        b.record(type,id(8),80,true,80,80,false,true,80);s=b.snapshot(type,80);
        CHECK(s.startedCount==4&&s.intervalSampleCount==1&&s.baselineEstablishmentCount==3&&s.baselineResetCount==2);accounting(s);
    }
    auto ambiguous=observer();ambiguous.record(1,id(1),0,true,0,0);
    ambiguous.record(1,id(2),UINT32_C(0x80000000),true,UINT32_C(0x80000000),UINT32_C(0x80000000));
    auto s=ambiguous.snapshot(1,UINT32_C(0x80000000));
    CHECK(s.startedCount==2&&s.ambiguousIntervalCount==1&&s.baselineEstablishmentCount==1&&s.baselineResetCount==0);accounting(s);
    auto polled=observer();polled.record(1,id(1),0,true,0,0);polled.poll(UINT32_C(0x80000000));
    polled.record(1,id(2),UINT32_C(0x80000001),true,UINT32_C(0x80000001),UINT32_C(0x80000001));
    s=polled.snapshot(1,UINT32_C(0x80000001));CHECK(s.baselineResetCount==1&&s.excludedCount==0);accounting(s);
    std::puts("PASS B/C/L/M: legacy metrics unaffected by fresh time; exact accounting with clustered/leading/trailing exclusions, stale IDs and ambiguous intervals");
}
class ProcessingGap : public scheduler_tests::Gap
{
public:
    bool futureDuringPoll=false;
    uint32_t completionOffset=1;
    uint32_t publicationNowMs() const override { return now+2; }
    bool poll(RidBleTransportEvent& e)override
    {
        if(futureDuringPoll&&!pending.empty()&&pending.front().event.type==RidBleEventType::STARTED)
            pending.front().event.completedMs=now+completionOffset;
        if(!scheduler_tests::Gap::poll(e))return false;
        // Fresh receipt metadata only; saved loop 'now' is deliberately unchanged.
        e.processingMs=now+2;e.processingTimeAvailable=true;return true;
    }
};
std::string drain(RidBleTimingExclusionReport& report)
{
    std::string text;
    while(report.pending())
    {
        size_t n=0;const char* p=report.nextLine(n);CHECK(p&&n>0&&n<=RidBleTimingExclusionReport::LINE_LIMIT&&p[n-1]=='\n');
        text.append(p,n);report.consumeLine();
    }
    return text;
}
void formatterAndLimits()
{
    RidBlePublicationStats rows[4];for(auto& s:rows)
    {
        s.startedCount=s.intervalSampleCount=s.excludedCount=s.ambiguousIntervalCount=UINT64_MAX;
        s.baselineEstablishmentCount=s.baselineResetCount=UINT64_MAX;s.diagnosticCountSaturated=true;
        for(auto& n:s.exclusionByReason)n=UINT64_MAX;
        for(auto& n:s.futureByClass)n=UINT64_MAX;
    }
    auto t=observer();auto identity=id(UINT64_MAX);identity.locationSelection=UINT64_MAX;
    identity.systemHandleAvailable=true;identity.systemHandle=UINT64_MAX;
    t.record(2,identity,0,true,UINT32_MAX,0,false,true,0); // BEFORE_REQUEST, full-width identity.
    auto widest=t.lastExclusionEvidence();widest.count=UINT64_MAX;
    RidBleTimingExclusionReport report;
    const bool queued=report.begin(rows,widest,UINT32_MAX);
#if RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC
    CHECK(queued&&report.pending());CHECK(!report.begin(rows,t.lastExclusionEvidence(),0)&&report.skippedReports()==1);
    const auto output=drain(report);CHECK(output.find("TRUNCATED")==std::string::npos);
    CHECK(output.find("18446744073709551615")!=std::string::npos&&output.find("reason=BEFORE_REQUEST")!=std::string::npos);
    CHECK(report.begin(rows,RidBleTimingExclusionEvidence(),0));CHECK(drain(report).find("available=NO")!=std::string::npos);
    auto future=observer();future.record(1,id(1),900,true,1001,1000,false,true,1002);
    RidBlePublicationStats sample[4];sample[1]=future.snapshot(1,1000);CHECK(report.begin(sample,future.lastExclusionEvidence(),1000));
    const auto example=drain(report);CHECK(example.find("class=STALE_EVALUATION_CANDIDATE")!=std::string::npos);
    CHECK(example.find("ec_s=-1")!=std::string::npos&&example.find("pc_s=1")!=std::string::npos);
    widest=future.lastExclusionEvidence();widest.messageIndex=2;widest.count=UINT64_MAX;
    CHECK(report.begin(rows,widest,UINT32_MAX));CHECK(drain(report).find("TRUNCATED")==std::string::npos);
    widest.reason=RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST;
    widest.futureClass=RidBleFutureClass::NOT_APPLICABLE;
    CHECK(report.begin(rows,widest,UINT32_MAX));CHECK(drain(report).find("TRUNCATED")==std::string::npos);
#else
    CHECK(!queued&&!report.pending()&&drain(report).empty());
#endif
    std::puts("PASS output: bounded complete UART lines, full UInt64 counts, backpressure and diagnostic-only ON/OFF flag");
}
void productionHandoffAndAck()
{
    Fixture f(lab(),true);f.flight();ProcessingGap gap;RidSystemBleProvider off(f.pairing);
    RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    b.setLocationObserver(&f.pairing);b.setSystemProvider(&off);CHECK(b.begin(3300));
    for(uint32_t now:{3300U,3310U,3320U})
    {
        f.tick(now);gap.now=now;gap.futureDuringPoll=now==3320;f.processing.offsetMs=2;
        auto c=scheduler_tests::locationContext(f);auto sys=scheduler_tests::systemContext(f);b.update(now,f.state,f.guard,&c,&sys);
    }
    auto s=b.publicationStats(RidBleMessageType::LOCATION);const auto& last=b.lastTimingExclusion();
    CHECK(b.healthy()&&b.diagnostics(3320).successfulUpdates==1&&s.startedCount==1&&s.excludedCount==0);
    CHECK(!last.available&&s.lastStartedMs==3321&&s.sinceLastAvailable&&s.currentTimeSinceLastStartedMs==1);
    CHECK(!f.pairing.lastAckFailure().available&&f.pairing.diagnostics().eligible);
    off.update(scheduler_tests::systemContext(f),3320);
    CHECK(f.pairing.diagnostics().eligible&&!off.diagnostics().transmissionAuthorized);
    CHECK(b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);accounting(s);
    std::puts("PASS D/Q/R: B1 accepts the fresh Pairing ACK and preserves B3C timing with original E=3320/C=3321, old-tick retirement and System TX OFF");
}
void fingerprintsAndOverflow()
{
    for(uint32_t delay:{10U,30U})
    {
        Fixture f;f.flight();ProcessingGap gap;gap.delayMs=delay;RidSystemBleProvider off(f.pairing);
        RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
        b.setLocationObserver(&f.pairing);b.setSystemProvider(&off);
#if RID_LOCATION_L4_DIAGNOSTIC
        RidLocationL4Diagnostics l4;CHECK(b.setLocationDiagnostics(&l4));
#endif
        CHECK(b.begin(3300));RidBleTimingExclusionReport report;
        for(uint32_t now=3300;now<23300;now+=10)
        {
            scheduler_tests::telemetry(f,now);gap.now=now;auto c=scheduler_tests::locationContext(f);auto sys=scheduler_tests::systemContext(f);
            b.update(now,f.state,f.guard,&c,&sys);
            if(now%5000==0){RidBlePublicationStats rows[4];for(size_t i=0;i<4;++i)rows[i]=b.publicationStats(static_cast<RidBleMessageType>(i));
                report.begin(rows,b.lastTimingExclusion(),now);}
            if(report.pending())drain(report);
        }
        CHECK(b.healthy());for(size_t i=0;i<4;++i)accounting(b.publicationStats(static_cast<RidBleMessageType>(i)));
        CHECK(b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(l4.dropped()>0);
#endif
        const auto hash=scheduler_tests::fingerprint(gap);
        CHECK(hash==(delay==10?UINT64_C(2935099012226779302):UINT64_C(14467966543546394411)));
        std::printf("CONTROL delay=%u hash=%llu\n",delay,static_cast<unsigned long long>(hash));
    }
    std::puts("PASS N-Q: current three-message bytes/order/counters/timing unchanged with processing metadata and diagnostic/L4 OFF/ON; independent of ring overflow");
}
void exclusionsWithDroppedTrace()
{
#if RID_LOCATION_L4_DIAGNOSTIC
    Fixture f;f.flight();ProcessingGap gap;RidSystemBleProvider off(f.pairing);
    RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    b.setLocationObserver(&f.pairing);b.setSystemProvider(&off);
    RidLocationL4Diagnostics l4;CHECK(b.setLocationDiagnostics(&l4));CHECK(b.begin(3300));
    uint32_t now=3300;
    for(;now<23300 && !l4.dropped();now+=10)
    {
        scheduler_tests::telemetry(f,now);gap.now=now;
        auto c=scheduler_tests::locationContext(f);auto sys=scheduler_tests::systemContext(f);
        b.update(now,f.state,f.guard,&c,&sys);
    }
    CHECK(l4.dropped()>0);
    gap.futureDuringPoll=true; // Timing exclusions while the independent trace ring is full.
    gap.completionOffset=3; // Genuinely later than both P and the live observer clock.
    for(uint32_t end=now+3000;now<end;now+=10)
    {
        scheduler_tests::telemetry(f,now);gap.now=now;
        auto c=scheduler_tests::locationContext(f);auto sys=scheduler_tests::systemContext(f);
        b.update(now,f.state,f.guard,&c,&sys);
    }
    uint64_t excluded=0;
    for(size_t i=0;i<4;++i)
    {
        const auto s=b.publicationStats(static_cast<RidBleMessageType>(i));accounting(s);
        CHECK(s.excludedCount==s.reasonCount(RidBleTimingExclusion::FUTURE_COMPLETION));
        CHECK(s.excludedCount==s.futureCount(RidBleFutureClass::AFTER_PROCESSING));
        excluded+=s.excludedCount;
    }
    CHECK(excluded==1&&!b.healthy()&&b.lastTimingExclusion().count==excluded);
    CHECK(gap.calls.back().second=='S'); // B4B now faults/stops on the invalid timed callback.
    CHECK(b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
    std::puts("PASS N: raw future exclusion survives full/dropping L4 ring; B4B fails closed without counter consumption or repeated submissions");
#endif
}
}
int main()
{
    exclusion_tests::reasons();exclusion_tests::futureCases();exclusion_tests::sequencesAndOldSemantics();
    exclusion_tests::formatterAndLimits();exclusion_tests::productionHandoffAndAck();exclusion_tests::fingerprintsAndOverflow();
    exclusion_tests::exclusionsWithDroppedTrace();
    std::printf("BLE exclusion diagnostics: %u assertions, %u MAVLink frames, %u failures; print=%d L4=%d\n",
        assertions,frames,failures,RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC,RID_LOCATION_L4_DIAGNOSTIC);
    return failures?1:0;
}
