#define RID_SYSTEM_BLE_SCHEDULER_FIXTURES_ONLY
#include "system_ble_scheduler_tests.cpp"
#include "RidBleTimingExclusionReport.h"
#include <string>

namespace coherent_tests
{
using Timing=RidBlePublicationTiming<4>;
struct Clock : RidBlePublicationClock
{
    uint32_t now=0;
    uint32_t publicationNowMs() const override {return now;}
};
Timing observer()
{Timing t;for(size_t i=0;i<4;++i)t.setDeadline(i,i==1?1000:3000);return t;}
RidBlePublicationIdentity id(uint64_t n)
{RidBlePublicationIdentity r;r.available=true;r.request=n;return r;}
void record(Timing& t,Clock& clock,uint64_t n,uint32_t r,bool available,uint32_t c,uint32_t saved)
{t.record(1,id(n),r,available,c,clock.publicationNowMs(),false,true,clock.now,true,saved);}
class Gap : public scheduler_tests::Gap
{
public:
    uint32_t clock=0;
    bool replaceStart=false,callbackAvailable=true,interleaveOnStart=false;
    uint32_t callback=0;
    mutable unsigned clockReads=0;
    uint32_t publicationNowMs() const override {++clockReads;return clock;}
    bool poll(RidBleTransportEvent& e)override
    {
        if(interleaveOnStart&&!pending.empty()&&pending.front().event.type==RidBleEventType::STARTED)
        {replaceStart=true;callback=now+1;clock=now+1;}
        if(replaceStart&&!pending.empty()&&pending.front().event.type==RidBleEventType::STARTED)
        {pending.front().event.completedMs=callback;pending.front().event.timeAvailable=callbackAvailable;}
        if(!scheduler_tests::Gap::poll(e))return false;
        e.processingMs=clock;e.processingTimeAvailable=true;return true;
    }
};
struct Rig
{
    Fixture fixture;
    Gap gap;
    RidSystemBleProvider off;
    RidBleBroadcaster ble;
    Rig(uint32_t r):off(fixture.pairing),ble(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001")
    {
        fixture.flight();gap.delayMs=1;ble.setSystemProvider(&off);CHECK(ble.begin(r-1));
        step(r-1,r-1);step(r,r);CHECK(gap.calls.back().second=='A');
    }
    void step(uint32_t saved,uint32_t live)
    {gap.now=saved;gap.clock=live;ble.update(saved,fixture.state,fixture.guard);}
    void complete(uint32_t c,uint32_t saved,uint32_t live,bool available=true)
    {gap.replaceStart=true;gap.callback=c;gap.callbackAvailable=available;step(saved,live);}
};
void hardwareAndInvalidCompletions()
{
    struct Sample{uint32_t c,e,p;bool available;RidBleTimingExclusion reason;};
    const Sample samples[]={
        {94817,94816,94817,true,RidBleTimingExclusion::NONE}, // Exact hardware evidence.
        {94817,94816,94818,true,RidBleTimingExclusion::NONE},
        {94818,94816,94817,true,RidBleTimingExclusion::FUTURE_COMPLETION},
        {94802,94816,94817,true,RidBleTimingExclusion::BEFORE_REQUEST},
        {UINT32_MAX,94816,94817,false,RidBleTimingExclusion::MISSING_COMPLETION}
    };
    for(const auto& sample:samples)
    {
        Rig r(94803);r.complete(sample.c,sample.e,sample.p,sample.available);
        const auto s=r.ble.publicationStats(RidBleMessageType::LOCATION);
        const bool invalid=sample.reason==RidBleTimingExclusion::FUTURE_COMPLETION || sample.reason==RidBleTimingExclusion::BEFORE_REQUEST;
        CHECK(r.ble.healthy()==!invalid&&r.ble.diagnostics(sample.e).successfulUpdates==(invalid?0U:1U)&&r.gap.starts.size()==1);
        CHECK(r.gap.starts[0].frame[5]==0); // Invalid timing never consumes a message counter.
        if(invalid)CHECK(r.gap.calls.back().second=='S'); // B4B rejects before advertising-age use.
        CHECK(r.gap.clockReads>=4); // End-of-loop reads plus STARTED validation and summary.
        if(sample.reason==RidBleTimingExclusion::NONE)
        {
            CHECK(s.startedCount==1&&s.excludedCount==0&&s.lastStartedMs==sample.c);
            CHECK(s.sinceLastAvailable&&s.currentTimeSinceLastStartedMs==sample.p-sample.c);
            CHECK(s.baselineEstablishmentCount==1&&s.baselineResetCount==0&&!s.timeDomainAmbiguous);
            CHECK(!r.ble.lastTimingExclusion().available);
        }
        else
        {
            CHECK(s.startedCount==0&&s.excludedCount==1&&s.lastExclusion==sample.reason);
            CHECK(s.reasonCount(sample.reason)==1);
            const auto& e=r.ble.lastTimingExclusion();
            CHECK(e.requestedMs==94803&&e.completedMs==sample.c&&e.evaluatedMs==sample.e);
            CHECK(e.processingAvailable&&e.processingMs==sample.p&&e.validatedMs==sample.p);
            CHECK(e.validationMinusCallback.available==sample.available);
            if(sample.reason==RidBleTimingExclusion::FUTURE_COMPLETION)
            {
                CHECK(e.futureClass==RidBleFutureClass::AFTER_PROCESSING);
                CHECK(e.evaluationMinusCallback.signedMs==-2&&e.validationMinusCallback.signedMs==-1);
                RidBlePublicationStats rows[4];rows[1]=s;RidBleTimingExclusionReport report;
#if RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC
                CHECK(report.begin(rows,e,sample.p));std::string text;
                while(report.pending())
                {size_t n;const char* p=report.nextLine(n);CHECK(n<=report.LINE_LIMIT);text.append(p,n);report.consumeLine();}
                CHECK(text.find("E=94816")!=std::string::npos&&text.find("P=94817")!=std::string::npos&&text.find("F=94817")!=std::string::npos);
                CHECK(text.find("fc_s=-1")!=std::string::npos&&text.find("TRUNCATED")==std::string::npos);
#endif
            }
        }
        CHECK(r.ble.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
        for(const auto& frame:r.gap.configs)CHECK(frame[6]!=0x42);
    }
    std::puts("PASS A-G/U/W: exact coherent hardware case accepted; B4B rejects future/before-request callbacks and retains raw B3C exclusions; missing timing remains explicitly unavailable; System OFF");
}
void pollingAndSummaries()
{
    Rig r(94803);r.complete(94817,94816,94817);
    r.gap.stalled=int(RidBleEventType::STOPPED);
    // The application snapshot remains behind C. Observer time continues advancing.
    r.step(94816,95817);auto s=r.ble.publicationStats(RidBleMessageType::LOCATION);
    CHECK(s.sinceLastAvailable&&s.currentTimeSinceLastStartedMs==1000&&!s.currentlyOverdue&&s.overdueEpisodeCount==0);
    r.gap.clock=95818;s=r.ble.publicationStats(RidBleMessageType::LOCATION); // Query alone uses the live clock.
    CHECK(s.currentTimeSinceLastStartedMs==1001&&s.currentlyOverdue&&s.overdueEpisodeCount==0);
    r.step(94816,95818);s=r.ble.publicationStats(RidBleMessageType::LOCATION);
    CHECK(s.currentTimeSinceLastStartedMs==1001&&s.overdueEpisodeCount==1&&s.currentlyOverdue);
    r.step(94816,95819);s=r.ble.publicationStats(RidBleMessageType::LOCATION);
    CHECK(s.currentTimeSinceLastStartedMs==1002&&s.overdueEpisodeCount==1);
    CHECK(s.baselineEstablishmentCount==1&&s.baselineResetCount==0&&s.excludedCount==0&&!s.timeDomainAmbiguous);
    // Even a failed update/early return still polls the live clock.
    r.gap.pending.push_front({{RidBleEventType::CONFIGURED,0,95819,true},94815});
    r.step(94816,95820);CHECK(!r.ble.healthy());
    r.step(94816,95821);s=r.ble.publicationStats(RidBleMessageType::LOCATION);
    CHECK(s.sinceLastAvailable&&s.currentTimeSinceLastStartedMs==1004&&s.overdueEpisodeCount==1);
    std::puts("PASS N/P/Q/R: live end-of-update and summary clocks, 1000/1001-ms boundary, once-only overdue episode, no false baseline reset; fault/early-return paths retain live polling");
}
void boundariesAndProtections()
{
    Clock clock;auto t=observer();clock.now=94817;record(t,clock,1,94803,true,94817,94816);
    clock.now=95817;record(t,clock,2,95803,true,95817,95816);
    auto s=t.snapshot(1,clock.now);CHECK(s.startedCount==2&&s.intervalSampleCount==1&&s.lastGapMs==1000&&s.deadlineExceededCount==0);
    CHECK(s.baselineEstablishmentCount==1&&s.baselineResetCount==0);
    clock.now=96818;record(t,clock,3,96803,true,96818,96817);s=t.snapshot(1,clock.now);
    CHECK(s.startedCount==3&&s.intervalSampleCount==2&&s.lastGapMs==1001&&s.deadlineExceededCount==1);
    record(t,clock,3,96803,true,96818,96817);s=t.snapshot(1,clock.now);
    CHECK(s.excludedCount==1&&s.lastExclusion==RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST&&s.sinceLastAvailable);
    clock.now=97817;record(t,clock,4,97803,true,97818,97816);s=t.snapshot(1,clock.now);
    CHECK(s.excludedCount==2&&s.lastExclusion==RidBleTimingExclusion::FUTURE_COMPLETION&&!s.sinceLastAvailable);
    clock.now=98817;record(t,clock,5,98803,true,98817,98816);s=t.snapshot(1,clock.now);
    CHECK(s.startedCount==4&&s.intervalSampleCount==2&&s.baselineEstablishmentCount==2&&s.baselineResetCount==1);
    t.record(1,RidBlePublicationIdentity(),0,true,0,clock.now);
    s=t.snapshot(1,clock.now);CHECK(s.lastExclusion==RidBleTimingExclusion::MISSING_REQUEST&&s.excludedCount==3);
    for(size_t type:{0U,2U,3U})
    {
        auto staticTiming=observer();staticTiming.record(type,id(1),0,true,0,0);
        staticTiming.record(type,id(2),3000,true,3000,3000);
        CHECK(staticTiming.snapshot(type,3000).deadlineExceededCount==0);
        staticTiming.record(type,id(3),6001,true,6001,6001);
        CHECK(staticTiming.snapshot(type,6001).deadlineExceededCount==1);
    }
    auto live=observer();clock.now=0;live.record(1,id(1),0,true,0,0);
    {
        Timing::PollOnExit end(live,clock);clock.now=1001; // Must read at destruction, not construction.
    }
    CHECK(live.snapshot(1,1001).overdueEpisodeCount==1);
    std::puts("PASS F/H/K-O: duplicate/missing identity, consecutive valid starts, recovery without invented intervals, exact dynamic/static deadlines and fresh scope-exit polling");
}
void wrapAndHalfRange()
{
    Rig r(UINT32_MAX-10);r.complete(0,UINT32_MAX,0);
    auto s=r.ble.publicationStats(RidBleMessageType::LOCATION);
    CHECK(s.startedCount==1&&s.lastStartedMs==0&&s.sinceLastAvailable&&s.currentTimeSinceLastStartedMs==0);
    r.gap.clock=1000;s=r.ble.publicationStats(RidBleMessageType::LOCATION);
    CHECK(s.sinceLastAvailable&&s.currentTimeSinceLastStartedMs==1000&&!s.currentlyOverdue);
    r.gap.clock=1001;s=r.ble.publicationStats(RidBleMessageType::LOCATION);CHECK(s.currentlyOverdue);
    Clock clock;auto t=observer();clock.now=0;record(t,clock,0,0,true,0,0);CHECK(t.snapshot(1,0).startedCount==1);
    clock.now=UINT32_C(0x80000000);
    {Timing::PollOnExit end(t,clock);}
    s=t.snapshot(1,clock.now);CHECK(!s.sinceLastAvailable&&s.timeDomainAmbiguous);
    auto half=observer();half.record(1,id(1),0,true,UINT32_C(0x80000000),UINT32_C(0x80000000));
    CHECK(half.snapshot(1,clock.now).lastExclusion==RidBleTimingExclusion::BEFORE_REQUEST);
    auto futureHalf=observer();futureHalf.record(1,id(1),1,true,2,UINT32_C(0x80000002));
    CHECK(futureHalf.snapshot(1,clock.now).lastExclusion==RidBleTimingExclusion::FUTURE_COMPLETION);
    CHECK(!futureHalf.lastExclusionEvidence().validationMinusCallback.signedAvailable);
    std::puts("PASS I/J: actual uint32 wrap into valid tick zero; exact-half future/request/ongoing ambiguity remains rejected/unavailable");
}
void pairingAndFunctionalFingerprints()
{
    Fixture f(lab(),true);f.flight();Gap gap;RidSystemBleProvider off(f.pairing);
    RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    b.setLocationObserver(&f.pairing);b.setSystemProvider(&off);CHECK(b.begin(3300));
    for(uint32_t saved:{3300U,3310U,3320U})
    {
        f.tick(saved);gap.now=saved;gap.clock=saved;
        if(saved==3320){gap.replaceStart=true;gap.callback=3321;gap.clock=3322;f.processing.offsetMs=2;}
        auto c=scheduler_tests::locationContext(f);auto sys=scheduler_tests::systemContext(f);b.update(saved,f.state,f.guard,&c,&sys);
    }
    const auto s=b.publicationStats(RidBleMessageType::LOCATION);
    CHECK(s.startedCount==1&&s.excludedCount==0&&s.sinceLastAvailable);
    CHECK(!f.pairing.lastAckFailure().available&&f.pairing.diagnostics().eligible);
    off.update(scheduler_tests::systemContext(f),3320); // Old snapshot after P must not run Pairing backwards.
    CHECK(f.pairing.diagnostics().eligible&&!off.diagnostics().transmissionAuthorized);
    CHECK(b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
    scheduler_tests::baseline(); // Exact pre-B2 Basic/Location/Operator payload/operation/time/counter hashes.
    std::puts("PASS S-X: B1 commits Pairing with fresh processing time, preserving B3C observation, provider monotonicity, default OFF and existing fingerprints/L4 guards");
}
void consecutiveInterleavings()
{
    Fixture f;f.flight();Gap gap;gap.interleaveOnStart=true;
    RidSystemBleProvider off(f.pairing);
    RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    b.setSystemProvider(&off);CHECK(b.begin(3300));
    for(uint32_t saved=3300;saved<9300;saved+=10)
    {
        scheduler_tests::telemetry(f,saved);gap.now=saved;gap.clock=saved;
        b.update(saved,f.state,f.guard);
    }
    const uint8_t order[]={0x12,0x02,0x12,0x52};uint32_t count[4]={};
    for(size_t n=0;n<gap.starts.size();++n)
    {
        const auto& frame=gap.starts[n].frame;CHECK(frame[6]==order[n%4]);
        const size_t type=frame[6]==0x52?2:frame[6]>>4;CHECK(type<3);
        CHECK(frame[5]==static_cast<uint8_t>(count[type]++));
    }
    for(size_t type=0;type<3;++type)
    {
        const auto s=b.publicationStats(static_cast<RidBleMessageType>(type));
        CHECK(count[type]>2&&s.startedCount==count[type]&&s.intervalSampleCount==count[type]-1);
        CHECK(s.excludedCount==0&&s.baselineEstablishmentCount==1&&s.baselineResetCount==0);
        CHECK(s.sinceLastAvailable&&!s.timeDomainAmbiguous);
    }
    CHECK(b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0&&b.healthy());
    std::puts("PASS K/R/S/T: consecutive C=E+1 interleavings retain all valid intervals without artificial resets, preserve L/B/L/O order and per-message counters");
}
}
int main()
{
    coherent_tests::hardwareAndInvalidCompletions();coherent_tests::pollingAndSummaries();
    coherent_tests::boundariesAndProtections();coherent_tests::wrapAndHalfRange();coherent_tests::pairingAndFunctionalFingerprints();
    coherent_tests::consecutiveInterleavings();
    std::printf("BLE coherent timing: %u assertions, %u MAVLink frames, %u failures; L4=%d diagnostic=%d\n",
        assertions,frames,failures,RID_LOCATION_L4_DIAGNOSTIC,RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC);
    return failures?1:0;
}
