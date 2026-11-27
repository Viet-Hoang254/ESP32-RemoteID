// Reuse the real MAVLink/parser/takeoff/System/Pairing fixture and fake GAP.
#define main existing_pairing_regression_entry
#include "system_pairing_tests.cpp"
#undef main
#include "RidLocationL4Diagnostics.h"

namespace l4b
{
using Reject = RidBleLocationRejection;
struct Source : Fixture
{
    RidLocationL4Diagnostics trace;
    RidLocationAgeOperands operands;
    void pos(uint32_t rx, uint32_t boot, int32_t lat = 100000000)
    {
        positionAt(rx,boot,lat);
        trace.observeGpi(adapter.locationApplicability(),pairing.applicabilityEvidence().event,adapter.locationClockGeneration());
    }
    void sample(uint32_t now)
    {
        tick(now,&operands);
        trace.context(pairing.applicabilityContext().clockGeneration,adapter.locationClockGeneration(),
            adapter.locationUtcQuarantinedForDiagnostics(),state.locationTimestampValid,adapter.utcEvidence(now));
        trace.guard(now,guard,operands);
    }
    RidBleLocationContext live() const
    {
        RidBleLocationContext c; c.available=true; c.location=adapter.locationApplicability();
        c.continuity=pairing.applicabilityContext(); c.ageMonitor=&monitor;
        c.utcQuarantined=adapter.locationUtcQuarantinedForDiagnostics(); return c;
    }
    void attach(RidBleBroadcaster& b)
    {
        CHECK(b.setLocationObserver(&pairing));
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(b.setLocationDiagnostics(&trace));
#endif
    }
    void update(RidBleBroadcaster& b, FakeGap& gap, uint32_t now)
    { sample(now); gap.now=now; const auto c=live(); b.update(now,state,guard,&c); }
    void active(RidBleBroadcaster& b, FakeGap& gap)
    { flight(); attach(b); CHECK(b.begin(3200)); update(b,gap,3200); update(b,gap,3201); update(b,gap,3202); }
    void hardware()
    {
        flight();
        for(uint32_t rx : {44600u,45600u,46600u,47600u})
        {const uint32_t boot=rx+51400;timeAt(rx,boot,UTC+uint64_t(boot)*1000);}
        for(uint32_t i=0;i<90;++i)pos(47601+i*10,99001+i*10);
        pos(48560,99986); CHECK(adapter.locationApplicability().observation==93);
        timeAt(48600,100000,UTC+100000000);
        CHECK(adapter.utcEvidence(48868).state==RidUtcEvidenceState::CONSISTENT);
    }
};

void noSystem(const FakeGap& g)
{ for(const auto& a:g.configs){CHECK(a[0]==0x1e&&a[1]==0x16&&a[2]==0xfa&&a[3]==0xff&&a[4]==0x0d);CHECK(a[6]==0x02||a[6]==0x12||a[6]==0x52);} }

void hardwareReproduction()
{
    Source s;s.hardware();FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(48868));
    s.update(b,gap,48868);CHECK(b.selectedLocationEvidence());
    const auto original=*b.selectedLocationEvidence();CHECK(original.observation==93&&original.receivedMs==48560);
    s.update(b,gap,48869);CHECK(gap.events.front().type==RidBleEventType::STARTED);
    gap.events.front().completedMs=48870;s.update(b,gap,48870);
    CHECK(b.diagnostics(48870).advertisingActive&&gap.starts.size()==1);
    const auto originalFrame=gap.data;
    s.pos(49054,100500,300000000);s.sample(49056);
    CHECK(s.adapter.locationApplicability().observation==94);
    CHECK(s.operands.live.rawEstimateMs==-44&&s.operands.live.inferredLagMs==-46);
    CHECK(s.guard.gpiSuppressed&&s.guard.clockAmbiguous&&!s.guard.timestampStale);
    const unsigned stops=std::count(gap.calls.begin(),gap.calls.end(),'S');
    s.update(b,gap,49056);
    CHECK(b.diagnostics(49056).advertisingActive&&std::count(gap.calls.begin(),gap.calls.end(),'S')==stops);
    CHECK(b.locationRejection()==Reject::NONE);
    CHECK(b.selectedLocationEvidence()->observation==93&&b.selectedLocationEvidence()->anchor==original.anchor);
    CHECK(b.selectedLocationEvidence()->utcUs==original.utcUs&&b.selectedLocationEvidence()->receivedMs==48560);
    CHECK(std::memcmp(b.currentAdvertisingData(),originalFrame.data(),31)==0);
    CHECK(b.diagnostics(49056).locationAge.receiveAgeMs==496);
    CHECK(b.diagnostics(49056).locationAge.timestampAgeEstimateMs==470);
#if RID_LOCATION_L4_DIAGNOSTIC
    CHECK(s.trace.lastBle().event==RidLocationL4BleEvent::REVALIDATED);
    CHECK(s.trace.lastBle().selected.event.observation==93&&s.trace.lastBle().latest.observation==94);
    CHECK(s.trace.lastBle().ownFresh==RidLocationL4Check::YES&&s.trace.lastBle().ownTiming==RidLocationL4Check::YES);
#endif
    CHECK(!s.pairing.diagnostics().systemTransmissionAuthorized);
    // The old pairing candidate may retire conservatively under the latest
    // guard. Continuing its BLE packet cannot authorize the new System event.
    CHECK(!s.pairing.diagnostics().eligible);
    s.update(b,gap,49099);CHECK(s.guard.gpiSuppressed);CHECK(b.locationRejection()==Reject::NONE);
    s.update(b,gap,49100);CHECK(!s.guard.gpiSuppressed&&s.guard.timestampAgeEstimateMs==0);
    CHECK(b.selectedLocationEvidence()->observation==93);
    s.update(b,gap,49120);CHECK(std::count(gap.calls.begin(),gap.calls.end(),'S')==stops+1); // Ordinary 250-ms dwell.
    CHECK(b.locationRejection()==Reject::NONE);
    s.update(b,gap,49121);s.update(b,gap,49122);s.update(b,gap,49123);
    CHECK(gap.starts.size()==2&&gap.starts.back()[6]==0x02); // STOPPING cannot renew the previous slot.
    noSystem(gap);
    std::puts("PASS A/C/L: actual observations 93/94, -44 ms at 49056, old RX=496/timing=470, release=49100, original 250-ms slot, no cross-event pairing");
}

void ownExpiry()
{
    Source s;s.hardware();FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(49500));
    // Select Event 93 at age 940; its own expiry precedes the new event's release.
    s.update(b,gap,49500);s.update(b,gap,49501);s.update(b,gap,49502);
    const uint64_t retired=s.pairing.diagnostics().handle;
    s.pos(49503,101050);s.update(b,gap,49503);CHECK(s.guard.gpiSuppressed);
    s.update(b,gap,49559);CHECK(b.locationRejection()==Reject::NONE);
    s.update(b,gap,49560);CHECK(b.locationRejection()==Reject::SELECTED_EXPIRED&&gap.calls.back()=='S');
    CHECK(b.diagnostics(49560).locationAge.receiveAgeMs==1000);
    s.update(b,gap,49561);s.update(b,gap,49562);
    s.update(b,gap,49650); // Latest raw estimate reaches zero; old must stay retired.
    CHECK(!s.guard.gpiSuppressed&&s.guard.timestampAgeEstimateMs==0);
    CHECK(!s.pairing.evaluate(retired,49650).eligible);
    noSystem(gap);
    std::puts("PASS B/C: original selected RX expires at >=1000 without renewal, cached retired pairing cannot revive after release");
}

void pendingStates()
{
    for(unsigned stage=0;stage<2;++stage)
    {
        Source s;s.hardware();FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(49052));
        s.update(b,gap,49052);CHECK(b.selectedLocationEvidence()->observation==93);
        if(stage)s.update(b,gap,49053); // STARTING instead of CONFIGURING.
        s.pos(49054,100500);s.update(b,gap,49056);
        CHECK(b.selectedLocationEvidence()->observation==93&&b.locationRejection()==Reject::NONE);
        s.update(b,gap,49057);CHECK(gap.starts.size()==1);
        CHECK(b.diagnostics(49057).advertisingActive);
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(s.trace.activeSelection().event.observation==93);
        CHECK(s.trace.latestGuard().event.observation==94);
#endif
        CHECK(!s.pairing.diagnostics().eligible);noSystem(gap);
    }
    // Ordinary eligible replacement after CONFIGURED receives a NEW selection
    // even when its quantized bytes equal the configuration request's bytes.
    Source s;s.flight();FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(3200));
    s.update(b,gap,3200);const auto old=*s.pairing.candidate();s.pos(3201,3201);s.update(b,gap,3201);
    CHECK(s.pairing.candidate()&&s.pairing.candidate()->selection!=old.selection);
    s.update(b,gap,3202);CHECK(s.pairing.diagnostics().eligible);
    CHECK(s.pairing.candidate()->event.observation==s.adapter.locationApplicability().observation);
    CHECK(s.pairing.candidate()->applicabilityUtcUs==s.adapter.locationApplicability().utcUs);
    CHECK(!s.pairing.evaluate(old.handle,3202).eligible);noSystem(gap);
    std::puts("PASS I/J/L: frozen CONFIGURING/STARTING events survive newer pending GPI; eligible replacement has new identity; exact STARTED association");
}

void hardFaults()
{
    for(unsigned stage=0;stage<3;++stage)for(int sign:{-1,1})
    {
        Source s;s.flight();FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(3200));
        s.update(b,gap,3200);if(stage>=1)s.update(b,gap,3201);if(stage==2)s.update(b,gap,3202);
        s.timeAt(3210,3210,sign>0?UTC+3210000+60000000:UTC+3210000-60000000);
        s.update(b,gap,3210);CHECK(s.adapter.locationUtcQuarantinedForDiagnostics());
        // CONFIGURED permits an Unknown replacement; STARTING/active must latch
        // and stop, never commit the hard-revoked known selection.
        if(stage>=1)CHECK(b.locationRejection()==Reject::UTC_QUARANTINE&&gap.calls.back()=='S');
        CHECK(!s.pairing.diagnostics().eligible&&!s.pairing.diagnostics().systemTransmissionAuthorized);
        if(stage==0){for(uint32_t t=3211;t<3215;++t)s.update(b,gap,t);CHECK(!gap.starts.empty());CHECK(gap.starts.back()[27]==0xff&&gap.starts.back()[28]==0xff);}
        noSystem(gap);
    }
    for(unsigned which=0;which<6;++which)
    {
        Source s;FakeGap gap;RidBleBroadcaster b(gap,identity());s.active(b,gap);
        s.sample(3210);auto c=s.live();
        if(which==0)++c.continuity.clockGeneration;
        if(which==1)++c.continuity.lifecycleGeneration;
        if(which==2)++c.continuity.systemId;
        if(which==3)++c.location.sourceGeneration;
        if(which==4)c.ageMonitor=nullptr;
        if(which==5)c.continuity.eventStreamValid=false;
        gap.now=3210;b.update(3210,s.state,s.guard,&c);
        CHECK(gap.calls.back()=='S'&&b.locationRejection()!=Reject::NONE);
        CHECK(!s.pairing.diagnostics().eligible);noSystem(gap);
    }
    for(unsigned which=0;which<2;++which)
    {
        Source s;FakeGap gap;RidBleBroadcaster b(gap,identity());s.active(b,gap);
        if(which==0)s.timeAt(3210,10,UTC+3210000); // Real FC reset indication.
        else s.pos(3210,3100); // Real reordered GPI.
        s.update(b,gap,3210);CHECK(gap.calls.back()=='S'&&b.locationRejection()!=Reject::NONE);noSystem(gap);
    }
    // Isolated UTC-generation change while STARTING, then recovery before ACK.
    Source s;s.flight();FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(3200));
    s.update(b,gap,3200);s.update(b,gap,3201);s.sample(3202);auto c=s.live();auto age=s.guard;++age.utcGeneration;
    gap.now=3202;b.update(3202,s.state,age,&c);CHECK(gap.calls.back()=='S'&&b.locationRejection()==Reject::UTC_GENERATION);
    s.update(b,gap,3203);CHECK(!s.pairing.diagnostics().eligible);noSystem(gap);
    std::puts("PASS D/E/F/G/H: +/-60-second UTC jumps in all pending/active states; reboot/reordering; source/clock/lifecycle/generation faults; delayed ACK cannot commit");
}

void duplicateAndMissing()
{
    Source s;FakeGap gap;RidBleBroadcaster b(gap,identity());s.active(b,gap);
    const auto original=*b.selectedLocationEvidence();s.pos(3210,3200);s.update(b,gap,3210);
    CHECK(b.selectedLocationEvidence()->receivedMs==original.receivedMs&&b.selectedLocationEvidence()->utcUs==original.utcUs);
    CHECK(b.diagnostics(3210).locationAge.receiveAgeMs==10);
    s.pos(3211,3200,100000001);s.update(b,gap,3211);CHECK(gap.calls.back()=='S');
    s.pos(3212,3200);s.update(b,gap,3212);CHECK(!s.state.positionValid&&!s.pairing.diagnostics().eligible);
    noSystem(gap);
    Source missing;missing.flight();FakeGap unknown;RidBleBroadcaster fallback(unknown,identity());missing.attach(fallback);CHECK(fallback.begin(3200));
    missing.update(fallback,unknown,3200);missing.sample(3201);auto c=missing.live();c.available=false;
    unknown.now=3201;fallback.update(3201,missing.state,missing.guard,&c);
    CHECK(!missing.pairing.diagnostics().eligible); // Retired selection is never rebound.
    noSystem(unknown);
    std::puts("PASS K/M: real duplicate/conflict protection, original RX/UTC, fail-closed missing evidence, no candidate resurrection");
}

void rolloverAndDelayedFault()
{
    Source wrap;
    wrap.timeAt(1000,UINT32_MAX-2500,UTC);wrap.timeAt(2000,UINT32_MAX-1500,UTC+1000000);
    wrap.timeAt(3000,UINT32_MAX-500,UTC+2000000);
    wrap.heartbeat(3000);wrap.extended(3000);wrap.gps(3000);wrap.pos(3000,UINT32_MAX-500);
    wrap.heartbeat(3050,true);wrap.extended(3100,true);wrap.pos(3200,UINT32_MAX-300);
    FakeGap gap;RidBleBroadcaster b(gap,identity());wrap.attach(b);CHECK(b.begin(3200));
    wrap.update(b,gap,3200);wrap.update(b,gap,3201);wrap.update(b,gap,3202);
    CHECK(b.selectedLocationEvidence());wrap.pos(3600,99);wrap.timeAt(3600,99,UTC+2600000);
    wrap.update(b,gap,3600);CHECK(b.locationRejection()!=Reject::NONE&&gap.calls.back()=='S');
    CHECK(!wrap.pairing.diagnostics().eligible);noSystem(gap);

    Source s;s.flight();FakeGap delayed;RidBleBroadcaster pending(delayed,identity());s.attach(pending);CHECK(pending.begin(3200));
    s.update(pending,delayed,3200);s.update(pending,delayed,3201);
    const auto held=delayed.events.front();delayed.events.pop_front();
    const uint64_t old=s.pairing.candidate()->handle;
    s.timeAt(3210,3210,UTC+3210000+60000000);s.update(pending,delayed,3210);
    CHECK(pending.locationRejection()==Reject::UTC_QUARANTINE&&delayed.calls.back()=='A');
    s.timeAt(3310,3310,UTC+3310000+60000000);s.timeAt(3410,3410,UTC+3410000+60000000);s.pos(3411,3411);
    CHECK(s.adapter.utcEvidence(3412).usableForClockConsistency);
    delayed.events.push_back(held);s.update(pending,delayed,3412);
    CHECK(pending.locationRejection()==Reject::UTC_QUARANTINE&&delayed.calls.back()=='S');
    CHECK(!s.pairing.evaluate(old,3412).eligible&&!s.pairing.diagnostics().systemTransmissionAuthorized);
    delayed.events.push_front(held);s.update(pending,delayed,3413); // Duplicate STARTED while STOPPING.
    CHECK(!pending.healthy()&&!s.pairing.evaluate(old,3413).eligible);noSystem(delayed);

    Source expired;expired.flight();FakeGap late;RidBleBroadcaster e(late,identity());expired.attach(e);CHECK(e.begin(3900));
    expired.update(e,late,3900);expired.update(e,late,3901);expired.update(e,late,4200);
    CHECK(e.locationRejection()==Reject::SELECTED_EXPIRED&&late.calls.back()=='S');
    CHECK(!expired.pairing.diagnostics().eligible);noSystem(late);
    std::puts("PASS E/G/J: real unresolved FC rollover, recovery before delayed STARTED, duplicate ACK failure, own expiry during STARTING, retirement latched");
}

void incompleteCannotStartKnown()
{
    for(unsigned which=0;which<8;++which)
    {
        Source s;s.flight();FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(3200));
        s.update(b,gap,3200);RidLocationAgeMonitor wrong;
        for(uint32_t now=3201;now<3205;++now)
        {
            s.sample(now);auto c=s.live();auto age=s.guard;
            if(which==0)c.available=false;
            if(which==1)c.location.utcUs^=1;
            if(which==2)c.location.anchor.valid=false;
            if(which==3)c.ageMonitor=&wrong;
            if(which==4)age.utcGenerationAvailable=false;
            if(which==5)age.timestampAgeAvailable=false;
            if(which==6)++c.continuity.event.clockGeneration;
            if(which==7)++c.location.sourceGeneration;
            gap.now=now;b.update(now,s.state,age,&c);
        }
        CHECK(!gap.starts.empty());
        for(const auto& a:gap.starts){CHECK(a[27]==0xff&&a[28]==0xff);for(unsigned i=11;i<19;++i)CHECK(a[i]==0);}
        CHECK(!s.pairing.diagnostics().eligible);noSystem(gap);
    }
    // Defend against a malformed caller falsely clearing the real negative
    // guard. The supplied monitor must independently reproduce eligible timing.
    Source s;s.hardware();s.pos(49054,100500);FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(49056));
    for(uint32_t t=49056;t<49060;++t)
    {
        s.sample(t);auto age=s.guard;age.clockAmbiguous=age.gpiSuppressed=false;
        age.timestampAgeAvailable=true;age.timestampAgeEstimateMs=0;
        const auto c=s.live();gap.now=t;b.update(t,s.state,age,&c);
    }
    CHECK(!gap.starts.empty());for(const auto& a:gap.starts)CHECK(a[27]==0xff&&a[28]==0xff);
    noSystem(gap);
    std::puts("PASS M/original evidence: missing/forged metadata or invalid original timing cannot submit a known Location START; unchanged Unknown fallback");
}

void initialUtcPolicy()
{
    Source s;s.time(1000);s.pos(1000,1000);
    CHECK(s.adapter.utcEvidence(1000).state==RidUtcEvidenceState::OBSERVED);
    FakeGap gap;RidBleBroadcaster b(gap,identity());s.attach(b);CHECK(b.begin(1000));
    s.update(b,gap,1000);s.update(b,gap,1001);s.update(b,gap,1002);
    CHECK(b.selectedLocationEvidence()&&b.locationRejection()==Reject::NONE);
    CHECK(gap.starts.size()==1&&(gap.starts[0][27]!=0xff||gap.starts[0][28]!=0xff));
    CHECK(s.adapter.utcEvidence(1002).sourceQuality==RidUtcSourceQuality::UNVERIFIED);
    CHECK(!s.pairing.diagnostics().systemTransmissionAuthorized);noSystem(gap);
    std::puts("PASS startup: initial OBSERVED UTC retains existing current-event Location policy; no external UTC verification or System authorization");
}

void withinBatchHardFault()
{
    Source s;FakeGap gap;RidBleBroadcaster b(gap,identity());s.active(b,gap);
    const auto old=*b.selectedLocationEvidence();
    // No broadcaster update between the conflicting old tag and a new valid
    // event. Latest flags alone cannot remember the hard fault against old.
    s.pos(3205,3200,100000001);s.pos(3206,3206);s.update(b,gap,3207);
    CHECK(!s.guard.gpiSuppressed&&s.state.positionValid&&s.state.locationTimestampValid);
    CHECK(b.locationRejection()==Reject::SOURCE_HISTORY&&gap.calls.back()=='S');
    CHECK(b.selectedLocationEvidence()->observation==old.observation);
#if RID_LOCATION_L4_DIAGNOSTIC
    CHECK(s.trace.lastBle().revocationMask&L4_STOP_HARD_INPUT_EPOCH);
#endif
    CHECK(!s.pairing.diagnostics().eligible);noSystem(gap);
    std::puts("PASS K/batch: hard conflict cannot disappear behind later valid telemetry before BLE revalidation; old selection epoch remains revoked");
}

void localPositionFailure()
{
    Source s;FakeGap gap;RidBleBroadcaster b(gap,identity());s.active(b,gap);
    const auto selected=*b.selectedLocationEvidence();const auto bytes=gap.data;
    s.pos(3210,3210,910000000);s.update(b,gap,3210);
    CHECK(!s.state.positionValid&&s.state.locationTimestampValid&&s.guard.gpiSuppressed);
    CHECK(b.locationRejection()==Reject::NONE&&gap.calls.back()=='A');
    CHECK(b.selectedLocationEvidence()->observation==selected.observation);
    CHECK(std::memcmp(b.currentAdvertisingData(),bytes.data(),31)==0);
    CHECK(!s.pairing.diagnostics().eligible);noSystem(gap);
    std::puts("PASS event-local coordinate failure: new malformed position cannot replace or revoke a proven older selection; hard clock/source proofs still required");
}

class TimedGap : public FakeGap
{
public:
    std::vector<uint32_t> ackTimes;
    bool poll(RidBleTransportEvent& event) override
    {const bool got=FakeGap::poll(event);if(got&&event.type==RidBleEventType::STARTED)ackTimes.push_back(event.completedMs);return got;}
};

uint64_t control()
{
    Source s;s.flight();TimedGap gap;RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    s.attach(b);CHECK(b.begin(3200));
    bool seen[3]={};uint32_t last[3]={},lastGap[3]={};uint64_t counts[3]={};size_t n=0;
    for(uint32_t t=3200;t<12000;t+=5)
    {
        if(t%1000==0){s.timeAt(t,t,UTC+uint64_t(t)*1000+(t>=8000?60000000:0));s.heartbeat(t,true);s.extended(t,true);}
        if(t%500==0)s.pos(t,t+20); // Every new event begins with a negative age.
        s.update(b,gap,t);
        while(n<gap.starts.size())
        {
            const auto& a=gap.starts[n];const auto ack=gap.ackTimes[n++];unsigned k=a[6]>>4;k=k==5?2:k;CHECK(k<3);
            if(k<3){if(seen[k])lastGap[k]=ack-last[k];seen[k]=true;last[k]=ack;++counts[k];}
        }
    }
    for(unsigned k=0;k<3;++k)CHECK(seen[k]&&lastGap[k]<=(k==1?1000u:3000u));
#if RID_LOCATION_L4_DIAGNOSTIC
    for(unsigned k=0;k<3;++k){const auto& p=s.trace.publication(k);CHECK(p.started==counts[k]);CHECK(p.requested>=p.started);CHECK(p.gapMs==lastGap[k]&&p.lastStartedMs==last[k]);}
    CHECK(s.trace.publication(1).bothKnown>0&&s.trace.publication(1).anyUnknown>0);
#endif
    noSystem(gap);
    uint64_t hash=1469598103934665603ULL;
    for(char c:gap.calls){hash^=uint8_t(c);hash*=1099511628211ULL;}
    for(const auto& a:gap.configs)for(uint8_t v:a){hash^=v;hash*=1099511628211ULL;}
    std::puts("PASS N/O/P/Q: Basic/Location/Operator rotation, 31-byte frames, per-type gaps, no System frames; diagnostic-independent control hash follows");
    return hash;
}

void ordinaryEquivalence()
{
    Source s;s.flight();FakeGap aGap,bGap;RidBleBroadcaster a(aGap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    RidBleBroadcaster b(bGap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    s.attach(b);CHECK(a.begin(3200)&&b.begin(3200));
    for(uint32_t t=3200;t<12000;t+=5)
    {
        if(t%1000==0){s.time(t);s.heartbeat(t,true);s.extended(t,true);}
        if(t%500==0)s.pos(t,t);
        s.sample(t);aGap.now=bGap.now=t;const auto c=s.live();
        a.update(t,s.state,s.guard);b.update(t,s.state,s.guard,&c);
        CHECK(aGap.calls==bGap.calls&&aGap.configs==bGap.configs&&aGap.starts==bGap.starts);
        CHECK(a.diagnostics(t).counter==b.diagnostics(t).counter);
    }
    noSystem(aGap);noSystem(bGap);
    std::puts("PASS N: full normal-profile frame bytes, transport operation sequence, rotation, dwell and counters identical to legacy broadcaster");
}
}

int main()
{
    l4b::hardwareReproduction();l4b::ownExpiry();l4b::pendingStates();l4b::hardFaults();l4b::duplicateAndMissing();
    l4b::rolloverAndDelayedFault();l4b::incompleteCannotStartKnown();l4b::initialUtcPolicy();l4b::withinBatchHardFault();l4b::localPositionFailure();l4b::ordinaryEquivalence();
    const auto hash=l4b::control();std::printf("CONTROL %llu\n",static_cast<unsigned long long>(hash));
    std::printf("Location L4-B: %u assertions, %u parsed MAVLink frames, %u failures\n",assertions,frames,failures);
    return failures?1:0;
}
