// Reuse the actual parser/adapter/pairing fixture and fake GAP without changing
// or executing its regression entry point. This file is host-only.
#define main existing_pairing_regression_entry
#include "system_pairing_tests.cpp"
#undef main
#include "RidLocationL4Diagnostics.h"

namespace l4
{
using Reason = RidLocationL4Reason;
using Event = RidLocationL4BleEvent;
struct Source : Fixture
{
    RidLocationL4Diagnostics trace;
    RidLocationAgeOperands operands;
    void captureInput()
    { trace.observeGpi(adapter.locationApplicability(), pairing.applicabilityEvidence().event, adapter.locationClockGeneration()); }
    void pos(uint32_t rx, uint32_t boot)
    { positionAt(rx, boot); captureInput(); }
    void sample(uint32_t now)
    {
        Fixture::tick(now, &operands);
        trace.context(pairing.applicabilityContext().clockGeneration, adapter.locationClockGeneration(),
            adapter.locationUtcQuarantinedForDiagnostics(), state.locationTimestampValid, adapter.utcEvidence(now));
        trace.guard(now, guard, operands);
    }
    void ready()
    { flight(); captureInput(); sample(3200); }
};
bool sameGuard(const RidLocationAgeInfo& a, const RidLocationAgeInfo& b)
{
    return a.utcGenerationAvailable == b.utcGenerationAvailable && a.utcGeneration == b.utcGeneration &&
        a.receiveAgeAvailable == b.receiveAgeAvailable && a.receiveAgeMs == b.receiveAgeMs &&
        a.timestampAgeAvailable == b.timestampAgeAvailable && a.timestampAgeEstimateMs == b.timestampAgeEstimateMs &&
        a.clockAmbiguous == b.clockAmbiguous && a.timestampStale == b.timestampStale && a.gpiSuppressed == b.gpiSuppressed &&
        a.positionBootMs == b.positionBootMs && a.anchorAvailable == b.anchorAvailable && a.anchorAgeMs == b.anchorAgeMs;
}
void measuredCases()
{
    struct Case { uint32_t boot, sysRx, gpiRx, release, report; int64_t lag; };
    for (const auto& c : {Case{17732364,34431,34908,34931,35000,-23}, Case{17737364,39431,39917,39931,40000,-14}})
    {
        Source s;
        s.timeAt(c.sysRx - 2000, c.boot - 2000, UTC - 2000000);
        s.timeAt(c.sysRx - 1000, c.boot - 1000, UTC - 1000000);
        s.timeAt(c.sysRx, c.boot, UTC); s.pos(c.gpiRx, c.boot + 500);
        const auto input = s.adapter.locationApplicability();
        RidLocationAgeMonitor plain, observed;
        plain.observeSystemTime(c.boot,c.sysRx); observed.observeSystemTime(c.boot,c.sysRx);
        plain.observePosition(input); observed.observePosition(input);
        for (uint32_t now : {c.gpiRx,c.release-1,c.release,c.report})
        {
            RidLocationAgeOperands op;
            const auto a=plain.snapshot(now), b=observed.snapshot(now,&op);
            CHECK(sameGuard(a,b)); s.sample(now);
            auto coordinated=a;coordinated.utcGenerationAvailable=true;coordinated.utcGeneration=s.adapter.locationClockGeneration();
            CHECK(sameGuard(coordinated,s.guard));
            CHECK(op.original.available && op.original.bootDifferenceMs == -500);
            CHECK(op.original.receptionDifferenceMs == int64_t(c.gpiRx-c.sysRx));
            CHECK(op.original.inferredLagMs == c.lag && op.original.rawEstimateMs == int64_t(now)-c.release);
            CHECK(op.firstReceivedMs == c.gpiRx && op.observation == input.observation);
            CHECK(s.trace.latestGuard().event.observation == input.observation);
            CHECK(s.trace.latestGuard().event.clockAvailable);
            CHECK(s.trace.latestGuard().reason == (now<c.release ? Reason::TEMPORARY_NEGATIVE_ESTIMATE : Reason::NONE));
            CHECK(a.gpiSuppressed == (now<c.release));
        }
        CHECK(s.guard.timestampAgeEstimateMs == 69 && s.trace.truncated() == 0);
        s.pos(c.report+1,c.boot+500); s.sample(c.report+1);
        CHECK(s.adapter.locationApplicability().receivedMs == c.gpiRx);
        CHECK(s.trace.latestGuard().event.observation == input.observation && s.operands.firstReceivedMs == c.gpiRx);
        CHECK(s.guard.receiveAgeMs == c.report+1-c.gpiRx);
    }
    std::puts("PASS L4 A/B/C/E/G: exact -23/-14 release ticks, signed operands, full event attribution, duplicate age and identical observed/unobserved guards");
}

#if RID_LOCATION_L4_DIAGNOSTIC
void oldActiveNewBlocked(bool print=false)
{
    // Deliberately omit the new L4-B context: without independent selected
    // evidence the compatibility API must retain its conservative STOP. The
    // production four-argument path is covered by location_l4b_tests.cpp.
    Source s; const uint32_t boot=17732364;
    s.timeAt(32431,boot-2000,UTC-2000000); s.timeAt(33431,boot-1000,UTC-1000000); s.timeAt(34431,boot,UTC);
    s.pos(34900,boot+450); s.sample(34900);
    const auto old=s.trace.latestGuard().event;
    FakeGap gap; RidBleBroadcaster b(gap,identity()); CHECK(b.setLocationDiagnostics(&s.trace)); CHECK(b.begin(34900));
    auto update=[&](uint32_t now){s.sample(now);gap.now=now;b.update(now,s.state,s.guard);};
    update(34900); update(34901); update(34902);
    CHECK(s.trace.activeSelection().event.observation == old.observation);
    s.pos(34908,boot+500); update(34908);
    const auto& r=s.trace.lastBle();
    CHECK(r.event==Event::STOP_REQUEST && gap.calls.back()=='S');
    CHECK(r.selected.event.observation==old.observation && r.latest.observation!=old.observation);
    CHECK(r.latestReason==Reason::TEMPORARY_NEGATIVE_ESTIMATE && !r.utcQuarantine);
    CHECK(r.ownFresh==RidLocationL4Check::YES && r.ownAgeMs==8);
    CHECK(r.ownTiming==RidLocationL4Check::YES && r.ownTimestampAgeMs==27);
    CHECK(r.ownOriginalEstimateAvailable && r.ownOriginalEstimateMs==27 && r.ownLiveEstimateAvailable && r.ownLiveEstimateMs==27);
    CHECK(r.sourceInvalidated==RidLocationL4Check::NO);
    CHECK(r.utcEpochMatch==RidLocationL4Check::YES && r.sourceSessionMatch==RidLocationL4Check::YES);
    CHECK((r.stopMask & L4_STOP_LATEST_GUARD)!=0 && (r.stopMask & L4_STOP_OWN_RX_EXPIRED)==0);
    CHECK((r.revocationMask & L4_STOP_LATEST_TIMESTAMP)!=0 && (r.revocationMask & L4_STOP_UTC_GENERATION)==0);
    CHECK(s.trace.publication(1).requested==1 && s.trace.publication(1).started==1);
    CHECK(s.trace.truncated()==0);
    if(print)
    {
        CHECK(s.trace.beginReport(35000));char chunk[128];
        CHECK(!s.trace.nextReportChunk(chunk,95)); // Backpressure cannot consume a record.
        while(s.trace.nextReportChunk(chunk,sizeof(chunk))) {CHECK(std::strlen(chunk)<sizeof(chunk));std::printf("%s",chunk);}
        CHECK(!s.trace.reporting());
    }
    std::puts("PASS L4 D/K compatibility: missing L4-B selection context remains fail-closed; original event/STOP attribution retained");
}
void frozenCallbacks()
{
    Source s;s.ready(); FakeGap gap;RidBleBroadcaster b(gap,identity());
    CHECK(b.setLocationDiagnostics(&s.trace));CHECK(b.begin(3200));
    auto update=[&](uint32_t now){s.sample(now);gap.now=now;b.update(now,s.state,s.guard);};
    update(3200);const auto a=s.trace.pendingSelection();
    s.pos(3201,3201);update(3201);const auto pending=s.trace.pendingSelection();
    CHECK(s.trace.configuredSelection().event.observation==a.event.observation);
    CHECK(pending.event.observation!=a.event.observation);
    s.pos(3202,3202);update(3202);
    const auto ack=s.trace.lastBle();
    CHECK(ack.event==Event::STARTED && ack.completionAvailable && ack.completedMs==3201 && ack.startRequestedMs==3201);
    CHECK(ack.selected.event.observation==pending.event.observation);
    CHECK(ack.latest.observation!=ack.selected.event.observation);
    CHECK(s.trace.activeSelection().event.observation==pending.event.observation);
    CHECK(s.trace.activeSelection().event.firstReceivedMs==3201 && s.trace.activeSelection().event.anchorReceivedMs==3000);
    CHECK(s.trace.truncated()==0);
    std::puts("PASS L4 H/I/J: CONFIGURED retains its request event; STARTED retains its START event despite newer equal-byte telemetry");
}
#endif

void classificationsAndOverflow()
{
    Source s;s.ready();
    s.timeAt(3210,4000,UTC+63000000);s.pos(3211,4500);s.sample(3211);
    CHECK(s.operands.original.rawEstimateMs<0 && s.trace.latestGuard().reason==Reason::UTC_QUARANTINE);
    Source stale;stale.ready();stale.sample(4200);CHECK(stale.trace.latestGuard().reason==Reason::STALE_GPI);
    Source missing;missing.pos(0,0);missing.sample(0);CHECK(missing.trace.latestGuard().reason==Reason::INVALID_OR_MISSING_TIMESTAMP);
    Source conflict;conflict.ready();conflict.positionAt(3210,3200,100000001);conflict.captureInput();conflict.sample(3210);
    CHECK(conflict.trace.latestGuard().reason==Reason::UNKNOWN); // Payload conflict is not proof of a clock failure.
    Source invalid;invalid.ready();invalid.positionAt(3201,3201,910000000);invalid.captureInput();invalid.sample(3201);
    CHECK(invalid.guard.timestampStale && invalid.guard.receiveAgeMs==1 && !invalid.operands.staleObserved);
    CHECK(invalid.trace.latestGuard().reason==Reason::UNKNOWN); // Forced invalidation is not proof the old event aged out.
    Source foreign;foreign.ready();mavlink_global_position_int_t v={};v.time_boot_ms=3201;
    mavlink_message_t msg;mavlink_msg_global_position_int_encode(2,1,&msg,&v);
    foreign.adapter.handleMessage(msg,3201);foreign.monitor.observePosition(foreign.adapter.locationApplicability());foreign.sample(3201);
    CHECK(foreign.trace.latestGuard().reason==Reason::SOURCE_OR_GENERATION_MISMATCH);
    RidLocationAgeMonitor domain; domain.observeSystemTime(1000,1000);domain.observePosition(1000,1000);
    domain.observeSystemTime(10,1001);RidLocationAgeOperands op;auto guard=domain.snapshot(1001,&op);
    RidLocationL4Diagnostics trace;RidUtcEvidenceInfo utc;trace.context(0,0,false,true,utc);trace.guard(1001,guard,op);
    CHECK(trace.latestGuard().reason==Reason::CLOCK_DOMAIN_AMBIGUITY);
    for(unsigned i=0;i<RidLocationL4Diagnostics::TRACE_CAPACITY+7;++i)
        trace.ble(Event::ERROR,"FAULT",1,0,0,i,guard);
    CHECK(trace.buffered()==RidLocationL4Diagnostics::TRACE_CAPACITY && trace.dropped()>=7);
    CHECK(trace.beginReport(5000));CHECK(!trace.beginReport(5001));
    char line[RidLocationL4Diagnostics::LINE_SIZE];unsigned lines=0;bool drops=false;
    while(trace.nextReportLine(line,sizeof(line)))
    {++lines;if(std::strstr(line,"complete=NO")&&std::strstr(line,"dropped="))drops=true;}
    CHECK(drops && lines<=RidLocationL4Diagnostics::TRACE_CAPACITY+5 && !trace.reporting());
    CHECK(trace.buffered()==0);
    std::puts("PASS L4 F/N: quarantine priority, stale/missing/source/domain/UNKNOWN reasons, bounded trace and explicit overflow reporting");
}

class TimedGap:public FakeGap
{
public:
    std::vector<uint32_t> times;
    std::vector<unsigned> types;
    bool poll(RidBleTransportEvent& e) override
    {
        const bool got=FakeGap::poll(e);
        if(got&&e.type==RidBleEventType::STARTED){times.push_back(e.completedMs);types.push_back(data[6]>>4);}
        return got;
    }
};
uint64_t mix(uint64_t hash,uint8_t value){return (hash^value)*UINT64_C(1099511628211);}
uint64_t control(bool verify)
{
    Source s;s.ready();TimedGap plain,traced;
    RidBleBroadcaster a(plain,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    RidBleBroadcaster b(traced,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
#if RID_LOCATION_L4_DIAGNOSTIC
    CHECK(b.setLocationDiagnostics(&s.trace));
#endif
    CHECK(a.begin(3200)&&b.begin(3200));
    for(uint32_t now=3200;now<10500;now+=10)
    {
        if(now%1000==0){s.timeAt(now,now,UTC+uint64_t(now)*1000+(now>=6000?60000000:0));s.heartbeat(now,true);s.extended(now,true);}
        if(now%500==0)s.pos(now,now);
        s.sample(now);plain.now=traced.now=now;
        a.update(now,s.state,s.guard);b.update(now,s.state,s.guard);
        CHECK(plain.calls==traced.calls && plain.configs==traced.configs && plain.starts==traced.starts);
        CHECK(a.healthy()==b.healthy() && a.diagnostics(now).successfulUpdates==b.diagnostics(now).successfulUpdates);
        CHECK(a.diagnostics(now).counter==b.diagnostics(now).counter);
    }
    uint64_t hash=UINT64_C(1469598103934665603);
    for(char c:traced.calls)hash=mix(hash,uint8_t(c));
    for(const auto& frame:traced.configs)for(uint8_t c:frame)hash=mix(hash,c);
    for(const auto& frame:traced.starts){CHECK(frame[6]==0x02||frame[6]==0x12||frame[6]==0x52);for(uint8_t c:frame)hash=mix(hash,c);}
#if RID_LOCATION_L4_DIAGNOSTIC
    if(verify)
    {
        bool seen[3]={};uint32_t previous[3]={},lastGap[3]={};uint64_t counts[3]={};
        for(size_t i=0;i<traced.times.size();++i)
        {unsigned t=traced.types[i]==5?2:traced.types[i];CHECK(t<3);if(t>=3)continue;
         if(seen[t])lastGap[t]=traced.times[i]-previous[t];
         seen[t]=true;previous[t]=traced.times[i];++counts[t];}
        for(unsigned i=0;i<3;++i)
        {const auto& p=s.trace.publication(i);CHECK(seen[i]&&p.started==counts[i]&&p.lastStartedMs==previous[i]&&p.gapMs==lastGap[i]);CHECK(p.requested>=p.started);}
        const auto& location=s.trace.publication(1);
        CHECK(location.bothKnown>0&&location.anyUnknown>0&&location.bothKnown+location.anyUnknown==location.started);
        CHECK(s.trace.truncated()==0);
        std::puts("PASS L4 L/M/O/P: separate actual STARTED intervals, requested counts, known/Unknown Location, unchanged frames/rotation/counters/actions, no System AD");
    }
#else
    (void)verify;
#endif
    return hash;
}
}

int main(int argc,char** argv)
{
#if RID_LOCATION_L4_DIAGNOSTIC
    if(argc==2&&std::strcmp(argv[1],"--example")==0){l4::oldActiveNewBlocked(true);return failures?1:0;}
#endif
    if(argc==2&&std::strcmp(argv[1],"--control")==0)
    {std::printf("CONTROL %llu failures=%u\n",static_cast<unsigned long long>(l4::control(false)),failures);return failures?1:0;}
    l4::measuredCases();l4::classificationsAndOverflow();
#if RID_LOCATION_L4_DIAGNOSTIC
    l4::oldActiveNewBlocked();l4::frozenCallbacks();
#endif
    l4::control(true);
    std::printf("Location L4 diagnostics: %u assertions, %u parsed MAVLink frames, %u failures; object=%u bytes\n",assertions,frames,failures,unsigned(sizeof(RidLocationL4Diagnostics)));
    return failures?1:0;
}
