// Uses the real parser, preparation, pairing and GAP scheduler fixtures.
#define main existing_pairing_regression_entry
#include "system_pairing_tests.cpp"
#undef main
#include "RidSystemBleProvider.h"
#include <functional>

#ifdef RID_SYSTEM_BLE_SCHEDULER_FIXTURES_ONLY
namespace { // Imported fixtures stay in the same TU as the anonymous parser fixture.
#endif
namespace scheduler_tests
{
struct Publication { uint32_t at; Frame frame; };
class Gap : public RidBleTransport
{
public:
    struct Pending { RidBleTransportEvent event; uint32_t requested; };
    uint32_t now=0, delayMs=10;
    uint32_t publicationNowMs() const override { return now; }
    int stalled=-1;
    bool active=false, completionAvailable=true;
    Frame data{};
    std::deque<Pending> pending;
    std::vector<Publication> starts;
    std::vector<Frame> configs;
    std::vector<std::pair<uint32_t,char>> calls;
    std::function<void(RidBleEventType)> beforeDelivery;
    int32_t begin() override { return 0; }
    int32_t configure(const uint8_t* p,size_t n) override
    {
        CHECK(!active&&n==31);std::memcpy(data.data(),p,31);configs.push_back(data);
        request(RidBleEventType::CONFIGURED,'C');return 0;
    }
    int32_t start() override { CHECK(!active);request(RidBleEventType::STARTED,'A');return 0; }
    int32_t stop() override { request(RidBleEventType::STOPPED,'S');return 0; }
    void request(RidBleEventType type,char call)
    { calls.push_back({now,call});pending.push_back({{type,0,now+delayMs,completionAvailable},now}); }
    bool poll(RidBleTransportEvent& out) override
    {
        if(pending.empty()||static_cast<int>(pending.front().event.type)==stalled||
            static_cast<uint32_t>(now-pending.front().requested)<delayMs)return false;
        out=pending.front().event;pending.pop_front();
        if(beforeDelivery)beforeDelivery(out.type);
        if(out.type==RidBleEventType::STARTED){active=true;starts.push_back({out.completedMs,data});}
        if(out.type==RidBleEventType::STOPPED)active=false;
        return true;
    }
};
RidBleLocationContext locationContext(Fixture& f)
{
    RidBleLocationContext c;c.available=true;c.location=f.adapter.locationApplicability();
    c.continuity=f.pairing.applicabilityContext();c.ageMonitor=&f.monitor;
    c.utcQuarantined=f.adapter.locationUtcQuarantinedForDiagnostics();return c;
}
RidSystemBleContext systemContext(const Fixture& f)
{
    RidSystemBleContext c;c.utcGenerationAvailable=true;c.utcGeneration=f.adapter.locationClockGeneration();
    c.utcQuarantined=f.adapter.locationUtcQuarantinedForDiagnostics();
    c.sourceGenerationAvailable=f.adapter.locationApplicability().observed;
    c.sourceGeneration=f.adapter.locationApplicability().sourceGeneration;return c;
}
void telemetry(Fixture& f,uint32_t now,uint32_t positionEveryMs=100)
{
    if(now%1000==0){f.time(now);f.heartbeat(now,true);f.extended(now,true);f.gps(now);}
    if(now%positionEveryMs==0)f.position(now);
    f.tick(now);
}
uint64_t fingerprint(const Gap& gap)
{
    uint64_t h=UINT64_C(1469598103934665603);
    const auto byte=[&](uint8_t x){h=(h^x)*UINT64_C(1099511628211);};
    const auto number=[&](uint32_t x){for(unsigned i=0;i<4;++i)byte(static_cast<uint8_t>(x>>(8*i)));};
    for(const auto& c:gap.calls){number(c.first);byte(c.second);}
    for(const auto& f:gap.configs)for(uint8_t x:f)byte(x);
    for(const auto& p:gap.starts){number(p.at);for(uint8_t x:p.frame)byte(x);}
    return h;
}
void baseline()
{
    for(uint32_t delay:{10U,30U})
    {
        Fixture f;f.flight();Gap gap;gap.delayMs=delay;
        RidSystemBleProvider off(f.pairing);
        RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
        CHECK(b.setLocationObserver(&f.pairing));CHECK(b.setSystemProvider(&off));CHECK(b.begin(3300));
        for(uint32_t now=3300;now<23300;now+=10)
        {telemetry(f,now);gap.now=now;auto c=locationContext(f);auto s=systemContext(f);b.update(now,f.state,f.guard,&c,&s);}
        CHECK(b.healthy());
        const unsigned expected[]={1,0,1,5};
        for(size_t i=0;i<gap.starts.size();++i)CHECK((gap.starts[i].frame[6]>>4)==expected[i%4]);
        CHECK(fingerprint(gap)==(delay==10?UINT64_C(2935099012226779302):UINT64_C(14467966543546394411)));
        std::printf("PRE_B2_CONTROL delay=%u hash=%llu starts=%u\n",delay,
            static_cast<unsigned long long>(fingerprint(gap)),static_cast<unsigned>(gap.starts.size()));
    }
}

std::vector<RidBleDiagnostic> reports;
void report(const RidBleDiagnostic& d){reports.push_back(d);}
RidSystemTxPolicy strictTx(){RidSystemTxPolicy p;p.mode=RidSystemTxMode::STRICT;return p;}

// The only extra permission is here, in a test translation unit. Real B1
// eligibility, immutable tokens, expiry and quarantine still run unchanged.
// This does NOT claim verified UTC or resolved physical measurement age.
class MockSource : public RidSystemBleSource
{
public:
    RidSystemBleProvider real;
    bool allow=true, contradictory=false, alien=false;
    unsigned contractFault=0;
    unsigned selects=0, evaluations=0;
    mutable RidSystemLocationCandidate alias;
    std::vector<RidSystemLocationCandidate> selections;
    explicit MockSource(RidSystemLocationPairing& p):real(p,strictTx()){}
    bool schedulingEnabled()const override{return real.schedulingEnabled();}
    RidSystemBleEvaluation grant(RidSystemBleEvaluation e)
    {
        if(allow&&e.pairingEligible&&e.frozenAvailable)
        {e.transmissionAuthorized=true;e.reason=RidSystemBleReason::AUTHORIZED;}
        if(contradictory)e.selection+=1;
        if(contractFault==1)++e.handle;
        if(contractFault==2)e.frozenAvailable=false;
        if(contractFault==3)e.pairingEligible=false;
        if(contractFault==4)e.mode=RidSystemTxMode::OFF;
        if(contractFault==5)e.reason=RidSystemBleReason::NO_SELECTION;
        return e;
    }
    RidSystemBleEvaluation select(const RidSystemBleContext& c,uint32_t now,RidSystemBleToken& t) override
    {
        ++selects;auto e=grant(real.select(c,now,t));const auto* p=real.candidate(t);
        if(e.transmissionAuthorized&&p)selections.push_back(*p);
        return e;
    }
    RidSystemBleEvaluation evaluate(const RidSystemBleToken& t,const RidSystemBleContext& c,uint32_t now) override
    {++evaluations;return grant(real.evaluate(t,c,now));}
    const RidSystemLocationCandidate* candidate(const RidSystemBleToken& t)const override
    {
        if(contractFault==6)return nullptr;
        const auto* p=real.candidate(t);
        if(contractFault==7&&p){alias=*p;alias.systemPacket[0]=0x12;return &alias;}
        return alien?&alias:p;
    }
};
class CountingObserver : public RidBleLocationObserver
{
public:
    RidSystemLocationPairing& pairing;
    unsigned startedCalls=0;
    explicit CountingObserver(RidSystemLocationPairing& p):pairing(p){}
    void locationPrepared(uint64_t s,uint32_t now,const DroneStateV1& state,const RidLocationAgeInfo& age,const uint8_t* p,size_t n)override
    {pairing.locationPrepared(s,now,state,age,p,n);}
    void locationStarting(uint64_t s,uint32_t now)override{pairing.locationStarting(s,now);}
    void locationStarted(uint64_t s,uint32_t done,bool valid,uint32_t now)override
    {++startedCalls;pairing.locationStarted(s,done,valid,now);}
    void locationAborted(uint64_t s,uint32_t now)override{pairing.locationAborted(s,now);}
};
struct Rig
{
    Fixture f;
    Gap gap;
    MockSource source;
    CountingObserver observer;
    RidBleBroadcaster b;
    uint32_t now=3290;
    uint32_t positionEveryMs=100;
    unsigned contextFault=0;
#if RID_LOCATION_L4_DIAGNOSTIC
    RidLocationL4Diagnostics diagnostic;
#endif
    Rig(uint32_t delay=10,bool basic=true,bool operatorId=true):source(f.pairing),observer(f.pairing),
        b(gap,basic?identity():RidBasicIdV1(),RidOperatorIdType::OPERATOR_ID,operatorId?"VN.OP2026840001":"",report)
    {
        reports.clear();f.flight();gap.delayMs=delay;
        CHECK(b.setLocationObserver(&observer));CHECK(b.setSystemTestSource(&source));
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(b.setLocationDiagnostics(&diagnostic));
#endif
        CHECK(b.begin(3300));
    }
    void step(uint32_t at,bool fresh=true)
    {
        now=at;if(fresh)telemetry(f,now,positionEveryMs);else f.tick(now);
        gap.now=now;auto l=locationContext(f);auto c=systemContext(f);
        if(contextFault==1)c.utcQuarantined=true;
        if(contextFault==2)++c.utcGeneration;
        if(contextFault==3)c.utcGenerationAvailable=false;
        if(contextFault==4)++c.sourceGeneration;
        if(contextFault==5)c.sourceGenerationAvailable=false;
        b.update(now,f.state,f.guard,&l,contextFault==6?nullptr:&c);
        source.real.update(c,now); // Same independent retirement pass as main.
    }
    void next(){step(now+10);}
    void untilCall(char call)
    {
        for(unsigned i=0;i<1500;++i)
        {
            next();if(!gap.calls.empty()&&gap.calls.back().second==call&&gap.data[6]==0x42)return;
        }
        CHECK(false);
    }
};
unsigned acceptedSystems()
{
    unsigned n=0;for(const auto& d:reports)if(d.kind==RidBleDiagnosticKind::ADVERTISING&&d.messageType==RidBleMessageType::SYSTEM)++n;
    return n;
}
void noSystemFrames(const Gap& gap)
{for(const auto& p:gap.starts)CHECK(p.frame[6]!=0x42);for(const auto& p:gap.configs)CHECK(p[6]!=0x42);}
void productionDenial()
{
    for(unsigned mode=0;mode<2;++mode)
    {
        Fixture f;f.flight();Gap gap;RidSystemTxPolicy p;p.mode=static_cast<RidSystemTxMode>(mode);
        RidSystemBleProvider provider(f.pairing,p);
        RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
        b.setLocationObserver(&f.pairing);CHECK(b.setSystemProvider(&provider));CHECK(b.begin(3300));
        for(uint32_t now=3300;now<23300;now+=10)
        {
            telemetry(f,now);gap.now=now;auto l=locationContext(f);auto c=systemContext(f);
            b.update(now,f.state,f.guard,&l,&c);
            provider.update(c,now);
            CHECK(!provider.diagnostics().transmissionAuthorized);
        }
        noSystemFrames(gap);CHECK(fingerprint(gap)==UINT64_C(2935099012226779302));
        CHECK(!b.setSystemProvider(nullptr));
    }
    std::puts("PASS A-D/T: default OFF and actual STRICT retain pre-B2 trace; real LAB preparation/pairing never grant TX");
}
void rotationTimingAndCounters()
{
    for(uint32_t delay:{0U,10U,30U})
    {
        Rig r(delay);
        const uint32_t end=delay==10?603300:63300;
        for(uint32_t at=3300;at<end;at+=10)r.step(at);
        CHECK(r.b.healthy());unsigned counts[6]={};bool seen[6]={};uint32_t last[6]={},gaps[6]={};
        const unsigned rotation[]={1,0,1,5,1,4};
        for(size_t i=0;i<r.gap.starts.size();++i)
        {
            const auto& pub=r.gap.starts[i];unsigned type=pub.frame[6]>>4;
            CHECK(type==rotation[i%6]);CHECK(pub.frame[5]==static_cast<uint8_t>(counts[type]++));
            CHECK(pub.frame[0]==30&&pub.frame[1]==0x16&&pub.frame[2]==0xfa&&pub.frame[3]==0xff&&pub.frame[4]==0x0d);
            if(seen[type])gaps[type]=std::max(gaps[type],pub.at-last[type]);
            seen[type]=true;last[type]=pub.at;
            if(type==4)
            {
                const auto& original=r.source.selections[counts[4]-1];
                CHECK(std::memcmp(pub.frame.data()+6,original.systemPacket,25)==0);
                CHECK(original.event.valid&&original.handle&&original.selection&&original.sourceGeneration);
                CHECK(original.checkpoint.timestampUtcUs==original.applicabilityUtcUs);
            }
        }
        CHECK(gaps[1]<=1000&&gaps[0]<=3000&&gaps[5]<=3000&&gaps[4]<=3000);
        CHECK(counts[4]>0&&acceptedSystems()==counts[4]);
        CHECK(r.observer.startedCalls==counts[1]); // No System callback can invoke Location commitment.
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(r.diagnostic.publication(0).started==counts[0]);
        CHECK(r.diagnostic.publication(1).started==counts[1]);
        CHECK(r.diagnostic.publication(2).started==counts[5]);
#endif
        if(delay==10)CHECK(counts[4]>256&&counts[0]>256&&counts[5]>256&&counts[1]>768);
        std::printf("TIMING callback=%u Location=%u Basic=%u Operator=%u System=%u starts=%u System_count=%u\n",
            delay,gaps[1],gaps[0],gaps[5],gaps[4],static_cast<unsigned>(r.gap.starts.size()),counts[4]);
    }
    std::puts("PASS E-G/I: exact authorized 31-byte frame, six-slot rotation, independent counters/wrap and measured callback timing");
}
void fallback()
{
    Rig r;r.source.allow=false;
    for(uint32_t at=3300;at<23300;at+=10)r.step(at);
    noSystemFrames(r.gap);CHECK(fingerprint(r.gap)==UINT64_C(2935099012226779302));CHECK(r.source.selects>0);
    r.source.allow=true;r.untilCall('A');r.next();CHECK(acceptedSystems()==1);
    r.source.allow=false;r.next();CHECK(r.gap.calls.back().second=='S');
    const size_t before=r.gap.configs.size();for(unsigned i=0;i<600;++i)r.next();
    for(size_t i=before;i<r.gap.configs.size();++i)CHECK(r.gap.configs[i][6]!=0x42);
    CHECK(r.b.healthy());
    for(unsigned mask=0;mask<4;++mask)
    {
        Rig sparse(10,mask&1,mask&2);
        for(uint32_t at=3300;at<15300;at+=10)sparse.step(at);
        std::vector<unsigned> expected;
        if(mask&1){expected.push_back(1);expected.push_back(0);}
        if(mask&2){expected.push_back(1);expected.push_back(5);}
        expected.push_back(1);expected.push_back(4);
        for(size_t i=0;i<sparse.gap.starts.size();++i)
            CHECK((sparse.gap.starts[i].frame[6]>>4)==expected[i%expected.size()]);
        CHECK(sparse.b.healthy());
    }
    Rig overdue;
    while(overdue.gap.starts.size()<5)overdue.next();
    const uint32_t lastLocation=overdue.gap.starts.back().at;
    while(overdue.gap.calls.back().second!='S')overdue.next();
    overdue.step(lastLocation+800);
    CHECK(overdue.gap.configs.back()[6]==0x12&&overdue.source.selects==0); // Location wins over pending System.
    std::puts("PASS H: unavailable/revoked System has no empty slot or stale replay; static progress resumes");
}
void asynchronousRevocation()
{
    // CONFIGURING and STARTING cannot be cancelled. Wait for completion, then
    // skip START or immediately STOP respectively. Recovery cannot revive it.
    for(unsigned phase=0;phase<2;++phase)
    {
        Rig r;r.untilCall(phase==0?'C':'A');
        r.gap.stalled=static_cast<int>(phase==0?RidBleEventType::CONFIGURED:RidBleEventType::STARTED);
        r.contextFault=1;r.next();CHECK(r.b.diagnostics(r.now).systemRevoked);
        r.contextFault=0;for(unsigned i=0;i<5;++i)r.next();
        CHECK(acceptedSystems()==0);r.gap.stalled=-1;r.next();
        CHECK(acceptedSystems()==0);
        if(phase==1)CHECK(r.gap.calls.back().second=='S');
        for(unsigned i=0;i<100;++i)r.next();
        CHECK(r.b.healthy());
    }
    // Fault appearing only when CONFIGURED is delivered: READY_TO_START check.
    {
        Rig r;r.untilCall('C');r.gap.beforeDelivery=[&](RidBleEventType t){if(t==RidBleEventType::CONFIGURED)r.source.allow=false;};
        r.next();CHECK(acceptedSystems()==0);
        for(const auto& p:r.gap.starts)CHECK(p.frame[6]!=0x42);
    }
    // Fault appearing after the STARTING precheck but before handling STARTED.
    {
        Rig r;r.untilCall('A');r.gap.beforeDelivery=[&](RidBleEventType t){if(t==RidBleEventType::STARTED)r.source.allow=false;};
        r.next();CHECK(acceptedSystems()==0&&r.gap.calls.back().second=='S');
        CHECK(r.b.diagnostics(r.now).systemRevoked);
    }
    // Natural original-event expiry despite continued fresh, newer telemetry.
    for(unsigned phase=0;phase<2;++phase)
    {
        Rig r;r.untilCall(phase==0?'C':'A');CHECK(!r.source.selections.empty());
        const uint32_t expiry=r.source.selections.back().event.firstReceivedMs+1000;
        CHECK(expiry-r.now<RidBleBroadcaster::GAP_OPERATION_TIMEOUT_MS);
        r.step(expiry);CHECK(acceptedSystems()==0);
        if(phase==1)CHECK(r.gap.calls.back().second=='S');
        for(unsigned i=0;i<40;++i)r.next();
        CHECK(r.b.healthy());
    }
    // Active authorization expiry stops before the normal 250-ms dwell.
    {
        Rig r;r.untilCall('A');r.next();CHECK(acceptedSystems()==1);const uint32_t start=r.now;
        r.source.allow=false;r.next();CHECK(r.now-start<250&&r.gap.calls.back().second=='S');
        r.gap.stalled=static_cast<int>(RidBleEventType::STOPPED);r.source.allow=true;r.next();
        CHECK(r.b.diagnostics(r.now).systemRevoked&&acceptedSystems()==1); // Revocation stays latched.
    }
    {
        Rig r;r.untilCall('A');r.next();while(r.gap.calls.back().second!='S')r.next();
        r.gap.stalled=static_cast<int>(RidBleEventType::STOPPED);
        const unsigned checked=r.source.evaluations;r.next();CHECK(r.source.evaluations>checked); // Still-eligible STOPPING.
        r.contextFault=2;r.next();CHECK(r.b.diagnostics(r.now).systemRevoked);
        r.contextFault=0;r.next();CHECK(r.b.diagnostics(r.now).systemRevoked&&acceptedSystems()==1);
    }
    std::puts("PASS J-M: CONFIGURING/READY/STARTING/STARTED/ADVERTISING/STOPPING rechecks, expiry, delayed recovery and earliest-safe STOP");
}
void faultsAndIdentity()
{
    for(unsigned fault=1;fault<=6;++fault)
    {
        Rig r;r.untilCall('A');r.contextFault=fault;r.next();
        CHECK(acceptedSystems()==0&&r.gap.calls.back().second=='S');r.contextFault=0;r.next();
    }
    for(unsigned fault=0;fault<6;++fault)
    {
        Rig r;r.untilCall('A');const uint32_t at=r.now+10;
        if(fault==0)r.f.timeAt(at,at,UTC+uint64_t(at)*1000+60000000);
        if(fault==1)r.f.timeAt(at,at,0);
        if(fault==2)r.f.timeAt(at,1,UTC+uint64_t(at)*1000);
        if(fault==3)r.f.pairing.observeContext(2,1,r.f.tracker,r.f.adapter.utcEvidence(at),at);
        if(fault==4){RidTakeoffSnapshot empty;r.f.pairing.observeContext(1,1,empty,r.f.adapter.utcEvidence(at),at);}
        if(fault==5){r.f.timeAt(at,UINT32_MAX-5,UTC+uint64_t(at)*1000);r.f.timeAt(at+1,2,UTC+uint64_t(at+1)*1000);}
        r.step(at+(fault==5?1:0),false);CHECK(acceptedSystems()==0&&r.gap.calls.back().second=='S');
    }
    // Actual new GPI identity, identical whole-second System bytes, no matching
    // Location STARTED. Deliberately contradictory mock evidence must not bind.
    {
        Rig r;r.untilCall('C');const auto original=r.source.selections.back();
        r.f.position(r.now+10);r.f.tick(r.now+10);
        r.source.alias=original;r.source.alias.event=r.f.pairing.observedEvent();r.source.alien=true;
        CHECK(r.source.alias.event!=original.event);
        CHECK(std::memcmp(r.source.alias.systemPacket,original.systemPacket,25)==0);
        r.next();CHECK(acceptedSystems()==0);
    }
    {
        Rig r;r.untilCall('C');r.source.contradictory=true;r.next();CHECK(acceptedSystems()==0);
    }
    for(unsigned fault=1;fault<=7;++fault)
    {
        Rig r;r.source.contractFault=fault;
        for(uint32_t at=3300;at<15300;at+=10)r.step(at);
        noSystemFrames(r.gap);CHECK(r.b.healthy()); // Includes malformed System header and contradictory OFF authorization.
    }
    // A later separately committed Location with a new provider token retires
    // the selected old token, even when encoded System bytes are identical.
    {
        Rig r;r.untilCall('C');const auto original=r.source.selections.back();const uint32_t at=r.now+10;
        r.f.position(at);const auto h=r.f.capture(100,at);CHECK(h&&h!=original.handle);
        eligible(r.f.commit(100,h,at));RidSystemBleToken other;auto c=systemContext(r.f);
        r.source.real.acquire(h,c,at,other);
        r.step(at,false);CHECK(acceptedSystems()==0);
    }
    std::puts("PASS N-P/R: quarantine, UTC/source generations, missing evidence, invalid UTC, reboot, source/lifecycle faults and equal-byte event substitution fail closed");
}
void callbackFailuresAndLimits()
{
    for(unsigned fault=0;fault<3;++fault)
    {
        Rig r;r.untilCall('A');CHECK(!r.gap.pending.empty());
        if(fault==0)r.gap.pending.front().event.timeAvailable=false;
        if(fault==1)r.gap.pending.front().event.completedMs=r.now+11; // Callback processed at now+10.
        if(fault==2)r.gap.pending.front().event.completedMs=r.now-1;
        r.next();CHECK(acceptedSystems()==0&&r.gap.calls.back().second=='S');
    }
    // Duplicate STARTED is still a transport fault and cannot commit Location.
    {
        Rig r;r.untilCall('A');r.next();CHECK(acceptedSystems()==1);
        const auto before=r.f.pairing.diagnostics();
        r.gap.pending.push_front({{RidBleEventType::STARTED,0,r.now,true},r.now-10});r.next();
        CHECK(!r.b.healthy()&&acceptedSystems()==1);
        CHECK(r.f.pairing.lastAckFailure().count==0); // System never called Location STARTED.
        CHECK(before.locationCommitted);
    }
    for(int stalled=0;stalled<3;++stalled)
    {
        Rig r;r.untilCall(stalled==0?'C':'A');if(stalled==2){r.next();while(r.gap.calls.back().second!='S')r.next();}
        const uint32_t request=r.now;r.gap.stalled=stalled;
        for(unsigned i=0;i<120&&r.b.healthy();++i)r.next();
        CHECK(!r.b.healthy());bool timeout=false;
        for(const auto& d:reports)if(d.kind==RidBleDiagnosticKind::ERROR&&d.status==RidBleBroadcaster::OPERATION_TIMEOUT)timeout=true;
        CHECK(timeout);const uint32_t faultAt=r.now;r.gap.stalled=-1;const unsigned before=acceptedSystems();for(unsigned i=0;i<10;++i)r.next();
        CHECK(acceptedSystems()==before&&!r.b.healthy());
        uint32_t lastLocation=0;for(const auto& p:r.gap.starts)if(p.frame[6]==0x12)lastLocation=p.at;
        CHECK(faultAt-lastLocation>1000);
        std::printf("STALL type=%d request=%u fault=%u Location_age_at_fault=%u; transport timeout exceeds Location deadline\n",stalled,request,faultAt,faultAt-lastLocation);
    }
    for(uint32_t delay:{100U,200U})
    {
        Rig r(delay);r.positionEveryMs=500;for(uint32_t at=3300;at<15300;at+=10)r.step(at);
        uint32_t maximum=0,last=0;bool seen=false;for(const auto& p:r.gap.starts)if(p.frame[6]==0x12)
        {if(seen)maximum=std::max(maximum,p.at-last);seen=true;last=p.at;}
        bool timeout=false,deadline=false;for(const auto& d:reports)
        {if(d.kind==RidBleDiagnosticKind::ERROR)timeout=true;if(d.kind==RidBleDiagnosticKind::DEADLINE_MISSED)deadline=true;}
        CHECK(maximum<=1000||deadline||timeout);
        std::printf("LATENCY callback=%u max_Location=%u healthy=%s deadline_report=%s timeout=%s\n",
            delay,maximum,r.b.healthy()?"YES":"NO",deadline?"YES":"NO",timeout?"YES":"NO");
    }
    std::puts("PASS Q/async limits: System never commits Location; malformed/duplicate/stalled callbacks stay fail-closed; latency limits reported");
}
}
#ifdef RID_SYSTEM_BLE_SCHEDULER_FIXTURES_ONLY
}
#endif
#ifdef RID_SYSTEM_BLE_SCHEDULER_FIXTURES_ONLY
int existing_scheduler_regression_entry()
#else
int main()
#endif
{
    scheduler_tests::baseline();
    scheduler_tests::productionDenial();scheduler_tests::rotationTimingAndCounters();scheduler_tests::fallback();
    scheduler_tests::asynchronousRevocation();scheduler_tests::faultsAndIdentity();scheduler_tests::callbackFailuresAndLimits();
    std::printf("System scheduler: %u assertions, %u parsed MAVLink frames, %u failures\n",assertions,frames,failures);
    return failures?1:0;
}
