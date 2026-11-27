// Real production authorization only: no host MockSource or injection API.
#define main existing_pairing_regression_entry
#include "system_pairing_tests.cpp"
#undef main
#include "RidSystemConfig.h"
#include <functional>

#ifdef RID_SYSTEM_LAB_TX_FIXTURES_ONLY
namespace {
#endif
namespace lab_tx_tests
{
constexpr bool ENABLED=RID_SYSTEM_BLE_TX_MODE==2;
using ReasonTx=RidSystemBleReason;
RidSystemTxPolicy labTx(){RidSystemTxPolicy p;p.mode=RidSystemTxMode::EXPLICIT_LAB_TX;p.labOptIn=true;return p;}
RidSystemBleContext context(const Fixture& f)
{
    RidSystemBleContext c;c.utcGenerationAvailable=true;c.utcGeneration=f.adapter.locationClockGeneration();
    c.utcQuarantined=f.adapter.locationUtcQuarantinedForDiagnostics();
    c.sourceGenerationAvailable=f.adapter.locationApplicability().observed;
    c.sourceGeneration=f.adapter.locationApplicability().sourceGeneration;return c;
}
RidBleLocationContext locationContext(Fixture& f)
{
    RidBleLocationContext c;c.available=true;c.location=f.adapter.locationApplicability();
    c.continuity=f.pairing.applicabilityContext();c.ageMonitor=&f.monitor;
    c.utcQuarantined=f.adapter.locationUtcQuarantinedForDiagnostics();return c;
}
uint64_t committed(Fixture& f)
{f.flight();const auto h=f.capture();CHECK(h);eligible(f.commit(1,h,3301));return h;}
void noTx(const RidSystemBleEvaluation& e){CHECK(!e.transmissionAuthorized&&!e.laboratoryAuthorizationUsed);}
void labAuthorized(const RidSystemBleEvaluation& e)
{
    CHECK(e.transmissionAuthorized&&e.laboratoryAuthorizationUsed&&e.labOptIn);
    CHECK(e.mode==RidSystemTxMode::EXPLICIT_LAB_TX&&e.reason==ReasonTx::AUTHORIZED);
    CHECK(e.frozenAvailable&&e.pairingEligible&&e.preparationEligible&&e.locationCommitted&&e.handle&&e.selection);
    CHECK(e.preparationPolicy==RidSystemUtcQualityPolicy::EXPLICIT_LAB);
    CHECK(!e.utcSourceExternallyVerified&&!e.bur0030Resolved&&e.sourceQuality==RidUtcSourceQuality::UNVERIFIED);
}
void configurationAndAuthorization()
{
    CHECK(static_cast<unsigned>(RidSystemTxMode::OFF)==0&&static_cast<unsigned>(RidSystemTxMode::STRICT)==1);
    CHECK(static_cast<unsigned>(RidSystemTxMode::EXPLICIT_LAB_TX)==2);
    Fixture factory(RidSystemConfig::preparationPolicy());factory.flight();const auto fh=factory.capture();
    CHECK((fh!=0)==static_cast<bool>(RID_SYSTEM_LAB_POLICY));
    if(!RID_SYSTEM_LAB_POLICY)CHECK(factory.preparation.result().gate.rejection==RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
    Fixture f;f.flight();const auto h=f.capture();CHECK(h);
    RidSystemBleProvider p(f.pairing,RidSystemConfig::transmissionPolicy());RidSystemBleToken token;
    noTx(p.acquire(h,context(f),3300,token));CHECK(!token.available()); // Prepared, not committed.
    eligible(f.commit(1,h,3301));const auto accepted=p.acquire(h,context(f),3301,token);
    CHECK(accepted.pairingEligible&&accepted.frozenAvailable&&token.available());
    if(ENABLED)labAuthorized(accepted);else noTx(accepted);
    CHECK(p.schedulingEnabled()==(RID_SYSTEM_BLE_TX_MODE!=0));
    for(unsigned kind=0;kind<4;++kind)
    {
        RidSystemTxPolicy q;
        if(kind==0)q.mode=RidSystemTxMode::STRICT;
        if(kind==1){q=labTx();q.labOptIn=false;}
        if(kind==2)q.mode=static_cast<RidSystemTxMode>(255);
        if(kind==3)q=labTx(); // Runtime opt-in alone must not unlock a normal build.
        RidSystemBleProvider denied(f.pairing,q);RidSystemBleToken t;
        const auto e=denied.acquire(h,context(f),3301,t);
        if(kind==3&&ENABLED)labAuthorized(e);else noTx(e);
        if(kind==0)CHECK(e.reason==ReasonTx::UTC_SOURCE_UNVERIFIED);
        if(kind==1)CHECK(!denied.schedulingEnabled()&&e.reason==ReasonTx::LAB_OPT_IN_REQUIRED);
    }
    RidSystemBleProvider off(f.pairing);RidSystemBleToken offToken;
    const auto e=off.acquire(h,context(f),3301,offToken);noTx(e);CHECK(e.reason==ReasonTx::TX_OFF);
    std::puts("PASS configuration/authorization: explicit independent build and runtime permissions; OFF/STRICT unchanged; no UTC-quality or BUR0030 claim");
}
void providerFaults()
{
    if(!ENABLED)return;
    for(unsigned fault=0;fault<27;++fault)
    {
        Fixture f;const auto h=committed(f);RidSystemBleProvider p(f.pairing,labTx());RidSystemBleToken t;
        labAuthorized(p.acquire(h,context(f),3301,t));const auto original=*p.candidate(t);auto ctx=context(f);
        if(fault==0)ctx.utcQuarantined=true;
        if(fault==1)++ctx.utcGeneration;
        if(fault==2)ctx.utcGenerationAvailable=false;
        if(fault==3)++ctx.sourceGeneration;
        if(fault==4)ctx.sourceGenerationAvailable=false;
        if(fault==5)f.pairing.locationAborted(1,3302);
        if(fault==6)f.pairing.observeContext(2,1,f.tracker,f.adapter.utcEvidence(3302),3302);
        if(fault==7){RidTakeoffSnapshot empty;f.pairing.observeContext(1,1,empty,f.adapter.utcEvidence(3302),3302);}
        if(fault==8){auto state=f.state;state.positionValid=false;f.pairing.update(f.preparation,state,f.guard,3302);}
        if(fault==9){auto state=f.state;state.locationTimestampValid=false;f.pairing.update(f.preparation,state,f.guard,3302);}
        if(fault==10){auto guard=f.guard;guard.clockAmbiguous=true;f.pairing.update(f.preparation,f.state,guard,3302);}
        if(fault>=11&&fault<=25)
        {
            auto& c=const_cast<RidSystemLocationCandidate&>(*f.pairing.candidate()); // Defensive test corruption only.
            switch(fault)
            {
                case 11:++c.selection;break;case 12:++c.event.observation;break;
                case 13:++c.event.clockGeneration;break;case 14:++c.event.lifecycleGeneration;break;
                case 15:c.checkpoint.timing.gpiReceptionTimeAvailable=false;break;
                case 16:c.checkpoint.timing.systemReceptionTimeAvailable=false;break;
                case 17:++c.checkpoint.timing.gpiReceivedMs;break;
                case 18:++c.locationAnchorUtcUs;break;case 19:++c.applicabilityUtcUs;break;
                case 20:c.systemPacket[2]^=1;break;case 21:c.checkpoint.laboratoryPolicyUsed=false;break;
                case 22:c.checkpoint.timing.originalGpiAvailable=false;break;
                case 23:c.takeoff.positionValid=false;break;case 24:c.checkpoint.timestampValid=false;break;
                case 25:++c.sourceGeneration;break;
            }
        }
        if(fault==26)f.timeAt(3302,3302,UTC+3302000+60000000);
        const auto result=p.evaluate(t,ctx,3303);noTx(result);CHECK(!result.pairingEligible&&p.candidate(t)==nullptr);
        noTx(p.evaluate(t,context(f),3304));RidSystemBleToken again;
        CHECK(p.acquire(h,context(f),3304,again).reason==ReasonTx::RETIRED&&!again.available());
        CHECK(original.handle==h); // Revocation never modifies an earlier value copy.
    }
    // Unknown/mismatched tokens cannot select an existing frozen association.
    Fixture f;const auto h=committed(f);RidSystemBleProvider p(f.pairing,labTx()),other(f.pairing,labTx());
    RidSystemBleToken t,empty;labAuthorized(p.acquire(h,context(f),3301,t));
    noTx(other.evaluate(t,context(f),3301));noTx(p.evaluate(empty,context(f),3301));
    CHECK(!p.acquire(h+99,context(f),3301,empty).transmissionAuthorized);
    labAuthorized(p.evaluate(t,context(f),3301));
    const auto original=*p.candidate(t);f.position(3350);const auto h2=f.capture(2,3350);eligible(f.commit(2,h2,3351));
    CHECK(h2!=h&&f.pairing.candidate()->event!=original.event);
    CHECK(std::memcmp(f.pairing.candidate()->systemPacket,original.systemPacket,25)==0);
    noTx(p.evaluate(t,context(f),3351));CHECK(p.candidate(t)==nullptr);
    labAuthorized(p.acquire(h2,context(f),3351,empty));noTx(p.evaluate(t,context(f),3351));
    // Check malformed evidence BEFORE freezing, not only changes after a freeze.
    for(unsigned fault=0;fault<4;++fault)
    {
        Fixture bad;const auto bh=committed(bad);auto& c=const_cast<RidSystemLocationCandidate&>(*bad.pairing.candidate());
        if(fault==0)c.checkpoint.timing.gpiReceptionTimeAvailable=false;
        if(fault==1)c.checkpoint.timing.originalGpiAvailable=false;
        if(fault==2)c.systemPacket[24]=1;
        if(fault==3)c.checkpoint.laboratoryPolicyUsed=false;
        RidSystemBleProvider denied(bad.pairing,labTx());RidSystemBleToken ticket;
        noTx(denied.acquire(bh,context(bad),3301,ticket));CHECK(!ticket.available());
    }
    Fixture expired;const auto eh=committed(expired);RidSystemBleProvider ep(expired.pairing,labTx());RidSystemBleToken et;
    labAuthorized(ep.acquire(eh,context(expired),3301,et));labAuthorized(ep.evaluate(et,context(expired),4199));
    noTx(ep.evaluate(et,context(expired),4200));expired.position(4201);expired.tick(4201);
    noTx(ep.evaluate(et,context(expired),4201));
    std::puts("PASS provider faults: exact tokens/events/selections/generations, original evidence, canonical payload, quarantine and 999/1000-ms expiry; retirement irreversible");
}

struct Publication{uint32_t at;Frame frame;};
class Gap:public FakeGap
{
public:
    struct Pending{RidBleTransportEvent event;uint32_t requested;};
    Fixture::ProcessingClock& clock;
    uint32_t delayMs=10;int stalled=-1;bool active=false;
    std::deque<Pending> pending;std::vector<Publication> publications;
    std::vector<std::pair<uint32_t,char>> operations;
    std::function<void(RidBleEventType)> beforeDelivery;
    explicit Gap(Fixture::ProcessingClock& c):clock(c){}
    uint32_t publicationNowMs()const override{return clock.publicationNowMs();}
    void request(RidBleEventType t,char op){calls.push_back(op);operations.push_back({now,op});pending.push_back({{t,0,now+delayMs,true},now});}
    int32_t configure(const uint8_t* p,size_t n)override
    {CHECK(!active&&n==31);std::memcpy(data.data(),p,31);configs.push_back(data);request(RidBleEventType::CONFIGURED,'C');return 0;}
    int32_t start()override{CHECK(!active);request(RidBleEventType::STARTED,'A');return 0;}
    int32_t stop()override{request(RidBleEventType::STOPPED,'S');return 0;}
    bool poll(RidBleTransportEvent& e)override
    {
        if(pending.empty()||static_cast<int>(pending.front().event.type)==stalled||uint32_t(now-pending.front().requested)<delayMs)return false;
        e=pending.front().event;pending.pop_front();if(beforeDelivery)beforeDelivery(e.type);
        e.processingTimeAvailable=true;e.processingMs=publicationNowMs();
        if(e.type==RidBleEventType::STARTED){active=true;starts.push_back(data);publications.push_back({e.completedMs,data});}
        if(e.type==RidBleEventType::STOPPED)active=false;
        return true;
    }
};
std::vector<RidBleDiagnostic> reports;
RidBleBroadcaster* reportingBroadcaster=nullptr;
void report(const RidBleDiagnostic& d)
{
    reports.push_back(d);
    if(d.kind!=RidBleDiagnosticKind::ADVERTISING||d.messageType!=RidBleMessageType::SYSTEM)return;
    CHECK(reportingBroadcaster!=nullptr);if(!reportingBroadcaster)return;
    const auto* c=reportingBroadcaster->selectedSystemForDiagnostics();CHECK(c!=nullptr);if(!c)return;
    const auto* bytes=reportingBroadcaster->currentAdvertisingData();
    CHECK(d.payloadLength==31&&bytes[6]==0x42&&c->handle==d.systemHandle&&c->selection==d.systemLocationSelection);
    CHECK(std::memcmp(bytes+6,c->systemPacket,25)==0);
    CHECK(c->applicabilityUtcUs==c->checkpoint.timestampUtcUs&&c->checkpoint.applicabilityEvent==c->event);
    labAuthorized(reportingBroadcaster->systemEvaluation());
}
unsigned acceptedSystems(){unsigned n=0;for(const auto& d:reports)if(d.kind==RidBleDiagnosticKind::ADVERTISING&&d.messageType==RidBleMessageType::SYSTEM)++n;return n;}
struct Rig
{
    Fixture f;Gap gap;RidSystemBleProvider provider;RidBleBroadcaster b;
    uint32_t now=3300,lastTime=3000,lastPosition=3200;unsigned fault=0;
#if RID_LOCATION_L4_DIAGNOSTIC
    RidLocationL4Diagnostics diagnostic;
#endif
    explicit Rig(bool configured=true,uint32_t delay=10,uint32_t origin=3300)
        :f(lab(),true),gap(f.processing),provider(f.pairing,configured?RidSystemConfig::transmissionPolicy():RidSystemTxPolicy()),
         b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001",report)
    {
        reports.clear();reportingBroadcaster=&b;f.flight();
        for(uint32_t t=4000;t<=origin;t+=1000){f.time(t);f.heartbeat(t,true);f.extended(t,true);f.gps(t);f.position(t);f.tick(t);lastTime=lastPosition=t;}
        gap.delayMs=delay;b.setLocationObserver(&f.pairing);CHECK(b.setSystemProvider(&provider));
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(b.setLocationDiagnostics(&diagnostic));
#endif
        CHECK(b.begin(origin));now=origin;
    }
    void step(uint32_t at,bool telemetry=true)
    {
        now=at;f.processing.offsetMs=0;
        if(telemetry&&uint32_t(at-lastTime)>=1000){f.time(at);f.heartbeat(at,true);f.extended(at,true);f.gps(at);lastTime=at;}
        if(telemetry&&uint32_t(at-lastPosition)>=100){f.position(at);lastPosition=at;}
        f.tick(at);gap.now=at;auto l=locationContext(f);auto c=context(f);
        if(fault==1)c.utcQuarantined=true;
        if(fault==2)++c.utcGeneration;
        if(fault==3)++c.sourceGeneration;
        b.update(at,f.state,f.guard,&l,&c);provider.update(c,at);
    }
    void next(){step(now+10);}
    void until(char op){for(unsigned i=0;i<1500;++i){next();if(!gap.calls.empty()&&gap.calls.back()==op&&gap.data[6]==0x42)return;}CHECK(false);}
};
uint64_t fingerprint(const Gap& g)
{
    uint64_t h=UINT64_C(1469598103934665603);const auto byte=[&](uint8_t b){h=(h^b)*UINT64_C(1099511628211);};
    const auto number=[&](uint32_t n){for(unsigned i=0;i<4;++i)byte(static_cast<uint8_t>(n>>(i*8)));};
    for(const auto& op:g.operations){number(op.first);byte(op.second);}for(const auto& f:g.configs)for(auto b:f)byte(b);
    for(const auto& p:g.publications){number(p.at);for(auto b:p.frame)byte(b);}return h;
}
void baselineAndRotation()
{
    for(uint32_t delay:{10U,30U})
    {
        Rig r(false,delay);for(uint32_t t=3300;t<23300;t+=10)r.step(t);
        const uint64_t expected=delay==10?UINT64_C(2935099012226779302):UINT64_C(14467966543546394411);
        CHECK(fingerprint(r.gap)==expected);CHECK(r.b.healthy());
        for(const auto& frame:r.gap.configs)CHECK(frame[6]!=0x42);
        std::printf("LAB_TX_OFF_CONTROL delay=%u hash=%llu\n",delay,static_cast<unsigned long long>(fingerprint(r.gap)));
    }
    for(uint32_t delay:{0U,10U,30U})
    {
        Rig r(true,delay);unsigned counts[6]={},lastCounter[6]={};uint32_t last[6]={},maximum[6]={};
        const uint32_t end=ENABLED&&delay==10?603300:23300;
        for(uint32_t t=3300;t<end;t+=10)r.step(t);
        CHECK(r.b.healthy());const unsigned withSystem[]={1,0,1,5,1,4},without[]={1,0,1,5};
        for(size_t i=0;i<r.gap.publications.size();++i)
        {
            const auto& p=r.gap.publications[i];const unsigned type=p.frame[6]>>4;
            CHECK(type==(ENABLED?withSystem[i%6]:without[i%4]));
            CHECK(p.frame.size()==31&&p.frame[0]==0x1e&&p.frame[1]==0x16&&p.frame[2]==0xfa&&p.frame[3]==0xff&&p.frame[4]==0x0d);
            CHECK(p.frame[5]==static_cast<uint8_t>(counts[type]++));lastCounter[type]=p.frame[5];
            if(last[type])maximum[type]=std::max(maximum[type],p.at-last[type]);
            last[type]=p.at;
            if(type==4){CHECK(p.frame[6]==0x42);CHECK(p.frame[30]==0);}
        }
        CHECK(counts[1]&&counts[0]&&counts[5]);CHECK((counts[4]>0)==ENABLED);CHECK(acceptedSystems()==counts[4]);
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(r.diagnostic.publication(0).started==counts[0]);
        CHECK(r.diagnostic.publication(1).started==counts[1]);
        CHECK(r.diagnostic.publication(2).started==counts[5]);
#endif
        CHECK(maximum[1]<=1000&&maximum[0]<=3000&&maximum[5]<=3000&&maximum[4]<=3000);
        if(ENABLED&&delay==10)CHECK(counts[4]>256&&lastCounter[4]==static_cast<uint8_t>(counts[4]-1));
        std::printf("REAL_LAB_TIMING delay=%u Location=%u Basic=%u Operator=%u System=%u count=%u\n",delay,maximum[1],maximum[0],maximum[5],maximum[4],counts[4]);
    }
    std::puts("PASS scheduler: real provider, unchanged OFF fingerprints, correct conditional rotation, 31-byte framing, independent System counter/wrap, bounded callback timing");
}
void lifecycle()
{
    if(!ENABLED)return;
    for(unsigned phase=0;phase<6;++phase)
    {
        Rig r;r.until(phase==0?'C':'A');const uint64_t h=r.b.selectedSystemForDiagnostics()->handle;
        if(phase>=3){r.next();CHECK(acceptedSystems()==1);}
        if(phase==5){while(r.gap.calls.back()!='S')r.next();r.gap.stalled=static_cast<int>(RidBleEventType::STOPPED);}
        if(phase==0||phase==2)r.gap.stalled=static_cast<int>(phase==0?RidBleEventType::CONFIGURED:RidBleEventType::STARTED);
        if(phase==1)r.gap.beforeDelivery=[&](RidBleEventType t){if(t==RidBleEventType::STARTED)r.f.pairing.locationAborted(r.b.selectedSystemForDiagnostics()->selection,r.now);};
        else r.fault=1;
        r.next();CHECK(r.b.diagnostics(r.now).systemRevoked);CHECK(acceptedSystems()==(phase>=3?1U:0U));
        if(phase==1||phase==3||phase==4)CHECK(r.gap.calls.back()=='S');
        if(phase==5)
        {
            const size_t requests=r.gap.operations.size();
            for(unsigned i=0;i<5;++i)r.next();
            CHECK(r.gap.operations.size()==requests&&r.b.diagnostics(r.now).systemRevoked);
        }
        r.fault=0;r.gap.beforeDelivery={};r.gap.stalled=-1;const size_t configured=r.gap.configs.size();
        r.next();if(phase==2)CHECK(r.gap.calls.back()=='S');
        for(unsigned i=0;i<12;++i)r.next(); // Old callback/context recovery cannot revive the frozen handle.
        CHECK(r.b.healthy());for(size_t i=configured;i<r.gap.configs.size();++i)CHECK(r.gap.configs[i][6]!=0x42);
        RidSystemBleToken t;CHECK(r.provider.acquire(h,context(r.f),r.now,t).reason==ReasonTx::RETIRED);
    }
    // CONFIGURED hook is the last READY_TO_START boundary, before submitting START.
    {Rig r;r.until('C');const size_t n=r.gap.operations.size();
     r.gap.beforeDelivery=[&](RidBleEventType e){if(e==RidBleEventType::CONFIGURED)r.f.pairing.locationAborted(r.b.selectedSystemForDiagnostics()->selection,r.now);};
     r.next();CHECK(acceptedSystems()==0);for(size_t i=n;i<r.gap.operations.size();++i)CHECK(r.gap.operations[i].second!='A');}
    // Expiry is based on original event, even if newer telemetry keeps arriving.
    for(char op:{'C','A'})
    {Rig r;r.until(op);const auto original=*r.b.selectedSystemForDiagnostics();r.step(original.event.firstReceivedMs+1000);
     CHECK(r.b.diagnostics(r.now).systemRevoked&&acceptedSystems()==0);if(op=='A')CHECK(r.gap.calls.back()=='S');}
    // A committed candidate expires while the rotation still has Location on air.
    // The overdue Location wins over the pending System slot; no stale System frame.
    {
        Rig r;while(r.gap.publications.size()<5)r.next();
        CHECK(r.gap.data[6]==0x12&&r.f.pairing.diagnostics().eligible);
        const auto old=*r.f.pairing.candidate();RidSystemBleToken oldToken;
        labAuthorized(r.provider.acquire(old.handle,context(r.f),r.now,oldToken));
        r.step(old.event.firstReceivedMs+1000);noTx(r.provider.evaluate(oldToken,context(r.f),r.now));
        const size_t configured=r.gap.configs.size();r.next();
        CHECK(r.gap.configs.size()>configured&&r.gap.configs.back()[6]==0x12&&acceptedSystems()==0);
        CHECK(r.provider.candidate(oldToken)==nullptr);
        CHECK(r.f.pairing.candidate()&&r.f.pairing.candidate()->handle!=old.handle);
    }
    // Duplicate STOPPED fails closed; never submits another START after fault.
    {Rig r;r.until('A');r.next();r.fault=1;r.next();CHECK(r.gap.calls.back()=='S');
     const auto duplicate=r.gap.pending.front();r.next();r.gap.pending.push_front(duplicate);r.next();CHECK(!r.b.healthy());
     const size_t n=r.gap.operations.size();for(unsigned i=0;i<6;++i)r.next();for(size_t i=n;i<r.gap.operations.size();++i)CHECK(r.gap.operations[i].second!='A');}
    std::puts("PASS real LAB lifecycle: CONFIGURING/READY_TO_START/STARTING/STARTED/ADVERTISING/STOPPING, delayed and duplicate callbacks, revocation latch, expiry and no retired-handle revival");
}
void coherentCallbacks()
{
    // Exact hardware values, sharing one processing clock with the real provider.
    Rig r(false,1,94802);r.step(94802);r.step(94803);const auto original=*r.f.pairing.candidate();
    CHECK(r.gap.calls.back()=='A');r.gap.pending.front().event.completedMs=94817;
    r.gap.beforeDelivery=[&](RidBleEventType e){if(e==RidBleEventType::STARTED)r.f.processing.offsetMs=1;};
    r.step(94816,false);eligible(r.f.pairing.evaluate(original.handle,94816));
    CHECK(!r.f.pairing.lastAckFailure().available);CHECK(r.f.pairing.candidate()->event==original.event);
    if(!ENABLED)return;
    for(unsigned fault=0;fault<4;++fault)
    {
        Rig system(true,10,93393);system.step(93393);system.until('A');CHECK(system.now==94803);
        const auto selected=*system.b.selectedSystemForDiagnostics();const auto bytes=system.gap.data;
        system.gap.pending.front().event.completedMs=fault==1?94818:fault==2?94802:94817;
        system.gap.pending.front().event.timeAvailable=fault!=3;
        system.gap.beforeDelivery=[&](RidBleEventType e){if(e==RidBleEventType::STARTED)system.f.processing.offsetMs=1;};
        system.step(94816,false);
        CHECK(acceptedSystems()==(fault==0?1U:0U));
        CHECK(system.b.diagnostics(94816).systemRevoked==(fault!=0));
        CHECK(std::memcmp(bytes.data()+6,selected.systemPacket,25)==0);
        if(fault==0){CHECK(system.b.systemEvaluation().laboratoryAuthorizationUsed);CHECK(system.b.selectedSystemForDiagnostics()->handle==selected.handle);}
    }
    std::puts("PASS B1 with real LAB provider: R=94803 C=94817 E=94816 P=94817 accepted; future/before-request/missing timestamps rejected without retiming");
}
}
#ifdef RID_SYSTEM_LAB_TX_FIXTURES_ONLY
}
int existing_lab_tx_regression_entry()
#else
int main()
#endif
{
    lab_tx_tests::configurationAndAuthorization();lab_tx_tests::providerFaults();lab_tx_tests::baselineAndRotation();
    lab_tx_tests::lifecycle();lab_tx_tests::coherentCallbacks();
    std::printf("System LAB TX: %u assertions, %u MAVLink frames, %u failures; preparation=%d mode=%d optIn=%d L4=%d hostMock=%d\n",
        assertions,frames,failures,RID_SYSTEM_LAB_POLICY,RID_SYSTEM_BLE_TX_MODE,RID_SYSTEM_BLE_LAB_TX_OPT_IN,RID_LOCATION_L4_DIAGNOSTIC,RID_SYSTEM_BLE_HOST_TEST);
    return failures?1:0;
}
