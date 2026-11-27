#define RID_SYSTEM_LAB_TX_FIXTURES_ONLY
#include "system_lab_tx_tests.cpp"

namespace dwell_tests
{
using namespace lab_tx_tests;
struct Bare
{
    Fixture::ProcessingClock clock;
    Gap gap;
    DroneStateV1 state;
    RidBleBroadcaster b;
    explicit Bare(uint32_t request=94803):gap(clock),b(gap,identity())
    {
        gap.delayMs=1;CHECK(b.begin(request-1));
        step(request-1,request-1);step(request,request);
        CHECK(gap.calls.back()=='A');
    }
    void step(uint32_t e,uint32_t p)
    {clock.snapshotMs=e;clock.offsetMs=static_cast<uint32_t>(p-e);gap.now=p;b.update(e,state);}
    void complete(uint32_t c,uint32_t e,uint32_t p,bool available=true)
    {
        CHECK(!gap.pending.empty());gap.pending.front().event.completedMs=c;
        gap.pending.front().event.timeAvailable=available;step(e,p);
    }
};
void process(Rig& r,uint32_t e,uint32_t p,bool quarantine=false)
{
    r.now=e;r.f.processing.snapshotMs=e;r.f.processing.offsetMs=static_cast<uint32_t>(p-e);
    r.f.tick(e);r.gap.now=p;auto loc=locationContext(r.f);auto sys=context(r.f);
    loc.utcQuarantined=quarantine;sys.utcQuarantined=quarantine;
    r.b.update(e,r.f.state,r.f.guard,&loc,&sys);r.provider.update(sys,e);
}
void exactAndDelayed()
{
    for(uint32_t p:{94817U,94818U,94917U})
    {
        Bare r;r.complete(94817,94816,p);const auto& t=r.b.dwellTimingDiagnostics();
        CHECK(r.b.healthy()&&r.b.diagnostics(94816).successfulUpdates==1);
        CHECK(r.gap.calls.back()=='A'&&t.startAccepted&&t.stopReason==RidBleTimingStop::NONE);
        CHECK(t.requestedMs==94803&&t.snapshotMs==94816&&t.completedMs==94817&&t.processedMs==p);
        CHECK(t.callbackDelayAvailable&&t.callbackDelayMs==p-94817);
        CHECK(t.dwellAgeAvailable&&t.dwellAgeMs==p-94817&&t.identity.request==1);
        const auto d=r.b.diagnostics(94816);
        CHECK(d.callbackDelayAvailable&&d.callbackDelayMs==p-94817&&d.advertisingAgeAvailable&&d.advertisingAgeMs==p-94817);
        r.step(94816,95066);CHECK(r.gap.calls.back()=='A'&&t.dwellAgeMs==249);
        r.step(94816,95067);CHECK(r.gap.calls.back()=='S'&&t.dwellAgeMs==250&&t.stopReason==RidBleTimingStop::DWELL);
        CHECK(r.gap.operations.back().first==95067); // New STOP uses its actual processing time.
        CHECK(r.b.publicationStats(RidBleMessageType::LOCATION).startedCount==1);
        // Repeated old E does not make STOPPING's new P-origin look future.
        r.gap.stalled=static_cast<int>(RidBleEventType::STOPPED);const size_t n=r.gap.operations.size();
        r.step(94816,95068);r.step(94816,95069);CHECK(r.b.healthy()&&r.gap.operations.size()==n);
        r.gap.pending.front().event.completedMs=95070;r.step(94816,95075);CHECK(r.gap.operations.size()==n);
        r.gap.stalled=-1;r.step(94816,95080);
        CHECK(r.b.healthy()&&r.b.diagnostics(94816).callbackDelayMs==10);
        CHECK(r.b.dwellTimingDiagnostics().completedMs==94817); // STOPPED never rewrites START evidence.
    }
    // A delayed but valid callback may legitimately have consumed its dwell.
    Bare late;late.complete(94817,95117,95117);
    CHECK(late.gap.calls.back()=='S'&&late.b.dwellTimingDiagnostics().dwellAgeMs==300);
    Bare timeout;timeout.complete(94817,94816,94817);timeout.step(94816,95067);
    timeout.gap.stalled=static_cast<int>(RidBleEventType::STOPPED);
    const size_t requests=timeout.gap.operations.size();timeout.step(94816,96066);
    CHECK(timeout.b.healthy()&&timeout.gap.operations.size()==requests); // 999 ms, no repeated STOP.
    timeout.step(94816,96067);CHECK(!timeout.b.healthy()); // Same 1000-ms policy, measured from actual P request.
    std::puts("PASS E/C/P: exact R94803 C94817 E94816 P94817; zero/positive delay, immutable C, 249/250-ms dwell, delayed ACK, coherent STOPPING and no repeated STOP");
}
void invalidCallbacks()
{
    for(unsigned fault=0;fault<5;++fault)
    {
        Bare r;const uint32_t c=fault==0?94818:fault==1?94802:94817;
        const uint32_t p=fault==2?static_cast<uint32_t>(c+UINT32_C(0x80000000)):fault==3?94815:94817;
        const uint32_t e=fault==4?static_cast<uint32_t>(p+UINT32_C(0x80000000)):94816;
        r.complete(c,e,p);
        CHECK(!r.b.healthy()&&r.gap.calls.back()=='S'&&!r.b.dwellTimingDiagnostics().startAccepted);
        CHECK(r.b.diagnostics(e).successfulUpdates==0&&r.b.diagnostics(e).counter==0);
        if(fault==4)CHECK(!r.b.dwellTimingDiagnostics().available); // Existing input-stage timeout fires before dequeue.
        else CHECK(r.b.dwellTimingDiagnostics().stopReason==RidBleTimingStop::FAULT);
        const auto n=r.gap.operations.size();r.step(e,p);CHECK(r.gap.operations.size()==n);
        if(fault==0||fault==1)
        {
            const auto s=r.b.publicationStats(RidBleMessageType::LOCATION);
            CHECK(s.startedCount==0&&s.excludedCount==1);
            CHECK(s.lastExclusion==(fault==0?RidBleTimingExclusion::FUTURE_COMPLETION:RidBleTimingExclusion::BEFORE_REQUEST));
        }
    }
    // Legacy untimed callbacks keep their original unavailable timing status.
    Bare untimed;untimed.complete(0,94816,94817,false);
    CHECK(untimed.b.healthy()&&!untimed.b.diagnostics(94816).callbackDelayAvailable);
    CHECK(!untimed.b.dwellTimingDiagnostics().completionAvailable);
    CHECK(untimed.b.publicationStats(RidBleMessageType::LOCATION).lastExclusion==RidBleTimingExclusion::MISSING_COMPLETION);
    Bare duplicate;duplicate.complete(94817,94816,94817);
    duplicate.gap.pending.push_back({{RidBleEventType::STARTED,0,94817,true},94817});
    duplicate.step(94818,94818);CHECK(!duplicate.b.healthy()&&duplicate.gap.calls.back()=='S');
    // Future STOPPED and completion before actual STOP request are also faults.
    for(unsigned fault=0;fault<2;++fault)
    {
        Bare r;r.complete(94817,94816,94817);r.step(94816,95067);
        r.gap.pending.front().event.completedMs=fault==0?95069:95066;r.step(94816,95068);
        CHECK(!r.b.healthy());
    }
    std::puts("PASS invalid timing: future/before-request/half-range/bad processing, duplicate STARTED, invalid STOPPED fail closed; raw B3C exclusions retained; missing timing never fabricated");
}
void wrapAndClockRollback()
{
    Bare wrap(UINT32_MAX-10);wrap.complete(0,UINT32_MAX,0);
    CHECK(wrap.b.healthy()&&wrap.b.dwellTimingDiagnostics().completedMs==0&&wrap.gap.calls.back()=='A');
    wrap.step(UINT32_MAX,249);CHECK(wrap.gap.calls.back()=='A');
    wrap.step(UINT32_MAX,250);CHECK(wrap.gap.calls.back()=='S'&&wrap.b.dwellTimingDiagnostics().dwellAgeMs==250);
    wrap.step(0,251);CHECK(wrap.b.healthy());
    Bare stoppedWrap(UINT32_MAX-300);
    stoppedWrap.complete(UINT32_MAX-290,UINT32_MAX-291,UINT32_MAX-290);
    stoppedWrap.step(UINT32_MAX-291,UINT32_MAX-40);CHECK(stoppedWrap.gap.calls.back()=='S');
    stoppedWrap.gap.pending.front().event.completedMs=0;stoppedWrap.step(UINT32_MAX-291,0);
    CHECK(stoppedWrap.b.healthy()&&stoppedWrap.b.diagnostics(UINT32_MAX-291).callbackDelayAvailable);
    CHECK(stoppedWrap.b.diagnostics(UINT32_MAX-291).callbackDelayMs==0); // Genuine STOP request/C/P rollover.
    for(unsigned fault=0;fault<3;++fault)
    {
        Bare r;r.complete(94817,94816,94818);
        const uint32_t p=fault==0?94817:fault==1?94816:94817+UINT32_C(0x80000000);
        r.step(94816,p);CHECK(!r.b.healthy()&&r.gap.calls.back()=='S');
        CHECK(!r.b.dwellTimingDiagnostics().dwellAgeAvailable);
        CHECK(r.b.dwellTimingDiagnostics().stopReason==RidBleTimingStop::FAULT);
    }
    std::puts("PASS uint32 wrap, valid zero C/P, exact-half ambiguity, future origin and later processing rollback never masquerade as expired dwell");
}
void locationRevocation()
{
    for(unsigned phase=0;phase<2;++phase)
    {
        Rig r(false,1,94802);r.step(94802);r.step(94803);const auto original=*r.f.pairing.candidate();
        r.gap.pending.front().event.completedMs=94817;
        process(r,94816,94817,phase==0);
        if(phase==1){CHECK(r.gap.calls.back()=='A');process(r,94816,94818,true);}
        CHECK(r.b.healthy()&&r.gap.calls.back()=='S');
        const auto& t=r.b.dwellTimingDiagnostics();CHECK(t.stopReason==RidBleTimingStop::LOCATION_REVOKED&&t.dwellAgeMs<250);
        CHECK(t.identity.locationSelection==original.selection&&t.completedMs==94817);
        CHECK(!r.f.pairing.evaluate(original.handle,94816).eligible);
    }
    std::puts("PASS immediate legitimate Location quarantine/revocation STOP at E<C; identity and original C preserved, no false dwell reason");
}
void realSystem()
{
    if(!ENABLED)return;
    for(unsigned fault=0;fault<5;++fault)
    {
        Rig r(true,10,93393);r.step(93393);r.until('A');CHECK(r.now==94803);
        const auto original=*r.b.selectedSystemForDiagnostics();
        r.gap.pending.front().event.completedMs=94817;
        if(fault==1)r.f.pairing.locationAborted(original.selection,94803);
        process(r,94816,94817,fault==2);
        if(fault==0)
        {
            CHECK(acceptedSystems()==1&&r.gap.calls.back()=='A');
            CHECK(r.b.dwellTimingDiagnostics().callbackDelayMs==0&&r.b.dwellTimingDiagnostics().dwellAgeMs==0);
            process(r,94816,95066);CHECK(r.gap.calls.back()=='A');
            process(r,94816,95067);CHECK(r.gap.calls.back()=='S'&&r.b.dwellTimingDiagnostics().stopReason==RidBleTimingStop::DWELL);
        }
        else
        {
            if(fault>=3)
            {
                CHECK(acceptedSystems()==1&&r.gap.calls.back()=='A');
                if(fault==3)r.f.pairing.locationAborted(original.selection,94816);
                process(r,94816,94818,fault==4);
            }
            CHECK(r.gap.calls.back()=='S'&&r.b.diagnostics(94816).systemRevoked);
            CHECK(r.b.dwellTimingDiagnostics().stopReason==RidBleTimingStop::SYSTEM_REVOKED);
            CHECK(r.b.dwellTimingDiagnostics().dwellAgeMs<250);
            auto c=context(r.f);r.provider.update(c,94816);RidSystemBleToken t;
            CHECK(r.provider.acquire(original.handle,c,94816,t).reason==ReasonTx::RETIRED);
            CHECK(!t.available()); // Restoring context cannot resurrect this handle.
        }
        CHECK(r.b.dwellTimingDiagnostics().identity.systemHandle==original.handle);
        CHECK(r.b.dwellTimingDiagnostics().identity.locationSelection==original.selection);
        CHECK(r.b.dwellTimingDiagnostics().completedMs==94817&&r.b.healthy());
    }
    std::puts("PASS real LAB System: full coherent dwell, B1 exact interleaving, retirement/quarantine during STARTING/ADVERTISING, immediate revocation STOP and no token revival");
}
}
int main()
{
    dwell_tests::exactAndDelayed();dwell_tests::invalidCallbacks();dwell_tests::wrapAndClockRollback();
    dwell_tests::locationRevocation();dwell_tests::realSystem();
    lab_tx_tests::baselineAndRotation(); // Exact original fingerprints and real conditional rotation/counters.
    std::printf("BLE dwell time: %u assertions, %u MAVLink frames, %u failures; prep=%d TX=%d optIn=%d L4=%d\n",
        assertions,frames,failures,RID_SYSTEM_LAB_POLICY,RID_SYSTEM_BLE_TX_MODE,RID_SYSTEM_BLE_LAB_TX_OPT_IN,RID_LOCATION_L4_DIAGNOSTIC);
    return failures?1:0;
}
