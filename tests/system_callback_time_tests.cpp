#define RID_SYSTEM_BLE_SCHEDULER_FIXTURES_ONLY
#include "system_ble_scheduler_tests.cpp"
#include "RidSystemConfig.h"

namespace callback_tests
{
using namespace scheduler_tests;
class SharedGap : public Gap
{
public:
    explicit SharedGap(Fixture::ProcessingClock& c):clock(c){}
    uint32_t publicationNowMs()const override{return clock.publicationNowMs();}
    bool poll(RidBleTransportEvent& e)override
    {
        if(!Gap::poll(e))return false;
        e.processingMs=publicationNowMs();e.processingTimeAvailable=true;return true;
    }
private:
    Fixture::ProcessingClock& clock;
};
struct LiveRig
{
    Fixture f;
    SharedGap gap;
    RidSystemBleProvider off;
    MockSource mock; // Existing host-only permission; never compiled for ESP32.
    CountingObserver observer;
    RidBleBroadcaster b;
    uint32_t now=0,lastTime=3000,lastPosition=3200;
    bool mockSystem=false;
    explicit LiveRig(uint32_t origin=3300,bool hostSystem=false,uint32_t delay=10)
        :f(lab(),true),gap(f.processing),off(f.pairing),mock(f.pairing),observer(f.pairing),
         b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001",report),mockSystem(hostSystem)
    {
        reports.clear();f.flight();
        for(uint32_t t=4000;t<=origin;t+=1000)
        {f.time(t);f.heartbeat(t,true);f.extended(t,true);f.gps(t);f.position(t);f.tick(t);lastTime=lastPosition=t;}
        gap.delayMs=delay;b.setLocationObserver(&observer);
        if(hostSystem)CHECK(b.setSystemTestSource(&mock));else CHECK(b.setSystemProvider(&off));
        CHECK(b.begin(origin));now=origin;
    }
    void step(uint32_t saved,bool telemetry=true)
    {
        now=saved;f.processing.offsetMs=0; // New caller tick is >= the preceding processing tick.
        if(telemetry&&uint32_t(saved-lastTime)>=1000)
        {f.time(saved);f.heartbeat(saved,true);f.extended(saved,true);f.gps(saved);lastTime=saved;}
        if(telemetry&&uint32_t(saved-lastPosition)>=100)
        {f.position(saved);lastPosition=saved;}
        f.tick(saved);gap.now=saved;
        auto loc=locationContext(f);auto sys=systemContext(f);
        b.update(saved,f.state,f.guard,&loc,&sys);
        if(mockSystem)mock.real.update(sys,saved);else off.update(sys,saved);
    }
    void next(){step(now+10);}
    void systemStartRequest()
    {
        for(unsigned n=0;n<1500;++n)
        {
            step(n?now+10:now);
            if(!gap.calls.empty()&&gap.calls.back().second=='A'&&gap.data[6]==0x42)return;
        }
        CHECK(false);
    }
};
uint64_t locationRequest(LiveRig& r,uint32_t request)
{
    r.step(request-1);r.step(request);
    CHECK(r.gap.calls.back().second=='A'&&r.gap.calls.back().first==request);
    CHECK(r.f.pairing.candidate()!=nullptr);
    return r.f.pairing.candidate()?r.f.pairing.candidate()->handle:0;
}
void deliverLocation(LiveRig& r,uint32_t saved,uint32_t completed,uint32_t advance=1,bool available=true)
{
    CHECK(!r.gap.pending.empty());
    r.gap.pending.front().event.completedMs=completed;r.gap.pending.front().event.timeAvailable=available;
    r.gap.beforeDelivery=[&r,advance](RidBleEventType t){if(t==RidBleEventType::STARTED)r.f.processing.offsetMs=advance;};
    r.step(saved,false);
}
void exactHardwarePairing()
{
    LiveRig r(94802,false,1);const auto h=locationRequest(r,94803);CHECK(h!=0);
    const auto original=*r.f.pairing.candidate();
    deliverLocation(r,94816,94817);
    const auto e=r.f.pairing.evaluate(h,94816);eligible(e);
    CHECK(!r.f.pairing.lastAckFailure().available&&e.handle==h);
    const auto* c=r.f.pairing.candidate();CHECK(c&&c->event==original.event&&c->selection==original.selection);
    CHECK(c&&c->capturedMs==original.capturedMs&&c->event.firstReceivedMs==original.event.firstReceivedMs);
    CHECK(c&&c->applicabilityUtcUs==original.applicabilityUtcUs&&c->locationAnchorUtcUs==original.locationAnchorUtcUs);
    CHECK(c&&c->locationAnchorReceivedMs==original.locationAnchorReceivedMs&&c->checkpoint.timing.nowMs==original.checkpoint.timing.nowMs);
    CHECK(c&&c->locationGuard.receiveAgeMs==original.locationGuard.receiveAgeMs&&std::memcmp(c->systemPacket,original.systemPacket,25)==0);
    RidSystemBleToken token;auto ctx=systemContext(r.f);
    auto selected=r.off.acquire(h,ctx,94816,token);CHECK(selected.pairingEligible&&selected.frozenAvailable&&!selected.transmissionAuthorized);
    for(unsigned n=0;n<5;++n)
    {
        r.off.update(ctx,94816); // E<P, after the ACK and acquisition: must not move a processing clock backwards.
        CHECK(r.off.evaluate(token,ctx,94816).pairingEligible);
        eligible(r.f.pairing.evaluate(h,94816));
    }
    CHECK(r.off.diagnostics().reason==RidSystemBleReason::TX_OFF);
    CHECK(r.b.publicationStats(RidBleMessageType::LOCATION).startedCount==1);
    CHECK(r.b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
    CHECK(r.b.healthy()&&r.b.diagnostics(94816).successfulUpdates==1);
    std::puts("PASS exact hardware: R=94803 C=94817 E=94816 P=94817 commits immutable Pairing; repeated provider acquisition/evaluation/retirement at E remains eligible but TX OFF");
}
void ackFailures()
{
    for(unsigned fault=0;fault<7;++fault)
    {
        LiveRig r(94802,false,1);const auto h=locationRequest(r,94803);
        const auto selection=r.f.pairing.candidate()->selection;
        if(fault==3)r.f.pairing.locationStarted(selection+1,94817,true,94803); // Wrong selection cannot commit.
        if(fault==3)CHECK(!r.f.pairing.diagnostics().locationCommitted&&r.f.pairing.candidate());
        if(fault==4)r.f.pairing.locationAborted(selection,94803);
        if(fault==5)const_cast<RidSystemLocationCandidate*>(r.f.pairing.candidate())->event.clockGeneration+=1;
        if(fault==6)r.f.pairing.observeContext(2,1,r.f.tracker,r.f.adapter.utcEvidence(94803),94803);
        const uint32_t completed=fault==0?94818:fault==1?94802:94817;
        deliverLocation(r,94816,completed,1,fault!=2);
        if(fault==3)
        {
            eligible(r.f.pairing.evaluate(h,94816)); // Correct ACK after the ignored wrong selection.
            r.f.pairing.locationStarted(selection,94817,true,94816); // Duplicate must retire it.
            CHECK(r.f.pairing.lastAckFailure().failedChecks&ACK_ALREADY_COMMITTED);
        }
        blocked(r.f.pairing.evaluate(h,94816));CHECK(!r.f.pairing.candidate());
        if(fault<2)
        {
            CHECK(!r.b.healthy()&&r.b.diagnostics(94816).successfulUpdates==0);
            CHECK(!r.f.pairing.lastAckFailure().available); // B4B rejects before dispatching a false ACK.
            // Retain independent B1 coverage of the actual Pairing rejection,
            // even though the broadcaster now rejects the same bad C earlier.
            Fixture direct(lab(),true);direct.flight();const auto dh=direct.capture();CHECK(dh);
            direct.processing.offsetMs=1;direct.pairing.locationStarting(1,3300);
            direct.pairing.locationStarted(1,fault==0?3302:3299,true,3300);
            const auto& a=direct.pairing.lastAckFailure();
            CHECK(a.available&&a.handle==dh&&a.requestedMs==3300&&a.snapshotMs==3300&&a.evaluatedMs==3301);
            CHECK(a.failedChecks==(fault==0?ACK_COMPLETION_FUTURE:ACK_BEFORE_REQUEST));
            blocked(direct.pairing.evaluate(dh,3300));
        }
        if(fault==2)
        {
            const auto& a=r.f.pairing.lastAckFailure();
            CHECK(a.available&&a.requestedMs==94803&&a.snapshotMs==94816);
            CHECK(a.callbackTimeValid==(fault!=2));
            if(a.callbackTimeValid)CHECK(a.completedMs==completed);
            else CHECK(!a.requestDeltaAvailable&&!a.evaluationDeltaAvailable); // Invalid raw value has no timing meaning.
            CHECK(a.evaluatedMs==94817&&a.processingClockUsed&&a.handle==h);
            CHECK(a.failedChecks==(fault==0?ACK_COMPLETION_FUTURE:fault==1?ACK_BEFORE_REQUEST:ACK_TIME_UNAVAILABLE));
        }
        r.f.pairing.locationStarted(selection,94817,true,94816);blocked(r.f.pairing.evaluate(h,94816));
        CHECK(r.b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
    }
    std::puts("PASS ACK faults: genuine future, before-request, missing time, wrong selection, duplicate, revoked/stale ACK, event/clock/source mismatch remain fail-closed with frozen R/C/E/P diagnostics");
}
void processingExpiryAndOrdering()
{
    // E is still fresh at 999 ms, P reaches the exact original-event deadline.
    LiveRig expired(94802,false,1);const auto h=locationRequest(expired,94803);
    const auto frozen=*expired.f.pairing.candidate();const uint32_t deadline=frozen.event.firstReceivedMs+1000;
    deliverLocation(expired,deadline-1,deadline,1);
    blocked(expired.f.pairing.evaluate(h,deadline-1));CHECK(!expired.f.pairing.candidate());
    CHECK(expired.f.pairing.diagnostics().reason==Reason::EVENT_EXPIRED);
    expired.f.pairing.locationPrepared(2,deadline-1,RidLocationAgeMonitor::forAdvertising(expired.f.state,expired.f.guard),expired.f.guard,expired.f.packet,25);
    CHECK(!expired.f.pairing.candidate()); // A higher BLE selection cannot renew an expired GPI.
    for(unsigned fault=0;fault<3;++fault)
    {
        LiveRig r(94802,false,1);const auto handle=locationRequest(r,94803);deliverLocation(r,94816,94817,2);
        eligible(r.f.pairing.evaluate(handle,94816));
        if(fault==0)r.f.processing.offsetMs=1; // P rewinds, even though it is still >= E.
        if(fault==1)r.f.processing.offsetMs=UINT32_C(0x80000000); // Exact half-cycle ambiguity.
        const uint32_t supplied=fault==2?94815:94816; // Actual saved-input rollback still rejects.
        blocked(r.f.pairing.evaluate(handle,supplied));CHECK(!r.f.pairing.candidate());
        CHECK(r.f.pairing.diagnostics().reason==Reason::MONOTONIC_AMBIGUOUS);
    }
    std::puts("PASS two-clock sequencing: P-based 1000-ms expiry, no duplicate/capture renewal, genuine processing rollback, input rollback and exact-half ambiguity; guard snapshots remain at original E");
}
void wrapAndQuarantine()
{
    Fixture f(lab(),true);
    f.timeAt(UINT32_MAX-3000,1000,UTC);f.timeAt(UINT32_MAX-2000,2000,UTC+1000000);
    f.timeAt(UINT32_MAX-1000,3000,UTC+2000000);f.heartbeat(UINT32_MAX-1000);f.extended(UINT32_MAX-1000);f.gps(UINT32_MAX-1000);
    f.positionAt(UINT32_MAX-1000,3000);f.heartbeat(UINT32_MAX-950,true);f.extended(UINT32_MAX-900,true);
    f.positionAt(UINT32_MAX-10,3990);const auto h=f.capture(1,UINT32_MAX-2);CHECK(h!=0);
    f.tick(UINT32_MAX-1);f.pairing.locationStarting(1,UINT32_MAX-1);
    f.processing.offsetMs=1;f.tick(UINT32_MAX); // E=MAX, processing clock P=0.
    f.pairing.locationStarted(1,0,true,UINT32_MAX);eligible(f.pairing.evaluate(h,UINT32_MAX));
    CHECK(!f.pairing.lastAckFailure().available&&f.pairing.candidate()->event.firstReceivedMs==UINT32_MAX-10);
    RidSystemBleProvider off(f.pairing);RidSystemBleToken token;auto c=systemContext(f);
    CHECK(off.acquire(h,c,UINT32_MAX,token).pairingEligible);off.update(c,UINT32_MAX);CHECK(off.diagnostics().pairingEligible);
    f.processing.offsetMs=0;f.tick(0);eligible(f.pairing.evaluate(h,0)); // Normal caller wrap follows P wrap.
    c.utcQuarantined=true;off.update(c,0);CHECK(!off.candidate(token)&&off.diagnostics().reason==RidSystemBleReason::UTC_QUARANTINE);
    c.utcQuarantined=false;CHECK(!off.evaluate(token,c,0).pairingEligible); // No revival after retirement.
    f.positionAt(0,4001);const auto next=f.capture(2,0);CHECK(next&&next!=h);
    f.pairing.locationStarting(2,0);f.processing.offsetMs=1;
    f.pairing.locationStarted(2,0,true,0);eligible(f.pairing.evaluate(next,0)); // R=0 is explicitly present, not missing.
    CHECK(!f.pairing.lastAckFailure().available);
    LiveRig jump(94802,false,1);const auto jh=locationRequest(jump,94803);
    jump.f.timeAt(94810,94810,UTC+UINT64_C(94810000)+UINT64_C(10000000));
    CHECK(jump.f.adapter.locationUtcQuarantinedForDiagnostics());
    deliverLocation(jump,94816,94817);blocked(jump.f.pairing.evaluate(jh,94816));
    std::puts("PASS wrap/quarantine: genuine UInt32 rollover and valid C/P=0 commit safely; provider quarantine and real SYSTEM_TIME jump revoke evidence without revival");
}
void exactSystemStarted()
{
    // Same relative GAP cadence as the control, translated to exact recorded R.
    LiveRig r(93393,true);r.systemStartRequest();CHECK(r.now==94803);
    CHECK(r.mock.selections.size()==1&&r.f.pairing.diagnostics().locationCommitted);
    const auto frozen=r.mock.selections.back();const auto beforeObserver=r.observer.startedCalls;
    const uint32_t request=r.now;CHECK(!r.gap.pending.empty());r.gap.pending.front().event.completedMs=94817;
    r.gap.beforeDelivery=[&](RidBleEventType t){if(t==RidBleEventType::STARTED)r.f.processing.offsetMs=1;};
    r.step(94816,false);
    CHECK(acceptedSystems()==1&&r.b.publicationStats(RidBleMessageType::SYSTEM).startedCount==1);
    CHECK(!r.b.diagnostics(94816).systemRevoked&&r.b.healthy());
    CHECK(r.observer.startedCalls==beforeObserver); // System ACK never commits Location.
    CHECK(r.mock.selections.back().handle==frozen.handle&&r.mock.selections.back().event==frozen.event);
    CHECK(r.gap.starts.back().frame[6]==0x42&&r.gap.starts.back().frame[5]==0);
    CHECK(std::memcmp(r.gap.starts.back().frame.data()+6,frozen.systemPacket,25)==0);
    CHECK(r.mock.real.evaluate(RidSystemBleToken(),systemContext(r.f),request).reason==RidSystemBleReason::WRONG_TOKEN);
    CHECK(!r.mock.real.diagnostics().transmissionAuthorized); // Only test grant allowed the synthetic System publication.
    std::puts("PASS exact System STARTED: R=94803 C=94817 E=94816 P=94817 passes host-only scheduler permission; original payload/counter/Pairing identity preserved, real authorization still denies");
}
void systemFailures()
{
    for(unsigned fault=0;fault<9;++fault)
    {
        LiveRig r(3300,true);r.systemStartRequest();const uint32_t request=r.now,saved=request+10;
        const auto frozen=r.mock.selections.back();CHECK(!r.gap.pending.empty());
        auto& event=r.gap.pending.front().event;
        event.completedMs=fault==0?saved+2:fault==1?request-1:saved+1;
        if(fault==2)event.timeAvailable=false;
        if(fault==3)r.mock.contractFault=1; // Wrong handle in the evaluated contract.
        if(fault==4)r.mock.contradictory=true; // Wrong Location selection.
        if(fault==5)r.mock.alien=true; // Different frozen event/payload binding.
        r.gap.beforeDelivery=[&,saved,frozen,fault](RidBleEventType t)
        {
            if(t!=RidBleEventType::STARTED)return;
            r.f.processing.offsetMs=fault==8?UINT32_C(0x80000000):1;
            if(fault==6){auto c=systemContext(r.f);c.utcQuarantined=true;r.mock.real.update(c,saved);}
            if(fault==7)r.f.pairing.locationAborted(frozen.selection,saved);
        };
        r.step(saved);
        CHECK(acceptedSystems()==0&&r.b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
        CHECK(r.b.diagnostics(saved).systemRevoked&&r.gap.calls.back().second=='S');
        CHECK(r.b.healthy());
        if(fault<3)CHECK(r.b.diagnostics(saved).systemRejection==RidBleSystemRejection::COMPLETION_TIME);
        CHECK(!r.mock.real.diagnostics().transmissionAuthorized);
    }
    // A valid System completion followed by a duplicate remains a controller fault.
    LiveRig duplicate(3300,true);duplicate.systemStartRequest();duplicate.next();CHECK(acceptedSystems()==1);
    duplicate.gap.pending.push_front({{RidBleEventType::STARTED,0,duplicate.now,true},duplicate.now-10});duplicate.next();
    CHECK(!duplicate.b.healthy()&&acceptedSystems()==1);
    // Still-valid E cannot save a System candidate that expires at P.
    LiveRig expired(3300,true);expired.systemStartRequest();const auto frozen=expired.mock.selections.back();
    const uint32_t deadline=frozen.event.firstReceivedMs+1000;
    expired.gap.pending.front().event.completedMs=deadline;
    expired.gap.beforeDelivery=[&](RidBleEventType t){if(t==RidBleEventType::STARTED)expired.f.processing.offsetMs=1;};
    expired.step(deadline-1,false);CHECK(acceptedSystems()==0&&expired.b.diagnostics(deadline-1).systemRevoked);
    CHECK(!expired.mock.real.diagnostics().pairingEligible);
    std::puts("PASS System rejects: genuine future, before-request, missing evidence, wrong handle/selection/event, quarantine, revocation, processing half-range, duplicate GAP callback and P-based expiry; earliest safe STOP retained");
}
void defaultsAndFingerprints()
{
    CHECK(RidSystemConfig::transmissionPolicy().mode==RidSystemTxMode::OFF);
    CHECK(RidSystemConfig::preparationPolicy().quality==(RID_SYSTEM_LAB_POLICY?RidSystemUtcQualityPolicy::EXPLICIT_LAB:RidSystemUtcQualityPolicy::STRICT));
    Fixture configured(RidSystemConfig::preparationPolicy(),true);configured.flight();configured.tick(3300);
    CHECK(configured.preparation.result().prepared==(RID_SYSTEM_LAB_POLICY!=0));
    CHECK(!configured.preparation.result().gate.utcSourceExternallyVerified);
    for(uint32_t delay:{10U,30U})
    {
        LiveRig r(3300,false,delay);
        for(uint32_t e=3300;e<23300;e+=10)r.step(e);
        CHECK(r.b.healthy());const auto hash=fingerprint(r.gap);
        CHECK(hash==(delay==10?UINT64_C(2935099012226779302):UINT64_C(14467966543546394411)));
        CHECK(r.b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
        noSystemFrames(r.gap);CHECK(!r.off.diagnostics().transmissionAuthorized);
        std::printf("B1_CONTROL delay=%u hash=%llu\n",delay,static_cast<unsigned long long>(hash));
    }
    std::puts("PASS safe factory configurations and identical clock-bound Basic/Location/Operator bytes, counter, scheduling and timing fingerprints; no production System TX");
}
}
int main()
{
    callback_tests::exactHardwarePairing();callback_tests::ackFailures();callback_tests::processingExpiryAndOrdering();
    callback_tests::wrapAndQuarantine();callback_tests::exactSystemStarted();callback_tests::systemFailures();callback_tests::defaultsAndFingerprints();
    std::printf("System callback time: %u assertions, %u MAVLink frames, %u failures; prepLab=%d L4=%d TX=OFF\n",
        assertions,frames,failures,RID_SYSTEM_LAB_POLICY,RID_LOCATION_L4_DIAGNOSTIC);
    return failures?1:0;
}
