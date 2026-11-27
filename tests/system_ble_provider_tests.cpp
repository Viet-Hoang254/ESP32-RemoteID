// Actual parser/adapter/gate/pairing and fake GAP, not a fabricated eligibility flag.
#define main existing_pairing_regression_entry
#include "system_pairing_tests.cpp"
#undef main
#include "RidSystemConfig.h"

namespace provider_tests
{
using P=RidSystemBleReason;
RidSystemBleContext context(const Fixture& f)
{RidSystemBleContext c;c.utcGenerationAvailable=true;c.utcGeneration=f.adapter.locationClockGeneration();c.utcQuarantined=f.adapter.locationUtcQuarantinedForDiagnostics();c.sourceGenerationAvailable=f.adapter.locationApplicability().observed;c.sourceGeneration=f.adapter.locationApplicability().sourceGeneration;return c;}
uint64_t committed(Fixture& f)
{f.flight();const auto h=f.capture();CHECK(h!=0);eligible(f.commit(1,h,3301));return h;}
void denied(const RidSystemBleEvaluation& r)
{CHECK(!r.transmissionAuthorized&&!r.bur0030Resolved&&!r.utcSourceExternallyVerified);}

void defaultsAndFrozen()
{
    CHECK(RidSystemTxPolicy().mode==RidSystemTxMode::OFF);
    Fixture f;const auto h=committed(f);const auto original=*f.pairing.candidate();
    RidSystemBleProvider provider(f.pairing);RidSystemBleToken t;
    auto r=provider.acquire(h,context(f),3302,t);denied(r);
    CHECK(r.mode==RidSystemTxMode::OFF&&r.reason==P::TX_OFF&&r.pairingEligible&&r.frozenAvailable&&t.available());
    const auto* frozen=provider.candidate(t);CHECK(frozen);if(!frozen)return;
    CHECK(frozen->handle==h&&frozen->selection==original.selection&&frozen->event==original.event);
    CHECK(frozen->locationAnchorUtcUs==original.locationAnchorUtcUs&&frozen->locationAnchorBootMs==3000&&frozen->locationAnchorReceivedMs==3000);
    CHECK(frozen->event.firstReceivedMs==3200&&frozen->event.bootMs==3200);
    CHECK(frozen->applicabilityUtcUs==UTC+3200000&&frozen->locationGuard.utcGeneration==f.adapter.locationClockGeneration());
    CHECK(std::memcmp(frozen->systemPacket,original.systemPacket,25)==0&&frozen->systemPacket[0]==0x42);
    f.position(3350);f.tick(3350);
    CHECK(f.preparation.result().gate.timestampUtcUs!=frozen->applicabilityUtcUs);
    r=provider.evaluate(t,context(f),3350);denied(r);CHECK(r.pairingEligible);
    CHECK(provider.candidate(t)->event==original.event&&provider.candidate(t)->capturedMs==original.capturedMs);
    CHECK(std::memcmp(provider.candidate(t)->systemPacket,original.systemPacket,25)==0);
    RidSystemBleToken again;provider.acquire(h,context(f),3350,again);
    CHECK(provider.candidate(again)->capturedMs==original.capturedMs); // No renewal through reacquisition.

    RidSystemTxPolicy strict;strict.mode=RidSystemTxMode::STRICT;RidSystemBleProvider production(f.pairing,strict);
    r=production.acquire(h,context(f),3350,again);denied(r);
    CHECK(r.pairingEligible&&r.reason==P::UTC_SOURCE_UNVERIFIED); // Even a valid LAB pairing is not production permission.
    RidSystemTxPolicy invalid;invalid.mode=static_cast<RidSystemTxMode>(255);RidSystemBleProvider bad(f.pairing,invalid);
    r=bad.acquire(h,context(f),3350,again);denied(r);CHECK(r.reason==P::INVALID_POLICY);
    std::puts("PASS A/B/D: default OFF, successful LAB pairing frozen exactly, newer preparation ignored, no acquisition-time renewal or automatic authorization");
}

void configuredDefaults()
{
    Fixture f(RidSystemConfig::preparationPolicy());f.flight();const auto h=f.capture();
#if RID_SYSTEM_LAB_POLICY
    CHECK(h!=0);eligible(f.commit(1,h,3301));
    RidSystemBleProvider p(f.pairing,RidSystemConfig::transmissionPolicy());RidSystemBleToken t;
    const auto r=p.acquire(h,context(f),3301,t);denied(r);CHECK(r.pairingEligible);
#if RID_SYSTEM_BLE_TX_MODE
    CHECK(r.mode==RidSystemTxMode::STRICT&&r.reason==P::UTC_SOURCE_UNVERIFIED);
#else
    CHECK(r.mode==RidSystemTxMode::OFF&&r.reason==P::TX_OFF);
#endif
#else
    CHECK(h==0&&f.preparation.result().gate.rejection==RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
#endif
    // Deliberate LAB fixture remains supported regardless of compiled defaults.
    Fixture strict{RidSystemTimestampGatePolicy()};strict.flight();CHECK(strict.capture()==0);
    CHECK(strict.preparation.result().gate.rejection==RidSystemTimestampRejection::SOURCE_QUALITY_UNVERIFIED);
    std::puts("PASS C/config: real STRICT rejects unverified UTC; explicit LAB preparation is independent from OFF/STRICT transmission policy");
}

void wrongRetiredAndEqualBytes()
{
    Fixture f;const auto h=committed(f);RidSystemBleProvider p(f.pairing),other(f.pairing);
    RidSystemBleToken t,empty;auto r=p.acquire(h,context(f),3302,t);denied(r);
    CHECK(other.evaluate(t,context(f),3302).reason==P::WRONG_TOKEN);
    CHECK(p.evaluate(empty,context(f),3302).reason==P::WRONG_TOKEN);
    RidSystemBleToken wrong;CHECK(!p.acquire(h+99,context(f),3302,wrong).pairingEligible&&!wrong.available());
    CHECK(p.evaluate(t,context(f),3302).pairingEligible);
    const auto first=*p.candidate(t);const auto copied=t;
    f.position(3350);const auto h2=f.capture(2,3350);CHECK(h2!=0&&h2!=h);
    eligible(f.commit(2,h2,3351));
    const auto* second=f.pairing.candidate();CHECK(second);if(!second)return;
    CHECK(std::memcmp(first.systemPacket,second->systemPacket,25)==0);
    CHECK(first.event!=second->event); // Same seconds/code/bytes, different source event.
    CHECK(!p.evaluate(t,context(f),3351).pairingEligible&&p.candidate(t)==nullptr);
    r=p.acquire(h2,context(f),3351,wrong);denied(r);CHECK(r.pairingEligible);
    CHECK(p.candidate(wrong)->event==f.pairing.candidate()->event);
    CHECK(p.evaluate(copied,context(f),3351).reason==P::WRONG_TOKEN);
    f.pairing.locationAborted(2,3352);p.update(context(f),3352);
    CHECK(!p.evaluate(wrong,context(f),3352).pairingEligible);
    CHECK(p.acquire(h2,context(f),3352,empty).reason==P::RETIRED&&!empty.available());
    std::puts("PASS E/I: wrong owner/handle/token, retirement and identical System bytes never substitute event or selection identity");
}

void revokedContexts()
{
    for(unsigned which=0;which<9;++which)
    {
        Fixture f;const auto h=committed(f);RidSystemBleProvider p(f.pairing);RidSystemBleToken t;
        CHECK(p.acquire(h,context(f),3302,t).pairingEligible);
        auto c=context(f);
        if(which==0)++c.utcGeneration;
        if(which==1)c.utcGenerationAvailable=false;
        if(which==2)c.utcQuarantined=true;
        if(which==3)f.pairing.observeContext(2,1,f.tracker,f.adapter.utcEvidence(3350),3350);
        if(which==4){RidTakeoffSnapshot empty;f.pairing.observeContext(1,1,empty,f.adapter.utcEvidence(3350),3350);}
        if(which==5)f.timeAt(3350,10,UTC+3350000);
        if(which==6){f.positionAt(3350,3200,100000001);f.position(3351);f.tick(3351);}
        if(which==7)c.sourceGenerationAvailable=false;
        if(which==8)++c.sourceGeneration;
        const auto r=p.evaluate(t,c,3352);denied(r);CHECK(!r.pairingEligible&&p.candidate(t)==nullptr);
        CHECK(!p.evaluate(t,context(f),3353).pairingEligible); // Restoring context cannot revive this ticket.
        RidSystemBleToken again;CHECK(p.acquire(h,context(f),3353,again).reason==P::RETIRED);
    }
    for(int direction:{-1,1})
    {
        Fixture f;const auto h=committed(f);RidSystemBleProvider p(f.pairing);RidSystemBleToken t;
        p.acquire(h,context(f),3302,t);
        f.timeAt(3350,3350,direction>0?UTC+3350000+60000000:UTC+3350000-60000000);
        CHECK(f.adapter.locationUtcQuarantinedForDiagnostics());p.update(context(f),3350);
        CHECK(!p.evaluate(t,context(f),3350).pairingEligible&&p.candidate(t)==nullptr);
        CHECK(p.acquire(h,context(f),3350,t).reason==P::RETIRED);
    }
    Fixture f;const auto h=committed(f);RidSystemBleProvider p(f.pairing);RidSystemBleToken t;
    p.acquire(h,context(f),3302,t);
    CHECK(p.evaluate(t,context(f),4199).pairingEligible);
    CHECK(!p.evaluate(t,context(f),4200).pairingEligible&&p.candidate(t)==nullptr);
    f.position(4201);f.tick(4201);CHECK(!p.evaluate(t,context(f),4201).pairingEligible);
    for(unsigned changed=0;changed<2;++changed)
    {
        Fixture altered;const auto handle=committed(altered);RidSystemBleProvider provider(altered.pairing);RidSystemBleToken token;
        CHECK(provider.acquire(handle,context(altered),3302,token).pairingEligible);
        auto& record=const_cast<RidSystemLocationCandidate&>(*altered.pairing.candidate()); // Host-only defensive corruption.
        if(changed==0)record.systemPacket[24]^=1;else ++record.checkpoint.timing.gpiBootMs;
        const auto result=provider.evaluate(token,context(altered),3303);
        CHECK(!result.pairingEligible&&result.reason==P::EVIDENCE_CHANGED);denied(result);
    }
    std::puts("PASS F/G/H: source, clock/lifecycle, UTC generation, batch conflict, quarantine +/-60s and exact 999/1000-ms expiry remain fail-closed");
}

void ackDiagnostics()
{
    for(unsigned which=0;which<7;++which)
    {
        Fixture f;f.flight();const auto h=f.capture();CHECK(h!=0);const auto original=*f.pairing.candidate();
        if(which==0){f.pairing.locationStarting(1,3300);f.pairing.locationStarting(1,3301);}
        if(which==1){eligible(f.commit(1,h,3301));f.pairing.locationStarting(1,3302);}
        if(which==2)f.pairing.locationStarted(1,3301,true,3301);
        if(which>=3)f.pairing.locationStarting(1,3300);
        if(which==3)f.pairing.locationStarted(1,0,false,3301);
        if(which==4)f.pairing.locationStarted(1,3299,true,3301);
        if(which==5)f.pairing.locationStarted(1,3302,true,3301); // Deterministic stale-now/future callback rejection.
        if(which==6){f.pairing.locationStarted(1,3301,true,3301);f.pairing.locationStarted(1,3301,true,3302);}
        const auto before=f.pairing.lastAckFailure();
        CHECK(f.pairing.diagnostics().reason==Reason::ACK_INVALID&&f.pairing.candidate()==nullptr);
        CHECK(before.available&&before.count==1&&!before.countSaturated&&before.handle==h&&before.selection==1&&before.event==original.event);
        CHECK(before.branch==(which<2?RidSystemAckFailureBranch::STARTING_STATE:RidSystemAckFailureBranch::STARTED_STATE_OR_TIME));
        const uint8_t expected[]={ACK_ALREADY_STARTING,ACK_ALREADY_COMMITTED,ACK_NOT_STARTING,ACK_TIME_UNAVAILABLE,
            ACK_BEFORE_REQUEST,ACK_COMPLETION_FUTURE,static_cast<uint8_t>(ACK_NOT_STARTING|ACK_ALREADY_COMMITTED)};
        CHECK(before.failedChecks==expected[which]);
        if(which==0)CHECK(before.starting&&!before.committed&&before.requestAvailable&&before.requestedMs==3300&&!before.callbackAvailable);
        if(which==2)CHECK(!before.requestAvailable&&before.callbackTimeValid&&!before.requestDeltaAvailable);
        if(which==3)CHECK(!before.callbackTimeValid&&!before.requestDeltaAvailable&&!before.evaluationDeltaAvailable);
        if(which==4)CHECK(before.completionMinusRequestMs==UINT32_MAX&&before.evaluationMinusCompletionMs==2);
        if(which==5)CHECK(before.evaluationMinusCompletionMs==UINT32_MAX&&before.completionMinusRequestMs==2&&before.evaluatedMs==3301);
        f.pairing.locationStarted(1,3301,true,3303);f.pairing.locationStarted(999,3301,true,3303);
        CHECK(f.pairing.lastAckFailure().count==1); // Ignored retired/wrong callbacks are not new ACK_INVALID branches.
        f.position(3350);const auto fresh=f.capture(2,3350);CHECK(fresh!=0);eligible(f.commit(2,fresh,3351));
        CHECK(f.pairing.lastAckFailure().count==1&&f.pairing.lastAckFailure().event==original.event);
        f.pairing.locationStarting(2,3352);CHECK(f.pairing.lastAckFailure().count==2);
    }
    Fixture saturated;saturated.flight();CHECK(saturated.capture()!=0);
    const_cast<RidSystemPairingAckFailure&>(saturated.pairing.lastAckFailure()).count=UINT64_MAX; // Diagnostic counter boundary only.
    saturated.pairing.locationStarted(1,3301,false,3301);
    CHECK(saturated.pairing.lastAckFailure().count==UINT64_MAX&&saturated.pairing.lastAckFailure().countSaturated);
    std::puts("PASS J: both actual ACK_INVALID branches, all failure predicates, last-failure retention/count saturation, unchanged ordering rejection");
}

void ackZeroAndWrap()
{
    Fixture f;f.timeAt(UINT32_MAX-3000,1000,UTC);f.timeAt(UINT32_MAX-2000,2000,UTC+1000000);
    f.timeAt(UINT32_MAX-1000,3000,UTC+2000000);f.heartbeat(UINT32_MAX-1000);f.extended(UINT32_MAX-1000);f.gps(UINT32_MAX-1000);
    f.positionAt(UINT32_MAX-1000,3000);f.heartbeat(UINT32_MAX-950,true);f.extended(UINT32_MAX-900,true);
    f.positionAt(UINT32_MAX-10,3990);const auto h=f.capture(1,UINT32_MAX-2);CHECK(h!=0);
    f.pairing.locationStarting(1,UINT32_MAX-1);f.tick(0);f.pairing.locationStarted(1,0,true,0);
    eligible(f.pairing.evaluate(h,0));CHECK(!f.pairing.lastAckFailure().available);
    f.positionAt(0,4001);CHECK(f.capture(2,0)!=0);
    f.pairing.locationStarting(2,0);f.pairing.locationStarting(2,0);const auto& a=f.pairing.lastAckFailure();
    CHECK(a.available&&a.starting&&a.requestAvailable&&a.requestedMs==0&&a.event.firstReceivedMs==0);
    std::puts("PASS J boundaries: real reception wrap and valid completion tick zero retain original ACK semantics");
}

void broadcastUnchanged()
{
    Fixture f(RidSystemConfig::preparationPolicy());f.flight();FakeGap aGap,bGap;
    RidBleBroadcaster a(aGap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    RidBleBroadcaster b(bGap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    CHECK(b.setLocationObserver(&f.pairing));CHECK(a.begin(3300)&&b.begin(3300));
    RidSystemBleProvider provider(f.pairing);RidSystemBleToken t;bool acquired=false;
    for(uint32_t now=3300;now<12300;now+=10)
    {
        if(now%1000==0){f.time(now);f.heartbeat(now,true);f.extended(now,true);}
        if(now%500==0)f.position(now);
        f.tick(now);aGap.now=bGap.now=now;
        RidBleLocationContext c;c.available=true;c.location=f.adapter.locationApplicability();c.continuity=f.pairing.applicabilityContext();
        c.ageMonitor=&f.monitor;c.utcQuarantined=f.adapter.locationUtcQuarantinedForDiagnostics();
        a.update(now,f.state,f.guard,&c);b.update(now,f.state,f.guard,&c);
        const auto* candidate=f.pairing.candidate();
        if(candidate&&f.pairing.diagnostics().eligible){denied(provider.acquire(candidate->handle,context(f),now,t));acquired=true;}
        provider.update(context(f),now);
        CHECK(aGap.calls==bGap.calls&&aGap.configs==bGap.configs&&aGap.starts==bGap.starts);
        CHECK(a.diagnostics(now).counter==b.diagnostics(now).counter&&a.diagnostics(now).successfulUpdates==b.diagnostics(now).successfulUpdates);
    }
    bool types[3]={};for(const auto& frame:bGap.starts){unsigned k=frame[6]>>4;CHECK(k==0||k==1||k==5);types[k==5?2:k]=true;}
    CHECK(types[0]&&types[1]&&types[2]);
    CHECK(acquired==static_cast<bool>(RID_SYSTEM_LAB_POLICY));
    uint8_t system[25]={0x42},out[31];CHECK(!RidBleLegacyFrame::encode(system,25,0,out,31));
    std::puts("PASS K/L/M: real provider observation leaves all existing frame bytes, operation order, rotation/counters identical; frame builder still rejects System");
}
}

int main()
{
    provider_tests::defaultsAndFrozen();provider_tests::configuredDefaults();provider_tests::wrongRetiredAndEqualBytes();
    provider_tests::revokedContexts();provider_tests::ackDiagnostics();provider_tests::ackZeroAndWrap();provider_tests::broadcastUnchanged();
    std::printf("System BLE provider: %u assertions, %u parsed MAVLink frames, %u failures; prepLab=%d txMode=%d\n",
        assertions,frames,failures,RID_SYSTEM_LAB_POLICY,RID_SYSTEM_BLE_TX_MODE);
    return failures?1:0;
}
