#include "RidTransportDiagnostics.h"
#include "RidLocationL4Diagnostics.h"
#include <cstdio>
#include <cstring>

unsigned checks=0,failures=0;
#define CHECK(x) do{++checks;if(!(x)){++failures;std::printf("FAIL %d: %s\n",__LINE__,#x);}}while(0)

void frozenCauses()
{
    RidLocationL4Diagnostics d;RidLocationAgeInfo a;RidLocationAgeOperands o;
    uint8_t known[25]={0x12},unknown[25]={0x12};known[5]=1;unknown[21]=unknown[22]=255;
    const auto start=[&](uint64_t id,uint32_t now){d.ble(RidLocationL4BleEvent::CONFIGURE_REQUEST,"CONFIGURING",1,id,0,now,a);
        d.ble(RidLocationL4BleEvent::CONFIGURED,"READY_TO_START",1,id,0,now,a);
        d.ble(RidLocationL4BleEvent::START_REQUEST,"STARTING",1,id,0,now,a);
        d.ble(RidLocationL4BleEvent::STARTED,"ADVERTISING",1,id,0,now,a,true,now);};
    d.prepared(0,1,unknown,25,"READY",0);start(1,0);
    CHECK(d.publication(1).unknownStartup==1);
    o.eventAvailable=o.sourceAvailable=true;o.systemId=o.componentId=1;o.observation=721;
    o.originalAnchor.available=true;o.original.available=o.original.receptionDifferenceAvailable=true;
    o.original.rawEstimateMs=-56;a.clockAmbiguous=a.gpiSuppressed=true;
    d.guard(369009,a,o);d.prepared(369009,2,unknown,25,"READY",0);
    CHECK(d.pendingSelection().unknownCause==RidLocationL4UnknownCause::NEGATIVE_AGE);
    // The latest guard changes before STARTED. The queued packet keeps its cause.
    a.clockAmbiguous=false;a.timestampStale=true;o.staleObserved=true;d.guard(369010,a,o);start(2,369011);
    CHECK(d.publication(1).unknownNegativeAge==1&&d.publication(1).unknownStale==0);
    d.prepared(369012,3,unknown,25,"READY",0);start(3,369013);
    CHECK(d.publication(1).unknownStale==1);
    a=RidLocationAgeInfo();o.staleObserved=false;o.original.rawEstimateMs=0;d.context(0,0,false,true,RidUtcEvidenceInfo());
    d.guard(369014,a,o);d.prepared(369014,4,known,25,"READY",0);
    a.clockAmbiguous=a.gpiSuppressed=true;o.original.rawEstimateMs=-40;d.guard(369015,a,o);
    start(4,369016);CHECK(d.publication(1).bothKnown==1); // New blocked event cannot relabel known packet.
    a=RidLocationAgeInfo();o=RidLocationAgeOperands();d.guard(369017,a,o);
    d.prepared(369017,5,unknown,25,"READY",0);start(5,369018);
    CHECK(d.publication(1).unknownOther==1); // Missing provenance after a known START is not startup.
    // Actual CONFIGURED payload refresh replaces the prior preparation cause.
    a.timestampStale=a.gpiSuppressed=true;d.guard(369019,a,o);
    d.prepared(369019,6,unknown,25,"READY",0);d.prepared(369020,6,known,25,"READY",0);start(6,369021);
    const auto& p=d.publication(1);
    CHECK(p.started==6&&p.bothKnown==2&&p.anyUnknown==4);
    CHECK(p.unknownStartup+p.unknownNegativeAge+p.unknownStale+p.unknownOther==p.anyUnknown);
    // Quarantine before the first known START is not an ordinary startup absence.
    RidLocationL4Diagnostics quarantine;
    quarantine.context(0,0,true,false,RidUtcEvidenceInfo());quarantine.guard(0,RidLocationAgeInfo(),RidLocationAgeOperands());
    quarantine.prepared(0,1,unknown,25,"READY",0);
    CHECK(quarantine.pendingSelection().unknownCause==RidLocationL4UnknownCause::OTHER);
}

#if RID_TRANSPORT_DIAGNOSTIC
RidLocationApplicabilityInput event(uint64_t id,uint32_t boot,uint32_t rx,uint32_t sb,uint32_t sr)
{
    RidLocationApplicabilityInput e;e.observed=e.eventUsable=e.positionAccepted=true;
    e.observation=id;e.systemId=e.componentId=1;e.bootMs=boot;e.receivedMs=e.latestReceivedMs=rx;
    e.anchor.available=e.anchor.valid=true;e.anchor.bootMs=sb;e.anchor.receivedMs=sr;
    e.reception=RidGpiReception::NEW_EVENT;return e;
}
void event721()
{
    RidTransportDiagnostics d;RidLocationAgeMonitor monitor;
    auto e=event(721,2861125,369008,2860624,368564);
    d.gpi(e);CHECK(d.stats().gpiNegativeCount==1&&d.stats().lagMinMs==-57);
    e.reception=RidGpiReception::DUPLICATE;e.latestReceivedMs=369009;d.gpi(e);
    e.reception=RidGpiReception::REORDERED;d.gpi(e);CHECK(d.stats().gpiNegativeCount==1);
    e.reception=RidGpiReception::NEW_EVENT;
    monitor.observeSystemTime(2860624,368564);monitor.observePosition(e);
    RidLocationAgeOperands op;auto a=monitor.snapshot(369009,&op);d.guard(369009,a,op);
    CHECK(a.clockAmbiguous&&op.original.rawEstimateMs==-56);
    auto copy=monitor;const auto control=copy.snapshot(369064);a=monitor.snapshot(369064,&op);d.guard(369064,a,op);
    CHECK(a.clockAmbiguous==control.clockAmbiguous&&a.timestampAgeEstimateMs==control.timestampAgeEstimateMs);
    a=monitor.snapshot(369065,&op);d.guard(369065,a,op);d.guard(369066,a,op);
    CHECK(!a.gpiSuppressed&&d.stats().sameEventRecovered==1&&d.stats().negativeBlockMaxMs==56);
    CHECK(d.stats().supersededBeforeRecovery==0&&d.stats().lagMaxMs==-57);
    // Another temporary block for an already recovered identity is not a new event/recovery.
    a.clockAmbiguous=a.gpiSuppressed=true;op.original.rawEstimateMs=-1;d.guard(369067,a,op);
    a.clockAmbiguous=a.gpiSuppressed=false;d.guard(369068,a,op);CHECK(d.stats().sameEventRecovered==1);
    auto next=event(722,2861225,369108,2860624,368564);d.gpi(next);
    monitor.observePosition(next);a=monitor.snapshot(369109,&op);d.guard(369109,a,op);
    d.gpi(event(723,2861325,369118,2860624,368564));
    CHECK(d.stats().gpiNegativeCount==3&&d.stats().supersededBeforeRecovery==1);
    // All negative accepted events are seen even without an intervening guard snapshot.
    d.gpi(event(724,2861425,369128,2860624,368564));
    CHECK(d.stats().gpiNegativeCount==4&&d.stats().supersededBeforeRecovery==1);
}
void clocksResetAndBounds()
{
    RidTransportDiagnostics d;d.uartService(UINT32_MAX-4);d.uartService(5);
    CHECK(d.stats().uartServiceMaxMs==10);d.availableBeforeDrain(7);d.availableBeforeDrain(200);d.availableBeforeDrain(2);
    CHECK(d.stats().rxAvailableMax==200);
    d.parserDispatch(UINT32_MAX-9,10);CHECK(d.stats().parserDispatchMaxUs==20);
    d.parserDispatch(20,19);d.uartService(4);CHECK(d.stats().timingAmbiguous==2);
    d.gpi(event(1,501,0,0,UINT32_MAX-443)); // Legitimate RX wrap: dr444, db501, lag-57.
    CHECK(d.stats().gpiNegativeCount==1&&d.stats().lagMinMs==-57);
    auto e=event(2,0,10,UINT32_MAX-500,0);d.gpi(e); // Legitimate boot wrap in observer arithmetic only.
    CHECK(d.stats().lagMinMs<=-491); // Does not authorize adapter boot-domain recovery.
    const auto amb=d.stats().timingAmbiguous;
    d.gpi(event(3,UINT32_C(0x80000000),11,0,0));CHECK(d.stats().timingAmbiguous==amb+1);
    d.gpi(event(4,10,12,0,13));CHECK(d.stats().timingAmbiguous==amb+2); // Future anchor RX rejected.
    auto& saturated=const_cast<RidTransportStats&>(d.stats()); // Host-only boundary injection.
    saturated.gpiNegativeCount=UINT64_MAX;d.gpi(event(5,100,20,0,0));
    CHECK(d.stats().gpiNegativeCount==UINT64_MAX&&d.stats().saturated);
    d.reset();CHECK(!d.stats().lagAvailable&&d.stats().gpiNegativeCount==0&&!d.stats().saturated);
    d.uartService(0);d.uartService(1);CHECK(d.stats().uartServiceMaxMs==1);
    // Block duration across UInt32 reception wrap, with zero a legitimate tick.
    e=event(6,501,UINT32_MAX-20,0,UINT32_MAX-464);d.gpi(e);
    RidLocationAgeOperands op;op.eventAvailable=op.sourceAvailable=true;op.systemId=op.componentId=1;
    op.observation=6;op.bootMs=501;op.firstReceivedMs=UINT32_MAX-20;
    op.original.available=op.original.receptionDifferenceAvailable=true;op.original.rawEstimateMs=-57;
    RidLocationAgeInfo age;age.clockAmbiguous=age.gpiSuppressed=true;d.guard(UINT32_MAX-20,age,op);
    age.clockAmbiguous=age.gpiSuppressed=false;op.original.rawEstimateMs=0;d.guard(36,age,op);
    CHECK(d.stats().negativeBlockMaxMs==57&&d.stats().sameEventRecovered==1);
}
void reporting()
{
    RidTransportDiagnostics d;size_t n=99;CHECK(d.reportLine(n)==nullptr&&n==0);
    d.uartService(0);d.queueReport(9999);CHECK(d.reportLine(n)==nullptr);
    d.queueReport(10000);const char* first=d.reportLine(n);CHECK(first&&n<128&&std::strstr(first,"uart_service_max_ms=0"));
    char frozen[128];std::strcpy(frozen,first);d.availableBeforeDrain(200);d.queueReport(20000);
    CHECK(std::strcmp(d.reportLine(n),frozen)==0); // Pending report neither overwritten nor auto-consumed.
    unsigned lines=0;do{auto line=d.reportLine(n);CHECK(line&&n<128&&line[n-1]=='\n');++lines;d.consumeReportLine();}while(d.reportLine(n));
    CHECK(lines==5);d.queueReport(20000);CHECK(std::strstr(d.reportLine(n),"rx_available_max=200"));
    d.reset();d.uartService(UINT32_MAX-100);d.queueReport(9899);CHECK(d.reportLine(n)); // Exactly10000ms across wrap.
    // All bounded fields still fit a single buffer/FIFO-sized line at extremes.
    d.reset();auto& s=const_cast<RidTransportStats&>(d.stats());
    s.uartServiceMaxMs=s.rxAvailableMax=s.parserDispatchMaxUs=s.negativeBlockMaxMs=UINT32_MAX;
    s.gpiNegativeCount=s.sameEventRecovered=s.supersededBeforeRecovery=s.timingAmbiguous=UINT64_MAX;
    s.lagAvailable=s.saturated=true;s.lagMinMs=INT64_MIN;s.lagMaxMs=INT64_MAX;
    d.uartService(0);d.queueReport(10000);
    for(unsigned i=0;i<5;++i){const auto line=d.reportLine(n);CHECK(line&&n<128&&line[n-1]=='\n');d.consumeReportLine();}
    d.reset();CHECK(d.reportLine(n)==nullptr&&d.stats().sameEventRecovered==0);
}
void missingOrUnrelated()
{
    RidTransportDiagnostics d;auto e=event(1,1000,1000,0,0);e.anchor.available=false;
    d.gpi(e);CHECK(!d.stats().lagAvailable&&d.stats().gpiNegativeCount==0);
    e=event(2,1501,1444,1000,1000);d.gpi(e);
    RidLocationAgeOperands op;op.eventAvailable=op.sourceAvailable=true;op.systemId=op.componentId=1;
    op.observation=2;op.bootMs=1501;op.firstReceivedMs=1444;
    op.original.available=op.original.receptionDifferenceAvailable=true;op.original.rawEstimateMs=-57;op.original.inferredLagMs=-57;
    RidLocationAgeInfo a;a.clockAmbiguous=a.gpiSuppressed=true;
    op.sourceGeneration=1;d.guard(1444,a,op);op.sourceGeneration=0;
    a.gpiSuppressed=false;d.guard(1501,a,op);CHECK(d.stats().sameEventRecovered==0); // Mismatched guard did not open a block.
    a.gpiSuppressed=true;d.guard(1502,a,op);
    e.reception=RidGpiReception::DUPLICATE;d.gpi(e);e.reception=RidGpiReception::REORDERED;d.gpi(e);
    e.eventUsable=false;e.reception=RidGpiReception::NEW_EVENT;e.observation=3;d.gpi(e);
    CHECK(d.stats().supersededBeforeRecovery==0&&d.stats().gpiNegativeCount==1);
    a.gpiSuppressed=false;d.guard(1503,a,op);CHECK(d.stats().sameEventRecovered==1);
    d.reset();d.gpi(event(4,1000,1000,0,0)); // Original lag zero, newer live anchor exposes negative estimate.
    op.observation=4;op.bootMs=op.firstReceivedMs=1000;op.original=RidLocationAgeCalculation();
    op.live.available=op.live.receptionDifferenceAvailable=true;op.live.rawEstimateMs=-40;op.live.inferredLagMs=-40;
    a.gpiSuppressed=true;d.guard(1000,a,op);CHECK(d.stats().gpiNegativeCount==1&&d.stats().lagMinMs==-40);
    // A stale/invalid guard does not start a new temporary-negative observation.
    d.reset();d.gpi(event(5,1000,1000,0,0));op.observation=5;a.timestampStale=true;d.guard(1000,a,op);
    a.timestampStale=false;a.gpiSuppressed=false;d.guard(1040,a,op);CHECK(d.stats().sameEventRecovered==0);
    d.reset();d.gpi(event(6,0,0,0,0));op=RidLocationAgeOperands();
    op.eventAvailable=op.sourceAvailable=true;op.systemId=op.componentId=1;op.observation=6;
    op.original.available=op.original.receptionDifferenceAvailable=true;
    op.original.anchorBootMs=UINT32_C(0x80000000);op.original.rawEstimateMs=INT32_MIN;
    op.original.inferredLagMs=INT32_MIN;a.gpiSuppressed=true;d.guard(0,a,op);
    CHECK(d.stats().timingAmbiguous==1&&d.stats().gpiNegativeCount==0&&d.stats().lagMinMs==0);
    a.gpiSuppressed=false;d.guard(1,a,op);CHECK(d.stats().sameEventRecovered==0);
}
#endif
int main()
{
    frozenCauses();
#if RID_TRANSPORT_DIAGNOSTIC
    event721();clocksResetAndBounds();reporting();missingOrUnrelated();
#endif
    std::printf("Transport diagnostic=%d L4=%d: %u checks, %u failures\n",RID_TRANSPORT_DIAGNOSTIC,RID_LOCATION_L4_DIAGNOSTIC,checks,failures);
    return failures?1:0;
}
