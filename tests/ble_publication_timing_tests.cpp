#define RID_SYSTEM_BLE_SCHEDULER_FIXTURES_ONLY
#include "system_ble_scheduler_tests.cpp"

namespace timing_tests
{
using Timing=RidBlePublicationTiming<4>;
Timing observer()
{
    Timing t;t.setDeadline(0,3000);t.setDeadline(1,1000);t.setDeadline(2,3000);t.setDeadline(3,3000);
    t.setShortGapLimit(250);return t;
}
RidBlePublicationIdentity id(uint64_t request)
{RidBlePublicationIdentity r;r.available=true;r.request=request;return r;}
void firstIntervalsAndBoundaries()
{
    auto t=observer();
    for(size_t i=0;i<4;++i)
    {
        auto s=t.snapshot(i,0);CHECK(s.startedCount==0&&!s.currentlyOverdue&&!s.sinceLastAvailable);
        t.record(i,id(0),0,true,0,0);s=t.snapshot(i,0);
        CHECK(s.startedCount==1&&s.intervalSampleCount==0&&s.lastStartedAvailable&&s.lastStartedMs==0);
        CHECK(!s.lastGapAvailable&&!s.currentlyOverdue&&s.sinceLastAvailable);
    }
    for(size_t i=0;i<4;++i)
    {
        const uint32_t limit=i==1?1000:3000;
        t.record(i,id(1),limit,true,limit,limit);auto s=t.snapshot(i,limit);
        CHECK(s.startedCount==2&&s.intervalSampleCount==1&&s.lastGapMs==limit);
        CHECK(s.minGapMs==limit&&s.maxGapMs==limit&&s.deadlineExceededCount==0);
        t.record(i,id(2),2*limit+1,true,2*limit+1,2*limit+1);s=t.snapshot(i,2*limit+1);
        CHECK(s.intervalSampleCount==2&&s.lastGapMs==limit+1&&s.deadlineExceededCount==1);
        t.record(i,id(3),2*limit+101,true,2*limit+101,2*limit+101);s=t.snapshot(i,2*limit+111);
        CHECK(s.startedCount==4&&s.intervalSampleCount==3&&s.minGapMs==100&&s.maxGapMs==limit+1);
        CHECK(s.currentTimeSinceLastStartedMs==10&&s.lastStartedMs==2*limit+101);
    }
    CHECK(t.snapshot(4,0).startedCount==0); // Invalid index cannot alias Basic.
    std::puts("PASS A-G: first/tick-zero baseline, independent four-type statistics, min/max and exact/over deadline boundaries");
}
void overdueAndWrap()
{
    auto t=observer();t.record(1,id(1),0,true,0,0);t.poll(1000);
    CHECK(!t.snapshot(1,1000).currentlyOverdue&&t.snapshot(1,1000).overdueEpisodeCount==0);
    for(uint32_t now=1001;now<=2000;++now)t.poll(now);
    auto s=t.snapshot(1,2000);CHECK(s.currentlyOverdue&&s.overdueEpisodeCount==1&&s.deadlineExceededCount==0);
    t.record(1,id(2),1990,true,2000,2000);t.poll(2000);s=t.snapshot(1,2000);
    CHECK(!s.currentlyOverdue&&s.deadlineExceededCount==1&&s.overdueEpisodeCount==1);
    t.poll(3000);CHECK(!t.snapshot(1,3000).currentlyOverdue);
    t.poll(3001);CHECK(t.snapshot(1,3001).overdueEpisodeCount==2);
    CHECK(t.snapshot(3,3001).startedCount==0&&!t.snapshot(3,3001).currentlyOverdue);
    auto w=observer();w.record(1,id(1),UINT32_MAX-500,true,UINT32_MAX-500,UINT32_MAX-500);
    w.record(1,id(2),490,true,499,499);s=w.snapshot(1,499);
    CHECK(s.lastGapMs==1000&&s.intervalSampleCount==1&&s.deadlineExceededCount==0);
    w.poll(1500);CHECK(w.snapshot(1,1500).overdueEpisodeCount==1);
    w.record(1,id(3),1499,true,1500,1500);s=w.snapshot(1,1500);
    CHECK(s.lastGapMs==1001&&s.deadlineExceededCount==1);
    CHECK(!w.snapshot(1,1499).sinceLastAvailable); // Future is not a fresh past tick.
    w.poll(uint32_t(1500U+UINT32_C(0x80000000)));
    CHECK(w.snapshot(1,1500).timeDomainAmbiguous&&!w.snapshot(1,1500).sinceLastAvailable);
    w.record(1,id(4),1501,true,1501,1501);s=w.snapshot(1,1501);
    CHECK(s.startedCount==4&&!s.lastGapAvailable&&s.intervalSampleCount==2);
    std::puts("PASS H-J: ongoing episodes latch once, completed misses remain separate, uint32 wrap and half-range ambiguity fail honestly");
}
void missingAndInvalidObservations()
{
    auto t=observer();t.record(1,id(1),10,true,10,10);
    t.record(1,id(1),10,true,10,20);auto s=t.snapshot(1,20);
    CHECK(s.startedCount==1&&s.excludedCount==1&&s.sinceLastAvailable);
    t.record(1,id(2),20,false,999999,20);s=t.snapshot(1,20);
    CHECK(s.startedCount==1&&s.excludedCount==2&&!s.sinceLastAvailable&&!s.overdueAvailable);
    t.record(1,id(2),20,true,20,20);s=t.snapshot(1,20);
    CHECK(s.startedCount==1&&s.excludedCount==3&&s.lastExclusion==RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST);
    t.record(1,id(3),30,true,30,30);s=t.snapshot(1,30);
    CHECK(s.startedCount==2&&s.intervalSampleCount==0&&!s.lastGapAvailable); // No bridge across unknown timing.
    t.record(1,id(4),40,true,41,40);s=t.snapshot(1,40);
    CHECK(s.lastExclusion==RidBleTimingExclusion::FUTURE_COMPLETION&&s.startedCount==2);
    t.record(1,id(5),41,true,40,41);s=t.snapshot(1,41);
    CHECK(s.lastExclusion==RidBleTimingExclusion::BEFORE_REQUEST&&s.startedCount==2);
    t.record(1,RidBlePublicationIdentity(),42,true,42,42);s=t.snapshot(1,42);
    CHECK(s.lastExclusion==RidBleTimingExclusion::MISSING_REQUEST&&s.excludedCount==6);
    auto zero=observer();zero.record(0,id(0),0,true,0,0);zero.record(0,id(1),0,true,0,0);
    CHECK(zero.snapshot(0,0).startedCount==2&&zero.snapshot(0,0).lastGapMs==0);
    CHECK(t.snapshot(3,100000).startedCount==0&&!t.snapshot(3,100000).currentlyOverdue);
    std::puts("PASS K/M: duplicate request, missing, future and before-request timing excluded without fabricated gaps or time substitution");
}
size_t index(uint8_t header){return header==0x52?2:header==0x42?3:header>>4;}
void compare(const RidBleBroadcaster& b,const scheduler_tests::Gap& gap,uint32_t now)
{
    std::vector<uint32_t> times[4];
    for(const auto& p:gap.starts)times[index(p.frame[6])].push_back(p.at);
    for(size_t i=0;i<4;++i)
    {
        const auto s=b.publicationStats(static_cast<RidBleMessageType>(i));
        CHECK(s.startedCount==times[i].size()&&s.excludedCount==0);
        CHECK(s.intervalSampleCount==(times[i].empty()?0:times[i].size()-1));
        if(times[i].empty()){CHECK(!s.currentlyOverdue&&!s.lastStartedAvailable);continue;}
        CHECK(s.lastStartedMs==times[i].back()&&s.currentTimeSinceLastStartedMs==uint32_t(now-times[i].back()));
        uint32_t minimum=UINT32_MAX,maximum=0,last=0;unsigned over=0;
        for(size_t j=1;j<times[i].size();++j)
        {
            last=uint32_t(times[i][j]-times[i][j-1]);minimum=std::min(minimum,last);maximum=std::max(maximum,last);
            if(last>(i==1?1000U:3000U))++over;
        }
        if(times[i].size()>1)CHECK(s.minGapMs==minimum&&s.maxGapMs==maximum&&s.lastGapMs==last);
        CHECK(s.deadlineExceededCount==over);
    }
}
void realSchedulerStatistics()
{
    scheduler_tests::baseline(); // Exact pre-B2 bytes/counters/order/times still required.
    for(unsigned permit=0;permit<2;++permit)
    {
        scheduler_tests::Rig r;r.source.allow=permit!=0;
        for(uint32_t now=3300;now<43300;now+=10)r.step(now);
        compare(r.b,r.gap,r.now);
        CHECK((r.b.publicationStats(RidBleMessageType::SYSTEM).startedCount>0)==(permit!=0));
#if RID_LOCATION_L4_DIAGNOSTIC
        CHECK(r.diagnostic.dropped()>0); // Statistics do not live in the trace ring.
#endif
    }
    // Actual production TX OFF, not just a denied mock.
    Fixture f;f.flight();scheduler_tests::Gap gap;RidSystemBleProvider off(f.pairing);
    RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
    b.setLocationObserver(&f.pairing);b.setSystemProvider(&off);CHECK(b.begin(3300));
    for(uint32_t now=3300;now<23300;now+=10)
    {
        scheduler_tests::telemetry(f,now);gap.now=now;auto l=scheduler_tests::locationContext(f);auto c=scheduler_tests::systemContext(f);
        b.update(now,f.state,f.guard,&l,&c);
    }
    compare(b,gap,23290);CHECK(scheduler_tests::fingerprint(gap)==UINT64_C(2935099012226779302));
    auto sys=b.publicationStats(RidBleMessageType::SYSTEM);
    CHECK(sys.startedCount==0&&!sys.currentlyOverdue&&sys.overdueEpisodeCount==0);
    std::puts("PASS B/C/O-S: actual authorized host System and default OFF counts, raw callback timestamps, unchanged trace fingerprints and L4 overflow isolation");
}
void firstRequest(scheduler_tests::Rig& r)
{r.step(3300);r.step(3310);CHECK(r.gap.calls.back().second=='A'&&r.gap.data[6]==0x12);}
void callbackLifecycle()
{
    {
        scheduler_tests::Rig r;firstRequest(r);r.gap.stalled=int(RidBleEventType::STARTED);r.step(3370);
        CHECK(r.b.publicationStats(RidBleMessageType::LOCATION).startedCount==0);
        r.gap.stalled=-1;r.step(3380);const auto s=r.b.publicationStats(RidBleMessageType::LOCATION);
        CHECK(s.startedCount==1&&s.lastStartedMs==3320&&s.currentTimeSinceLastStartedMs==60);
    }
    for(unsigned fault=0;fault<5;++fault)
    {
        scheduler_tests::Rig r;firstRequest(r);auto& e=r.gap.pending.front().event;
        if(fault==0)e.status=83;
        if(fault==1)e.timeAvailable=false;
        if(fault==2)e.completedMs=3309;
        if(fault==3)e.completedMs=3321;
        if(fault==4){r.step(4300);CHECK(!r.b.healthy());}
        else r.step(3320);
        const auto s=r.b.publicationStats(RidBleMessageType::LOCATION);
        CHECK(s.startedCount==0&&s.intervalSampleCount==0);
        if(fault>=1&&fault<=3)
        {
            CHECK(s.excludedCount==1&&r.b.diagnostics(r.now).successfulUpdates==(fault==1?1U:0U));
            if(fault>=2)CHECK(!r.b.healthy()&&r.gap.calls.back().second=='S'); // B4B rejects invalid timed ACKs.
        }
    }
    {
        scheduler_tests::Rig r;firstRequest(r);r.step(3320);
        r.gap.pending.push_front({{RidBleEventType::STARTED,0,3330,true},3320});r.step(3330);
        CHECK(!r.b.healthy());auto s=r.b.publicationStats(RidBleMessageType::LOCATION);
        CHECK(s.startedCount==1&&s.intervalSampleCount==0);
        r.step(5000);s=r.b.publicationStats(RidBleMessageType::LOCATION);
        CHECK(s.currentlyOverdue&&s.overdueEpisodeCount==1);r.step(5010);
        CHECK(r.b.publicationStats(RidBleMessageType::LOCATION).overdueEpisodeCount==1);
    }
    {
        scheduler_tests::Rig r;firstRequest(r);r.step(3320);
        while(r.gap.calls.back().second!='S')r.next();
        CHECK(r.b.publicationStats(RidBleMessageType::LOCATION).startedCount==1);
        r.next();CHECK(r.b.publicationStats(RidBleMessageType::LOCATION).startedCount==1);
    }
    {
        scheduler_tests::Rig r;r.untilCall('A');r.source.allow=false;r.next();
        CHECK(r.b.publicationStats(RidBleMessageType::SYSTEM).startedCount==0);
    }
    std::puts("PASS K-N: original delayed/missing timing and raw exclusions retained; B4B faults/stops before consuming a counter for malformed timed ACKs");
}
void legitimateShortGap()
{
    Fixture f;f.flight();scheduler_tests::Gap gap;gap.delayMs=5;
    RidBleBroadcaster b(gap,RidBasicIdV1());b.setLocationObserver(&f.pairing);CHECK(b.begin(4155));
    for(uint32_t now=4155;now<=4215;now+=5)
    {
        // Real fresh GPI arrives before the frozen original sample expires.
        if(now==4195)f.position(now);
        f.tick(now);CHECK(f.guard.receiveAgeAvailable&&f.guard.receiveAgeMs<1000);
        gap.now=now;auto context=scheduler_tests::locationContext(f);
        b.update(now,f.state,f.guard,&context);
    }
    CHECK(gap.starts.size()==2&&gap.starts[0].at==4165&&gap.starts[1].at==4215);
    const auto stat=b.publicationStats(RidBleMessageType::LOCATION);const auto& shortGap=b.lastShortPublicationGap();
    CHECK(stat.startedCount==2&&stat.intervalSampleCount==1&&stat.minGapMs==50&&stat.maxGapMs==50);
    CHECK(shortGap.available&&shortGap.gapMs==50&&shortGap.previousCompletedMs==4165&&shortGap.currentCompletedMs==4215);
    CHECK(shortGap.previous.locationSelectionAvailable&&shortGap.previous.locationSelection==1&&shortGap.current.locationSelection==2);
    CHECK(shortGap.previous.request!=shortGap.current.request&&shortGap.previousStop.reason==RidBleTimingStop::LOCATION_REVOKED);
    CHECK(shortGap.previousStop.requestedMs==4200&&shortGap.previousStop.detail==static_cast<uint8_t>(RidBleLocationRejection::SELECTED_EXPIRED));
    CHECK(shortGap.previous.staticAvailability==0&&shortGap.current.staticAvailability==0);
    std::puts("REPRO50: actual MAVLink/L4-B STARTED=4165/4215 selections=1/2; STOP=4200 LOCATION_REVOKED/SELECTED_EXPIRED; live GPI fresh; static IDs absent (device cause unproven)");
    std::puts("PASS T: genuine 50-ms interval from distinct selections in the production selected-event path, without changing freshness/dwell/scheduling");
}

}
int main()
{
    timing_tests::firstIntervalsAndBoundaries();timing_tests::overdueAndWrap();timing_tests::missingAndInvalidObservations();
    timing_tests::realSchedulerStatistics();timing_tests::callbackLifecycle();timing_tests::legitimateShortGap();
    std::printf("BLE publication timing: %u assertions, %u parsed MAVLink frames, %u failures; L4=%d\n",assertions,frames,failures,RID_LOCATION_L4_DIAGNOSTIC);
    return failures?1:0;
}
