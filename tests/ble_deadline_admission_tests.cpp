#define RID_SYSTEM_LAB_TX_FIXTURES_ONLY
#include "system_lab_tx_tests.cpp"
#include "fixtures/RidBleDeadlineAdmissionRejected.h"

namespace restoration_tests
{
using namespace lab_tx_tests;
using Admission=RidBleDeadlineAdmission;
using Reason=RidBleAdmissionReason;
void profile(Admission& a,uint32_t now,uint32_t configure=20,uint32_t start=20,uint32_t stop=20,
             uint32_t loop=10,uint32_t update=2,uint32_t configs=1)
{
    a.record(Admission::CONFIGURE,configure,now);a.record(Admission::START,start,now);
    a.record(Admission::STOP,stop,now);a.record(Admission::LOOP,loop,now);
    a.record(Admission::UPDATE,update,now);a.record(Admission::LOCATION_CONFIGURATIONS,configs,now);
}
void boundaries()
{
    Admission absent;
    CHECK(absent.evaluate(10,10,false,0,250).reason==Reason::BASELINE_UNAVAILABLE);
    CHECK(absent.evaluate(10,10,true,0,250).reason==Reason::PROFILE_UNAVAILABLE);
    for(uint32_t age:{260U,619U,620U,749U,751U,950U,1000U,1001U})
    {
        Admission a;profile(a,age);
        const auto d=a.evaluate(age,age,true,0,250);
        CHECK(d.ageAvailable&&d.locationAgeMs==age&&d.serviceBudgetMs==381);
        CHECK(d.admitted==(age<=619));CHECK(d.slackMs==(age<1000?1000-age:0));
        if(age>=1000)CHECK(d.reason==Reason::DEADLINE_EXPIRED);
    }
    Admission live;profile(live,620);
    auto d=live.evaluate(590,620,true,0,250);
    CHECK(!d.admitted&&d.locationAgeMs==620&&d.slackMs==380&&d.snapshotMs==590&&d.processedMs==620);
    Admission zero;profile(zero,0);CHECK(zero.evaluate(UINT32_MAX,0,true,0,250).admitted);
    Admission interleaving;profile(interleaving,94817);
    d=interleaving.evaluate(94816,94817,true,94817,250);
    CHECK(d.admitted&&d.locationAgeMs==0&&d.locationCompletedMs==94817&&d.processedMs==94817);
    Admission wrap;profile(wrap,UINT32_MAX-100);
    d=wrap.evaluate(158,159,true,UINT32_MAX-100,250);
    CHECK(d.admitted&&d.locationAgeMs==260);
    for(uint32_t invalid:{UINT32_C(0x80000000),1U})
    {Admission a;profile(a,0);CHECK(a.evaluate(0,0,true,invalid,250).reason==Reason::CLOCK_AMBIGUOUS);}
    Admission future;profile(future,50);CHECK(future.evaluate(51,50,true,0,250).reason==Reason::CLOCK_AMBIGUOUS);
    Admission moving;profile(moving,300,20,20,20,10,2,2);
    d=moving.evaluate(300,300,true,0,250);CHECK(d.serviceBudgetMs==405&&d.admitted&&d.locationConfigurations==2);
    Admission extreme;profile(extreme,0,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX);
    d=extreme.evaluate(0,0,true,0,250);CHECK(!d.admitted&&d.budgetSaturated&&d.serviceBudgetMs==UINT64_MAX);
    std::puts("PASS historical rejected B4C estimator boundaries: 749/751, exact slack equality, near/over deadline, fresh P vs saved E, valid zero/wrap, half-range, moving CFG and overflow saturation");
}
void history()
{
    Admission a;profile(a,0,20,20,20,720);
    CHECK(!a.evaluate(300,300,true,0,250).admitted);
    profile(a,1000);CHECK(!a.evaluate(1000,1000,true,700,250).admitted);
    profile(a,2000);auto d=a.evaluate(2000,2000,true,1700,250);
    CHECK(d.admitted&&d.loopMs==10&&d.serviceBudgetMs==381);
    d=a.evaluate(4000,4000,true,3700,250);CHECK(!d.admitted&&d.reason==Reason::PROFILE_UNAVAILABLE);
    a.observe(Admission::CONFIGURE,5000,4999);
    CHECK(a.evaluate(4999,4999,true,4900,250).reason==Reason::PROFILE_UNAVAILABLE);
    std::puts("PASS historical single-outlier expiry characterization; recurrent-cost starvation is covered separately");
}

void rejectedFixedPoint()
{
    // Historical evidence only: the production broadcaster must not use this.
    for(uint32_t now:{490U,980U,1470U})
    {
        Admission rejected;profile(rejected,now,80,80,80,10,0,1);
        const auto d=rejected.evaluate(now,now,true,now-330,250);
        CHECK(!d.admitted&&d.serviceBudgetMs==671&&d.slackMs==670);
        CHECK(d.reason==Reason::INSUFFICIENT_SLACK);
    }
    std::puts("PASS historical counterexample: B4C budget671/slack670 rejects each otherwise feasible 80-ms opportunity; estimator is host-only");
}

struct ConstantGap:public RidBleTransport
{
    struct Pending{RidBleTransportEvent event;uint32_t requested;};
    uint32_t now=0,delay=80;Frame data{};
    std::deque<Pending> pending;std::vector<Publication> publications;
    std::vector<std::pair<uint32_t,char>> operations;
    bool active=false;uint32_t lastStarted=0;
    uint32_t publicationNowMs()const override{return now;}
    int32_t begin()override{return 0;}
    void request(RidBleEventType t,char op)
    {CHECK(pending.empty());operations.push_back({now,op});pending.push_back({{t,0,now+delay,true},now});}
    int32_t configure(const uint8_t* p,size_t n)override
    {CHECK(!active&&n==31);std::memcpy(data.data(),p,31);request(RidBleEventType::CONFIGURED,'C');return 0;}
    int32_t start()override
    {CHECK(!active);request(RidBleEventType::STARTED,'A');return 0;}
    int32_t stop()override
    {
        CHECK(active);const uint32_t age=now-lastStarted;
        CHECK(age>=250&&age<260); // 250-ms dwell, with less than one 10-ms poll of overshoot.
        request(RidBleEventType::STOPPED,'S');return 0;
    }
    bool poll(RidBleTransportEvent& e)override
    {
        if(pending.empty()||uint32_t(now-pending.front().requested)<delay)return false;
        e=pending.front().event;pending.pop_front();e.processingTimeAvailable=true;e.processingMs=now;
        if(e.type==RidBleEventType::STARTED){CHECK(!active);active=true;lastStarted=e.completedMs;publications.push_back({e.completedMs,data});}
        if(e.type==RidBleEventType::STOPPED){CHECK(active);active=false;}
        return true;
    }
};

const RidBleMessageType TYPES[]={RidBleMessageType::LOCATION,RidBleMessageType::BASIC_ID,
    RidBleMessageType::OPERATOR_ID,RidBleMessageType::SYSTEM};
struct Expected{uint64_t count[4];uint32_t gap[4];};
void statistics(const char* name,RidBleBroadcaster& b,const std::vector<Publication>& publications,
                uint32_t origin,const Expected& expected,bool system,bool exactDwell=false,
                const std::vector<std::pair<uint32_t,char>>* operations=nullptr)
{
    unsigned counts[6]={};uint32_t first[6]={};bool seen[6]={};
    const unsigned without[]={1,0,1,5},with[]={1,0,1,5,1,4};
    for(size_t i=0;i<publications.size();++i)
    {
        const auto& p=publications[i];const unsigned type=p.frame[6]>>4;
        CHECK(type==(system?with[i%6]:without[i%4]));
        CHECK(p.frame.size()==31&&p.frame[0]==0x1e&&p.frame[1]==0x16&&p.frame[2]==0xfa&&p.frame[3]==0xff&&p.frame[4]==0x0d);
        CHECK(p.frame[6]==0x02||p.frame[6]==0x12||p.frame[6]==0x52||(system&&p.frame[6]==0x42));
        CHECK(p.frame[5]==static_cast<uint8_t>(counts[type]++));
        if(!seen[type]){seen[type]=true;first[type]=p.at-origin;}
    }
    CHECK(seen[0]&&seen[1]&&seen[5]);CHECK(seen[4]==system);
    // A zero interval count must not conceal complete first-publication starvation.
    CHECK(first[1]<=1000&&first[0]<=3000&&first[5]<=3000);
    if(system)CHECK(first[4]<=3000);
    if(operations)
    {
        char phase='S';size_t pub=0;uint32_t start=0;
        for(const auto& op:*operations)
        {
            if(op.second=='C'){CHECK(phase=='S'||phase=='C');phase='C';}
            if(op.second=='A')
            {
                CHECK(phase=='C');phase='A';
                if(pub<publications.size())start=publications[pub++].at;
            }
            if(op.second=='S')
            {
                CHECK(phase=='A');phase='S';
                if(exactDwell)CHECK(uint32_t(op.first-start)>=250);
            }
        }
    }
    CHECK(b.healthy());std::printf("R1 %s",name);
    for(size_t i=0;i<4;++i)
    {
        const auto p=b.publicationStats(TYPES[i]);const unsigned wire=i==0?1:i==1?0:i==2?5:4;
        CHECK(p.startedCount==expected.count[i]&&p.maxGapMs==expected.gap[i]);
        CHECK(p.startedCount==counts[wire]&&p.excludedCount==0);
        if(expected.count[i])CHECK(p.intervalSampleCount==p.startedCount-1);
        std::printf(" %s=%llu/max%u/first",RidBleBroadcaster::messageName(TYPES[i]),
            static_cast<unsigned long long>(p.startedCount),p.maxGapMs);
        if(seen[wire])std::printf("%u",first[wire]);else std::printf("NA");
    }
    std::puts("");
}
void constantLatency()
{
    for(uint32_t delay:{75U,79U,80U,81U})
    {
        ConstantGap gap;gap.delay=delay;RidBleBroadcaster b(gap,identity(),RidOperatorIdType::OPERATOR_ID,"VN.OP2026840001");
        DroneStateV1 s;s.positionValid=true;s.latitudeDeg=-35.3633513;s.longitudeDeg=149.1652409;
        s.operationalStatusValid=true;s.operationalStatus=RidOperationalStatus::AIRBORNE;
        CHECK(!s.locationTimestampValid); // Stable payload isolates service/scheduling; no UTC fabricated.
        CHECK(b.begin(0));for(uint32_t at=0;at<95000;at+=10){gap.now=at;b.update(at,s);}
        const Expected e=delay<=80?Expected{{97,49,48,0},{980,1960,1960,0}}:Expected{{92,46,45,0},{1040,2080,2080,0}};
        char name[32];std::snprintf(name,sizeof(name),"constant_%ums",delay);
        statistics(name,b,gap.publications,0,e,false,true,&gap.operations);
        const auto loc=b.publicationStats(RidBleMessageType::LOCATION);
        CHECK((loc.deadlineExceededCount==0)==(delay<=80));
        if(delay==81)std::puts("EXPECTED WARNING: 81-ms GAP with 10-ms polling retains B4B Location max1040ms; rollback is not a hard deadline guarantee");
        // Exact first publications distinguish restored progress from no-baseline maxGap=0.
        const uint32_t rounded=((delay+9)/10)*10;
        const uint32_t period=delay<=80?490:520;
        CHECK(gap.publications[0].at==delay+rounded);
        CHECK(gap.publications[1].at==delay+rounded+period);
        CHECK(gap.publications[3].at==delay+rounded+3*period);
    }
}
void periodicPauses(uint32_t pause,uint32_t period,bool configured)
{
    Rig r(configured,10);uint32_t nextPause=period,at=3300;
    while(at<98300)
    {
        r.step(at);uint32_t next=r.f.processing.publicationNowMs()+10;
        if(at-3300>=nextPause){next+=pause;nextPause+=period;}at=next;
    }
    const bool system=ENABLED&&configured;
    const Expected e=pause==150?
        (system?Expected{{148,50,49,49},{720,1990,1990,1990}}:Expected{{148,74,74,0},{720,1430,1430,0}}):
        (system?Expected{{167,56,55,55},{760,1880,1880,1880}}:Expected{{167,83,83,0},{760,1320,1320,0}});
    char name[64];std::snprintf(name,sizeof(name),"pause%u_every%u_system%s",pause,period,system?"YES":"NO");
    statistics(name,r.b,r.gap.publications,3300,e,system,true,&r.gap.operations);
    for(auto type:TYPES)CHECK(r.b.publicationStats(type).deadlineExceededCount==0);
    CHECK(acceptedSystems()==e.count[3]);
    // The real parser, independent Location guard and provider all remain active.
    CHECK(r.f.adapter.locationApplicability().observed&&r.f.tracker.isLocked());
}
void delayedRefresh()
{
    Rig r(false,10);bool injected=false;
    r.gap.beforeDelivery=[&](RidBleEventType t)
    {
        if(!injected&&t==RidBleEventType::STOPPED&&r.gap.data[6]==0x02){injected=true;r.gap.delayMs=600;}
        else if(injected&&t==RidBleEventType::CONFIGURED)r.gap.delayMs=10;
    };
    for(uint32_t t=3300;t<23300;t+=10)r.step(t);
    CHECK(injected);const Expected e={{35,18,17,0},{1160,1720,1120,0}};
    statistics("one_600ms_location_configure",r.b,r.gap.publications,3300,e,false,true,&r.gap.operations);
    CHECK(r.b.publicationStats(RidBleMessageType::LOCATION).deadlineExceededCount==1);
    CHECK(r.b.publicationStats(RidBleMessageType::BASIC_ID).deadlineExceededCount==0);
    CHECK(r.gap.publications[0].at==3320&&r.gap.publications[1].at==3600);
    CHECK(r.gap.publications[2].at==4480&&r.gap.publications[3].at==4760);
    std::puts("EXPECTED WARNING: finite600ms config plus dynamic Location refresh retains1160ms Location gap, but Basic max1720ms and Operator1120ms; no repeated admission deferral");
}
}
int main()
{
    restoration_tests::boundaries();restoration_tests::history();restoration_tests::rejectedFixedPoint();
    restoration_tests::constantLatency();
    for(bool configured:{false,true})
    {
        restoration_tests::periodicPauses(150,500,configured);
        restoration_tests::periodicPauses(200,5000,configured);
    }
    restoration_tests::delayedRefresh();
    lab_tx_tests::baselineAndRotation(); // Exact original 10/30-ms fingerprints, 3/4-type rotation and counters.
    lab_tx_tests::lifecycle();           // Candidate retirement/revocation and delayed/duplicate completion handling.
    lab_tx_tests::coherentCallbacks();   // Exact R94803/C94817/E94816/P94817 pairing/System ordering.
    std::printf("BLE baseline restoration: %u assertions, %u failures; prep=%d TX=%d optIn=%d L4=%d\n",
        assertions,failures,RID_SYSTEM_LAB_POLICY,RID_SYSTEM_BLE_TX_MODE,RID_SYSTEM_BLE_LAB_TX_OPT_IN,RID_LOCATION_L4_DIAGNOSTIC);
    return failures?1:0;
}
