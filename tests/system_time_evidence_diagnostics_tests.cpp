#include "RidSystemTimeEvidenceDiagnostics.h"
#include "MavlinkAdapter.h"
#include "RidLocationAgeMonitor.h"
#include "RidLocationMapper.h"
#include "RidLocationEncoder.h"
#include <cstdio>
#include <cstring>
#include <string>

#ifndef EXPECT_DIAGNOSTIC
#define EXPECT_DIAGNOSTIC 0
#endif
static_assert(RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC==EXPECT_DIAGNOSTIC,"unexpected default");
unsigned checks=0,failures=0,parsedFrames=0;
#define CHECK(x) do { ++checks;if(!(x)){++failures;std::printf("FAIL %d: %s\n",__LINE__,#x);} } while(0)
mavlink_message_t systemMessage(uint64_t utc,uint32_t boot,uint8_t sys=1)
{ mavlink_system_time_t s={};s.time_unix_usec=utc;s.time_boot_ms=boot;mavlink_message_t m;mavlink_msg_system_time_encode(sys,1,&m,&s);return m; }
mavlink_message_t gpsMessage(uint64_t time,uint8_t fix=3,uint8_t sys=1)
{
    mavlink_gps_raw_int_t g={};g.time_usec=time;g.fix_type=fix;g.alt_ellipsoid=587000;
    g.h_acc=1000;g.v_acc=2000;g.vel_acc=100;g.satellites_visible=12;
    mavlink_message_t m;mavlink_msg_gps_raw_int_encode(sys,1,&m,&g);return m;
}
mavlink_message_t positionMessage(uint32_t boot,uint8_t sys=1)
{
    mavlink_global_position_int_t g={};g.time_boot_ms=boot;g.lat=-353633513;g.lon=1491652409;
    g.alt=600000;g.relative_alt=10000;g.vx=100;g.hdg=13500;
    mavlink_message_t m;mavlink_msg_global_position_int_encode(sys,1,&m,&g);return m;
}
bool parse(const mavlink_message_t& m,mavlink_message_t& out,bool corrupt=false)
{
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];const unsigned n=mavlink_msg_to_send_buffer(bytes,&m);
    if(corrupt)bytes[n-1]^=1;
    mavlink_status_t status={};bool got=false;
    for(unsigned i=0;i<n;++i)if(mavlink_parse_char(MAVLINK_COMM_0,bytes[i],&out,&status))got=true;
    if(got)++parsedFrames;
    return got;
}
RidGpiApplicabilityContext context(uint8_t sys=1,uint64_t clock=1,uint64_t life=1)
{ RidGpiApplicabilityContext c;c.available=true;c.systemId=sys;c.componentId=1;c.clockGeneration=clock;c.lifecycleGeneration=life;return c; }
void identity(RidGpiApplicabilityContext& c,const RidLocationApplicabilityInput& in)
{
    c.event.valid=true;c.event.systemId=in.systemId;c.event.componentId=in.componentId;
    c.event.observation=in.observation;c.event.clockGeneration=c.clockGeneration;c.event.lifecycleGeneration=c.lifecycleGeneration;
    c.event.bootMs=in.bootMs;c.event.firstReceivedMs=in.receivedMs;
}

// Run identical actual parser/adapter/mapper code with and without the observer.
uint64_t controlReplay()
{
    DroneStateV1 state;MavlinkAdapter adapter(state);RidLocationAgeMonitor ages;
#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
    RidSystemTimeEvidenceDiagnostics diagnostic;
#endif
    uint64_t hash=UINT64_C(1469598103934665603);
    const auto mix=[&](uint64_t v){for(unsigned i=0;i<8;++i){hash^=(v>>(i*8))&255;hash*=UINT64_C(1099511628211);}};
    const auto receive=[&](const mavlink_message_t& msg,uint32_t rx){
        mavlink_message_t m;CHECK(parse(msg,m));adapter.handleMessage(m,rx);
        if(m.msgid==MAVLINK_MSG_ID_SYSTEM_TIME)ages.observeSystemTime(mavlink_msg_system_time_get_time_boot_ms(&m),rx);
        if(m.msgid==MAVLINK_MSG_ID_GLOBAL_POSITION_INT)ages.observePosition(adapter.locationApplicability());
#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
        auto c=context();identity(c,adapter.locationApplicability());c.utc=adapter.utcEvidence(rx);
        diagnostic.observe(m,rx,adapter.locationApplicability(),c,adapter.locationSourceGeneration(),adapter.locationClockGeneration());
#endif
        adapter.updateFreshness(rx);const auto age=ages.snapshot(rx);
        const auto mapped=RidLocationMapper().map(RidLocationAgeMonitor::forAdvertising(state,age));
        uint8_t payload[25];RidLocationEncoder().encode(mapped,payload);for(auto b:payload)mix(b);
        const auto e=adapter.utcEvidence(rx);mix(state.locationTimestampUtcUs);mix(state.locationTimestampValid);
        mix(e.referenceUtcUs);mix(e.referenceReceivedMs);mix(static_cast<unsigned>(e.state));
        mix(static_cast<unsigned>(e.sourceQuality));mix(adapter.locationApplicability().receivedMs);
        mix(adapter.locationApplicability().observation);mix(adapter.locationSourceGeneration());mix(adapter.locationClockGeneration());
        CHECK(e.sourceQuality==RidUtcSourceQuality::UNVERIFIED);
    };
    const uint64_t epoch=UINT64_C(1700000000000000);
    for(uint32_t t=0;t<=6000;t+=500){
        if(t%1000==0)receive(systemMessage(epoch+uint64_t(t)*1000,t),t);
        receive(gpsMessage(t==0?0:t%2000==0?UINT64_MAX:uint64_t(t)*1000),t+1);
        receive(positionMessage(t),t+2);receive(positionMessage(t),t+10); // immutable duplicate.
    }
    adapter.updateFreshness(12000);const auto last=adapter.utcEvidence(12000);
    mix(state.locationTimestampValid);mix(static_cast<unsigned>(last.state));
    CHECK(last.state==RidUtcEvidenceState::STALE);CHECK(!state.locationTimestampValid);
    return hash;
}

#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
using Diagnostic=RidSystemTimeEvidenceDiagnostics;
RidLocationApplicabilityInput event(uint64_t id,uint32_t boot,uint32_t rx,uint64_t source=1,uint8_t sys=1)
{
    RidLocationApplicabilityInput e;e.observed=e.positionAccepted=e.eventUsable=true;
    e.reception=RidGpiReception::NEW_EVENT;e.systemId=sys;e.componentId=1;e.observation=id;e.sourceGeneration=source;
    e.bootMs=boot;e.receivedMs=e.latestReceivedMs=rx;e.utcValid=true;e.utcUs=UINT64_C(1700000000001234);
    e.anchor.available=e.anchor.valid=true;e.anchor.systemId=sys;e.anchor.componentId=1;
    e.anchor.utcUs=UINT64_C(1700000000000000);e.anchor.bootMs=0;e.anchor.receivedMs=0;return e;
}
void send(Diagnostic& d,const mavlink_message_t& wire,uint32_t rx,const RidGpiApplicabilityContext& c=context(),
    uint64_t source=1,uint64_t utc=1,const RidLocationApplicabilityInput& in=RidLocationApplicabilityInput())
{ mavlink_message_t m;CHECK(parse(wire,m));d.observe(m,rx,in,c,source,utc); }
void gpi(Diagnostic& d,uint64_t id,uint32_t boot,uint32_t rx,uint64_t source=1,uint64_t utc=1,uint64_t clock=1,uint8_t sys=1)
{ const auto e=event(id,boot,rx,source,sys);auto c=context(sys,clock);identity(c,e);send(d,positionMessage(boot,sys),rx,c,source,utc,e); }
std::string report(Diagnostic& d)
{
    std::string text;size_t n=0;unsigned lines=0;
    while(const char* line=d.reportLine(n)){
        CHECK(n>0 && n<128 && line[n-1]=='\n' && !std::strstr(line,"FORMAT_ERROR"));
        text.append(line,n);++lines;d.consumeReportLine();
    }
    CHECK(lines==16);return text;
}
void domainsAndRaw()
{
    CHECK(Diagnostic::classify(0)==RidTimeDomain::UNKNOWN);
    CHECK(Diagnostic::classify(1)==RidTimeDomain::BOOT_CANDIDATE);
    CHECK(Diagnostic::classify(Diagnostic::BOOT_MAX_US)==RidTimeDomain::BOOT_CANDIDATE);
    CHECK(Diagnostic::classify(Diagnostic::BOOT_MAX_US+1)==RidTimeDomain::UNKNOWN);
    CHECK(Diagnostic::classify(Diagnostic::UNIX_MIN_US-1)==RidTimeDomain::UNKNOWN);
    CHECK(Diagnostic::classify(Diagnostic::UNIX_MIN_US)==RidTimeDomain::UNIX_CANDIDATE);
    CHECK(Diagnostic::classify(Diagnostic::UNIX_MAX_US)==RidTimeDomain::UNIX_CANDIDATE);
    CHECK(Diagnostic::classify(Diagnostic::UNIX_MAX_US+1)==RidTimeDomain::UNKNOWN);
    CHECK(Diagnostic::classify(UINT64_MAX)==RidTimeDomain::UNKNOWN);
    Diagnostic d;CHECK(!d.gps().seen);
    send(d,gpsMessage(0),0);send(d,gpsMessage(0),1);
    CHECK(d.gps().seen && d.gps().rawUs==0 && d.gps().receivedMs==1);
    CHECK(d.stats().gpsZero==2 && d.stats().gpsUnknown==2 && d.stats().gpsRepeated==1);
    send(d,gpsMessage(1000),2);send(d,gpsMessage(2000),3);
    CHECK(d.gps().progress.deltaAvailable && d.gps().progress.delta==1000);
    send(d,gpsMessage(1500,4),4);CHECK(d.gps().progress.step==RidTimeStep::BACKWARD && d.stats().gpsBackward==1);
    send(d,gpsMessage(Diagnostic::UNIX_MIN_US),5);CHECK(d.gps().domain==RidTimeDomain::UNIX_CANDIDATE);
    CHECK(!d.gps().progress.deltaAvailable && d.stats().gpsDomainChanges==2);
    send(d,gpsMessage(UINT64_MAX),6);CHECK(d.gps().rawUs==UINT64_MAX && d.stats().gpsUnknown==3);
    send(d,systemMessage(UINT64_MAX,123),7);CHECK(d.system().unixUs==UINT64_MAX && d.system().bootMs==123);
    // Arbitrary/nonzero UTC is recorded, never converted into quality evidence.
}
void immutableAndProgress()
{
    Diagnostic d;gpi(d,1,0,0);CHECK(d.stats().gpiWithoutChangedGps==1);
    send(d,systemMessage(UINT64_C(1700000000000000),100),100);
    send(d,gpsMessage(100000),101);gpi(d,2,200,201);
    CHECK(d.stats().gpiWithoutChangedGps==1 && d.gpi().pairingIdentityMatches);
    const auto original=d.gpi();send(d,gpsMessage(100000),210);send(d,systemMessage(UINT64_C(1700000001000000),1100),220);
    auto duplicate=original.location;duplicate.reception=RidGpiReception::DUPLICATE;duplicate.latestReceivedMs=221;
    send(d,positionMessage(200),221,context(),1,1,duplicate);
    CHECK(d.stats().gpiCount==2 && d.gpi().location.receivedMs==201);
    duplicate=original.location;send(d,positionMessage(200),201,context(),1,1,duplicate); // repeated observer delivery.
    CHECK(d.stats().gpiCount==2 && d.gpi().location.anchor==original.location.anchor);
    CHECK(d.gpi().location.utcUs==original.location.utcUs);
    gpi(d,3,300,301);CHECK(d.stats().gpiWithoutChangedGps==2); // New GPS message, unchanged numeric tag.
    CHECK(d.gpi().progress.delta==100 && d.gpi().progress.rxDeltaMs==100);
    send(d,gpsMessage(0),302);gpi(d,4,400,401);CHECK(d.stats().gpiWithoutChangedGps==3);
    send(d,gpsMessage(UINT64_MAX),402);gpi(d,5,500,501);CHECK(d.stats().gpiWithoutChangedGps==4);
    send(d,gpsMessage(Diagnostic::UNIX_MIN_US+501000),502);gpi(d,6,600,601);
    CHECK(d.stats().gpiWithoutChangedGps==4 && d.gpi().location.utcUs==original.location.utcUs);
    mavlink_message_t invalid;const auto before=d.stats().gpsCount;
    CHECK(!parse(gpsMessage(900),invalid,true));CHECK(d.stats().gpsCount==before);
}
void transitionsAndBoundaries()
{
    Diagnostic d;send(d,gpsMessage(100),0);gpi(d,1,1,1);
    const auto oldGps=d.gps();gpi(d,2,2,2,1,2,1); // UTC epoch changes; no old GPS tag reused.
    CHECK(d.stats().contextChanges==1 && d.stats().gpiWithoutChangedGps==1);
    CHECK(d.gps().context.utcGeneration==oldGps.context.utcGeneration);
    gpi(d,3,3,3,2,2,1);gpi(d,4,4,4,2,2,2);gpi(d,5,5,5,2,2,2,2);
    CHECK(d.stats().contextChanges==4 && !d.gpi().progress.deltaAvailable);
    d.reset();send(d,systemMessage(1,UINT32_MAX-4),UINT32_MAX-4);send(d,systemMessage(2,5),5);
    CHECK(d.system().progress.step==RidTimeStep::WRAP_AMBIGUOUS && d.stats().systemBootAmbiguous==1);
    CHECK(d.system().progress.rxDeltaAvailable && d.system().progress.rxDeltaMs==10);
    send(d,systemMessage(3,UINT32_C(0x80000005)),6);CHECK(d.stats().systemBootAmbiguous==2);
    send(d,systemMessage(4,100),5);CHECK(d.stats().rxAmbiguous==1 && !d.system().progress.rxDeltaAvailable);
    d.reset();gpi(d,1,UINT32_MAX-4,UINT32_MAX-4);gpi(d,2,5,5);
    CHECK(d.stats().gpiBootAmbiguous==1 && d.gpi().progress.rxDeltaMs==10);
    d.reset();send(d,gpsMessage(1),0);send(d,gpsMessage(2),UINT32_C(0x80000000));
    CHECK(d.stats().rxAmbiguous==1 && !d.gps().progress.rxDeltaAvailable);
    auto& n=const_cast<RidTimeEvidenceStats&>(d.stats());n.gpsCount=UINT64_MAX;n.gpsZero=UINT64_MAX;
    send(d,gpsMessage(0),UINT32_C(0x80000001));CHECK(n.gpsCount==UINT64_MAX && n.gpsZero==UINT64_MAX && n.saturated);
    d.reset();CHECK(d.stats().gpsCount==0 && !d.stats().saturated && !d.gps().seen && !d.gpi().seen);
}
void reports()
{
    Diagnostic d;size_t length=1;CHECK(!d.reportLine(length) && length==0);
    CHECK(!d.reportDue(0) && !d.reportDue(9999) && d.reportDue(10000));
    d.queueReport(10000,RidUtcEvidenceInfo());const auto missing=report(d);
    CHECK(missing.find("GPS=NA")!=std::string::npos && d.stats().gpsZero==0);
    send(d,systemMessage(UINT64_MAX,UINT32_MAX),0,context(1,UINT64_MAX),UINT64_MAX,UINT64_MAX);
    send(d,gpsMessage(UINT64_MAX),0,context(1,UINT64_MAX),UINT64_MAX,UINT64_MAX);
    auto e=event(UINT64_MAX,UINT32_MAX,0,UINT64_MAX);auto c=context(1,UINT64_MAX,UINT64_MAX);identity(c,e);
    e.anchor.utcUs=UINT64_MAX;e.anchor.bootMs=e.anchor.receivedMs=UINT32_MAX;
    e.utcUs=UINT64_MAX;send(d,positionMessage(UINT32_MAX),0,c,UINT64_MAX,UINT64_MAX,e);
    auto& n=const_cast<RidTimeEvidenceStats&>(d.stats());n.systemCount=n.gpsCount=n.gpiCount=UINT64_MAX;
    n.gpsRepeated=n.gpsZero=n.gpsUnknown=n.gpsDomainChanges=n.gpsBackward=UINT64_MAX;
    n.gpiWithoutChangedGps=n.contextChanges=n.systemBootAmbiguous=n.gpiBootAmbiguous=n.rxAmbiguous=UINT64_MAX;
    auto& gps=const_cast<RidGpsTimeObservation&>(d.gps());gps.progress.deltaAvailable=true;gps.progress.delta=UINT64_MAX;
    // Maximum source IDs/generations and representable boot delta must fit too.
    auto& sys=const_cast<RidSystemTimeObservation&>(d.system());
    auto& pos=const_cast<RidGpiTimeObservation&>(d.gpi());
    for(auto* ctx:{&sys.context,&gps.context,&pos.context})ctx->systemId=ctx->componentId=255;
    pos.location.anchor.systemId=pos.location.anchor.componentId=255;
    pos.progress.step=RidTimeStep::WRAP_AMBIGUOUS;pos.progress.deltaAvailable=true;pos.progress.delta=INT32_MAX;
    d.queueReport(20000,RidUtcEvidenceInfo());const auto first=std::string(d.reportLine(length));
    send(d,gpsMessage(1),1,c,UINT64_MAX,UINT64_MAX);d.queueReport(30000,RidUtcEvidenceInfo());
    CHECK(first==d.reportLine(length));const auto text=report(d);
    CHECK(text.find("GPS raw_us=18446744073709551615")!=std::string::npos);
    CHECK(text.find("ANCHOR src=255/255 utc_us=18446744073709551615")!=std::string::npos);
    CHECK(text.find("rx_ms=0 age_ms=20000")!=std::string::npos); // Zero RX is legitimate.
    CHECK(text.find("quality=UNVERIFIED BUR0030=OPEN")!=std::string::npos);
    d.reset();CHECK(!d.reportLine(length));CHECK(!d.reportDue(UINT32_MAX-100));
    CHECK(d.reportDue(9899));d.queueReport(9899,RidUtcEvidenceInfo());report(d);
    d.reset();CHECK(!d.reportDue(100));CHECK(!d.reportDue(99) && d.stats().rxAmbiguous==1);
}
#endif
int main()
{
    const auto hash=controlReplay();std::printf("CONTROL %llu\n",(unsigned long long)hash);
#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
    domainsAndRaw();immutableAndProgress();transitionsAndBoundaries();reports();
#endif
    std::printf("System time evidence diagnostic=%d: %u checks, %u parsed frames, %u failures\n",
        RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC,checks,parsedFrames,failures);
    return failures?1:0;
}
