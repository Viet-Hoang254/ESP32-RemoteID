#include "RidSystemTimeEvidenceDiagnostics.h"
#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
#include <stdio.h>

namespace {
const char* domainName(RidTimeDomain d)
{ return d==RidTimeDomain::UNIX_CANDIDATE?"UNIX_CANDIDATE":d==RidTimeDomain::BOOT_CANDIDATE?"BOOT_CANDIDATE":"UNKNOWN"; }
const char* stepName(RidTimeStep s)
{
    switch(s) {
#define STEP(x) case RidTimeStep::x:return #x
        STEP(FIRST);STEP(FORWARD);STEP(REPEAT);STEP(BACKWARD);STEP(DOMAIN_CHANGE);
        STEP(UNKNOWN);STEP(WRAP_AMBIGUOUS);STEP(AMBIGUOUS);
#undef STEP
    }
    return "UNKNOWN";
}
const char* stateName(RidUtcEvidenceState s)
{
    switch(s) {
#define STATE(x) case RidUtcEvidenceState::x:return #x
        STATE(UNAVAILABLE);STATE(OBSERVED);STATE(CONSISTENT);STATE(AMBIGUOUS);STATE(STALE);
#undef STATE
    }
    return "UNKNOWN";
}
void optional(char* out,bool valid,uint64_t value)
{ if(valid)snprintf(out,24,"%llu",(unsigned long long)value);else snprintf(out,24,"NA"); }
void ageText(char* out,bool seen,uint32_t now,uint32_t rx)
{ const uint32_t age=now-rx;optional(out,seen && age<=INT32_MAX,age); }
bool sameContext(const RidTimeEvidenceContext& a,const RidTimeEvidenceContext& b)
{
    return a.systemId==b.systemId && a.componentId==b.componentId && a.sourceGeneration==b.sourceGeneration &&
        a.utcGeneration==b.utcGeneration && a.clockAvailable==b.clockAvailable &&
        (!a.clockAvailable || a.clockGeneration==b.clockGeneration);
}
}

RidTimeDomain RidSystemTimeEvidenceDiagnostics::classify(uint64_t value)
{
    // Conservative magnitude buckets only. Zero may be a legitimate boot tick;
    // the packet does not distinguish that from an unavailable timestamp.
    if(value>0 && value<=BOOT_MAX_US)return RidTimeDomain::BOOT_CANDIDATE;
    if(value>=UNIX_MIN_US && value<=UNIX_MAX_US)return RidTimeDomain::UNIX_CANDIDATE;
    return RidTimeDomain::UNKNOWN;
}
void RidSystemTimeEvidenceDiagnostics::increment(uint64_t& n)
{ if(n!=UINT64_MAX)++n;else current.stats.saturated=true; }
void RidSystemTimeEvidenceDiagnostics::useContext(const RidTimeEvidenceContext& next)
{
    if(contextSeen && sameContext(context,next))return;
    if(contextSeen)increment(current.stats.contextChanges);
    context=next;contextSeen=true;
    systemBaseline=gpsBaseline=gpiBaseline=changedGpsSinceGpi=false;
    // Keep the latest original records and their own contexts. Do not relabel
    // older records with this new context or subtract across clock sessions.
}
void RidSystemTimeEvidenceDiagnostics::rxProgress(RidTimeProgress& p,bool baseline,uint32_t now,uint32_t previous)
{
    if(!baseline)return;
    const uint32_t delta=now-previous;
    if(delta>INT32_MAX){increment(current.stats.rxAmbiguous);return;}
    p.rxDeltaAvailable=true;p.rxDeltaMs=delta;
}
RidTimeProgress RidSystemTimeEvidenceDiagnostics::bootProgress(bool baseline,uint32_t boot,uint32_t previousBoot,
    uint32_t rx,uint32_t previousRx,uint64_t& ambiguous)
{
    RidTimeProgress p;rxProgress(p,baseline,rx,previousRx);
    if(!baseline)return p;
    const uint32_t delta=boot-previousBoot;
    if(delta>INT32_MAX || boot<previousBoot) {
        p.step=boot<previousBoot && delta<=INT32_MAX?RidTimeStep::WRAP_AMBIGUOUS:RidTimeStep::AMBIGUOUS;
        increment(ambiguous);return p; // Never infer a reboot/rollover epoch.
    }
    p.deltaAvailable=true;p.delta=delta;p.step=delta?RidTimeStep::FORWARD:RidTimeStep::REPEAT;
    return p;
}
void RidSystemTimeEvidenceDiagnostics::observe(const mavlink_message_t& msg,uint32_t rx,
    const RidLocationApplicabilityInput& input,const RidGpiApplicabilityContext& continuity,
    uint64_t sourceGeneration,uint64_t utcGeneration)
{
    const bool isSystem=msg.msgid==MAVLINK_MSG_ID_SYSTEM_TIME,isGps=msg.msgid==MAVLINK_MSG_ID_GPS_RAW_INT;
    const bool isGpi=msg.msgid==MAVLINK_MSG_ID_GLOBAL_POSITION_INT;
    if(!isSystem && !isGps && !isGpi)return;
    if(isGpi && (input.reception!=RidGpiReception::NEW_EVENT || !input.observed || !input.eventUsable ||
        !input.positionAccepted || !input.observation || input.systemId!=msg.sysid || input.componentId!=msg.compid ||
        input.sourceGeneration!=sourceGeneration || input.receivedMs!=rx ||
        input.bootMs!=mavlink_msg_global_position_int_get_time_boot_ms(&msg)))return;
    // Repeated observer delivery must not count a genuine GPI twice.
    if(isGpi && current.gpi.seen && current.gpi.location.observation==input.observation &&
        current.gpi.location.sourceGeneration==input.sourceGeneration && current.gpi.location.systemId==input.systemId &&
        current.gpi.location.componentId==input.componentId && current.gpi.location.bootMs==input.bootMs &&
        current.gpi.location.receivedMs==input.receivedMs)return;
    RidTimeEvidenceContext c;c.systemId=msg.sysid;c.componentId=msg.compid;
    c.sourceGeneration=sourceGeneration;c.utcGeneration=utcGeneration;
    c.clockAvailable=continuity.available && continuity.systemId==msg.sysid && continuity.componentId==msg.compid;
    c.clockGeneration=continuity.clockGeneration;useContext(c);
    if(isSystem) {
        auto& s=current.system;increment(current.stats.systemCount);
        const uint32_t boot=mavlink_msg_system_time_get_time_boot_ms(&msg);
        const auto p=bootProgress(systemBaseline,boot,s.bootMs,rx,s.receivedMs,current.stats.systemBootAmbiguous);
        s.seen=true;s.unixUs=mavlink_msg_system_time_get_time_unix_usec(&msg);s.bootMs=boot;
        s.receivedMs=rx;s.context=c;s.progress=p;systemBaseline=true;
    } else if(isGps) {
        auto& g=current.gps;increment(current.stats.gpsCount);
        const uint64_t raw=mavlink_msg_gps_raw_int_get_time_usec(&msg);
        const auto domain=classify(raw);RidTimeProgress p;rxProgress(p,gpsBaseline,rx,g.receivedMs);
        if(raw==0)increment(current.stats.gpsZero);
        if(domain==RidTimeDomain::UNKNOWN)increment(current.stats.gpsUnknown);
        if(gpsBaseline && raw==g.rawUs)increment(current.stats.gpsRepeated);
        if(!gpsBaseline)p.step=domain==RidTimeDomain::UNKNOWN?RidTimeStep::UNKNOWN:RidTimeStep::FIRST;
        else if(domain!=g.domain){p.step=RidTimeStep::DOMAIN_CHANGE;increment(current.stats.gpsDomainChanges);}
        else if(domain==RidTimeDomain::UNKNOWN)p.step=RidTimeStep::UNKNOWN;
        else if(raw>=g.rawUs){p.step=raw==g.rawUs?RidTimeStep::REPEAT:RidTimeStep::FORWARD;p.deltaAvailable=true;p.delta=raw-g.rawUs;}
        else {p.step=RidTimeStep::BACKWARD;increment(current.stats.gpsBackward);}
        if(domain!=RidTimeDomain::UNKNOWN && (!gpsBaseline || raw!=g.rawUs))changedGpsSinceGpi=true;
        g.seen=true;g.rawUs=raw;g.fixType=mavlink_msg_gps_raw_int_get_fix_type(&msg);
        g.receivedMs=rx;g.domain=domain;g.context=c;g.progress=p;gpsBaseline=true;
    } else {
        auto& g=current.gpi;increment(current.stats.gpiCount);
        if(!changedGpsSinceGpi)increment(current.stats.gpiWithoutChangedGps);
        changedGpsSinceGpi=false;
        const auto p=bootProgress(gpiBaseline,input.bootMs,g.location.bootMs,rx,g.location.receivedMs,current.stats.gpiBootAmbiguous);
        g.seen=true;g.location=input;g.context=c;g.progress=p;g.pairingIdentity=continuity.event;
        const auto& id=continuity.event;
        g.pairingIdentityMatches=c.clockAvailable && id.valid && id.systemId==input.systemId && id.componentId==input.componentId &&
            id.observation==input.observation && id.bootMs==input.bootMs && id.firstReceivedMs==input.receivedMs &&
            id.clockGeneration==continuity.clockGeneration && id.lifecycleGeneration==continuity.lifecycleGeneration;
        gpiBaseline=true;
    }
}

bool RidSystemTimeEvidenceDiagnostics::reportDue(uint32_t now)
{
    if(!reportClockSeen){reportClockSeen=true;lastReportMs=now;return false;}
    const uint32_t elapsed=now-lastReportMs;
    if(elapsed>INT32_MAX){increment(current.stats.rxAmbiguous);lastReportMs=now;return false;}
    return !reportPart && elapsed>=REPORT_INTERVAL_MS;
}
void RidSystemTimeEvidenceDiagnostics::queueReport(uint32_t now,const RidUtcEvidenceInfo& utc)
{
    if(!reportDue(now))return;
    report=current;reportUtc=utc;reportAtMs=lastReportMs=now;reportPart=1;lineLength=0;
}
const char* RidSystemTimeEvidenceDiagnostics::reportLine(size_t& length)
{
    if(!reportPart){length=0;return nullptr;}
    if(lineLength){length=lineLength;return line;}
    const auto& s=report.system;const auto& g=report.gps;const auto& p=report.gpi;const auto& n=report.stats;
    char a[24],b[24],c[24];int size=0;
    switch(reportPart) {
    case 1:size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] t_ms=%lu sys_n=%llu gps_n=%llu gpi_n=%llu\n",
        (unsigned long)reportAtMs,(unsigned long long)n.systemCount,(unsigned long long)n.gpsCount,(unsigned long long)n.gpiCount);break;
    case 2:
        ageText(a,s.seen,reportAtMs,s.receivedMs);
        size=s.seen?snprintf(line,sizeof(line),"[RID TIME EVIDENCE] SYS utc_us=%llu boot_ms=%lu rx_ms=%lu age_ms=%s\n",
            (unsigned long long)s.unixUs,(unsigned long)s.bootMs,(unsigned long)s.receivedMs,a):snprintf(line,sizeof(line),"[RID TIME EVIDENCE] SYS=NA\n");break;
    case 3:case 5:case 7: {
        const auto& ctx=reportPart==3?s.context:reportPart==5?g.context:p.context;
        const bool seen=reportPart==3?s.seen:reportPart==5?g.seen:p.seen;
        const char* name=reportPart==3?"SYS":reportPart==5?"GPS":"GPI";optional(a,ctx.clockAvailable,ctx.clockGeneration);
        size=seen?snprintf(line,sizeof(line),"[RID TIME EVIDENCE] %s_CTX src=%u/%u src_gen=%llu utc_gen=%llu clk_gen=%s\n",name,
            ctx.systemId,ctx.componentId,(unsigned long long)ctx.sourceGeneration,(unsigned long long)ctx.utcGeneration,a):
            snprintf(line,sizeof(line),"[RID TIME EVIDENCE] %s_CTX=NA\n",name);break;
    }
    case 4:
        ageText(a,g.seen,reportAtMs,g.receivedMs);
        size=g.seen?snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPS raw_us=%llu fix=%u rx_ms=%lu age_ms=%s domain=%s\n",
            (unsigned long long)g.rawUs,g.fixType,(unsigned long)g.receivedMs,a,domainName(g.domain)):snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPS=NA\n");break;
    case 6:
        ageText(a,p.seen,reportAtMs,p.location.receivedMs);
        size=p.seen?snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPI event=%llu boot_ms=%lu rx_ms=%lu age_ms=%s\n",
            (unsigned long long)p.location.observation,(unsigned long)p.location.bootMs,(unsigned long)p.location.receivedMs,a):snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPI=NA\n");break;
    case 8: {
        const auto& anchor=p.location.anchor;
        size=p.seen && anchor.available?snprintf(line,sizeof(line),"[RID TIME EVIDENCE] ANCHOR src=%u/%u utc_us=%llu boot_ms=%lu rx_ms=%lu valid=%u\n",
            anchor.systemId,anchor.componentId,(unsigned long long)anchor.utcUs,(unsigned long)anchor.bootMs,(unsigned long)anchor.receivedMs,anchor.valid?1:0):
            snprintf(line,sizeof(line),"[RID TIME EVIDENCE] ANCHOR=NA\n");break;
    }
    case 9:
        optional(a,p.seen && p.location.utcValid,p.location.utcUs);optional(b,p.seen && p.pairingIdentityMatches,p.pairingIdentity.lifecycleGeneration);
        size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPI_UTC valid=%u utc_us=%s pair_id_match=%u life_gen=%s\n",
            p.seen && p.location.utcValid?1:0,a,p.seen && p.pairingIdentityMatches?1:0,b);break;
    case 10:
        optional(a,g.seen && g.progress.deltaAvailable,g.progress.delta);
        size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPS_STEP=%s d_us=%s repeated=%llu zero=%llu\n",g.seen?stepName(g.progress.step):"NA",a,
            (unsigned long long)n.gpsRepeated,(unsigned long long)n.gpsZero);break;
    case 11:size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPS unknown=%llu domain_changes=%llu backward=%llu\n",
        (unsigned long long)n.gpsUnknown,(unsigned long long)n.gpsDomainChanges,(unsigned long long)n.gpsBackward);break;
    case 12:
        optional(a,p.seen && p.progress.deltaAvailable,p.progress.delta);
        size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] GPI_STEP=%s d_ms=%s no_new_gps_tag=%llu boot_amb=%llu\n",p.seen?stepName(p.progress.step):"NA",a,
            (unsigned long long)n.gpiWithoutChangedGps,(unsigned long long)n.gpiBootAmbiguous);break;
    case 13:
        optional(a,s.seen && s.progress.deltaAvailable,s.progress.delta);
        size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] SYS_STEP=%s d_ms=%s boot_amb=%llu\n",s.seen?stepName(s.progress.step):"NA",a,(unsigned long long)n.systemBootAmbiguous);break;
    case 14:
        optional(a,s.seen && s.progress.rxDeltaAvailable,s.progress.rxDeltaMs);optional(b,g.seen && g.progress.rxDeltaAvailable,g.progress.rxDeltaMs);
        optional(c,p.seen && p.progress.rxDeltaAvailable,p.progress.rxDeltaMs);
        size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] RX_DELTA_MS sys=%s gps=%s gpi=%s\n",a,b,c);break;
    case 15:
        optional(a,reportUtc.receptionAgeAvailable,reportUtc.receptionAgeMs);
        size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] UTC state=%s ref_age_ms=%s clock_usable=%u quality=UNVERIFIED BUR0030=OPEN\n",
            stateName(reportUtc.state),a,reportUtc.usableForClockConsistency?1:0);break;
    case 16:size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] contexts=%llu rx_amb=%llu saturated=%u\n",
        (unsigned long long)n.contextChanges,(unsigned long long)n.rxAmbiguous,n.saturated?1:0);break;
    }
    if(size<0 || static_cast<size_t>(size)>=sizeof(line))
        size=snprintf(line,sizeof(line),"[RID TIME EVIDENCE] FORMAT_ERROR part=%u\n",reportPart);
    length=lineLength=static_cast<size_t>(size);return line;
}
void RidSystemTimeEvidenceDiagnostics::consumeReportLine()
{ if(reportPart && ++reportPart>16)reportPart=0;lineLength=0; }
#endif
