#pragma once

#ifndef RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
#define RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC 0
#endif
static_assert(RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC == 0 || RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC == 1,
              "System time evidence diagnostic flag must be 0 or 1");

#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
#include <ardupilotmega/mavlink.h>
#include "RidGpiApplicability.h"
#include <stddef.h>

enum class RidTimeDomain : uint8_t { UNKNOWN, BOOT_CANDIDATE, UNIX_CANDIDATE };
enum class RidTimeStep : uint8_t { FIRST, FORWARD, REPEAT, BACKWARD, DOMAIN_CHANGE, UNKNOWN, WRAP_AMBIGUOUS, AMBIGUOUS };
struct RidTimeEvidenceContext
{
    uint8_t systemId=0,componentId=0;
    uint64_t sourceGeneration=0,utcGeneration=0,clockGeneration=0;
    bool clockAvailable=false;
};
struct RidTimeProgress
{
    RidTimeStep step=RidTimeStep::FIRST;
    bool deltaAvailable=false,rxDeltaAvailable=false;
    uint64_t delta=0; // GPS: microseconds; SYSTEM/GPI boot: milliseconds.
    uint32_t rxDeltaMs=0;
};
struct RidSystemTimeObservation
{
    bool seen=false;
    uint64_t unixUs=0;
    uint32_t bootMs=0,receivedMs=0;
    RidTimeEvidenceContext context;
    RidTimeProgress progress;
};
struct RidGpsTimeObservation
{
    bool seen=false;
    uint64_t rawUs=0;
    uint8_t fixType=0;
    uint32_t receivedMs=0;
    RidTimeDomain domain=RidTimeDomain::UNKNOWN;
    RidTimeEvidenceContext context;
    RidTimeProgress progress;
};
struct RidGpiTimeObservation
{
    bool seen=false,pairingIdentityMatches=false;
    RidLocationApplicabilityInput location; // Original immutable event, including its actual anchor.
    RidLocationEventIdentity pairingIdentity;
    RidTimeEvidenceContext context;
    RidTimeProgress progress;
};
struct RidTimeEvidenceStats
{
    uint64_t systemCount=0,gpsCount=0,gpiCount=0;
    uint64_t gpsRepeated=0,gpsZero=0,gpsUnknown=0,gpsDomainChanges=0,gpsBackward=0;
    uint64_t gpiWithoutChangedGps=0,contextChanges=0,systemBootAmbiguous=0,gpiBootAmbiguous=0,rxAmbiguous=0;
    bool saturated=false;
};

// A separate observer. It never writes to telemetry, clocks, gates or permissions.
// Caller supplies only successfully parsed messages from the selected FC.
class RidSystemTimeEvidenceDiagnostics
{
public:
    static constexpr uint32_t REPORT_INTERVAL_MS=10000;
    static constexpr uint64_t BOOT_MAX_US=uint64_t(UINT32_MAX)*1000+999;
    static constexpr uint64_t UNIX_MIN_US=UINT64_C(1546300800000000);
    static constexpr uint64_t UNIX_MAX_US=UINT64_C(3693784447999999);
    static RidTimeDomain classify(uint64_t rawUs);
    void observe(const mavlink_message_t& message,uint32_t receivedMs,
        const RidLocationApplicabilityInput& location,const RidGpiApplicabilityContext& continuity,
        uint64_t sourceGeneration,uint64_t utcGeneration);
    const RidTimeEvidenceStats& stats() const { return current.stats; }
    const RidSystemTimeObservation& system() const { return current.system; }
    const RidGpsTimeObservation& gps() const { return current.gps; }
    const RidGpiTimeObservation& gpi() const { return current.gpi; }
    void reset() { *this=RidSystemTimeEvidenceDiagnostics(); }
    bool reportDue(uint32_t nowMs);
    void queueReport(uint32_t nowMs,const RidUtcEvidenceInfo& currentUtc);
    const char* reportLine(size_t& length);
    void consumeReportLine();
private:
    struct Snapshot
    {
        RidTimeEvidenceStats stats;
        RidSystemTimeObservation system;
        RidGpsTimeObservation gps;
        RidGpiTimeObservation gpi;
    } current,report;
    RidTimeEvidenceContext context;
    bool contextSeen=false,systemBaseline=false,gpsBaseline=false,gpiBaseline=false;
    bool changedGpsSinceGpi=false,reportClockSeen=false;
    uint32_t lastReportMs=0,reportAtMs=0;
    RidUtcEvidenceInfo reportUtc;
    uint8_t reportPart=0;
    char line[128]={};
    size_t lineLength=0;
    void useContext(const RidTimeEvidenceContext& next);
    void increment(uint64_t& counter);
    RidTimeProgress bootProgress(bool baseline,uint32_t boot,uint32_t previousBoot,
        uint32_t received,uint32_t previousReceived,uint64_t& ambiguous);
    void rxProgress(RidTimeProgress& p,bool baseline,uint32_t now,uint32_t previous);
};
#endif
