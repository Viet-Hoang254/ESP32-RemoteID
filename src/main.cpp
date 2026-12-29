#include <Arduino.h>
#include <math.h>
#include <ardupilotmega/mavlink.h>
#include "DroneState.h"
#include "MavlinkAdapter.h"
#include "RidTakeoffMavlink.h"
#include "RidSystemPreparation.h"
#include "RidSystemLocationPairing.h"
#include "RidSystemConfig.h"
#include "RidBleTimingExclusionReport.h"
#include "RidLocationMapper.h"
#include "RidLocationEncoder.h"
#include "RidBasicIdConfig.h"
#include "RidBasicIdEncoder.h"
#include "RidOperatorIdConfig.h"
#include "RidSelfIdConfig.h"
#include "RidAuthConfig.h"
#include "RidAuthProvider.h"
#include "RidAntennaConfig.h"
#if RID_WIFI_BROADCAST_ENABLED
#include "Esp32RidWifiTransport.h"
#include "RidWifiBroadcaster.h"
#endif
#include "RidTransportDiagnostics.h"
#include "RidSystemTimeEvidenceDiagnostics.h"
#if RID_TRANSPORT_DIAGNOSTIC
#include <esp_timer.h>
#endif

// Temporary A/B experiment. OFF leaves the framework's 256-byte RX request untouched.
#ifndef RID_UART_RX_BUFFER_4096_EXPERIMENT
#define RID_UART_RX_BUFFER_4096_EXPERIMENT 0
#endif
static_assert(RID_UART_RX_BUFFER_4096_EXPERIMENT == 0 || RID_UART_RX_BUFFER_4096_EXPERIMENT == 1,
              "UART RX experiment flag must be 0 or 1");

// BLE 4 legacy advertising; independent of TIMING_ONLY and packet diagnostics.
#ifndef RID_BLE_LEGACY_ENABLED
#define RID_BLE_LEGACY_ENABLED 1
#endif
#if RID_BLE_LEGACY_ENABLED
#include "Esp32RidBleTransport.h"
#if RID_LOCATION_L4_DIAGNOSTIC
#include "RidLocationL4Diagnostics.h"
#endif
#endif

// Verbose capture is opt-in so the UART/parser loop stays responsive.
#ifndef RID_BLE_VERBOSE_DIAGNOSTIC
#define RID_BLE_VERBOSE_DIAGNOSTIC 0
#endif
#ifndef RID_BLE_PACKET_DIAGNOSTIC
#define RID_BLE_PACKET_DIAGNOSTIC 0
#endif
#ifndef RID_BLE_TIMING_DIAGNOSTIC
#define RID_BLE_TIMING_DIAGNOSTIC 1
#endif
static_assert(RID_BLE_TIMING_DIAGNOSTIC==0 || RID_BLE_TIMING_DIAGNOSTIC==1,"BLE timing print flag must be 0 or 1");
#ifndef RID_MAVLINK_VERBOSE_DIAGNOSTIC
#define RID_MAVLINK_VERBOSE_DIAGNOSTIC 0
#endif

// Temporary packet capture diagnostic; independent of TIMING_ONLY.
#ifndef RID_LOCATION_PACKET_DIAGNOSTIC
#define RID_LOCATION_PACKET_DIAGNOSTIC 0
#endif

// Independent Basic ID diagnostic; does not enable any broadcast transport.
#ifndef RID_BASIC_ID_PACKET_DIAGNOSTIC
#define RID_BASIC_ID_PACKET_DIAGNOSTIC 0
#endif

// Optional, rate-limited observation only; tracker updates are unconditional.
#ifndef RID_TAKEOFF_DIAGNOSTIC
#define RID_TAKEOFF_DIAGNOSTIC 1
#endif

// Diagnostic printing never enables transport; safe policies are in RidSystemConfig.h.
#ifndef RID_SYSTEM_DIAGNOSTIC 
#define RID_SYSTEM_DIAGNOSTIC 1
#endif
static_assert(RID_SYSTEM_DIAGNOSTIC == 0 || RID_SYSTEM_DIAGNOSTIC == 1, "System diagnostic flag must be 0 or 1");


HardwareSerial FCSerial(2);

// UART tu USB-TTL
static const int FC_RX = 33;
static const int FC_TX = 32;

mavlink_message_t msg;
mavlink_status_t status;

DroneStateV1 droneState;
MavlinkAdapter mavlinkAdapter(droneState);
RidTakeoffSnapshot ridTakeoffSnapshot;
RidLocationMapper ridLocationMapper;
RidLocationEncoder ridLocationEncoder;

uint32_t lastDroneStatePrint = 0;

uint32_t byteCount = 0;
uint32_t messageCount = 0;

// Gioi han toc do in Serial Monitor
uint32_t lastGpsPrint = 0;
uint32_t lastPosPrint = 0;
uint32_t lastAttPrint = 0;
uint32_t lastVfrPrint = 0;
uint32_t lastSysPrint = 0;
uint32_t lastReport = 0;


namespace
{

#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
RidSystemTimeEvidenceDiagnostics ridSystemTimeEvidence;
void drainSystemTimeEvidence()
{
    const uint32_t now=millis();
    if(ridSystemTimeEvidence.reportDue(now))
        ridSystemTimeEvidence.queueReport(now,mavlinkAdapter.utcEvidence(now));
    size_t length=0;
    const char* line=ridSystemTimeEvidence.reportLine(length);
    if(line && Serial.availableForWrite()>=static_cast<int>(length) &&
       Serial.write(reinterpret_cast<const uint8_t*>(line),length)==length)
        ridSystemTimeEvidence.consumeReportLine();
}
#endif

#if RID_TRANSPORT_DIAGNOSTIC
RidTransportDiagnostics ridTransportDiagnostics;
void drainTransportDiagnostics()
{
    ridTransportDiagnostics.queueReport(millis());
    size_t length=0;
    const char* line=ridTransportDiagnostics.reportLine(length);
    if(line && Serial.availableForWrite()>=static_cast<int>(length) &&
       Serial.write(reinterpret_cast<const uint8_t*>(line),length)==length)
        ridTransportDiagnostics.consumeReportLine();
}
#endif

#if RID_BLE_LEGACY_ENABLED
Esp32RidBleTransport ridBleTransport; // Owns the clock borrowed by Pairing below.
#endif
#if RID_AUTH_ENABLED
RidAuthProvider ridAuthProvider(
    RidAuthConfig::AUTH_TYPE,
    static_cast<RidAuthSigningMode>(RID_AUTH_SIGNING_MODE),
    RidAuthConfig::REFRESH_INTERVAL_MS);
#endif
#if RID_WIFI_BROADCAST_ENABLED
Esp32RidWifiTransport ridWifiTransport;
RidWifiBroadcaster ridWifiBroadcaster(ridWifiTransport, RidBasicIdConfig::identity());
#endif
bool ridExtendedInitialized = false;
uint32_t lastAntennaDiagnosticMs = 0;
RidSystemPreparation ridSystemPreparation(RidSystemConfig::preparationPolicy());
#if RID_BLE_LEGACY_ENABLED
RidSystemLocationPairing ridSystemLocationPairing(ridSystemPreparation.timestampPolicy(),&ridBleTransport);
#else
RidSystemLocationPairing ridSystemLocationPairing(ridSystemPreparation.timestampPolicy());
#endif
RidSystemBleProvider ridSystemBleProvider(ridSystemLocationPairing,RidSystemConfig::transmissionPolicy());
#if RID_BLE_LEGACY_ENABLED && RID_SYSTEM_DIAGNOSTIC
void printSystemBleSelectionDiagnostic(const char* stage);
#endif
#if RID_LOCATION_L4_DIAGNOSTIC && RID_BLE_LEGACY_ENABLED
RidLocationL4Diagnostics ridLocationL4;
void drainLocationL4()
{
    if (!ridLocationL4.reporting()) return;
    const int room = Serial.availableForWrite();
    if (room < 96) return;
    char chunk[128];
    const size_t capacity = static_cast<size_t>(room) < sizeof(chunk) ? static_cast<size_t>(room) : sizeof(chunk);
    if (ridLocationL4.nextReportChunk(chunk,capacity)) Serial.write(reinterpret_cast<const uint8_t*>(chunk),strlen(chunk));
}
#endif
uint32_t lastSystemDiagnosticMs = 0;
constexpr uint32_t SYSTEM_DIAGNOSTIC_PERIOD_MS = 5000;

const char* systemGateReasonName(RidSystemTimestampRejection reason)
{
#define RID_SYSTEM_REASON(name) case RidSystemTimestampRejection::name: return #name
    switch (reason)
    {
        RID_SYSTEM_REASON(NONE); RID_SYSTEM_REASON(INVALID_POLICY);
        RID_SYSTEM_REASON(MONOTONIC_TIME_AMBIGUOUS); RID_SYSTEM_REASON(NO_SYSTEM_TIME);
        RID_SYSTEM_REASON(UTC_UNAVAILABLE); RID_SYSTEM_REASON(UTC_NOT_CONSISTENT);
        RID_SYSTEM_REASON(UTC_AMBIGUOUS); RID_SYSTEM_REASON(UTC_STALE);
        RID_SYSTEM_REASON(SYSTEM_RECEPTION_INVALID); RID_SYSTEM_REASON(SYSTEM_RECEPTION_FUTURE);
        RID_SYSTEM_REASON(CLOCK_DISCONTINUITY); RID_SYSTEM_REASON(FC_REBOOT_AMBIGUOUS);
        RID_SYSTEM_REASON(FC_ROLLOVER_AMBIGUOUS); RID_SYSTEM_REASON(INVALID_EVIDENCE);
        RID_SYSTEM_REASON(UTC_REFERENCE_OUT_OF_RANGE); RID_SYSTEM_REASON(UTC_EVIDENCE_REORDERED);
        RID_SYSTEM_REASON(NO_GPI); RID_SYSTEM_REASON(GPI_NOT_ACCEPTED);
        RID_SYSTEM_REASON(GPI_EVENT_MISMATCH); RID_SYSTEM_REASON(GPI_RECEPTION_INVALID);
        RID_SYSTEM_REASON(GPI_RECEPTION_FUTURE); RID_SYSTEM_REASON(GPI_STALE);
        RID_SYSTEM_REASON(CACHED_GPI_STALE); RID_SYSTEM_REASON(GPI_REORDERED);
        RID_SYSTEM_REASON(GPI_BEFORE_CLOCK_RECOVERY); RID_SYSTEM_REASON(BOOT_SEPARATION_EXCEEDED);
        RID_SYSTEM_REASON(SAMPLE_FUTURE); RID_SYSTEM_REASON(BOOT_RECEPTION_MISMATCH);
        RID_SYSTEM_REASON(SAMPLE_STALE); RID_SYSTEM_REASON(UTC_ARITHMETIC_OVERFLOW);
        RID_SYSTEM_REASON(TIMESTAMP_OUT_OF_RANGE); RID_SYSTEM_REASON(SOURCE_QUALITY_UNVERIFIED);
        RID_SYSTEM_REASON(APPLICABILITY_EVENT_MISMATCH); RID_SYSTEM_REASON(APPLICABILITY_EVIDENCE_CHANGED);
        RID_SYSTEM_REASON(APPLICABILITY_UTC_MISMATCH);
    }
#undef RID_SYSTEM_REASON
    return "UNKNOWN";
}

const char* systemEvidenceName(RidUtcEvidenceState state)
{
    switch (state)
    {
        case RidUtcEvidenceState::UNAVAILABLE: return "UNAVAILABLE";
        case RidUtcEvidenceState::OBSERVED: return "OBSERVED";
        case RidUtcEvidenceState::CONSISTENT: return "CONSISTENT";
        case RidUtcEvidenceState::AMBIGUOUS: return "AMBIGUOUS";
        case RidUtcEvidenceState::STALE: return "STALE";
    }
    return "UNKNOWN";
}

const char* systemPreparationBlockName(RidSystemPreparationBlock block)
{
    switch (block)
    {
        case RidSystemPreparationBlock::NO_LOCKED_TAKEOFF: return "NO_LOCKED_TAKEOFF";
        case RidSystemPreparationBlock::TAKEOFF_POSITION_INVALID: return "TAKEOFF_POSITION_INVALID";
        case RidSystemPreparationBlock::TIMESTAMP_GATE: return "TIMESTAMP_GATE";
        case RidSystemPreparationBlock::MAPPER_INVALID: return "MAPPER_INVALID";
        case RidSystemPreparationBlock::ENCODER_REJECTED: return "ENCODER_REJECTED";
        case RidSystemPreparationBlock::NONE: return "NONE";
    }
    return "UNKNOWN";
}

#if RID_SYSTEM_DIAGNOSTIC
void printSystemTimingDiagnostic(const RidSystemTimestampGateResult& result)
{
    const auto& t = result.timing;
    struct TimingField { bool available; int64_t value; };
    const TimingField fields[] = {
        {t.systemTimeAvailable, t.systemBootMs},
        {t.systemReceptionTimeAvailable, t.systemReceivedMs},
        {t.systemReceptionAgeAvailable, t.systemReceptionAgeMs},
        {t.gpiTimeAvailable, t.gpiBootMs},
        {t.gpiReceptionTimeAvailable, t.gpiReceivedMs},
        {t.originalGpiAvailable, t.firstGpiReceivedMs},
        {t.gpiReceptionAgeAvailable, t.gpiReceptionAgeMs},
        {t.originalGpiAvailable, t.originalGpiAgeMs},
        {t.lagAvailable, t.bootDeltaMs},
        {t.lagAvailable, t.receptionDeltaMs},
        {t.lagAvailable, t.inferredLagMs},
        {t.sampleAgeEstimateAvailable, t.sampleAgeEstimateMs},
        {t.policyAgeAvailable, t.policyAgeMs}
    };
    char values[sizeof(fields) / sizeof(fields[0])][24];
    for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i)
    {
        if (fields[i].available)
            snprintf(values[i], sizeof(values[i]), "%lld", static_cast<long long>(fields[i].value));
        else
            snprintf(values[i], sizeof(values[i]), "NA");
    }
    Serial.printf("[RID SYSTEM TIMING] now_ms=%lu sys_boot_ms=%s sys_rx_ms=%s sys_rx_age_ms=%s "
        "gpi_boot_ms=%s gpi_rx_ms=%s first_gpi_rx_ms=%s gpi_rx_age_ms=%s original_gpi_age_ms=%s "
        "boot_delta_ms=%s reception_delta_ms=%s inferred_lag_ms=%s sample_age_est_ms=%s "
        "policy_age_ms=%s allowed_lag_min_ms=%ld allowed_lag_max_ms=%lu labNegativeLagUsed=%s reason=%s\n",
        static_cast<unsigned long>(t.nowMs), values[0], values[1], values[2], values[3],
        values[4], values[5], values[6], values[7], values[8], values[9], values[10], values[11],
        values[12], static_cast<long>(t.allowedLagMinMs), static_cast<unsigned long>(t.allowedLagMaxMs),
        t.laboratoryNegativeLagUsed ? "YES" : "NO",
        systemGateReasonName(result.rejection));
}
void printSystemPairingUtcFailure(const RidSystemPairingUtcFailure& f)
{
    if (!f.available)
    {
        Serial.println("[RID SYSTEM PAIR UTC] scope=LAST_FAILED_CAPTURE available=NO count=0 stage=NA reason=NA");
        return;
    }
    char delta[24] = "NA", offsetDelta[24] = "NA";
    if (f.utcDeltaAvailable) snprintf(delta, sizeof(delta), "%lld", static_cast<long long>(f.utcDeltaUs));
    if (f.offsetDeltaAvailable) snprintf(offsetDelta, sizeof(offsetDelta), "%lld", static_cast<long long>(f.offsetDeltaUs));
    Serial.printf("[RID SYSTEM PAIR UTC] scope=LAST_FAILED_CAPTURE available=YES count=%llu count_saturated=%s "
        "capture_ms=%lu selection=%llu handle=NA stage=CAPTURE reason=%s "
        "loc_utc_valid=%s loc_utc_us=%llu sys_utc_valid=%s sys_utc_us=%llu delta_us=%s offset_delta_us=%s "
        "anchors_identical=%s gpi_timing_match=%s\n",
        static_cast<unsigned long long>(f.count), f.countSaturated ? "YES" : "NO",
        static_cast<unsigned long>(f.capturedMs), static_cast<unsigned long long>(f.selection),
        RidSystemLocationPairing::reasonName(f.reason), f.locationUtcValid ? "YES" : "NO",
        static_cast<unsigned long long>(f.locationUtcUs), f.systemUtcValid ? "YES" : "NO",
        static_cast<unsigned long long>(f.systemUtcUs), delta, offsetDelta,
        !f.anchorsIdenticalAvailable ? "NA" : (f.anchorsIdentical ? "YES" : "NO"),
        !f.gpiTimingMatchAvailable ? "NA" : (f.gpiTimingMatches ? "YES" : "NO"));
    struct Field { bool available; uint64_t value; };
    const Field fields[] = {
        {f.locationEvent.valid, f.locationEvent.systemId},
        {f.locationEvent.valid, f.locationEvent.componentId},
        {f.locationEvent.valid, f.locationEvent.observation},
        {f.locationEvent.valid, f.locationEvent.clockGeneration},
        {f.locationEvent.valid, f.locationEvent.lifecycleGeneration},
        {f.locationEvent.valid, f.locationEvent.bootMs},
        {f.locationEvent.valid, f.locationEvent.firstReceivedMs},
        {f.locationEvent.valid, f.locationLatestReceivedMs},
        {f.systemGpiBootAvailable, f.systemGpiBootMs},
        {f.systemGpiReceptionAvailable, f.systemGpiReceivedMs},
        {f.systemFirstReceptionAvailable, f.systemFirstReceivedMs},
        {f.locationAnchor.available, f.locationAnchor.utcUs},
        {f.locationAnchor.available, f.locationAnchor.bootMs},
        {f.locationAnchor.available, f.locationAnchor.receivedMs},
        {f.systemAnchor.available, f.systemAnchor.utcUs},
        {f.systemAnchor.available, f.systemAnchor.bootMs},
        {f.systemAnchor.available, f.systemAnchor.receivedMs}
    };
    char values[sizeof(fields) / sizeof(fields[0])][24];
    for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i)
    {
        if (fields[i].available)
            snprintf(values[i], sizeof(values[i]), "%llu", static_cast<unsigned long long>(fields[i].value));
        else
            snprintf(values[i], sizeof(values[i]), "NA");
    }
    Serial.printf("[RID SYSTEM PAIR UTC] part=EVENT count=%llu src=%s/%s observation=%s clock_gen=%s lifecycle_gen=%s "
        "gpi_boot_ms=%s first_gpi_rx_ms=%s latest_gpi_rx_ms=%s "
        "sys_gpi_boot_ms=%s sys_gpi_rx_ms=%s sys_first_gpi_rx_ms=%s\n",
        static_cast<unsigned long long>(f.count), values[0], values[1], values[2], values[3], values[4],
        values[5], values[6], values[7], values[8], values[9], values[10]);
    Serial.printf("[RID SYSTEM PAIR UTC] part=ANCHORS count=%llu "
        "loc_available=%s loc_valid=%s loc_utc_us=%s loc_boot_ms=%s loc_rx_ms=%s "
        "sys_available=%s sys_valid=%s sys_utc_us=%s sys_boot_ms=%s sys_rx_ms=%s\n",
        static_cast<unsigned long long>(f.count), f.locationAnchor.available ? "YES" : "NO",
        f.locationAnchor.valid ? "YES" : "NO", values[11], values[12], values[13],
        f.systemAnchor.available ? "YES" : "NO", f.systemAnchor.valid ? "YES" : "NO",
        values[14], values[15], values[16]);
}
#endif

#if RID_SYSTEM_DIAGNOSTIC
void printSystemAckFailure(const RidSystemPairingAckFailure& f)
{
    if(!f.available){Serial.println("[RID SYSTEM PAIR ACK] scope=LAST_FAILURE available=NO count=0");return;}
    const struct {bool available;uint32_t value;} fields[]={
        {f.requestAvailable,f.requestedMs},{f.callbackTimeValid,f.completedMs},
        {f.requestDeltaAvailable,f.completionMinusRequestMs},{f.evaluationDeltaAvailable,f.evaluationMinusCompletionMs}};
    char values[4][12];char signedValues[2][24];
    for(size_t i=0;i<4;++i)
    {
        if(fields[i].available)snprintf(values[i],sizeof(values[i]),"%lu",static_cast<unsigned long>(fields[i].value));
        else snprintf(values[i],sizeof(values[i]),"NA");
    }
    for(size_t i=0;i<2;++i)
    {
        const auto& d=fields[i+2];
        const int64_t signedMs=d.value<=INT32_MAX?static_cast<int64_t>(d.value):static_cast<int64_t>(d.value)-(INT64_C(1)<<32);
        if(d.available)snprintf(signedValues[i],sizeof(signedValues[i]),"%lld",static_cast<long long>(signedMs));
        else snprintf(signedValues[i],sizeof(signedValues[i]),"NA");
    }
    Serial.printf("[RID SYSTEM PAIR ACK] scope=LAST_FAILURE available=YES count=%llu saturated=%s handle=%llu selection=%llu "
        "branch=%s checks=0x%02X starting=%s committed=%s callback=%s timeValid=%s request_ms=%s completed_ms=%s "
        "evaluation_ms=%lu snapshot_ms=%lu processingClock=%s completion_minus_request_mod_ms=%s evaluation_minus_completion_mod_ms=%s "
        "request_signed_ms=%s evaluation_signed_ms=%s\n",
        static_cast<unsigned long long>(f.count),f.countSaturated?"YES":"NO",static_cast<unsigned long long>(f.handle),
        static_cast<unsigned long long>(f.selection),RidSystemLocationPairing::ackBranchName(f.branch),
        static_cast<unsigned>(f.failedChecks),f.starting?"YES":"NO",f.committed?"YES":"NO",f.callbackAvailable?"YES":"NO",
        f.callbackTimeValid?"YES":"NO",values[0],values[1],static_cast<unsigned long>(f.evaluatedMs),
        static_cast<unsigned long>(f.snapshotMs),f.processingClockUsed?"TRANSPORT":"CALLER",
        values[2],values[3],signedValues[0],signedValues[1]);
    Serial.printf("[RID SYSTEM PAIR ACK] part=EVENT count=%llu event_valid=%s src=%u/%u observation=%llu "
        "clock_gen=%llu lifecycle_gen=%llu gpi_boot_ms=%lu first_gpi_rx_ms=%lu\n",
        static_cast<unsigned long long>(f.count),f.event.valid?"YES":"NO",f.event.systemId,f.event.componentId,
        static_cast<unsigned long long>(f.event.observation),static_cast<unsigned long long>(f.event.clockGeneration),
        static_cast<unsigned long long>(f.event.lifecycleGeneration),static_cast<unsigned long>(f.event.bootMs),
        static_cast<unsigned long>(f.event.firstReceivedMs));
}
#endif

void printSystemDiagnostic(const RidSystemPreparationResult& r)
{
    const char* takeoff = r.takeoffState == RidTakeoffSnapshotState::LOCKED ? "LOCKED" :
        (r.takeoffState == RidTakeoffSnapshotState::GROUND_CANDIDATE ? "GROUND_CANDIDATE" : "EMPTY");
    char boot[12] = "NA", rx[12] = "NA", age[12] = "NA", utc[24] = "NA";
    if (r.gpiObserved) snprintf(boot, sizeof(boot), "%lu", static_cast<unsigned long>(r.gpiBootMs));
    if (r.gpiObserved && r.gpiReceptionTimeValid)
        snprintf(rx, sizeof(rx), "%lu", static_cast<unsigned long>(r.gpiReceivedMs));
    if (r.gpiReceptionAgeAvailable)
        snprintf(age, sizeof(age), "%lu", static_cast<unsigned long>(r.gpiReceptionAgeMs));
    if (r.gate.timestampValid)
        snprintf(utc, sizeof(utc), "%llu", static_cast<unsigned long long>(r.gate.timestampUtcUs));
    Serial.printf("[RID SYSTEM] takeoff=%s pos=%s hae=%s evidence=%s sourceQuality=%s policy=%s gate=%s reason=%s labUsed=%s utcVerified=%s\n",
        takeoff, r.takeoffPositionValid ? "YES" : "NO", r.takeoffAltitudeValid ? "YES" : "NO",
        systemEvidenceName(r.gate.evidenceState),
        r.gate.sourceQuality == RidUtcSourceQuality::UNVERIFIED ? "UNVERIFIED" : "UNSUPPORTED",
        r.gate.qualityPolicy == RidSystemUtcQualityPolicy::EXPLICIT_LAB ? "EXPLICIT_LAB" : "STRICT",
        r.gate.timestampValid ? "PASS" : "BLOCK", systemGateReasonName(r.gate.rejection),
        r.gate.laboratoryPolicyUsed ? "YES" : "NO", r.gate.utcSourceExternallyVerified ? "YES" : "NO");
    Serial.printf("[RID SYSTEM EVENT] now_ms=%lu gpi_boot_ms=%s gpi_rx_ms=%s gpi_rx_age_ms=%s applicability_utc_us=%s scope=LATEST_PREPARATION\n",
        static_cast<unsigned long>(r.evaluatedMs), boot, rx, age, utc);
#if RID_SYSTEM_DIAGNOSTIC
    printSystemTimingDiagnostic(r.gate);
#endif
    Serial.printf("[RID SYSTEM PIPELINE] block=%s mapper=%s pos=%s hae=%s timestamp=%s encoder=%s len=%u\n",
        systemPreparationBlockName(r.block), r.mapperAttempted ? "ATTEMPTED" : "SKIPPED",
        !r.mapperAttempted ? "NA" : (r.mappedPositionValid ? "YES" : "NO"),
        !r.mapperAttempted ? "NA" : (r.mappedAltitudeValid ? "YES" : "NO"),
        !r.mapperAttempted ? "NA" : (r.mappedTimestampValid ? "YES" : "NO"),
        !r.encoderAttempted ? "SKIPPED" : (r.encoderSuccess ? "SUCCESS" : "FAILED"),
        static_cast<unsigned int>(r.packetLength));
    const auto& pairing = ridSystemLocationPairing.diagnostics();
    Serial.printf("[RID SYSTEM PAIR] handle=%llu valid=%s committed=%s eligible=%s reason=%s "
        "replacements=%llu pairingGrantsTx=NO\n",
        static_cast<unsigned long long>(pairing.handle), pairing.candidateValid ? "YES" : "NO",
        pairing.locationCommitted ? "YES" : "NO", pairing.eligible ? "YES" : "NO",
        RidSystemLocationPairing::reasonName(pairing.reason),
        static_cast<unsigned long long>(ridSystemLocationPairing.replacements()));
#if RID_SYSTEM_DIAGNOSTIC
    printSystemPairingUtcFailure(ridSystemLocationPairing.lastUtcFailure());
    printSystemAckFailure(ridSystemLocationPairing.lastAckFailure());
#endif
    const auto& tx=ridSystemBleProvider.diagnostics();
    Serial.printf("[RID SYSTEM TX] stage=%s mode=%s labOptIn=%s prepared=%s frozen=%s paired=%s committed=%s selectedEligible=%s authorized=%s labUsed=%s handle=%llu selection=%llu reason=%s "
        "utcVerified=%s BUR0030=OPEN\n",RID_BLE_LEGACY_ENABLED?"SCHEDULER_ATTACHED":"BLE_DISABLED",
        RidSystemBleProvider::modeName(tx.mode),tx.labOptIn?"YES":"NO",tx.preparationEligible?"YES":"NO",
        tx.frozenAvailable?"YES":"NO",tx.pairingEligible?"YES":"NO",tx.locationCommitted?"YES":"NO",
        tx.pairingEligible?"YES":"NO",tx.transmissionAuthorized?"YES":"NO",tx.laboratoryAuthorizationUsed?"YES":"NO",
        static_cast<unsigned long long>(tx.handle),static_cast<unsigned long long>(tx.selection),RidSystemBleProvider::reasonName(tx.reason),
        tx.utcSourceExternallyVerified?"YES":"NO");
#if RID_BLE_LEGACY_ENABLED && RID_SYSTEM_DIAGNOSTIC
    printSystemBleSelectionDiagnostic("SNAPSHOT");
#endif
    if (r.prepared && r.packetLength == RidSystemEncoder::MESSAGE_SIZE)
    {
        Serial.println("SYSTEM LATEST PREPARATION — NOT A TRANSMISSION RECORD");
        constexpr char SYSTEM_HEX_DIGITS[] = "0123456789ABCDEF";
        char line[3 * RidSystemEncoder::MESSAGE_SIZE];
        for (size_t i = 0; i < RidSystemEncoder::MESSAGE_SIZE; ++i)
        {
            line[3 * i] = SYSTEM_HEX_DIGITS[r.packet[i] >> 4];
            line[3 * i + 1] = SYSTEM_HEX_DIGITS[r.packet[i] & 15];
            line[3 * i + 2] = i + 1 == RidSystemEncoder::MESSAGE_SIZE ? '\0' : ' ';
        }
        Serial.println(line);
    }
}

#if RID_TAKEOFF_DIAGNOSTIC
uint32_t lastTakeoffDiagnosticMs = 0;

void printTakeoffPositionDiagnostic(const char* label, double latitude, double longitude,
                                   float altitudeHAE, bool positionValid, bool altitudeValid,
                                   const char* lockedSuffix = "")
{
    char latitudeText[16] = "NA", longitudeText[16] = "NA", altitudeText[48] = "NA";
    positionValid = positionValid && isfinite(latitude) && isfinite(longitude) &&
        latitude >= -90.0 && latitude <= 90.0 && longitude >= -180.0 && longitude <= 180.0;
    altitudeValid = altitudeValid && isfinite(altitudeHAE);
    if (positionValid)
    {
        snprintf(latitudeText, sizeof(latitudeText), "%.7f", latitude);
        snprintf(longitudeText, sizeof(longitudeText), "%.7f", longitude);
    }
    if (altitudeValid)
        snprintf(altitudeText, sizeof(altitudeText), "%.2f", static_cast<double>(altitudeHAE));
    Serial.printf("[%s] lat=%s lon=%s hae_m=%s positionValid=%s altitudeValid=%s%s\n",
        label, latitudeText, longitudeText, altitudeText,
        positionValid ? "YES" : "NO", altitudeValid ? "YES" : "NO", lockedSuffix);
}

void printTakeoffDiagnostic(uint32_t nowMs)
{
    const auto timing = mavlinkAdapter.takeoffTimingValidity();
    const auto lifecycle = mavlinkAdapter.takeoffLifecycle(nowMs);
    const auto& position = ridTakeoffSnapshot.isLocked() ?
        ridTakeoffSnapshot.takeoffPosition() : ridTakeoffSnapshot.groundCandidate();
    char positionAge[12] = "NA", altitudeAge[12] = "NA";
    if (timing.positionUpdatedMsValid)
        snprintf(positionAge, sizeof(positionAge), "%lu", static_cast<unsigned long>(nowMs - droneState.positionUpdatedMs));
    if (timing.geodeticAltitudeUpdatedMsValid)
        snprintf(altitudeAge, sizeof(altitudeAge), "%lu", static_cast<unsigned long>(nowMs - droneState.geodeticAltitudeUpdatedMs));
    const char* state = ridTakeoffSnapshot.isLocked() ? "LOCKED" :
        (ridTakeoffSnapshot.hasGroundCandidate() ? "GROUND_CANDIDATE" : "EMPTY");
    const char* operational = !lifecycle.operationalStatusValid ? "UNKNOWN" :
        (lifecycle.operationalStatus == RidOperationalStatus::GROUND ? "GROUND" :
         (lifecycle.operationalStatus == RidOperationalStatus::AIRBORNE ? "AIRBORNE" : "EMERGENCY"));
    Serial.printf("[RID TAKEOFF] state=%s candidate=%s locked=%s pos=%s hae=%s pos_rx_age_ms=%s hae_rx_age_ms=%s status=%s armed=%s resetPending=%s\n",
        state, ridTakeoffSnapshot.hasGroundCandidate() ? "YES" : "NO",
        ridTakeoffSnapshot.isLocked() ? "YES" : "NO", position.positionValid ? "YES" : "NO",
        position.altitudeValid ? "YES" : "NO", positionAge, altitudeAge, operational,
        !lifecycle.armedValid ? "UNKNOWN" : (lifecycle.armed ? "ARMED" : "DISARMED"),
        ridTakeoffSnapshot.isResetPending() ? "YES" : "NO");

    printTakeoffPositionDiagnostic("CURRENT DRONE", droneState.latitudeDeg, droneState.longitudeDeg,
        droneState.geodeticAltitudeM, droneState.positionValid, droneState.geodeticAltitudeValid);
    const auto& takeoff = ridTakeoffSnapshot.takeoffPosition();
    const bool locked = ridTakeoffSnapshot.isLocked();
    printTakeoffPositionDiagnostic("LOCKED TAKEOFF SNAPSHOT", takeoff.latitudeDeg, takeoff.longitudeDeg,
        takeoff.altitudeHAEM, locked && takeoff.positionValid, locked && takeoff.altitudeValid,
        locked ? " locked=YES" : " locked=NO");
}
#endif

#if RID_BLE_LEGACY_ENABLED
void reportRidBle(const RidBleDiagnostic& diagnostic);
RidLocationAgeMonitor ridLocationAgeMonitor;
RidBleBroadcaster ridBleBroadcaster(ridBleTransport, RidBasicIdConfig::identity(),
    RidOperatorIdConfig::TYPE, RidOperatorIdConfig::VALUE, reportRidBle);
#if RID_SYSTEM_DIAGNOSTIC
void printSystemBleSelectionDiagnostic(const char* stage)
{
    const auto* c=ridBleBroadcaster.selectedSystemForDiagnostics();
    const auto& e=ridBleBroadcaster.systemEvaluation();
    const auto d=ridBleBroadcaster.diagnostics(ridBleTransport.publicationNowMs());
    Serial.printf("[RID SYSTEM SELECTED] scope=LAST_SCHEDULER_CHECK stage=%s phase=%s available=%s revoked=%s mode=%s authorized=%s reason=%s\n",
        stage,ridBleBroadcaster.systemStateForDiagnostics(),c?"YES":"NO",d.systemRevoked?"YES":"NO",
        RidSystemBleProvider::modeName(e.mode),e.transmissionAuthorized&&!d.systemRevoked?"YES":"NO",
        RidSystemBleProvider::reasonName(e.reason));
    if(!c)return;
    Serial.printf("[RID SYSTEM FROZEN] stage=%s handle=%llu selection=%llu src=%u/%u observation=%llu source_gen=%llu "
        "clock_gen=%llu lifecycle_gen=%llu first_rx_ms=%lu applicability_utc_us=%llu counter=%u len=%u utcVerified=NO BUR0030=OPEN\n",
        stage,static_cast<unsigned long long>(c->handle),static_cast<unsigned long long>(c->selection),c->event.systemId,c->event.componentId,
        static_cast<unsigned long long>(c->event.observation),static_cast<unsigned long long>(c->sourceGeneration),
        static_cast<unsigned long long>(c->event.clockGeneration),static_cast<unsigned long long>(c->event.lifecycleGeneration),
        static_cast<unsigned long>(c->event.firstReceivedMs),static_cast<unsigned long long>(c->applicabilityUtcUs),
        static_cast<unsigned>(d.counter),static_cast<unsigned>(d.payloadLength));
    char line[3*25];constexpr char SYSTEM_HEX[]="0123456789ABCDEF";
    for(size_t i=0;i<25;++i){line[3*i]=SYSTEM_HEX[c->systemPacket[i]>>4];line[3*i+1]=SYSTEM_HEX[c->systemPacket[i]&15];line[3*i+2]=i==24?'\0':' ';}
    Serial.printf("[RID SYSTEM FROZEN25] %s\n",line);
}
#endif
uint32_t lastRidBleSummaryMs = 0;
bool ridBleInitReported = false;
int32_t ridBleInitStatus = 0;
uint64_t lastRidBleShortGapPrinted=0;
RidBleTimingExclusionReport ridBleExclusionReport;

void queueRidBleExclusions()
{
    const uint32_t nowMs=ridBleTransport.publicationNowMs();
    RidBlePublicationStats rows[4];
    for(size_t i=0;i<4;++i)rows[i]=ridBleBroadcaster.publicationStats(static_cast<RidBleMessageType>(i));
    ridBleExclusionReport.begin(rows,ridBleBroadcaster.lastTimingExclusion(),nowMs);
}
void drainRidBleExclusions()
{
    size_t length=0;const char* line=ridBleExclusionReport.nextLine(length);
    if(!line || Serial.availableForWrite()<static_cast<int>(length))return;
    if(Serial.write(reinterpret_cast<const uint8_t*>(line),length)==length)ridBleExclusionReport.consumeLine();
}

void printRidBleTiming()
{
    const RidBleMessageType types[]={RidBleMessageType::LOCATION,RidBleMessageType::BASIC_ID,
        RidBleMessageType::OPERATOR_ID,RidBleMessageType::SYSTEM,
        RidBleMessageType::SELF_ID,RidBleMessageType::AUTH};
    for(const auto type:types)
    {
        const auto s=ridBleBroadcaster.publicationStats(type);
        const struct {bool available;uint32_t value;} fields[]={
            {s.lastStartedAvailable,s.lastStartedMs},{s.lastGapAvailable,s.lastGapMs},
            {s.intervalSampleCount!=0,s.minGapMs},{s.intervalSampleCount!=0,s.maxGapMs},
            {s.sinceLastAvailable,s.currentTimeSinceLastStartedMs}};
        char values[5][12];
        for(size_t i=0;i<5;++i)
            if(fields[i].available)snprintf(values[i],sizeof(values[i]),"%lu",static_cast<unsigned long>(fields[i].value));
            else snprintf(values[i],sizeof(values[i]),"NA");
        Serial.printf("[RID BLE TIMING] msg=%s started=%llu samples=%llu lastStarted_ms=%s lastGap_ms=%s minGap_ms=%s maxGap_ms=%s "
            "overDeadline=%llu overdue=%s sinceLast_ms=%s overdueEpisodes=%llu excludedTiming=%llu\n",
            RidBleBroadcaster::messageName(type),static_cast<unsigned long long>(s.startedCount),
            static_cast<unsigned long long>(s.intervalSampleCount),values[0],values[1],values[2],values[3],
            static_cast<unsigned long long>(s.deadlineExceededCount),s.overdueAvailable?(s.currentlyOverdue?"YES":"NO"):"UNKNOWN",
            values[4],static_cast<unsigned long long>(s.overdueEpisodeCount),static_cast<unsigned long long>(s.excludedCount));
    }
    const auto& shortGap=ridBleBroadcaster.lastShortPublicationGap();
    if(!shortGap.available || shortGap.count==lastRidBleShortGapPrinted)return;
    lastRidBleShortGapPrinted=shortGap.count;
    char previousSelection[24]="NA",currentSelection[24]="NA",stopMs[12]="NA";
    if(shortGap.previous.locationSelectionAvailable)snprintf(previousSelection,sizeof(previousSelection),"%llu",static_cast<unsigned long long>(shortGap.previous.locationSelection));
    if(shortGap.current.locationSelectionAvailable)snprintf(currentSelection,sizeof(currentSelection),"%llu",static_cast<unsigned long long>(shortGap.current.locationSelection));
    if(shortGap.previousStop.available)snprintf(stopMs,sizeof(stopMs),"%lu",static_cast<unsigned long>(shortGap.previousStop.requestedMs));
    Serial.printf("[RID BLE TIMING SHORT] msg=%s count=%llu gap_ms=%lu prev_request=%llu request=%llu prev_selection=%s selection=%s "
        "prev_cb_ms=%lu cb_ms=%lu previous_stop=%s stop_request_ms=%s stop_detail=%u prev_plan=%s plan=%s prev_ids=%u ids=%u current_revoked=%s RF=UNVERIFIED\n",
        RidBleBroadcaster::messageName(static_cast<RidBleMessageType>(shortGap.messageIndex)),static_cast<unsigned long long>(shortGap.count),
        static_cast<unsigned long>(shortGap.gapMs),static_cast<unsigned long long>(shortGap.previous.request),
        static_cast<unsigned long long>(shortGap.current.request),previousSelection,currentSelection,
        static_cast<unsigned long>(shortGap.previousCompletedMs),static_cast<unsigned long>(shortGap.currentCompletedMs),
        RidBlePublicationTiming<static_cast<size_t>(RidBleMessageType::COUNT)>::stopName(shortGap.previousStop.reason),stopMs,
        static_cast<unsigned>(shortGap.previousStop.detail),RidBleBroadcaster::messageName(static_cast<RidBleMessageType>(shortGap.previous.plannedType)),
        RidBleBroadcaster::messageName(static_cast<RidBleMessageType>(shortGap.current.plannedType)),
        shortGap.previous.staticAvailability,shortGap.current.staticAvailability,shortGap.currentSelectionRevoked?"YES":"NO");
}

void printRidBleSummary(const RidBleDiagnostic& d)
{
    char advertisingAge[12]="NA",callbackDelay[12]="NA";
    if(d.advertisingAgeAvailable)snprintf(advertisingAge,sizeof(advertisingAge),"%lu",static_cast<unsigned long>(d.advertisingAgeMs));
    if(d.callbackDelayAvailable)snprintf(callbackDelay,sizeof(callbackDelay),"%lu",static_cast<unsigned long>(d.callbackDelayMs));
    char receiveAge[16] = "UNKNOWN", timestampAge[16] = "UNKNOWN";
    if (d.locationAge.receiveAgeAvailable)
        snprintf(receiveAge, sizeof(receiveAge), "%lu", static_cast<unsigned long>(d.locationAge.receiveAgeMs));
    if (d.locationAge.timestampAgeAvailable)
        snprintf(timestampAge, sizeof(timestampAge), "%lu", static_cast<unsigned long>(d.locationAge.timestampAgeEstimateMs));
    Serial.printf("[RID BLE] init=%s step=%s status=0x%08lX healthy=%s active=%s msg=%s counter=%u len=%u t=%lu updateGap_ms=%lu restartGap_ms=%lu(%s) maxGap_ms=%lu switch_ms=%lu ok=%lu failed=%lu\n",
                  ridBleInitReported ? (ridBleInitStatus == 0 ? "OK" : "FAILED") : "NOT_CALLED",
                  ridBleTransport.initializationStep(), static_cast<unsigned long>(ridBleInitStatus),
                  ridBleBroadcaster.healthy() ? "YES" : "NO",
                  d.advertisingActive ? "YES" : "NO", RidBleBroadcaster::messageName(d.messageType),
                  static_cast<unsigned int>(d.counter), static_cast<unsigned int>(d.payloadLength),
                  static_cast<unsigned long>(d.nowMs), static_cast<unsigned long>(d.gapMs),
                  static_cast<unsigned long>(d.restartGapMs), d.restartGapAvailable ? "GAP callbacks" : "unavailable",
                  static_cast<unsigned long>(d.maxRestartGapMs), static_cast<unsigned long>(d.switchLatencyMs),
                  static_cast<unsigned long>(d.successfulUpdates), static_cast<unsigned long>(d.failedUpdates));
    Serial.printf("[RID AGE] rx_ms=%s timestampEstimate_ms=%s sampleAge=UNVERIFIED prepared_ms=%lu advertised_ms=%s callbackDelay_ms=%s guard=%s clock=%s BUR0030=OPEN\n",
                  receiveAge, timestampAge, static_cast<unsigned long>(d.preparedAgeMs),
        advertisingAge, callbackDelay,
                  d.locationAge.gpiSuppressed ? "BLOCKED" : "PASS/UNVERIFIED",
                  d.locationAge.clockAmbiguous ? "AMBIGUOUS" : "no detected ambiguity");
    const auto& t=ridBleBroadcaster.dwellTimingDiagnostics();
    if(t.available)
    {
        char callback[12]="NA",delay[12]="NA",age[12]="NA";
        if(t.completionAvailable)snprintf(callback,sizeof(callback),"%lu",static_cast<unsigned long>(t.completedMs));
        if(t.callbackDelayAvailable)snprintf(delay,sizeof(delay),"%lu",static_cast<unsigned long>(t.callbackDelayMs));
        if(t.dwellAgeAvailable)snprintf(age,sizeof(age),"%lu",static_cast<unsigned long>(t.dwellAgeMs));
        Serial.printf("[RID BLE DWELL] scope=LAST_START msg=%s request=%llu location_selection=%llu selectionValid=%s "
            "system_handle=%llu handleValid=%s R=%lu E=%lu C=%s P=%lu callbackDelay_ms=%s accepted=%s "
            "dwell_E=%lu dwell_P=%lu dwellAge_ms=%s stop=%s clock=%s RF=UNVERIFIED\n",
            RidBleBroadcaster::messageName(t.messageType),static_cast<unsigned long long>(t.identity.request),
            static_cast<unsigned long long>(t.identity.locationSelection),t.identity.locationSelectionAvailable?"YES":"NO",
            static_cast<unsigned long long>(t.identity.systemHandle),t.identity.systemHandleAvailable?"YES":"NO",
            static_cast<unsigned long>(t.requestedMs),static_cast<unsigned long>(t.snapshotMs),callback,
            static_cast<unsigned long>(t.processedMs),delay,t.startAccepted?"YES":"NO",
            static_cast<unsigned long>(t.dwellSnapshotMs),static_cast<unsigned long>(t.dwellProcessedMs),age,
            RidBlePublicationTiming<4>::stopName(t.stopReason),t.processingClockUsed?"TRANSPORT":"CALLER_UNTIMED");
    }
}

void reportRidBle(const RidBleDiagnostic& d)
{
    switch (d.kind)
    {
        case RidBleDiagnosticKind::INITIALIZATION:
        {
            ridBleInitReported = true;
            ridBleInitStatus = d.status;
            Serial.printf("[RID BLE] init=%s step=%s status=0x%08lX (%s)\n",
                          d.status == 0 ? "OK" : "FAILED", ridBleTransport.initializationStep(),
                          static_cast<unsigned long>(d.status), esp_err_to_name(d.status));
            if (d.status == 0)
            {
                const uint8_t* address = ridBleTransport.publicAddress();
                Serial.printf("[RID BLE] public address=%02X:%02X:%02X:%02X:%02X:%02X txPower=%ddBm legacy ADV_NONCONN_IND LE1M channels=37,38,39 interval=100ms\n",
                              address[0], address[1], address[2], address[3], address[4], address[5],
                              static_cast<int>(ridBleTransport.txPowerDbm()));
                if (ridBleBroadcaster.operatorIdAvailable())
                    Serial.printf("[RID BLE] Operator ID DEVELOPMENT-ONLY type=%u value=%s\n",
                                  static_cast<unsigned int>(RidOperatorIdConfig::TYPE), RidOperatorIdConfig::VALUE);
            }
            break;
        }
        case RidBleDiagnosticKind::ADVERTISING:
#if RID_SYSTEM_DIAGNOSTIC
            if(d.messageType==RidBleMessageType::SYSTEM)printSystemBleSelectionDiagnostic("STARTED");
#endif
#if RID_BLE_VERBOSE_DIAGNOSTIC
            printRidBleSummary(d);
#endif
#if RID_BLE_PACKET_DIAGNOSTIC
        {
            const uint8_t* bytes = ridBleBroadcaster.currentAdvertisingData();
            constexpr char HEX[] = "0123456789ABCDEF";
            char line[3 * RidBleLegacyFrame::ADVERTISING_SIZE];
            for (size_t i = 0; i < RidBleLegacyFrame::ADVERTISING_SIZE; ++i)
            {
                line[3 * i] = HEX[bytes[i] >> 4];
                line[3 * i + 1] = HEX[bytes[i] & 15];
                line[3 * i + 2] = i + 1 == RidBleLegacyFrame::ADVERTISING_SIZE ? '\0' : ' ';
            }
            Serial.printf("[RID BLE AD31] msg=%s counter=%u\n", RidBleBroadcaster::messageName(d.messageType),
                          static_cast<unsigned int>(d.counter));
            Serial.println(line);
        }
#endif
            break;
        case RidBleDiagnosticKind::BASIC_ID_REJECTED:
            Serial.printf("[RID BLE] Basic ID suppressed: %s; remaining valid messages continue\n",
                          RidBasicIdEncoder::resultName(static_cast<RidBasicIdEncodeResult>(d.status)));
            break;
        case RidBleDiagnosticKind::OPERATOR_ID_REJECTED:
            Serial.println("[RID BLE] Operator ID suppressed: invalid type or identifier; remaining valid messages continue");
            break;
        case RidBleDiagnosticKind::ERROR:
            Serial.printf("[RID BLE] ERROR operation=%s status=%ld (0x%08lX); updates halted, stop requested, reset required\n",
                          RidBleBroadcaster::operationName(d.operation), static_cast<long>(d.status),
                          static_cast<unsigned long>(d.status));
            break;
        case RidBleDiagnosticKind::DEADLINE_MISSED:
            Serial.printf("[RID BLE] WARNING %s update gap=%lums\n",
                          RidBleBroadcaster::messageName(d.messageType), static_cast<unsigned long>(d.gapMs));
            break;
        case RidBleDiagnosticKind::LOCATION_AGE_CHANGED:
            Serial.printf("[RID BLE] Location timestamp guard=%s stale=%s clockAmbiguous=%s; BUR0030=OPEN\n",
                          d.locationAge.gpiSuppressed ? "BLOCKED" : "RELEASED",
                          d.locationAge.timestampStale ? "YES" : "NO", d.locationAge.clockAmbiguous ? "YES" : "NO");
            break;
        case RidBleDiagnosticKind::SYSTEM_REVOKED:
            Serial.printf("[RID BLE SYSTEM] revoked=YES handle=%llu location_selection=%llu check=%u authorization=%s\n",
                static_cast<unsigned long long>(d.systemHandle),static_cast<unsigned long long>(d.systemLocationSelection),
                static_cast<unsigned>(d.systemRejection),RidSystemBleProvider::reasonName(d.systemAuthorizationReason));
            break;
    }
}
#endif

// Source selected for this measurement.
// These IDs match the FC shown in your current logs.
constexpr uint8_t TIMING_FC_SYSID = 1;
constexpr uint8_t TIMING_FC_COMPID = 1;

// Print one summary every 5 seconds.
// This is a diagnostic reporting period, NOT a freshness timeout.
constexpr uint32_t TIMING_REPORT_PERIOD_MS = 5000;

// Temporarily disable verbose telemetry prints during measurement.
constexpr bool TIMING_ONLY = true;
constexpr uint32_t GPS_RAW_DEBUG_PERIOD_MS = 1000;
uint32_t lastGpsRawFreshnessPrintMs = 0;

struct MavlinkRxStats
{
    const char* name;
    uint32_t messageId;

    bool seen = false;

    uint32_t count = 0;

    // Local M5 time when parsing of the message completed.
    uint32_t lastRxMs = 0;

    uint32_t lastIntervalMs = 0;
    uint32_t maxIntervalMs = 0;

    uint64_t intervalSumMs = 0;

    MavlinkRxStats(
        const char* messageName,
        uint32_t id
    )
        : name(messageName),
          messageId(id)
    {
    }
};


MavlinkRxStats mavlinkRxStats[] =
{
    {"HEARTBEAT",           MAVLINK_MSG_ID_HEARTBEAT},
    {"EXTENDED_SYS_STATE",  MAVLINK_MSG_ID_EXTENDED_SYS_STATE},
    {"GLOBAL_POSITION_INT", MAVLINK_MSG_ID_GLOBAL_POSITION_INT},
    {"GPS_RAW_INT",         MAVLINK_MSG_ID_GPS_RAW_INT},
    {"SCALED_PRESSURE",     MAVLINK_MSG_ID_SCALED_PRESSURE},
    {"SYSTEM_TIME",         MAVLINK_MSG_ID_SYSTEM_TIME}
};


uint32_t lastTimingReportMs = 0;
// Diagnostic printing period, NOT the receive timeout.
constexpr uint32_t GPI_DEBUG_PERIOD_MS = 1000;

uint32_t lastGpiFreshnessPrintMs = 0;

#if RID_LOCATION_PACKET_DIAGNOSTIC
constexpr uint32_t RID_LOCATION_PACKET_PERIOD_MS = 1000;
uint32_t lastRidLocationPacketPrintMs = 0;
#endif

#if RID_BASIC_ID_PACKET_DIAGNOSTIC
const RidBasicIdV1 basicIdIdentity = RidBasicIdConfig::identity();
RidBasicIdEncoder ridBasicIdEncoder;
constexpr uint32_t RID_BASIC_ID_PACKET_PERIOD_MS = 1000;
uint32_t lastRidBasicIdPacketPrintMs = 0;
#endif

} // namespace

// ======================================================
// HEARTBEAT
// ======================================================

void handleHeartbeat(const mavlink_message_t &msg)
{
    mavlink_heartbeat_t hb;

    mavlink_msg_heartbeat_decode(&msg, &hb);

    bool armed =
        (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED);

    Serial.println();
    Serial.println("===== HEARTBEAT =====");

    Serial.print("System ID     : ");
    Serial.println(msg.sysid);

    Serial.print("Component ID  : ");
    Serial.println(msg.compid);

    Serial.print("Vehicle type  : ");
    Serial.println(hb.type);

    Serial.print("Autopilot     : ");
    Serial.println(hb.autopilot);

    Serial.print("Base mode     : ");
    Serial.println(hb.base_mode);

    Serial.print("Custom mode   : ");
    Serial.println(hb.custom_mode);

    Serial.print("System status : ");
    Serial.println(hb.system_status);

    Serial.print("ARM state     : ");

    if (armed)
        Serial.println("ARMED");
    else
        Serial.println("DISARMED");

    Serial.println("=====================");
}


// ======================================================
// GPS_RAW_INT
// ======================================================

void handleGpsRaw(const mavlink_message_t &msg)
{
    if (millis() - lastGpsPrint < 1000)
        return;

    lastGpsPrint = millis();

    mavlink_gps_raw_int_t gps;

    mavlink_msg_gps_raw_int_decode(&msg, &gps);

    Serial.println();
    Serial.println("===== GPS_RAW_INT =====");

    Serial.print("Fix type      : ");
    Serial.println(gps.fix_type);

    Serial.print("Latitude      : ");
    Serial.println(gps.lat / 1e7, 7);

    Serial.print("Longitude     : ");
    Serial.println(gps.lon / 1e7, 7);

    Serial.print("Altitude MSL  : ");
    Serial.print(gps.alt / 1000.0);
    Serial.println(" m");

    Serial.print("Altitude HAE  : ");
    Serial.print( gps.alt_ellipsoid / 1000.0,2);
    Serial.println(" m");

    Serial.print("Message len   : ");
    Serial.println(msg.len);

    Serial.print("H Accuracy raw: ");
    Serial.print(gps.h_acc);
    Serial.println(" mm");

    Serial.print("V Accuracy raw: ");
    Serial.print(gps.v_acc);
    Serial.println(" mm");

    Serial.print("Speed Acc raw : ");
    Serial.print(gps.vel_acc);
    Serial.println(" mm/s");

    Serial.print("Satellites    : ");
    Serial.println(gps.satellites_visible);

    if (gps.eph != UINT16_MAX)
    {
        Serial.print("HDOP          : ");
        Serial.println(gps.eph / 100.0);
    }

    if (gps.vel != UINT16_MAX)
    {
        Serial.print("Ground speed  : ");
        Serial.print(gps.vel / 100.0);
        Serial.println(" m/s");
    }

    if (gps.cog != UINT16_MAX)
    {
        Serial.print("Course        : ");
        Serial.print(gps.cog / 100.0);
        Serial.println(" deg");
    }

    Serial.println("=======================");
}


// ======================================================
// GLOBAL_POSITION_INT
// ======================================================

void handleGlobalPosition(const mavlink_message_t &msg)
{
    if (millis() - lastPosPrint < 1000)
        return;

    lastPosPrint = millis();

    mavlink_global_position_int_t pos;

    mavlink_msg_global_position_int_decode(
        &msg,
        &pos
    );

    Serial.println();
    Serial.println("===== GLOBAL_POSITION_INT =====");

    Serial.print("Latitude       : ");
    Serial.println(pos.lat / 1e7, 7);

    Serial.print("Longitude      : ");
    Serial.println(pos.lon / 1e7, 7);

    Serial.print("Altitude MSL   : ");
    Serial.print(pos.alt / 1000.0);
    Serial.println(" m");

    Serial.print("Relative alt   : ");
    Serial.print(pos.relative_alt / 1000.0);
    Serial.println(" m");

    Serial.print("Velocity North : ");
    Serial.print(pos.vx / 100.0);
    Serial.println(" m/s");

    Serial.print("Velocity East  : ");
    Serial.print(pos.vy / 100.0);
    Serial.println(" m/s");

    Serial.print("Velocity Down  : ");
    Serial.print(pos.vz / 100.0);
    Serial.println(" m/s");

    if (pos.hdg != UINT16_MAX)
    {
        Serial.print("Heading        : ");
        Serial.print(pos.hdg / 100.0);
        Serial.println(" deg");
    }

    Serial.println("===============================");
}


// ======================================================
// ATTITUDE
// ======================================================

void handleAttitude(const mavlink_message_t &msg)
{
    if (millis() - lastAttPrint < 1000)
        return;

    lastAttPrint = millis();

    mavlink_attitude_t att;

    mavlink_msg_attitude_decode(&msg, &att);

    Serial.println();
    Serial.println("===== ATTITUDE =====");

    Serial.print("Roll  : ");
    Serial.print(att.roll * RAD_TO_DEG);
    Serial.println(" deg");

    Serial.print("Pitch : ");
    Serial.print(att.pitch * RAD_TO_DEG);
    Serial.println(" deg");

    Serial.print("Yaw   : ");
    Serial.print(att.yaw * RAD_TO_DEG);
    Serial.println(" deg");

    Serial.println("====================");
}


// ======================================================
// VFR_HUD
// ======================================================

void handleVfrHud(const mavlink_message_t &msg)
{
    if (millis() - lastVfrPrint < 1000)
        return;

    lastVfrPrint = millis();

    mavlink_vfr_hud_t hud;

    mavlink_msg_vfr_hud_decode(&msg, &hud);

    Serial.println();
    Serial.println("===== VFR_HUD =====");

    Serial.print("Ground speed : ");
    Serial.print(hud.groundspeed);
    Serial.println(" m/s");

    Serial.print("Airspeed     : ");
    Serial.print(hud.airspeed);
    Serial.println(" m/s");

    Serial.print("Heading      : ");
    Serial.print(hud.heading);
    Serial.println(" deg");

    Serial.print("Throttle     : ");
    Serial.print(hud.throttle);
    Serial.println(" %");

    Serial.print("Altitude     : ");
    Serial.print(hud.alt);
    Serial.println(" m");

    Serial.print("Climb rate   : ");
    Serial.print(hud.climb);
    Serial.println(" m/s");

    Serial.println("===================");
}


// ======================================================
// SYS_STATUS
// ======================================================

void handleSysStatus(const mavlink_message_t &msg)
{
    if (millis() - lastSysPrint < 2000)
        return;

    lastSysPrint = millis();

    mavlink_sys_status_t sys;

    mavlink_msg_sys_status_decode(&msg, &sys);

    Serial.println();
    Serial.println("===== SYS_STATUS =====");

    Serial.print("CPU load       : ");
    Serial.print(sys.load / 10.0);
    Serial.println(" %");

    if (sys.voltage_battery != UINT16_MAX)
    {
        Serial.print("Battery voltage: ");
        Serial.print(sys.voltage_battery / 1000.0);
        Serial.println(" V");
    }

    if (sys.current_battery != -1)
    {
        Serial.print("Battery current: ");
        Serial.print(sys.current_battery / 100.0);
        Serial.println(" A");
    }

    if (sys.battery_remaining != -1)
    {
        Serial.print("Battery remain : ");
        Serial.print(sys.battery_remaining);
        Serial.println(" %");
    }

    Serial.println("======================");
}


// ======================================================
// SCALED
// ======================================================
void handleScaledPressureDebug(
    const mavlink_message_t& msg
)
{
    mavlink_scaled_pressure_t pressure;

    mavlink_msg_scaled_pressure_decode(
        &msg,
        &pressure
    );

    Serial.println();
    Serial.println("===== SCALED_PRESSURE =====");

    Serial.print("Absolute pressure : ");
    Serial.print(pressure.press_abs, 2);
    Serial.println(" hPa");

    Serial.print("Differential press: ");
    Serial.print(pressure.press_diff, 2);
    Serial.println(" hPa");

    Serial.print("Temperature       : ");
    Serial.print(pressure.temperature / 100.0f, 2);
    Serial.println(" C");

    Serial.println("===========================");
}


// ======================================================
// EXTENDED_SYS_STATE
// ======================================================
void handleExtendedSysStateDebug(
    const mavlink_message_t& msg
)
{
    mavlink_extended_sys_state_t ext;

    mavlink_msg_extended_sys_state_decode(
        &msg,
        &ext
    );

    Serial.println();
    Serial.println("===== EXTENDED_SYS_STATE =====");

    Serial.print("Landed state : ");
    Serial.println(ext.landed_state);

    Serial.print("VTOL state   : ");
    Serial.println(ext.vtol_state);

    Serial.println("==============================");
}

// ======================================================
// SYSTEM_TIME
// ======================================================

void handleSystemTimeDebug(
    const mavlink_message_t& msg
)
{
    mavlink_system_time_t sys;

    mavlink_msg_system_time_decode(
        &msg,
        &sys
    );

    Serial.println();
    Serial.println("===== SYSTEM_TIME =====");

    Serial.printf(
        "Unix time us : %llu\n",
        (unsigned long long)sys.time_unix_usec
    );

    Serial.print("Boot time ms : ");
    Serial.println(sys.time_boot_ms);

    Serial.println("=======================");
}


void printDroneState()
{
    Serial.println();
    Serial.println("========== DRONE STATE V1 ==========");


    // ==================================================
    // Position
    // ==================================================

    Serial.print("Position valid      : ");
    Serial.println(
        droneState.positionValid
            ? "YES"
            : "NO"
    );

    Serial.print("Latitude            : ");
    Serial.println(
        droneState.latitudeDeg,
        7
    );

    Serial.print("Longitude           : ");
    Serial.println(
        droneState.longitudeDeg,
        7
    );


    // ==================================================
    // Horizontal Motion
    // ==================================================

    Serial.print("H Speed valid       : ");
    Serial.println(
        droneState.horizontalSpeedValid
            ? "YES"
            : "NO"
    );

    Serial.print("H Speed             : ");
    Serial.print(
        droneState.horizontalSpeedMps,
        2
    );
    Serial.println(" m/s");


    Serial.print("Track valid         : ");
    Serial.println(
        droneState.trackDirectionValid
            ? "YES"
            : "NO"
    );

    Serial.print("Track Direction     : ");
    Serial.print(
        droneState.trackDirectionDeg,
        2
    );
    Serial.println(" deg");


    // ==================================================
    // Vertical Motion
    // ==================================================

    Serial.print("V Speed valid       : ");
    Serial.println(
        droneState.verticalSpeedValid
            ? "YES"
            : "NO"
    );

    Serial.print("V Speed             : ");
    Serial.print(
        droneState.verticalSpeedMps,
        2
    );
    Serial.println(" m/s");


    // ==================================================
    // Height
    // ==================================================

    Serial.print("Height valid        : ");
    Serial.println(
        droneState.heightValid
            ? "YES"
            : "NO"
    );

    Serial.print("Height              : ");
    Serial.print(
        droneState.heightM,
        2
    );
    Serial.println(" m");

    Serial.print("Height reference    : ");

    if (droneState.heightReference ==
        RidHeightReference::ABOVE_TAKEOFF)
    {
        Serial.println("ABOVE_TAKEOFF");
    }
    else
    {
        Serial.println("AGL");
    }


    // ==================================================
    // Altitudes
    // ==================================================

    Serial.print("Pressure Alt valid  : ");
    Serial.println(
        droneState.pressureAltitudeValid
            ? "YES"
            : "NO"
    );

    Serial.print("Pressure Alt        : ");
    Serial.print(
        droneState.pressureAltitudeM,
        2
    );
    Serial.println(" m");


    Serial.print("Geodetic valid      : ");
    Serial.println(
        droneState.geodeticAltitudeValid
            ? "YES"
            : "NO"
    );

    Serial.print("Geodetic Alt        : ");
    Serial.print(
        droneState.geodeticAltitudeM,
        2
    );
    Serial.println(" m HAE");


    // ==================================================
    // Accuracy
    // ==================================================

    Serial.print("H Accuracy valid    : ");
    Serial.println(
        droneState.horizontalAccuracyValid
            ? "YES"
            : "NO"
    );

    Serial.print("H Accuracy          : ");
    Serial.print(
        droneState.horizontalAccuracyM,
        3
    );
    Serial.println(" m");


    Serial.print("V Accuracy valid    : ");
    Serial.println(
        droneState.verticalAccuracyValid
            ? "YES"
            : "NO"
    );

    Serial.print("V Accuracy          : ");
    Serial.print(
        droneState.verticalAccuracyM,
        3
    );
    Serial.println(" m");


    Serial.print("Baro Acc valid      : ");
    Serial.println(
        droneState.barometricAltitudeAccuracyValid
            ? "YES"
            : "NO"
    );

    Serial.print("Baro Accuracy       : ");
    Serial.print(
        droneState.barometricAltitudeAccuracyM,
        3
    );
    Serial.println(" m");


    Serial.print("Speed Acc valid     : ");
    Serial.println(
        droneState.speedAccuracyValid
            ? "YES"
            : "NO"
    );

    Serial.print("Speed Accuracy      : ");
    Serial.print(
        droneState.speedAccuracyMps,
        3
    );
    Serial.println(" m/s");


    // ==================================================
    // Operational Status
    // ==================================================

    Serial.print("Operational valid   : ");
    Serial.println(
        droneState.operationalStatusValid
            ? "YES"
            : "NO"
    );

    Serial.print("Operational status  : ");

    switch (droneState.operationalStatus)
    {
        case RidOperationalStatus::GROUND:
            Serial.println("GROUND");
            break;

        case RidOperationalStatus::AIRBORNE:
            Serial.println("AIRBORNE");
            break;

        case RidOperationalStatus::EMERGENCY:
            Serial.println("EMERGENCY");
            break;

        case RidOperationalStatus::UNDECLARED:
        default:
            Serial.println("UNDECLARED");
            break;
    }


    // ==================================================
    // Location Timestamp
    // ==================================================

    Serial.print("Timestamp valid     : ");
    Serial.println(
        droneState.locationTimestampValid
            ? "YES"
            : "NO"
    );

    if (droneState.locationTimestampValid)
    {
        uint64_t milliseconds =
            droneState.locationTimestampUtcUs /
            1000ULL;

        uint32_t msSinceHour =
            milliseconds %
            3600000ULL;

        float secondsSinceHour =
            msSinceHour /
            1000.0f;

        Serial.print("Time since hour     : ");
        Serial.print(
            secondsSinceHour,
            1
        );
        Serial.println(" s");
    }
    else
    {
        Serial.println(
            "Time since hour     : N/A"
        );
    }


    // ==================================================
    // Timestamp Accuracy
    // ==================================================

    Serial.print("Timestamp Acc valid : ");
    Serial.println(
        droneState.timestampAccuracyValid
            ? "YES"
            : "NO"
    );

    Serial.print("Timestamp Accuracy  : ");
    Serial.print(
        droneState.timestampAccuracyS,
        1
    );
    Serial.println(" s");


    Serial.println("====================================");
}
//=====================================
// RID_MAPPED
//====================================

void printRidLocationMapped()
{
    RidLocationMapped rid =
        ridLocationMapper.map(droneState);

    Serial.println();
    Serial.println("======= ASTM MAPPED FIELDS =======");


    // ==================================================
    // Byte 1
    // ==================================================

    Serial.print("Operational code     : ");
    Serial.println(
        rid.operationalStatusCode
    );

    Serial.print("Height Type bit       : ");
    Serial.println(
        rid.heightTypeBit
    );

    Serial.print("EW Segment bit        : ");
    Serial.println(
        rid.ewDirectionSegmentBit
    );

    Serial.print("Speed Mult bit        : ");
    Serial.println(
        rid.speedMultiplierBit
    );


    // ==================================================
    // Byte 2
    // ==================================================

    Serial.print("Track Direction code  : ");
    Serial.println(
        rid.trackDirectionCode
    );


    // ==================================================
    // Byte 3
    // ==================================================

    Serial.print("Horizontal Speed code : ");
    Serial.println(
        rid.horizontalSpeedCode
    );


    // ==================================================
    // Byte 4
    // ==================================================

    Serial.print("Vertical Speed code   : ");
    Serial.println(
        static_cast<int>(
            rid.verticalSpeedCode
        )
    );


    // ==================================================
    // Position metadata
    // ==================================================

    Serial.print("Position valid        : ");
    Serial.println(
        rid.positionValid
            ? "YES"
            : "NO"
    );


    // ==================================================
    // Bytes 5-8
    // ==================================================

    Serial.print("Latitude code         : ");
    Serial.println(
        rid.latitudeCode
    );


    // ==================================================
    // Bytes 9-12
    // ==================================================

    Serial.print("Longitude code        : ");
    Serial.println(
        rid.longitudeCode
    );


    // ==================================================
    // Bytes 13-14
    // ==================================================

    Serial.print("Pressure Alt code     : ");
    Serial.println(
        rid.pressureAltitudeCode
    );


    // ==================================================
    // Bytes 15-16
    // ==================================================

    Serial.print("Geodetic Alt code     : ");
    Serial.println(
        rid.geodeticAltitudeCode
    );


    // ==================================================
    // Bytes 17-18
    // ==================================================

    Serial.print("Height code           : ");
    Serial.println(
        rid.heightCode
    );


    // ==================================================
    // Byte 19
    // ==================================================

    Serial.print("H Accuracy code       : ");
    Serial.println(
        rid.horizontalAccuracyCode
    );

    Serial.print("V Accuracy code       : ");
    Serial.println(
        rid.verticalAccuracyCode
    );


    // ==================================================
    // Byte 20
    // ==================================================

    Serial.print("Baro Accuracy code    : ");
    Serial.println(
        rid.barometricAltitudeAccuracyCode
    );

    Serial.print("Speed Accuracy code   : ");
    Serial.println(
        rid.speedAccuracyCode
    );


    // ==================================================
    // Bytes 21-22
    // ==================================================

    Serial.print("Timestamp valid       : ");
    Serial.println(
        rid.timestampValid
            ? "YES"
            : "NO"
    );

    Serial.print("Timestamp code        : ");
    Serial.println(
        rid.timestampCode
    );


    // ==================================================
    // Byte 23
    // ==================================================

    Serial.print("Timestamp Acc code    : ");
    Serial.println(
        rid.timestampAccuracyCode
    );


    Serial.println("==================================");
}

//==========================================
//RID_ENCODE
//==========================================
void printRidLocationEncoded()
{
    RidLocationMapped mapped =
        ridLocationMapper.map(droneState);

    uint8_t packet[
        RidLocationEncoder::MESSAGE_SIZE
    ];

    ridLocationEncoder.encode(
        mapped,
        packet
    );


    Serial.println();
    Serial.println("======= RID ENCODED =======");

    for (size_t i = 0;
         i < RidLocationEncoder::MESSAGE_SIZE;
         ++i)
    {
        Serial.print("Byte ");

        if (i < 10)
        {
            Serial.print(" ");
        }

        Serial.print(i);
        Serial.print(" : 0x");

        if (packet[i] < 0x10)
        {
            Serial.print("0");
        }

        Serial.println(
            packet[i],
            HEX
        );
    }

    Serial.println("===========================");
}

#if RID_LOCATION_PACKET_DIAGNOSTIC
// Print the actual mapper/encoder output after the loop's freshness updates.
void printRidLocationPacketDiagnostic(uint32_t nowMs)
{
    static_assert(RidLocationEncoder::MESSAGE_SIZE == 25, "Diagnostic expects 25 bytes");
    const RidLocationMapped mapped = ridLocationMapper.map(droneState);
    uint8_t packet[RidLocationEncoder::MESSAGE_SIZE];
    ridLocationEncoder.encode(mapped, packet);

    Serial.printf(
        "RID_LOCATION ms=%lu STATUS=%s CODE=%u POS=%s HEIGHT=%s TS=%u\n",
        static_cast<unsigned long>(nowMs),
        droneState.operationalStatusValid ? "YES" : "NO",
        static_cast<unsigned int>(mapped.operationalStatusCode),
        mapped.positionValid ? "YES" : "NO",
        mapped.heightCode != 0 ? "YES" : "NO",
        static_cast<unsigned int>(mapped.timestampCode)
    );

    constexpr char HEX_DIGITS[] = "0123456789ABCDEF";
    char hexLine[3 * RidLocationEncoder::MESSAGE_SIZE];
    for (size_t i = 0; i < RidLocationEncoder::MESSAGE_SIZE; ++i)
    {
        hexLine[3 * i] = HEX_DIGITS[packet[i] >> 4];
        hexLine[3 * i + 1] = HEX_DIGITS[packet[i] & 0x0F];
        hexLine[3 * i + 2] =
            i + 1 == RidLocationEncoder::MESSAGE_SIZE ? '\0' : ' ';
    }
    Serial.println(hexLine);
}
#endif

#if RID_BASIC_ID_PACKET_DIAGNOSTIC
void printRidBasicIdPacketDiagnostic(uint32_t nowMs)
{
    static_assert(RidBasicIdEncoder::MESSAGE_SIZE == 25, "Basic ID diagnostic expects 25 bytes");
    uint8_t packet[RidBasicIdEncoder::MESSAGE_SIZE];
    const RidBasicIdEncodeResult result = ridBasicIdEncoder.encode(
        basicIdIdentity, packet, sizeof(packet)
    );
    if (result != RidBasicIdEncodeResult::SUCCESS)
    {
        Serial.printf(
            "RID_BASIC_ID ms=%lu NOT_AVAILABLE %s; configure include/RidBasicIdConfig.h\n",
            static_cast<unsigned long>(nowMs),
            RidBasicIdEncoder::resultName(result)
        );
        return;
    }

    Serial.printf(
        "RID_BASIC_ID ms=%lu ID_TYPE=%u UA_TYPE=%u ID=%s\n",
        static_cast<unsigned long>(nowMs),
        static_cast<unsigned int>(basicIdIdentity.idType),
        static_cast<unsigned int>(basicIdIdentity.uaType),
        basicIdIdentity.uasId
    );
    constexpr char HEX_DIGITS[] = "0123456789ABCDEF";
    char hexLine[3 * RidBasicIdEncoder::MESSAGE_SIZE];
    for (size_t i = 0; i < RidBasicIdEncoder::MESSAGE_SIZE; ++i)
    {
        hexLine[3 * i] = HEX_DIGITS[packet[i] >> 4];
        hexLine[3 * i + 1] = HEX_DIGITS[packet[i] & 0x0F];
        hexLine[3 * i + 2] =
            i + 1 == RidBasicIdEncoder::MESSAGE_SIZE ? '\0' : ' ';
    }
    Serial.println(hexLine);
}
#endif

//========================================
//FRESHNESS
//=======================================

void recordMavlinkTiming(
    const mavlink_message_t& message,
    uint32_t nowMs
)
{
    // Only measure messages from the selected FC.
    if (message.sysid != TIMING_FC_SYSID ||
        message.compid != TIMING_FC_COMPID)
    {
        return;
    }

    for (auto& s : mavlinkRxStats)
    {
        if (message.msgid != s.messageId)
        {
            continue;
        }

        if (s.seen)
        {
            // Unsigned subtraction handles millis() rollover
            // for the short measurement intervals used here.
            const uint32_t dtMs =
                static_cast<uint32_t>(
                    nowMs - s.lastRxMs
                );

            s.lastIntervalMs = dtMs;
            s.intervalSumMs += dtMs;

            if (dtMs > s.maxIntervalMs)
            {
                s.maxIntervalMs = dtMs;
            }
        }

        s.seen = true;
        ++s.count;
        s.lastRxMs = nowMs;

        return;
    }
}

void printMavlinkTiming(uint32_t nowMs)
{
    Serial.println();
    Serial.println("======= MAVLINK RX TIMING =======");

    Serial.println(
        "Message                Count  Last_ms    Avg_ms   Max_ms RxAge_ms"
    );

    for (const auto& s : mavlinkRxStats)
    {
        if (!s.seen)
        {
            Serial.printf(
                "%-21s NOT RECEIVED\n",
                s.name
            );

            continue;
        }

        const uint32_t rxAgeMs =
            static_cast<uint32_t>(
                nowMs - s.lastRxMs
            );

        // One message is not enough to calculate an interval.
        if (s.count < 2)
        {
            Serial.printf(
                "%-21s %6lu %8s %9s %8s %8lu\n",
                s.name,
                static_cast<unsigned long>(s.count),
                "-",
                "-",
                "-",
                static_cast<unsigned long>(rxAgeMs)
            );

            continue;
        }

        const double avgMs =
            static_cast<double>(s.intervalSumMs) /
            static_cast<double>(s.count - 1U);

        Serial.printf(
            "%-21s %6lu %8lu %9.1f %8lu %8lu\n",
            s.name,
            static_cast<unsigned long>(s.count),
            static_cast<unsigned long>(s.lastIntervalMs),
            avgMs,
            static_cast<unsigned long>(s.maxIntervalMs),
            static_cast<unsigned long>(rxAgeMs)
        );
    }

    Serial.println("=================================");
}


void printGpiFreshness(uint32_t nowMs)
{
    // Find the existing GPI receive statistics.
    const MavlinkRxStats* gpiStats = nullptr;

    for (const auto& s : mavlinkRxStats)
    {
        if (s.messageId == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
        {
            gpiStats = &s;
            break;
        }
    }

    // Map once for this diagnostic report.
    // This function does not change DroneState.
    const RidLocationMapped mapped =
        ridLocationMapper.map(droneState);

    Serial.println();
    Serial.println("======= GPI FRESHNESS TEST =======");

    if (gpiStats != nullptr && gpiStats->seen)
    {
        const uint32_t rxAgeMs =
            static_cast<uint32_t>(
                nowMs - gpiStats->lastRxMs
            );

        Serial.printf(
            "GPI count=%lu | RxAge_ms=%lu\n",
            static_cast<unsigned long>(gpiStats->count),
            static_cast<unsigned long>(rxAgeMs)
        );
    }
    else
    {
        Serial.println(
            "GPI: NOT RECEIVED | RxAge_ms=N/A"
        );
    }

    // Validity of data currently derived from GPI.
    Serial.printf(
        "Valid: POS=%s HSPD=%s TRACK=%s VSPD=%s\n",
        droneState.positionValid ? "YES" : "NO",
        droneState.horizontalSpeedValid ? "YES" : "NO",
        droneState.trackDirectionValid ? "YES" : "NO",
        droneState.verticalSpeedValid ? "YES" : "NO"
    );

    Serial.printf(
        "Valid: HEIGHT=%s TIMESTAMP=%s\n",
        droneState.heightValid ? "YES" : "NO",
        droneState.locationTimestampValid ? "YES" : "NO"
    );

    // These sources are not invalidated by the GPI timeout.
    Serial.printf(
        "Other valid: HAE=%s PRESSURE=%s STATUS=%s\n",
        droneState.geodeticAltitudeValid ? "YES" : "NO",
        droneState.pressureAltitudeValid ? "YES" : "NO",
        droneState.operationalStatusValid ? "YES" : "NO"
    );

    // Inspect the mapper's output after freshness checking.
    Serial.printf(
        "Mapped: LAT=%ld LON=%ld VSPD=%d HEIGHT=%u TS=%u\n",
        static_cast<long>(mapped.latitudeCode),
        static_cast<long>(mapped.longitudeCode),
        static_cast<int>(mapped.verticalSpeedCode),
        static_cast<unsigned int>(mapped.heightCode),
        static_cast<unsigned int>(mapped.timestampCode)
    );

    Serial.printf(
        "Direction: EW=%u CODE=%u | HSpeed: MULT=%u CODE=%u\n",
        static_cast<unsigned int>(mapped.ewDirectionSegmentBit),
        static_cast<unsigned int>(mapped.trackDirectionCode),
        static_cast<unsigned int>(mapped.speedMultiplierBit),
        static_cast<unsigned int>(mapped.horizontalSpeedCode)
    );

    Serial.print("Operational Status Code: ");
    Serial.println(
    static_cast<uint8_t>(droneState.operationalStatus)
);

    Serial.println("=================================");
}

void printGpsRawFreshness(uint32_t nowMs)
{
    const MavlinkRxStats* gpsStats = nullptr;

    for (const auto& s : mavlinkRxStats)
    {
        if (s.messageId == MAVLINK_MSG_ID_GPS_RAW_INT)
        {
            gpsStats = &s;
            break;
        }
    }

    RidLocationMapped mapped =
        ridLocationMapper.map(droneState);

    Serial.println();
    Serial.println("======= GPS_RAW FRESHNESS TEST =======");

    if (gpsStats != nullptr && gpsStats->seen)
    {
        const uint32_t rxAgeMs =
            static_cast<uint32_t>(
                nowMs - gpsStats->lastRxMs
            );

        Serial.printf(
            "GPS_RAW count=%lu | RxAge_ms=%lu\n",
            static_cast<unsigned long>(gpsStats->count),
            static_cast<unsigned long>(rxAgeMs)
        );
    }
    else
    {
        Serial.println(
            "GPS_RAW: NOT RECEIVED | RxAge_ms=N/A"
        );
    }

    Serial.printf(
        "Valid: HAE=%s HACC=%s VACC=%s SACC=%s\n",
        droneState.geodeticAltitudeValid ? "YES" : "NO",
        droneState.horizontalAccuracyValid ? "YES" : "NO",
        droneState.verticalAccuracyValid ? "YES" : "NO",
        droneState.speedAccuracyValid ? "YES" : "NO"
    );

    Serial.printf(
        "Other valid: POS=%s PRESSURE=%s STATUS=%s\n",
        droneState.positionValid ? "YES" : "NO",
        droneState.pressureAltitudeValid ? "YES" : "NO",
        droneState.operationalStatusValid ? "YES" : "NO"
    );

    Serial.printf(
        "Mapped: HAE=%u HACC=%u VACC=%u SACC=%u\n",
        static_cast<unsigned int>(
            mapped.geodeticAltitudeCode
        ),
        static_cast<unsigned int>(
            mapped.horizontalAccuracyCode
        ),
        static_cast<unsigned int>(
            mapped.verticalAccuracyCode
        ),
        static_cast<unsigned int>(
            mapped.speedAccuracyCode
        )
    );

    Serial.println("======================================");
}

void initExtendedRidAndAntennaOnce(uint32_t nowMs)
{
    if (ridExtendedInitialized)
    {
        return;
    }
    ridExtendedInitialized = true;

#if RID_AUTH_ENABLED
    ridAuthProvider.begin();
#endif

#if RID_BLE_LEGACY_ENABLED
    if (RidSelfIdConfig::DESCRIPTION[0] != '\0')
    {
        ridBleBroadcaster.setSelfId(RidSelfIdConfig::DESC_TYPE, RidSelfIdConfig::DESCRIPTION);
    }
#if RID_AUTH_ENABLED
    ridBleBroadcaster.setAuthSource(&ridAuthProvider);
#endif
#endif

#if RID_WIFI_BROADCAST_ENABLED
    if (RidOperatorIdConfig::VALUE[0] != '\0')
    {
        ridWifiBroadcaster.setOperatorId(RidOperatorIdConfig::TYPE, RidOperatorIdConfig::VALUE);
    }
    if (RidSelfIdConfig::DESCRIPTION[0] != '\0')
    {
        ridWifiBroadcaster.setSelfId(RidSelfIdConfig::DESC_TYPE, RidSelfIdConfig::DESCRIPTION);
    }
#if RID_AUTH_ENABLED
    ridWifiBroadcaster.setAuthSource(&ridAuthProvider);
#endif
    const bool wifiOk = ridWifiBroadcaster.begin(nowMs);
    const auto wd = ridWifiBroadcaster.diagnostics();
    Serial.printf("[RID ANTENNA WIFI] init=%s step=%s ch=%u txPower=%.2fdBm mac=%02X:%02X:%02X:%02X:%02X:%02X ssid=%s beacon=%s nan=%s\n",
                  wifiOk ? "OK" : "FAILED",
                  ridWifiTransport.initializationStep(),
                  static_cast<unsigned>(wd.channel),
                  static_cast<double>(wd.txPowerQuarterDbm) * 0.25,
                  wd.mac[0], wd.mac[1], wd.mac[2], wd.mac[3], wd.mac[4], wd.mac[5],
                  wd.ssid,
                  wd.beaconEnabled ? "ON" : "OFF",
                  wd.nanEnabled ? "ON" : "OFF");
#else
    (void)nowMs;
#endif
}

void printAntennaAndAuthDiagnostics()
{
#if RID_ANTENNA_DIAGNOSTIC
#if RID_AUTH_ENABLED
    const auto as = ridAuthProvider.status();
    Serial.printf("[RID AUTH] ready=%s algo=%s type=%u len=%u pages=%u page=%u gen=%lu ts=%lu\n",
                  as.signatureReady ? "YES" : "NO",
                  as.usingEcdsaHardware ? "ECDSA-P256" : "HMAC-SHA256",
                  static_cast<unsigned>(as.authType),
                  static_cast<unsigned>(as.authDataLength),
                  static_cast<unsigned>(as.pageCount),
                  static_cast<unsigned>(as.currentPageIndex),
                  static_cast<unsigned long>(as.signatureGeneration),
                  static_cast<unsigned long>(as.astmTimestamp));
#endif
#if RID_WIFI_BROADCAST_ENABLED
    const auto wd = ridWifiBroadcaster.diagnostics();
    Serial.printf("[RID ANTENNA] ble_tx=%ddBm wifi_ch=%u wifi_tx=%.2fdBm pack_msgs=%u beacon_tx=%lu nan_sync=%lu nan_act=%lu err=%lu\n",
#if RID_BLE_LEGACY_ENABLED
                  static_cast<int>(ridBleTransport.txPowerDbm()),
#else
                  0,
#endif
                  static_cast<unsigned>(wd.channel),
                  static_cast<double>(wd.txPowerQuarterDbm) * 0.25,
                  static_cast<unsigned>(wd.lastPackMessageCount),
                  static_cast<unsigned long>(wd.beaconTxCount),
                  static_cast<unsigned long>(wd.nanSyncTxCount),
                  static_cast<unsigned long>(wd.nanActionTxCount),
                  static_cast<unsigned long>(wd.txErrorCount));
#endif
#endif
}

//========================================
//VOID_SETUP
//========================================

void setup()
{
    Serial.begin(115200);

    delay(2000);

#if RID_BLE_LEGACY_ENABLED
    // Initialize once before opening UART; runtime GAP operations never wait.
    ridBleBroadcaster.setLocationObserver(&ridSystemLocationPairing);
    ridBleBroadcaster.setSystemProvider(&ridSystemBleProvider); // OFF by default; no permissive TX mode.
#if RID_LOCATION_L4_DIAGNOSTIC
    ridBleBroadcaster.setLocationDiagnostics(&ridLocationL4);
#endif
    ridBleBroadcaster.begin(millis());
#endif

#if RID_UART_RX_BUFFER_4096_EXPERIMENT
    // The API stores the request; allocation happens in begin(), not here.
    const size_t rxBufferAccepted = FCSerial.setRxBufferSize(4096);
#endif
    FCSerial.begin(
        115200,
        SERIAL_8N1,
        FC_RX,
        FC_TX
    );
#if RID_UART_RX_BUFFER_4096_EXPERIMENT
    Serial.printf("[RID UART RX AB] requested=4096 api_size=%u accepted=%s uart_started=%s installed_size=UNVERIFIED\n",
        static_cast<unsigned>(rxBufferAccepted), rxBufferAccepted == 4096 ? "YES" : "NO",
        FCSerial ? "YES" : "NO");
#endif

    Serial.println();
    Serial.println("====================================");
    Serial.println(" M5Stick MAVLink MULTI MSG TEST");
    Serial.println("====================================");

    Serial.println("RX   : GPIO33");
    Serial.println("Baud : 115200");
    Serial.println();
}


// ======================================================
// LOOP
// ======================================================

void loop()
{
#if RID_TRANSPORT_DIAGNOSTIC
    ridTransportDiagnostics.uartService(millis());
    ridTransportDiagnostics.availableBeforeDrain(static_cast<uint32_t>(FCSerial.available()));
#endif
#if defined(RID_USB_MAVLINK_INPUT) && RID_USB_MAVLINK_INPUT
    while (FCSerial.available() > 0 || Serial.available() > 0)
    {
        uint8_t c = (FCSerial.available() > 0) ? FCSerial.read() : Serial.read();
#else
    while (FCSerial.available() > 0)
    {
        uint8_t c = FCSerial.read();
#endif

        byteCount++;

#if RID_TRANSPORT_DIAGNOSTIC
        const uint64_t parserStartUs=static_cast<uint64_t>(esp_timer_get_time());
        ridTransportDiagnostics.uartService(static_cast<uint32_t>(parserStartUs/1000));
#endif
        if (mavlink_parse_char(
                MAVLINK_COMM_0,
                c,
                &msg,
                &status))
        {   
            const uint32_t rxNowMs = millis();

// This function already filters the selected FC.
recordMavlinkTiming(msg, rxNowMs);

// Use the same selected source for DroneState updates.
if (msg.sysid == TIMING_FC_SYSID &&
    msg.compid == TIMING_FC_COMPID)
{
    mavlinkAdapter.handleMessage(msg, rxNowMs);
#if RID_TRANSPORT_DIAGNOSTIC
    if(msg.msgid==MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
        ridTransportDiagnostics.gpi(mavlinkAdapter.locationApplicability());
#endif
    // Observe every selected message so a batch cannot hide contradictory
    // lifecycle evidence. Source timestamps remain the adapter's RX times.
    updateRidTakeoffFromMavlink(ridTakeoffSnapshot, mavlinkAdapter, droneState, rxNowMs);
#if RID_BLE_LEGACY_ENABLED
    // Observe timestamp fields without altering adapter/state production policy.
    if (msg.msgid == MAVLINK_MSG_ID_SYSTEM_TIME)
        ridLocationAgeMonitor.observeSystemTime(mavlink_msg_system_time_get_time_boot_ms(&msg), rxNowMs);
    else if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
        ridLocationAgeMonitor.observePosition(mavlinkAdapter.locationApplicability());
#endif
    // Genuine per-message provenance; no additional Location guard snapshots.
    const auto pairingUtc = mavlinkAdapter.utcEvidence(rxNowMs);
    ridSystemLocationPairing.observeContext(msg.sysid, msg.compid, ridTakeoffSnapshot, pairingUtc, rxNowMs);
    if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
    {
        ridSystemLocationPairing.observeGpi(mavlinkAdapter.locationApplicability(), droneState, pairingUtc);
#if RID_LOCATION_L4_DIAGNOSTIC && RID_BLE_LEGACY_ENABLED
        ridLocationL4.observeGpi(mavlinkAdapter.locationApplicability(), ridSystemLocationPairing.applicabilityEvidence().event,
                               mavlinkAdapter.locationClockGeneration());
#endif
        ridSystemPreparation.observeApplicability(ridSystemLocationPairing.applicabilityEvidence(),
                                                 ridSystemLocationPairing.applicabilityContext(), rxNowMs);
    }
#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
    if(msg.msgid==MAVLINK_MSG_ID_SYSTEM_TIME || msg.msgid==MAVLINK_MSG_ID_GPS_RAW_INT ||
       msg.msgid==MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
        ridSystemTimeEvidence.observe(msg,rxNowMs,mavlinkAdapter.locationApplicability(),
            ridSystemLocationPairing.applicabilityContext(),mavlinkAdapter.locationSourceGeneration(),
            mavlinkAdapter.locationClockGeneration());
#endif
}

            messageCount++;
         if(!TIMING_ONLY){
            switch (msg.msgid)
            {
                case MAVLINK_MSG_ID_HEARTBEAT:
                    handleHeartbeat(msg);
                    break;

                case MAVLINK_MSG_ID_SYS_STATUS:
                    handleSysStatus(msg);
                    break;

                case MAVLINK_MSG_ID_GPS_RAW_INT:
                    handleGpsRaw(msg);
                    break;

                case MAVLINK_MSG_ID_ATTITUDE:
                    handleAttitude(msg);
                    break;

                case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
                    handleGlobalPosition(msg);
                    break;

                case MAVLINK_MSG_ID_VFR_HUD:
                    handleVfrHud(msg);
                    break;
                case MAVLINK_MSG_ID_SCALED_PRESSURE:
                    handleScaledPressureDebug(msg);
                    break;
                case MAVLINK_MSG_ID_EXTENDED_SYS_STATE:
                    handleExtendedSysStateDebug(msg);
                    break;
                case MAVLINK_MSG_ID_SYSTEM_TIME:
                    handleSystemTimeDebug(msg);
                    break;
                default:
                    break;
            }
         }
    }
#if RID_TRANSPORT_DIAGNOSTIC
        ridTransportDiagnostics.parserDispatch(static_cast<uint32_t>(parserStartUs),
            static_cast<uint32_t>(esp_timer_get_time()));
#endif
}


    // Check timeouts on every loop, even when UART receives nothing.
const uint32_t freshnessNowMs = millis();

// Always check freshness, even when no UART data arrives.
mavlinkAdapter.updateFreshness(freshnessNowMs);
// Run even without UART traffic, TIMING_ONLY prints, or enabled diagnostics.
updateRidTakeoffFromMavlink(ridTakeoffSnapshot, mavlinkAdapter, droneState, freshnessNowMs);
// Prepare only after production freshness and tracker updates. No BLE handoff.
ridSystemLocationPairing.observeContext(TIMING_FC_SYSID, TIMING_FC_COMPID, ridTakeoffSnapshot,
                                      mavlinkAdapter.utcEvidence(freshnessNowMs), freshnessNowMs);
ridSystemPreparation.prepare(ridTakeoffSnapshot, ridSystemLocationPairing.applicabilityEvidence(),
                             ridSystemLocationPairing.applicabilityContext(), freshnessNowMs);
RidSystemBleContext systemBleContext;
systemBleContext.utcGenerationAvailable=true;
systemBleContext.utcGeneration=mavlinkAdapter.locationClockGeneration();
systemBleContext.utcQuarantined=mavlinkAdapter.locationUtcQuarantinedForDiagnostics();
systemBleContext.sourceGenerationAvailable=mavlinkAdapter.locationApplicability().observed;
systemBleContext.sourceGeneration=mavlinkAdapter.locationApplicability().sourceGeneration;
#if RID_BLE_LEGACY_ENABLED
#if RID_LOCATION_L4_DIAGNOSTIC
ridLocationL4.context(ridSystemLocationPairing.applicabilityContext().clockGeneration,
    mavlinkAdapter.locationClockGeneration(), mavlinkAdapter.locationUtcQuarantinedForDiagnostics(),
    droneState.locationTimestampValid, mavlinkAdapter.utcEvidence(freshnessNowMs));
#endif
#if RID_LOCATION_L4_DIAGNOSTIC || RID_TRANSPORT_DIAGNOSTIC
RidLocationAgeOperands l4Operands;
auto outgoingLocationGuard = ridLocationAgeMonitor.snapshot(freshnessNowMs, &l4Operands);
#else
auto outgoingLocationGuard = ridLocationAgeMonitor.snapshot(freshnessNowMs);
#endif
outgoingLocationGuard.utcGenerationAvailable = true;
outgoingLocationGuard.utcGeneration = mavlinkAdapter.locationClockGeneration();
#if RID_TRANSPORT_DIAGNOSTIC
ridTransportDiagnostics.guard(freshnessNowMs,outgoingLocationGuard,l4Operands);
#endif
#if RID_LOCATION_L4_DIAGNOSTIC
ridLocationL4.guard(freshnessNowMs, outgoingLocationGuard, l4Operands);
#endif
ridSystemLocationPairing.update(ridSystemPreparation, droneState, outgoingLocationGuard, freshnessNowMs);
initExtendedRidAndAntennaOnce(freshnessNowMs);
RidBleLocationContext locationContext;
locationContext.available = true;
locationContext.location = mavlinkAdapter.locationApplicability();
locationContext.continuity = ridSystemLocationPairing.applicabilityContext();
locationContext.utcQuarantined = mavlinkAdapter.locationUtcQuarantinedForDiagnostics();
locationContext.ageMonitor = &ridLocationAgeMonitor;
ridBleBroadcaster.update(freshnessNowMs, droneState, outgoingLocationGuard, &locationContext, &systemBleContext);
#if RID_WIFI_BROADCAST_ENABLED
{
    const auto sysEval = ridBleBroadcaster.systemEvaluation();
    const auto* sysCand = ridBleBroadcaster.selectedSystemForDiagnostics();
    const uint8_t* sysPkt = (sysEval.transmissionAuthorized && sysCand != nullptr) ? sysCand->systemPacket : nullptr;
    ridWifiBroadcaster.update(freshnessNowMs, droneState, outgoingLocationGuard, sysPkt, sysEval.transmissionAuthorized);
}
#endif
if (static_cast<uint32_t>(freshnessNowMs - lastAntennaDiagnosticMs) >= 5000)
{
    lastAntennaDiagnosticMs = freshnessNowMs;
    printAntennaAndAuthDiagnostics();
}
if (static_cast<uint32_t>(freshnessNowMs - lastRidBleSummaryMs) >= 5000)
{
    lastRidBleSummaryMs = freshnessNowMs;
    printRidBleSummary(ridBleBroadcaster.diagnostics(freshnessNowMs));
    if(RID_BLE_TIMING_DIAGNOSTIC)printRidBleTiming();
    if(RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC)queueRidBleExclusions();
#if RID_LOCATION_L4_DIAGNOSTIC
    ridLocationL4.beginReport(freshnessNowMs);
#endif
}
#if RID_LOCATION_L4_DIAGNOSTIC
drainLocationL4(); // One self-contained, already-bufferable chunk per UART/parser loop.
#endif
if(RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC)drainRidBleExclusions();
#endif
// Independent provider retirement also runs when BLE/diagnostics are disabled.
ridSystemBleProvider.update(systemBleContext,freshnessNowMs);
#if RID_TAKEOFF_DIAGNOSTIC
if (static_cast<uint32_t>(freshnessNowMs - lastTakeoffDiagnosticMs) >= 5000)
{
    lastTakeoffDiagnosticMs = freshnessNowMs;
    printTakeoffDiagnostic(freshnessNowMs);
}
#endif
// A constant conditional keeps diagnostic code type-checked in default builds;
// printing never drives the gate, tracker, telemetry processing or BLE schedule.
if (RID_SYSTEM_DIAGNOSTIC &&
    static_cast<uint32_t>(freshnessNowMs - lastSystemDiagnosticMs) >= SYSTEM_DIAGNOSTIC_PERIOD_MS)
{
    lastSystemDiagnosticMs = freshnessNowMs;
    printSystemDiagnostic(ridSystemPreparation.result());
}
#if RID_LOCATION_PACKET_DIAGNOSTIC
if (static_cast<uint32_t>(
        freshnessNowMs - lastRidLocationPacketPrintMs
    ) >= RID_LOCATION_PACKET_PERIOD_MS)
{
    lastRidLocationPacketPrintMs = freshnessNowMs;
    printRidLocationPacketDiagnostic(freshnessNowMs);
}
#endif

#if RID_BASIC_ID_PACKET_DIAGNOSTIC
if (static_cast<uint32_t>(
        freshnessNowMs - lastRidBasicIdPacketPrintMs
    ) >= RID_BASIC_ID_PACKET_PERIOD_MS)
{
    lastRidBasicIdPacketPrintMs = freshnessNowMs;
    printRidBasicIdPacketDiagnostic(freshnessNowMs);
}
#endif

#if RID_MAVLINK_VERBOSE_DIAGNOSTIC
if (static_cast<uint32_t>(
        freshnessNowMs - lastGpsRawFreshnessPrintMs
    ) >= GPS_RAW_DEBUG_PERIOD_MS)
{
    lastGpsRawFreshnessPrintMs = freshnessNowMs;

    printGpsRawFreshness(freshnessNowMs);
}

// Print a short report once per second.
if (static_cast<uint32_t>(
        freshnessNowMs - lastGpiFreshnessPrintMs
    ) >= GPI_DEBUG_PERIOD_MS)
{
    lastGpiFreshnessPrintMs = freshnessNowMs;

    printGpiFreshness(freshnessNowMs);
}
    // Bao cao parser moi 5 giay
    if (millis() - lastReport >= 5000)
    {
        lastReport = millis();

        Serial.println();
        Serial.println("----- MAVLINK STAT -----");

        Serial.print("Bytes received : ");
        Serial.println(byteCount);

        Serial.print("Messages parsed: ");
        Serial.println(messageCount);

        Serial.println("------------------------");
    }
     if (!TIMING_ONLY &&
    millis() - lastDroneStatePrint >= 1000)
{
    lastDroneStatePrint = millis();

    printDroneState();
    printRidLocationMapped();
    printRidLocationEncoded();
}

const uint32_t reportNowMs = millis();

if (static_cast<uint32_t>(
        reportNowMs - lastTimingReportMs
    ) >= TIMING_REPORT_PERIOD_MS)
{
    lastTimingReportMs = reportNowMs;

    printMavlinkTiming(reportNowMs);
}
#endif
#if RID_TRANSPORT_DIAGNOSTIC
drainTransportDiagnostics();
#endif
#if RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC
drainSystemTimeEvidence();
#endif
}
