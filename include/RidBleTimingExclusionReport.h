#pragma once

#include "RidBleBroadcaster.h"
#include <stdio.h>
#include <string.h>

#ifndef RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC
#define RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC 1
#endif
static_assert(RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC==0 || RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC==1,
              "Exclusion print flag must be 0 or 1; collection/acceptance are independent");

// One coherent five-second snapshot, word-wrapped into independent complete
// lines that fit the UART FIFO. No Serial access, heap, waits or L4 dependency.
// Main drains at most one line when availableForWrite() can accept all of it.
class RidBleTimingExclusionReport
{
public:
    static constexpr size_t CAPACITY=6144, LINE_LIMIT=112;
    bool begin(const RidBlePublicationStats (&rows)[4],const RidBleTimingExclusionEvidence& last,uint32_t now)
    {
        if(!RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC)return false;
        if(pending()){if(skipped!=UINT64_MAX)++skipped;return false;}
        length=offset=lineUsed=0;truncated=false;
        const unsigned order[]={1,0,2,3};
        for(unsigned i:order)
        {
            const auto& s=rows[i];
            snprintf(header,sizeof(header),"[RID BLE TIMING EXCLUSION] msg=%s t=%lu",
                RidBleBroadcaster::messageName(static_cast<RidBleMessageType>(i)),static_cast<unsigned long>(now));
            number("started",s.startedCount);number("samples",s.intervalSampleCount);number("excluded",s.excludedCount);
            number("mr",s.reasonCount(RidBleTimingExclusion::MISSING_REQUEST));
            number("dup",s.reasonCount(RidBleTimingExclusion::DUPLICATE_OR_STALE_REQUEST));
            number("mc",s.reasonCount(RidBleTimingExclusion::MISSING_COMPLETION));
            number("before",s.reasonCount(RidBleTimingExclusion::BEFORE_REQUEST));
            number("future",s.reasonCount(RidBleTimingExclusion::FUTURE_COMPLETION));
            number("ambig",s.ambiguousIntervalCount);number("base",s.baselineEstablishmentCount);number("reset",s.baselineResetCount);
            number("ff",s.futureCount(RidBleFutureClass::STALE_EVALUATION_CANDIDATE));
            number("fp",s.futureCount(RidBleFutureClass::AFTER_PROCESSING));
            number("fa",s.futureCount(RidBleFutureClass::AMBIGUOUS));
            number("fu",s.futureCount(RidBleFutureClass::PROCESSING_UNAVAILABLE));
            text("diagSat",s.diagnosticCountSaturated?"YES":"NO");endLine();
        }
        if(last.available)
        {
            snprintf(header,sizeof(header),"[RID BLE TIMING EXCLUSION LAST] msg=%s n=%llu",
                RidBleBroadcaster::messageName(static_cast<RidBleMessageType>(last.messageIndex)),static_cast<unsigned long long>(last.count));
            text("reason",RidBleTimingExclusionAnalysis::reasonName(last.reason));
            text("class",RidBleTimingExclusionAnalysis::className(last.futureClass));
            optional("request",last.identity.available,last.identity.request);
            optional("selection",last.identity.locationSelectionAvailable,last.identity.locationSelection);
            optional("pair",last.identity.systemHandleAvailable,last.identity.systemHandle);
            optional("R",last.identity.available,last.requestedMs);optional("C",last.completionAvailable,last.completedMs);
            number("E",last.evaluatedMs);optional("P",last.processingAvailable,last.processingMs);
            number("F",last.validatedMs); // Fresh observer evaluation; E remains the saved application tick.
            delta("cr_mod","cr_s",last.callbackMinusRequest);delta("ec_mod","ec_s",last.evaluationMinusCallback);
            delta("pc_mod","pc_s",last.processingMinusCallback);delta("pe_mod","pe_s",last.processingMinusEvaluation);
            delta("fc_mod","fc_s",last.validationMinusCallback);
            text("revoked",last.selectionRevoked?"YES":"NO");text("countSat",last.countSaturated?"YES":"NO");endLine();
        }
        else
        {
            snprintf(header,sizeof(header),"[RID BLE TIMING EXCLUSION LAST]");text("available","NO");endLine();
        }
        if(skipped)
        {snprintf(header,sizeof(header),"[RID BLE TIMING EXCLUSION]");number("skippedReports",skipped);endLine();}
        if(truncated)
        {
            const char* marker="[RID BLE TIMING EXCLUSION] report=TRUNCATED\n";
            length=strlen(marker);memcpy(data,marker,length);offset=0;
        }
        return true;
    }
    bool pending()const{return offset<length;}
    const char* nextLine(size_t& size)const
    {
        size=0;if(!pending())return nullptr;
        while(offset+size<length && data[offset+size]!='\n')++size;
        if(offset+size<length)++size;
        return data+offset;
    }
    void consumeLine(){size_t n=0;nextLine(n);offset+=n;}
    uint64_t skippedReports()const{return skipped;}
private:
    char data[CAPACITY]={}, header[96]={};
    size_t length=0,offset=0,lineUsed=0;
    uint64_t skipped=0;
    bool truncated=false;
    void append(const char* value,size_t n)
    {if(length+n>CAPACITY){truncated=true;return;}memcpy(data+length,value,n);length+=n;}
    void endLine(){if(lineUsed){append("\n",1);lineUsed=0;}}
    void token(const char* value)
    {
        const size_t n=strlen(value),h=strlen(header);
        if(h+1+n+1>LINE_LIMIT){truncated=true;return;}
        if(lineUsed && lineUsed+1+n+1>LINE_LIMIT)endLine();
        if(!lineUsed){append(header,h);lineUsed=h;}
        append(" ",1);append(value,n);lineUsed+=1+n;
    }
    void text(const char* key,const char* value)
    {char buffer[80];snprintf(buffer,sizeof(buffer),"%s=%s",key,value);token(buffer);}
    void number(const char* key,uint64_t value)
    {char buffer[64];snprintf(buffer,sizeof(buffer),"%s=%llu",key,static_cast<unsigned long long>(value));token(buffer);}
    void optional(const char* key,bool available,uint64_t value){if(available)number(key,value);else text(key,"NA");}
    void delta(const char* rawKey,const char* signedKey,const RidBleTimingDifference& d)
    {
        optional(rawKey,d.available,d.modularMs);
        if(d.signedAvailable)
        {char buffer[64];snprintf(buffer,sizeof(buffer),"%s=%lld",signedKey,static_cast<long long>(d.signedMs));token(buffer);}
        else text(signedKey,"NA");
    }
};
