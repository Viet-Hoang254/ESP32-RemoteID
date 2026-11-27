// The runner compiles the CURRENT main.cpp setup() below against these doubles.
// This verifies call order/diagnostics, not allocation or physical UART behavior.
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

namespace {
unsigned checks=0,failures=0;
std::vector<std::string> calls;
#define CHECK(x) do { ++checks; if(!(x)) { ++failures; std::printf("FAIL %d: %s\n",__LINE__,#x); } } while(0)

struct Console {
    std::string report, startup;
    void begin(unsigned baud) { CHECK(baud==115200);calls.push_back("console.begin"); }
    void println(const char* text="") { startup+=std::string(text)+"\n"; }
    void printf(const char* format,...) {
        char buffer[256];va_list args;va_start(args,format);
        const int n=std::vsnprintf(buffer,sizeof(buffer),format,args);va_end(args);
        CHECK(n>0 && static_cast<size_t>(n)<sizeof(buffer));report+=buffer;
        calls.push_back("console.report");
    }
} Serial;

struct Uart {
    size_t requested=256, apiResult=4096, resizeArgument=0;
    bool installed=false, failBegin=false;
    unsigned resizeCalls=0,beginCalls=0,baud=0,format=0;
    int rx=-1,tx=-1;
    mutable unsigned boolReads=0;
    size_t setRxBufferSize(size_t size) {
        ++resizeCalls;resizeArgument=size;calls.push_back("uart.resize");
        if(installed)return 0; // The installed framework refuses late resize.
        if(apiResult)requested=apiResult;
        return apiResult;
    }
    void begin(unsigned b,unsigned f,int r,int t) {
        ++beginCalls;baud=b;format=f;rx=r;tx=t;installed=!failBegin;
        calls.push_back("uart.begin");
    }
    operator bool()const { ++boolReads;return installed; }
} FCSerial;

struct Broadcaster {
    void setLocationObserver(void*) { calls.push_back("ble.observer"); }
    void setSystemProvider(void*) { calls.push_back("ble.provider"); }
    void begin(unsigned) { calls.push_back("ble.begin"); }
} ridBleBroadcaster;
int ridSystemLocationPairing=0,ridSystemBleProvider=0;
const unsigned SERIAL_8N1=0x800001c;
void delay(unsigned duration) { CHECK(duration==2000);calls.push_back("delay"); }
unsigned millis() { return 2000; }
} // namespace

#include "uart_rx_setup_under_test.h"
static_assert(RID_UART_RX_BUFFER_4096_EXPERIMENT==EXPECT_EXPERIMENT,"unexpected experiment default");

void exercise(size_t apiResult,bool failBegin,bool alreadyInstalled=false)
{
    calls.clear();Serial=Console();FCSerial=Uart();
    FCSerial.apiResult=apiResult;FCSerial.failBegin=failBegin;FCSerial.installed=alreadyInstalled;
    setup();
    std::vector<std::string> expected={"console.begin","delay","ble.observer","ble.provider","ble.begin"};
#if RID_UART_RX_BUFFER_4096_EXPERIMENT
    expected.push_back("uart.resize");
#endif
    expected.push_back("uart.begin");
#if RID_UART_RX_BUFFER_4096_EXPERIMENT
    expected.push_back("console.report");
#endif
    CHECK(calls==expected);CHECK(FCSerial.beginCalls==1);
    CHECK(FCSerial.baud==115200 && FCSerial.format==SERIAL_8N1 && FCSerial.rx==33 && FCSerial.tx==32);
    CHECK(Serial.startup=="\n====================================\n M5Stick MAVLink MULTI MSG TEST\n====================================\nRX   : GPIO33\nBaud : 115200\n\n");
#if RID_UART_RX_BUFFER_4096_EXPERIMENT
    const size_t accepted=alreadyInstalled?0:apiResult;
    CHECK(FCSerial.resizeCalls==1 && FCSerial.resizeArgument==4096);
    CHECK(FCSerial.requested==(accepted?accepted:256));CHECK(FCSerial.boolReads==1);
    const std::string expectedReport="[RID UART RX AB] requested=4096 api_size="+std::to_string(accepted)+
        " accepted="+(accepted==4096?"YES":"NO")+" uart_started="+(failBegin?"NO":"YES")+
        " installed_size=UNVERIFIED\n";
    CHECK(Serial.report==expectedReport);
#else
    CHECK(FCSerial.resizeCalls==0 && FCSerial.requested==256);
    CHECK(Serial.report.empty() && FCSerial.boolReads==0); // Baseline has no extra API/logging.
#endif
}

int main()
{
    exercise(4096,false);exercise(0,false);exercise(129,false);
    exercise(4096,true);exercise(4096,false,true);
    std::printf("UART RX experiment=%d transport=%d: %u checks, %u failures\n",
        RID_UART_RX_BUFFER_4096_EXPERIMENT,RID_TRANSPORT_DIAGNOSTIC,checks,failures);
    return failures?1:0;
}
