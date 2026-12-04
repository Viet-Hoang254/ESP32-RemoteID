#include "RidWifiFrameBuilder.h"

#include <string.h>

namespace
{

constexpr uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint8_t NAN_MULTICAST_DA[6] = {0x51, 0x6F, 0x9A, 0x01, 0x00, 0x00};
constexpr uint8_t NAN_CLUSTER_BSSID[6] = {0x50, 0x6F, 0x9A, 0x01, 0x00, 0xFF};
constexpr uint8_t NAN_SERVICE_ID[6] = {0x88, 0x69, 0x19, 0x9D, 0x92, 0x09}; // "org.opendroneid.remoteid"

inline void writeUInt16LE(uint8_t* out, uint16_t val)
{
    out[0] = static_cast<uint8_t>(val & 0xFF);
    out[1] = static_cast<uint8_t>((val >> 8) & 0xFF);
}

inline void writeUInt64LE(uint8_t* out, uint64_t val)
{
    for (int i = 0; i < 8; ++i)
    {
        out[i] = static_cast<uint8_t>((val >> (i * 8)) & 0xFF);
    }
}

void writeMacHeader(
    uint8_t* out,
    uint8_t fc0,
    uint8_t fc1,
    const uint8_t addr1[6],
    const uint8_t addr2[6],
    const uint8_t addr3[6],
    uint16_t sequenceNumber)
{
    out[0] = fc0;
    out[1] = fc1;
    out[2] = 0x00;
    out[3] = 0x00;
    memcpy(out + 4, addr1, 6);
    memcpy(out + 10, addr2, 6);
    memcpy(out + 16, addr3, 6);
    const uint16_t seqCtrl = static_cast<uint16_t>((sequenceNumber & 0x0FFFU) << 4);
    writeUInt16LE(out + 22, seqCtrl);
}

bool isValidMessagePack(const uint8_t* pack, size_t len)
{
    if (pack == nullptr || len < RidMessagePackEncoder::HEADER_SIZE + RidMessagePackEncoder::SINGLE_MESSAGE_SIZE ||
        len > RidMessagePackEncoder::MAX_PACK_SIZE)
    {
        return false;
    }
    if (pack[0] != 0xF2 || pack[1] != RidMessagePackEncoder::SINGLE_MESSAGE_SIZE)
    {
        return false;
    }
    const size_t msgCount = pack[2];
    return msgCount >= 1 && msgCount <= RidMessagePackEncoder::MAX_MESSAGES &&
           len == RidMessagePackEncoder::HEADER_SIZE + msgCount * RidMessagePackEncoder::SINGLE_MESSAGE_SIZE;
}

} // namespace

bool RidWifiFrameBuilder::buildBeaconFrame(
    const uint8_t srcMac[MAC_SIZE],
    const char* ssid,
    uint8_t channel,
    uint16_t sequenceNumber,
    uint64_t timestampUs,
    uint8_t messageCounter,
    const uint8_t* messagePack,
    size_t messagePackLen,
    uint8_t* outFrame,
    size_t outCapacity,
    size_t* outFrameLen)
{
    if (outFrameLen != nullptr)
    {
        *outFrameLen = 0;
    }
    if (srcMac == nullptr || ssid == nullptr || outFrame == nullptr ||
        channel < 1 || channel > 13 || !isValidMessagePack(messagePack, messagePackLen))
    {
        return false;
    }

    const size_t ssidLen = strlen(ssid);
    if (ssidLen == 0 || ssidLen > 32)
    {
        return false;
    }

    // 24 MAC + 12 Fixed + (2 + ssidLen) SSID + 10 Rates + 3 DS + (7 + messagePackLen) Vendor IE
    const size_t vendorPayloadLen = 3 + 1 + 1 + messagePackLen; // OUI + VendorType + Counter + Pack
    if (vendorPayloadLen > 255)
    {
        return false;
    }
    const size_t totalLen = 24 + 12 + (2 + ssidLen) + 10 + 3 + (2 + vendorPayloadLen);
    if (outCapacity < totalLen)
    {
        return false;
    }

    size_t pos = 0;
    writeMacHeader(outFrame, 0x80, 0x00, BROADCAST_MAC, srcMac, srcMac, sequenceNumber);
    pos += 24;

    // Fixed parameters: Timestamp (8B), Beacon Interval = 100 TU (2B), Capability = 0x0421 (2B)
    writeUInt64LE(outFrame + pos, timestampUs);
    pos += 8;
    writeUInt16LE(outFrame + pos, 100);
    pos += 2;
    writeUInt16LE(outFrame + pos, 0x0421);
    pos += 2;

    // SSID IE (0x00)
    outFrame[pos++] = 0x00;
    outFrame[pos++] = static_cast<uint8_t>(ssidLen);
    memcpy(outFrame + pos, ssid, ssidLen);
    pos += ssidLen;

    // Supported Rates IE (0x01)
    static const uint8_t SUPPORTED_RATES[10] = {
        0x01, 0x08, 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24
    };
    memcpy(outFrame + pos, SUPPORTED_RATES, sizeof(SUPPORTED_RATES));
    pos += sizeof(SUPPORTED_RATES);

    // DS Parameter Set IE (0x03)
    outFrame[pos++] = 0x03;
    outFrame[pos++] = 0x01;
    outFrame[pos++] = channel;

    // OpenDroneID Vendor-Specific IE (0xDD, ASTM Table 20)
    outFrame[pos++] = 0xDD;
    outFrame[pos++] = static_cast<uint8_t>(vendorPayloadLen);
    outFrame[pos++] = 0xFA;
    outFrame[pos++] = 0x0B;
    outFrame[pos++] = 0xBC;
    outFrame[pos++] = 0x0D;
    outFrame[pos++] = messageCounter;
    memcpy(outFrame + pos, messagePack, messagePackLen);
    pos += messagePackLen;

    if (outFrameLen != nullptr)
    {
        *outFrameLen = pos;
    }
    return true;
}

bool RidWifiFrameBuilder::buildNanSyncBeaconFrame(
    const uint8_t srcMac[MAC_SIZE],
    uint16_t sequenceNumber,
    uint64_t timestampUs,
    uint8_t* outFrame,
    size_t outCapacity,
    size_t* outFrameLen)
{
    if (outFrameLen != nullptr)
    {
        *outFrameLen = 0;
    }
    // 24 MAC + 12 Fixed + 27 NAN IE = 63 bytes
    constexpr size_t TOTAL_LEN = 24 + 12 + 27;
    if (srcMac == nullptr || outFrame == nullptr || outCapacity < TOTAL_LEN)
    {
        return false;
    }

    size_t pos = 0;
    writeMacHeader(outFrame, 0x80, 0x00, BROADCAST_MAC, srcMac, NAN_CLUSTER_BSSID, sequenceNumber);
    pos += 24;

    writeUInt64LE(outFrame + pos, timestampUs);
    pos += 8;
    writeUInt16LE(outFrame + pos, 0x0200); // 512 TU
    pos += 2;
    writeUInt16LE(outFrame + pos, 0x0420);
    pos += 2;

    // NAN IE (0xDD, Length = 0x19 = 25 bytes, Table 19)
    outFrame[pos++] = 0xDD;
    outFrame[pos++] = 0x19;
    outFrame[pos++] = 0x50;
    outFrame[pos++] = 0x6F;
    outFrame[pos++] = 0x9A;
    outFrame[pos++] = 0x13;

    // Master Indication Attribute (Attr ID 0x00, Len 2)
    outFrame[pos++] = 0x00;
    writeUInt16LE(outFrame + pos, 2);
    pos += 2;
    outFrame[pos++] = 0xFE; // Master Preference
    outFrame[pos++] = 0xEA; // Random Factor

    // Cluster Attribute (Attr ID 0x01, Len 13)
    outFrame[pos++] = 0x01;
    writeUInt16LE(outFrame + pos, 13);
    pos += 2;
    memcpy(outFrame + pos, srcMac, 6);
    pos += 6;
    outFrame[pos++] = 0xEA; // Random Factor
    outFrame[pos++] = 0xFE; // Master Preference
    outFrame[pos++] = 0x00; // Hop count to Anchor Master
    outFrame[pos++] = 0x00; // Anchor Master Beacon Tx Time (4B)
    outFrame[pos++] = 0x00;
    outFrame[pos++] = 0x00;
    outFrame[pos++] = 0x00;

    if (outFrameLen != nullptr)
    {
        *outFrameLen = pos;
    }
    return true;
}

bool RidWifiFrameBuilder::buildNanActionFrame(
    const uint8_t srcMac[MAC_SIZE],
    uint16_t sequenceNumber,
    uint8_t messageCounter,
    uint8_t serviceUpdateIndicator,
    const uint8_t* messagePack,
    size_t messagePackLen,
    uint8_t* outFrame,
    size_t outCapacity,
    size_t* outFrameLen)
{
    if (outFrameLen != nullptr)
    {
        *outFrameLen = 0;
    }
    if (srcMac == nullptr || outFrame == nullptr || !isValidMessagePack(messagePack, messagePackLen))
    {
        return false;
    }

    // 24 MAC + 6 Public Action + (3 + 11 + messagePackLen) SDA + 7 SDEA
    const size_t sdaLen = 6 + 1 + 1 + 1 + 1 + 1 + messagePackLen; // 11 + messagePackLen (14 + N*25)
    const size_t totalLen = 24 + 6 + 3 + sdaLen + 7;
    if (outCapacity < totalLen)
    {
        return false;
    }

    size_t pos = 0;
    writeMacHeader(outFrame, 0xD0, 0x00, NAN_MULTICAST_DA, srcMac, NAN_CLUSTER_BSSID, sequenceNumber);
    pos += 24;

    // Public Action Frame Body (ASTM Table 18)
    outFrame[pos++] = 0x04; // Category: Public Action
    outFrame[pos++] = 0x09; // Action: Vendor Specific
    outFrame[pos++] = 0x50; // Wi-Fi Alliance OUI
    outFrame[pos++] = 0x6F;
    outFrame[pos++] = 0x9A;
    outFrame[pos++] = 0x13; // NAN OUI Type

    // NAN Service Descriptor Attribute (Attr ID 0x03)
    outFrame[pos++] = 0x03;
    writeUInt16LE(outFrame + pos, static_cast<uint16_t>(sdaLen));
    pos += 2;
    memcpy(outFrame + pos, NAN_SERVICE_ID, sizeof(NAN_SERVICE_ID));
    pos += sizeof(NAN_SERVICE_ID);
    outFrame[pos++] = 0x01; // Instance ID
    outFrame[pos++] = 0x00; // Requestor Instance ID
    outFrame[pos++] = 0x10; // Service Control (Publish + Service Info)
    outFrame[pos++] = static_cast<uint8_t>(1 + messagePackLen); // Service Info Length
    outFrame[pos++] = messageCounter;
    memcpy(outFrame + pos, messagePack, messagePackLen);
    pos += messagePackLen;

    // NAN Service Descriptor Extension Attribute (Attr ID 0x0E)
    outFrame[pos++] = 0x0E;
    writeUInt16LE(outFrame + pos, 4);
    pos += 2;
    outFrame[pos++] = 0x01; // Instance ID
    outFrame[pos++] = 0x00; // SDEA Control LSB (0x0200)
    outFrame[pos++] = 0x02; // SDEA Control MSB
    outFrame[pos++] = serviceUpdateIndicator;

    if (outFrameLen != nullptr)
    {
        *outFrameLen = pos;
    }
    return true;
}
