#pragma once

#include "RidMessagePackEncoder.h"

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Builds ASTM F3411-22a compliant IEEE 802.11 Wi-Fi Beacon and Wi-Fi NAN frames
 *        carrying OpenDroneID Message Packs (Table 18, Table 19, Table 20).
 */
class RidWifiFrameBuilder
{
public:
    static constexpr size_t MAX_FRAME_SIZE = 384;
    static constexpr size_t MAC_SIZE = 6;

    /**
     * @brief Build a 802.11 Management Beacon frame with OpenDroneID Vendor-Specific IE (0xDD).
     */
    static bool buildBeaconFrame(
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
        size_t* outFrameLen
    );

    /**
     * @brief Build a 802.11 NAN Synchronization Beacon frame (ASTM Table 19).
     */
    static bool buildNanSyncBeaconFrame(
        const uint8_t srcMac[MAC_SIZE],
        uint16_t sequenceNumber,
        uint64_t timestampUs,
        uint8_t* outFrame,
        size_t outCapacity,
        size_t* outFrameLen
    );

    /**
     * @brief Build a 802.11 NAN Service Discovery Public Action frame (ASTM Table 18).
     */
    static bool buildNanActionFrame(
        const uint8_t srcMac[MAC_SIZE],
        uint16_t sequenceNumber,
        uint8_t messageCounter,
        uint8_t serviceUpdateIndicator,
        const uint8_t* messagePack,
        size_t messagePackLen,
        uint8_t* outFrame,
        size_t outCapacity,
        size_t* outFrameLen
    );
};
