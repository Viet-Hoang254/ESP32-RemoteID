#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Remote ID Message Pack Encoder (ASTM F3411-22a Table 13)
 *
 * Combines 1 to 9 individual 25-byte encoded Remote ID messages into a
 * single Message Pack payload (3 + N * 25 bytes, max 228 bytes).
 * Used for Wi-Fi Beacon, Wi-Fi NAN, and Bluetooth 5 Extended Advertising.
 */
class RidMessagePackEncoder
{
public:
    static constexpr size_t SINGLE_MESSAGE_SIZE = 25;
    static constexpr size_t MAX_MESSAGES = 9;
    static constexpr size_t HEADER_SIZE = 3;
    static constexpr size_t MAX_PACK_SIZE = HEADER_SIZE + MAX_MESSAGES * SINGLE_MESSAGE_SIZE; // 228 bytes

    RidMessagePackEncoder() = default;

    /**
     * @brief Encode an array of 25-byte Remote ID messages into a Message Pack.
     *
     * @param messages Array of 25-byte encoded Remote ID messages
     * @param messageCount Number of messages (1..9)
     * @param out Output buffer
     * @param outCapacity Capacity of output buffer in bytes
     * @param outLength Pointer to store total encoded Message Pack length in bytes
     * @return true if valid and encoded, false otherwise
     */
    bool encode(
        const uint8_t (*messages)[SINGLE_MESSAGE_SIZE],
        size_t messageCount,
        uint8_t* out,
        size_t outCapacity,
        size_t* outLength
    ) const;
};
