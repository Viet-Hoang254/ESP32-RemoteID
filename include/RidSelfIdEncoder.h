#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Self-ID Description Type defined in ASTM F3411-22a (Table 10)
 */
enum class RidSelfIdDescType : uint8_t
{
    TEXT = 0,            // 0: General free-form text description
    EMERGENCY = 1,       // 1: Additional clarification when status == EMERGENCY
    EXTENDED_STATUS = 2  // 2: Additional clarification when status != EMERGENCY
    // 3..200: Reserved
    // 201..255: Available for private use
};

/**
 * @brief Remote ID Self-ID Message Encoder (ASTM F3411-22a Table 10)
 *
 * Message Type: 0x3, Protocol Version: 0x2 -> Header 0x32
 * Message Size: 25 bytes
 *   Byte 0     : Header (0x32)
 *   Byte 1     : Description Type
 *   Bytes 2..24: ASCII Text Description (up to 23 bytes, zero-padded)
 */
class RidSelfIdEncoder
{
public:
    static constexpr size_t MESSAGE_SIZE = 25;
    static constexpr size_t DESCRIPTION_SIZE = 23;

    RidSelfIdEncoder() = default;

    bool encode(
        RidSelfIdDescType descType,
        const char* description,
        uint8_t out[MESSAGE_SIZE]
    ) const;
};
