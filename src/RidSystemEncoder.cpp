#include "RidSystemEncoder.h"
#include <string.h>


namespace
{

constexpr uint8_t SYSTEM_MESSAGE_TYPE = 4;
constexpr uint8_t SYSTEM_PROTOCOL_VERSION = 2;

// Same conservative firmware cap as Fix #6A, not a verified exact ASTM maximum.
constexpr uint32_t SYSTEM_TIMESTAMP_POLICY_MAX_S = UINT32_C(0x7fffffff);

bool validMappedSystem(const RidSystemMapped& mapped)
{
    // Phase 1's known TAKEOFF-position and timestamp requirements are stricter
    // than ASTM's general ability to represent unknown optional position data.
    // Mapped validity has no evidence of capture/lock or UTC provenance.
    if (!mapped.timestampValid || mapped.timestampCode > SYSTEM_TIMESTAMP_POLICY_MAX_S ||
        !mapped.operatorPositionValid)
        return false;

    // Table 11 defined types only; reject reserved/oversized values rather
    // than masking them into a different meaning. DYNAMIC/FIXED remain packable.
    if (mapped.operatorLocationTypeCode > 2 || mapped.classificationTypeCode > 1)
        return false;
    if (mapped.operatorLatitudeCode < -900000000 || mapped.operatorLatitudeCode > 900000000 ||
        mapped.operatorLongitudeCode < -1800000000 || mapped.operatorLongitudeCode > 1800000000)
        return false;
    // Table 1: only the pair is Unknown, not an individual coordinate equal to 0.
    if (mapped.operatorLatitudeCode == 0 && mapped.operatorLongitudeCode == 0)
        return false;

    // Preserve optional HAE Unknown=0 without transmitting a stale nonzero
    // value behind a false flag, or claiming an Unknown code is known altitude.
    if (mapped.operatorAltitudeValid != (mapped.operatorAltitudeCode != 0))
        return false;

    // Canonical mapped ranges from the existing mapper and Table 11.
    if (mapped.areaCountCode == 0 || mapped.areaCountCode > 65000 || mapped.areaRadiusCode > 250)
        return false;
    // Zero is Unknown for each optional area altitude; compare only known bounds.
    if (mapped.areaCeilingCode != 0 && mapped.areaFloorCode != 0 &&
        mapped.areaCeilingCode < mapped.areaFloorCode)
        return false;
    if (mapped.categoryCode > 3 || mapped.classCode > 7)
        return false;
    if (mapped.classificationTypeCode == 0 && (mapped.categoryCode != 0 || mapped.classCode != 0))
        return false; // Table 11 requires byte 17 to be zero outside EU classification.
    return true;
}


// ======================================================
// Write signed int32 little-endian
// ======================================================

void Sys_writeInt32LE(
    uint8_t* out,
    int32_t value
)
{
    uint32_t raw =
        static_cast<uint32_t>(value);


    out[0] =
        static_cast<uint8_t>(
            raw & 0xFF
        );


    out[1] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );


    out[2] =
        static_cast<uint8_t>(
            (raw >> 16) & 0xFF
        );


    out[3] =
        static_cast<uint8_t>(
            (raw >> 24) & 0xFF
        );
}


// ======================================================
// Write uint16 little-endian
// ======================================================

void Sys_writeUInt16LE(
    uint8_t* out,
    uint16_t value
)
{
    out[0] =
        static_cast<uint8_t>(
            value & 0xFF
        );


    out[1] =
        static_cast<uint8_t>(
            (value >> 8) & 0xFF
        );
}


// ======================================================
// Write uint32 little-endian
// ======================================================

void Sys_writeUInt32LE(
    uint8_t* out,
    uint32_t value
)
{
    out[0] =
        static_cast<uint8_t>(
            value & 0xFF
        );


    out[1] =
        static_cast<uint8_t>(
            (value >> 8) & 0xFF
        );


    out[2] =
        static_cast<uint8_t>(
            (value >> 16) & 0xFF
        );


    out[3] =
        static_cast<uint8_t>(
            (value >> 24) & 0xFF
        );
}

} // namespace



static_assert(
    RidSystemEncoder::MESSAGE_SIZE == 25,
    "Remote ID System message must be 25 bytes"
);



bool RidSystemEncoder::encode(
    const RidSystemMapped& mapped,
    uint8_t* output,
    size_t outCapacity
) const
{
    if (output == nullptr || outCapacity < MESSAGE_SIZE || !validMappedSystem(mapped))
        return false;

    // Pack locally and commit only after all validation/packing succeeds.
    // This also keeps mapped input readable if the caller uses overlapping storage.
    uint8_t out[MESSAGE_SIZE];

    // ==================================================
    // Clear complete packet
    // ==================================================

    memset(
        out,
        0,
        MESSAGE_SIZE
    );


    // ==================================================
    // Byte 0
    //
    // bits 7..4 : Message Type = System = 4
    // bits 3..0 : Protocol Version = 2
    //
    // => 0x42
    // ==================================================

    out[0] =
        static_cast<uint8_t>(
            ((SYSTEM_MESSAGE_TYPE & 0x0F) << 4)
            |
            (SYSTEM_PROTOCOL_VERSION & 0x0F)
        );


    // ==================================================
    // Byte 1
    //
    // bits 7..5 : Reserved = 0
    // bits 4..2 : Classification Type
    // bits 1..0 : Operator Location / Altitude Source
    // ==================================================

    out[1] =
        static_cast<uint8_t>(
            ((mapped.classificationTypeCode & 0x07) << 2)
            |
            (mapped.operatorLocationTypeCode & 0x03)
        );


    // ==================================================
    // Bytes 2-5
    // Operator Latitude
    // ==================================================

    Sys_writeInt32LE(
        &out[2],
        mapped.operatorLatitudeCode
    );


    // ==================================================
    // Bytes 6-9
    // Operator Longitude
    // ==================================================

    Sys_writeInt32LE(
        &out[6],
        mapped.operatorLongitudeCode
    );


    // ==================================================
    // Bytes 10-11
    // Area Count
    // ==================================================

    Sys_writeUInt16LE(
        &out[10],
        mapped.areaCountCode
    );


    // ==================================================
    // Byte 12
    // Area Radius
    // ==================================================

    out[12] =
        mapped.areaRadiusCode;


    // ==================================================
    // Bytes 13-14
    // Area Ceiling
    // ==================================================

    Sys_writeUInt16LE(
        &out[13],
        mapped.areaCeilingCode
    );


    // ==================================================
    // Bytes 15-16
    // Area Floor
    // ==================================================

    Sys_writeUInt16LE(
        &out[15],
        mapped.areaFloorCode
    );


    // ==================================================
    // Byte 17
    //
    // bits 7..4 : Category
    // bits 3..0 : Class
    // ==================================================

    out[17] =
        static_cast<uint8_t>(
            ((mapped.categoryCode & 0x0F) << 4)
            |
            (mapped.classCode & 0x0F)
        );


    // ==================================================
    // Bytes 18-19
    // Operator Altitude
    // ==================================================

    Sys_writeUInt16LE(
        &out[18],
        mapped.operatorAltitudeCode
    );


    // ==================================================
    // Bytes 20-23
    // Timestamp
    //
    // uint32 little-endian
    // seconds since 2019-01-01 UTC
    // ==================================================

    Sys_writeUInt32LE(
        &out[20],
        mapped.timestampCode
    );


    // ==================================================
    // Byte 24
    // Reserved
    // ==================================================

    out[24] = 0x00;

    memcpy(output, out, MESSAGE_SIZE);
    return true;
}

