#pragma once

#include <stdint.h>

// TOKMAS BMP388 (C54582187), datasheet sections 4.6 and 7.11:
// https://datasheet.lcsc.com/datasheet/pdf/e156d137bd51fe206f617940366f250a.pdf
// This register layout and compensation are NOT those of the Bosch BMP388.
namespace TokmasBMP388 {

inline int32_t signed_value(uint32_t value, uint8_t bits)
{
    return (value & (1UL << (bits - 1))) ? int32_t(value) - int32_t(1UL << bits) : int32_t(value);
}

inline int32_t signed_raw(const uint8_t *data)
{
    return signed_value((uint32_t(data[0]) << 16) | (uint32_t(data[1]) << 8) | data[2], 24);
}

struct Calibration {
    int32_t c00, c10;
    int16_t c0, c1, c01, c11, c20, c21, c30, c31, c40;

    bool decode(const uint8_t (&data)[21])
    {
        bool all_zero = true;
        bool all_ff = true;
        for (const auto byte : data) {
            all_zero &= byte == 0;
            all_ff &= byte == 0xFF;
        }
        if (all_zero || all_ff) {
            return false;
        }
        c0 = signed_value((uint16_t(data[0]) << 4) | (data[1] >> 4), 12);
        c1 = signed_value((uint16_t(data[1] & 0x0F) << 8) | data[2], 12);
        c00 = signed_value((uint32_t(data[3]) << 12) | (uint32_t(data[4]) << 4) | (data[5] >> 4), 20);
        c10 = signed_value((uint32_t(data[5] & 0x0F) << 16) | (uint32_t(data[6]) << 8) | data[7], 20);
        c01 = signed_value((uint16_t(data[8]) << 8) | data[9], 16);
        c11 = signed_value((uint16_t(data[10]) << 8) | data[11], 16);
        c20 = signed_value((uint16_t(data[12]) << 8) | data[13], 16);
        c21 = signed_value((uint16_t(data[14]) << 8) | data[15], 16);
        c30 = signed_value((uint16_t(data[16]) << 8) | data[17], 16);
        c31 = signed_value((uint16_t(data[18]) << 4) | (data[19] >> 4), 12);
        c40 = signed_value((uint16_t(data[19] & 0x0F) << 8) | data[20], 12);
        return true;
    }

    float temperature(float scaled_temperature) const
    {
        return 0.5f * c0 + c1 * scaled_temperature;
    }

    float pressure(float p, float t) const
    {
        // Include the extra c31 and c40 terms, absent from DPS310/SPL06.
        return c00 + p * (c10 + p * (c20 + p * (c30 + p * c40))) +
               t * (c01 + p * (c11 + p * (c21 + p * c31)));
    }
};

// Datasheet table 4. Must match PRS_CFG=0x53 and TMP_CFG=0x30.
constexpr float PRESSURE_SCALE = 7864320.0f; // 8x oversampling
constexpr float TEMPERATURE_SCALE = 524288.0f; // 1x oversampling

}
