#include <AP_gtest.h>
#include <AP_Baro/AP_Baro_TokmasBMP388_Conversion.h>

using TokmasBMP388::Calibration;

TEST(TokmasBMP388, SignedRawEndpoints)
{
    const uint8_t zero[] = {0, 0, 0};
    const uint8_t negative_one[] = {0xFF, 0xFF, 0xFF};
    const uint8_t maximum[] = {0x7F, 0xFF, 0xFF};
    const uint8_t minimum[] = {0x80, 0, 0};
    EXPECT_EQ(TokmasBMP388::signed_raw(zero), 0);
    EXPECT_EQ(TokmasBMP388::signed_raw(negative_one), -1);
    EXPECT_EQ(TokmasBMP388::signed_raw(maximum), 8388607);
    EXPECT_EQ(TokmasBMP388::signed_raw(minimum), -8388608);
}

TEST(TokmasBMP388, CalibrationPackingAndSignedWidths)
{
    // Alternating signed minima/maxima exercise each shared nibble and every
    // coefficient's documented width, including the extra bytes at 0x22-0x24.
    const uint8_t data[21] = {
        0x80, 0x07, 0xFF, 0x80, 0x00, 0x07, 0xFF, 0xFF,
        0x80, 0x00, 0x7F, 0xFF, 0xFF, 0xFE, 0x00, 0x02,
        0x00, 0x03, 0x80, 0x07, 0xFF
    };
    Calibration c {};
    ASSERT_TRUE(c.decode(data));
    EXPECT_EQ(c.c0, -2048);
    EXPECT_EQ(c.c1, 2047);
    EXPECT_EQ(c.c00, -524288);
    EXPECT_EQ(c.c10, 524287);
    EXPECT_EQ(c.c01, -32768);
    EXPECT_EQ(c.c11, 32767);
    EXPECT_EQ(c.c20, -2);
    EXPECT_EQ(c.c21, 2);
    EXPECT_EQ(c.c30, 3);
    EXPECT_EQ(c.c31, -2048);
    EXPECT_EQ(c.c40, 2047);
}

TEST(TokmasBMP388, RejectBlankCalibration)
{
    uint8_t data[21] {};
    Calibration c {};
    EXPECT_FALSE(c.decode(data));
    for (auto &byte : data) {
        byte = 0xFF;
    }
    EXPECT_FALSE(c.decode(data));
}

TEST(TokmasBMP388, CompensationIncludesFourthOrderAndTemperatureCubic)
{
    Calibration c {};
    c.c00 = 100000;
    c.c10 = 1000;
    c.c20 = 20;
    c.c30 = -3;
    c.c40 = 2;
    c.c01 = 4;
    c.c11 = -5;
    c.c21 = 6;
    c.c31 = -7;
    c.c0 = 50;
    c.c1 = 10;
    // p=2, t=-0.5: 100000+2000+80-24+32 -0.5*(4-10+24-56)
    EXPECT_FLOAT_EQ(c.pressure(2.0f, -0.5f), 102107.0f);
    EXPECT_FLOAT_EQ(c.temperature(-0.5f), 20.0f);
    EXPECT_FLOAT_EQ(c.pressure(0, 0), 100000.0f);
    EXPECT_FLOAT_EQ(c.temperature(0), 25.0f);
    EXPECT_FLOAT_EQ(c.pressure(-1.0f, 1.0f), 99047.0f);
}

TEST(TokmasBMP388, ConfiguredOversamplingScales)
{
    EXPECT_FLOAT_EQ(7864320.0f / TokmasBMP388::PRESSURE_SCALE, 1.0f);
    EXPECT_FLOAT_EQ(524288.0f / TokmasBMP388::TEMPERATURE_SCALE, 1.0f);
}

TEST(TokmasBMP388, PackedCalibrationAndRawSampleToPhysicalUnits)
{
    // Synthetic register image laid out per datasheet table 10. Expected
    // values are calculated independently from the expanded section 4.6
    // equations, not the driver's Horner implementation.
    const uint8_t coefficients[21] = {
        0x03, 0x20, 0x0A, 0x18, 0x6A, 0x00, 0x03, 0xE8,
        0x00, 0x04, 0xFF, 0xFB, 0x00, 0x14, 0x00, 0x06,
        0xFF, 0xFD, 0xFF, 0x90, 0x02
    };
    // Pressure raw=3932160, temperature raw=-262144 (24-bit, MSB first).
    const uint8_t sample[6] = {0x3C, 0x00, 0x00, 0xFC, 0x00, 0x00};
    Calibration c {};
    ASSERT_TRUE(c.decode(coefficients));
    const float p = TokmasBMP388::signed_raw(sample) / TokmasBMP388::PRESSURE_SCALE;
    const float t = TokmasBMP388::signed_raw(&sample[3]) / TokmasBMP388::TEMPERATURE_SCALE;
    // 100000 + 1000/2 + 20/4 - 3/8 + 2/16
    // - (4 - 5/2 + 6/4 - 7/8)/2 = 100503.6875 Pa.
    EXPECT_FLOAT_EQ(c.pressure(p, t), 100503.6875f);
    EXPECT_FLOAT_EQ(c.temperature(t), 20.0f);
}

AP_GTEST_MAIN()
