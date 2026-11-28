#pragma once

#include "AP_Baro_Backend.h"

#if AP_BARO_TOKMAS_BMP388_ENABLED

#include <AP_HAL/Device.h>
#include <AP_HAL/utility/OwnPtr.h>
#include "AP_Baro_TokmasBMP388_Conversion.h"

class AP_Baro_TokmasBMP388 : public AP_Baro_Backend
{
public:
    AP_Baro_TokmasBMP388(AP_Baro &baro, AP_HAL::OwnPtr<AP_HAL::Device> dev);
    static AP_Baro_Backend *probe(AP_Baro &baro, AP_HAL::OwnPtr<AP_HAL::Device> dev);
    void update() override;

private:
    bool init();
    void timer();
    bool fail(const char *reason);
    bool configure_register(uint8_t reg, uint8_t value, uint8_t mask = 0xFF, bool checked = true);

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    TokmasBMP388::Calibration _calibration {};
    uint8_t _instance {};
    bool _have_temperature {};
    float _scaled_temperature {};
    float _pressure_sum {};
    float _temperature_sum {};
    uint32_t _count {};

};

#endif
