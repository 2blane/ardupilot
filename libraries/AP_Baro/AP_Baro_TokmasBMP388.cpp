/*
   TOKMAS BMP388 (C54582187) I2C barometer driver.
   Register map and compensation: TOKMAS datasheet, sections 4.6 and 6-7.
   https://datasheet.lcsc.com/datasheet/pdf/e156d137bd51fe206f617940366f250a.pdf

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
*/
#include "AP_Baro_TokmasBMP388.h"

#if AP_BARO_TOKMAS_BMP388_ENABLED

#include <utility>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL &hal;

namespace {
constexpr uint8_t REG_DATA = 0x00;
constexpr uint8_t REG_PRESSURE_CONFIG = 0x06;
constexpr uint8_t REG_TEMPERATURE_CONFIG = 0x07;
constexpr uint8_t REG_MODE = 0x08;
constexpr uint8_t REG_CONFIG = 0x09;
constexpr uint8_t REG_RESET = 0x0C;
constexpr uint8_t REG_ID = 0x0D;
constexpr uint8_t REG_COEFFICIENTS = 0x10;
constexpr uint8_t CHIP_ID = 0x11;
constexpr uint8_t INITIALIZED = 0xC0;
constexpr uint8_t PRESSURE_READY = 0x10;
constexpr uint8_t TEMPERATURE_READY = 0x20;
}

AP_Baro_TokmasBMP388::AP_Baro_TokmasBMP388(AP_Baro &baro, AP_HAL::OwnPtr<AP_HAL::Device> dev)
    : AP_Baro_Backend(baro), _dev(std::move(dev))
{
}

AP_Baro_Backend *AP_Baro_TokmasBMP388::probe(AP_Baro &baro, AP_HAL::OwnPtr<AP_HAL::Device> dev)
{
    if (!dev || dev->bus_type() != AP_HAL::Device::BUS_TYPE_I2C) {
        return nullptr;
    }
    auto *sensor = new AP_Baro_TokmasBMP388(baro, std::move(dev));
    if (!sensor || !sensor->init()) {
        delete sensor;
        return nullptr;
    }
    return sensor;
}

bool AP_Baro_TokmasBMP388::fail(const char *reason)
{
    // Preserve normal startup error reporting, without diagnostic logging.
    _frontend._set_init_error("TOKMAS %s", reason);
    return false;
}

bool AP_Baro_TokmasBMP388::configure_register(uint8_t reg, uint8_t value, uint8_t mask, bool checked)
{
    for (uint8_t attempt = 0; attempt < 3; attempt++) {
        uint8_t actual = 0;
        if (_dev->write_register(reg, value, checked) &&
            _dev->read_registers(reg, &actual, 1) && (actual & mask) == (value & mask)) {
            return true;
        }
        hal.scheduler->delay(10);
    }
    return false;
}

bool AP_Baro_TokmasBMP388::init()
{
    WITH_SEMAPHORE(_dev->get_semaphore());
    uint8_t id = 0;
    if (!_dev->read_registers(REG_ID, &id, 1) || id != CHIP_ID) {
        return fail("ID read failed or mismatch");
    }
    if (!_dev->write_register(REG_RESET, 0x09)) {
        return fail("reset write failed");
    }

    // Wait for both sensor and coefficient readiness after reset.
    bool ready = false;
    for (uint8_t i = 0; i < 50; i++) {
        hal.scheduler->delay(10);
        uint8_t status = 0;
        if (_dev->read_registers(REG_MODE, &status, 1) && (status & INITIALIZED) == INITIALIZED) {
            ready = true;
            break;
        }
    }
    if (!ready) {
        return fail("sensor/coefficient ready timeout");
    }
    uint8_t coefficients[21] {};
    bool read = _dev->read_registers(REG_COEFFICIENTS, coefficients, sizeof(coefficients));
    if (!read) {
        read = true;
        for (uint8_t i = 0; i < sizeof(coefficients); i++) {
            read &= _dev->read_registers(REG_COEFFICIENTS + i, &coefficients[i], 1);
        }
    }
    if (!read || !_calibration.decode(coefficients)) {
        return fail("invalid calibration data");
    }
    if (!_dev->setup_checked_registers(3, 20)) {
        return fail("register monitor allocation failed");
    }
    // 32 Hz pressure at 8x, 8 Hz internal temperature at 1x. The mode
    // register has read-only status bits, excluded from the readback mask.
    if (!configure_register(REG_PRESSURE_CONFIG, 0x53) ||
        !configure_register(REG_TEMPERATURE_CONFIG, 0x30) ||
        !configure_register(REG_CONFIG, 0x00) ||
        !configure_register(REG_MODE, 0x07, 0x0F, false)) {
        return fail("measurement configuration failed");
    }
    for (uint8_t i = 0; i < 25; i++) {
        hal.scheduler->delay(20);
        timer();
        if (_count > 0) {
            break;
        }
    }
    if (_count == 0) {
        return fail("no valid first sample");
    }
    _instance = _frontend.register_sensor();
    _dev->set_device_type(DEVTYPE_BARO_TOKMAS_BMP388);
    set_bus_id(_instance, _dev->get_bus_id());
    _dev->register_periodic_callback(20 * AP_USEC_PER_MSEC,
                                   FUNCTOR_BIND_MEMBER(&AP_Baro_TokmasBMP388::timer, void));
    return true;
}

void AP_Baro_TokmasBMP388::timer()
{
    uint8_t status = 0;
    uint8_t data[6];
    if (!_dev->read_registers(REG_MODE, &status, 1)) {
        return;
    }
    if ((status & (PRESSURE_READY | TEMPERATURE_READY)) != 0 &&
        _dev->read_registers(REG_DATA, data, sizeof(data))) {
        if ((status & TEMPERATURE_READY) != 0) {
            _scaled_temperature = TokmasBMP388::signed_raw(&data[3]) / TokmasBMP388::TEMPERATURE_SCALE;
            _have_temperature = true;
        }
        if ((status & PRESSURE_READY) != 0 && _have_temperature) {
            const float p = TokmasBMP388::signed_raw(data) / TokmasBMP388::PRESSURE_SCALE;
            const float pressure = _calibration.pressure(p, _scaled_temperature);
            const float temperature = _calibration.temperature(_scaled_temperature);
            if (pressure > 0 && pressure_ok(pressure) && !isnan(temperature) && !isinf(temperature)) {
                WITH_SEMAPHORE(_sem);
                _pressure_sum += pressure;
                _temperature_sum += temperature;
                _count++;
            }
        }
    }
    _dev->check_next_register();
}

void AP_Baro_TokmasBMP388::update()
{
    WITH_SEMAPHORE(_sem);
    if (_count == 0) {
        return;
    }
    _copy_to_frontend(_instance, _pressure_sum / _count, _temperature_sum / _count);
    _pressure_sum = 0;
    _temperature_sum = 0;
    _count = 0;
}

#endif
