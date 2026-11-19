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
#include <GCS_MAVLink/GCS.h>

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

bool AP_Baro_TokmasBMP388::init()
{
    WITH_SEMAPHORE(_dev->get_semaphore());
    _dev->set_speed(AP_HAL::Device::SPEED_HIGH);

    // Identify before writing: Bosch BMP388 uses a different register map.
    uint8_t id = 0;
    if (!_dev->read_registers(REG_ID, &id, 1) || id != CHIP_ID) {
        return false;
    }
    if (!_dev->write_register(REG_RESET, 0x09)) {
        return false;
    }

    // The datasheet lists 40 ms for coefficient readiness. Wait for both
    // ready bits, with a 100 ms timeout rather than assuming a fixed delay.
    bool ready = false;
    for (uint8_t i = 0; i < 10; i++) {
        hal.scheduler->delay(10);
        uint8_t status = 0;
        if (_dev->read_registers(REG_MODE, &status, 1) && (status & INITIALIZED) == INITIALIZED) {
            ready = true;
            break;
        }
    }
    uint8_t coefficients[21];
    if (!ready || !_dev->read_registers(REG_COEFFICIENTS, coefficients, sizeof(coefficients)) ||
        !_calibration.decode(coefficients)) {
        return false;
    }

    _dev->setup_checked_registers(3, 20);
    // 32 Hz pressure at 8x, 8 Hz internal temperature at 1x. These fit the
    // conversion time budget. No result shifts, FIFO or interrupts are needed.
    if (!_dev->write_register(REG_CONFIG, 0x00, true) ||
        !_dev->write_register(REG_PRESSURE_CONFIG, 0x53, true) ||
        !_dev->write_register(REG_TEMPERATURE_CONFIG, 0x30, true) ||
        !_dev->write_register(REG_MODE, 0x07)) {
        return false;
    }

    _instance = _frontend.register_sensor();
    _dev->set_device_type(DEVTYPE_BARO_TOKMAS_BMP388);
    set_bus_id(_instance, _dev->get_bus_id());
    _dev->register_periodic_callback(20 * AP_USEC_PER_MSEC,
                                   FUNCTOR_BIND_MEMBER(&AP_Baro_TokmasBMP388::timer, void));
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Baro: TOKMAS BMP388 I2C%u 0x%02x",
                  unsigned(_dev->bus_num()), unsigned(_dev->get_bus_address()));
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
            if (pressure_ok(pressure)) {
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
