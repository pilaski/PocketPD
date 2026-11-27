/**
 * @file ap33772s_pd_sink.h
 * @brief AP33772S-backed implementation of `PdSinkController`.
 *
 * Owns an `ap33772s::AP33772S` driver instance and forwards `PdSinkController` calls to it.
 * Borrows the I2C bus through an `I2CDevice` reference. Selected at build time with the
 * `PD_SINK_AP33772S` flag (see `v2/hal/pd_sink_config.h`).
 */
#pragma once

#include <AP33772S.h>
#include <I2CDevice.h>

#include "v2/hal/pd_sink_controller.h"

namespace pocketpd {

    class Ap33772sPdSink : public PdSinkController {
    private:
        ap33772s::AP33772S m_driver;

        /**
         * Align the AP33772S power-on defaults with PocketPD's AP33772 behaviour:
         *  - EPR mode off: PocketPD hardware is designed for SPR (≤ 21 V) only.
         *  - UVP off: the AP33772 has no under-voltage protection. With UVP on, the AP33772S
         *    switches the output off when VBUS drops below 80 % of the requested voltage, which
         *    is exactly what happens when a PPS source enters current limit under load.
         * OVP, OCP, OTP and thermal de-rating stay at their power-on defaults.
         */
        bool configure() const {
            const bool epr_ok = m_driver.disable_epr_mode();
            const bool uvp_ok = m_driver.set_protections(0, ap33772s::config::UVP_EN);
            return epr_ok && uvp_ok;
        }

    public:
        Ap33772sPdSink(const I2CDevice& i2c, ap33772s::delay_fn_t delay) : m_driver(i2c, delay) {}

        /**
         * Configure the IC, then wait for the source PDOs. Configuration is written before
         * polling because the datasheet expects it within 100 ms of STARTED; it is retried once
         * negotiation is done in case the IC was not responding yet.
         */
        bool begin() override {
            const bool configured = configure();
            if (!m_driver.begin()) {
                return false;
            }
            return configured || configure();
        }
        int pdo_count() const override {
            return m_driver.pdo_count();
        }
        int pps_count() const override {
            return m_driver.pps_count();
        }
        bool is_index_pps(int index) const override {
            return m_driver.is_index_pps(index);
        }
        bool is_index_fixed(int index) const override {
            return m_driver.is_index_fixed(index);
        }
        int pdo_max_voltage_mv(int index) const override {
            return m_driver.pdo_max_voltage_mv(index);
        }
        int pdo_min_voltage_mv(int index) const override {
            return m_driver.pdo_min_voltage_mv(index);
        }
        int pdo_max_current_ma(int index) const override {
            return m_driver.pdo_max_current_ma(index);
        }
        bool set_pdo(int index) override {
            return m_driver.set_pdo(index);
        }
        bool set_pps_pdo(int index, int voltage_mv, int current_ma) override {
            return m_driver.set_pps_pdo(index, voltage_mv, current_ma);
        }
        int read_vbus_mv() override {
            return m_driver.read_voltage();
        }
        bool reset() const {
            return m_driver.reset();
        }
    };

} // namespace pocketpd
