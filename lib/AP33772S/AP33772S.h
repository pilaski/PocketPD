/**
 * @file AP33772S.h
 * AP33772S USB PD 3.1 Sink Controller Driver (header-only)
 *
 * Reference: Diodes AP33772S datasheet (DS46176 Rev. 10-2), cross-checked against the CentyLab
 * AP33772S Arduino library (https://github.com/CentyLab/AP33772S-CentyLab). The implementation
 * is written from scratch to match the style of the sibling `AP33772` driver in this repository:
 *
 *  - talks to the bus exclusively through the `I2CDevice` abstraction (unit-testable on host),
 *  - reports I2C failures through return values instead of printing to Serial,
 *  - uses zero-based PDO indices like the rest of the firmware.
 *
 * Differences to the AP33772 that matter to callers:
 *
 *  - I2C address is 0x52 (AP33772: 0x51).
 *  - Source PDOs are reported as 16-bit compressed entries (13 slots: 7 SPR + 6 EPR) instead of
 *    raw 32-bit USB-PD PDOs, and there is no PDONUM register; a slot is valid when its DETECT bit
 *    is set.
 *  - Requests are written as a 16-bit PD_REQMSG (PDO index, voltage select, current select)
 *    instead of a raw 32-bit RDO.
 *  - PPS voltage resolution is 100 mV (AP33772: 20 mV) and the current is selected in coarse
 *    250 mA steps between 1.00 A and 5.00 A (AP33772: 50 mA).
 *  - The AP33772S has an under-voltage protection (UVP) and EPR mode, both enabled at power-on.
 *    See `disable_epr_mode()` and `set_protections()`.
 *
 * EPR (28 V fixed / AVS) entries are intentionally ignored: PocketPD hardware is designed for the
 * USB-PD SPR range (≤ 21 V). Only the first seven (SPR) slots are exposed.
 */
#pragma once

#include <array>
#include <cstdint>

#include "I2CDevice.h"

namespace ap33772s {

    template <typename T>
    constexpr T clamp(T v, T lo, T hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    // ── AP33772S constants
    constexpr uint8_t ADDRESS = 0x52;
    constexpr uint8_t MAX_PDO_ENTRIES = 13; // 7 SPR + 6 EPR slots in SRCPDO
    constexpr uint8_t MAX_SPR_PDO = 7;      // Only SPR slots are exposed (see file header)
    constexpr uint8_t SRCPDO_LENGTH = 26;   // 13 entries x 2 bytes

    // ── Register (command) addresses
    // clang-format off
    namespace reg {
        constexpr uint8_t STATUS    = 0x01; // RC    1 byte   Status (read-clear)
        constexpr uint8_t MASK      = 0x02; // RW    1 byte   Interrupt enable mask
        constexpr uint8_t OPMODE    = 0x03; // RO    1 byte   Operating mode
        constexpr uint8_t CONFIG    = 0x04; // RW    1 byte   Protection enable flags
        constexpr uint8_t PDCONFIG  = 0x05; // RW    1 byte   PD mode configuration
        constexpr uint8_t SYSTEM    = 0x06; // RW    1 byte   Output NMOS control
        constexpr uint8_t TR25      = 0x0C; // RW    2 bytes  NTC resistance @ 25 °C  (Ω)
        constexpr uint8_t TR50      = 0x0D; // RW    2 bytes  NTC resistance @ 50 °C  (Ω)
        constexpr uint8_t TR75      = 0x0E; // RW    2 bytes  NTC resistance @ 75 °C  (Ω)
        constexpr uint8_t TR100     = 0x0F; // RW    2 bytes  NTC resistance @ 100 °C (Ω)
        constexpr uint8_t VOLTAGE   = 0x11; // RO    2 bytes  VBUS voltage   (LSB = 80 mV)
        constexpr uint8_t CURRENT   = 0x12; // RO    1 byte   VBUS current   (LSB = 24 mA)
        constexpr uint8_t TEMP      = 0x13; // RO    1 byte   NTC temperature (LSB = 1 °C)
        constexpr uint8_t VREQ      = 0x14; // RO    2 bytes  Negotiated voltage (LSB = 50 mV)
        constexpr uint8_t IREQ      = 0x15; // RO    2 bytes  Negotiated current (LSB = 10 mA)
        constexpr uint8_t VSELMIN   = 0x16; // RW    1 byte   Min. selection voltage (LSB = 200 mV)
        constexpr uint8_t UVPTHR    = 0x17; // RW    1 byte   UVP threshold (% of VREQ, coded)
        constexpr uint8_t OVPTHR    = 0x18; // RW    1 byte   OVP offset above VREQ (LSB = 80 mV)
        constexpr uint8_t OCPTHR    = 0x19; // RW    1 byte   OCP threshold (LSB = 50 mA)
        constexpr uint8_t OTPTHR    = 0x1A; // RW    1 byte   OTP threshold (LSB = 1 °C)
        constexpr uint8_t DRTHR     = 0x1B; // RW    1 byte   Derating threshold (LSB = 1 °C)
        constexpr uint8_t SRCPDO    = 0x20; // RO   26 bytes  All source PDO slots (13 x 2 bytes)
        constexpr uint8_t PD_REQMSG = 0x31; // WO    2 bytes  Power request message
        constexpr uint8_t PD_CMDMSG = 0x32; // WO    1 byte   PD command (bit 0 = hard reset)
        constexpr uint8_t PD_MSGRLT = 0x33; // RO    1 byte   Result of the last PD request
    } // namespace reg
    // clang-format on

    // ── Register LSB scale factors
    constexpr int VOLTAGE_LSB = 80; // mV per LSB  (VOLTAGE)
    constexpr int CURRENT_LSB = 24; // mA per LSB  (CURRENT)
    constexpr int VREQ_LSB = 50;    // mV per LSB  (VREQ)
    constexpr int IREQ_LSB = 10;    // mA per LSB  (IREQ)
    constexpr int OCP_LSB = 50;     // mA per LSB  (OCPTHR)

    // ── Source PDO / request field scale factors
    constexpr int SPR_PDO_VOLTAGE_LSB = 100; // mV per LSB  VOLTAGE_MAX (SPR slots)
    constexpr int PPS_REQ_VOLTAGE_LSB = 100; // mV per LSB  VOLTAGE_SEL (PPS request)

    /**
     * 4-bit current code used by both CURRENT_MAX (source PDO) and CURRENT_SEL (request).
     * Datasheet Table 2: "[0000] to [1111] = 1.00 A to 5.00 A".
     *
     *   code 0..14  →  1.00 A + code x 0.25 A   (CURRENT_MAX 0 means "below 1.25 A")
     *   code 15     →  5.00 A                   (CURRENT_MAX 15 means "5.00 A and above")
     *
     * Each CURRENT_MAX code covers a range; decoding returns its lower bound so the firmware never
     * requests more current than the source advertises.
     */
    constexpr int CURRENT_CODE_BASE_MA = 1000;
    constexpr int CURRENT_CODE_STEP_MA = 250;
    constexpr int CURRENT_CODE_TOP_MA = 5000;
    constexpr uint8_t CURRENT_CODE_MAX = 15;

    /**
     * PPS VOLTAGE_MIN codes (2-bit field in SPR PPS slots). The datasheet does not decode this
     * field; values follow the CentyLab library. Code 2 means "3.3 V < min ≤ 5 V", so 5 V is the
     * safe lower bound; code 3 ("other") is treated the same way.
     */
    constexpr int PPS_MIN_VOLTAGE_3V3_MV = 3300; // code 1: 3.3 V
    constexpr int PPS_MIN_VOLTAGE_5V_MV = 5000;  // code 2: 3.3 V < min ≤ 5 V; code 3: other

    /** CONFIG register (0x04) bits — protection enables. Power-on value 0xF8 (all enabled). */
    namespace config {
        constexpr uint8_t UVP_EN = 1u << 3;
        constexpr uint8_t OVP_EN = 1u << 4;
        constexpr uint8_t OCP_EN = 1u << 5;
        constexpr uint8_t OTP_EN = 1u << 6;
        constexpr uint8_t DR_EN = 1u << 7;
    } // namespace config

    /** PDCONFIG register (0x05) bits. Power-on value 0x03 (EPR + PPS/AVS enabled). */
    namespace pdconfig {
        constexpr uint8_t EPR_MODE_EN = 1u << 0;
        constexpr uint8_t PPS_AVS_EN = 1u << 1;
        constexpr uint8_t DRSWP_EN = 1u << 2;
    } // namespace pdconfig

    // ── begin() poll budget for PD negotiation completion
    constexpr uint32_t BEGIN_POLL_TIMEOUT_MS = 5000;
    constexpr uint32_t BEGIN_POLL_INTERVAL_MS = 25;

    /** @brief Convert a 4-bit current code to milliamps (lower bound of the coded range). */
    constexpr int current_code_to_ma(uint8_t code) {
        return code >= CURRENT_CODE_MAX ? CURRENT_CODE_TOP_MA
                                        : CURRENT_CODE_BASE_MA + code * CURRENT_CODE_STEP_MA;
    }

    /** @brief Convert milliamps to the largest 4-bit current code not exceeding it. */
    constexpr uint8_t current_ma_to_code(int current_ma) {
        if (current_ma >= CURRENT_CODE_TOP_MA) {
            return CURRENT_CODE_MAX;
        }
        const int code = (current_ma - CURRENT_CODE_BASE_MA) / CURRENT_CODE_STEP_MA;
        return static_cast<uint8_t>(clamp<int>(code, 0, CURRENT_CODE_MAX - 1));
    }

    /**
     * Compressed 16-bit source PDO slot as reported in SRCPDO (little-endian on the wire).
     *
     * ```
     *   B[7:0]    VOLTAGE_MAX   SPR: 100 mV units   (EPR: 200 mV units)
     *   B[9:8]    Fixed: PEAK_CURRENT   PPS/AVS: VOLTAGE_MIN code
     *   B[13:10]  CURRENT_MAX   4-bit current code (see current_code_to_ma)
     *   B[14]     TYPE          0 = fixed, 1 = PPS (SPR slot) / AVS (EPR slot)
     *   B[15]     DETECT        1 = slot holds a valid PDO
     * ```
     *
     * Decoding uses explicit shifts rather than bit-fields so the layout does not depend on the
     * compiler's bit-field ordering.
     */
    struct spr_pdo_t {
        uint16_t raw = 0;

        uint8_t voltage_max() const {
            return raw & 0xFF;
        }
        uint8_t voltage_min_code() const {
            return (raw >> 8) & 0x03;
        }
        uint8_t current_max_code() const {
            return (raw >> 10) & 0x0F;
        }
        bool type_bit() const {
            return (raw >> 14) & 0x01;
        }
        bool detected() const {
            return (raw >> 15) & 0x01;
        }

        bool is_fixed() const {
            return detected() && !type_bit();
        }
        bool is_pps() const {
            return detected() && type_bit();
        }

        int max_voltage_mv() const {
            return detected() ? voltage_max() * SPR_PDO_VOLTAGE_LSB : -1;
        }

        int min_voltage_mv() const {
            if (!detected()) {
                return -1;
            }
            if (is_fixed()) {
                return max_voltage_mv();
            }
            return voltage_min_code() == 1 ? PPS_MIN_VOLTAGE_3V3_MV : PPS_MIN_VOLTAGE_5V_MV;
        }

        int max_current_ma() const {
            return detected() ? current_code_to_ma(current_max_code()) : -1;
        }
    };

    static_assert(sizeof(spr_pdo_t) == 2, "spr_pdo_t must be 2 bytes");

    /**
     * PD_REQMSG (0x31) — 16-bit power request, little-endian on the wire.
     *
     * ```
     *   B[7:0]    VOLTAGE_SEL   PPS: 100 mV units (AVS: 200 mV units; ignored for fixed PDOs)
     *   B[11:8]   CURRENT_SEL   4-bit current code
     *   B[15:12]  PDO_INDEX     1-based source PDO index
     * ```
     */
    constexpr uint16_t make_request(
        uint8_t pdo_index_1based, uint8_t voltage_sel, uint8_t current_sel
    ) {
        return static_cast<uint16_t>(
            (static_cast<uint16_t>(pdo_index_1based & 0x0F) << 12) |
            (static_cast<uint16_t>(current_sel & 0x0F) << 8) | voltage_sel
        );
    }

    /**
     * STATUS register (0x01) — read-clear
     */
    struct status_reg_t {
        uint8_t raw = 0;

        bool started() const {
            return raw & (1u << 0);
        }
        bool ready() const {
            return raw & (1u << 1);
        }
        bool newpdo() const {
            return raw & (1u << 2);
        }
        bool uvp() const {
            return raw & (1u << 3);
        }
        bool ovp() const {
            return raw & (1u << 4);
        }
        bool ocp() const {
            return raw & (1u << 5);
        }
        bool otp() const {
            return raw & (1u << 6);
        }
    };

    using delay_fn_t = void (*)(unsigned long);

    /**
     * AP33772S USB PD 3.1 Sink Controller driver (SPR fixed + PPS profiles)
     */
    class AP33772S {
    private:
        const I2CDevice& m_i2c;
        const delay_fn_t m_delay;

        int m_pdo_active = 0;
        int m_pdo_count = 0;
        std::array<spr_pdo_t, MAX_SPR_PDO> m_pdo_list{};

        int m_pps_count = 0;
        uint8_t m_pps_mask = 0; // Bitmask: bit N set if PDO[N] is PPS

        // —— Low-level helpers

        bool write_request(uint16_t request) const {
            const std::array<uint8_t, 2> buffer{
                static_cast<uint8_t>(request & 0xFF),
                static_cast<uint8_t>((request >> 8) & 0xFF),
            };
            return m_i2c.write(reg::PD_REQMSG, buffer);
        }

        /** Read a 16-bit little-endian register. @return value, or -1 on I2C error */
        int read_u16(uint8_t reg) const {
            std::array<uint8_t, 2> buffer{0};
            if (!m_i2c.read(reg, buffer)) {
                return -1;
            }
            return buffer[0] | (buffer[1] << 8);
        }

        /** Read an 8-bit register. @return value, or -1 on I2C error */
        int read_u8(uint8_t reg) const {
            uint8_t value = 0;
            if (!m_i2c.read(reg, &value, 1)) {
                return -1;
            }
            return value;
        }

        /** Write a 16-bit little-endian register */
        bool write_u16(uint8_t reg, int value) const {
            const std::array<uint8_t, 2> buffer{
                static_cast<uint8_t>(value & 0xFF),
                static_cast<uint8_t>((value >> 8) & 0xFF),
            };
            return m_i2c.write(reg, buffer);
        }

        /**
         * Read SRCPDO and rebuild the SPR PDO table.
         * @return true if the read succeeded and at least one PDO was detected
         */
        bool load_pdos() {
            std::array<uint8_t, SRCPDO_LENGTH> buffer{0};
            if (!m_i2c.read(reg::SRCPDO, buffer)) {
                return false;
            }

            m_pdo_count = 0;
            m_pps_count = 0;
            m_pps_mask = 0;
            m_pdo_list.fill(spr_pdo_t{});

            // Sources advertise PDOs contiguously, so stop at the first empty slot.
            for (int i = 0; i < MAX_SPR_PDO; i++) {
                spr_pdo_t pdo;
                pdo.raw = static_cast<uint16_t>(buffer[i * 2] | (buffer[i * 2 + 1] << 8));
                if (!pdo.detected()) {
                    break;
                }

                m_pdo_list[i] = pdo;
                m_pdo_count++;
                if (pdo.is_pps()) {
                    m_pps_mask |= (1u << i);
                    m_pps_count++;
                }
            }

            return m_pdo_count > 0;
        }

    public:
        /**
         * Construct a new AP33772S driver
         * @param i2c   I2C device interface (e.g. ArduinoTwoWireDevice at `ADDRESS`)
         * @param delay Delay function (ms). Use Arduino `delay` in firmware, no-op in tests.
         */
        AP33772S(const I2CDevice& i2c, const delay_fn_t delay) : m_i2c(i2c), m_delay(delay) {}

        int pdo_count() const {
            return m_pdo_count;
        }

        int pps_count() const {
            return m_pps_count;
        }

        int active_pdo() const {
            return m_pdo_active;
        }

        bool has_pps_profile() const {
            return m_pps_mask != 0;
        }

        /**
         * Wait for PD negotiation and load the source PDOs.
         *
         * Polls SRCPDO until the first slot is detected rather than relying on the read-clear
         * STATUS bits, so a warm MCU reset (negotiation already finished, STATUS already cleared)
         * still succeeds immediately.
         *
         * @param timeout_ms poll budget. Default `BEGIN_POLL_TIMEOUT_MS` (5000 ms)
         * @return true if at least one PDO was loaded
         */
        [[nodiscard]]
        bool begin(uint32_t timeout_ms = BEGIN_POLL_TIMEOUT_MS) {
            uint32_t waited_ms = 0;
            while (!load_pdos()) {
                if (waited_ms >= timeout_ms) {
                    return false;
                }

                m_delay(BEGIN_POLL_INTERVAL_MS);
                waited_ms += BEGIN_POLL_INTERVAL_MS;
            }

            return true;
        }

        // ── Power requests

        /**
         * Select a fixed PDO by index at its maximum advertised current
         * @param pdo_index zero-based PDO index (must be a fixed PDO)
         * @return true if request was sent, false on invalid index or I2C error
         */
        [[nodiscard]]
        bool set_pdo(int pdo_index) {
            if (!is_index_fixed(pdo_index)) {
                return false;
            }

            const spr_pdo_t& pdo = m_pdo_list[pdo_index];
            const uint16_t request =
                make_request(pdo_index + 1, pdo.voltage_max(), pdo.current_max_code());

            if (!write_request(request)) {
                return false;
            }

            m_pdo_active = pdo_index;
            return true;
        }

        /**
         * Request a PPS profile with voltage and current
         *
         * Voltage is clamped to the PDO range and truncated to 100 mV resolution; current is
         * clamped to the PDO maximum and rounded down to the nearest 250 mA current code.
         *
         * @param pdo_index zero-based PDO index (must be a PPS APDO)
         * @param voltage_mv target voltage in millivolts
         * @param current_ma current limit in milliamps
         * @return true if request was sent, false on invalid index or I2C error
         */
        [[nodiscard]]
        bool set_pps_pdo(int pdo_index, int voltage_mv, int current_ma) {
            if (!is_index_pps(pdo_index)) {
                return false;
            }

            const spr_pdo_t& pdo = m_pdo_list[pdo_index];
            voltage_mv = clamp(voltage_mv, pdo.min_voltage_mv(), pdo.max_voltage_mv());
            current_ma = clamp(current_ma, 0, pdo.max_current_ma());

            const uint8_t voltage_sel = static_cast<uint8_t>(voltage_mv / PPS_REQ_VOLTAGE_LSB);
            const uint8_t current_sel = current_ma_to_code(current_ma);

            if (!write_request(make_request(pdo_index + 1, voltage_sel, current_sel))) {
                return false;
            }

            m_pdo_active = pdo_index;
            return true;
        }

        // ── Live readings

        /** @return VBUS voltage in millivolts (LSB = 80 mV), -1 on I2C error */
        int read_voltage() const {
            const int raw = read_u16(reg::VOLTAGE);
            return raw < 0 ? -1 : raw * VOLTAGE_LSB;
        }

        /** @return VBUS current in milliamps (LSB = 24 mA), -1 on I2C error */
        int read_current() const {
            const int raw = read_u8(reg::CURRENT);
            return raw < 0 ? -1 : raw * CURRENT_LSB;
        }

        /** @return NTC temperature in °C, -1 on I2C error */
        int read_temp() const {
            return read_u8(reg::TEMP);
        }

        /** @return voltage negotiated with the source in millivolts, -1 on I2C error */
        int read_vreq_mv() const {
            const int raw = read_u16(reg::VREQ);
            return raw < 0 ? -1 : raw * VREQ_LSB;
        }

        /** @return current negotiated with the source in milliamps, -1 on I2C error */
        int read_ireq_ma() const {
            const int raw = read_u16(reg::IREQ);
            return raw < 0 ? -1 : raw * IREQ_LSB;
        }

        /** @return STATUS register (read-clear); all bits zero on I2C error */
        status_reg_t read_status() const {
            status_reg_t status;
            m_i2c.read(reg::STATUS, &status.raw, 1);
            return status;
        }

        // ── PDO queries

        bool is_index_valid(int index) const {
            return index >= 0 && index < m_pdo_count;
        }

        bool is_index_pps(int index) const {
            return is_index_valid(index) && ((m_pps_mask >> index) & 1);
        }

        bool is_index_fixed(int index) const {
            return is_index_valid(index) && m_pdo_list[index].is_fixed();
        }

        /** @return PDO voltage (fixed: nominal, PPS: max) in mV, -1 if invalid index */
        int pdo_max_voltage_mv(int index) const {
            return is_index_valid(index) ? m_pdo_list[index].max_voltage_mv() : -1;
        }

        /** @return PDO minimum voltage (fixed: nominal, PPS: min) in mV, -1 if invalid index */
        int pdo_min_voltage_mv(int index) const {
            return is_index_valid(index) ? m_pdo_list[index].min_voltage_mv() : -1;
        }

        /** @return PDO maximum current in mA (lower bound of the coded range), -1 if invalid */
        int pdo_max_current_ma(int index) const {
            return is_index_valid(index) ? m_pdo_list[index].max_current_ma() : -1;
        }

        // ── Protection thresholds

        /**
         * Set over-current protection threshold
         * @param current_ma threshold in milliamps (LSB = 50 mA, range 0..12750)
         */
        [[nodiscard]]
        bool set_ocp_threshold(int current_ma) const {
            if (current_ma < 0 || current_ma > 255 * OCP_LSB) {
                return false;
            }
            const uint8_t val = current_ma / OCP_LSB;
            return m_i2c.write(reg::OCPTHR, &val, 1);
        }

        /** Set over-temperature protection threshold in °C (0..255) */
        [[nodiscard]]
        bool set_otp_threshold(int temp_c) const {
            if (temp_c < 0 || temp_c > 255) {
                return false;
            }
            const uint8_t val = temp_c;
            return m_i2c.write(reg::OTPTHR, &val, 1);
        }

        /** Set thermal derating threshold in °C (0..255) */
        [[nodiscard]]
        bool set_derating_threshold(int temp_c) const {
            if (temp_c < 0 || temp_c > 255) {
                return false;
            }
            const uint8_t val = temp_c;
            return m_i2c.write(reg::DRTHR, &val, 1);
        }

        /**
         * Set NTC thermistor resistance at four temperature points (Ω).
         * Defaults: 10000, 4161, 1928, 974. Blocks ~15 ms.
         */
        [[nodiscard]]
        bool set_ntc(int tr25, int tr50, int tr75, int tr100) const {
            bool success = true;
            success &= write_u16(reg::TR25, tr25);
            m_delay(5);
            success &= write_u16(reg::TR50, tr50);
            m_delay(5);
            success &= write_u16(reg::TR75, tr75);
            m_delay(5);
            success &= write_u16(reg::TR100, tr100);
            return success;
        }

        // ── Configuration

        /**
         * Read-modify-write the CONFIG register: set the bits in `enable`, clear the bits in
         * `disable` (see `config::*`). Example: `set_protections(0, config::UVP_EN)`.
         * @return false on I2C error
         */
        [[nodiscard]]
        bool set_protections(uint8_t enable, uint8_t disable) const {
            uint8_t value = 0;
            if (!m_i2c.read(reg::CONFIG, &value, 1)) {
                return false;
            }
            value = static_cast<uint8_t>((value | enable) & ~disable);
            return m_i2c.write(reg::CONFIG, &value, 1);
        }

        /**
         * Clear PDCONFIG.EPR_MODE_EN so the AP33772S stays in SPR mode (≤ 21 V), keeping PPS
         * enabled. Per the datasheet, the chip tries to enter EPR mode after the first
         * negotiation, so call this as early as possible after power-up.
         * @return false on I2C error
         */
        [[nodiscard]]
        bool disable_epr_mode() const {
            uint8_t value = 0;
            if (!m_i2c.read(reg::PDCONFIG, &value, 1)) {
                return false;
            }
            value = static_cast<uint8_t>((value & ~pdconfig::EPR_MODE_EN) | pdconfig::PPS_AVS_EN);
            return m_i2c.write(reg::PDCONFIG, &value, 1);
        }

        // ── Utility

        /**
         * Issue a USB-PD hard reset (PD_CMDMSG bit 0). Both the AP33772S and the source return
         * to their default states.
         */
        [[nodiscard]]
        bool reset() const {
            const uint8_t hard_reset = 0x01;
            return m_i2c.write(reg::PD_CMDMSG, &hard_reset, 1);
        }
    };

} // namespace ap33772s
