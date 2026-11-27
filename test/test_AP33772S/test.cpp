/**
 * GoogleTest/GoogleMock suite for the AP33772S driver.
 *
 * Runs on host (native env): pio test -e native -f test_AP33772S
 *
 * Uses GMock MockI2CDevice (scripted SRCPDO reads + captured writes) and a no-op delay.
 */
#include <vector>

#include <AP33772S.h>
#include <MockI2CDevice.h>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "v2/hal/ap33772s_pd_sink.h"

using namespace ap33772s;
using ::testing::_;
using ::testing::DoAll;
using ::testing::ElementsAre;
using ::testing::Invoke;
using ::testing::NiceMock;
using ::testing::Return;
using ::testing::SetArrayArgument;

namespace {

    constexpr uint16_t DETECT = 1u << 15;
    constexpr uint16_t TYPE_PPS = 1u << 14;

    /**
     * @brief 5 V @ 3 A fixed SPR PDO.
     *
     * ```
     *  1       0      1000          00        00110010
     *  detect  fixed  current code  peak      voltage_max
     *  [15]    [14]   [13:10] = 8   [9:8]     [7:0] = 50 x 100 mV = 5 V
     *                 1.00 A + 8 x 0.25 A = 3 A
     * ```
     */
    constexpr uint16_t FIXED_5V_3A = DETECT | (8u << 10) | 50u;

    /** @brief 9 V @ 2 A fixed SPR PDO (current code 4 = 1.00 + 4 x 0.25 A). */
    constexpr uint16_t FIXED_9V_2A = DETECT | (4u << 10) | 90u;

    /**
     * @brief 3.3–11 V @ 5 A PPS SPR PDO.
     *
     * VOLTAGE_MIN code 1 = 3.3 V, current code 15 = 5.00 A.
     */
    constexpr uint16_t PPS_3V3_11V_5A = DETECT | TYPE_PPS | (15u << 10) | (1u << 8) | 110u;

    /** @brief 5–21 V @ 3 A PPS SPR PDO (VOLTAGE_MIN code 2 = "3.3 V < min ≤ 5 V"). */
    constexpr uint16_t PPS_5V_21V_3A = DETECT | TYPE_PPS | (8u << 10) | (2u << 8) | 210u;

    /** @brief Pack PDO slots into the 26-byte little-endian SRCPDO block. */
    std::vector<uint8_t> pack_srcpdo(const std::vector<uint16_t>& pdos) {
        std::vector<uint8_t> out(SRCPDO_LENGTH, 0);
        for (size_t i = 0; i < pdos.size() && i < MAX_PDO_ENTRIES; i++) {
            out[i * 2] = static_cast<uint8_t>(pdos[i] & 0xFF);
            out[i * 2 + 1] = static_cast<uint8_t>(pdos[i] >> 8);
        }
        return out;
    }

    void noop_delay(unsigned long) {}

} // namespace

class AP33772STest : public ::testing::Test {
protected:
    NiceMock<MockI2CDevice> m_i2c_device;
    std::vector<uint8_t> m_srcpdo_buf = pack_srcpdo({});

    void scriptPdos(const std::vector<uint16_t>& pdos) {
        m_srcpdo_buf = pack_srcpdo(pdos);
        ON_CALL(m_i2c_device, read_bytes(reg::SRCPDO, _, SRCPDO_LENGTH))
            .WillByDefault(DoAll(
                SetArrayArgument<1>(m_srcpdo_buf.begin(), m_srcpdo_buf.end()), Return(true)
            ));
    }

    /** Capture the bytes of the next PD_REQMSG write. */
    void expectRequest(std::vector<uint8_t>& captured) {
        EXPECT_CALL(m_i2c_device, write_bytes(reg::PD_REQMSG, _, 2))
            .WillOnce(Invoke([&captured](uint8_t, const uint8_t* buf, size_t len) {
                captured.assign(buf, buf + len);
                return true;
            }));
    }
};

// —— Current code mapping

// Datasheet Table 2: CURRENT_SEL [0000] to [1111] = 1.00 A to 5.00 A.
TEST(AP33772SCurrentCode, DecodeMatchesDatasheet) {
    EXPECT_EQ(1000, current_code_to_ma(0));
    EXPECT_EQ(1250, current_code_to_ma(1));
    EXPECT_EQ(3000, current_code_to_ma(8));
    EXPECT_EQ(4500, current_code_to_ma(14));
    EXPECT_EQ(5000, current_code_to_ma(15));
}

TEST(AP33772SCurrentCode, EncodeRoundsDownAndSaturates) {
    EXPECT_EQ(0, current_ma_to_code(0));
    EXPECT_EQ(0, current_ma_to_code(1249));
    EXPECT_EQ(1, current_ma_to_code(1250));
    EXPECT_EQ(1, current_ma_to_code(1499));
    EXPECT_EQ(8, current_ma_to_code(3000));
    EXPECT_EQ(14, current_ma_to_code(4999));
    EXPECT_EQ(15, current_ma_to_code(5000));
    EXPECT_EQ(15, current_ma_to_code(10000));
}

TEST(AP33772SCurrentCode, RoundTripIsStableForEveryCode) {
    for (uint8_t code = 0; code <= CURRENT_CODE_MAX; code++) {
        EXPECT_EQ(code, current_ma_to_code(current_code_to_ma(code))) << "code " << int(code);
    }
}

// —— begin()

TEST_F(AP33772STest, BeginFailsWhenNoPdoDetected) {
    scriptPdos({});
    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_FALSE(ap.begin());
    EXPECT_EQ(0, ap.pdo_count());
}

TEST_F(AP33772STest, BeginFailsWhenI2CReadFails) {
    ON_CALL(m_i2c_device, read_bytes(reg::SRCPDO, _, _)).WillByDefault(Return(false));
    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_FALSE(ap.begin());
}

TEST_F(AP33772STest, BeginLoadsPdosOnSuccess) {
    scriptPdos({FIXED_5V_3A, FIXED_9V_2A, PPS_3V3_11V_5A});
    AP33772S ap(m_i2c_device, noop_delay);

    ASSERT_TRUE(ap.begin());
    EXPECT_EQ(3, ap.pdo_count());
    EXPECT_EQ(1, ap.pps_count());
    EXPECT_TRUE(ap.has_pps_profile());
}

TEST_F(AP33772STest, BeginPollsUntilPdosAppear) {
    const std::vector<uint8_t> empty = pack_srcpdo({});
    const std::vector<uint8_t> loaded = pack_srcpdo({FIXED_5V_3A});

    int poll_calls = 0;
    ON_CALL(m_i2c_device, read_bytes(reg::SRCPDO, _, SRCPDO_LENGTH))
        .WillByDefault(Invoke([&](uint8_t, uint8_t* buf, size_t len) {
            const auto& src = (poll_calls++ < 5) ? empty : loaded;
            std::copy(src.begin(), src.begin() + len, buf);
            return true;
        }));

    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());
    EXPECT_EQ(1, ap.pdo_count());
    EXPECT_EQ(6, poll_calls);
}

TEST_F(AP33772STest, BeginIgnoresEprSlots) {
    // Slot 8 (first EPR slot) populated, SPR slots after the first two empty.
    std::vector<uint16_t> pdos(MAX_PDO_ENTRIES, 0);
    pdos[0] = FIXED_5V_3A;
    pdos[1] = FIXED_9V_2A;
    pdos[7] = DETECT | (8u << 10) | 140u; // 28 V EPR fixed (200 mV units)
    scriptPdos(pdos);

    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());
    EXPECT_EQ(2, ap.pdo_count());
}

// —— PDO decode

TEST_F(AP33772STest, FixedPdoDecode) {
    scriptPdos({FIXED_5V_3A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    EXPECT_TRUE(ap.is_index_fixed(0));
    EXPECT_FALSE(ap.is_index_pps(0));
    EXPECT_EQ(5000, ap.pdo_max_voltage_mv(0));
    EXPECT_EQ(5000, ap.pdo_min_voltage_mv(0));
    EXPECT_EQ(3000, ap.pdo_max_current_ma(0));
}

TEST_F(AP33772STest, PpsPdoDecode) {
    scriptPdos({FIXED_5V_3A, PPS_3V3_11V_5A, PPS_5V_21V_3A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    EXPECT_TRUE(ap.is_index_pps(1));
    EXPECT_FALSE(ap.is_index_fixed(1));
    EXPECT_EQ(3300, ap.pdo_min_voltage_mv(1));
    EXPECT_EQ(11000, ap.pdo_max_voltage_mv(1));
    EXPECT_EQ(5000, ap.pdo_max_current_ma(1));

    EXPECT_TRUE(ap.is_index_pps(2));
    EXPECT_EQ(5000, ap.pdo_min_voltage_mv(2));
    EXPECT_EQ(21000, ap.pdo_max_voltage_mv(2));
    EXPECT_EQ(3000, ap.pdo_max_current_ma(2));
    EXPECT_EQ(2, ap.pps_count());
}

TEST_F(AP33772STest, OutOfRangeIndexReturnsMinusOne) {
    scriptPdos({FIXED_5V_3A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    EXPECT_EQ(-1, ap.pdo_max_voltage_mv(1));
    EXPECT_EQ(-1, ap.pdo_min_voltage_mv(-1));
    EXPECT_EQ(-1, ap.pdo_max_current_ma(99));
    EXPECT_FALSE(ap.is_index_pps(-1));
    EXPECT_FALSE(ap.is_index_fixed(7));
}

// —— Requests

TEST_F(AP33772STest, SetPdoWritesFixedRequest) {
    scriptPdos({FIXED_5V_3A, FIXED_9V_2A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    std::vector<uint8_t> req;
    expectRequest(req);
    ASSERT_TRUE(ap.set_pdo(1));

    // PDO_INDEX = 2 (1-based), CURRENT_SEL = 4 (2 A), VOLTAGE_SEL = 90 (9 V nominal)
    EXPECT_THAT(req, ElementsAre(90, (2 << 4) | 4));
    EXPECT_EQ(1, ap.active_pdo());
}

TEST_F(AP33772STest, SetPdoRejectsPpsIndex) {
    scriptPdos({PPS_3V3_11V_5A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    EXPECT_CALL(m_i2c_device, write_bytes(_, _, _)).Times(0);
    EXPECT_FALSE(ap.set_pdo(0));
}

TEST_F(AP33772STest, SetPpsPdoWritesPpsRequest) {
    scriptPdos({FIXED_5V_3A, PPS_3V3_11V_5A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    std::vector<uint8_t> req;
    expectRequest(req);
    ASSERT_TRUE(ap.set_pps_pdo(1, 7450, 2600));

    // VOLTAGE_SEL = 74 (7.4 V, truncated to 100 mV), CURRENT_SEL = 6 (2.5 A), PDO_INDEX = 2
    EXPECT_THAT(req, ElementsAre(74, (2 << 4) | 6));
    EXPECT_EQ(1, ap.active_pdo());
}

TEST_F(AP33772STest, SetPpsPdoClampsToPdoRange) {
    scriptPdos({PPS_5V_21V_3A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    std::vector<uint8_t> low;
    expectRequest(low);
    ASSERT_TRUE(ap.set_pps_pdo(0, 1000, 500));
    EXPECT_THAT(low, ElementsAre(50, (1 << 4) | 0)); // 5 V min, code 0

    std::vector<uint8_t> high;
    expectRequest(high);
    ASSERT_TRUE(ap.set_pps_pdo(0, 30000, 9000));
    EXPECT_THAT(high, ElementsAre(210, (1 << 4) | 8)); // 21 V max, 3 A max
}

TEST_F(AP33772STest, SetPpsPdoRejectsFixedIndex) {
    scriptPdos({FIXED_5V_3A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    EXPECT_CALL(m_i2c_device, write_bytes(_, _, _)).Times(0);
    EXPECT_FALSE(ap.set_pps_pdo(0, 5000, 1000));
}

TEST_F(AP33772STest, FailedRequestDoesNotChangeActivePdo) {
    scriptPdos({FIXED_5V_3A, PPS_3V3_11V_5A});
    AP33772S ap(m_i2c_device, noop_delay);
    ASSERT_TRUE(ap.begin());

    ON_CALL(m_i2c_device, write_bytes(reg::PD_REQMSG, _, _)).WillByDefault(Return(false));
    EXPECT_FALSE(ap.set_pps_pdo(1, 5000, 1000));
    EXPECT_EQ(0, ap.active_pdo());
}

// —— Readings

TEST_F(AP33772STest, ReadVoltageCombinesTwoBytes) {
    // 0x00FA = 250 LSB x 80 mV = 20 V
    const std::array<uint8_t, 2> raw{0xFA, 0x00};
    ON_CALL(m_i2c_device, read_bytes(reg::VOLTAGE, _, 2))
        .WillByDefault(DoAll(SetArrayArgument<1>(raw.begin(), raw.end()), Return(true)));

    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_EQ(20000, ap.read_voltage());
}

TEST_F(AP33772STest, ReadVoltageReturnsMinusOneOnI2CError) {
    ON_CALL(m_i2c_device, read_bytes(reg::VOLTAGE, _, _)).WillByDefault(Return(false));
    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_EQ(-1, ap.read_voltage());
}

TEST_F(AP33772STest, ReadCurrentScales24mA) {
    const uint8_t raw = 100;
    ON_CALL(m_i2c_device, read_bytes(reg::CURRENT, _, 1))
        .WillByDefault(DoAll(SetArrayArgument<1>(&raw, &raw + 1), Return(true)));

    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_EQ(2400, ap.read_current());
}

// —— Utility

TEST_F(AP33772STest, ResetWritesHardResetCommand) {
    EXPECT_CALL(m_i2c_device, write_bytes(reg::PD_CMDMSG, _, 1))
        .WillOnce(Invoke([](uint8_t, const uint8_t* buf, size_t) {
            EXPECT_EQ(0x01, buf[0]);
            return true;
        }));

    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_TRUE(ap.reset());
}

TEST_F(AP33772STest, SetProtectionsReadModifyWritesConfig) {
    const uint8_t power_on = 0xF8; // datasheet CONFIG default: DR, OTP, OCP, OVP, UVP enabled
    ON_CALL(m_i2c_device, read_bytes(reg::CONFIG, _, 1))
        .WillByDefault(DoAll(SetArrayArgument<1>(&power_on, &power_on + 1), Return(true)));

    EXPECT_CALL(m_i2c_device, write_bytes(reg::CONFIG, _, 1))
        .WillOnce(Invoke([](uint8_t, const uint8_t* buf, size_t) {
            EXPECT_EQ(0xF0, buf[0]); // only UVP_EN cleared
            return true;
        }));

    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_TRUE(ap.set_protections(0, config::UVP_EN));
}

TEST_F(AP33772STest, SetProtectionsSkipsWriteWhenReadFails) {
    ON_CALL(m_i2c_device, read_bytes(reg::CONFIG, _, _)).WillByDefault(Return(false));
    EXPECT_CALL(m_i2c_device, write_bytes(_, _, _)).Times(0);

    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_FALSE(ap.set_protections(0, config::UVP_EN));
}

TEST_F(AP33772STest, DisableEprModeKeepsPpsEnabled) {
    const uint8_t power_on = 0x03; // datasheet PDCONFIG default: PPS_AVS_EN | EPR_MODE_EN
    ON_CALL(m_i2c_device, read_bytes(reg::PDCONFIG, _, 1))
        .WillByDefault(DoAll(SetArrayArgument<1>(&power_on, &power_on + 1), Return(true)));

    EXPECT_CALL(m_i2c_device, write_bytes(reg::PDCONFIG, _, 1))
        .WillOnce(Invoke([](uint8_t, const uint8_t* buf, size_t) {
            EXPECT_EQ(pdconfig::PPS_AVS_EN, buf[0]);
            return true;
        }));

    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_TRUE(ap.disable_epr_mode());
}

TEST_F(AP33772STest, SetOcpThresholdRejectsOutOfRange) {
    AP33772S ap(m_i2c_device, noop_delay);
    EXPECT_FALSE(ap.set_ocp_threshold(-1));
    EXPECT_FALSE(ap.set_ocp_threshold(255 * OCP_LSB + 1));
}

// —— PdSinkController adapter

TEST_F(AP33772STest, AdapterBeginDisablesEprAndUvp) {
    scriptPdos({FIXED_5V_3A});
    const uint8_t config_power_on = 0xF8;
    const uint8_t pdconfig_power_on = 0x03;
    ON_CALL(m_i2c_device, read_bytes(reg::CONFIG, _, 1))
        .WillByDefault(DoAll(
            SetArrayArgument<1>(&config_power_on, &config_power_on + 1), Return(true)
        ));
    ON_CALL(m_i2c_device, read_bytes(reg::PDCONFIG, _, 1))
        .WillByDefault(DoAll(
            SetArrayArgument<1>(&pdconfig_power_on, &pdconfig_power_on + 1), Return(true)
        ));

    uint8_t written_config = 0xFF;
    uint8_t written_pdconfig = 0xFF;
    EXPECT_CALL(m_i2c_device, write_bytes(reg::CONFIG, _, 1))
        .WillOnce(Invoke([&](uint8_t, const uint8_t* buf, size_t) {
            written_config = buf[0];
            return true;
        }));
    EXPECT_CALL(m_i2c_device, write_bytes(reg::PDCONFIG, _, 1))
        .WillOnce(Invoke([&](uint8_t, const uint8_t* buf, size_t) {
            written_pdconfig = buf[0];
            return true;
        }));

    pocketpd::Ap33772sPdSink sink(m_i2c_device, noop_delay);
    ASSERT_TRUE(sink.begin());
    EXPECT_EQ(0, written_config & config::UVP_EN);
    EXPECT_EQ(config::OVP_EN | config::OCP_EN | config::OTP_EN | config::DR_EN, written_config);
    EXPECT_EQ(pdconfig::PPS_AVS_EN, written_pdconfig);
    EXPECT_EQ(1, sink.pdo_count());
}
