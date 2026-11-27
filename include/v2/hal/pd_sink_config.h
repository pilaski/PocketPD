/**
 * @file pd_sink_config.h
 * @brief Build-time selection of the USB-PD sink controller IC.
 *
 * PocketPD boards ship with the AP33772 (USB PD 3.0). Boards assembled with the AP33772S
 * (USB PD 3.1, I2C address 0x52) are supported by building with `-DPD_SINK_AP33772S`, e.g. via the
 * `HW1_3_V2_AP33772S` PlatformIO environment.
 *
 * This header exposes:
 *  - `PdSink`             concrete `PdSinkController` type for the selected IC
 *  - `PD_SINK_I2C_ADDR`   7-bit I2C address of the selected IC
 *  - `PD_SINK_NAME`       human-readable IC name (for logs / boot screen)
 *
 * Product-level step sizes that depend on the IC (PPS resolution) live in `v2/pocketpd.h`.
 */
#pragma once

#include <cstdint>

#if defined(PD_SINK_AP33772S)

#include <AP33772S.h>

#include "v2/hal/ap33772s_pd_sink.h"

namespace pocketpd {
    using PdSink = Ap33772sPdSink;
    constexpr uint8_t PD_SINK_I2C_ADDR = ap33772s::ADDRESS;
    constexpr const char* PD_SINK_NAME = "AP33772S";
} // namespace pocketpd

#else

#include <AP33772.h>

#include "v2/hal/ap33772_pd_sink.h"

namespace pocketpd {
    using PdSink = Ap33772PdSink;
    constexpr uint8_t PD_SINK_I2C_ADDR = ap33772::ADDRESS;
    constexpr const char* PD_SINK_NAME = "AP33772";
} // namespace pocketpd

#endif
