// The STM32F4's tables of pads and requests, as rows (../rows.hpp). A request
// here is a place: the controller, its stream and the stream's channel.

#include "../rows.hpp"
#include "stm32f4/adc.hpp"
#include "stm32f4/dac.hpp"
#include "stm32f4/device_tables.hpp"

using namespace brio;

namespace {

consteval void places(tables::Rows& r, const char* table, const tables::Name& signal, const DmaPlacements& p) {
    for (uint8_t i = 0; i < p.count; ++i) {
        r.stream(table, signal, p.at[i].controller, p.at[i].stream, p.at[i].channel);
    }
}

consteval tables::Rows build() {
    using tables::additional;
    tables::Rows r;

    r.read("ADC pads", true);
    tables::each_pad([&](char port, uint8_t pin) {
        for (uint8_t n = 1; n <= 2u; ++n) {
            if (adc_present(n) && adc12_channel_of(port, pin) != 0xFFu) {
                r.pad("ADC pads", {"ADC", n, "_IN", adc12_channel_of(port, pin)}, port, pin, additional);
            }
        }
        if (adc_present(3) && adc3_channel_of(port, pin) != 0xFFu) {
            r.pad("ADC pads", {"ADC", 3, "_IN", adc3_channel_of(port, pin)}, port, pin, additional);
        }
    });
    r.read("DAC pads", !dac_present() || dac_channel_facts().known);
    for (uint8_t ch = 0; dac_channel_facts().known && ch < dac_channel_facts().channels; ++ch) {
        r.pad("DAC pads", {"DAC_OUT", static_cast<uint8_t>(ch + 1u)}, dac_pad_port(ch), dac_pad_pin(ch), additional);
    }
    for (uint8_t n = 1; n <= pwr_wakeup_pin_count(); ++n) {
        r.read(n == 1u ? "WKUP1 pad" : n == 2u ? "WKUP2 pad" : "WKUP3 pad", pwr_wakeup_pad(n).known);
        if (pwr_wakeup_pad(n).known) {
            r.pad(n == 1u ? "WKUP1 pad" : n == 2u ? "WKUP2 pad" : "WKUP3 pad", {"WKUP", n}, pwr_wakeup_pad(n).port,
                  pwr_wakeup_pad(n).pin, additional);
        }
    }
    r.read("RTC_AF1 pad", true);
    r.pad("RTC_AF1 pad", "RTC_AF1", rtc_af1_port, rtc_af1_pin, additional);
    r.read("RTC_AF2 pad", rtc_pad_facts().known);
    if (rtc_pad_facts().has_af2) {
        r.pad("RTC_AF2 pad", "RTC_AF2", rtc_pad_facts().af2_port, rtc_pad_facts().af2_pin, additional);
    }
    r.read("USB pads", true);
    for (const OtgCore core : {OtgCore::fs, OtgCore::hs}) {
        const OtgFacts f = otg_facts(core);
        if (f.present) {
            const bool fs = core == OtgCore::fs;
            r.pad("USB pads", fs ? "USB_OTG_FS_DM" : "USB_OTG_HS_DM", f.dm_port, f.dm_pin, f.pad_function);
            r.pad("USB pads", fs ? "USB_OTG_FS_DP" : "USB_OTG_HS_DP", f.dp_port, f.dp_pin, f.pad_function);
        }
    }

    r.read("SPI requests", spi_dma_placements(1, true).known);
    r.read("USART requests", usart_dma_placements(1, true).known);
    r.read("I2C requests", i2c_dma_placements(1, true).known);
    for (uint8_t n = 1; n <= 10u; ++n) {
        places(r, "SPI requests", {"SPI", n, "_RX"}, spi_dma_placements(n, false));
        places(r, "SPI requests", {"SPI", n, "_TX"}, spi_dma_placements(n, true));
        places(r, "USART requests", {"USART", n, "_RX"}, usart_dma_placements(n, false));
        places(r, "USART requests", {"USART", n, "_TX"}, usart_dma_placements(n, true));
        places(r, "I2C requests", {"I2C", n, "_RX"}, i2c_dma_placements(n, false));
        places(r, "I2C requests", {"I2C", n, "_TX"}, i2c_dma_placements(n, true));
        places(r, "ADC requests", {"ADC", n}, adc_dma_placements(n));
    }
    r.read("ADC requests", adc_dma_placements(1).known);
    if (fmpi2c_base() != 0u) {
        r.read("FMPI2C requests", fmpi2c_dma_placements(false).known);
        places(r, "FMPI2C requests", "FMPI2C1_RX", fmpi2c_dma_placements(false));
        places(r, "FMPI2C requests", "FMPI2C1_TX", fmpi2c_dma_placements(true));
    }
    if (dac_present()) {
        r.read("DAC requests", dac_dma_placements(0).known);
        places(r, "DAC requests", "DAC1", dac_dma_placements(0));
        places(r, "DAC requests", "DAC2", dac_dma_placements(1));
    }
#if defined(QUADSPI)
    r.read("QUADSPI requests", quadspi_dma_placements().known);
    places(r, "QUADSPI requests", "QUADSPI", quadspi_dma_placements());
#endif
    return r;
}

} // namespace

ST_TABLES_ROWS(build);
