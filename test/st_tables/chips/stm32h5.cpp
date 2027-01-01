// The STM32H5's tables of pads and requests, as rows (../rows.hpp).

#include "../rows.hpp"
#include "stm32h5/adc.hpp"
#include "stm32h5/dac.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/usart.hpp"

using namespace brio;

namespace {

consteval tables::Rows build() {
    using tables::additional;
    tables::Rows r;

    tables::dead_battery_rows(r, ucpd_dead_battery_pads);

    r.read("SPI pads", spi_pad_map_read);
    for (uint8_t n = 1; n <= 6u; ++n) {
        constexpr const char* name[] = {"_SCK", "_MISO", "_MOSI", "_NSS", "_RDY"};
        for (uint8_t s = 0; s < 5u; ++s) {
            tables::each_pad([&](char port, uint8_t pin) {
                const uint8_t af = spi_pad_function(n, static_cast<SpiSignal>(s), port, pin);
                if (af != 0xFFu) {
                    r.pad("SPI pads", {"SPI", n, name[s]}, port, pin, af);
                }
            });
        }
    }
    r.read("I2C pads", i2c_pad_map_read);
    for (uint8_t n = 1; n <= 4u; ++n) {
        constexpr const char* name[] = {"_SCL", "_SDA", "_SMBA"};
        for (uint8_t s = 0; s < 3u; ++s) {
            tables::each_pad([&](char port, uint8_t pin) {
                const uint8_t af = i2c_pad_function(n, static_cast<I2cSignal>(s), port, pin);
                if (af != 0xFFu) {
                    r.pad("I2C pads", {"I2C", n, name[s]}, port, pin, af);
                }
            });
        }
    }
    r.read("ADC pads", adc_pad_map_read);
    for (uint8_t n = 1; n <= 3u; ++n) {
        tables::each_pad([&](char port, uint8_t pin) {
            if (adc_present(n) && adc_pad_channel(n, port, pin) != 0xFFu) {
                r.pad("ADC pads", {"ADC", n, "_INP", adc_pad_channel(n, port, pin)}, port, pin, additional);
            }
            if (adc_present(n) && adc_pad_negative_of(n, port, pin) != 0xFFu) {
                r.pad("ADC pads", {"ADC", n, "_INN", adc_pad_negative_of(n, port, pin)}, port, pin, additional);
            }
        });
    }
    r.read("DAC pads", true);
    r.pad("DAC pads", "DAC1_OUT1", Stm32h5Dac::Out1::port_letter, Stm32h5Dac::Out1::pin_number, additional);
    r.pad("DAC pads", "DAC1_OUT2", Stm32h5Dac::Out2::port_letter, Stm32h5Dac::Out2::pin_number, additional);
    r.read("wake-up pads", pwr_wakeup_pad(1).letter != 0);
    for (uint8_t n = 1; n <= 8u; ++n) {
        // A pin whose pad no package of the part has is not present.
        if (pwr_wakeup_pad(n).letter != 0 && pwr_wakeup_pin_present(n)) {
            r.pad("wake-up pads", {"WKUP", n}, pwr_wakeup_pad(n).letter, pwr_wakeup_pad(n).pin, additional);
        }
    }

    r.read("SPI requests", gpdma_known && spi_known);
    r.read("I2C requests", gpdma_known);
    r.read("USART requests", gpdma_known);
    r.read("ADC requests", gpdma_known);
    r.read("DAC requests", gpdma_known);
    if constexpr (gpdma_known) {
        tables::each_instance<6>([&]<uint8_t n>() {
            if constexpr (Stm32h5Spi::present<n>()) {
                r.request("SPI requests", {"SPI", n, "_RX"}, Stm32h5Spi::dma_rx_request<n>());
                r.request("SPI requests", {"SPI", n, "_TX"}, Stm32h5Spi::dma_tx_request<n>());
            }
        });
        tables::each_instance<4>([&]<uint8_t n>() {
            if constexpr (Stm32h5I2c::present<n>()) {
                r.request("I2C requests", {"I2C", n, "_RX"}, Stm32h5I2c::dma_rx_request<n>());
                r.request("I2C requests", {"I2C", n, "_TX"}, Stm32h5I2c::dma_tx_request<n>());
            }
        });
        tables::each_instance<12>([&]<uint8_t n>() {
            if constexpr (Stm32h5Usart::present<n>()) {
                r.request("USART requests", {"USART", n, "_RX"}, Stm32h5Usart::dma_rx_request<n>());
                r.request("USART requests", {"USART", n, "_TX"}, Stm32h5Usart::dma_tx_request<n>());
            }
        });
        if constexpr (Stm32h5Lpuart::present<1>()) {
            r.request("USART requests", "LPUART1_RX", Stm32h5Lpuart::dma_rx_request<1>());
            r.request("USART requests", "LPUART1_TX", Stm32h5Lpuart::dma_tx_request<1>());
        }
        for (uint8_t n = 1; n <= 3u; ++n) {
            if (adc_present(n)) {
                r.request("ADC requests", {"ADC", n}, Stm32h5Adc::dma_request(n));
            }
        }
        for (uint8_t ch = 0; ch < 2u && dac_present(); ++ch) {
            r.request("DAC requests", {"DAC1_CH", static_cast<uint8_t>(ch + 1u)}, Stm32h5Dac::dma_request(ch));
        }
    }
    return r;
}

} // namespace

ST_TABLES_ROWS(build);
