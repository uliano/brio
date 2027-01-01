// The STM32G4's tables of pads and requests, as rows (../rows.hpp).

#include "../rows.hpp"
#include "stm32g4/adc.hpp"
#include "stm32g4/comp.hpp"
#include "stm32g4/dac.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/i2c.hpp"
#include "stm32g4/spi.hpp"
#include "stm32g4/tim.hpp"
#include "stm32g4/usart.hpp"

using namespace brio;

namespace {

consteval tables::Rows build() {
    using tables::additional;
    tables::Rows r;

    tables::dead_battery_rows(r, ucpd_dead_battery_pads);

    r.read("ADC pads", adc_pad_map_read);
    for (uint8_t n = 1; n <= 5u; ++n) {
        tables::each_pad([&](char port, uint8_t pin) {
            if (adc_present(n) && adc_pad_channel(n, port, pin) != 0xFFu) {
                r.pad("ADC pads", {"ADC", n, "_IN", adc_pad_channel(n, port, pin)}, port, pin, additional);
            }
        });
    }
    r.read("COMP pads", true);
    for (uint8_t n = 1; n <= 7u; ++n) {
        for (uint8_t code = 0; code < 16u && comp_present(n); ++code) {
            const CompPad plus = comp_positive_pin(n, static_cast<CompPositive>(code));
            const CompPad minus = comp_negative_pin(n, static_cast<CompNegative>(code));
            if (plus.valid) {
                r.pad("COMP pads", {"COMP", n, "_INP"}, plus.port, plus.pin, additional);
            }
            if (minus.valid) {
                r.pad("COMP pads", {"COMP", n, "_INM"}, minus.port, minus.pin, additional);
            }
        }
    }
    r.read("DAC pads", true);
    r.read("DAC requests", true);
    tables::each_instance<4>([&]<uint8_t n>() {
        if constexpr (dac_present(n)) {
            using Table = Stm32g4Dac<n>;
            if constexpr (Table::pads >= 1u) {
                r.pad("DAC pads", {"DAC", n, "_OUT1"}, Table::Out1::port_letter, Table::Out1::pin_number, additional);
            }
            if constexpr (Table::pads >= 2u) {
                r.pad("DAC pads", {"DAC", n, "_OUT2"}, Table::Out2::port_letter, Table::Out2::pin_number, additional);
            }
            for (uint8_t ch = 0; ch < 2u; ++ch) {
                if (Table::dma_request(ch) != 0u) {
                    r.request("DAC requests", {"DAC", n, "_CH", static_cast<uint8_t>(ch + 1u)}, Table::dma_request(ch));
                }
            }
        }
    });

    r.read("SPI requests", true);
    tables::each_instance<4>([&]<uint8_t n>() {
        if constexpr (Stm32g4Spi::present<n>()) {
            r.request("SPI requests", {"SPI", n, "_RX"}, Stm32g4Spi::dma_rx_request<n>());
            r.request("SPI requests", {"SPI", n, "_TX"}, Stm32g4Spi::dma_tx_request<n>());
        }
    });
    r.read("I2C requests", true);
    tables::each_instance<4>([&]<uint8_t n>() {
        if constexpr (Stm32g4I2c::present<n>()) {
            r.request("I2C requests", {"I2C", n, "_RX"}, Stm32g4I2c::dma_rx_request<n>());
            r.request("I2C requests", {"I2C", n, "_TX"}, Stm32g4I2c::dma_tx_request<n>());
        }
    });
    r.read("USART requests", true);
    tables::each_instance<5>([&]<uint8_t n>() {
        if constexpr (Stm32g4Usart::present<n>()) {
            r.request("USART requests", {"USART", n, "_RX"}, Stm32g4Usart::dma_rx_request<n>());
            r.request("USART requests", {"USART", n, "_TX"}, Stm32g4Usart::dma_tx_request<n>());
        }
    });
    if constexpr (Stm32g4Lpuart::present<1>()) {
        r.request("USART requests", "LPUART1_RX", Stm32g4Lpuart::dma_rx_request<1>());
        r.request("USART requests", "LPUART1_TX", Stm32g4Lpuart::dma_tx_request<1>());
    }
    r.read("ADC requests", true);
    for (uint8_t n = 1; n <= 5u; ++n) {
        if (adc_present(n)) {
            r.request("ADC requests", {"ADC", n}, Stm32g4Adc::dma_request(n));
        }
    }
    r.read("TIM requests", true);
    tables::each_instance<20>([&]<uint8_t n>() {
        if constexpr (tim_present(n)) {
            if (Tim<n>::dma_update_request() != 0u) {
                r.request("TIM requests", {"TIM", n, "_UP"}, Tim<n>::dma_update_request());
            }
            for (uint8_t ch = 0; ch < 8u; ++ch) {
                if (Tim<n>::dma_compare_request(ch) != 0u) {
                    r.request("TIM requests", {"TIM", n, "_CH", static_cast<uint8_t>(ch + 1u)},
                              Tim<n>::dma_compare_request(ch));
                }
            }
            if (Tim<n>::dma_trigger_request() != 0u) {
                r.request("TIM requests", {"TIM", n, "_TRIG"}, Tim<n>::dma_trigger_request());
            }
            if (Tim<n>::dma_commutation_request() != 0u) {
                r.request("TIM requests", {"TIM", n, "_COM"}, Tim<n>::dma_commutation_request());
            }
        }
    });
    r.read("DMAMUX inputs", true);
    for (uint8_t line = 0; line < 16u; ++line) {
        r.request("DMAMUX inputs", {"EXTI", line}, dmamux_trigger_exti(line));
    }
    for (uint8_t ch = 0; ch < 4u; ++ch) {
        r.request("DMAMUX inputs", {"CH", ch}, dmamux_trigger_event(ch));
    }
    return r;
}

} // namespace

ST_TABLES_ROWS(build);
