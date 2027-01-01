// The STM32G0's tables of pads and requests, as rows (../rows.hpp).

#include "../rows.hpp"
#include "stm32g0/adc.hpp"
#include "stm32g0/comp.hpp"
#include "stm32g0/dac.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/i2c.hpp"
#include "stm32g0/lpuart.hpp"
#include "stm32g0/spi.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"

using namespace brio;

namespace {

consteval tables::Rows build() {
    using tables::additional;
    tables::Rows r;

    tables::dead_battery_rows(r, ucpd_dead_battery_pads);

    r.read("COMP pads", true);
    for (uint8_t n = 1; n <= 3u; ++n) {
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
    if constexpr (dac_present()) {
        r.pad("DAC pads", "DAC1_OUT1", Stm32g0Dac::Out1::port_letter, Stm32g0Dac::Out1::pin_number, additional);
        r.pad("DAC pads", "DAC1_OUT2", Stm32g0Dac::Out2::port_letter, Stm32g0Dac::Out2::pin_number, additional);
        r.request("DAC requests", "DAC1_CH1", Stm32g0Dac::dma_request(0));
        r.request("DAC requests", "DAC1_CH2", Stm32g0Dac::dma_request(1));
    }
    r.read("wake-up pins", true);
    for (uint8_t n = 1; n <= 8u; ++n) {
        if (pwr_wakeup_pin_present(n)) {
            r.fact("wake-up pins", {"WKUP", n}, 1);
        }
    }

    r.read("SPI requests", true);
    tables::each_instance<3>([&]<uint8_t n>() {
        if constexpr (Stm32g0Spi::present<n>()) {
            r.request("SPI requests", {"SPI", n, "_RX"}, Stm32g0Spi::dma_rx_request<n>());
            r.request("SPI requests", {"SPI", n, "_TX"}, Stm32g0Spi::dma_tx_request<n>());
        }
    });
    r.read("I2C requests", true);
    tables::each_instance<3>([&]<uint8_t n>() {
        if constexpr (Stm32g0I2c::present<n>()) {
            r.request("I2C requests", {"I2C", n, "_RX"}, Stm32g0I2c::dma_rx_request<n>());
            r.request("I2C requests", {"I2C", n, "_TX"}, Stm32g0I2c::dma_tx_request<n>());
        }
    });
    r.read("USART requests", true);
    tables::each_instance<6>([&]<uint8_t n>() {
        if constexpr (Stm32g0Usart::present<n>()) {
            r.request("USART requests", {"USART", n, "_RX"}, Stm32g0Usart::dma_rx_request<n>());
            r.request("USART requests", {"USART", n, "_TX"}, Stm32g0Usart::dma_tx_request<n>());
        }
    });
#if defined(LPUART1_BASE)   // the whole of stm32g0/lpuart.hpp is under it
    tables::each_instance<2>([&]<uint8_t n>() {
        if constexpr (Stm32g0Lpuart::present<n>()) {
            r.request("USART requests", {"LPUART", n, "_RX"}, Stm32g0Lpuart::dma_rx_request<n>());
            r.request("USART requests", {"LPUART", n, "_TX"}, Stm32g0Lpuart::dma_tx_request<n>());
        }
    });
#endif
    r.read("ADC requests", true);
    r.request("ADC requests", "ADC1", Stm32g0Adc::dma_request);
    r.read("TIM requests", true);
    tables::each_instance<17>([&]<uint8_t n>() {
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
        }
    });
    r.read("DMAMUX inputs", true);
    for (uint8_t line = 0; line < 16u; ++line) {
        r.request("DMAMUX inputs", {"EXTI", line}, dmamux_trigger_exti(line));
    }
    for (uint8_t ch = 0; ch < 4u; ++ch) {
        r.request("DMAMUX inputs", {"CH", ch}, dmamux_trigger_event(ch));
    }
    for (uint8_t n = 1; n <= 2u; ++n) {
        if (lptim_present(n)) {
            r.request("DMAMUX inputs", {"LPTIM", n, "_OUT"}, lptim_dmamux_trigger(n));
        }
    }
    return r;
}

} // namespace

ST_TABLES_ROWS(build);
