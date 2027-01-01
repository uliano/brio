// test_st_i2c_v1 (stm32f4) - the suite of ST's I2C, version 1, on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/i2c_v1_suite.hpp; the driver under test is brio/st/i2c_v1.hpp
// through this family's table (brio/stm32f4/i2c.hpp). This file states the
// pads, the two DMA streams and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// THE WIRES are the nets `scl` and `sda` of the board's table
// (test/st/nets_stm32f4.hpp), which join two instances of the chip. The SMBus
// alert has one of its own, `alert`, put in for this suite alone, for it joins
// two nets: without it the letter that wants it skips. On the STM32F429ZI
// the first two are put in for the suite too.
//
//   board          signal   the host's pad    the client's pad
//   STM32F446RE    SCL      PB6  (I2C1)       PB10 (I2C2)
//                  SDA      PB7               PC12
//                  SMBA     PB5               PB12
//   STM32F411CE    SCL      PB6  (I2C1)       PB10 (I2C2)
//                  SDA      PB7               PB9
//                  SMBA     PB5               PB12
//   STM32F429ZI    SCL      PB8  (I2C1)       PB10 (I2C2)
//                  SDA      PB9               PB11
//   STM32F469NI    SCL      PB8  (I2C1)       PA8  (I2C3)
//                  SDA      PB9               PC9
//
// No resistor is needed: the pads' own pull-ups, some 40 kOhm at each end,
// raise a jumper of 60 pF in a microsecond, and the suite runs at 100 kHz and
// says that it skips 400. Where SCL has been held low the block lets it go a
// set-up time behind SDA, so SDA's jumper must not be the longer of the two.
//
// On the STM32F429I-DISC1 the four pads also reach data inputs of the LCD,
// whose controller stays off. On the 32F469IDISCOVERY PB8 and PB9 are the
// bus of the touch controller, with 1.5 kOhm of the board's: 400 kHz runs too,
// and letter g passes over address 0x38, which that device answers. PC9 is
// there the data line 1 of the microSD socket, which must be empty.
//
// The console is the board's own USART (docs/boards/), 115200 baud.
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/i2c_v1_suite.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/i2c.hpp"

namespace {

using namespace brio;

/// Copies of words from memory to memory on a stream of DMA2, one after
/// another: they take the memory's bus from the streams under test, and each is
/// compared before the next begins.
struct Copies {
    using Engine = DmaCopyEngine<2, 0>;
    static constexpr uint32_t words = 512;
    static inline std::array<uint32_t, words> from{};
    static inline std::array<uint32_t, words> into{};
    static inline bool running = false;
    static inline bool right = true;
    static inline uint32_t blocks = 0;

    static void begin() {
        Engine::arm(DmaPriority::very_high);
        right = true;
        blocks = 0;
        running = true;
        next();
    }
    static void next() {
        for (uint32_t i = 0; i < words; ++i) {
            from[i] = (blocks + i + 1u) * 0x9E37'79B9u;
            into[i] = 0;
        }
        right = Engine::copy(into.data(), from.data(), words) && right;
    }
    static void look() {
        if (running && !Engine::busy()) {
            right = right && into == from;
            ++blocks;
            next();
        }
    }
    static void end() {
        running = false;
        while (Engine::busy()) {   // 512 words, some microseconds
        }
        right = right && into == from && Engine::faults() == 0u;
    }
};

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4I2c;

    static constexpr uint8_t host = 1;
#if defined(STM32F446xx)
    static constexpr uint8_t client = 2;
    static constexpr I2cPins host_pins{
        .scl = Nets::near(Net::scl, PinFunction::af4),
        .sda = Nets::near(Net::sda, PinFunction::af4),
        .smba = Nets::own("alert", WireEnd::near, PinFunction::af4)};
    static constexpr I2cPins client_pins{
        .scl = Nets::far(Net::scl, PinFunction::af4),
        .sda = Nets::far(Net::sda, PinFunction::af4),
        .smba = Nets::own("alert", WireEnd::far, PinFunction::af4)};
#elif defined(STM32F411xE)
    static constexpr uint8_t client = 2;
    static constexpr I2cPins host_pins{
        .scl = Nets::near(Net::scl, PinFunction::af4),
        .sda = Nets::near(Net::sda, PinFunction::af4),
        .smba = Nets::own("alert", WireEnd::near, PinFunction::af4)};
    static constexpr I2cPins client_pins{
        .scl = Nets::far(Net::scl, PinFunction::af4),
        .sda = Nets::far(Net::sda, PinFunction::af9),
        .smba = Nets::own("alert", WireEnd::far, PinFunction::af4)};
#elif defined(STM32F429xx)
    static constexpr uint8_t client = 2;
    static constexpr I2cPins host_pins{.scl = Nets::own("clock", WireEnd::near, PinFunction::af4),
                                       .sda = Nets::own("data", WireEnd::near, PinFunction::af4)};
    static constexpr I2cPins client_pins{.scl = Nets::own("clock", WireEnd::far, PinFunction::af4),
                                         .sda = Nets::own("data", WireEnd::far, PinFunction::af4)};
#else
    static constexpr uint8_t client = 3;
    static constexpr I2cPins host_pins{.scl = Nets::near(Net::scl, PinFunction::af4),
                                       .sda = Nets::near(Net::sda, PinFunction::af4)};
    static constexpr I2cPins client_pins{.scl = Nets::far(Net::scl, PinFunction::af4),
                                         .sda = Nets::far(Net::sda, PinFunction::af4)};
    /// The panel's touch controller.
    static bool foreign(uint8_t a) { return a == 0x38u; }
#endif
    static constexpr bool internal_pull_up = true;
#if defined(STM32F469xx)
    static constexpr I2cSpeed fastest = I2cSpeed::fast_400k;
#else
    static constexpr I2cSpeed fastest = I2cSpeed::standard_100k;
#endif

    using HostTx = DmaTxEngine<1, 6, 1>;
    using HostRx = DmaRxEngine<1, 0, 1>;

    static void idle() { Copies::look(); }
    static void others(bool on) { on ? Copies::begin() : Copies::end(); }
    static bool others_right() { return Copies::right && Copies::blocks != 0u; }

    /// Reserved on the STM32F411 and the STM32F446, and on the STM32F429 and
    /// the STM32F469 the core coupled memory, which only the core's data bus
    /// reaches (RM0090 2.3.1).
    static const uint8_t* nowhere() { return reinterpret_cast<const uint8_t*>(0x1000'0000u); }
};
using Suite = I2cV1Suite<Desk>;

} // namespace

extern "C" void I2C1_EV_IRQHandler() { Suite::host_isr(); }
extern "C" void I2C1_ER_IRQHandler() { Suite::host_error_isr(); }
#if defined(STM32F469xx)
extern "C" void I2C3_EV_IRQHandler() { Suite::client_isr(); }
extern "C" void I2C3_ER_IRQHandler() { Suite::client_error_isr(); }
#else
extern "C" void I2C2_EV_IRQHandler() { Suite::client_isr(); }
extern "C" void I2C2_ER_IRQHandler() { Suite::client_error_isr(); }
#endif
extern "C" void DMA1_Stream6_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Stream0_IRQHandler() { Suite::dma_isr(); }
#if defined(STM32F411xE) || defined(STM32F429xx)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_i2c_v1 - ST's I2C, version 1, on an STM32F4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
