// family_probe - the first firmware for a new STM32H5 board, and the
// carrier of the board matrix: it builds for every board type of the
// project (the "// build: boards" line below), so the matrix is proven by
// a build with no hardware, and on the bench it says what the silicon is
// against what the build believes it is.
//
// One letter, p, prints the silicon's identity - DBGMCU_IDCODE's DEV_ID
// and REV_ID, the unique ID, the flash size register, the package register
// - and judges each against the reserve's view (stm32h5/device_tables.hpp:
// the die class the header names, the package the build names), then the
// state the clock task left: the rate the board file names, the regulator's
// scale, the flash latency, the instruction cache. The LED is not driven:
// every board ends dark.
//
// Wiring: none - the console is USART1 on PA9/PA10, the WeAct MiniDebug's
// own virtual COM port, at 115200.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;
bool clock_ok = false;

const char* revision_name(uint16_t rev) {
    switch (rev) {
        case 0x1000u: return "A";
        case 0x1001u: return "Z";
        case 0x1007u: return "X";
        case 0x100Fu: return "W or 4";
        default: return "unknown";
    }
}

void tp_probe() {
    const DeviceIdcode id = DeviceIdcode::read();
    const DeviceUid uid = DeviceUid::read();
    const uint8_t pkg = package_register();
    print(serial, "  DBGMCU_IDCODE DEV_ID ", hex(id.dev_id), " REV_ID ", hex(id.rev_id), " (revision ",
          revision_name(id.rev_id), ")", crlf);
    print(serial, "  UID ", hex(uid.word[0]), "-", hex(uid.word[1]), "-", hex(uid.word[2]), crlf);
    print(serial, "  flash ", flash_size_kbytes(), " KB, package register ", pkg, " (the build names ",
          package_code(package), ")", crlf);
    print(serial, "  board ", board::type.data(), ", clock ", SysClock::hz, " Hz, VOS",
          3 - static_cast<uint8_t>(Pwr::active_scale()), ", ", FlashLatency::wait_states(), " wait states, cache ",
          Icache::enabled() ? "on" : "off", crlf);
    bench.verdict("the die class is the header's (DEV_ID)", id.dev_id == expected_dev_id);
    bench.verdict("the revision is one ES0565 knows", revision_name(id.rev_id)[0] != 'u');
    bench.verdict("the unique id is not blank", (uid.word[0] | uid.word[1] | uid.word[2]) != 0u);
    bench.verdict(board::is("h523ce") ? "the flash is the part number's E size, 512 KB"
                                      : "the flash is the part number's G size, 1024 KB",
                  flash_size_kbytes() == part_flash_kbytes);
    bench.verdict("the package register is the build's package", pkg == package_code(package));
    bench.verdict("the clock task reached the board's rate", clock_ok && Rcc::sysclk_status() == SysClock::sysclk_source);
}

void banner() {
    print(serial, crlf, "family_probe - the STM32H5 silicon against the reserve", crlf);
    bench.menu();
}

} // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }

int main() {
    clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    brio::enable_interrupts();

    bench.letter('p', "the silicon's identity against the reserve", tp_probe);

    if (serial_ok) {
        banner();
        bench.prompt();
    }
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
