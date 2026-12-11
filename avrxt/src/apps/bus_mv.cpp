// bus_mv - a bench voltmeter for the board's own I2C bus: this board
// measures, with its own ADC, what the desk has no meter for. VDD and
// VDDIO2 come free through the internal dividers; the two bus lines are
// read on the very pads that carry them, the board's standard I2C pins
// (board.hpp's i2c_twi and i2c_route: TWI1's default route, PF2 = SDA and
// PF3 = SCL, which are also the ADC's AIN18 and AIN19). Nothing to wire:
// whatever sits on the board's bus - its own pull-ups, a peer wired to
// it, a device - is what the lines show. A board whose bus pads are no ADC
// input does not compile.
//
// Each sweep reads the two lines' digital state first (the pads' input
// buffers on, as at reset), then VDD/10 and VDDIO2/10 against the 2.048 V
// internal reference (so the rails are absolute), then re-references the
// ADC to VDD and reads the two lines (so they are reported both in mV
// and as a fraction of the rail the pins compare against). Selecting a
// pad as an analog input switches its digital input buffer off, so the
// sweep switches both back on at its end. The board runs no TWI here: it
// only listens. A sweep runs twice a second, forever: poke the wires and
// watch.
//
// Console: USART2 ALT1 (PF4/PF5) 460800. Any key prints nothing new -
// the loop is the interface.

// build: boards = db48,db64
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include "avrxt/adc.hpp"
#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "util/analog.hpp"
#include "util/print.hpp"

#include "board.hpp"

using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
constexpr SysClock clock;

using Serial = brio::Uart<2, brio::Route::alt1>;
constexpr Serial serial;

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }

namespace {

using namespace brio;

using Meter = Adc<0>;

/// The board's standard I2C pins, from its route.
static_assert(board::i2c_bus, "bus_mv reads the board's standard I2C bus; this board states none");
constexpr TwiPin sda_pin = twi_pin(board::i2c_twi, board::i2c_route, TwiSignal::sda);
constexpr TwiPin scl_pin = twi_pin(board::i2c_twi, board::i2c_route, TwiSignal::scl);
static_assert(sda_pin && scl_pin, "this package does not bond the board's I2C route");
using Sda = Pin<sda_pin.port, sda_pin.pin>;
using Scl = Pin<scl_pin.port, scl_pin.pin>;
// AnalogIn's own static_assert refuses a pad that is no ADC input.
using SdaIn = AnalogIn<Sda>;
using SclIn = AnalogIn<Scl>;

constexpr AdcConfig against_2048{.reference = Ref::v2048, .accumulate = 16};
constexpr AdcConfig against_vdd{.reference = Ref::vdd, .accumulate = 16};

/// One settled reading of whatever is selected: a throw-away conversion
/// first (errata 2.3.2 hygiene after a mux change), then the kept one.
uint16_t settled() {
    (void)Meter::read();
    return Meter::read();
}

} // namespace

int main() {
    SysClock::init();
    Serial::init(clock, 460800);
    sei();
    auto board = board_id();
    if (board.empty()) board = "?";
    print(serial, crlf, "bus_mv - bench voltmeter (board ", board, ", SDA = P",
          sda_pin.port, sda_pin.pin, ", SCL = P", scl_pin.port, scl_pin.pin, ")", crlf);

    for (;;) {
        // The lines' logic levels, while the input buffers are on.
        const uint8_t sda_level = Sda::read() ? 1 : 0;
        const uint8_t scl_level = Scl::read() ? 1 : 0;

        // The rails, absolute: dividers against the 2.048 V reference.
        Meter::reconfigure(clock, against_2048);
        Meter::select(AdcInput::vdd_div10);
        const uint32_t vdd_mv = 10u * adc_mv(settled(), Meter::result_steps(), 2048);
        Meter::select(AdcInput::vddio2_div10);
        const uint32_t vddio2_mv = 10u * adc_mv(settled(), Meter::result_steps(), 2048);

        // The lines, against the rail the digital pins compare with.
        Meter::reconfigure(clock, against_vdd);
        Meter::select(SdaIn{});
        const uint32_t sda_counts = settled();
        Meter::select(SclIn{});
        const uint32_t scl_counts = settled();
        const uint32_t steps = Meter::result_steps();
        const uint32_t sda_mv = sda_counts * vdd_mv / steps;
        const uint32_t scl_mv = scl_counts * vdd_mv / steps;
        // select() switched the buffers off; the next sweep reads levels.
        Sda::input_enable(true);
        Scl::input_enable(true);

        print(serial, "VDD ", vdd_mv, " mV | VDDIO2 ", vddio2_mv,
              " mV | SDA ", sda_mv, " mV (", sda_counts * 100 / steps,
              "% of VDD) level ", sda_level, " | SCL ", scl_mv, " mV (",
              scl_counts * 100 / steps, "%) level ", scl_level, crlf);
        delay_us(clock, 500'000);
    }
}
