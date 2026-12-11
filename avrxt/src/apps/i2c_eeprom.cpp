// i2c_eeprom - the bring-up check of the 64-pin board's I2C EEPROM, a
// CAT24C256 (32 KB, 64-byte pages, two address bytes) on TWI1's default
// route, PF2 (SDA) and PF3 (SCL), with the board's own pull-ups. Its
// address comes from the board file (board.hpp), its size and page from the
// part's traits type the board file names (devices/eeprom24_parts.hpp). The
// requests are raw I2C ones on purpose, through the arbiter and not through
// the EEPROM driver of devices/eeprom24.hpp: this check proves the wire and
// the part with nothing of the driver in the way.
//
// One pass at boot, through the I2cBus arbiter like any client:
//   1. a scan of 0x08..0x77 (an empty request per address), every ACK
//      printed; the EEPROM must answer at the board's address
//      (board::I2cEeprom::address), and a pass where it does not FAILS;
//   2. 16 bytes read at the last page's first byte (0x7FC0), the "before";
//   3. their complement written there as one page write, so every run
//      changes every cell it checks and a stale read cannot pass;
//   4. ACK polling (an empty request repeated) until the internal write
//      cycle ends, the polls counted;
//   5. the 16 bytes read back at 100 kHz and again at 400 kHz, each
//      compared with what was written.
// Every step prints its status; "EEPROM OK" or "EEPROM FAIL" closes the
// pass. The board's RESET (PF6) runs it again. Console @ 460800 on USART2
// ALT1 (PF4/PF5), output only.

// build: boards = db64
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>
#include <variant>

#include "avrxt/clock.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"

#include "board.hpp"

using P = brio::AvrPlatform;
using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using Serial = brio::Uart<2, brio::Route::alt1>;
constexpr Serial serial;

// The board's standard I2C bus and the EEPROM on it (board.hpp): TWI1 on
// its default route, PF2 SDA / PF3 SCL; the vector bound below is TWI1's.
static_assert(board::i2c_bus && board::i2c_eeprom, "i2c_eeprom needs the board's EEPROM");
static_assert(board::i2c_twi == 1, "i2c_eeprom binds TWI1's vector");
using I2cHw = brio::I2cHost<board::i2c_twi, board::i2c_route>;
using I2c = brio::I2cBus<I2cHw, P>;

struct Kick {};

// The last page's first byte (0x7FC0 on the CAT24C256), and a span inside
// that page: a page write that crosses its end wraps to the page's start.
using Part = board::I2cEeprom::Part;
constexpr uint16_t cell = static_cast<uint16_t>(Part::bytes - Part::page);
constexpr uint8_t span = 16;
static_assert(Part::address_bytes == 2 && Part::bytes <= 0x10000u && span <= Part::page,
              "two address bytes, and the span inside one page");
constexpr uint16_t poll_limit = 2000;

uint8_t tx[2 + span];
uint8_t before[span];
uint8_t back[span];
uint8_t want[span];

struct Checker : brio::Fsm<Checker, Kick, brio::I2cDone> {
    static inline brio::EventQueue<Event, 2, P> queue;
    static inline brio::TimeEvent<P, Checker, Kick> once{Kick{}};

    static inline uint8_t addr = 0x08;
    static inline uint8_t eeprom = 0;
    static inline uint8_t found = 0;
    static inline uint16_t polls = 0;
    static inline bool ok = true;

    static void init() { start(&idle); }

    static Status idle(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](Kick) {
                addr = 0x08;
                eeprom = 0;
                found = 0;
                ok = true;
                brio::print(serial, brio::crlf, "scan TWI1 (PF2/PF3), 100 kHz:");
                return transition(&scanning);
            },
            [](auto) { return unhandled(); });
    }

    static Status scanning(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                probe(addr, brio::I2cSpeed::standard_100k);
                return handled();
            },
            [](brio::I2cDone d) {
                if (d.status == brio::i2c_ok) {
                    ++found;
                    brio::print(serial, " ", brio::hex(addr));
                    if (addr == board::I2cEeprom::address) {
                        eeprom = addr;
                    }
                } else if (d.status != brio::i2c_nack_addr) {
                    brio::print(serial, " [", brio::hex(addr), " status=", d.status, "]");
                }
                if (addr < 0x77) {
                    probe(++addr, brio::I2cSpeed::standard_100k);
                    return handled();
                }
                brio::print(serial, found == 0 ? " no device answered" : "", brio::crlf);
                if (eeprom == 0) {
                    brio::print(serial, "nothing at the board's EEPROM address ",
                                brio::hex(board::I2cEeprom::address), ": EEPROM FAIL",
                                brio::crlf);
                    return transition(&idle);
                }
                brio::print(serial, "EEPROM at ", brio::hex(eeprom), brio::crlf);
                return transition(&reading_before);
            },
            [](Kick) { return handled(); },
            [](auto) { return unhandled(); });
    }

    static Status reading_before(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                read_at(before, brio::I2cSpeed::standard_100k);
                return handled();
            },
            [](brio::I2cDone d) {
                brio::print(serial, "read ", brio::hex(cell), " (before): status=", d.status, " ");
                dump(before);
                if (d.status != brio::i2c_ok) {
                    return fail("the read before the write");
                }
                tx[0] = static_cast<uint8_t>(cell >> 8);
                tx[1] = static_cast<uint8_t>(cell & 0xFFu);
                for (uint8_t i = 0; i < span; ++i) {
                    want[i] = static_cast<uint8_t>(~before[i]);
                    tx[2 + i] = want[i];
                }
                return transition(&writing);
            },
            [](Kick) { return handled(); },
            [](auto) { return unhandled(); });
    }

    static Status writing(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                brio::post<I2c>(I2cHw::Request{
                    eeprom, brio::lend<brio::Lease::reply>(tx), static_cast<uint8_t>(2 + span), {}, 0,
                    brio::reply_to<Checker, brio::I2cDone>(), brio::I2cSpeed::standard_100k});
                return handled();
            },
            [](brio::I2cDone d) {
                brio::print(serial, "page write of the complement: status=", d.status, brio::crlf);
                if (d.status != brio::i2c_ok) {
                    return fail("the page write");
                }
                polls = 0;
                return transition(&polling);
            },
            [](Kick) { return handled(); },
            [](auto) { return unhandled(); });
    }

    static Status polling(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                probe(eeprom, brio::I2cSpeed::standard_100k);
                return handled();
            },
            [](brio::I2cDone d) {
                ++polls;
                if (d.status == brio::i2c_ok) {
                    brio::print(serial, "write cycle over after ", polls, " ACK polls", brio::crlf);
                    return transition(&reading_slow);
                }
                if (d.status != brio::i2c_nack_addr || polls >= poll_limit) {
                    brio::print(serial, "ACK polling: status=", d.status, " after ", polls, brio::crlf);
                    return fail("the write cycle never ended");
                }
                probe(eeprom, brio::I2cSpeed::standard_100k);
                return handled();
            },
            [](Kick) { return handled(); },
            [](auto) { return unhandled(); });
    }

    static Status reading_slow(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                read_at(back, brio::I2cSpeed::standard_100k);
                return handled();
            },
            [](brio::I2cDone d) {
                if (!judge(d, "100 kHz")) {
                    return fail("the read-back at 100 kHz");
                }
                return transition(&reading_fast);
            },
            [](Kick) { return handled(); },
            [](auto) { return unhandled(); });
    }

    static Status reading_fast(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                read_at(back, brio::I2cSpeed::fast_400k);
                return handled();
            },
            [](brio::I2cDone d) {
                if (!judge(d, "400 kHz")) {
                    return fail("the read-back at 400 kHz");
                }
                brio::print(serial, "EEPROM OK", brio::crlf);
                return transition(&idle);
            },
            [](Kick) { return handled(); },
            [](auto) { return unhandled(); });
    }

private:
    static void probe(uint8_t a, brio::I2cSpeed s) {
        brio::post<I2c>(I2cHw::Request{a, {}, 0, {}, 0,
                                       brio::reply_to<Checker, brio::I2cDone>(), s});
    }

    static void read_at(uint8_t* into, brio::I2cSpeed s) {
        tx[0] = static_cast<uint8_t>(cell >> 8);
        tx[1] = static_cast<uint8_t>(cell & 0xFFu);
        for (uint8_t i = 0; i < span; ++i) {
            into[i] = 0;
        }
        brio::post<I2c>(I2cHw::Request{eeprom, brio::lend<brio::Lease::reply>(tx), 2,
                                       brio::lend<brio::Lease::reply>(into), span,
                                       brio::reply_to<Checker, brio::I2cDone>(), s});
    }

    static void dump(const uint8_t* b) {
        for (uint8_t i = 0; i < span; ++i) {
            brio::print(serial, " ", brio::hex(b[i]));
        }
        brio::print(serial, brio::crlf);
    }

    static bool judge(const brio::I2cDone& d, const char* speed) {
        uint8_t wrong = 0;
        for (uint8_t i = 0; i < span; ++i) {
            if (back[i] != want[i]) {
                ++wrong;
            }
        }
        brio::print(serial, "read back at ", speed, ": status=", d.status, ", ", wrong,
                    " of ", span, " bytes wrong:");
        dump(back);
        return d.status == brio::i2c_ok && wrong == 0;
    }

    static Status fail(const char* what) {
        brio::print(serial, "EEPROM FAIL: ", what, brio::crlf);
        return transition(&idle);
    }
};

}  // namespace

ISR(TWI1_TWIM_vect) {
    if (I2cHw::isr()) {
        brio::post<I2c>(brio::TransferDone{I2cHw::status()});
    }
}
ISR(USART2_RXC_vect) { (void)Serial::rxc(); }   // output only
ISR(USART2_DRE_vect) { Serial::dre(); }
ISR(RTC_PIT_vect) { brio::Ticker::pit(); }

int main() {
    SysClock::init();
    Serial::init(clock, 460800);
    I2cHw::init(clock);
    brio::Ticker::init();
    sei();

    brio::print(serial, brio::crlf, "i2c_eeprom: the CAT24C256 on TWI1 (PF2 SDA, PF3 SCL)",
                brio::crlf);
    Checker::once.arm(brio::ticks_from_ms<P>(200));

    brio::Tenuto<P, Checker, I2c>::run();
}
