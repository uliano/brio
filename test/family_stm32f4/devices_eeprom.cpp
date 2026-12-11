// The 24Cxx EEPROM driver over this family's I2C host and arbiter: every
// package must compile it (instantiation only - the function below is never
// called).
//
// WHAT THIS PROVES. devices/eeprom24.hpp names no family: it fills the bus
// Request by its field names, reads the speed by its enumerator's spelling
// (util/i2c_bus.hpp's i2c_spelled_hz) and sizes its tenures from the
// Request's length type and the arbiter's timeout. Here it is formed over
// this family's host twice - the board-file form (the part, the address,
// the default speed) and a timed bus at 400 kHz with the verify option -
// and every handler is instantiated through the kernel's step(),
// and the same over the FMPI2C at 1 MHz where the part has one (its speed
// enum is FmpI2cSpeed, the spelling the same).
#include <stdint.h>

#include "stm32f4/platform.hpp"
#include "stm32f4/i2c.hpp"
#include "stm32f4/fmpi2c.hpp"
#include "devices/eeprom24.hpp"
#include "kernel/tenuto.hpp"
#include "util/i2c_bus.hpp"

using namespace brio;

using P = Stm32f4Platform<>;
constexpr I2cPins i2c1_pins{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Host = I2cHost<1, i2c1_pins>;

/// A requester: the answers land here.
template <typename Plat>
struct App : Fsm<App<Plat>, EepromDone> {
    using Base = Fsm<App<Plat>, EepromDone>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 4, Plat> queue;
    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return match(e,
            [](EepromDone) { return Base::handled(); },
            [](auto) { return Base::handled(); });
    }
};

using EepromBus = I2cBus<Host, P>;
using TimedEepromBus = I2cBus<Host, P, 2, BusPassThrough, ticks_from_ms<P>(50)>;
/// The board-file form: the part and the address, the default speed.
/// The board file's form of the device: the part and the address.
struct Device {
    using Part = Cat24c256;
    static constexpr uint8_t address = 0x50;
};
struct Fast {
    using Part = Mchp24lc256;
    static constexpr uint8_t address = 0x51;
};
using Eeprom = Eeprom24<Device, EepromBus>;
/// A timed bus at 400 kHz with the verify option, the tenures sized by
/// the timeout.
using Checked = Eeprom24<Fast, TimedEepromBus, {.speed = I2cSpeed::fast_400k, .verify = true}>;
static_assert(Eeprom::write_chunk == 64 && Checked::write_chunk >= 1);
static_assert(Eeprom::fits(32'767, 1) && !Eeprom::fits(32'767, 2));
using K = Tenuto<P, App<P>, Eeprom, Checked, EepromBus, TimedEepromBus>;

#if defined(FMPI2C1_BASE)
constexpr FmpI2cPins fmp_pins{.scl = {'C', 6, PinFunction::af4}, .sda = {'C', 7, PinFunction::af4}};
using FmpHost = FmpI2cHost<1, fmp_pins>;
using FmpEepromBus = I2cBus<FmpHost, P>;
struct FastPlusDevice {
    using Part = Mchp24fc256;
    static constexpr uint8_t address = 0x52;
};
using FastPlus = Eeprom24<FastPlusDevice, FmpEepromBus, {.speed = FmpI2cSpeed::fast_plus_1m}>;
using FK = Tenuto<P, FastPlus, FmpEepromBus>;
#endif

uint8_t eeprom_buf[16];

void devices_eeprom_verbs() {
    K::init_all();
    (void)post<Eeprom>(EepromWrite{.at = 0x0100,
                                   .from = lend<Lease::reply>(static_cast<const uint8_t*>(eeprom_buf)),
                                   .len = sizeof eeprom_buf, .reply = reply_to<App<P>, EepromDone>()});
    (void)post<Checked>(EepromRead{.at = 0x0100, .into = lend<Lease::reply>(eeprom_buf),
                                   .len = sizeof eeprom_buf, .reply = reply_to<App<P>, EepromDone>()});
    (void)K::step();
    (void)Eeprom::last_polls();
    (void)Eeprom::busy_waits();
#if defined(FMPI2C1_BASE)
    FK::init_all();
    (void)FK::step();
#endif
}
