// mcu: ch32v006k8 ch32v006e8 ch32v006f8 ch32v003f4 ch32v003a4 ch32v003j4
// (the packages that bond I2C1's default pads alone, as the family's i2c.cpp
// names them)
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
// and every handler is instantiated through the kernel's step().
#include <stdint.h>

#include "ch32v00x/platform.hpp"
#include "ch32v00x/i2c.hpp"
#include "devices/eeprom24.hpp"
#include "kernel/tenuto.hpp"
#include "util/i2c_bus.hpp"

using namespace brio;

using P = Ch32v00xPlatform<>;
using Host = I2cHost<1>;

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

// A host on a wire shared with another host needs the arbiter's timeout
// (util/i2c_bus.hpp's OnSharedWire): with one it compiles
// (neg/i2c_shared_wire_without_timeout.cpp is the refusal without).
static_assert(!bus_needs_timeout<Host>() && bus_needs_timeout<OnSharedWire<Host>>());
using SharedBus = I2cBus<OnSharedWire<Host>, P, 2, BusPassThrough, ticks_from_ms<P>(50)>;
void shared_bus_surface() { SharedBus::init(); }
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
}
