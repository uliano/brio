/*
 * sim_i2c_host.hpp
 *
 * An I2C host made of RAM, at the level of the request: the static surface
 * a family's `I2cHost` offers its arbiter (util/bus_master.hpp, I2cBus) with
 * no register block behind it. Its seam is the Request; what it does with
 * one is run the tenure (one START to its STOP) against whatever device
 * model sits at the address the request names. A host test uses it as the
 * bus under a device driver - devices/eeprom24.hpp over the simulated EEPROM
 * of host/sim_eeprom24.hpp, test/test_eeprom24 - with no silicon anywhere
 * (docs/host/README.md; docs/devices/eeprom24.md, "How to use it").
 *
 * The smallest use, as test/test_eeprom24 spells it: a device model put at
 * an address, the arbiter over the host, the driver over the arbiter:
 *
 *     using Host = brio::SimI2cHost<0>;
 *     using Bus = brio::I2cBus<Host, brio::HostPlatform>;
 *     brio::SimEeprom24<brio::Cat24c256> part;
 *     Host::attach(0x50, part);
 *
 * Contexts: a single-threaded test, which is also the program's interrupt
 * glue when it wants to be. Under the `immediate` completion style (the
 * default) every request completes inside start(), which answers true, and
 * the arbiter sends the reply itself; under `deferred` a request is held,
 * start() answers false, and the test calls finish() - the host's interrupt
 * handler - and posts the TransferDone it returns. Nothing waits. Storage: a
 * request's buffers are read and written during the call that performs the
 * tenure (start() or finish()) and not after; an attached model is held by
 * reference and must outlive the bus.
 *
 * Why the request, and not the register block host/sim_dw_apb_i2c.hpp
 * models. That chip proves one driver of the silicon knows no chip, so it
 * has to be the chip. This file proves nothing about a driver of the
 * silicon: it is the world on the other side of a bus, so that a device
 * driver can be judged against a device made of RAM (docs/design/
 * simulation.md places it: a device the program reaches through its own
 * driver).
 *
 * What it models. The tenure shapes of the I2C Request (util/i2c_bus.hpp):
 * a write (the address with the write bit, then `tx`), a read (the address
 * with the read bit, then `rx`), a write then a read behind a repeated
 * START, and the empty request, an address probe; an address no device
 * acknowledges (i2c_nack_addr), a written byte a device refuses
 * (i2c_nack_data), each ending the tenure with a STOP; the read's last byte
 * not acknowledged by the host, as every host ends a read; the refusals
 * every host answers from start() with nothing on the wire - an address
 * outside 0x08..0x77 and `dma` on a host with no engines (i2c_rejected), a
 * line held low (i2c_line_held); and FAULTS a test injects into a coming
 * tenure: the tenure cut after a number of written bytes with any code, the
 * device seeing no STOP (a cut write, an arbitration lost, a bus error), or
 * a tenure that never answers under the deferred style (the arbiter's
 * timeout then recovers it).
 *
 * What it does not model: the wire itself. No stretching, no bit, no rise
 * time; under the deferred style a tenure's nine bit times a byte at its
 * speed are spent on the platform's clock before finish() may run it
 * (ready()), and under the immediate style no time passes at all. A test
 * that wants the wire wants silicon.
 */

#pragma once

#include <stdint.h>
#include <stddef.h>

#include <concepts>
#include <type_traits>

#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "host/platform.hpp"
#include "kernel/platform.hpp"
#include "util/i2c_bus.hpp"

namespace brio {

/**
 * The speed under a name of this sim's own, with the enumerators every
 * family spells (util/i2c_bus.hpp's i2c_spelled_hz() reads them): not
 * `I2cSpeed`, because the namespace is flat and a family's compile fixture
 * or the host's DW_apb_i2c may want its own beside this header.
 */
enum class SimI2cSpeed : uint8_t { standard_100k = 0, fast_400k = 1, fast_plus_1m = 2 };

/// Which completion style the host gives a request. See SimI2cHost::completion().
enum class SimI2cCompletion : uint8_t {
    immediate,   ///< every tenure completes inside start(): start() answers true
    deferred,    ///< a tenure is HELD: start() answers false, finish() runs it
};

/**
 * What sits at an address: the acts of a tenure as six verbs. The host calls
 * start() at the START and at a repeated START, address() with the address
 * byte (`addr` the 7-bit address, `read` its R/W bit), write() per byte
 * written, read() per byte read (`more`: the host acknowledges it, another
 * follows), and stop() at the STOP - or abort() instead when the tenure was
 * cut with no STOP (a fault). address() and write() answer the device's
 * acknowledge.
 */
template <typename M>
concept SimI2cDeviceModel = requires(M& m, uint8_t a, bool b) {
    { m.start() };
    { m.address(a, b) } -> std::same_as<bool>;
    { m.write(a) } -> std::same_as<bool>;
    { m.read(b) } -> std::same_as<uint8_t>;
    { m.stop() };
    { m.abort() };
};

/**
 * The host itself: a type and never an object, as a family's is. `n` is the
 * instance (two instances, two device tables, two sets of counters); `dma`
 * whether it has engines to take a Request naming I2cEngine::dma (false
 * answers such a request i2c_rejected, as an engineless family host does);
 * `Len` the type of the Request's two lengths (a byte on every family
 * today; a wider one to judge a driver's arithmetic for the sixteen-bit
 * lengths the I2C contract may take); `Plat` the clock a deferred tenure's
 * wire time is spent on.
 */
template <uint8_t n, bool dma = true, typename Len = uint8_t, Platform Plat = HostPlatform>
class SimI2cHost {
public:
    SimI2cHost() = delete;

    static constexpr uint8_t number = n;
    static constexpr bool has_dma = dma;
    /// How many device models one bus holds.
    static constexpr uint8_t device_slots = 4;

    /// The transaction descriptor, field for field and in the order every
    /// family's I2cHost declares it (util/i2c_bus.hpp), so a driver written
    /// over one of those compiles over this one.
    struct Request {
        uint8_t addr;
        Borrowed<const uint8_t, Lease::reply> tx;
        Len tx_len;
        Borrowed<uint8_t, Lease::reply> rx;
        Len rx_len;
        ReplyTo<I2cDone> reply;
        SimI2cSpeed speed = SimI2cSpeed::standard_100k;
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);

    // ---- what is on the bus -----------------------------------------------

    /**
     * Put `model` at the 7-bit address `addr`, answering every address `a`
     * with (a & mask) == addr - a mask below 0x7F gives a part that answers
     * several addresses (the memory address bits a 24C16 carries in its
     * device address). False when the table is full. Held by reference.
     */
    template <SimI2cDeviceModel Model>
    static bool attach(uint8_t addr, Model& model, uint8_t mask = 0x7F) {
        for (uint8_t i = 0; i < device_slots; ++i) {
            if (devices_[i].object == nullptr) {
                Device& d = devices_[i];
                d.addr = addr;
                d.mask = mask;
                d.object = static_cast<void*>(&model);
                d.start = [](void* o) { static_cast<Model*>(o)->start(); };
                d.address = [](void* o, uint8_t a, bool r) { return static_cast<Model*>(o)->address(a, r); };
                d.write = [](void* o, uint8_t b) { return static_cast<Model*>(o)->write(b); };
                d.read = [](void* o, bool more) { return static_cast<Model*>(o)->read(more); };
                d.stop = [](void* o) { static_cast<Model*>(o)->stop(); };
                d.abort = [](void* o) { static_cast<Model*>(o)->abort(); };
                return true;
            }
        }
        return false;
    }

    static void detach_all() {
        for (uint8_t i = 0; i < device_slots; ++i) {
            devices_[i] = Device{};
        }
    }

    // ---- the faults a test stages ---------------------------------------------

    /// SDA held low (or not): every start() answers i2c_line_held at once,
    /// nothing on the wire, until released.
    static void hold_line(bool held) { line_held_ = held; }

    /**
     * Cut the tenure `skip` tenures from now (0: the next one) after
     * `after_bytes` written bytes have been acknowledged, ending it with
     * `code` and no STOP: the device sees abort(). `after_bytes` 0 cuts it
     * in its address byte, whatever the device would have answered;
     * `after_bytes` past the tenure's own bytes cuts it at its end, before
     * the STOP. One fault is staged at a time; a new one replaces it.
     */
    static void cut(uint8_t code, uint16_t skip = 0, uint16_t after_bytes = 0) {
        fault_ = Fault{true, false, false, code, static_cast<uint32_t>(tenures_ + skip), after_bytes};
    }

    /// The same, counting only the tenures that write bytes (a `tx` of one
    /// byte or more): `skip` such tenures from now, the empty probes and the
    /// reads between them not counted - what a test of a driver that polls
    /// between its writes can name.
    static void cut_write(uint8_t code, uint16_t skip = 0, uint16_t after_bytes = 0) {
        fault_ = Fault{true, false, true, code, static_cast<uint32_t>(writes_ + skip), after_bytes};
    }

    /// The tenure `skip` tenures from now never answers (deferred style
    /// only): start() answers false, and finish() does nothing for it - the
    /// timed arbiter's recover() is what ends it.
    static void stall(uint16_t skip = 0) {
        fault_ = Fault{true, true, false, 0, static_cast<uint32_t>(tenures_ + skip), 0};
    }

    static void clear_fault() { fault_ = Fault{}; }

    // ---- the engine ----------------------------------------------------------

    /**
     * Run the tenure, hold it, or refuse it. A refusal (an address outside
     * the range, `dma` with no engines, a held line) answers true at once
     * with its code in status(), nothing on the wire and no tenure counted.
     * Otherwise the immediate style performs the tenure here and answers
     * true; the deferred style holds it and answers false.
     */
    static bool start(const Request& r) {
        if (!i2c_address_in_range(r.addr) || (r.engine == I2cEngine::dma && !dma)) {
            ++refused_;
            status_ = i2c_rejected;
            return true;
        }
        if (line_held_) {
            ++refused_;
            status_ = i2c_line_held;
            return true;
        }
        if (completion_ == SimI2cCompletion::deferred) {
            held_ = r;
            has_held_ = true;
            held_at_ = Plat::now();
            held_ticks_ = wire_ticks(r);
            const uint32_t k = tenures_++;
            held_write_ = writes_;
            if (r.tx_len > 0) {
                ++writes_;
            }
            stalled_ = fault_.armed && fault_.stall && fault_.at == k;
            if (stalled_) {
                fault_ = Fault{};
            }
            return false;
        }
        const uint32_t w = writes_;
        if (r.tx_len > 0) {
            ++writes_;
        }
        perform(r, tenures_++, w);
        return true;
    }

    /// The last completion's code: what the arbiter reads after a start()
    /// that answered true, and what finish() hands back.
    static uint8_t status() { return status_; }

    static bool pending() { return has_held_; }
    /// A held tenure finish() would perform: pending and not stalled - when
    /// a test's glue calls finish() and posts the TransferDone.
    /// Under the deferred style a held tenure becomes ready only once its
    /// wire time has passed on `Plat`'s clock: nine bit times a byte at the
    /// request's speed (util/i2c_bus.hpp's i2c_spelled_hz()), a START and a
    /// STOP, rounded to the nearest tick - so a tenure longer than a timed
    /// arbiter's timeout is recovered before it is ready, as on a wire.
    static bool ready() {
        return has_held_ && !stalled_ && Plat::now() - held_at_ >= held_ticks_;
    }

    /// The ticks of `Plat` one tenure of `r` spends on the wire.
    static uint32_t wire_ticks(const Request& r) {
        const uint32_t bytes = 1u + r.tx_len + (r.rx_len > 0 ? 1u + r.rx_len : 0u);
        const uint64_t bits = static_cast<uint64_t>(bytes) * 9u + 2u;
        const uint64_t hz = i2c_spelled_hz(r.speed);
        return static_cast<uint32_t>((bits * Plat::ticks_per_second + hz / 2u) / hz);
    }

    /// Perform the held tenure and answer the status the program's glue
    /// would put in a TransferDone. A stalled tenure is not performed and
    /// stays held; nothing held, the last status unchanged.
    static uint8_t finish() {
        if (has_held_ && !stalled_) {
            has_held_ = false;
            perform(held_, tenures_ - 1u, held_write_);
        }
        return status_;
    }

    /// The timed arbiter's verb: drop whatever is held, a stalled tenure
    /// included, its device seeing no STOP.
    static void recover() {
        if (has_held_) {
            if (Device* d = find(held_.addr)) {
                d->abort(d->object);
            }
        }
        has_held_ = false;
        stalled_ = false;
        ++recovered_;
    }

    static SimI2cCompletion completion() { return completion_; }
    static void completion(SimI2cCompletion c) { completion_ = c; }

    // ---- what a test reads ------------------------------------------------

    /// Tenures begun (refusals excluded), empty probes included.
    static uint32_t tenures() { return tenures_; }
    static uint32_t probes() { return probes_; }
    static uint32_t bytes_written() { return bytes_written_; }
    static uint32_t bytes_read() { return bytes_read_; }
    static uint32_t refused() { return refused_; }
    static uint32_t recovered() { return recovered_; }
    /// The speed of the last tenure performed.
    static SimI2cSpeed last_speed() { return last_speed_; }

    /// Everything back to power-on: no device, no fault, nothing counted.
    static void reset() {
        detach_all();
        fault_ = Fault{};
        line_held_ = false;
        has_held_ = false;
        stalled_ = false;
        completion_ = SimI2cCompletion::immediate;
        status_ = i2c_ok;
        tenures_ = writes_ = probes_ = bytes_written_ = bytes_read_ = refused_ = recovered_ = 0;
        held_write_ = 0;
        last_speed_ = SimI2cSpeed::standard_100k;
    }

private:
    struct Device {
        uint8_t addr = 0;
        uint8_t mask = 0x7F;
        void* object = nullptr;
        void (*start)(void*) = nullptr;
        bool (*address)(void*, uint8_t, bool) = nullptr;
        bool (*write)(void*, uint8_t) = nullptr;
        uint8_t (*read)(void*, bool) = nullptr;
        void (*stop)(void*) = nullptr;
        void (*abort)(void*) = nullptr;
    };

    struct Fault {
        bool armed = false;
        bool stall = false;
        bool on_write = false;   ///< `at` counts the tenures that write bytes
        uint8_t code = i2c_ok;
        uint32_t at = 0;
        uint16_t after = 0;
    };

    static Device* find(uint8_t a) {
        for (uint8_t i = 0; i < device_slots; ++i) {
            Device& d = devices_[i];
            if (d.object != nullptr && (a & d.mask) == d.addr) {
                return &d;
            }
        }
        return nullptr;
    }

    /// One whole tenure, numbered `k` among all and `w` among the writing ones.
    static void perform(const Request& r, uint32_t k, uint32_t w) {
        last_speed_ = r.speed;
        const bool cut_here = fault_.armed && !fault_.stall &&
                              (fault_.on_write ? (r.tx_len > 0 && fault_.at == w) : fault_.at == k);
        const uint16_t cut_after = cut_here ? fault_.after : 0;
        const uint8_t cut_code = cut_here ? fault_.code : i2c_ok;
        if (cut_here) {
            fault_ = Fault{};
        }
        Device* d = find(r.addr);
        if (r.tx_len == 0 && r.rx_len == 0) {
            ++probes_;
        }
        if (d != nullptr) {
            d->start(d->object);
        }
        if (cut_here && cut_after == 0) {
            cut_off(d, cut_code);   // cut in the address byte itself
            return;
        }
        // The write half, or the probe: the address with the write bit.
        if (r.tx_len > 0 || r.rx_len == 0) {
            if (d == nullptr || !d->address(d->object, r.addr, false)) {
                end(d, i2c_nack_addr);
                return;
            }
            const uint8_t* tx = r.tx.get();
            for (uint32_t i = 0; i < r.tx_len; ++i) {
                if (cut_here && i == static_cast<uint32_t>(cut_after)) {
                    cut_off(d, cut_code);
                    return;
                }
                ++bytes_written_;
                if (!d->write(d->object, tx[i])) {
                    end(d, i2c_nack_data);
                    return;
                }
            }
            if (cut_here && cut_after >= r.tx_len && r.rx_len == 0) {
                cut_off(d, cut_code);
                return;
            }
        }
        // The read half, behind a repeated START when a write came first.
        if (r.rx_len > 0) {
            if (r.tx_len > 0 && d != nullptr) {
                d->start(d->object);
            }
            if (d == nullptr || !d->address(d->object, r.addr, true)) {
                end(d, i2c_nack_addr);
                return;
            }
            uint8_t* rx = r.rx.get();
            for (uint32_t i = 0; i < r.rx_len; ++i) {
                rx[i] = d->read(d->object, i + 1u < r.rx_len);
                ++bytes_read_;
            }
            if (cut_here) {
                cut_off(d, cut_code);
                return;
            }
        }
        end(d, i2c_ok);
    }

    static void end(Device* d, uint8_t code) {
        if (d != nullptr) {
            d->stop(d->object);
        }
        status_ = code;
    }

    static void cut_off(Device* d, uint8_t code) {
        if (d != nullptr) {
            d->abort(d->object);
        }
        status_ = code;
    }

    static inline Device devices_[device_slots]{};
    static inline Fault fault_{};
    static inline bool line_held_ = false;
    static inline Request held_{};
    static inline bool has_held_ = false;
    static inline uint32_t held_at_ = 0;
    static inline uint32_t held_ticks_ = 0;
    static inline bool stalled_ = false;
    static inline SimI2cCompletion completion_ = SimI2cCompletion::immediate;
    static inline uint8_t status_ = i2c_ok;
    static inline uint32_t tenures_ = 0;
    static inline uint32_t writes_ = 0;
    static inline uint32_t held_write_ = 0;
    static inline uint32_t probes_ = 0;
    static inline uint32_t bytes_written_ = 0;
    static inline uint32_t bytes_read_ = 0;
    static inline uint32_t refused_ = 0;
    static inline uint32_t recovered_ = 0;
    static inline SimI2cSpeed last_speed_ = SimI2cSpeed::standard_100k;
};

}   // namespace brio
