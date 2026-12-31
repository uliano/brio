/*
 * sim_serial_nor.hpp
 *
 * A serial NOR flash made of RAM, on six wires: clock, select and four data
 * lines. It sits behind a simulated memory interface
 * (brio/host/sim_quadspi_v1.hpp) as the chip on a board does, and knows only
 * what the wires say: it samples a line at an edge of the clock and drives
 * one at an edge, so an interface that sends a bit too few, or reads a
 * dummy cycle early, reads wrong bytes here too.
 *
 *     brio::SimSerialNor flash{1u << 20};          // 1 MB, blank
 *     brio::SimPads::route({'P', 0}, 1, flash.clk);  // ... and the other five
 *     brio::SimBus::attach(flash);                   // its write cycles take time
 *
 * It speaks as Micron's MT25QL128ABA was measured to (docs/st/quadspi_v1.md):
 * the instruction on one line, an address of three bytes, each command with
 * the lines of its own. The commands are those a bench suite sends and no
 * more; the dummy cycles of the two reads on both edges are this model's
 * choice, no real flash's figure:
 *
 *   66h 99h        the software reset
 *   9Eh 9Fh 5Ah    the identity, and the discovery table's first eight bytes
 *   03h 0Bh        read, fast read           address 1 line, data 1
 *   3Bh 6Bh        dual, quad output read    address 1, data 2 or 4
 *   BBh EBh        dual, quad I/O read       address and data 2 or 4
 *   0Dh EDh        fast and quad I/O read on both edges of the clock
 *   06h 04h        the write enable latch set and cleared
 *   05h 70h 50h    status, flag status, its clear
 *   85h 81h        the volatile configuration register, read and written
 *   02h            page program: 256 bytes, wrapping inside the page
 *   20h            4 KB subsector erase
 *
 * As the real one: a write needs the latch, clears bits only, and leaves
 * the device busy, answering its status alone, for a time; a command cut
 * short by the select is not carried out; one it does not know is ignored.
 * Its dummy cycles are the command's default, or the number the volatile
 * configuration register holds.
 *
 * It reports as a breach (brio/host/sim_bus.hpp) a select raised for less
 * than `deselect` cycles. The rest is counted, for a test to ask.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_pads.hpp"

namespace brio {

/// What a test may set of the flash's times, in cycles of the core.
struct SimSerialNorPace {
    uint32_t program = 3'000;    ///< a page
    uint32_t erase = 20'000;     ///< a subsector
    uint32_t deselect = 1;       ///< the least time the select stays high between two commands
    uint32_t valid = 0;          ///< from the clock's edge to the data the flash drives (tCLQV)
};

class SimSerialNor {
public:
    static constexpr uint32_t page = 256;
    static constexpr uint32_t subsector = 4096;

    explicit SimSerialNor(uint32_t bytes) : memory(bytes, 0xFF) {
        clk.name = "flash C";
        ncs.name = "flash S#";
        clk.self = ncs.self = this;
        clk.moved = [](void* self) { static_cast<SimSerialNor*>(self)->clock_moved(); };
        ncs.moved = [](void* self) { static_cast<SimSerialNor*>(self)->select_moved(); };
        for (SimSignal& s : io) {
            s.name = "flash DQ";
        }
    }
    SimSerialNor(const SimSerialNor&) = delete;
    SimSerialNor& operator=(const SimSerialNor&) = delete;

    SimSignal clk, ncs;
    std::array<SimSignal, 4> io{};

    std::vector<uint8_t> memory;

    struct Counts {
        uint32_t commands = 0;    ///< carried out
        uint32_t ignored = 0;     ///< unknown, or sent while the device was busy
        uint32_t cut = 0;         ///< ended inside a byte, an address or an instruction
        uint32_t unlatched = 0;   ///< a write with no write enable before it
    };
    const Counts& counts() const { return counts_; }
    /// The last command carried out, and the address it had.
    uint8_t last_command() const { return done_code_; }
    uint32_t last_address() const { return done_address_; }

    /// Power on, blank.
    void power(const SimSerialNorPace& pace = {}) {
        pace_ = pace;
        std::fill(memory.begin(), memory.end(), 0xFF);
        counts_ = {};
        done_code_ = 0;
        done_address_ = 0;
        busy_until_ = 0;
        raised_at_ = 0;
        was_selected_ = false;
        late_due_ = SimBus::never;
        device_reset();
        release();
        stage_ = Stage::deaf;
    }

    bool writing() const { return SimBus::now() < busy_until_; }

    // ---- SimDevice: only the output's delay is an event --------------------------

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return late_due_; }
    void run() { apply_late(); }

private:
    enum class Stage : uint8_t { deaf, instruction, address, dummy, in, out };

    /// One command's shape: the address's lines (0 = none), the dummy
    /// cycles, the data's lines, which way the data goes, both edges or one.
    struct Shape {
        uint8_t code;
        uint8_t address_lines;
        uint8_t dummies;
        uint8_t data_lines;
        bool out;
        bool ddr;
        bool array;     ///< a fast read, whose dummy cycles the configuration register sets
    };
    static constexpr Shape shapes[]{
        {0x66, 0, 0, 0, false, false, false}, {0x99, 0, 0, 0, false, false, false},
        {0x9E, 0, 0, 1, true, false, false},  {0x9F, 0, 0, 1, true, false, false},
        {0x5A, 1, 8, 1, true, false, false},  {0x03, 1, 0, 1, true, false, false},
        {0x0B, 1, 8, 1, true, false, true},   {0x3B, 1, 8, 2, true, false, true},
        {0x6B, 1, 8, 4, true, false, true},   {0xBB, 2, 8, 2, true, false, true},
        {0xEB, 4, 10, 4, true, false, true},  {0x0D, 1, 6, 1, true, true, false},
        {0xED, 4, 8, 4, true, true, false},   {0x06, 0, 0, 0, false, false, false},
        {0x04, 0, 0, 0, false, false, false}, {0x05, 0, 0, 1, true, false, false},
        {0x70, 0, 0, 1, true, false, false},  {0x50, 0, 0, 0, false, false, false},
        {0x85, 0, 0, 1, true, false, false},  {0x81, 0, 0, 1, false, false, false},
        {0x02, 1, 0, 1, false, false, false}, {0x20, 1, 0, 0, false, false, false},
    };

    void device_reset() {
        latch_ = false;
        reset_enabled_ = false;
        configuration_ = 0xFB;
    }

    // ---- the wires --------------------------------------------------------------

    void select_moved() {
        if (!ncs.seen) {
            if (was_selected_ && SimBus::now() - raised_at_ < pace_.deselect) {
                SimBus::breach("flash: selected again " + std::to_string(SimBus::now() - raised_at_) +
                               " cycles after its last command, where it wants " + std::to_string(pace_.deselect));
            }
            was_selected_ = true;
            stage_ = Stage::instruction;
            bits_ = 0;
            shift_ = 0;
            shape_ = nullptr;
            address_ = 0;
            taken_.clear();
            given_ = 0;
            return;
        }
        raised_at_ = SimBus::now();
        release();
        finish();
        stage_ = Stage::deaf;
    }

    void clock_moved() {
        if (ncs.seen || stage_ == Stage::deaf) {
            return;
        }
        if (clk.seen) {
            rising();
        } else {
            falling();
        }
    }

    uint32_t sample(uint8_t lines) const {
        uint32_t v = 0;
        for (uint8_t i = lines; i-- > 0u;) {
            v = (v << 1) | (io[i].seen ? 1u : 0u);
        }
        return v;
    }

    void rising() {
        switch (stage_) {
            case Stage::instruction:
                take(1);
                if (bits_ == 8u) {
                    decode(static_cast<uint8_t>(shift_));
                }
                break;
            case Stage::address:
                take_address();
                break;
            case Stage::dummy:
                if (--waiting_ == 0u) {
                    stage_ = Stage::out;
                }
                break;
            case Stage::in:
                take(shape_->data_lines);
                if (bits_ == 8u) {
                    taken_.push_back(static_cast<uint8_t>(shift_));
                    bits_ = 0;
                }
                break;
            case Stage::out:
                if (shape_->ddr && driving_) {
                    drive();
                }
                break;
            case Stage::deaf:
                break;
        }
    }
    void falling() {
        if (stage_ == Stage::address && shape_->ddr && !fresh_) {
            take_address();
        }
        fresh_ = false;
        if (stage_ == Stage::out) {
            drive();
        }
    }

    void take(uint8_t lines) {
        shift_ = (shift_ << lines) | sample(lines);
        bits_ += lines;
    }
    void take_address() {
        take(shape_->address_lines);
        if (bits_ == 24u) {
            address_ = shift_ & 0x00FF'FFFFu;
            bits_ = 0;
            after_address();
        }
    }

    void decode(uint8_t code) {
        bits_ = 0;
        shift_ = 0;
        const auto* s = std::find_if(std::begin(shapes), std::end(shapes), [&](const Shape& x) { return x.code == code; });
        if (s == std::end(shapes) || (writing() && code != 0x05 && code != 0x70)) {
            ++counts_.ignored;
            stage_ = Stage::deaf;
            return;
        }
        shape_ = s;
        if (s->address_lines != 0u) {
            stage_ = Stage::address;
            fresh_ = true;     // the edge that ends the instruction's last cycle brings no address
            return;
        }
        after_address();
    }
    void after_address() {
        waiting_ = shape_->dummies;
        if (shape_->array && (configuration_ >> 4) != 0u && (configuration_ >> 4) != 15u) {
            waiting_ = configuration_ >> 4;
        }
        stage_ = waiting_ != 0u       ? Stage::dummy
                 : shape_->out        ? Stage::out
                 : shape_->data_lines != 0u ? Stage::in
                                      : Stage::instruction;   // nothing more is expected: bits_ counts the excess
    }

    // ---- what it drives -----------------------------------------------------------

    void drive() {
        if (!driving_) {
            driving_ = true;
            bits_ = 0;
        }
        if (bits_ == 0u) {
            shift_ = byte_out(given_++);
        }
        const uint8_t lines = shape_->data_lines;
        const uint8_t value = static_cast<uint8_t>((shift_ >> (8u - lines)) & ((1u << lines) - 1u));
        shift_ = (shift_ << lines) & 0xFFu;
        bits_ = (bits_ + lines) % 8u;
        apply_late();
        late_value_ = value;
        late_due_ = SimBus::now() + pace_.valid;
        if (pace_.valid == 0u) {
            apply_late();
        }
    }
    void apply_late() {
        if (late_due_ == SimBus::never) {
            return;
        }
        late_due_ = SimBus::never;
        const uint8_t lines = shape_->data_lines;
        if (lines == 1u) {
            SimPads::update(io[1], true, (late_value_ & 1u) != 0u);
            return;
        }
        for (uint8_t i = 0; i < lines; ++i) {
            SimPads::update(io[i], true, ((late_value_ >> i) & 1u) != 0u);
        }
    }
    void release() {
        driving_ = false;
        late_due_ = SimBus::never;
        for (SimSignal& s : io) {
            SimPads::update(s, false, false);
        }
    }

    uint8_t byte_out(uint32_t i) const {
        static constexpr uint8_t sfdp[8]{'S', 'F', 'D', 'P', 0x06, 0x01, 0x01, 0xFF};
        switch (shape_->code) {
            case 0x9E:
            case 0x9F: {
                uint8_t capacity = 0;
                while ((size_t{1} << capacity) < memory.size()) {
                    ++capacity;
                }
                const uint8_t id[4]{0x20, 0xBA, capacity, 0x10};
                return i < 4u ? id[i] : i < 20u ? static_cast<uint8_t>(0x37u * i + 0x11u) : 0u;
            }
            case 0x5A: return address_ + i < 8u ? sfdp[address_ + i] : 0xFFu;
            case 0x05: return static_cast<uint8_t>((writing() ? 0x01u : 0u) | (latch_now() ? 0x02u : 0u));
            case 0x70: return writing() ? 0x00u : 0x80u;
            case 0x85: return configuration_;
            default: return memory[(address_ + i) % memory.size()];
        }
    }
    /// The latch falls with the end of the write it allowed.
    bool latch_now() const { return latch_ && (writes_since_latch_ == 0u || writing()); }

    // ---- a command ends --------------------------------------------------------------

    void finish() {
        if (stage_ == Stage::deaf) {
            return;
        }
        const bool whole = shape_ != nullptr && stage_ != Stage::address && stage_ != Stage::dummy &&
                           (shape_->out || bits_ == 0u);
        if (!whole) {
            ++counts_.cut;
            return;
        }
        const bool writes = shape_->code == 0x02 || shape_->code == 0x20 || shape_->code == 0x81;
        if (writes && !latch_now()) {
            ++counts_.unlatched;
            return;
        }
        ++counts_.commands;
        done_code_ = shape_->code;
        done_address_ = address_;
        const bool enabled = reset_enabled_;
        reset_enabled_ = false;
        switch (shape_->code) {
            case 0x66: reset_enabled_ = true; break;
            case 0x99:
                if (enabled) {
                    device_reset();
                }
                break;
            case 0x06:
                latch_ = true;
                writes_since_latch_ = 0;
                break;
            case 0x04: latch_ = false; break;
            case 0x81:
                if (!taken_.empty()) {
                    configuration_ = taken_.front();
                }
                begin_write(10);
                break;
            case 0x02: {
                const uint32_t base = (address_ % memory.size()) & ~(page - 1u);
                for (size_t i = 0; i < taken_.size(); ++i) {
                    memory[base + ((address_ + i) & (page - 1u))] &= taken_[i];
                }
                begin_write(pace_.program);
                break;
            }
            case 0x20: {
                const uint32_t base = (address_ % memory.size()) & ~(subsector - 1u);
                std::fill_n(memory.begin() + base, subsector, 0xFF);
                begin_write(pace_.erase);
                break;
            }
            default: break;
        }
    }
    void begin_write(uint32_t cycles) {
        busy_until_ = SimBus::now() + cycles;
        ++writes_since_latch_;
    }

    SimSerialNorPace pace_{};
    Counts counts_{};
    Stage stage_ = Stage::deaf;
    const Shape* shape_ = nullptr;
    uint32_t bits_ = 0;
    uint32_t shift_ = 0;
    uint32_t address_ = 0;
    uint32_t waiting_ = 0;
    uint32_t given_ = 0;
    bool fresh_ = false;
    bool driving_ = false;
    std::vector<uint8_t> taken_{};
    uint8_t late_value_ = 0;
    uint64_t late_due_ = SimBus::never;

    bool latch_ = false;
    uint32_t writes_since_latch_ = 0;
    bool reset_enabled_ = false;
    uint8_t configuration_ = 0xFB;
    uint64_t busy_until_ = 0;
    uint64_t raised_at_ = 0;
    bool was_selected_ = false;
    uint8_t done_code_ = 0;
    uint32_t done_address_ = 0;
};

static_assert(SimDevice<SimSerialNor>);

} // namespace brio
