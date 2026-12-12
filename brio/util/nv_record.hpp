/*
 * nv_record.hpp
 *
 * A typed value that survives a power cycle: the byte-granular
 * nonvolatile store as a concept, and one record layout over it. A
 * record is one typed value at a fixed offset, checked by its version
 * byte and its CRC when loaded, updated in place with no second
 * committed copy, each store touching only the bytes that changed. An
 * update cut short (a refusal, a time-out, a power loss) leaves the
 * previous record, the new one, or a record load() reports as "no value",
 * as an erased store and one written by an older layout are - and a
 * value no store wrote only where a torn payload's CRC-16 matches by
 * chance (below); a value cleared or overwritten does not come back. Two
 * orders make that so: a record is made valid last (its magic byte is
 * written after every other byte of the store has landed) and made
 * invalid first (a store over anything but a valid record of its own
 * version, and clear(), erase the magic before anything else) - store()'s
 * comment has the sequences. The orders are this type's: the writer
 * active object below writes the bytes it is given in address order, the
 * magic first, so a record handed to it as one image has none of them
 * (build()'s comment).
 *
 * The smallest use names the value's type, a store and an offset, then
 * loads and stores it:
 *
 *     struct Settings { uint16_t rate; uint8_t mode; uint8_t flags; };
 *     using SettingsRecord = brio::NvRecord<Settings, brio::EepromStore, 16>;
 *
 *     if (const std::optional<Settings> s = SettingsRecord::load()) { ... }
 *     SettingsRecord::store(Settings{9600, 1, 0});   // 0 bytes if unchanged
 *
 * EepromStore is the AVR's EEPROM as a store (avrxt/nvm.hpp); the host
 * suite runs the same record over an array (test/test_nv_record).
 *
 * Who calls what, and from where. NvRecord is a set of synchronous
 * static functions with no state of its own and no critical section.
 * load() and valid() only read. store() and clear() wait: before each
 * read of the store, before each operation and after the last one they
 * poll the store's bounded wait_ready(), so no read meets an operation
 * in flight and the call returns once the last operation is over, the
 * store refused one, or a bounded wait gave up. The wait is one
 * operation per differing byte on a byte store and one per write unit
 * touched on a store that takes a run, the magic's own operation added
 * when it changes (below); on the AVR EA the eight-byte panic record
 * onto an erased or cleared slot is two operations on the run path - the
 * seven bytes after the magic, then the magic; one such operation of a
 * page is 2.73 ms there - where the byte path takes eight
 * (docs/design/nv-journal.md, "The EEPROM spelling's store: a byte, and
 * a run where the silicon writes one"). A caller that must not wait that
 * long uses the writer active object instead (util/nv_writer.hpp), which
 * starts one operation per dispatch and waits for nothing - and writes in
 * address order, so a record goes to it as the requests store()'s comment
 * orders (util/nv_writer.hpp's NvWrite). The value passed to store() is
 * copied into a local image before the first write; the caller's object
 * is not kept.
 *
 * Why a concept and not a driver call: the store is the only
 * target-specific thing here (on silicon with EEPROM it is the EEPROM
 * behind that target's nvm driver; on the host it is an array), while
 * the layout, the validity rule and the write policy are pure logic and
 * are tested on the host. util/ never includes a target. (A concept is
 * a compiler-checked list of what a type must provide; NvStore below is
 * that list for a store.)
 *
 * The write policy is the point. A nonvolatile byte has a finite number
 * of erase/write cycles (100k on a typical EEPROM), so store() reads
 * first and writes only the bytes that actually differ. Storing the
 * same value twice costs zero cycles of endurance; changing one field
 * of a struct costs the bytes of that field plus the two checksum
 * bytes. What that buys depends on the workload: a value stored again
 * unchanged costs nothing, a changing field costs its own bytes and the
 * checksum's two every time, so the checksum bytes wear at the rate the
 * value changes, and a lifetime figure is the store's rated endurance
 * against that rate - not a property of the record.
 *
 * Validity. Four header bytes precede the payload: a magic byte, a
 * version byte, and the CRC-16 of the payload. load() returns the value
 * only when all three agree - an erased store (0xFF everywhere), a
 * record written by an older layout, and a write torn by a power loss
 * are all indistinguishable from "no value", which is exactly what the
 * caller can act on. The magic is the byte that makes a record valid,
 * so it is the last one a store writes and the first one an
 * invalidation writes: a store over an invalid record (erased, cleared,
 * torn) writes the version, the checksum and the payload, waits for
 * them, and only then the magic; a store over a magic that stands over
 * anything but a valid record of its own version - another version, or a
 * record an earlier store cut short left torn - erases the magic first,
 * so neither an old payload under a new version byte nor a checksum half
 * rewritten by two cut stores can line up with an old payload again. A
 * store over a valid record of the same version leaves the magic alone:
 * a cut in its body leaves a checksum that no longer matches the payload.
 * That is a check of sixteen bits, not a proof: a torn payload whose
 * CRC-16 happens to equal the checksum standing is a value no store
 * wrote, read as valid. The magic is deliberately not rewritten around every store:
 * that would wear one byte at twice the rate of the payload it guards,
 * where it is now written only when the record goes from invalid to
 * valid.
 *
 * The run. A run is a stretch of neighbouring bytes. A store whose
 * silicon writes several of them in one operation (a page buffer) says
 * so with two more verbs - the NvRunStore refinement below - and
 * store() then writes a run per operation instead of a byte: the same
 * bytes end up stored and the same count is returned, in as many
 * operations as the record's bytes after the magic touch write units,
 * plus one for each write of the magic. The magic goes in an operation
 * of its own even where its write unit holds the rest of the record:
 * nothing in the store contract says that the bytes of one operation
 * land together when the power fails during it, so a magic written in
 * the same operation as the bytes it validates could land without them.
 * A store without the run verbs is served a byte at a time. The choice
 * is made at compile time from the store's type; nothing is asked at run
 * time.
 *
 * Not built: wear levelling, journaling, more than one copy. Those are
 * policies that need a user with real numbers behind them; the
 * mechanism here is the floor they would be built on (the flash
 * journal, util/nv_journal.hpp, is a different spelling for a part with
 * no EEPROM; docs/design/nv-journal.md, "The two spellings, and why
 * they stay apart").
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>
#include <type_traits>

#include "util/crc.hpp"

namespace brio {

/**
 * A byte-granular nonvolatile store: what NvRecord, NvWriter and
 * PersistentPanic stand on.
 *
 *  - size()          bytes addressable, offsets are 0 .. size()-1;
 *  - read(a)         the byte at offset a (never fails: a read of a
 *                    never-written store returns the erased pattern);
 *  - write(a, b)     start writing one byte; false = refused (bad
 *                    offset, or the store was still busy). The write
 *                    may still be in flight when this returns;
 *  - ready()         no write/erase is in flight;
 *  - wait_ready()    bounded wait for that; false = it never came;
 *  - finish()        release whatever the store armed for the writes
 *                    (typically: clear the flash controller's command).
 *
 * Every verb is static: a store is a piece of hardware, not an object.
 */
template <typename S>
concept NvStore = requires(uint16_t addr, uint8_t byte) {
    { S::size() } -> std::convertible_to<uint16_t>;
    { S::read(addr) } -> std::convertible_to<uint8_t>;
    { S::write(addr, byte) } -> std::convertible_to<bool>;
    { S::ready() } -> std::convertible_to<bool>;
    { S::wait_ready() } -> std::convertible_to<bool>;
    { S::finish() };
};

/**
 * A store that can also announce readiness with an interrupt, which is
 * what lets a writer run without ever blocking (util/nv_writer.hpp).
 *
 *  - arm_ready_interrupt(on)  enable/disable the ready interrupt;
 *  - ready_flag()             the interrupt flag itself;
 *  - clear_ready_flag()       clear it.
 */
template <typename S>
concept NvPacedStore = NvStore<S> && requires(bool on) {
    { S::arm_ready_interrupt(on) };
    { S::ready_flag() } -> std::convertible_to<bool>;
    { S::clear_ready_flag() };
};

/**
 * A store that writes a run in one operation: the contract's optional
 * verb, offered by a store whose silicon has a page buffer and taken by
 * every writer here when it is offered (a contract's unit is the run;
 * the byte is its degenerate case).
 *
 *  - run_room(a)          the bytes from offset a to the end of the
 *                         store's write unit that holds it: the longest
 *                         run one operation writes from a. At least 1
 *                         for every a < size(), never past size();
 *  - write_run(a, src, n) start one operation that leaves src[0..n) in
 *                         [a, a + n), 1 <= n <= run_room(a). Bytes that
 *                         already hold their value may be left alone (a
 *                         store whose silicon marks bytes does). False =
 *                         refused, nothing started: a run past its room
 *                         or the store, a protected store, or one that
 *                         never became idle. The operation may still be
 *                         in flight when this returns, as for write().
 *
 * The byte verbs keep their meaning: write(a, b) is a run of one, and a
 * caller may mix the two. A run never crosses the room the store
 * reports - the writers below cut every run at it.
 */
template <typename S>
concept NvRunStore = NvStore<S> &&
    requires(uint16_t addr, const uint8_t* src, uint16_t len) {
        { S::run_room(addr) } -> std::convertible_to<uint16_t>;
        { S::write_run(addr, src, len) } -> std::convertible_to<bool>;
    };

/// What a writer scanning an image for its next run found: the run
/// [from, from + len) of the image (len 0 = nothing left differs), the
/// bytes in it that differ from the store, and where the scan resumes.
struct NvRunScan {
    uint16_t from;
    uint16_t len;
    uint16_t changed;
    uint16_t resume;
};

/**
 * The next run of image[i..n) to write at store offset `base`: the first
 * byte that differs from the store, and the last one that differs
 * within that byte's room - so the run carries no equal byte at either
 * end, and never more than one operation's worth. It reads the store:
 * call it with the store idle (a read during an operation can be a bus
 * wait that holds the CPU and its interrupts to the operation's end).
 */
template <NvRunStore S>
NvRunScan nv_scan_run(uint16_t base, const uint8_t* image, uint16_t i, uint16_t n) {
    while (i < n && S::read(static_cast<uint16_t>(base + i)) == image[i]) {
        ++i;
    }
    if (i == n) {
        return NvRunScan{n, 0, 0, n};
    }
    const uint16_t room = static_cast<uint16_t>(S::run_room(static_cast<uint16_t>(base + i)));
    const uint16_t window = room < static_cast<uint16_t>(n - i)
                                ? room
                                : static_cast<uint16_t>(n - i);
    uint16_t last = 0;
    uint16_t changed = 1;   // byte i itself
    for (uint16_t k = 1; k < window; ++k) {
        const uint16_t j = static_cast<uint16_t>(i + k);
        if (S::read(static_cast<uint16_t>(base + j)) != image[j]) {
            last = k;
            ++changed;
        }
    }
    return NvRunScan{i, static_cast<uint16_t>(last + 1u), changed,
                     static_cast<uint16_t>(i + window)};
}

/// The magic byte at the head of every record. Any value would do; this
/// one is not 0x00 and not the 0xFF an erased store reads back.
inline constexpr uint8_t nv_record_magic = 0xB2;

/// Bytes a record occupies in the store: the four-byte header plus the
/// payload.
template <typename T>
inline constexpr uint16_t nv_record_size =
    static_cast<uint16_t>(4u + sizeof(T));

/**
 * One typed record at a fixed offset of a store.
 *
 * T must be trivially copyable: the record is its object representation,
 * byte for byte, and nothing is serialized. `version` travels in the
 * header, so changing T's layout and bumping the version makes every
 * older record read back as "no value" instead of as garbage, a store of
 * the new version cut short included (store()'s comment). A monostate:
 * every verb is static and nothing is constructed (one record is one
 * place in one store, named by its type). `offset` is where its
 * nv_record_size<T> bytes live; nothing checks that two records or a
 * PersistentPanic do not overlap.
 */
template <typename T, NvStore S, uint16_t offset = 0, uint8_t version = 1>
struct NvRecord {
    static_assert(std::is_trivially_copyable_v<T>,
                  "a record is stored as its object representation");
    static_assert(nv_record_size<T> >= 4, "an empty payload has no record");

    NvRecord() = delete;

    static constexpr uint16_t begin = offset;
    static constexpr uint16_t end =
        static_cast<uint16_t>(offset + nv_record_size<T>);

    /// The stored value, or nothing when the store holds no valid record
    /// of this version at this offset (erased, older version, cleared, or
    /// a write torn by a power loss). Reads only, and reads the store as
    /// it is: a caller that may meet an operation in flight waits for the
    /// store first. A store too small for the record's offset answers
    /// nothing as well.
    static std::optional<T> load() {
        if (!fits()) {
            return std::nullopt;
        }
        if (S::read(offset) != nv_record_magic ||
            S::read(static_cast<uint16_t>(offset + 1)) != version) {
            return std::nullopt;
        }
        T value{};
        uint8_t* const bytes = reinterpret_cast<uint8_t*>(&value);
        uint16_t crc = 0xFFFFu;
        for (uint16_t i = 0; i < sizeof(T); ++i) {
            const uint8_t b = S::read(static_cast<uint16_t>(offset + 4 + i));
            bytes[i] = b;
            crc = crc16_byte(crc, b);
        }
        const uint16_t stored = static_cast<uint16_t>(
            S::read(static_cast<uint16_t>(offset + 2)) |
            (static_cast<uint16_t>(S::read(static_cast<uint16_t>(offset + 3))) << 8));
        if (stored != crc) {
            return std::nullopt;
        }
        return value;
    }

    /// True when a valid record of this version is present.
    static bool valid() { return load().has_value(); }

    /// Write the value, touching only the bytes that differ from what is
    /// already stored, and return when the last write is over. Returns
    /// the number of byte writes made - zero when the store already held
    /// exactly this value, which is the endurance the whole design is
    /// for. A store that refuses a byte or never becomes ready ends the
    /// call: the count returned is what got through, a write counted
    /// only once the store has been seen ready after it - one whose wait
    /// runs out is not in the count.
    ///
    /// The order, which is what makes a call ended part-way (a refusal,
    /// a time-out, a power loss) leave the previous record, the new one
    /// or no record - never a value cleared or overwritten before, the
    /// CRC-16's chance match aside (the header comment):
    ///  1. invalid first: when the magic stands over anything but a
    ///     valid record of this version - another version, or a record an
    ///     earlier store cut short left torn - the magic is erased before
    ///     anything else, so neither an old payload under the new version
    ///     byte nor a checksum half rewritten by two cut stores can line
    ///     up with the old payload again;
    ///  2. the body: the version, the checksum and the payload, in
    ///     address order, each differing byte (or run) after the store
    ///     is idle. Over a valid record of this version a cut here leaves
    ///     a checksum that no longer matches the payload, which load()
    ///     rejects (the CRC-16's limit, the header comment's); over an
    ///     invalid one the magic still says no record;
    ///  3. valid last: once the body has landed, the magic, when it is
    ///     not already there - an operation of its own on a store that
    ///     takes a run.
    /// So a record clear() invalidated stays invalid through any cut of a
    /// later store until that store's last write. Every read of the store
    /// here follows a wait for it to be idle. Zero, writing nothing, when
    /// the store is too small for the record's offset.
    static uint16_t store(const T& value) {
        if (!fits()) {
            return 0;
        }
        uint8_t image[nv_record_size<T>];
        build(value, image);
        // A write counts once the store is seen ready after it - the next
        // write's wait, or the last wait below - so a wait that runs out
        // leaves the write it waited for out of the count.
        uint16_t written = 0;
        uint16_t pending = 0;
        if (write_ordered(image, written, pending)) {
            (void)settle(written, pending);
        }
        S::finish();
        return written;
    }

    /// Invalidate the record with one byte write: the magic goes to the
    /// erased pattern and load() reports nothing from here on. The
    /// payload and its checksum are left as they are: the magic is what
    /// validates them, and a later store() writes it only after its own
    /// body has landed (store()'s comment), so no cut of that store
    /// brings this record back. Waits for the store before it reads it
    /// and for the write after it; true when the magic is erased (or
    /// already was), false when the store refused or never became ready.
    static bool clear() {
        if (!fits()) {
            return false;
        }
        if (!S::wait_ready()) {
            S::finish();
            return false;
        }
        if (S::read(offset) == 0xFFu) {
            S::finish();
            return true;
        }
        constexpr uint8_t erased = 0xFFu;
        const bool ok = write_one(0, &erased);
        const bool settled = S::wait_ready();
        S::finish();
        return ok && settled;
    }

    /// The record's bytes as they would be stored. Exposed so a caller
    /// that must write from a context where reads are unsafe (a panic
    /// reporter) can hand the image to the store itself; such a caller
    /// keeps store()'s order - the magic, image[0], erased first unless
    /// it stands over a valid record of this version (another version, or
    /// a record a cut store or clear left torn, is erased first), the
    /// body next, the magic written last, after the rest has landed - or
    /// a cut can bring an old value back.
    static void build(const T& value, uint8_t (&image)[nv_record_size<T>]) {
        const uint8_t* const bytes = reinterpret_cast<const uint8_t*>(&value);
        uint16_t crc = 0xFFFFu;
        for (uint16_t i = 0; i < sizeof(T); ++i) {
            image[4 + i] = bytes[i];
            crc = crc16_byte(crc, bytes[i]);
        }
        image[0] = nv_record_magic;
        image[1] = version;
        image[2] = static_cast<uint8_t>(crc & 0xFFu);
        image[3] = static_cast<uint8_t>(crc >> 8);
    }

private:
    /// One byte of the image at offset `at` of the record, as one
    /// operation: write() on a byte store, a run of one on a store that
    /// takes a run (so the record never falls back to the byte verb).
    static bool write_one(uint16_t at, const uint8_t* src) {
        const uint16_t addr = static_cast<uint16_t>(offset + at);
        if constexpr (NvRunStore<S>) {
            return S::write_run(addr, src, 1);
        } else {
            return S::write(addr, *src);
        }
    }

    /// The store's bounded wait; once it answers ready, the write it
    /// waited for (`pending` bytes) has landed and joins `written`.
    /// False, the pending write left out, when the wait runs out.
    static bool settle(uint16_t& written, uint16_t& pending) {
        if (!S::wait_ready()) {
            return false;
        }
        written = static_cast<uint16_t>(written + pending);
        pending = 0;
        return true;
    }

    /// store()'s three steps; false when a step ended the call (a
    /// refusal or a wait that gave up). `written` counts the writes the
    /// store has been seen to end; `pending` holds the last one's bytes
    /// until the next wait (here, or store()'s last) sees it end.
    static bool write_ordered(const uint8_t (&image)[nv_record_size<T>], uint16_t& written,
                              uint16_t& pending) {
        constexpr uint8_t erased = 0xFFu;
        // 1. Invalid first: a magic over anything but a valid record of this
        // version - another version, or a record an earlier store or clear
        // left torn - is erased before anything else.
        if (!settle(written, pending)) {
            return false;
        }
        if (S::read(offset) == nv_record_magic && !load().has_value()) {
            if (!write_one(0, &erased)) {
                return false;
            }
            pending = 1;
        }
        // 2. The body, everything after the magic.
        if constexpr (NvRunStore<S>) {
            uint16_t i = 1;
            while (i < nv_record_size<T>) {
                if (!settle(written, pending)) {
                    return false;
                }
                const NvRunScan r = nv_scan_run<S>(offset, image, i, nv_record_size<T>);
                if (r.len == 0) {
                    break;
                }
                if (!S::write_run(static_cast<uint16_t>(offset + r.from),
                                  image + r.from, r.len)) {
                    return false;
                }
                pending = r.changed;
                i = r.resume;
            }
        } else {
            for (uint16_t i = 1; i < nv_record_size<T>; ++i) {
                if (!settle(written, pending)) {
                    return false;
                }
                if (S::read(static_cast<uint16_t>(offset + i)) == image[i]) {
                    continue;
                }
                if (!S::write(static_cast<uint16_t>(offset + i), image[i])) {
                    return false;
                }
                pending = 1;
            }
        }
        // 3. Valid last, once the body has landed.
        if (!settle(written, pending)) {
            return false;
        }
        if (S::read(offset) != image[0]) {
            if (!write_one(0, &image[0])) {
                return false;
            }
            pending = 1;
        }
        return true;
    }

    /// The store may be smaller than the record's offset asks for. Not
    /// constexpr: a store's size() is a fact of the silicon it stands
    /// for, and the concept does not demand a compile-time one.
    static bool fits() {
        return static_cast<uint32_t>(offset) + nv_record_size<T> <=
               static_cast<uint32_t>(S::size());
    }
};

} // namespace brio
