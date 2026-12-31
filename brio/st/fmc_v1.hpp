/*
 * fmc_v1.hpp
 *
 * ST's flexible memory controller, versions 1 and 2, written once for the
 * STM32F4 parts that carry them: for a program whose board has memory outside
 * the chip and wants it reached by a plain load or store. The block talks to no
 * device a program names on a wire; it adds address space. A program brings up an
 * SDRAM (a frame buffer's home) or a static memory once, at boot, and then
 * treats a window of the address map as memory.
 *
 *  FmcV1<Chip>             the block: its clock gate and reset line, the one
 *                          interrupt line every half shares, the windows, and
 *                          which banks this version has
 *  FmcV1Sdram<Chip, 1|2>   one bank of the SDRAM controller: the geometry and the
 *                          seven timings in the manual's words, the power-up
 *                          sequence as one verb, the refresh counter, self-refresh
 *                          and power-down, the status flags
 *  FmcV1NorPsram<Chip, 1..4>
 *                          one bank of the static controller, with a chip select
 *                          and three registers of its own: every field of them
 *  FmcV1Sram<Chip, n>,     the two tasks over it: an asynchronous SRAM and a NOR
 *  FmcV1Nor<Chip, n>       flash, each fixing the memory type and leaving what
 *                          that device needs
 *
 * A program writes none of these names. It includes its family's fmc.hpp, which
 * binds them to the chip's table as Fmc, FmcSdram<n>, FmcNorPsram<n>, FmcSram<n>
 * and FmcNor<n>, and refuses a part without the block at compile time.
 *
 * The smallest use, an SDRAM on bank 2 (docs/st/fmc_v1.md has it line by line):
 *
 *   using Sdram = brio::FmcSdram<2>;                  // SDNE1/SDCKE1
 *   if (!Sdram::initialize(clock, geometry, timing, boot)) { ... }
 *   volatile uint16_t* pixels = Sdram::at<uint16_t>(0);
 *
 * with the pads handed to the block before initialize(), and nothing touching
 * the window until initialize() has answered true.
 *
 * Who calls what. Every verb is a setup verb of the main context but three:
 * state(), refresh_error() and refresh_isr(), which read the status register and
 * may be called from anywhere, the last from the program's handler for the block's
 * line alone. The configuring verbs read a register, change it and write it back,
 * so two contexts never share them. command() and every verb built on it -
 * initialize(), self_refresh(), power_down(), normal(), memory_clock() - wait for
 * the controller's BUSY bit with a bound (`busy_spins` polls) and answer false
 * when it runs out. Nothing here masks interrupts. initialize() spins its power-up
 * delay on a count of cycles, so it runs before a program has a time base. The
 * memory itself, once a bank is initialized, is ordinary storage reached through
 * the volatile pointers at<T>() returns, from any context - but for the erratum of
 * a CPU read, below.
 *
 * TWO VERSIONS, ONE DRIVER. Version 1 is the STM32F427/F437's and the
 * STM32F429/F439's; version 2, the STM32F446's and the STM32F469/F479's, has one
 * NAND bank instead of two, no PC Card, no WRAPMOD bit, and a bit that turns the
 * write FIFO off. The static banks and the SDRAM controller are the same in both,
 * and what differs the driver takes from the description (`Chip::Regs`,
 * brio/st/regs/fmc_v1.hpp and fmc_v2.hpp). Section numbers without a document are
 * RM0090 Rev 22's, chapter 37 (version 1); RM0386 Rev 6 chapter 12 (STM32F469) and
 * RM0390 Rev 6 chapter 11 (STM32F446) are version 2's.
 *
 * What an external memory costs that an internal one does not. Three things shape
 * every verb below:
 *
 * 1. The window is live before the memory is. The address decoder answers as soon
 *    as the bank is enabled, and the bus has no way to say "there is nothing
 *    there". A read of an SDRAM bank whose controller has not run its
 *    initialization sequence hangs the system with no fault (ES0206 Rev 24 2.3.3):
 *    not a bus error, a stopped machine. That is why initialize() is one verb that
 *    either completes the whole of 37.7.3 or returns false, and why nothing here
 *    hands out a pointer before it.
 * 2. The controller is shared and serial: one access at a time, one set of address
 *    and data pads for every bank. On version 1 the SDRAM and the static banks
 *    cannot be used in turn without care (ES0206 2.3.7: put the SDRAM in
 *    self-refresh before touching a static bank, and issue a Normal command on the
 *    way back).
 * 3. The CPU is not the only master, and the errata know it. ES0206 2.3.5: with the
 *    FMC holding stack, heap or variable data, an interrupt taken during a CPU read
 *    may corrupt the data or fault; reads by a DMA are not affected. 2.3.4 and
 *    2.3.15 are the two faces of the read FIFO: one says enable RBURST (a 16- or
 *    8-bit burst read crossing a row boundary reads the next row wrong with the
 *    FIFO off), the other that the FIFO on can serve a stale line when a burst read
 *    of one internal bank is interrupted by a read of another. The driver's default
 *    is the FIFO on (SdramConfig::read_burst), because 2.3.4 has no other
 *    workaround while 2.3.15 has three.
 *
 * The SDRAM's clock is not a clock of the RCC. It is HCLK divided by two or three
 * inside this block (SDCR1's SDCLK), so a program that changes HCLK changes the
 * memory's clock and every timing programmed in cycles of it. The driver does not
 * follow such a change: the seven timings and the refresh count are the device's
 * nanoseconds expressed in cycles, and rebasing them means re-running the
 * initialization sequence, a decision of the whole program. sdram_clock_hz() and
 * sdram_refresh_count() are the arithmetic a program does once, at the rate it has
 * chosen to stay at, and initialize() refuses a clock that can change.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/regs/fmc_v1.hpp"
#include "st/regs/fmc_v2.hpp"
#include "util/clock.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// SDRAM vocabulary (37.7.5)
// =============================================================================

/// SDCRx.NC - how many column address bits the device takes.
enum class SdramColumns : uint8_t { eight = 0, nine = 1, ten = 2, eleven = 3 };

/// SDCRx.NR - how many row address bits. Code 3 is reserved and has no
/// spelling here.
enum class SdramRows : uint8_t { eleven = 0, twelve = 1, thirteen = 2 };

/// SDCRx.MWID - the device's data bus width. Code 3 is reserved.
enum class SdramWidth : uint8_t { bits8 = 0, bits16 = 1, bits32 = 2 };

/// SDCRx.NB - the device's INTERNAL banks (the ones BA[1:0] select),
/// not the controller's two.
enum class SdramInternalBanks : uint8_t { two = 0, four = 1 };

/// SDCRx.CAS, in memory clock cycles. Code 0 is reserved, so the
/// enumerator's value IS the number of cycles.
enum class SdramCas : uint8_t { one = 1, two = 2, three = 3 };

/// SDCR1.SDCLK - the memory clock, made inside this block from HCLK.
/// Code 1 is reserved. `off` stops the clock, which the chapter asks
/// for before the frequency changes and which makes the device need a
/// full re-initialization.
enum class SdramClock : uint8_t { off = 0, hclk_div2 = 2, hclk_div3 = 3 };

/// SDCR1.RPIPE - extra HCLK cycles before the data read after the CAS
/// latency is taken. Code 3 is reserved.
enum class SdramPipe : uint8_t { none = 0, one_hclk = 1, two_hclk = 2 };

/// SDCMR.MODE - what the command machine issues. Code 7 is reserved.
enum class SdramCommand : uint8_t {
    normal = 0,
    clock_enable = 1,    ///< SDCKE high; the device's power-up clock
    precharge_all = 2,   ///< PALL
    auto_refresh = 3,    ///< NRFS + 1 consecutive refresh cycles
    load_mode = 4,       ///< the device's own mode register, from MRD
    self_refresh = 5,
    power_down = 6,
};

/// SDSR.MODES1/2 - where a bank is now.
enum class SdramState : uint8_t { normal = 0, self_refresh = 1, power_down = 2 };

/// The geometry and the reading discipline: everything in SDCRx.
///
/// THREE OF THESE FIELDS ARE NOT PER BANK. SDCLK, RBURST and RPIPE live
/// in SDCR1 for BOTH banks (37.7.5: "the corresponding bits in the
/// FMC_SDCR2 register are read only" / "don't care"), so configure()
/// writes them into SDCR1 whichever bank it is called for. A two-device
/// board therefore states the same three values twice, and the second
/// statement is not ignored - it is written to the same place.
struct SdramConfig {
    SdramColumns columns = SdramColumns::eight;
    SdramRows rows = SdramRows::twelve;
    SdramWidth width = SdramWidth::bits16;
    SdramInternalBanks internal_banks = SdramInternalBanks::four;
    SdramCas cas = SdramCas::three;
    /// SDCRx.WP: with this set every write is ignored and an AHB error
    /// is raised (37.3). It is set out of reset.
    bool write_protect = false;

    // ---- SDCR1's, for both banks ----
    SdramClock clock = SdramClock::hclk_div2;
    /// RBURST: the six-line read FIFO, filled during the CAS latency.
    /// The manual's own recommendation and ES0206 2.3.4's workaround.
    bool read_burst = true;
    SdramPipe read_pipe = SdramPipe::none;
};

/// The seven SDTRx delays, IN MEMORY CLOCK CYCLES as a human counts
/// them (1..16); the register holds one less. Every one of them is a
/// nanosecond figure of the DEVICE's data sheet divided by the memory
/// clock period and rounded up.
///
/// TWO OF THESE ARE NOT PER BANK EITHER: TRP and TRC live in SDTR1
/// (37.7.5), with the slowest device's value where there are two.
struct SdramTiming {
    uint8_t load_mode_to_active = 2;   ///< TMRD
    uint8_t exit_self_refresh = 7;     ///< TXSR
    uint8_t self_refresh = 4;          ///< TRAS, the minimum self-refresh period
    uint8_t row_cycle = 6;             ///< TRC, SDTR1 only
    uint8_t write_recovery = 2;        ///< TWR
    uint8_t row_precharge = 2;         ///< TRP, SDTR1 only
    uint8_t row_to_column = 2;         ///< TRCD
};

/// What the power-up sequence of 37.7.3 needs beyond the geometry and
/// the timings.
struct SdramInit {
    /// Step 4: the delay after the clock starts, before any command.
    /// "Typical delay is around 100 us" - the device's data sheet is
    /// what really says, and 100 us is the JEDEC floor.
    uint16_t power_up_us = 100;
    /// Step 6: consecutive auto-refresh cycles, 1..15 (NRFS + 1): 37.7.5
    /// reserves the field's last code, which version 2's manual calls
    /// sixteen. The chapter's typical number is 8.
    uint8_t refresh_cycles = 8;
    /// Step 7: the DEVICE's mode register, carried in MRD.
    /// sdram_mode_register() builds the usual one.
    uint16_t mode_register = 0;
    /// Step 8: SDRTR.COUNT. Zero leaves the refresh timer alone, which
    /// means NO REFRESH AT ALL - only useful when a second bank's
    /// initialization is to set it.
    uint16_t refresh_count = 0;
    /// Issue every command to both banks at once (CTB1 | CTB2), which
    /// 37.7.3 asks for when two devices are initialized together.
    bool both_banks = false;
};

// ---- the device's own mode register ------------------------------------------
//
// NOT an FMC register: MRD is a pipe through which the controller sends
// the SDRAM its LOAD MODE REGISTER word, and the meaning of the bits is
// the memory's. The encoding below is the JEDEC SDR SDRAM one that
// every device of this generation follows; a device that departs from
// it takes its own literal in SdramInit::mode_register.

enum class SdramBurstLength : uint8_t { one = 0, two = 1, four = 2, eight = 3, full_page = 7 };
enum class SdramBurstType : uint8_t { sequential = 0, interleaved = 1 };
/// Whether a write follows the programmed burst length or always
/// touches one location (mode register bit 9).
enum class SdramWriteBurst : uint8_t { programmed = 0, single = 1 };

/// The device's mode register word. 37.7.3 step 7b: the burst length
/// must be 1 - the controller breaks every AHB burst into single memory
/// accesses itself - and the CAS latency must match SDCRx.CAS.
constexpr uint16_t sdram_mode_register(SdramCas cas,
                                       SdramBurstLength length = SdramBurstLength::one,
                                       SdramBurstType type = SdramBurstType::sequential,
                                       SdramWriteBurst write_burst = SdramWriteBurst::single) {
    return static_cast<uint16_t>((static_cast<uint16_t>(length) & 0x7u) |
                                 (static_cast<uint16_t>(type) << 3u) |
                                 ((static_cast<uint16_t>(cas) & 0x7u) << 4u) |
                                 (static_cast<uint16_t>(write_burst) << 9u));
}

// ---- the arithmetic ------------------------------------------------------------

/// How many bits of address each field carries, for the capacity sum.
constexpr uint8_t sdram_column_bits(SdramColumns c) {
    return static_cast<uint8_t>(8u + static_cast<uint8_t>(c));
}
constexpr uint8_t sdram_row_bits(SdramRows r) {
    return static_cast<uint8_t>(11u + static_cast<uint8_t>(r));
}
constexpr uint8_t sdram_width_bytes(SdramWidth w) {
    return static_cast<uint8_t>(1u << static_cast<uint8_t>(w));
}

/// How many bytes the described device holds - rows x columns x internal
/// banks x the bus width. The controller's window is 256 MB whatever
/// this says; addresses past the device are the "reserved address
/// range" whose access raises an AHB error (37.3).
constexpr uint32_t sdram_capacity_bytes(const SdramConfig& c) {
    const uint8_t bank_bits = (c.internal_banks == SdramInternalBanks::four) ? 2u : 1u;
    const uint8_t address_bits =
        static_cast<uint8_t>(sdram_row_bits(c.rows) + sdram_column_bits(c.columns) + bank_bits);
    return (1UL << address_bits) * sdram_width_bytes(c.width);
}

/// The memory clock in hertz: HCLK over the divider SDCR1.SDCLK holds.
/// Zero when the clock is off.
constexpr uint32_t sdram_clock_hz(uint32_t hclk_hz, SdramClock c) {
    return (c == SdramClock::off) ? 0u : hclk_hz / static_cast<uint32_t>(c);
}

/// SDRTR.COUNT for a device that wants every row refreshed within
/// `refresh_period_us` (37.7.5):
///
///     COUNT = refresh_period / rows x memory clock - 20
///
/// The 20 cycles are the safety margin the chapter subtracts so that a
/// refresh request arriving on top of an accepted read still fits. The
/// product is computed in 64 bits because a 64 ms period times 90 MHz
/// does not fit in 32.
constexpr uint32_t sdram_refresh_count(uint32_t sdram_hz, uint32_t refresh_period_us,
                                       uint32_t rows) {
    if (sdram_hz == 0u || rows == 0u || refresh_period_us == 0u) {
        return 0u;
    }
    const uint64_t cycles =
        (static_cast<uint64_t>(sdram_hz) * refresh_period_us) / (1'000'000ULL * rows);
    return (cycles > 20ULL) ? static_cast<uint32_t>(cycles - 20ULL) : 0u;
}

/// COUNT is 13 bits and "must be set at least to 41 SDRAM clock cycles"
/// (37.7.5). Below that the field does not behave as the chapter says
/// (see FmcSdram::refresh_rate), so the floor is enforced here rather
/// than trusted.
constexpr bool sdram_refresh_count_valid(uint32_t count) {
    return count >= 41u && count <= 0x1FFFu;
}

/// 37.7.5's last note: the programmed COUNT must not be equal to
/// TWR + TRP + TRC + TRCD + 4 memory clock cycles. The manual gives no
/// reason and no range - one value is forbidden, so one value is
/// refused.
constexpr uint32_t sdram_forbidden_count(const SdramTiming& t) {
    return static_cast<uint32_t>(t.write_recovery) + t.row_precharge + t.row_cycle +
           t.row_to_column + 4u;
}

// ---- the refusals ---------------------------------------------------------------

/// Every reserved code of SDCRx spelled out, so that a config built
/// from run-time numbers cannot reach the register.
constexpr bool sdram_config_valid(const SdramConfig& c) {
    if (static_cast<uint8_t>(c.rows) > 2u) {
        return false;   // NR = 11 reserved
    }
    if (static_cast<uint8_t>(c.width) > 2u) {
        return false;   // MWID = 11 reserved
    }
    const uint8_t cas = static_cast<uint8_t>(c.cas);
    if (cas < 1u || cas > 3u) {
        return false;   // CAS = 00 reserved
    }
    const uint8_t clk = static_cast<uint8_t>(c.clock);
    if (clk == 1u || clk > 3u) {
        return false;   // SDCLK = 01 reserved
    }
    if (static_cast<uint8_t>(c.read_pipe) > 2u) {
        return false;   // RPIPE = 11 reserved
    }
    return true;
}

/// Each SDTR field is 1..16 cycles, and TWR carries two inequalities of
/// its own (37.7.5): it must cover what is left of TRAS after TRCD, and
/// what is left of TRC after TRCD and TRP. They are stated in CYCLES,
/// which is what this struct holds.
constexpr bool sdram_timing_valid(const SdramTiming& t) {
    const uint8_t fields[] = {t.load_mode_to_active, t.exit_self_refresh, t.self_refresh,
                              t.row_cycle,           t.write_recovery,    t.row_precharge,
                              t.row_to_column};
    for (uint8_t f : fields) {
        if (f < 1u || f > 16u) {
            return false;
        }
    }
    const uint16_t twr = t.write_recovery;
    if (twr + t.row_to_column < t.self_refresh) {
        return false;   // TWR >= TRAS - TRCD
    }
    if (twr + t.row_to_column + t.row_precharge < t.row_cycle) {
        return false;   // TWR >= TRC - TRCD - TRP
    }
    return true;
}

constexpr bool sdram_init_valid(const SdramInit& i, const SdramTiming& t) {
    if (i.refresh_cycles < 1u || i.refresh_cycles > 15u) {
        return false;   // NRFS = 1111 reserved
    }
    if (i.mode_register > 0x1FFFu) {
        return false;   // MRD is 13 bits
    }
    if (i.refresh_count != 0u) {
        if (!sdram_refresh_count_valid(i.refresh_count)) {
            return false;
        }
        if (i.refresh_count == sdram_forbidden_count(t)) {
            return false;
        }
    }
    return true;
}

// =============================================================================
// NOR Flash / PSRAM / SRAM vocabulary (37.5.6)
// =============================================================================

/// BCRx.MTYP. Code 3 is reserved.
enum class StaticMemory : uint8_t { sram = 0, psram = 1, nor = 2 };

/// BCRx.MWID, the same three codes as the SDRAM's.
enum class StaticWidth : uint8_t { bits8 = 0, bits16 = 1, bits32 = 2 };

/// BTRx/BWTRx.ACCMOD - which of the chapter's four asynchronous
/// protocols the extended mode runs. Read only where EXTMOD is set;
/// without it the memory type picks mode 1 (SRAM/PSRAM) or mode 2 (NOR).
enum class StaticAccess : uint8_t { mode_a = 0, mode_b = 1, mode_c = 2, mode_d = 3 };

/// BCRx.CPSIZE - where a Cellular RAM 1.5 burst must be split. Codes
/// above 4 are reserved.
enum class CramPageSize : uint8_t {
    none = 0,
    bytes128 = 1,
    bytes256 = 2,
    bytes512 = 3,
    bytes1024 = 4,
};

/// BCRx.WAITCFG - whether NWAIT is asserted one cycle before the wait
/// state or during it.
enum class WaitTiming : uint8_t { one_cycle_before = 0, during = 1 };

/// BCRx.WAITPOL.
enum class WaitPolarity : uint8_t { active_low = 0, active_high = 1 };

/// Everything in BCRx but the enable.
///
/// THE THREE DEFAULTS THAT ARE ERRATA WORKAROUNDS, all of ES0206:
/// `wait_enable` is on and `wait_polarity` is active high (2.3.2 - with
/// the polarity matching an idle NWAIT input the system hangs; 2.3.9 -
/// mixed WAITEN across banks corrupts a burst read), and
/// `bus_turnaround` in StaticTiming is nonzero (2.3.12). A program that
/// overrides them is on its own and the header says so here.
struct StaticConfig {
    StaticMemory memory = StaticMemory::sram;
    StaticWidth width = StaticWidth::bits16;
    /// MUXEN: address and data share the bus. NOR and PSRAM only.
    bool multiplexed = false;
    /// FACCEN: NOR accesses allowed. With it clear a read or write of a
    /// NOR bank raises an AHB error (37.3).
    bool flash_access = true;
    /// WREN: with it clear a write raises an AHB error.
    bool writable = true;
    /// BURSTEN: synchronous READS.
    bool burst_read = false;
    /// CBURSTRW: synchronous WRITES, the PSRAM burst-mode twin.
    bool burst_write = false;
    /// WAITEN: NWAIT taken into account in synchronous mode.
    bool wait_enable = true;
    WaitTiming wait_timing = WaitTiming::one_cycle_before;
    WaitPolarity wait_polarity = WaitPolarity::active_high;
    /// ASYNCWAIT: NWAIT taken into account in ASYNCHRONOUS mode too.
    bool async_wait = false;
    /// WRAPMOD, version 1's: 37.5.6 states it has no effect, because
    /// neither the CPU nor the DMA generates a wrapping burst. Version 2
    /// has not the field, and setting it is refused there.
    ///
    /// The field going the other way has no member here. Version 2 adds
    /// BCR1's WFDIS, which disables the write FIFO the whole controller
    /// shares (RM0386 12.6.6); its reset value is "enabled", the only
    /// setting ES0321 2.3.4 and ES0298 2.3.4 allow (a read taken one cycle
    /// after a write returns corrupt data with the FIFO off).
    bool wrapped_burst = false;
    /// EXTMOD: BWTRx carries the write timings, so reads and writes get
    /// different ones.
    bool extended_mode = false;
    CramPageSize page_size = CramPageSize::none;
    /// CCLKEN: FMC_CLK runs continuously instead of only during a
    /// synchronous access. BANK 1'S FIELD ALONE governs all four.
    bool continuous_clock = false;
};

/// BTRx (and, under the extended mode, BWTRx), in the units the fields
/// really count - a human number, not a register code.
///
/// The defaults are the RESET VALUES (0x0FFF FFFF): the slowest
/// everything, which is the only safe starting point for a device
/// nobody has described yet.
struct StaticTiming {
    /// ADDSET, 0..15 HCLK cycles. At least 1 in multiplexed mode or
    /// mode D (37.5.6).
    uint8_t address_setup = 15;
    /// ADDHLD, 1..15 HCLK cycles; 0 is reserved. Used in mode D and in
    /// multiplexed accesses.
    uint8_t address_hold = 15;
    /// DATAST, 1..255 HCLK cycles; 0 is reserved.
    uint8_t data_phase = 255;
    /// BUSTURN, 0..15 HCLK cycles - and nonzero on every bank when
    /// several are used (ES0206 2.3.12).
    uint8_t bus_turnaround = 15;
    /// CLKDIV, the FMC_CLK period in HCLK cycles: 2..16. The register
    /// code 0 is reserved.
    uint8_t clock_divide = 16;
    /// DATLAT, the memory clock cycles before the first burst datum:
    /// 2..17. Not HCLK cycles - FMC_CLK ones.
    uint8_t data_latency = 17;
    StaticAccess access = StaticAccess::mode_a;
};

/// Whether every member of a description fits its field, for one of the
/// four banks; `has_wrapmod` is the version's. A family's header gives a
/// program the same question for its own block, static_config_valid().
constexpr bool fmc_v1_static_config_ok(const StaticConfig& c, uint8_t bank, bool has_wrapmod) {
    if (bank < 1u || bank > 4u) {
        return false;
    }
    if (static_cast<uint8_t>(c.memory) > 2u) {
        return false;   // MTYP = 11 reserved
    }
    if (static_cast<uint8_t>(c.width) > 2u) {
        return false;   // MWID = 11 reserved
    }
    if (static_cast<uint8_t>(c.page_size) > 4u) {
        return false;   // CPSIZE codes 5..7 reserved
    }
    if (c.multiplexed && c.memory == StaticMemory::sram) {
        return false;   // 37.5.6: MUXEN is "valid only with NOR and PSRAM memories"
    }
    if (c.page_size != CramPageSize::none && c.memory != StaticMemory::psram) {
        return false;   // CPSIZE is Cellular RAM's alone
    }
    if (c.continuous_clock && bank != 1u) {
        return false;   // CCLKEN is bank 1's field for every bank
    }
    if (c.continuous_clock && !c.burst_read) {
        return false;   // 37.5.6: bank 1 must be synchronous to make the continuous clock
    }
    if (c.wrapped_burst && !has_wrapmod) {
        return false;   // RM0386 12.6.6: bit 10 is reserved in version 2
    }
    return true;
}

constexpr bool static_timing_valid(const StaticTiming& t, const StaticConfig& c) {
    if (t.address_hold < 1u || t.address_hold > 15u) {
        return false;
    }
    if (t.data_phase < 1u) {
        return false;
    }
    if (t.address_setup > 15u || t.bus_turnaround > 15u) {
        return false;
    }
    if (t.clock_divide < 2u || t.clock_divide > 16u) {
        return false;
    }
    if (t.data_latency < 2u || t.data_latency > 17u) {
        return false;
    }
    if ((c.multiplexed || (c.extended_mode && t.access == StaticAccess::mode_d)) &&
        t.address_setup < 1u) {
        return false;   // 37.5.6: "In Muxed mode or Mode D, the minimum value for ADDSET is 1"
    }
    return true;
}

// =============================================================================
// What a chip owes
// =============================================================================

/**
 * The chip's table for this block (brio/st/chip.hpp says what a table is).
 * The block sits on the AHB and divides that bus's clock, HCLK. The windows
 * are the chip's too, addresses of its memory map: each answers 0 for a bank
 * the part has not, so that an address is never a plausible-looking lie.
 */
template <typename C>
concept FmcV1Chip = requires(bool on, uint8_t bank, uint32_t cycles) {
    /// Whether the part has the block; false refuses every use of it.
    { C::present } -> std::convertible_to<bool>;
    /// The version's description, and the registers under the chip's word.
    typename C::Regs;
    typename C::Word;
    { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    typename C::Irq;
    { C::irq() } -> std::same_as<typename C::Irq>;
    /// The clock gate, opened, closed and read, and the reset line pulsed.
    C::clock(on);
    { C::clock() } -> std::same_as<bool>;
    C::reset();
    /// Where each half's banks are: static 1 to 4, SDRAM 1 and 2, the NAND
    /// flash's 2 and 3, the PC Card's one.
    { C::static_window(bank) } -> std::same_as<uint32_t>;
    { C::sdram_window(bank) } -> std::same_as<uint32_t>;
    { C::nand_window(bank) } -> std::same_as<uint32_t>;
    { C::pc_card_window() } -> std::same_as<uint32_t>;
    /// A wait of at least so many cycles of the core with no time base of any
    /// kind: a program wants its memory before it starts its tick.
    C::spin_at_least(cycles);
};

/// 64 MB for a static bank and 256 MB for an SDRAM bank, whatever the device
/// fills (37.4, figure 457).
inline constexpr uint32_t fmc_static_window_bytes = 0x0400'0000UL;
inline constexpr uint32_t fmc_sdram_window_bytes = 0x1000'0000UL;

// =============================================================================
// The block
// =============================================================================

template <FmcV1Chip C>
class FmcV1 {
public:
    static_assert(C::present,
                  "brio Fmc: this device has no FMC (the F405 class, the F412 and the F413/F423 "
                  "carry the FSMC - the same static banks under other register names and with no "
                  "SDRAM controller - and the F401, F410, F411 and F412Cx carry neither)");

    FmcV1() = delete;

    using Chip = C;
    using Regs = typename C::Regs;

    /// What this version has: four static banks and two for SDRAMs always, two
    /// NAND banks and a PC Card in version 1, one NAND bank in version 2. There
    /// is no driver for the NAND and PC Card half - see the document's gap
    /// list - but a program that maps a NAND has to know whether the bank
    /// exists at all.
    static constexpr uint8_t static_banks = 4;
    static constexpr uint8_t sdram_banks = 2;
    static constexpr uint8_t nand_banks = Regs::nand_banks;
    static constexpr bool has_pc_card = Regs::has_pc_card;

    /// The one line the whole controller shares: the NAND banks' interrupts
    /// and the SDRAM's refresh error come out of it, so a handler bound here
    /// asks each half in turn.
    static constexpr typename C::Irq irq_line = C::irq();

    /// The clock gate, closed at reset. With it closed the registers read zero
    /// and swallow writes, and the windows answer nothing. Every configuring
    /// verb of this file opens it first.
    static void clock(bool on) { C::clock(on); }
    static bool clock() { return C::clock(); }

    /// Every bank's configuration back to its reset value, in one pulse of the
    /// block's reset line. An initialized SDRAM does not survive it as a
    /// configuration - the sequence has to be run again before a single load or
    /// store, or the machine hangs (ES0206 2.3.3) - and it is also what surely
    /// leaves the device unrefreshed: the memory clock stops with the block.
    /// The DEVICE's charge survives for as long as its rows hold it.
    static void reset() {
        clock(true);
        C::reset();
    }

    static void enable_interrupt() { C::Interrupts::enable(irq_line); }
    static void disable_interrupt() { C::Interrupts::disable(irq_line); }

    static constexpr uint32_t static_window(uint8_t bank) { return C::static_window(bank); }
    static constexpr uint32_t sdram_window(uint8_t bank) { return C::sdram_window(bank); }
    static constexpr uint32_t nand_window(uint8_t bank) { return C::nand_window(bank); }
    static constexpr uint32_t pc_card_window() { return C::pc_card_window(); }

    /// At least `cycles` cycles of the core, with no time base. The SDRAM's
    /// power-up delay is this rather than delay_us(), because a program wants
    /// its external memory before it starts its tick.
    static void spin_at_least(uint32_t cycles) { C::spin_at_least(cycles); }

    /// The registers, for what no verb covers.
    static auto& regs() { return C::regs(); }
};

// =============================================================================
// The SDRAM controller (37.7)
// =============================================================================

/// Bank 1 is the device on the pads SDNE0 and SDCKE0, bank 2 the one on SDNE1
/// and SDCKE1, each in a window of its own. The two share one command register,
/// one refresh timer and one status register, and three fields of SDCR1 and two
/// of SDTR1 (see SdramConfig).
template <FmcV1Chip C, uint8_t bank>
class FmcV1Sdram {
public:
    static_assert(bank == 1u || bank == 2u,
                  "brio FmcSdram: the SDRAM controller has two banks, 1 (SDNE0) and 2 (SDNE1)");
    static_assert(C::present, "brio FmcSdram: this device has no FMC, and so no SDRAM controller");

    FmcV1Sdram() = delete;

    using Fmc = FmcV1<C>;
    using Regs = typename C::Regs;
    using Sdcr = typename Regs::Sdcr;
    using Sdtr = typename Regs::Sdtr;
    using Sdcmr = typename Regs::Sdcmr;
    using Sdrtr = typename Regs::Sdrtr;
    using Sdsr = typename Regs::Sdsr;

    /// Where the device is in the address map, and how much of the map the
    /// bank owns whatever the device fills.
    static constexpr uint32_t base = C::sdram_window(bank);
    static constexpr uint32_t window_bytes = fmc_sdram_window_bytes;

    /// A pointer into the device, at a byte offset from its base. The
    /// type is the ACCESS width, not the device's: the controller splits
    /// or masks whatever the AHB asks for (37.3.1), so a byte store into
    /// a 16-bit device drives one NBL and a word load takes two memory
    /// cycles. Nothing here checks that the bank is initialized - the
    /// caller does, because a read of an uninitialized bank hangs the
    /// machine with no fault (ES0206 2.3.3).
    template <typename T>
    static volatile T* at(uint32_t byte_offset = 0) {
        return reinterpret_cast<volatile T*>(uintptr_t{base} + byte_offset);
    }

    static auto& regs() { return C::regs(); }

    /// How long a command verb waits for SDSR.BUSY to fall before
    /// giving up. The longest wait the chapter asks for is the TRAS
    /// that follows a self-refresh command - sixteen memory cycles -
    /// so this is four orders of magnitude of slack and a stopped
    /// controller is reported instead of hung on.
    static constexpr uint32_t busy_spins = 100'000u;

    // ---- configuration -------------------------------------------------------

    /// SDCRx from a geometry, with SDCLK, RBURST and RPIPE going into
    /// SDCR1 whichever bank this is. Refuses every reserved code and
    /// writes nothing when it does.
    static bool configure(const SdramConfig& c) {
        if (!sdram_config_valid(c)) {
            return false;
        }
        Fmc::clock(true);
        const uint32_t own = Sdcr::nc.of(static_cast<uint32_t>(c.columns)) |
                             Sdcr::nr.of(static_cast<uint32_t>(c.rows)) |
                             Sdcr::mwid.of(static_cast<uint32_t>(c.width)) |
                             Sdcr::nb.of(static_cast<uint32_t>(c.internal_banks)) |
                             Sdcr::cas.of(static_cast<uint32_t>(c.cas)) |
                             (c.write_protect ? Sdcr::wp : 0u);
        const uint32_t shared = Sdcr::sdclk.of(static_cast<uint32_t>(c.clock)) |
                                (c.read_burst ? Sdcr::rburst : 0u) |
                                Sdcr::rpipe.of(static_cast<uint32_t>(c.read_pipe));
        // Bank 1 carries both halves in one store; bank 2 keeps its own
        // and puts the shared three where the silicon reads them.
        if constexpr (bank == 1u) {
            regs().SDCR[0] = own | shared;
        } else {
            regs().SDCR[1] = own;
            regs().SDCR[0] = (regs().SDCR[0] & ~(Sdcr::sdclk | Sdcr::rburst |
                                                 Sdcr::rpipe)) |
                             shared;
        }
        return true;
    }

    /// SDTRx from a timing, with TRP and TRC going into SDTR1 whichever
    /// bank this is. The fields hold one less than the cycle count.
    static bool timing(const SdramTiming& t) {
        if (!sdram_timing_valid(t)) {
            return false;
        }
        Fmc::clock(true);
        const uint32_t own =
            Sdtr::tmrd.of(static_cast<uint32_t>(t.load_mode_to_active - 1u)) |
            Sdtr::txsr.of(static_cast<uint32_t>(t.exit_self_refresh - 1u)) |
            Sdtr::tras.of(static_cast<uint32_t>(t.self_refresh - 1u)) |
            Sdtr::twr.of(static_cast<uint32_t>(t.write_recovery - 1u)) |
            Sdtr::trcd.of(static_cast<uint32_t>(t.row_to_column - 1u));
        const uint32_t shared =
            Sdtr::trc.of(static_cast<uint32_t>(t.row_cycle - 1u)) |
            Sdtr::trp.of(static_cast<uint32_t>(t.row_precharge - 1u));
        if constexpr (bank == 1u) {
            regs().SDTR[0] = own | shared;
        } else {
            regs().SDTR[1] = own;
            regs().SDTR[0] = (regs().SDTR[0] & ~(Sdtr::trc | Sdtr::trp)) | shared;
        }
        return true;
    }

    /// SDCRx and SDTRx as they stand, for a program that wants to check
    /// what a previous stage left (and for a suite that measures it).
    static uint32_t control_word() { Fmc::clock(true); return regs().SDCR[bank - 1u]; }
    static uint32_t timing_word() { Fmc::clock(true); return regs().SDTR[bank - 1u]; }

    /// SDCRx.WP alone: a bank made read-only without disturbing the
    /// geometry. A write to a protected bank is ignored AND raises an
    /// AHB error (37.3), which on the CPU is a hard fault.
    static void write_protect(bool on) {
        Fmc::clock(true);
        if (on) {
            regs().SDCR[bank - 1u] |= Sdcr::wp;
        } else {
            regs().SDCR[bank - 1u] &= ~Sdcr::wp;
        }
    }
    static bool write_protect() {
        Fmc::clock(true);
        return (regs().SDCR[bank - 1u] & Sdcr::wp) != 0u;
    }

    // ---- the command machine (37.7.3, 37.7.5) ----------------------------------

    static bool busy() { return (regs().SDSR & Sdsr::busy) != 0u; }

    /// Spin until the controller will take another command. False on a
    /// time-out, which is a broken block and not a slow one.
    static bool wait_ready(uint32_t spins = busy_spins) {
        Fmc::clock(true);
        for (uint32_t i = 0; i < spins; ++i) {
            if (!busy()) {
                return true;
            }
        }
        return false;
    }

    /// One SDCMR store, bracketed by the two BUSY waits the register
    /// needs: one so the previous command has finished, one so the
    /// caller knows this one has. `refresh_cycles` is read for the
    /// auto-refresh command alone and `mode_register` for the load-mode
    /// one; both are refused out of range whichever command it is,
    /// because a field that reaches the register is a field that must
    /// be legal.
    static bool command(SdramCommand mode, uint8_t refresh_cycles = 1,
                        uint16_t mode_register = 0, bool both_banks = false) {
        if (refresh_cycles < 1u || refresh_cycles > 15u) {
            return false;
        }
        if (mode_register > 0x1FFFu) {
            return false;
        }
        if (static_cast<uint8_t>(mode) > 6u) {
            return false;   // MODE = 111 reserved
        }
        if (!wait_ready()) {
            return false;
        }
        const uint32_t targets =
            both_banks ? (Sdcmr::ctb1.mask | Sdcmr::ctb2.mask)
                       : (bank == 1u ? Sdcmr::ctb1.mask : Sdcmr::ctb2.mask);
        regs().SDCMR = Sdcmr::mode.of(static_cast<uint32_t>(mode)) | targets |
                       Sdcmr::nrfs.of(static_cast<uint32_t>(refresh_cycles - 1u)) |
                       Sdcmr::mrd.of(static_cast<uint32_t>(mode_register));
        return wait_ready();
    }

    /// Where this bank is, out of SDSR.
    static SdramState state() {
        Fmc::clock(true);
        const uint32_t s = regs().SDSR;
        return static_cast<SdramState>(bank == 1u ? Sdsr::modes1.in(s) : Sdsr::modes2.in(s));
    }

    /// The two low-power modes and the way back. In self refresh the
    /// device keeps itself alive with no clock; in power down the
    /// CONTROLLER keeps refreshing it, leaving power down for each
    /// refresh and returning. Either is left by the first access to the
    /// bank as well as by normal() - the silicon wakes the device
    /// itself and the access simply costs more.
    static bool self_refresh(bool both_banks = false) {
        return command(SdramCommand::self_refresh, 1, 0, both_banks);
    }
    static bool power_down(bool both_banks = false) {
        return command(SdramCommand::power_down, 1, 0, both_banks);
    }
    static bool normal(bool both_banks = false) {
        return command(SdramCommand::normal, 1, 0, both_banks);
    }

    // ---- the refresh timer (37.7.5) ---------------------------------------------

    /// SDRTR.COUNT: memory clock cycles between auto-refresh requests,
    /// 41..8191. Refuses the value 37.7.5 forbids for the timings in
    /// force, which is why this takes them.
    static bool refresh_rate(uint32_t count, const SdramTiming& t) {
        if (!sdram_refresh_count_valid(count) || count == sdram_forbidden_count(t)) {
            return false;
        }
        return refresh_rate(count);
    }

    /// The same without the forbidden-value check, for a caller that has
    /// made it itself (initialize() has).
    ///
    /// A COUNT BELOW THE FLOOR IS NOT A WAY TO STOP THE REFRESH.
    /// 37.7.5 says "if the value programmed in the register is 0, no
    /// refresh is carried out", and the STM32F4's silicon does not do that:
    /// a store of 0 into COUNT reads back as 40 and the timer keeps
    /// running at that rate (measured; docs/stm32f4/fmc.md). Anything
    /// below 41 is refused here so that no program can be built on the
    /// sentence; neither this nor memory_clock(off) leaves a device
    /// unrefreshed - only the block's reset does (memory_clock() below).
    static bool refresh_rate(uint32_t count) {
        if (!sdram_refresh_count_valid(count)) {
            return false;
        }
        Fmc::clock(true);
        regs().SDRTR = (regs().SDRTR & ~Sdrtr::count) |
                       Sdrtr::count.of(count);
        return true;
    }

    static uint32_t refresh_rate() {
        Fmc::clock(true);
        return Sdrtr::count.in(regs().SDRTR);
    }

    /// SDCR1.SDCLK, the memory clock, for BOTH banks. 37.7.5 asks for a
    /// PALL before the field changes and this issues it; it also says
    /// the device must be RE-INITIALIZED after the change, which this
    /// does not do - `initialize()` is that, and whether the contents
    /// are worth keeping across it is the caller's question.
    ///
    /// SdramClock::off IS NOT A WAY TO STOP THE REFRESH. The field
    /// reads back cleared and 37.7.5 calls it "SDCLK clock disabled",
    /// but FMC_SDCLK's pad goes on toggling with it clear (measured;
    /// docs/stm32f4/fmc.md), so the refresh timer - which counts on
    /// that clock - goes on counting. Only the block's own reset
    /// (FmcV1::reset()) leaves the device unclocked and unrefreshed.
    ///
    /// The PALL goes to this bank alone. With a device on each bank version
    /// 2's manual wants it sent to both at once, "otherwise the command is
    /// ignored" (RM0386 12.8.5): there a program calls
    /// command(SdramCommand::precharge_all, 1, 0, true) first.
    static bool memory_clock(SdramClock c) {
        const uint8_t code = static_cast<uint8_t>(c);
        if (code == 1u || code > 3u) {
            return false;
        }
        Fmc::clock(true);
        if (!command(SdramCommand::precharge_all)) {
            return false;
        }
        regs().SDCR[0] = (regs().SDCR[0] & ~Sdcr::sdclk) |
                         Sdcr::sdclk.of(static_cast<uint32_t>(c));
        return true;
    }

    static SdramClock memory_clock() {
        Fmc::clock(true);
        return static_cast<SdramClock>(Sdcr::sdclk.in(regs().SDCR[0]));
    }

    /// SDRTR.REIE: an interrupt on the block's line when a refresh request
    /// arrives with the previous one unserved.
    static void refresh_interrupt(bool on) {
        Fmc::clock(true);
        if (on) {
            regs().SDRTR |= Sdrtr::reie;
        } else {
            regs().SDRTR &= ~Sdrtr::reie;
        }
    }
    static bool refresh_interrupt() {
        Fmc::clock(true);
        return (regs().SDRTR & Sdrtr::reie) != 0u;
    }

    /// SDSR.RE - a refresh request that arrived before the previous one
    /// was served. It says the rate is too fast for the traffic, not
    /// that data was lost.
    static bool refresh_error() { return (regs().SDSR & Sdsr::re) != 0u; }

    /// SDRTR.CRE is write-only and sits in the register that holds
    /// COUNT, so clearing the flag means storing COUNT back - AND THE
    /// TIMER RESTARTS COUNTING FROM IT (37.7.5: "As soon as the
    /// FMC_SDRTR register is programmed, the timer starts counting").
    /// There is no other way to clear RE, so a program that clears it
    /// often postpones a refresh each time.
    static void clear_refresh_error() {
        Fmc::clock(true);
        regs().SDRTR = regs().SDRTR | Sdrtr::cre;
    }

    /// The ISR body for the block's line: answers whether the refresh error
    /// was this interrupt's cause and clears it. The vector is shared
    /// with the NAND banks, so an app that has both calls both bodies.
    [[gnu::always_inline]] static bool refresh_isr() {
        if (!refresh_error()) {
            return false;
        }
        clear_refresh_error();
        return true;
    }

    // ---- the power-up sequence (37.7.3) ------------------------------------------

    /// The whole of 37.7.3 in one verb: the geometry and the timings,
    /// the clock started, the prescribed delay, PALL, the auto-refresh
    /// burst, the device's mode register and the refresh rate. Answers
    /// false - having written whatever it got to - the moment a step is
    /// refused or the controller stops answering; the caller must not
    /// touch the window after that.
    ///
    /// `clock` is the CORE clock, used for the power-up delay alone; the
    /// memory clock is HCLK over SdramConfig::clock and nothing here
    /// needs to know it. The delay is spun, not slept, so this runs
    /// before SysTick and before the kernel. A setup verb, main context;
    /// it masks nothing, and each command's wait is wait_ready()'s
    /// bounded spin. The pads must already be the block's.
    ///
    /// A DynamicClock is refused at compile time: the timing words and the
    /// refresh count are counts of the memory clock, a fixed fraction of
    /// HCLK (37.7.5: FMC_SDTR's fields, FMC_SDRTR's COUNT), so a change of
    /// HCLK changes every one of them in time, and SDCLK "allow[s]
    /// disabling the clock before changing the frequency. In this case the
    /// SDRAM must be re-initialized" (FMC_SDCR's SDCLK).
    template <typename Clock>
    static bool initialize(Clock clock, const SdramConfig& c, const SdramTiming& t,
                           const SdramInit& init) {
        static_assert(Clock::is_static,
                      "brio Sdram: a DynamicClock is refused - the SDRAM timing words and the "
                      "refresh count are counts of the memory clock, a fraction of HCLK, so a "
                      "clock round would change every one in time, and RM0090 37.7.5 asks for "
                      "the memory re-initialized after a change of its clock; run the SDRAM "
                      "under a static Clock");
        if (!sdram_config_valid(c) || !sdram_timing_valid(t) || !sdram_init_valid(init, t)) {
            return false;
        }
        if (c.clock == SdramClock::off) {
            return false;   // step 3 has nothing to deliver
        }
        Fmc::clock(true);
        if (!configure(c) || !timing(t)) {
            return false;   // steps 1 and 2
        }
        if (!command(SdramCommand::clock_enable, 1, 0, init.both_banks)) {
            return false;   // step 3
        }
        // Step 4. The floor is a whole number of core cycles per
        // microsecond rounded UP, so the wait is never short.
        const uint32_t per_us = clock_hz(clock) / 1'000'000u + 1u;
        Fmc::spin_at_least(per_us * init.power_up_us);
        if (!command(SdramCommand::precharge_all, 1, 0, init.both_banks)) {
            return false;   // step 5
        }
        if (!command(SdramCommand::auto_refresh, init.refresh_cycles, 0, init.both_banks)) {
            return false;   // step 6
        }
        if (!command(SdramCommand::load_mode, 1, init.mode_register, init.both_banks)) {
            return false;   // step 7
        }
        if (init.refresh_count != 0u && !refresh_rate(init.refresh_count)) {
            return false;   // step 8
        }
        return true;
    }
};

// =============================================================================
// The NOR Flash / PSRAM / SRAM controller (37.5)
// =============================================================================

/// One of the four static banks (the manual's "bank 1, NOR/PSRAM 1 to 4"),
/// each with its own chip select FMC_NE1..4, its own 64 MB window and its own
/// three registers.
///
/// No access through these windows has been measured: no board brio is tested
/// on carries a static memory. The register set is complete and the chapter's
/// refusals are code, but a timing that satisfies them is still only a timing
/// that satisfies them.
template <FmcV1Chip C, uint8_t bank>
class FmcV1NorPsram {
public:
    static_assert(bank >= 1u && bank <= 4u,
                  "brio FmcNorPsram: FMC bank 1 has four sub-banks, 1..4 (FMC_NE1..NE4)");
    static_assert(C::present, "brio FmcNorPsram: this device has no FMC");

    FmcV1NorPsram() = delete;

    using Fmc = FmcV1<C>;
    using Regs = typename C::Regs;
    using Bcr1 = typename Regs::Bcr1;
    using Bcr = typename Regs::Bcr;
    using Btr = typename Regs::Btr;
    using Bwtr = typename Regs::Bwtr;

    static constexpr uint32_t base = C::static_window(bank);
    static constexpr uint32_t window_bytes = fmc_static_window_bytes;

    template <typename T>
    static volatile T* at(uint32_t byte_offset = 0) {
        return reinterpret_cast<volatile T*>(uintptr_t{base} + byte_offset);
    }

    static auto& regs() { return C::regs(); }

    // ---- configuration ------------------------------------------------------------

    /// BCRx from a description, WITH THE BANK LEFT DISABLED: a window
    /// that answers before its timings are written is a window that can
    /// hang on a device that is not there. enable() is the separate
    /// step, after timing().
    ///
    /// CCLKEN is bank 1's field for all four banks, so this refuses it
    /// on banks 2..4 rather than writing a bit the silicon ignores.
    static bool configure(const StaticConfig& c) {
        if (!fmc_v1_static_config_ok(c, bank, Regs::has_wrapmod)) {
            return false;
        }
        Fmc::clock(true);
        uint32_t v = kept(Bcr::reg) |
                     Bcr1::mtyp.of(static_cast<uint32_t>(c.memory)) |
                     Bcr1::mwid.of(static_cast<uint32_t>(c.width)) |
                     Bcr1::cpsize.of(static_cast<uint32_t>(c.page_size)) |
                     (c.multiplexed ? Bcr1::muxen : 0u) |
                     (c.flash_access ? Bcr1::faccen : 0u) |
                     (c.writable ? Bcr1::wren : 0u) |
                     (c.burst_read ? Bcr1::bursten : 0u) |
                     (c.burst_write ? Bcr1::cburstrw : 0u) |
                     (c.wait_enable ? Bcr1::waiten : 0u) |
                     (c.wait_timing == WaitTiming::during ? Bcr1::waitcfg : 0u) |
                     (c.wait_polarity == WaitPolarity::active_high ? Bcr1::waitpol : 0u) |
                     (c.async_wait ? Bcr1::asyncwait : 0u) |
                     (c.extended_mode ? Bcr1::extmod : 0u);
        if constexpr (Regs::has_wrapmod) {
            v |= c.wrapped_burst ? Bcr1::wrapmod : 0u;
        }
        if constexpr (bank == 1u) {
            v |= c.continuous_clock ? Bcr1::cclken : 0u;
        }
        control() = v;
        return true;
    }

    /// BTRx: the READ timings, and the only ones when the extended mode
    /// is off. ACCMOD is written whatever the mode - the silicon reads
    /// it only under EXTMOD, and a field that describes the intent is
    /// worth more than a field left at its reset value.
    static bool timing(const StaticTiming& t, const StaticConfig& c) {
        if (!static_timing_valid(t, c)) {
            return false;
        }
        Fmc::clock(true);
        regs().BANK[bank - 1u].BTR =
            Btr::addset.of(static_cast<uint32_t>(t.address_setup)) |
            Btr::addhld.of(static_cast<uint32_t>(t.address_hold)) |
            Btr::datast.of(static_cast<uint32_t>(t.data_phase)) |
            Btr::busturn.of(static_cast<uint32_t>(t.bus_turnaround)) |
            Btr::clkdiv.of(static_cast<uint32_t>(t.clock_divide - 1u)) |
            Btr::datlat.of(static_cast<uint32_t>(t.data_latency - 2u)) |
            Btr::accmod.of(static_cast<uint32_t>(t.access));
        return true;
    }

    /// BWTRx: the WRITE timings, read only while BCRx.EXTMOD is set.
    /// The register has no CLKDIV and no DATLAT - a synchronous write
    /// takes bank 1's - so those two fields of the argument are ignored
    /// here and not silently written somewhere else.
    static bool write_timing(const StaticTiming& t, const StaticConfig& c) {
        if (!static_timing_valid(t, c)) {
            return false;
        }
        Fmc::clock(true);
        regs().WRITE[bank - 1u].BWTR =
            kept(Bwtr::reg) |
            Bwtr::addset.of(static_cast<uint32_t>(t.address_setup)) |
            Bwtr::addhld.of(static_cast<uint32_t>(t.address_hold)) |
            Bwtr::datast.of(static_cast<uint32_t>(t.data_phase)) |
            Bwtr::busturn.of(static_cast<uint32_t>(t.bus_turnaround)) |
            Bwtr::accmod.of(static_cast<uint32_t>(t.access));
        return true;
    }

    // ---- the enable ----------------------------------------------------------------

    /// BCRx.MBKEN. Bank 1 comes out of reset ENABLED (its BCR1 resets to
    /// 0x0000 30DB) and banks 2..4 disabled; nothing reaches a pad until
    /// the AHB3 gate is open, so "enabled" out of reset costs nothing
    /// until Fmc::clock(true).
    static void enable() {
        Fmc::clock(true);
        control() |= Bcr1::mbken;
    }
    static void disable() {
        Fmc::clock(true);
        control() &= ~Bcr1::mbken;
    }
    static bool enabled() {
        Fmc::clock(true);
        return (control() & Bcr1::mbken) != 0u;
    }

    static uint32_t control_word() { Fmc::clock(true); return control(); }
    static uint32_t timing_word() { Fmc::clock(true); return regs().BANK[bank - 1u].BTR; }
    static uint32_t write_timing_word() {
        Fmc::clock(true);
        return regs().WRITE[bank - 1u].BWTR;
    }

private:
    static auto& control() { return regs().BANK[bank - 1u].BCR; }

    /// The reserved bits a reset leaves at 1 (BCR's bit 7, BWTR's 27 to 20): a
    /// store keeps them, since a reserved bit "must be kept at reset value".
    static constexpr uint32_t kept(const Register& reg) { return reg.reset & ~reg.defined(); }
};

// ---- the two tasks over it -------------------------------------------------------

/// An asynchronous SRAM (or ROM) on sub-bank `bank`: the memory type
/// pinned, no burst of any kind, and one timing to state. `read` is what
/// BTRx gets; pass a second timing to run the extended mode with its own
/// write timings.
template <FmcV1Chip C, uint8_t bank>
struct FmcV1Sram {
    using Resource = FmcV1NorPsram<C, bank>;

    FmcV1Sram() = delete;

    static constexpr uint32_t base = Resource::base;

    template <typename T>
    static volatile T* at(uint32_t byte_offset = 0) {
        return Resource::template at<T>(byte_offset);
    }

    static bool init(StaticWidth width, const StaticTiming& read) {
        const StaticConfig c{.memory = StaticMemory::sram, .width = width};
        return start(c, read, read);
    }

    static bool init(StaticWidth width, const StaticTiming& read, const StaticTiming& write) {
        const StaticConfig c{.memory = StaticMemory::sram, .width = width, .extended_mode = true};
        return start(c, read, write);
    }

    /// MBKEN cleared: the window stops answering. The timings and the
    /// description stay where init() put them - a bank re-enabled is
    /// the same bank, and Fmc::reset() is what wipes the block.
    static void release() {
        Resource::disable();
    }

private:
    static bool start(const StaticConfig& c, const StaticTiming& read,
                      const StaticTiming& write) {
        if (!Resource::configure(c) || !Resource::timing(read, c)) {
            return false;
        }
        if (c.extended_mode && !Resource::write_timing(write, c)) {
            return false;
        }
        Resource::enable();
        return true;
    }
};

/// A NOR flash on sub-bank `bank`: MTYP = NOR, FACCEN on (without it
/// every access to the bank is an AHB error), and the choice this device
/// really has - asynchronous, or the synchronous burst read whose data
/// latency and clock divider are BTRx's.
template <FmcV1Chip C, uint8_t bank>
struct FmcV1Nor {
    using Resource = FmcV1NorPsram<C, bank>;

    FmcV1Nor() = delete;

    static constexpr uint32_t base = Resource::base;

    template <typename T>
    static volatile T* at(uint32_t byte_offset = 0) {
        return Resource::template at<T>(byte_offset);
    }

    /// Asynchronous, non-multiplexed - the plain memory-mapped flash.
    static bool init(StaticWidth width, const StaticTiming& read) {
        const StaticConfig c{.memory = StaticMemory::nor, .width = width};
        return start(c, read);
    }

    /// Asynchronous with the address and data lines shared, which is how
    /// most NOR parts of this size are wired. ADDSET must be at least 1
    /// here and static_timing_valid() enforces it.
    static bool init_multiplexed(StaticWidth width, const StaticTiming& read) {
        const StaticConfig c{
            .memory = StaticMemory::nor, .width = width, .multiplexed = true};
        return start(c, read);
    }

    /// The synchronous burst read of 37.5.5: BURSTEN on, the clock
    /// divider and the data latency taken from `read`. WAITEN stays on
    /// and the polarity active high - ES0206 2.3.2 and 2.3.9.
    static bool init_burst(StaticWidth width, const StaticTiming& read) {
        const StaticConfig c{.memory = StaticMemory::nor, .width = width, .burst_read = true};
        return start(c, read);
    }

    /// MBKEN cleared; the description and the timings stay.
    static void release() { Resource::disable(); }

private:
    static bool start(const StaticConfig& c, const StaticTiming& read) {
        if (!Resource::configure(c) || !Resource::timing(read, c)) {
            return false;
        }
        Resource::enable();
        return true;
    }
};

} // namespace brio
