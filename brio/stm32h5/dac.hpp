/*
 * dac.hpp
 *
 * The STM32H5's digital-to-analog converter (RM0481 ch. 30): what a
 * program uses for an analog output - a voltage on PA4 or PA5, a waveform
 * played from a table by a GPDMA channel, a triangle or a noise the
 * converter makes itself, a level held on a capacitor through Stop. `Dac`
 * is the converter, a monostate resource (static members only, nothing to
 * instantiate): DAC1 is the one instance on every RM0481 class, two
 * channels, DAC1_OUT1 on PA4 and DAC1_OUT2 on PA5 (table 303).
 *
 * The smallest use, a voltage on PA4 - the setup once, then a write per
 * level (`clock` the board's clock object; docs/stm32h5/dac.md has the
 * same two functions with the code computed from millivolts):
 *
 *   bool dac_setup() {
 *       if (!brio::Dac::init(clock)) {                 // the gate, HFSEL
 *           return false;                              // ES0565 2.2.31's clock
 *       }
 *       brio::Dac::claim_pad(0);                       // PA4 to analog
 *       return brio::Dac::configure(0, {})             // the pad, buffered
 *              && brio::Dac::enable(0, true);          // waits DAC1RDY
 *   }
 *   bool set_code(uint16_t code) { return brio::Dac::write(0, code); }   // 0..4095
 *
 * configure() refuses an enabled channel, so the setup is not repeated for
 * a new level: write() alone changes it, from any context.
 *
 * Which context may call what. init(), release(), configure(), enable(),
 * calibrate(), sample_hold(), hold_clock() and claim_stream() are SETUP
 * verbs: main(), or one active object's handler (an active object is a
 * brio task the kernel serves one event at a time); they are
 * read-modify-writes of DAC_CR, DAC_MCR, DAC_CCR or the RCC, and enable()
 * and calibrate() wait, bounded (enable() for DACxRDY, calibrate() for
 * tTRIM on each of 32 codes, through delay_us - SysTick must be counting).
 * The data verbs - write(), write_left(), write8(), write_dual(),
 * write_double() and trigger() - are one store each, the readbacks one
 * load, legal from any context. isr() is the body of the converter's
 * vector. Nothing here masks interrupts. A table a stream plays is the
 * program's, lent to the channel until stop.
 *
 * Six facts of this silicon shape the file.
 *
 * 1. Channels count from 0 here, from 1 in the manual: `ch = 0` is DAC
 *    channel1 / DAC1_OUT1 / PA4, `ch = 1` channel2 / DAC1_OUT2 / PA5 - as
 *    every channel verb of this stratum counts (stm32h5/tim.hpp).
 *
 * 2. On the H562 and H563 the pad is the only way out. DAC_MCR.MODEx's
 *    codes 001, 011, 101 and 111 - the on-chip connections other STM32
 *    DACs have - are "Reserved" in RM0481 (30.7.16), and table 282 wires
 *    the DAC's outputs only to ADC3, which these parts lack: there the ADC
 *    reads the DAC through the shared pad (ADC1 and ADC2's channels 18 and
 *    19, DS14258's map). On the H543/553 ADC3 reads the two outputs on its
 *    channels 18 and 19; the manual does not say through which MODE code,
 *    and DS14258 table 98 still lists a code 111 "internal connection
 *    only" that 30.7.16 reserves - the driver follows the reference
 *    manual, and configure() refuses a reserved mode rather than write it.
 *
 * 3. The data register is not the output register. A write lands in
 *    DAC_DHRx and reaches DAC_DORx one dac_hclk cycle later with no
 *    trigger, three cycles after a hardware trigger (30.4.6), one after a
 *    software trigger (30.4.8): output() reads DOR, code() what was asked.
 *    And the DOR update rate is limited by the interface (table 308): at
 *    an HCLK of 160 MHz or more HFSEL must be 0b10, the DOR updated at most
 *    once in 7 AHB cycles (at 250 MHz, the bench's clock) - init() sets
 *    HFSEL from the clock, every time.
 *
 * 4. A trigger is an edge, and the first datum must precede it (30.4.9):
 *    with DMA "the very first data has to be written to the DAC_DHRx
 *    before the first trigger event occurs", because the transfer to DOR
 *    happens before the request. The request is not queued: a trigger
 *    that arrives before the DMA has answered the last one sets DMAUDRx,
 *    and "the DAC channelx continues to convert old data" - the underrun,
 *    whose recovery is the DMA channel and the converter both restarted
 *    (underrun(), restart through stop and claim_stream again).
 *
 * 5. The wave generators need a trigger (WAVEx "only used if TENx = 1",
 *    30.7.1) and their amplitude is fixed before the enable (30.4.11):
 *    configure() refuses a wave without a trigger and writes MAMP with
 *    EN clear.
 *
 * 6. The output buffer's offset is factory-trimmed (DAC_CCR.OTRIMx, loaded
 *    at reset) for conditions the bench may not have; calibrate() runs
 *    30.4.13's user trimming - the buffer as a comparator against VREF+/2,
 *    OTRIM swept up from 0 until CAL_FLAG rises, tTRIM (50 us, DS14258
 *    table 98) between a code and its read - and returns the code found.
 *
 * The reference is stm32h5/vref.hpp's `Ref`: the output is VREF+ x DOR /
 * 4096 (30.4.7), and on both bench boards VREF+ is VDDA. A buffered
 * output swings from 0.2 V to VDDA - 0.2 V (DS14258 table 98); an
 * unbuffered one reaches the rails but has 10.3 to 16 kOhm of output
 * impedance (table 98's RO), so it wants a high-impedance load. Each
 * enabled channel also draws about 170 uA from VREF+ buffered, 160
 * unbuffered (table 98's IDDV(DAC), typical): on a board that feeds VREF+ through a resistor, the
 * reference the ADC measures against moves when the DAC is enabled
 * (docs/stm32h5/adc.md, letter h).
 *
 * Errata, ES0565 Rev 9: no DAC item in its own section; the system's
 * 2.2.31 - "the DAC output voltage might be incorrect when the DAC kernel
 * clock is different from rcc_hclk ... or sys_ck" - is answered from both
 * sides of RCC_CCIPR5.ADCDACSEL, which the ADCs share: init() refuses
 * while the field names another source, and stm32h5/adc.hpp's
 * AdcCommon::clock() refuses another source while a DAC channel is
 * enabled. Security and privilege
 * attributes are out of this stratum, and the H503 and the H5Ex/H5Fx,
 * whose manuals were not read, refuse the converter by name.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <optional>
#include <span>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "util/analog.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// DAC_CR.TSELx (30.7.1, table 306): the triggers by the code that selects
/// them. 9 and 10 carry nothing; 14 and 15 (PLAY) exist on the H543/553
/// alone (stm32h5/device_tables.hpp's play_triggers).
enum class DacTrigger : uint8_t {
    software = 0,
    tim1_trgo = 1, tim2_trgo = 2, tim4_trgo = 3, tim5_trgo = 4, tim6_trgo = 5, tim7_trgo = 6,
    tim8_trgo = 7, tim15_trgo = 8, lptim1_ch1 = 11, lptim2_ch1 = 12, exti9 = 13,
    play_out11 = 14, play_out12 = 15,
};

constexpr bool dac_trigger_valid(DacTrigger t) {
    const uint8_t v = static_cast<uint8_t>(t);
    return v <= 8u || (v >= 11u && v <= 13u) || ((v == 14u || v == 15u) && play_triggers);
}

/// DAC_MCR.MODEx (30.7.16): the four codes this part implements - the pad
/// with or without the buffer, in normal or in sample-and-hold mode (fact
/// 2: the on-chip connections are reserved here).
enum class DacMode : uint8_t {
    pad_buffered = 0,
    pad_unbuffered = 2,
    sample_hold_buffered = 4,
    sample_hold_unbuffered = 6,
};

constexpr bool dac_mode_valid(DacMode m) { return (static_cast<uint8_t>(m) & 1u) == 0u && static_cast<uint8_t>(m) <= 6u; }
constexpr bool dac_mode_buffered(DacMode m) { return (static_cast<uint8_t>(m) & 2u) == 0u; }
constexpr bool dac_mode_sample_hold(DacMode m) { return (static_cast<uint8_t>(m) & 4u) != 0u; }

/// DAC_CR.WAVEx: no wave, the LFSR's noise (30.4.10) or the triangle
/// (30.4.11).
enum class DacWave : uint8_t { none = 0, noise = 1, triangle = 2 };

/// MAMPx's meaning: the triangle's peak, 2^(m+1) - 1 (1 .. 4095).
constexpr uint16_t dac_wave_amplitude(uint8_t mamp) {
    return static_cast<uint16_t>((1u << ((mamp > 11u ? 11u : mamp) + 1u)) - 1u);
}

/// RCC_CCIPR5.DACSEL (11.8.44): the sample-and-hold clock, dac_hold_ck.
enum class DacHoldClock : uint8_t { lse = 0, lsi = 1 };

/// One channel's configuration (DAC_CR's half, DAC_MCR's half).
struct DacChannelConfig {
    DacMode mode = DacMode::pad_buffered;
    bool trigger_enable = false;                 ///< TENx: DOR follows the trigger, not the write
    DacTrigger trigger = DacTrigger::software;   ///< TSELx
    DacWave wave = DacWave::none;                ///< WAVEx, needs the trigger
    uint8_t amplitude = 0;                       ///< MAMPx, 0..11
    bool dma = false;                            ///< DMAENx: a request at every hardware trigger
    bool dma_double = false;                     ///< DMADOUBLEx: two samples a request (30.4.9)
    bool signed_format = false;                  ///< SINFORMATx: the MSB inverted on the way to DOR
    bool underrun_interrupt = false;             ///< DMAUDRIEx
};

/// The rules of 30.4.9..30.4.12 as arithmetic: a mode this part has, a
/// valid trigger, a wave only with the trigger, an amplitude of 0..11, a
/// DMA request only with a hardware trigger (a software one raises none,
/// 30.4.9), and the double-data mode only with the DMA.
constexpr bool dac_channel_config_valid(const DacChannelConfig& c) {
    if (!dac_mode_valid(c.mode) || !dac_trigger_valid(c.trigger) || c.amplitude > 11u ||
        static_cast<uint8_t>(c.wave) > 2u) {
        return false;
    }
    if (c.wave != DacWave::none && !c.trigger_enable) {
        return false;
    }
    if (c.dma && (!c.trigger_enable || c.trigger == DacTrigger::software)) {
        return false;
    }
    if (c.dma_double && !c.dma) {
        return false;
    }
    return true;
}

/// DAC_SR's flags (30.7.14), at their positions for channel `ch`.
struct DacFlag {
    static constexpr uint32_t ready(uint8_t ch) { return ch == 0u ? DAC_SR_DAC1RDY : DAC_SR_DAC2RDY; }
    static constexpr uint32_t underrun(uint8_t ch) { return ch == 0u ? DAC_SR_DMAUDR1 : DAC_SR_DMAUDR2; }
    static constexpr uint32_t calibration(uint8_t ch) { return ch == 0u ? DAC_SR_CAL_FLAG1 : DAC_SR_CAL_FLAG2; }
    static constexpr uint32_t sample_time_busy(uint8_t ch) { return ch == 0u ? DAC_SR_BWST1 : DAC_SR_BWST2; }
    static constexpr uint32_t double_b(uint8_t ch) { return ch == 0u ? DAC_SR_DORSTAT1 : DAC_SR_DORSTAT2; }
};

/// DAC_MCR.HFSEL for an AHB clock: 0b10 from 160 MHz, 0b01 from 80 MHz,
/// else 0b00. Table 308 says ">= 80 MHz" and ">= 160 MHz" where 30.7.16 says
/// "> 80" and "> 160": at exactly 80 or 160 MHz the higher code is taken,
/// the slower update rate, which is legal either way.
constexpr uint32_t dac_hfsel(uint32_t hclk_hz) {
    return hclk_hz >= 160'000'000u ? 2u : (hclk_hz >= 80'000'000u ? 1u : 0u);
}

/// Table 308: the AHB cycles between two DOR updates at that HFSEL - 3, 5
/// or 7.
constexpr uint8_t dac_update_cycles(uint32_t hclk_hz) {
    return static_cast<uint8_t>(3u + 2u * dac_hfsel(hclk_hz));
}

// =============================================================================
// The converter
// =============================================================================

/**
 * The converter. A class template over the reserve's verdict so that the
 * refusal fires where `Dac` is USED on a part whose chapter was not read,
 * not where this header is merely included; `Dac` below is the name
 * programs write.
 */
template <bool known = analog_known>
class DacOn {
    static_assert(dac_present(), "brio Dac: the device header declares no DAC1");
    static_assert(known,
                  "brio Dac: this part's DAC is not RM0481's (the H503's RM0492, the H5Ex/H5Fx's): not "
                  "read, so refused");

public:
    DacOn() = delete;

    static constexpr uint8_t channels = 2;
    static constexpr uint32_t steps = 4096;
    static constexpr IRQn_Type irq() { return DAC1_IRQn; }
    static DAC_TypeDef& regs() { return *reinterpret_cast<DAC_TypeDef*>(DAC1_BASE); }

    /// Table 142's requests (2 and 3) and the registers a stream writes:
    /// the 12-bit right-aligned holding register, whose upper half is the
    /// second sample of the double-data mode (DACCxDHRB), and the dual one.
    static constexpr uint8_t dma_request(uint8_t ch) { return gpdma_dac_request(ch); }
    static volatile void* data_address(uint8_t ch) { return ch == 0u ? &regs().DHR12R1 : &regs().DHR12R2; }
    static volatile void* data_address_dual() { return &regs().DHR12RD; }

    /// The pad of a channel: PA4 or PA5 (table 303), bonded on every
    /// package of the H562.
    using Out1 = Pin<'A', 4>;
    using Out2 = Pin<'A', 5>;

    // ---- the gate, the clock -----------------------------------------------------------

    static void bus_clock(bool on) { Rcc::ahb2_clock(RCC_AHB2ENR_DAC1EN, on); }
    static bool bus_clock() { return Rcc::ahb2_clock(RCC_AHB2ENR_DAC1EN); }
    static void reset() { Rcc::ahb2_reset(RCC_AHB2RSTR_DAC1RST); }

    /// The gate opened and HFSEL written from the clock (fact 3). False -
    /// nothing else touched - while RCC_CCIPR5.ADCDACSEL names a kernel
    /// clock other than HCLK or SYSCLK (ES0565 2.2.31; the field is the
    /// ADCs' too). A setup verb.
    template <typename Clock>
    static bool init(Clock) {
        static_assert(Clock::is_static,
                      "brio Dac: a DynamicClock is refused - HFSEL is chosen for one AHB rate (fact 3) and "
                      "the DAC's kernel is HCLK or SYSCLK (ES0565 2.2.31); the DAC takes a static clock");
        if (Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3) > 1u) {
            return false;
        }
        if (!bus_clock()) {
            bus_clock(true);
        }
        regs().MCR = (regs().MCR & ~DAC_MCR_HFSEL) | (dac_hfsel(Clock::hclk_hz) << DAC_MCR_HFSEL_Pos);
        return true;
    }

    /// Both channels disabled, their DMA requests off; the gate stays open.
    static void release() {
        regs().CR = 0u;
    }

    static void claim_pad(uint8_t ch) {
        if (ch == 0u) {
            Out1::analog();
        } else {
            Out2::analog();
        }
    }

    // ---- configuration ----------------------------------------------------------------

    static constexpr bool channel_valid(uint8_t ch) { return ch < channels; }

    /**
     * Channel ch's configuration: MODE, DMADOUBLE and SINFORMAT in DAC_MCR,
     * TSEL, TEN, WAVE, MAMP, DMAEN and DMAUDRIE in DAC_CR - every one of
     * them with the channel disabled and out of calibration (MODEx "can be
     * written only when ... EN = 0 and CEN = 0"; TSEL "cannot be changed
     * when the ENx bit is set"; MAMP "configured before enabling"). False,
     * nothing written, on an enabled channel or a configuration
     * dac_channel_config_valid() refuses.
     */
    static bool configure(uint8_t ch, const DacChannelConfig& c) {
        if (!channel_valid(ch) || !dac_channel_config_valid(c) || enabled(ch) || calibrating(ch)) {
            return false;
        }
        DAC_TypeDef& r = regs();
        const uint32_t sh = shift(ch);
        const uint32_t mcr_mask = (DAC_MCR_MODE1 | DAC_MCR_DMADOUBLE1 | DAC_MCR_SINFORMAT1) << sh;
        const uint32_t mcr = (static_cast<uint32_t>(c.mode) << DAC_MCR_MODE1_Pos) |
                             (c.dma_double ? DAC_MCR_DMADOUBLE1 : 0u) | (c.signed_format ? DAC_MCR_SINFORMAT1 : 0u);
        r.MCR = (r.MCR & ~mcr_mask) | (mcr << sh);
        const uint32_t cr_mask = 0x3FFEu << sh;   // TEN, TSEL, WAVE, MAMP, DMAEN, DMAUDRIE (EN and CEN kept)
        const uint32_t cr = (c.trigger_enable ? DAC_CR_TEN1 : 0u) |
                            (static_cast<uint32_t>(c.trigger) << DAC_CR_TSEL1_Pos) |
                            (static_cast<uint32_t>(c.wave) << DAC_CR_WAVE1_Pos) |
                            (static_cast<uint32_t>(c.amplitude) << DAC_CR_MAMP1_Pos) |
                            (c.dma ? DAC_CR_DMAEN1 : 0u) | (c.underrun_interrupt ? DAC_CR_DMAUDRIE1 : 0u);
        r.CR = (r.CR & ~cr_mask) | (cr << sh);
        cfg_[ch] = c;
        return true;
    }
    static const DacChannelConfig& config(uint8_t ch) { return cfg_[ch < channels ? ch : 0u]; }

    /// ENx, and with `on` a wait for DACxRDY (tWAKEUP, 7.5 us at most in
    /// table 98) at most `spins` reads: "writing new data or asserting the
    /// trigger is not allowed when ENx bit is set while DACxRDY signal is
    /// reset" (30.4.4). False for a bad channel, a channel in calibration,
    /// or a ready flag that never rises.
    static bool enable(uint8_t ch, bool on, uint32_t spins = 0x40000u) {
        if (!channel_valid(ch) || calibrating(ch)) {
            return false;
        }
        DAC_TypeDef& r = regs();
        const uint32_t en = DAC_CR_EN1 << shift(ch);
        r.CR = on ? (r.CR | en) : (r.CR & ~en);
        if (!on) {
            return true;
        }
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.SR & DacFlag::ready(ch)) != 0u) {
                return true;
            }
        }
        return false;
    }
    static bool enabled(uint8_t ch) { return channel_valid(ch) && (regs().CR & (DAC_CR_EN1 << shift(ch))) != 0u; }
    static bool ready(uint8_t ch) { return channel_valid(ch) && (regs().SR & DacFlag::ready(ch)) != 0u; }
    static bool calibrating(uint8_t ch) {
        return channel_valid(ch) && (regs().CR & (DAC_CR_CEN1 << shift(ch))) != 0u;
    }

    // ---- data ---------------------------------------------------------------------------

    /// DAC_DHR12Rx: a 12-bit code, right-aligned. One store; false for a
    /// bad channel or a code past 4095.
    static bool write(uint8_t ch, uint16_t code) {
        if (!channel_valid(ch) || code > 0xFFFu) {
            return false;
        }
        (ch == 0u ? regs().DHR12R1 : regs().DHR12R2) = code;
        return true;
    }
    /// DAC_DHR12Lx: the code in bits 15:4 (a signed Q1.15 in signed
    /// format, its four low bits ignored).
    static bool write_left(uint8_t ch, uint16_t value) {
        if (!channel_valid(ch)) {
            return false;
        }
        (ch == 0u ? regs().DHR12L1 : regs().DHR12L2) = value;
        return true;
    }
    /// DAC_DHR8Rx: an 8-bit code, the DHR's top 8 bits.
    static bool write8(uint8_t ch, uint8_t code) {
        if (!channel_valid(ch)) {
            return false;
        }
        (ch == 0u ? regs().DHR8R1 : regs().DHR8R2) = code;
        return true;
    }
    /// DAC_DHR12RD: both channels in one store, for a synchronous update.
    static bool write_dual(uint16_t code0, uint16_t code1) {
        if (code0 > 0xFFFu || code1 > 0xFFFu) {
            return false;
        }
        regs().DHR12RD = static_cast<uint32_t>(code0) | (static_cast<uint32_t>(code1) << 16);
        return true;
    }
    /// The double-data mode's pair (DHR and DHRB, 30.4.9): `first` reaches
    /// DOR at the next trigger, `second` at the one after.
    static bool write_double(uint8_t ch, uint16_t first, uint16_t second) {
        if (!channel_valid(ch) || first > 0xFFFu || second > 0xFFFu) {
            return false;
        }
        (ch == 0u ? regs().DHR12R1 : regs().DHR12R2) = static_cast<uint32_t>(first) | (static_cast<uint32_t>(second) << 16);
        return true;
    }

    /// What was asked (DHRx, read back through DHR12Rx) and what is on the
    /// converter (DORx) - fact 3.
    static uint16_t code(uint8_t ch) {
        return static_cast<uint16_t>((ch == 0u ? regs().DHR12R1 : regs().DHR12R2) & 0xFFFu);
    }
    static uint16_t output(uint8_t ch) {
        return static_cast<uint16_t>((ch == 0u ? regs().DOR1 : regs().DOR2) & 0xFFFu);
    }

    /// SWTRIGx (30.7.2): DHR to DOR in one cycle, the bit cleared by the
    /// hardware after. Only with TENx set and TSELx = software.
    static bool trigger(uint8_t ch) {
        if (!channel_valid(ch)) {
            return false;
        }
        regs().SWTRIGR = 1u << ch;
        return true;
    }
    static void trigger_both() { regs().SWTRIGR = DAC_SWTRIGR_SWTRIG1 | DAC_SWTRIGR_SWTRIG2; }

    // ---- sample and hold (30.4.12) --------------------------------------------------------

    /// dac_hold_ck: RCC_CCIPR5.DACSEL - the LSE or the LSI, which must run
    /// for as long as a channel samples and holds. A setup verb.
    static void hold_clock(DacHoldClock c) {
        (void)Rcc::kernel_clock(5, RCC_CCIPR5_DACSEL_Pos, 1, static_cast<uint32_t>(c));
    }

    /**
     * The three phases in dac_hold_ck periods: sample (TSAMPLE, 0..1023, the
     * phase lasting TSAMPLE + 1 periods), hold (THOLD, 1..1023) and refresh
     * (TREFRESH, 1..255). THOLD and TREFRESH only with the channel disabled;
     * TSAMPLE then too, or while BWSTx is clear (its write synchronizes to
     * the slow clock in about three periods, 30.7.14). False otherwise, for
     * a value out of its field, or a bad channel.
     */
    static bool sample_hold(uint8_t ch, uint16_t sample, uint16_t hold, uint8_t refresh) {
        if (!channel_valid(ch) || sample > 0x3FFu || hold == 0u || hold > 0x3FFu || refresh == 0u ||
            enabled(ch) || calibrating(ch) || (regs().SR & DacFlag::sample_time_busy(ch)) != 0u) {
            return false;
        }
        DAC_TypeDef& r = regs();
        (ch == 0u ? r.SHSR1 : r.SHSR2) = sample;
        const uint32_t sh = shift(ch);
        r.SHHR = (r.SHHR & ~(0x3FFu << sh)) | (static_cast<uint32_t>(hold) << sh);
        r.SHRR = (r.SHRR & ~(0xFFu << sh)) | (static_cast<uint32_t>(refresh) << sh);
        return true;
    }

    // ---- the buffer's offset trimming (fact 6) ----------------------------------------------

    /// DAC_CCR.OTRIMx: the factory's value after reset, or the last
    /// calibrate() or set_trim().
    static uint8_t trim(uint8_t ch) {
        return static_cast<uint8_t>((regs().CCR >> shift(ch)) & DAC_CCR_OTRIM1);
    }
    /// Write a saved trim (5 bits) back; with the channel disabled.
    static bool set_trim(uint8_t ch, uint8_t value) {
        if (!channel_valid(ch) || value > 0x1Fu || enabled(ch)) {
            return false;
        }
        DAC_TypeDef& r = regs();
        r.CCR = (r.CCR & ~(DAC_CCR_OTRIM1 << shift(ch))) | (static_cast<uint32_t>(value) << shift(ch));
        return true;
    }

    /**
     * 30.4.13's user trimming on a disabled channel configured with the
     * buffer on: CENx set (the buffer then a comparator, disconnected from
     * the pad), OTRIM written from 0 upward, tTRIM waited (50 us at least,
     * DS14258 table 98), CAL_FLAGx read, until it reads 1 or the code
     * reaches 31; CENx cleared after. Returns the code it kept, or
     * nothing for a bad channel, an enabled one, an unbuffered mode, or a
     * wait that cannot run. Up to 32 x 50 us.
     */
    template <typename Clock>
    static std::optional<uint8_t> calibrate(Clock clock, uint8_t ch) {
        if (!channel_valid(ch) || enabled(ch) || !dac_mode_buffered(cfg_[ch].mode)) {
            return std::nullopt;
        }
        DAC_TypeDef& r = regs();
        const uint32_t sh = shift(ch);
        r.CR = r.CR | (DAC_CR_CEN1 << sh);
        uint8_t code = 0;
        for (;; ++code) {
            r.CCR = (r.CCR & ~(DAC_CCR_OTRIM1 << sh)) | (static_cast<uint32_t>(code) << sh);
            if (!delay_us(clock, 50)) {
                r.CR = r.CR & ~(DAC_CR_CEN1 << sh);
                return std::nullopt;
            }
            if ((r.SR & DacFlag::calibration(ch)) != 0u || code == 31u) {
                break;
            }
        }
        r.CR = r.CR & ~(DAC_CR_CEN1 << sh);
        return code;
    }

    // ---- flags, the vector body ---------------------------------------------------------------

    static uint32_t flags() { return regs().SR; }
    /// DMAUDRx (fact 4): a trigger arrived before the DMA answered the last
    /// request; the channel converts old data until restarted.
    static bool underrun(uint8_t ch) { return channel_valid(ch) && (regs().SR & DacFlag::underrun(ch)) != 0u; }
    static void clear_underrun(uint8_t ch) { regs().SR = DacFlag::underrun(ch); }
    /// Which of the double-data pair DOR holds (DORSTATx).
    static bool output_is_b(uint8_t ch) { return (regs().SR & DacFlag::double_b(ch)) != 0u; }

    /// The ISR body for DAC1's vector: the underrun flags armed in DAC_CR,
    /// found, cleared, handed back (DacFlag::underrun's positions).
    [[gnu::always_inline]] static uint32_t isr() {
        DAC_TypeDef& r = regs();
        const uint32_t cr = r.CR;
        const uint32_t armed = ((cr & DAC_CR_DMAUDRIE1) != 0u ? DAC_SR_DMAUDR1 : 0u) |
                               ((cr & DAC_CR_DMAUDRIE2) != 0u ? DAC_SR_DMAUDR2 : 0u);
        const uint32_t hit = r.SR & armed;
        if (hit != 0u) {
            r.SR = hit;
        }
        return hit;
    }

    // ---- the stream ---------------------------------------------------------------------------

    /**
     * Give channel ch's request to a GPDMA LOOP engine (stm32h5/dma.hpp's
     * DmaLoopEngine), for good: its channel claimed for dac<ch+1>'s
     * request (util/dma_owner.hpp), the engine bound to DHR12Rx at
     * `priority`, and the table's last sample written to DHR before any
     * trigger (fact 4): the first trigger plays it, and the channel's first
     * write is the table's first sample, so the output runs last, first,
     * second, ... - a rotation of the table, no sample repeated. The channel must have been
     * configured with a hardware trigger and `.dma = true` (DMAENx) and be
     * disabled - enable() it after, then the engine's start(table) and the
     * trigger's timer. A table is uint32_t: one sample a word (the DAC's registers
     * take words, 30.7), or two in double-data mode (DACCxDHRB above).
     * False, nothing armed, otherwise.
     */
    template <uint8_t ch, typename Engine, size_t N>
    static bool claim_stream(const uint32_t (&table)[N], DmaPriority priority = DmaPriority::low_weight_high) {
        static_assert(ch < channels, "brio Dac: two channels, 0 (PA4) and 1 (PA5)");
        static_assert(Engine::present, "brio Dac: an empty engine slot cannot carry a stream");
        static_assert(sizeof(typename Engine::element) == 4u,
                      "brio Dac: the holding registers take words (30.7): a uint32_t engine");
        static_assert(dma_engine_claim<Engine, DmaOwner<DmaPeriph::dac, ch + 1u, DmaSignal::tx>>());
        if (enabled(ch) || !cfg_[ch].dma) {
            return false;
        }
        Engine::arm(data_address(ch), dma_request(ch), priority);
        (ch == 0u ? regs().DHR12R1 : regs().DHR12R2) = table[N - 1u];
        return true;
    }

private:
    static constexpr uint32_t shift(uint8_t ch) { return ch == 0u ? 0u : 16u; }

    inline static DacChannelConfig cfg_[channels]{};
};

using Dac = DacOn<>;

} // namespace brio
