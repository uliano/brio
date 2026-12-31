/*
 * gpio_v2.hpp
 *
 * The registers of ST's GPIO port, version 2: sixteen pads, each with its
 * mode, output type, slew class, pull and alternate function number, the
 * two data registers, the set and reset registers and the configuration
 * lock. The STM32F4, STM32G0, STM32G4 and STM32H5 carry it. This file is
 * the description the driver (brio/st/gpio_v2.hpp), the host's model
 * (brio/host/sim_gpio_v2.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, read in four copies: RM0481 Rev 5 section 13.4
 * (STM32H5), RM0440 section 9.4 (STM32G4), RM0444 Rev 6 section 7.5
 * (STM32G0) and RM0090 Rev 22 section 8.4 (STM32F4). Section numbers below
 * are RM0481's; 13.4.n is 9.4.n, 7.5.n and 8.4.n in the others, up to where
 * a family stops:
 *
 *  - BRR (13.4.11) is on the STM32G0, the STM32G4 and the STM32H5 and not
 *    on the STM32F4, whose register map ends at AFRH;
 *  - HSLVR and SECCFGR (13.4.12, 13.4.13) are on the STM32H5 alone.
 *
 * The device headers and the SVD files of the four families were compared
 * with it field by field (test/st_registers says how, and lists where one
 * of them disagrees).
 *
 * THE RESET VALUES here are those of a port with no pad of the debug port
 * on it, analog on every pad, as on the STM32G0, STM32G4 and STM32H5. The
 * ports that carry the debug port's pads, A and on most families B, come up
 * otherwise in MODER, OSPEEDR and PUPDR, and the STM32F4's ports come up as
 * floating inputs: those values are the chip's table's (GpioV2Reset in
 * brio/st/gpio_v2.hpp).
 *
 * THE CONFIGURATION LOCK (13.3.5) is not in the fields' `lock`, but for
 * LCKR's own: it freezes one pad's fields and not a register, while both
 * LCKK and the pad's LCK bit stand. The model keeps it.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct GpioV2Regs {
    static constexpr Lock lckk_active{"LCKK", 0x1C, 1u << 16};

    /// The sixteen pads' fields of one register, `width` bits each, reached
    /// by the pad's number: what the driver computes a field with, where the
    /// lists of fields below name each one for the comparison and the model.
    struct PerPad {
        uint8_t width;

        /// The mask of pad `pin`'s field.
        [[gnu::always_inline]] constexpr uint32_t mask(uint8_t pin) const {
            return ((1u << width) - 1u) << (static_cast<uint32_t>(width) * pin);
        }
        /// `value` placed in pad `pin`'s field.
        [[gnu::always_inline]] constexpr uint32_t of(uint8_t pin, uint32_t value) const {
            return (value << (static_cast<uint32_t>(width) * pin)) & mask(pin);
        }
        /// Pad `pin`'s field out of a word read from the register.
        [[gnu::always_inline]] constexpr uint32_t in(uint8_t pin, uint32_t word) const {
            return (word & mask(pin)) >> (static_cast<uint32_t>(width) * pin);
        }
    };

    /// Mode register (13.4.1): 0 input, 1 output, 2 alternate function, 3 analog.
    struct Moder {
        static constexpr PerPad pad{2};
        static constexpr Field fields[]{
            {"MODE0", 0, 2}, {"MODE1", 2, 2}, {"MODE2", 4, 2}, {"MODE3", 6, 2}, {"MODE4", 8, 2}, {"MODE5", 10, 2},
            {"MODE6", 12, 2}, {"MODE7", 14, 2}, {"MODE8", 16, 2}, {"MODE9", 18, 2}, {"MODE10", 20, 2},
            {"MODE11", 22, 2}, {"MODE12", 24, 2}, {"MODE13", 26, 2}, {"MODE14", 28, 2}, {"MODE15", 30, 2}};
        static constexpr Register reg{"MODER", 0x00, 0xFFFFFFFF, fields};
    };

    /// Output type register (13.4.2): 0 push-pull, 1 open drain.
    struct Otyper {
        static constexpr Field fields[]{
            {"OT0", 0}, {"OT1", 1}, {"OT2", 2}, {"OT3", 3}, {"OT4", 4}, {"OT5", 5}, {"OT6", 6}, {"OT7", 7},
            {"OT8", 8}, {"OT9", 9}, {"OT10", 10}, {"OT11", 11}, {"OT12", 12}, {"OT13", 13}, {"OT14", 14},
            {"OT15", 15}};
        static constexpr Register reg{"OTYPER", 0x04, 0x0, fields};
    };

    /// Output speed register (13.4.3): 0 low, 1 medium, 2 high, 3 very high.
    struct Ospeedr {
        static constexpr PerPad pad{2};
        static constexpr Field fields[]{
            {"OSPEED0", 0, 2}, {"OSPEED1", 2, 2}, {"OSPEED2", 4, 2}, {"OSPEED3", 6, 2}, {"OSPEED4", 8, 2},
            {"OSPEED5", 10, 2}, {"OSPEED6", 12, 2}, {"OSPEED7", 14, 2}, {"OSPEED8", 16, 2}, {"OSPEED9", 18, 2},
            {"OSPEED10", 20, 2}, {"OSPEED11", 22, 2}, {"OSPEED12", 24, 2}, {"OSPEED13", 26, 2}, {"OSPEED14", 28, 2},
            {"OSPEED15", 30, 2}};
        static constexpr Register reg{"OSPEEDR", 0x08, 0x0, fields};
    };

    /// Pull-up/pull-down register (13.4.4): 0 none, 1 up, 2 down, 3 reserved.
    struct Pupdr {
        static constexpr PerPad pad{2};
        static constexpr Field fields[]{
            {"PUPD0", 0, 2}, {"PUPD1", 2, 2}, {"PUPD2", 4, 2}, {"PUPD3", 6, 2}, {"PUPD4", 8, 2}, {"PUPD5", 10, 2},
            {"PUPD6", 12, 2}, {"PUPD7", 14, 2}, {"PUPD8", 16, 2}, {"PUPD9", 18, 2}, {"PUPD10", 20, 2},
            {"PUPD11", 22, 2}, {"PUPD12", 24, 2}, {"PUPD13", 26, 2}, {"PUPD14", 28, 2}, {"PUPD15", 30, 2}};
        static constexpr Register reg{"PUPDR", 0x0C, 0x0, fields};
    };

    /// Input data register (13.4.5): the pads' levels, sampled at every AHB
    /// clock cycle; 0 for a pad in analog mode (13.3.11). Its reset value is
    /// what the pads say.
    struct Idr {
        static constexpr Field fields[]{
            {"ID0", 0, 1, Access::r}, {"ID1", 1, 1, Access::r}, {"ID2", 2, 1, Access::r}, {"ID3", 3, 1, Access::r},
            {"ID4", 4, 1, Access::r}, {"ID5", 5, 1, Access::r}, {"ID6", 6, 1, Access::r}, {"ID7", 7, 1, Access::r},
            {"ID8", 8, 1, Access::r}, {"ID9", 9, 1, Access::r}, {"ID10", 10, 1, Access::r},
            {"ID11", 11, 1, Access::r}, {"ID12", 12, 1, Access::r}, {"ID13", 13, 1, Access::r},
            {"ID14", 14, 1, Access::r}, {"ID15", 15, 1, Access::r}};
        static constexpr Register reg{"IDR", 0x10, 0x0, fields};
    };

    /// Output data register (13.4.6).
    struct Odr {
        static constexpr Field fields[]{
            {"OD0", 0}, {"OD1", 1}, {"OD2", 2}, {"OD3", 3}, {"OD4", 4}, {"OD5", 5}, {"OD6", 6}, {"OD7", 7},
            {"OD8", 8}, {"OD9", 9}, {"OD10", 10}, {"OD11", 11}, {"OD12", 12}, {"OD13", 13}, {"OD14", 14},
            {"OD15", 15}};
        static constexpr Register reg{"ODR", 0x14, 0x0, fields};
    };

    /// Bit set/reset register (13.4.7): writing 1 to BSy sets ODy, to BRy
    /// clears it, and BSy wins where both are written; writing 0 does nothing.
    struct Bsrr {
        static constexpr uint8_t reset_pos = 16;    ///< BR0's place: a mask of pads shifted by it clears them
        static constexpr Field fields[]{
            {"BS0", 0, 1, Access::w}, {"BS1", 1, 1, Access::w}, {"BS2", 2, 1, Access::w}, {"BS3", 3, 1, Access::w},
            {"BS4", 4, 1, Access::w}, {"BS5", 5, 1, Access::w}, {"BS6", 6, 1, Access::w}, {"BS7", 7, 1, Access::w},
            {"BS8", 8, 1, Access::w}, {"BS9", 9, 1, Access::w}, {"BS10", 10, 1, Access::w},
            {"BS11", 11, 1, Access::w}, {"BS12", 12, 1, Access::w}, {"BS13", 13, 1, Access::w},
            {"BS14", 14, 1, Access::w}, {"BS15", 15, 1, Access::w},
            {"BR0", 16, 1, Access::w}, {"BR1", 17, 1, Access::w}, {"BR2", 18, 1, Access::w},
            {"BR3", 19, 1, Access::w}, {"BR4", 20, 1, Access::w}, {"BR5", 21, 1, Access::w},
            {"BR6", 22, 1, Access::w}, {"BR7", 23, 1, Access::w}, {"BR8", 24, 1, Access::w},
            {"BR9", 25, 1, Access::w}, {"BR10", 26, 1, Access::w}, {"BR11", 27, 1, Access::w},
            {"BR12", 28, 1, Access::w}, {"BR13", 29, 1, Access::w}, {"BR14", 30, 1, Access::w},
            {"BR15", 31, 1, Access::w}};
        static constexpr Register reg{"BSRR", 0x18, 0x0, fields};
    };

    /// Configuration lock register (13.4.8). LCKK is set by a sequence of three
    /// word writes - LCKK 1, 0, 1, the LCKy bits the same in all three - and a
    /// read; it stands until the next reset of the chip or of the port, and the
    /// register with it. A pad whose LCKy it took keeps its fields in MODER,
    /// OTYPER, OSPEEDR, PUPDR, AFRL, AFRH and, on the STM32H5, HSLVR (13.3.5).
    struct Lckr {
        static constexpr Field lckk{"LCKK", 16};
        static constexpr Field fields[]{
            {"LCK0", 0, 1, lckk_active}, {"LCK1", 1, 1, lckk_active}, {"LCK2", 2, 1, lckk_active},
            {"LCK3", 3, 1, lckk_active}, {"LCK4", 4, 1, lckk_active}, {"LCK5", 5, 1, lckk_active},
            {"LCK6", 6, 1, lckk_active}, {"LCK7", 7, 1, lckk_active}, {"LCK8", 8, 1, lckk_active},
            {"LCK9", 9, 1, lckk_active}, {"LCK10", 10, 1, lckk_active}, {"LCK11", 11, 1, lckk_active},
            {"LCK12", 12, 1, lckk_active}, {"LCK13", 13, 1, lckk_active}, {"LCK14", 14, 1, lckk_active},
            {"LCK15", 15, 1, lckk_active},
            lckk};
        static constexpr Register reg{"LCKR", 0x1C, 0x0, fields};
    };

    /// Alternate function registers (13.4.9, 13.4.10): the function numbers of
    /// pads 0 to 7 and of pads 8 to 15. Afrh's `pad` takes the pad's number
    /// less eight.
    struct Afrl {
        static constexpr PerPad pad{4};
        static constexpr Field fields[]{
            {"AFSEL0", 0, 4}, {"AFSEL1", 4, 4}, {"AFSEL2", 8, 4}, {"AFSEL3", 12, 4}, {"AFSEL4", 16, 4},
            {"AFSEL5", 20, 4}, {"AFSEL6", 24, 4}, {"AFSEL7", 28, 4}};
        static constexpr Register reg{"AFRL", 0x20, 0x0, fields};
    };

    struct Afrh {
        static constexpr PerPad pad{4};
        static constexpr Field fields[]{
            {"AFSEL8", 0, 4}, {"AFSEL9", 4, 4}, {"AFSEL10", 8, 4}, {"AFSEL11", 12, 4}, {"AFSEL12", 16, 4},
            {"AFSEL13", 20, 4}, {"AFSEL14", 24, 4}, {"AFSEL15", 28, 4}};
        static constexpr Register reg{"AFRH", 0x24, 0x0, fields};
    };

    /// Bit reset register (13.4.11): writing 1 to BRy clears ODy.
    struct Brr {
        static constexpr Field fields[]{
            {"BR0", 0, 1, Access::w}, {"BR1", 1, 1, Access::w}, {"BR2", 2, 1, Access::w}, {"BR3", 3, 1, Access::w},
            {"BR4", 4, 1, Access::w}, {"BR5", 5, 1, Access::w}, {"BR6", 6, 1, Access::w}, {"BR7", 7, 1, Access::w},
            {"BR8", 8, 1, Access::w}, {"BR9", 9, 1, Access::w}, {"BR10", 10, 1, Access::w},
            {"BR11", 11, 1, Access::w}, {"BR12", 12, 1, Access::w}, {"BR13", 13, 1, Access::w},
            {"BR14", 14, 1, Access::w}, {"BR15", 15, 1, Access::w}};
        static constexpr Register reg{"BRR", 0x28, 0x0, fields};
    };

    /// High-speed low-voltage register (13.4.12), for a supply under 2.7 V:
    /// "setting these bits when the I/O supply (VDD or VDDIO2) is higher than
    /// 2.7 V may be destructive". No driver here writes it.
    struct Hslvr {
        static constexpr Field fields[]{
            {"HSLV0", 0}, {"HSLV1", 1}, {"HSLV2", 2}, {"HSLV3", 3}, {"HSLV4", 4}, {"HSLV5", 5}, {"HSLV6", 6},
            {"HSLV7", 7}, {"HSLV8", 8}, {"HSLV9", 9}, {"HSLV10", 10}, {"HSLV11", 11}, {"HSLV12", 12},
            {"HSLV13", 13}, {"HSLV14", 14}, {"HSLV15", 15}};
        static constexpr Register reg{"HSLVR", 0x2C, 0x0, fields};
    };

    /// Secure configuration register (13.4.13): it reads as zero and ignores
    /// writes while the chip's TrustZone is off.
    struct Seccfgr {
        static constexpr Field fields[]{
            {"SEC0", 0}, {"SEC1", 1}, {"SEC2", 2}, {"SEC3", 3}, {"SEC4", 4}, {"SEC5", 5}, {"SEC6", 6}, {"SEC7", 7},
            {"SEC8", 8}, {"SEC9", 9}, {"SEC10", 10}, {"SEC11", 11}, {"SEC12", 12}, {"SEC13", 13}, {"SEC14", 14},
            {"SEC15", 15}};
        static constexpr Register reg{"SECCFGR", 0x30, 0xFFFF, fields};
    };

    static constexpr Register registers[]{Moder::reg, Otyper::reg, Ospeedr::reg, Pupdr::reg, Idr::reg,
                                          Odr::reg,   Bsrr::reg,   Lckr::reg,    Afrl::reg,  Afrh::reg,
                                          Brr::reg,   Hslvr::reg,  Seccfgr::reg};
    static constexpr RegisterBlock block{"gpio_v2", 0x34, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host. BRR, HSLVR and SECCFGR are touched only on a
    /// chip whose table says it has them.
    template <typename Word>
    struct Block {
        Word MODER;
        Word OTYPER;
        Word OSPEEDR;
        Word PUPDR;
        Word IDR;
        Word ODR;
        Word BSRR;
        Word LCKR;
        Word AFRL;
        Word AFRH;
        Word BRR;
        Word HSLVR;
        Word SECCFGR;
    };

    /// Whether PerPad and the list of fields of a register agree on each pad.
    static consteval bool agree(const PerPad& pad, const Register& reg, uint8_t pads) {
        for (uint8_t i = 0; i < pads; ++i) {
            if (reg.fields[i].mask != pad.mask(i)) {
                return false;
            }
        }
        return reg.field_count == pads;
    }
};

static_assert(well_formed(GpioV2Regs::block));
static_assert(GpioV2Regs::agree(GpioV2Regs::Moder::pad, GpioV2Regs::Moder::reg, 16) &&
              GpioV2Regs::agree(GpioV2Regs::Ospeedr::pad, GpioV2Regs::Ospeedr::reg, 16) &&
              GpioV2Regs::agree(GpioV2Regs::Pupdr::pad, GpioV2Regs::Pupdr::reg, 16) &&
              GpioV2Regs::agree(GpioV2Regs::Afrl::pad, GpioV2Regs::Afrl::reg, 8) &&
              GpioV2Regs::agree(GpioV2Regs::Afrh::pad, GpioV2Regs::Afrh::reg, 8));
static_assert(GpioV2Regs::lckk_active.mask == GpioV2Regs::Lckr::lckk &&
              GpioV2Regs::Bsrr::reg.fields[16].pos == GpioV2Regs::Bsrr::reset_pos);
static_assert(offsetof(GpioV2Regs::Block<MmioWord>, IDR) == GpioV2Regs::Idr::reg.offset &&
              offsetof(GpioV2Regs::Block<MmioWord>, BSRR) == GpioV2Regs::Bsrr::reg.offset &&
              offsetof(GpioV2Regs::Block<MmioWord>, AFRL) == GpioV2Regs::Afrl::reg.offset &&
              offsetof(GpioV2Regs::Block<MmioWord>, BRR) == GpioV2Regs::Brr::reg.offset &&
              sizeof(GpioV2Regs::Block<MmioWord>) == GpioV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
