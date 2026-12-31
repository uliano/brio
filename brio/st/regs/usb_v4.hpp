/*
 * usb_v4.hpp
 *
 * The registers and the packet memory of ST's USB full-speed device/host
 * block with 32-bit packet memory (USB_DRD in the device headers), called
 * version 4 here: eight endpoint registers, 2048 bytes of packet memory
 * reached by words alone, the pull-up of D+ inside. The STM32H5 and the
 * STM32G0B1/G0C1 carry it. This file is the description the driver
 * (brio/st/usb_v4.hpp), the host's model (brio/host/sim_usb_v4.hpp) and
 * the suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual, read in two copies that agree but for one
 * pair of host-mode bits: RM0481 Rev 5 sections 61.6 and 61.7 (STM32H5)
 * and RM0444 Rev 6 sections 37.6 and 37.7 (STM32G0). Section numbers
 * below are RM0481's; RM0444's 37.n is 61.n. The pair is DDISCM and
 * DDISC, a device's disconnection seen by a host: RM0444 prints those two
 * bits as reserved, and a device driver uses neither. The device headers
 * and the SVD files of both families were compared with this text field
 * by field (test/st_registers).
 *
 * An endpoint register is unlike any other: in one word sit plain bits,
 * bits only a 0 clears (VTTX, VTRX, the error bits) and bits a 1 INVERTS
 * (the two STAT fields and the two DTOG bits). A read-modify-write
 * therefore changes what it never meant to. A write that leaves a field
 * alone gives the plain bits back as read, a 1 to every bit a 0 clears
 * and a 0 to every bit a 1 inverts:
 *
 *     using Chepr = brio::UsbV4Regs::Chepr;
 *     const uint32_t was = regs.CHEPR[1];
 *     regs.CHEPR[1] = (was & Chepr::plain) | Chepr::cleared_by_zero           // nothing moves...
 *                   | ((was ^ Chepr::statrx.of(3)) & Chepr::statrx.mask);     // ...but STATRX, to VALID
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct UsbV4Regs {
    /// Endpoint/channel n register (61.6.7): one endpoint number, one type,
    /// and a state machine each way.
    struct Chepr {
        static constexpr Field ea{"EA", 0, 4};                          ///< the endpoint number it answers to
        static constexpr Field stattx{"STATTX", 4, 2, Access::t};       ///< disabled, STALL, NAK, valid
        static constexpr Field dtogtx{"DTOGTX", 6, 1, Access::t};
        static constexpr Field vttx{"VTTX", 7, 1, Access::rc_w0};       ///< an IN transaction completed
        static constexpr Field epkind{"EPKIND", 8};                     ///< bulk: double-buffered; control: STATUS_OUT
        static constexpr Field utype{"UTYPE", 9, 2};                    ///< bulk, control, isochronous, interrupt
        static constexpr Field setup{"SETUP", 11, 1, Access::r};
        static constexpr Field statrx{"STATRX", 12, 2, Access::t};
        static constexpr Field dtogrx{"DTOGRX", 14, 1, Access::t};
        static constexpr Field vtrx{"VTRX", 15, 1, Access::rc_w0};      ///< an OUT or SETUP transaction completed
        static constexpr Field devaddr{"DEVADDR", 16, 7};               ///< host mode
        static constexpr Field nak{"NAK", 23, 1, Access::rc_w0};        ///< host mode
        static constexpr Field ls_ep{"LS_EP", 24};                      ///< host mode
        static constexpr Field err_tx{"ERR_TX", 25, 1, Access::rc_w0};  ///< host mode
        static constexpr Field err_rx{"ERR_RX", 26, 1, Access::rc_w0};  ///< host mode
        static constexpr Field three_err_tx{"THREE_ERR_TX", 27, 2, Access::rc_w0};   ///< host mode
        static constexpr Field three_err_rx{"THREE_ERR_RX", 29, 2, Access::rc_w0};   ///< host mode
        static constexpr Field fields[]{ea,   stattx, dtogtx,  vttx, epkind, utype,  setup,  statrx,       dtogrx,
                                        vtrx, devaddr, nak,    ls_ep, err_tx, err_rx, three_err_tx, three_err_rx};
        static constexpr Register reg{"CHEPR", 0x00, 0x0000'0000, fields, {8, 4, 0}};

        /// What a write must give back as it read it, and what it must write
        /// as 1, to change nothing else.
        static constexpr uint32_t plain = reg.bits(Access::rw);
        static constexpr uint32_t cleared_by_zero = reg.bits(Access::rc_w0);
        static constexpr uint32_t inverted_by_one = reg.bits(Access::t);
    };

    /// The four values of STATTX and STATRX.
    struct Stat {
        static constexpr uint32_t disabled = 0;
        static constexpr uint32_t stall = 1;
        static constexpr uint32_t nak = 2;
        static constexpr uint32_t valid = 3;
    };
    /// The four values of UTYPE: not the endpoint descriptor's codes.
    struct Type {
        static constexpr uint32_t bulk = 0;
        static constexpr uint32_t control = 1;
        static constexpr uint32_t isochronous = 2;
        static constexpr uint32_t interrupt = 3;
    };

    /// Control register (61.6.1).
    struct Cntr {
        static constexpr Field usbrst{"USBRST", 0};
        static constexpr Field pdwn{"PDWN", 1};
        static constexpr Field susprdy{"SUSPRDY", 2, 1, Access::r};
        static constexpr Field suspen{"SUSPEN", 3};
        static constexpr Field l2res{"L2RES", 4};
        static constexpr Field l1res{"L1RES", 5};
        static constexpr Field l1reqm{"L1REQM", 7};
        static constexpr Field esofm{"ESOFM", 8};
        static constexpr Field sofm{"SOFM", 9};
        static constexpr Field rst_dconm{"RST_DCONM", 10};
        static constexpr Field suspm{"SUSPM", 11};
        static constexpr Field wkupm{"WKUPM", 12};
        static constexpr Field errm{"ERRM", 13};
        static constexpr Field pmaovrm{"PMAOVRM", 14};
        static constexpr Field ctrm{"CTRM", 15};
        static constexpr Field thr512m{"THR512M", 16};
        static constexpr Field ddiscm{"DDISCM", 17};     ///< host mode; RM0444 has it reserved
        static constexpr Field host{"HOST", 31};
        static constexpr Field fields[]{usbrst,    pdwn,  susprdy, suspen, l2res,   l1res, l1reqm,  esofm,  sofm,
                                        rst_dconm, suspm, wkupm,   errm,   pmaovrm, ctrm,  thr512m, ddiscm, host};
        static constexpr Register reg{"CNTR", 0x40, 0x0000'0003, fields};
    };

    /// Interrupt status register (61.6.2). CTR is the OR of every endpoint's
    /// VTTX and VTRX, and falls when they are cleared.
    struct Istr {
        static constexpr Field idn{"IDN", 0, 4, Access::r};       ///< the endpoint register that asks first
        static constexpr Field dir{"DIR", 4, 1, Access::r};       ///< 1 = an OUT or a SETUP is among what it asks
        static constexpr Field l1req{"L1REQ", 7, 1, Access::rc_w0};
        static constexpr Field esof{"ESOF", 8, 1, Access::rc_w0};
        static constexpr Field sof{"SOF", 9, 1, Access::rc_w0};
        static constexpr Field rst_dcon{"RST_DCON", 10, 1, Access::rc_w0};
        static constexpr Field susp{"SUSP", 11, 1, Access::rc_w0};
        static constexpr Field wkup{"WKUP", 12, 1, Access::rc_w0};
        static constexpr Field err{"ERR", 13, 1, Access::rc_w0};
        static constexpr Field pmaovr{"PMAOVR", 14, 1, Access::rc_w0};
        static constexpr Field ctr{"CTR", 15, 1, Access::r};
        static constexpr Field thr512{"THR512", 16, 1, Access::rc_w0};
        static constexpr Field ddisc{"DDISC", 17, 1, Access::rc_w0};     ///< host mode; RM0444 has it reserved
        static constexpr Field dcon_stat{"DCON_STAT", 29, 1, Access::r};
        static constexpr Field ls_dcon{"LS_DCON", 30, 1, Access::r};
        static constexpr Field fields[]{idn, dir,    l1req, esof,   sof,   rst_dcon,  susp,   wkup,
                                        err, pmaovr, ctr,   thr512, ddisc, dcon_stat, ls_dcon};
        static constexpr Register reg{"ISTR", 0x44, 0x0000'0000, fields};
        static constexpr uint32_t cleared_by_zero = reg.bits(Access::rc_w0);
    };

    /// Frame number register (61.6.3).
    struct Fnr {
        static constexpr Field fn{"FN", 0, 11, Access::r};
        static constexpr Field lsof{"LSOF", 11, 2, Access::r};
        static constexpr Field lck{"LCK", 13, 1, Access::r};
        static constexpr Field rxdm{"RXDM", 14, 1, Access::r};
        static constexpr Field rxdp{"RXDP", 15, 1, Access::r};
        static constexpr Field fields[]{fn, lsof, lck, rxdm, rxdp};
        static constexpr Register reg{"FNR", 0x48, 0x0000'0000, fields};
    };

    /// Device address register (61.6.4).
    struct Daddr {
        static constexpr Field add{"ADD", 0, 7};
        static constexpr Field ef{"EF", 7};
        static constexpr Field fields[]{add, ef};
        static constexpr Register reg{"DADDR", 0x4C, 0x0000'0000, fields};
    };

    /// LPM control and status register (61.6.5).
    struct Lpmcsr {
        static constexpr Field lpmen{"LPMEN", 0};
        static constexpr Field lpmack{"LPMACK", 1};
        static constexpr Field remwake{"REMWAKE", 3, 1, Access::r};
        static constexpr Field besl{"BESL", 4, 4, Access::r};
        static constexpr Field fields[]{lpmen, lpmack, remwake, besl};
        static constexpr Register reg{"LPMCSR", 0x54, 0x0000'0000, fields};
    };

    /// Battery charging detector (61.6.6), with the pull-up of D+.
    struct Bcdr {
        static constexpr Field bcden{"BCDEN", 0};
        static constexpr Field dcden{"DCDEN", 1};
        static constexpr Field pden{"PDEN", 2};
        static constexpr Field sden{"SDEN", 3};
        static constexpr Field dcdet{"DCDET", 4, 1, Access::r};
        static constexpr Field pdet{"PDET", 5, 1, Access::r};
        static constexpr Field sdet{"SDET", 6, 1, Access::r};
        static constexpr Field ps2det{"PS2DET", 7, 1, Access::r};
        static constexpr Field dppu_dpd{"DPPU_DPD", 15};     ///< device mode: the pull-up of D+
        static constexpr Field fields[]{bcden, dcden, pden, sden, dcdet, pdet, sdet, ps2det, dppu_dpd};
        static constexpr Register reg{"BCDR", 0x58, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Chepr::reg, Cntr::reg,   Istr::reg, Fnr::reg,
                                          Daddr::reg, Lpmcsr::reg, Bcdr::reg};
    static constexpr RegisterBlock block{"usb_v4", 0x5C, registers};
    static constexpr uint8_t endpoints = Chepr::reg.repeat.count;

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CHEPR[8];
        uint32_t reserved0[8];
        Word CNTR;
        Word ISTR;
        Word FNR;
        Word DADDR;
        uint32_t reserved1;
        Word LPMCSR;
        Word BCDR;
    };

    // ---- the packet memory ----------------------------------------------------

    static constexpr uint32_t pma_bytes = 2048;
    static constexpr uint32_t pma_words = pma_bytes / 4u;
    /// The first byte past the table of descriptors.
    static constexpr uint32_t pma_table_bytes = 8u * endpoints;

    /// The table at the packet memory's start: two words an endpoint
    /// register, the first of its transmission (61.7.1), the second of its
    /// reception (61.7.3). A register used in one direction with two buffers
    /// has both words mean that direction (61.7.2, 61.7.4), and the bits
    /// are the direction's.
    struct TxBd {
        static constexpr Field addr{"ADDR", 0, 16};     ///< of the buffer, in bytes, a multiple of 4
        static constexpr Field count{"COUNT", 16, 10};  ///< the bytes to send
        static constexpr Field fields[]{addr, count};
        static constexpr Register reg{"TXRXBD", 0x00, 0x0000'0000, fields, {8, 8, 0}};
    };
    struct RxBd {
        static constexpr Field addr{"ADDR", 0, 16};
        static constexpr Field count{"COUNT", 16, 10};           ///< the bytes received: written by the hardware
        static constexpr Field num_block{"NUM_BLOCK", 26, 5};       ///< the buffer's size in blocks...
        static constexpr Field blsize{"BLSIZE", 31};                ///< ...of 2 bytes, or of 32 with one to spare
        static constexpr Field fields[]{addr, count, num_block, blsize};
        static constexpr Register reg{"RXTXBD", 0x04, 0x0000'0000, fields, {8, 8, 0}};

        /// The bytes a buffer so described holds (table 698).
        static constexpr uint32_t capacity(uint32_t word) {
            const uint32_t blocks = num_block.in(word);
            return blsize.in(word) != 0u ? 32u * (blocks + 1u) : 2u * blocks;
        }
        /// The size fields of a buffer of `bytes`: even up to 62, a
        /// multiple of 32 above.
        static constexpr uint32_t room(uint32_t bytes) {
            return bytes > 62u ? (blsize.of(1) | num_block.of(bytes / 32u - 1u)) : num_block.of(bytes / 2u);
        }
    };
    static constexpr Register pma_registers[]{TxBd::reg, RxBd::reg};
    static constexpr RegisterBlock pma_table{"usb_v4_table", pma_table_bytes, pma_registers};

    template <typename Word>
    struct Pma {
        Word word[pma_words];
    };
};

static_assert(well_formed(UsbV4Regs::block) && well_formed(UsbV4Regs::pma_table));
static_assert((UsbV4Regs::Chepr::plain | UsbV4Regs::Chepr::cleared_by_zero | UsbV4Regs::Chepr::inverted_by_one |
               UsbV4Regs::Chepr::setup.mask) == 0x7FFF'FFFFu,
              "every bit of an endpoint register is of one of the four kinds, but bit 31");
static_assert(UsbV4Regs::RxBd::capacity(UsbV4Regs::RxBd::room(64)) == 64u &&
              UsbV4Regs::RxBd::capacity(UsbV4Regs::RxBd::room(62)) == 62u &&
              UsbV4Regs::RxBd::capacity(UsbV4Regs::RxBd::room(8)) == 8u);
static_assert(offsetof(UsbV4Regs::Block<MmioWord>, CNTR) == UsbV4Regs::Cntr::reg.offset &&
              offsetof(UsbV4Regs::Block<MmioWord>, ISTR) == UsbV4Regs::Istr::reg.offset &&
              offsetof(UsbV4Regs::Block<MmioWord>, FNR) == UsbV4Regs::Fnr::reg.offset &&
              offsetof(UsbV4Regs::Block<MmioWord>, DADDR) == UsbV4Regs::Daddr::reg.offset &&
              offsetof(UsbV4Regs::Block<MmioWord>, LPMCSR) == UsbV4Regs::Lpmcsr::reg.offset &&
              offsetof(UsbV4Regs::Block<MmioWord>, BCDR) == UsbV4Regs::Bcdr::reg.offset &&
              sizeof(UsbV4Regs::Block<MmioWord>) == UsbV4Regs::block.size &&
              sizeof(UsbV4Regs::Pma<MmioWord>) == UsbV4Regs::pma_bytes,
              "the map and the description put a register at one offset");

} // namespace brio
