/*
 * otg_v1.hpp
 *
 * The device-mode registers of ST's USB OTG core, version 1, as it first
 * came: the STM32F401, the STM32F405 and STM32F407 with their crypto
 * twins, the STM32F411 and the STM32F42x and STM32F43x carry it. The core
 * exists in two sizes, called OTG_FS and OTG_HS, with one register map
 * between them. The newer revision of the same core, the STM32F446's and
 * the STM32F469's, is brio/st/regs/otg_v1_f446.hpp. This file is the
 * description the driver (brio/st/otg_v1.hpp), the host's model
 * (brio/host/sim_otg_v1.hpp) and the suite are written against, in the
 * words of util/register.hpp.
 *
 * The source is the manual, in three chapters that agree on every bit the
 * two sizes share: RM0383 Rev 4 section 22.16 (STM32F411, OTG_FS), RM0090
 * sections 34.16 (OTG_FS) and 35.12 (OTG_HS). Section numbers below are
 * RM0383's; RM0090's 34.16.n is 22.16.n, and what only the OTG_HS has is
 * cited from 35.12. The device headers and the SVD files of the family were
 * compared with this text field by field (test/st_registers).
 *
 * WHAT IS HERE. The global registers, the device-mode registers, the power
 * and clock gating register and the FIFO windows. The host-mode registers,
 * 0x400 to 0x7FF, are not described: no driver of brio is a USB host, and
 * the core ignores an access to them in device mode but for the mode
 * mismatch flag it raises (22.16.2, MMIS).
 *
 * THE TWO SIZES. The registers are the OTG_HS's, the larger: a field the
 * OTG_FS does not have says so beside it, is reserved there and must be
 * left at its reset value. How many endpoint numbers there are and how
 * many words of FIFO memory is the chip's table's business; the counts
 * here are the largest of this revision, six endpoint numbers. Two reset
 * values differ between the sizes and are given as the OTG_FS's: GRXFSIZ
 * (0x400 on the OTG_HS) and HNPTXSTS (0x0008'0400 on the OTG_HS).
 *
 * TWO REGISTERS HAVE A SIDE EFFECT when read: GRXSTSP takes the entry it
 * shows out of the receive FIFO, and a FIFO window takes a word out. A
 * debugger that reads either steals from the driver.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct OtgV1Regs {
    // ---- the global registers (22.16.2) ------------------------------------------

    /// Control and status register.
    struct Gotgctl {
        static constexpr Field srqscs{"SRQSCS", 0, 1, Access::r};
        static constexpr Field srq{"SRQ", 1};
        static constexpr Field hngscs{"HNGSCS", 8, 1, Access::r};
        static constexpr Field hnprq{"HNPRQ", 9};
        static constexpr Field hshnpen{"HSHNPEN", 10};               ///< host mode
        static constexpr Field dhnpen{"DHNPEN", 11};
        static constexpr Field cidsts{"CIDSTS", 16, 1, Access::r};
        static constexpr Field dbct{"DBCT", 17, 1, Access::r};       ///< host mode
        static constexpr Field asvld{"ASVLD", 18, 1, Access::r};     ///< host mode
        static constexpr Field bsvld{"BSVLD", 19, 1, Access::r};     ///< the B-session: VBUS there, or sensing off
        static constexpr Field fields[]{srqscs, srq, hngscs, hnprq, hshnpen, dhnpen, cidsts, dbct, asvld, bsvld};
        static constexpr Register reg{"GOTGCTL", 0x000, 0x0001'0000, fields};
    };

    /// Interrupt register of the OTG events; GINTSTS.OTGINT is the OR of it.
    struct Gotgint {
        static constexpr Field sedet{"SEDET", 2, 1, Access::rc_w1};       ///< the session's end: VBUS gone
        static constexpr Field srsschg{"SRSSCHG", 8, 1, Access::rc_w1};
        static constexpr Field hnsschg{"HNSSCHG", 9, 1, Access::rc_w1};
        static constexpr Field hngdet{"HNGDET", 17, 1, Access::rc_w1};
        static constexpr Field adtochg{"ADTOCHG", 18, 1, Access::rc_w1};
        static constexpr Field dbcdne{"DBCDNE", 19, 1, Access::rc_w1};    ///< host mode
        static constexpr Field fields[]{sedet, srsschg, hnsschg, hngdet, adtochg, dbcdne};
        static constexpr Register reg{"GOTGINT", 0x004, 0x0000'0000, fields};
    };

    /// AHB configuration register.
    struct Gahbcfg {
        static constexpr Field gintmsk{"GINTMSK", 0};           ///< 1 lets the core raise its interrupt line
        static constexpr Field hbstlen{"HBSTLEN", 1, 4};        ///< OTG_HS, the core's own DMA
        static constexpr Field dmaen{"DMAEN", 5};               ///< OTG_HS
        static constexpr Field txfelvl{"TXFELVL", 7};           ///< TXFE at half empty, or at empty
        static constexpr Field ptxfelvl{"PTXFELVL", 8};         ///< host mode
        static constexpr Field fields[]{gintmsk, hbstlen, dmaen, txfelvl, ptxfelvl};
        static constexpr Register reg{"GAHBCFG", 0x008, 0x0000'0000, fields};
    };

    /// USB configuration register.
    struct Gusbcfg {
        static constexpr Field tocal{"TOCAL", 0, 3};
        static constexpr Field physel{"PHYSEL", 6};             ///< the full-speed PHY; on the OTG_FS always 1, read-only
        static constexpr Field srpcap{"SRPCAP", 8};
        static constexpr Field hnpcap{"HNPCAP", 9};
        static constexpr Field trdt{"TRDT", 10, 4};             ///< turnaround time, by the AHB's rate (table 132)
        static constexpr Field phylpcs{"PHYLPCS", 15};          ///< OTG_HS
        static constexpr Field ulpifsls{"ULPIFSLS", 17};        ///< OTG_HS, as the seven after it
        static constexpr Field ulpiar{"ULPIAR", 18};
        static constexpr Field ulpicsm{"ULPICSM", 19};
        static constexpr Field ulpievbusd{"ULPIEVBUSD", 20};
        static constexpr Field ulpievbusi{"ULPIEVBUSI", 21};
        static constexpr Field tsdps{"TSDPS", 22};
        static constexpr Field pcci{"PCCI", 23};
        static constexpr Field ptci{"PTCI", 24};
        static constexpr Field ulpiipd{"ULPIIPD", 25};
        static constexpr Field fhmod{"FHMOD", 29};              ///< host mode whatever the ID pin says
        static constexpr Field fdmod{"FDMOD", 30};              ///< device mode whatever the ID pin says, in effect after 25 ms
        static constexpr Field ctxpkt{"CTXPKT", 31};            ///< a debug bit: "Never set this bit to 1"
        static constexpr Field fields[]{tocal,   physel,  srpcap,     hnpcap,     trdt,  phylpcs, ulpifsls, ulpiar, ulpicsm,
                                        ulpievbusd, ulpievbusi, tsdps, pcci, ptci, ulpiipd, fhmod, fdmod, ctxpkt};
        static constexpr Register reg{"GUSBCFG", 0x00C, 0x0000'1440, fields};
    };

    /// Reset register. The four request bits fall by themselves, some clocks
    /// after they were written.
    struct Grstctl {
        static constexpr Field csrst{"CSRST", 0, 1, Access::rs};
        static constexpr Field hsrst{"HSRST", 1, 1, Access::rs};
        static constexpr Field fcrst{"FCRST", 2, 1, Access::rs};         ///< host mode
        static constexpr Field rxfflsh{"RXFFLSH", 4, 1, Access::rs};
        static constexpr Field txfflsh{"TXFFLSH", 5, 1, Access::rs};
        static constexpr Field txfnum{"TXFNUM", 6, 5};                   ///< which transmit FIFO; 0x10 is every one
        static constexpr Field dmareq{"DMAREQ", 30, 1, Access::r};       ///< OTG_HS
        static constexpr Field ahbidl{"AHBIDL", 31, 1, Access::r};
        static constexpr Field fields[]{csrst, hsrst, fcrst, rxfflsh, txfflsh, txfnum, dmareq, ahbidl};
        static constexpr Register reg{"GRSTCTL", 0x010, 0x8000'0000, fields};
    };

    /// Core interrupt register.
    struct Gintsts {
        static constexpr Field cmod{"CMOD", 0, 1, Access::r};                ///< 0 = device mode
        static constexpr Field mmis{"MMIS", 1, 1, Access::rc_w1};
        static constexpr Field otgint{"OTGINT", 2, 1, Access::r};
        static constexpr Field sof{"SOF", 3, 1, Access::rc_w1};
        static constexpr Field rxflvl{"RXFLVL", 4, 1, Access::r};            ///< the receive FIFO holds an entry
        static constexpr Field nptxfe{"NPTXFE", 5, 1, Access::r};            ///< host mode
        static constexpr Field ginakeff{"GINAKEFF", 6, 1, Access::r};
        static constexpr Field gonakeff{"GONAKEFF", 7, 1, Access::r};
        static constexpr Field esusp{"ESUSP", 10, 1, Access::rc_w1};
        static constexpr Field usbsusp{"USBSUSP", 11, 1, Access::rc_w1};
        static constexpr Field usbrst{"USBRST", 12, 1, Access::rc_w1};
        static constexpr Field enumdne{"ENUMDNE", 13, 1, Access::rc_w1};     ///< the reset is over, the speed known
        static constexpr Field isoodrp{"ISOODRP", 14, 1, Access::rc_w1};
        static constexpr Field eopf{"EOPF", 15, 1, Access::rc_w1};
        static constexpr Field iepint{"IEPINT", 18, 1, Access::r};
        static constexpr Field oepint{"OEPINT", 19, 1, Access::r};
        static constexpr Field iisoixfr{"IISOIXFR", 20, 1, Access::rc_w1};
        static constexpr Field ipxfr{"IPXFR", 21, 1, Access::rc_w1};         ///< device mode: INCOMPISOOUT
        static constexpr Field datafsusp{"DATAFSUSP", 22, 1, Access::rc_w1}; ///< OTG_HS
        static constexpr Field hprtint{"HPRTINT", 24, 1, Access::r};         ///< host mode
        static constexpr Field hcint{"HCINT", 25, 1, Access::r};             ///< host mode
        static constexpr Field ptxfe{"PTXFE", 26, 1, Access::r};             ///< host mode
        static constexpr Field cidschg{"CIDSCHG", 28, 1, Access::rc_w1};
        static constexpr Field discint{"DISCINT", 29, 1, Access::rc_w1};     ///< host mode
        static constexpr Field srqint{"SRQINT", 30, 1, Access::rc_w1};       ///< device mode: a session begins
        static constexpr Field wkupint{"WKUPINT", 31, 1, Access::rc_w1};
        static constexpr Field fields[]{cmod,    mmis,    otgint,   sof,   rxflvl,    nptxfe,  ginakeff, gonakeff, esusp,
                                        usbsusp, usbrst,  enumdne,  isoodrp, eopf,    iepint,  oepint,   iisoixfr, ipxfr,
                                        datafsusp, hprtint, hcint,  ptxfe, cidschg,   discint, srqint,   wkupint};
        static constexpr Register reg{"GINTSTS", 0x014, 0x0400'0020, fields};
    };

    /// Interrupt mask register: GINTSTS's bits, 1 = heard.
    struct Gintmsk {
        static constexpr Field mmism{"MMISM", 1};
        static constexpr Field otgint{"OTGINT", 2};
        static constexpr Field sofm{"SOFM", 3};
        static constexpr Field rxflvlm{"RXFLVLM", 4};
        static constexpr Field nptxfem{"NPTXFEM", 5};
        static constexpr Field ginakeffm{"GINAKEFFM", 6};
        static constexpr Field gonakeffm{"GONAKEFFM", 7};
        static constexpr Field esuspm{"ESUSPM", 10};
        static constexpr Field usbsuspm{"USBSUSPM", 11};
        static constexpr Field usbrst{"USBRST", 12};
        static constexpr Field enumdnem{"ENUMDNEM", 13};
        static constexpr Field isoodrpm{"ISOODRPM", 14};
        static constexpr Field eopfm{"EOPFM", 15};
        static constexpr Field iepint{"IEPINT", 18};
        static constexpr Field oepint{"OEPINT", 19};
        static constexpr Field iisoixfrm{"IISOIXFRM", 20};
        static constexpr Field ipxfrm{"IPXFRM", 21};
        static constexpr Field fsuspm{"FSUSPM", 22};            ///< OTG_HS
        static constexpr Field prtim{"PRTIM", 24};              ///< host mode
        static constexpr Field hcim{"HCIM", 25};
        static constexpr Field ptxfem{"PTXFEM", 26};
        static constexpr Field cidschgm{"CIDSCHGM", 28};
        static constexpr Field discint{"DISCINT", 29};
        static constexpr Field srqim{"SRQIM", 30};
        static constexpr Field wuim{"WUIM", 31};
        static constexpr Field fields[]{mmism,  otgint, sofm,   rxflvlm,   nptxfem, ginakeffm, gonakeffm, esuspm, usbsuspm,
                                        usbrst, enumdnem, isoodrpm, eopfm, iepint,  oepint,    iisoixfrm, ipxfrm, fsuspm,
                                        prtim,  hcim,   ptxfem, cidschgm,  discint, srqim,     wuim};
        static constexpr Register reg{"GINTMSK", 0x018, 0x0000'0000, fields};
    };

    /// Receive status, device mode's reading: what the entry at the top of
    /// the receive FIFO is. GRXSTSR shows it, GRXSTSP takes it out.
    struct Grxsts {
        static constexpr Field epnum{"EPNUM", 0, 4, Access::r};
        static constexpr Field bcnt{"BCNT", 4, 11, Access::r};
        static constexpr Field dpid{"DPID", 15, 2, Access::r};
        static constexpr Field pktsts{"PKTSTS", 17, 4, Access::r};     ///< Pktsts below
        static constexpr Field frmnum{"FRMNUM", 21, 4, Access::r};
        static constexpr Field fields[]{epnum, bcnt, dpid, pktsts, frmnum};
    };
    struct Grxstsr {
        static constexpr Register reg{"GRXSTSR", 0x01C, 0x0000'0000, Grxsts::fields};
    };
    struct Grxstsp {
        static constexpr Register reg{"GRXSTSP", 0x020, 0x0000'0000, Grxsts::fields};
    };
    /// PKTSTS in device mode.
    struct Pktsts {
        static constexpr uint32_t global_out_nak = 0x1;
        static constexpr uint32_t out_data = 0x2;
        static constexpr uint32_t out_done = 0x3;       ///< its transfer is complete
        static constexpr uint32_t setup_done = 0x4;     ///< the SETUP stage is over: STUP rises when it is popped
        static constexpr uint32_t setup_data = 0x6;
    };

    /// Receive FIFO size register, in words.
    struct Grxfsiz {
        static constexpr Field rxfd{"RXFD", 0, 16};
        static constexpr Field fields[]{rxfd};
        static constexpr Register reg{"GRXFSIZ", 0x024, 0x0000'0200, fields};
    };
    /// Endpoint 0's transmit FIFO: where it starts and how long it is, in
    /// words. In host mode the same register is HNPTXFSIZ.
    struct Dieptxf0 {
        static constexpr Field tx0fsa{"TX0FSA", 0, 16};
        static constexpr Field tx0fd{"TX0FD", 16, 16};
        static constexpr Field fields[]{tx0fsa, tx0fd};
        static constexpr Register reg{"DIEPTXF0", 0x028, 0x0000'0200, fields};
    };
    /// Host mode's: "In Device mode, this register is not valid".
    struct Hnptxsts {
        static constexpr Field nptxfsav{"NPTXFSAV", 0, 16, Access::r};
        static constexpr Field nptqxsav{"NPTQXSAV", 16, 8, Access::r};
        static constexpr Field nptxqtop{"NPTXQTOP", 24, 7, Access::r};
        static constexpr Field fields[]{nptxfsav, nptqxsav, nptxqtop};
        static constexpr Register reg{"HNPTXSTS", 0x02C, 0x0008'0200, fields};
    };
    /// General core configuration register: the transceiver's power and what
    /// watches VBUS. The manual gives its low half no reset value ("0xXXXX")
    /// and wants it kept: a write gives it back as read.
    struct Gccfg {
        static constexpr Field pwrdwn{"PWRDWN", 16};            ///< 1 = the transceiver is ON
        static constexpr Field i2cpaden{"I2CPADEN", 17};        ///< OTG_HS (35.12.2)
        static constexpr Field vbusasen{"VBUSASEN", 18};
        static constexpr Field vbusbsen{"VBUSBSEN", 19};
        static constexpr Field sofouten{"SOFOUTEN", 20};
        static constexpr Field novbussens{"NOVBUSSENS", 21};    ///< VBUS taken as always there, its pad free
        static constexpr Field fields[]{pwrdwn, i2cpaden, vbusasen, vbusbsen, sofouten, novbussens};
        static constexpr Register reg{"GCCFG", 0x038, 0x0000'0000, fields};
    };
    /// A word for the program: nothing in the core reads it.
    struct Cid {
        static constexpr Field product_id{"PRODUCT_ID", 0, 32};
        static constexpr Field fields[]{product_id};
        static constexpr Register reg{"CID", 0x03C, 0x0000'1200, fields};     ///< 0x1100 on the OTG_HS
    };
    /// Host mode's periodic transmit FIFO.
    struct Hptxfsiz {
        static constexpr Field ptxsa{"PTXSA", 0, 16};
        static constexpr Field ptxfd{"PTXFD", 16, 16};
        static constexpr Field fields[]{ptxsa, ptxfd};
        static constexpr Register reg{"HPTXFSIZ", 0x100, 0x0200'0400, fields};
    };
    /// Transmit FIFO n of the IN endpoints beyond 0, in words.
    struct Dieptxf {
        static constexpr Field ineptxsa{"INEPTXSA", 0, 16};
        static constexpr Field ineptxfd{"INEPTXFD", 16, 16};
        static constexpr Field fields[]{ineptxsa, ineptxfd};
        static constexpr Register reg{"DIEPTXF", 0x104, 0x0200'0200, fields, {5, 4, 1}};
    };

    // ---- the device-mode registers (22.16.4) -------------------------------------

    /// Device configuration register.
    struct Dcfg {
        static constexpr Field dspd{"DSPD", 0, 2};               ///< 3 = full speed on the internal PHY
        static constexpr Field nzlsohsk{"NZLSOHSK", 2};
        static constexpr Field dad{"DAD", 4, 7};
        static constexpr Field pfivl{"PFIVL", 11, 2};
        static constexpr Field perschivl{"PERSCHIVL", 24, 2};    ///< OTG_HS; on the OTG_FS reserved, at its reset value 2
        static constexpr Field fields[]{dspd, nzlsohsk, dad, pfivl, perschivl};
        static constexpr Register reg{"DCFG", 0x800, 0x0220'0000, fields};
    };
    static constexpr uint32_t dspd_full_speed_internal_phy = 3;

    /// Device control register.
    struct Dctl {
        static constexpr Field rwusig{"RWUSIG", 0};
        static constexpr Field sdis{"SDIS", 1};                  ///< 1 = the pull-up is off, the host sees no device
        static constexpr Field ginsts{"GINSTS", 2, 1, Access::r};
        static constexpr Field gonsts{"GONSTS", 3, 1, Access::r};
        static constexpr Field tctl{"TCTL", 4, 3};
        static constexpr Field sginak{"SGINAK", 7, 1, Access::w};
        static constexpr Field cginak{"CGINAK", 8, 1, Access::w};
        static constexpr Field sgonak{"SGONAK", 9, 1, Access::w};
        static constexpr Field cgonak{"CGONAK", 10, 1, Access::w};
        static constexpr Field poprgdne{"POPRGDNE", 11};
        static constexpr Field fields[]{rwusig, sdis, ginsts, gonsts, tctl, sginak, cginak, sgonak, cgonak, poprgdne};
        static constexpr Register reg{"DCTL", 0x804, 0x0000'0000, fields};
    };
    /// Device status register.
    struct Dsts {
        static constexpr Field suspsts{"SUSPSTS", 0, 1, Access::r};
        static constexpr Field enumspd{"ENUMSPD", 1, 2, Access::r};    ///< 3 = full speed on the internal PHY
        static constexpr Field eerr{"EERR", 3, 1, Access::r};
        static constexpr Field fnsof{"FNSOF", 8, 14, Access::r};
        static constexpr Field fields[]{suspsts, enumspd, eerr, fnsof};
        static constexpr Register reg{"DSTS", 0x808, 0x0000'0010, fields};
    };
    /// Which causes of every IN endpoint raise DAINT's bit. TXFE is not
    /// among them: DIEPEMPMSK has it, endpoint by endpoint.
    struct Diepmsk {
        static constexpr Field xfrcm{"XFRCM", 0};
        static constexpr Field epdm{"EPDM", 1};
        static constexpr Field ahberrm{"AHBERRM", 2};            ///< OTG_HS
        static constexpr Field tom{"TOM", 3};
        static constexpr Field ittxfemsk{"ITTXFEMSK", 4};
        static constexpr Field inepnmm{"INEPNMM", 5};
        static constexpr Field inepnem{"INEPNEM", 6};
        static constexpr Field txfurm{"TXFURM", 8};              ///< OTG_HS
        static constexpr Field nakm{"NAKM", 13};
        static constexpr Field fields[]{xfrcm, epdm, ahberrm, tom, ittxfemsk, inepnmm, inepnem, txfurm, nakm};
        static constexpr Register reg{"DIEPMSK", 0x810, 0x0000'0000, fields};
    };
    /// Which causes of every OUT endpoint raise DAINT's bit.
    struct Doepmsk {
        static constexpr Field xfrcm{"XFRCM", 0};
        static constexpr Field epdm{"EPDM", 1};
        static constexpr Field ahberrm{"AHBERRM", 2};            ///< OTG_HS
        static constexpr Field stupm{"STUPM", 3};
        static constexpr Field otepdm{"OTEPDM", 4};
        static constexpr Field stsphsrxm{"STSPHSRXM", 5};
        static constexpr Field b2bstupm{"B2BSTUPM", 6};          ///< OTG_HS
        static constexpr Field outpkterrm{"OUTPKTERRM", 8};
        static constexpr Field berrm{"BERRM", 12};
        static constexpr Field nakmsk{"NAKMSK", 13};
        static constexpr Field nyetmsk{"NYETMSK", 14};           ///< OTG_HS
        static constexpr Field fields[]{xfrcm,    epdm,       ahberrm, stupm,  otepdm, stsphsrxm,
                                        b2bstupm, outpkterrm, berrm,   nakmsk, nyetmsk};
        static constexpr Register reg{"DOEPMSK", 0x814, 0x0000'0000, fields};
    };
    /// All endpoints interrupt register: one bit an endpoint and direction.
    struct Daint {
        static constexpr Field iepint{"IEPINT", 0, 16, Access::r};
        static constexpr Field oepint{"OEPINT", 16, 16, Access::r};
        static constexpr Field fields[]{iepint, oepint};
        static constexpr Register reg{"DAINT", 0x818, 0x0000'0000, fields};
    };
    struct Daintmsk {
        static constexpr Field iepm{"IEPM", 0, 16};
        static constexpr Field oepm{"OEPM", 16, 16};
        static constexpr Field fields[]{iepm, oepm};
        static constexpr Register reg{"DAINTMSK", 0x81C, 0x0000'0000, fields};
    };
    struct Dvbusdis {
        static constexpr Field vbusdt{"VBUSDT", 0, 16};
        static constexpr Field fields[]{vbusdt};
        static constexpr Register reg{"DVBUSDIS", 0x828, 0x0000'17D7, fields};
    };
    struct Dvbuspulse {
        static constexpr Field dvbusp{"DVBUSP", 0, 12};
        static constexpr Field fields[]{dvbusp};
        static constexpr Register reg{"DVBUSPULSE", 0x82C, 0x0000'05B8, fields};
    };
    /// Threshold control register, the OTG_HS's alone (35.12.4).
    struct Dthrctl {
        static constexpr Field nonisothren{"NONISOTHREN", 0};
        static constexpr Field isothren{"ISOTHREN", 1};
        static constexpr Field txthrlen{"TXTHRLEN", 2, 9};
        static constexpr Field rxthren{"RXTHREN", 16};
        static constexpr Field rxthrlen{"RXTHRLEN", 17, 9};
        static constexpr Field arpen{"ARPEN", 27};
        static constexpr Field fields[]{nonisothren, isothren, txthrlen, rxthren, rxthrlen, arpen};
        static constexpr Register reg{"DTHRCTL", 0x830, 0x0000'0000, fields};
    };
    /// TXFE's mask, one bit an IN endpoint.
    struct Diepempmsk {
        static constexpr Field ineptxfem{"INEPTXFEM", 0, 16};
        static constexpr Field fields[]{ineptxfem};
        static constexpr Register reg{"DIEPEMPMSK", 0x834, 0x0000'0000, fields};
    };
    /// Endpoint 1's interrupt lines of its own, the OTG_HS's alone (35.12.4).
    struct Deachint {
        static constexpr Field iep1int{"IEP1INT", 1, 1, Access::r};
        static constexpr Field oep1int{"OEP1INT", 17, 1, Access::r};
        static constexpr Field fields[]{iep1int, oep1int};
        static constexpr Register reg{"DEACHINT", 0x838, 0x0000'0000, fields};
    };
    struct Deachintmsk {
        static constexpr Field iep1intm{"IEP1INTM", 1};
        static constexpr Field oep1intm{"OEP1INTM", 17};
        static constexpr Field fields[]{iep1intm, oep1intm};
        static constexpr Register reg{"DEACHINTMSK", 0x83C, 0x0000'0000, fields};
    };
    struct Diepeachmsk1 {
        static constexpr Field xfrcm{"XFRCM", 0};
        static constexpr Field epdm{"EPDM", 1};
        static constexpr Field ahberrm{"AHBERRM", 2};
        static constexpr Field tom{"TOM", 3};
        static constexpr Field ittxfemsk{"ITTXFEMSK", 4};
        static constexpr Field inepnmm{"INEPNMM", 5};
        static constexpr Field inepnem{"INEPNEM", 6};
        static constexpr Field txfurm{"TXFURM", 8};
        static constexpr Field bim{"BIM", 9};
        static constexpr Field nakm{"NAKM", 13};
        static constexpr Field fields[]{xfrcm, epdm, ahberrm, tom, ittxfemsk, inepnmm, inepnem, txfurm, bim, nakm};
        static constexpr Register reg{"DIEPEACHMSK1", 0x844, 0x0000'0000, fields};
    };
    struct Doepeachmsk1 {
        static constexpr Field xfrcm{"XFRCM", 0};
        static constexpr Field epdm{"EPDM", 1};
        static constexpr Field ahberrm{"AHBERRM", 2};
        static constexpr Field opem{"OPEM", 8};
        static constexpr Field bim{"BIM", 9};
        static constexpr Field berrm{"BERRM", 12};
        static constexpr Field nakm{"NAKM", 13};
        static constexpr Field nyetm{"NYETM", 14};
        static constexpr Field fields[]{xfrcm, epdm, ahberrm, opem, bim, berrm, nakm, nyetm};
        static constexpr Register reg{"DOEPEACHMSK1", 0x884, 0x0000'0000, fields};
    };

    // ---- one endpoint's registers ------------------------------------------------

    /// IN endpoint 0's control register. MPSIZ is a code, 0 = 64 bytes; it
    /// is OUT endpoint 0's too.
    struct Diepctl0 {
        static constexpr Field mpsiz{"MPSIZ", 0, 2};
        static constexpr Field usbaep{"USBAEP", 15, 1, Access::r};
        static constexpr Field naksts{"NAKSTS", 17, 1, Access::r};
        static constexpr Field eptyp{"EPTYP", 18, 2, Access::r};
        static constexpr Field stall{"STALL", 21, 1, Access::rs};      ///< the core clears it at a SETUP
        static constexpr Field txfnum{"TXFNUM", 22, 4};
        static constexpr Field cnak{"CNAK", 26, 1, Access::w};
        static constexpr Field snak{"SNAK", 27, 1, Access::w};
        static constexpr Field epdis{"EPDIS", 30, 1, Access::rs};
        static constexpr Field epena{"EPENA", 31, 1, Access::rs};
        static constexpr Field fields[]{mpsiz, usbaep, naksts, eptyp, stall, txfnum, cnak, snak, epdis, epena};
        static constexpr Register reg{"DIEPCTL0", 0x900, 0x0000'0000, fields};
    };
    /// Another IN endpoint's control register. Bits 28 and 29 are SD0PID and
    /// SD1PID on a bulk or interrupt endpoint; the manual names bit 29 by
    /// its isochronous meaning alone here and by both on an OUT endpoint.
    struct Diepctl {
        static constexpr Field mpsiz{"MPSIZ", 0, 11};
        static constexpr Field usbaep{"USBAEP", 15};                   ///< the core clears it at a bus reset
        static constexpr Field eonum{"EONUM", 16, 1, Access::r};       ///< bulk, interrupt: DPID, the next toggle
        static constexpr Field naksts{"NAKSTS", 17, 1, Access::r};
        static constexpr Field eptyp{"EPTYP", 18, 2};                  ///< control, isochronous, bulk, interrupt
        static constexpr Field stall{"STALL", 21};
        static constexpr Field txfnum{"TXFNUM", 22, 4};
        static constexpr Field cnak{"CNAK", 26, 1, Access::w};
        static constexpr Field snak{"SNAK", 27, 1, Access::w};
        static constexpr Field sd0pid{"SD0PID", 28, 1, Access::w};     ///< isochronous: SEVNFRM
        static constexpr Field soddfrm{"SODDFRM", 29, 1, Access::w};
        static constexpr Field epdis{"EPDIS", 30, 1, Access::rs};
        static constexpr Field epena{"EPENA", 31, 1, Access::rs};
        static constexpr Field fields[]{mpsiz, usbaep, eonum,  naksts,  eptyp, stall, txfnum,
                                        cnak,  snak,   sd0pid, soddfrm, epdis, epena};
        static constexpr Register reg{"DIEPCTL", 0x920, 0x0000'0000, fields, {5, 0x20, 1}};
    };
    /// The four values of EPTYP, the endpoint descriptor's own codes.
    struct Type {
        static constexpr uint32_t control = 0;
        static constexpr uint32_t isochronous = 1;
        static constexpr uint32_t bulk = 2;
        static constexpr uint32_t interrupt = 3;
    };
    /// An IN endpoint's interrupt register.
    struct Diepint {
        static constexpr Field xfrc{"XFRC", 0, 1, Access::rc_w1};
        static constexpr Field epdisd{"EPDISD", 1, 1, Access::rc_w1};
        static constexpr Field ahberr{"AHBERR", 2, 1, Access::rc_w1};           ///< OTG_HS
        static constexpr Field toc{"TOC", 3, 1, Access::rc_w1};                 ///< the host answered nothing
        static constexpr Field ittxfe{"ITTXFE", 4, 1, Access::rc_w1};           ///< asked with its FIFO empty
        static constexpr Field inepnm{"INEPNM", 5, 1, Access::rc_w1};
        static constexpr Field inepne{"INEPNE", 6, 1, Access::rc_w1};           ///< the NAK asked for is in effect
        static constexpr Field txfe{"TXFE", 7, 1, Access::r};
        static constexpr Field txfifoudrn{"TXFIFOUDRN", 8, 1, Access::rc_w1};   ///< OTG_HS
        static constexpr Field pktdrpsts{"PKTDRPSTS", 11, 1, Access::rc_w1};
        static constexpr Field nak{"NAK", 13, 1, Access::rc_w1};
        static constexpr Field fields[]{xfrc,   epdisd, ahberr, toc,        ittxfe,    inepnm,
                                        inepne, txfe,   txfifoudrn, pktdrpsts, nak};
        static constexpr Register reg{"DIEPINT", 0x908, 0x0000'0080, fields, {6, 0x20, 0}};
    };
    /// IN endpoint 0's transfer size register.
    struct Dieptsiz0 {
        static constexpr Field xfrsiz{"XFRSIZ", 0, 7};
        static constexpr Field pktcnt{"PKTCNT", 19, 2};
        static constexpr Field fields[]{xfrsiz, pktcnt};
        static constexpr Register reg{"DIEPTSIZ0", 0x910, 0x0000'0000, fields};
    };
    struct Dieptsiz {
        static constexpr Field xfrsiz{"XFRSIZ", 0, 19};
        static constexpr Field pktcnt{"PKTCNT", 19, 10};
        static constexpr Field mcnt{"MCNT", 29, 2};               ///< OTG_HS (35.12.4)
        static constexpr Field fields[]{xfrsiz, pktcnt, mcnt};
        static constexpr Register reg{"DIEPTSIZ", 0x930, 0x0000'0000, fields, {5, 0x20, 1}};
    };
    /// The core's own DMA, the OTG_HS's alone (35.12.4). The manual gives
    /// both address registers no reset value.
    struct Diepdma {
        static constexpr Field dmaaddr{"DMAADDR", 0, 32};
        static constexpr Field fields[]{dmaaddr};
        static constexpr Register reg{"DIEPDMA", 0x914, 0x0000'0000, fields, {6, 0x20, 0}};
    };
    /// Free words of an IN endpoint's transmit FIFO.
    struct Dtxfsts {
        static constexpr Field ineptfsav{"INEPTFSAV", 0, 16, Access::r};
        static constexpr Field fields[]{ineptfsav};
        static constexpr Register reg{"DTXFSTS", 0x918, 0x0000'0200, fields, {6, 0x20, 0}};
    };
    /// OUT endpoint 0's control register: always active, never disabled by
    /// software ("The application cannot disable control OUT endpoint 0").
    struct Doepctl0 {
        static constexpr Field mpsiz{"MPSIZ", 0, 2, Access::r};
        static constexpr Field usbaep{"USBAEP", 15, 1, Access::r};
        static constexpr Field naksts{"NAKSTS", 17, 1, Access::r};
        static constexpr Field eptyp{"EPTYP", 18, 2, Access::r};
        static constexpr Field snpm{"SNPM", 20};
        static constexpr Field stall{"STALL", 21, 1, Access::rs};
        static constexpr Field cnak{"CNAK", 26, 1, Access::w};
        static constexpr Field snak{"SNAK", 27, 1, Access::w};
        static constexpr Field epdis{"EPDIS", 30, 1, Access::r};
        static constexpr Field epena{"EPENA", 31, 1, Access::rs};      ///< printed w; the core clears it, and it reads
        static constexpr Field fields[]{mpsiz, usbaep, naksts, eptyp, snpm, stall, cnak, snak, epdis, epena};
        static constexpr Register reg{"DOEPCTL0", 0xB00, 0x0000'8000, fields};
    };
    struct Doepctl {
        static constexpr Field mpsiz{"MPSIZ", 0, 11};
        static constexpr Field usbaep{"USBAEP", 15};
        static constexpr Field eonum{"EONUM", 16, 1, Access::r};
        static constexpr Field naksts{"NAKSTS", 17, 1, Access::r};
        static constexpr Field eptyp{"EPTYP", 18, 2};
        static constexpr Field snpm{"SNPM", 20};
        static constexpr Field stall{"STALL", 21};
        static constexpr Field cnak{"CNAK", 26, 1, Access::w};
        static constexpr Field snak{"SNAK", 27, 1, Access::w};
        static constexpr Field sd0pid{"SD0PID", 28, 1, Access::w};
        static constexpr Field sd1pid{"SD1PID", 29, 1, Access::w};
        static constexpr Field epdis{"EPDIS", 30, 1, Access::rs};
        static constexpr Field epena{"EPENA", 31, 1, Access::rs};
        static constexpr Field fields[]{mpsiz, usbaep, eonum,  naksts, eptyp, snpm, stall,
                                        cnak,  snak,   sd0pid, sd1pid, epdis, epena};
        static constexpr Register reg{"DOEPCTL", 0xB20, 0x0000'0000, fields, {5, 0x20, 1}};
    };
    /// An OUT endpoint's interrupt register. Its reset value 0x80 is a bit
    /// the manual leaves without a name.
    struct Doepint {
        static constexpr Field xfrc{"XFRC", 0, 1, Access::rc_w1};
        static constexpr Field epdisd{"EPDISD", 1, 1, Access::rc_w1};
        static constexpr Field ahberr{"AHBERR", 2, 1, Access::rc_w1};           ///< OTG_HS
        static constexpr Field stup{"STUP", 3, 1, Access::rc_w1};               ///< the SETUP stage is over
        static constexpr Field otepdis{"OTEPDIS", 4, 1, Access::rc_w1};
        static constexpr Field stsphsrx{"STSPHSRX", 5, 1, Access::rc_w1};
        static constexpr Field b2bstup{"B2BSTUP", 6, 1, Access::rc_w1};         ///< OTG_HS
        static constexpr Field outpkterr{"OUTPKTERR", 8, 1, Access::rc_w1};
        static constexpr Field berr{"BERR", 12, 1, Access::rc_w1};
        static constexpr Field nak{"NAK", 13, 1, Access::rc_w1};
        static constexpr Field nyet{"NYET", 14, 1, Access::rc_w1};              ///< OTG_HS
        static constexpr Field fields[]{xfrc,    epdisd,    ahberr, stup, otepdis, stsphsrx,
                                        b2bstup, outpkterr, berr,   nak,  nyet};
        static constexpr Register reg{"DOEPINT", 0xB08, 0x0000'0080, fields, {6, 0x20, 0}};
    };
    /// OUT endpoint 0's transfer size register. STUPCNT is how many SETUP
    /// packets in a row the core may still take.
    struct Doeptsiz0 {
        static constexpr Field xfrsiz{"XFRSIZ", 0, 7};
        static constexpr Field pktcnt{"PKTCNT", 19};
        static constexpr Field stupcnt{"STUPCNT", 29, 2};
        static constexpr Field fields[]{xfrsiz, pktcnt, stupcnt};
        static constexpr Register reg{"DOEPTSIZ0", 0xB10, 0x0000'0000, fields};
    };
    struct Doeptsiz {
        static constexpr Field xfrsiz{"XFRSIZ", 0, 19};
        static constexpr Field pktcnt{"PKTCNT", 19, 10};
        static constexpr Field rxdpid{"RXDPID", 29, 2};         ///< control endpoints: STUPCNT; isochronous: read-only
        static constexpr Field fields[]{xfrsiz, pktcnt, rxdpid};
        static constexpr Register reg{"DOEPTSIZ", 0xB30, 0x0000'0000, fields, {5, 0x20, 1}};
    };
    struct Doepdma {
        static constexpr Field dmaaddr{"DMAADDR", 0, 32};
        static constexpr Field fields[]{dmaaddr};
        static constexpr Register reg{"DOEPDMA", 0xB14, 0x0000'0000, fields, {6, 0x20, 0}};
    };

    // ---- power and clock gating, the FIFO windows ----------------------------------

    /// Power and clock gating control register (22.16.5).
    struct Pcgcctl {
        static constexpr Field stppclk{"STPPCLK", 0};
        static constexpr Field gatehclk{"GATEHCLK", 1};
        static constexpr Field physusp{"PHYSUSP", 4, 1, Access::r};
        static constexpr Field fields[]{stppclk, gatehclk, physusp};
        static constexpr Register reg{"PCGCCTL", 0xE00, 0x0000'0000, fields};
    };
    /// FIFO window n, 4096 bytes of addresses that all mean the same (22.16.1,
    /// table 130): a write is the next word of IN endpoint n's transmit
    /// FIFO, a read takes the next word out of the one receive FIFO.
    struct Dfifo {
        static constexpr Field data{"DATA", 0, 32, Access::port};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DFIFO", 0x1000, 0x0000'0000, fields, {6, 0x1000, 0}};
    };

    static constexpr uint8_t endpoints_most = 6;

    static constexpr Register registers[]{
        Gotgctl::reg,  Gotgint::reg, Gahbcfg::reg,  Gusbcfg::reg,    Grstctl::reg,      Gintsts::reg,     Gintmsk::reg,
        Grxstsr::reg,  Grxstsp::reg, Grxfsiz::reg,  Dieptxf0::reg,   Hnptxsts::reg,     Gccfg::reg,       Cid::reg,
        Hptxfsiz::reg, Dieptxf::reg, Dcfg::reg,     Dctl::reg,       Dsts::reg,         Diepmsk::reg,     Doepmsk::reg,
        Daint::reg,    Daintmsk::reg, Dvbusdis::reg, Dvbuspulse::reg, Dthrctl::reg,     Diepempmsk::reg,  Deachint::reg,
        Deachintmsk::reg, Diepeachmsk1::reg, Doepeachmsk1::reg, Diepctl0::reg, Diepctl::reg, Diepint::reg, Dieptsiz0::reg,
        Dieptsiz::reg, Diepdma::reg, Dtxfsts::reg,  Doepctl0::reg,   Doepctl::reg,      Doepint::reg,     Doeptsiz0::reg,
        Doeptsiz::reg, Doepdma::reg, Pcgcctl::reg,  Dfifo::reg};
    static constexpr uint16_t block_bytes = 0xA000;
    static constexpr RegisterBlock block{"otg_v1", block_bytes, registers};
    static_assert(well_formed(block));

    /// One endpoint's registers in one direction. DTXFSTS is an IN
    /// endpoint's; the word is reserved in the other direction.
    template <typename Word>
    struct Endpoint {
        Word CTL;        ///< DIEPCTLn, DOEPCTLn
        Word RESERVED0;
        Word INT;        ///< DIEPINTn, DOEPINTn
        Word RESERVED1;
        Word TSIZ;       ///< DIEPTSIZn, DOEPTSIZn
        Word DMA;        ///< DIEPDMAn, DOEPDMAn
        Word DTXFSTS;
        Word RESERVED2;
    };
    template <typename Word>
    struct Window {
        Word DATA;
        Word SAME[1023];
    };

    /// The registers at their offsets, for a word of silicon or of a model.
    /// It has room for nine endpoint numbers, the newer revision's most, and
    /// one layout serves both.
    template <typename Word>
    struct Block {
        Word GOTGCTL;
        Word GOTGINT;
        Word GAHBCFG;
        Word GUSBCFG;
        Word GRSTCTL;
        Word GINTSTS;
        Word GINTMSK;
        Word GRXSTSR;
        Word GRXSTSP;
        Word GRXFSIZ;
        Word DIEPTXF0;
        Word HNPTXSTS;
        Word RESERVED0[2];
        Word GCCFG;
        Word CID;
        Word RESERVED1[48];
        Word HPTXFSIZ;
        Word DIEPTXF[15];         ///< [0] is DIEPTXF1
        Word RESERVED2[432];
        Word DCFG;
        Word DCTL;
        Word DSTS;
        Word RESERVED3;
        Word DIEPMSK;
        Word DOEPMSK;
        Word DAINT;
        Word DAINTMSK;
        Word RESERVED4[2];
        Word DVBUSDIS;
        Word DVBUSPULSE;
        Word DTHRCTL;
        Word DIEPEMPMSK;
        Word DEACHINT;
        Word DEACHINTMSK;
        Word RESERVED5;
        Word DIEPEACHMSK1;
        Word RESERVED6[15];
        Word DOEPEACHMSK1;
        Word RESERVED7[30];
        Endpoint<Word> IN[16];
        Endpoint<Word> OUT[16];
        Word RESERVED8[64];
        Word PCGCCTL;
        Word RESERVED9[127];
        Window<Word> DFIFO[9];
    };
};

static_assert(sizeof(OtgV1Regs::Block<uint32_t>) == OtgV1Regs::block.size);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, GCCFG) == OtgV1Regs::Gccfg::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, DIEPTXF) == OtgV1Regs::Dieptxf::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, DCFG) == OtgV1Regs::Dcfg::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, DVBUSDIS) == OtgV1Regs::Dvbusdis::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, DIEPEACHMSK1) == OtgV1Regs::Diepeachmsk1::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, DOEPEACHMSK1) == OtgV1Regs::Doepeachmsk1::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, IN) == OtgV1Regs::Diepctl0::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, OUT) == OtgV1Regs::Doepctl0::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, PCGCCTL) == OtgV1Regs::Pcgcctl::reg.offset);
static_assert(offsetof(OtgV1Regs::Block<uint32_t>, DFIFO) == OtgV1Regs::Dfifo::reg.offset);
static_assert(sizeof(OtgV1Regs::Endpoint<uint32_t>) == OtgV1Regs::Diepctl::reg.repeat.stride);
static_assert(offsetof(OtgV1Regs::Endpoint<uint32_t>, INT) == OtgV1Regs::Diepint::reg.offset - OtgV1Regs::Diepctl0::reg.offset);
static_assert(offsetof(OtgV1Regs::Endpoint<uint32_t>, TSIZ) ==
              OtgV1Regs::Dieptsiz0::reg.offset - OtgV1Regs::Diepctl0::reg.offset);
static_assert(offsetof(OtgV1Regs::Endpoint<uint32_t>, DTXFSTS) ==
              OtgV1Regs::Dtxfsts::reg.offset - OtgV1Regs::Diepctl0::reg.offset);

} // namespace brio
