/*
 * otg_v1_f446.hpp
 *
 * The device-mode registers of ST's USB OTG core, version 1, in its newer
 * revision, the one the STM32F446 and the STM32F469 and F479 carry and,
 * with a battery charger's detector beside it, the STM32F412, F413 and
 * F423. The endpoints, the FIFOs and the device's control are the first
 * revision's (brio/st/regs/otg_v1.hpp, whose head says what a description
 * of this core covers), and so is the layout of the block. What differs:
 *
 *  - VBUS. GCCFG has lost VBUSASEN, VBUSBSEN, SOFOUTEN and NOVBUSSENS; its
 *    bit 21, NOVBUSSENS there, is VBDEN here, the comparator's enable, and
 *    means nearly the opposite. A program that watches no VBUS says "there
 *    is a session" in GOTGCTL, BVALOEN and BVALOVAL;
 *  - DCTL.SDIS stands after a reset: the pull-up is off until software
 *    clears it, where the first revision comes up with it on;
 *  - more endpoints: six numbers on the OTG_FS and nine on the OTG_HS;
 *  - link power management, a register of its own at 0x54 and an
 *    interrupt; a reset seen while suspended (RSTDET); the two data lines
 *    readable in DSTS; bits for the PHY's sleep in PCGCCTL.
 *
 * The source is RM0390 Rev 6 section 31.15 (STM32F446); RM0386 Rev 6
 * section 35.15 (STM32F469) prints the same registers bit for bit. Section
 * numbers below are RM0390's. The STM32F412's, F413's and F423's manuals
 * were not read: those parts are described from this text and held against
 * their device headers, whose GCCFG has seven bits more, the detector's
 * (test/st_registers/versions/otg_v1_f446.py names them). Nothing here
 * writes one.
 *
 * As in the first revision the registers are the OTG_HS's and a field the
 * OTG_FS lacks says so. The reset values that differ between the sizes are
 * the OTG_FS's; on the OTG_HS GUSBCFG holds 0x1400, GRXFSIZ 0x400, HNPTXSTS
 * 0x0008'0400, CID 0x2100 and HPTXFSIZ 0x0400'0800.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "st/regs/otg_v1.hpp"
#include "util/register.hpp"

namespace brio {

struct OtgV1F446Regs {
    // ---- as they were ----------------------------------------------------------------
    using Gotgint = OtgV1Regs::Gotgint;             // 31.15.2
    using Gahbcfg = OtgV1Regs::Gahbcfg;             // 31.15.3
    using Pktsts = OtgV1Regs::Pktsts;               // 31.15.10
    using Grxfsiz = OtgV1Regs::Grxfsiz;             // 31.15.12
    using Hnptxsts = OtgV1Regs::Hnptxsts;           // 31.15.14
    using Diepmsk = OtgV1Regs::Diepmsk;             // 31.15.38
    using Doepmsk = OtgV1Regs::Doepmsk;             // 31.15.39
    using Daint = OtgV1Regs::Daint;                 // 31.15.40
    using Daintmsk = OtgV1Regs::Daintmsk;           // 31.15.41
    using Dvbusdis = OtgV1Regs::Dvbusdis;           // 31.15.42
    using Dthrctl = OtgV1Regs::Dthrctl;             // 31.15.44
    using Diepempmsk = OtgV1Regs::Diepempmsk;       // 31.15.45
    using Deachint = OtgV1Regs::Deachint;           // 31.15.46
    using Deachintmsk = OtgV1Regs::Deachintmsk;     // 31.15.47
    using Diepctl0 = OtgV1Regs::Diepctl0;           // 31.15.50
    using Dieptsiz0 = OtgV1Regs::Dieptsiz0;         // 31.15.53
    using Doepctl0 = OtgV1Regs::Doepctl0;           // 31.15.57
    using Doeptsiz0 = OtgV1Regs::Doeptsiz0;         // 31.15.59
    using Type = OtgV1Regs::Type;

    // ---- the global registers --------------------------------------------------------

    /// Control and status register (31.15.1).
    struct Gotgctl {
        using First = OtgV1Regs::Gotgctl;
        static constexpr Field srqscs = First::srqscs;
        static constexpr Field srq = First::srq;
        static constexpr Field vbvaloen{"VBVALOEN", 2};             ///< host mode
        static constexpr Field vbvaloval{"VBVALOVAL", 3};           ///< host mode
        static constexpr Field avaloen{"AVALOEN", 4};               ///< host mode
        static constexpr Field avaloval{"AVALOVAL", 5};             ///< host mode
        static constexpr Field bvaloen{"BVALOEN", 6};               ///< 1 = BVALOVAL is the session, whatever VBUS says
        static constexpr Field bvaloval{"BVALOVAL", 7};
        static constexpr Field hngscs = First::hngscs;
        static constexpr Field hnprq = First::hnprq;
        static constexpr Field hshnpen = First::hshnpen;
        static constexpr Field dhnpen = First::dhnpen;
        static constexpr Field ehen{"EHEN", 12};                    ///< host mode
        static constexpr Field cidsts = First::cidsts;
        static constexpr Field dbct = First::dbct;
        static constexpr Field asvld = First::asvld;
        static constexpr Field bsvld = First::bsvld;
        static constexpr Field otgver{"OTGVER", 20};
        static constexpr Field curmod{"CURMOD", 21, 1, Access::r};
        static constexpr Field fields[]{srqscs, srq,     vbvaloen, vbvaloval, avaloen, avaloval, bvaloen, bvaloval, hngscs, hnprq,
                                        hshnpen, dhnpen, ehen,     cidsts,    dbct,    asvld,    bsvld,   otgver,   curmod};
        static constexpr Register reg{"GOTGCTL", 0x000, 0x0001'0000, fields};
    };

    /// USB configuration register (31.15.4): CTXPKT is gone.
    struct Gusbcfg {
        using First = OtgV1Regs::Gusbcfg;
        static constexpr Field tocal = First::tocal;
        static constexpr Field physel = First::physel;
        static constexpr Field srpcap = First::srpcap;
        static constexpr Field hnpcap = First::hnpcap;
        static constexpr Field trdt = First::trdt;              ///< table 231
        static constexpr Field phylpc{"PHYLPC", 15};            ///< OTG_HS
        static constexpr Field ulpifsls = First::ulpifsls;
        static constexpr Field ulpiar = First::ulpiar;
        static constexpr Field ulpicsm = First::ulpicsm;
        static constexpr Field ulpievbusd = First::ulpievbusd;
        static constexpr Field ulpievbusi = First::ulpievbusi;
        static constexpr Field tsdps = First::tsdps;
        static constexpr Field pcci = First::pcci;
        static constexpr Field ptci = First::ptci;
        static constexpr Field ulpiipd = First::ulpiipd;
        static constexpr Field fhmod = First::fhmod;
        static constexpr Field fdmod = First::fdmod;
        static constexpr Field fields[]{tocal,   physel,     srpcap,     hnpcap, trdt, phylpc, ulpifsls, ulpiar, ulpicsm,
                                        ulpievbusd, ulpievbusi, tsdps,   pcci,   ptci, ulpiipd, fhmod,   fdmod};
        static constexpr Register reg{"GUSBCFG", 0x00C, 0x0000'1440, fields};
    };

    /// Reset register (31.15.5).
    struct Grstctl {
        using First = OtgV1Regs::Grstctl;
        static constexpr Field csrst = First::csrst;
        static constexpr Field psrst{"PSRST", 1, 1, Access::rs};
        static constexpr Field fcrst = First::fcrst;
        static constexpr Field rxfflsh = First::rxfflsh;
        static constexpr Field txfflsh = First::txfflsh;
        static constexpr Field txfnum = First::txfnum;
        static constexpr Field dmareq = First::dmareq;
        static constexpr Field ahbidl = First::ahbidl;
        static constexpr Field fields[]{csrst, psrst, fcrst, rxfflsh, txfflsh, txfnum, dmareq, ahbidl};
        static constexpr Register reg{"GRSTCTL", 0x010, 0x8000'0000, fields};
    };

    /// Core interrupt register (31.15.6).
    struct Gintsts {
        using First = OtgV1Regs::Gintsts;
        static constexpr Field cmod = First::cmod;
        static constexpr Field mmis = First::mmis;
        static constexpr Field otgint = First::otgint;
        static constexpr Field sof = First::sof;
        static constexpr Field rxflvl = First::rxflvl;
        static constexpr Field nptxfe = First::nptxfe;
        static constexpr Field ginakeff = First::ginakeff;
        static constexpr Field gonakeff = First::gonakeff;
        static constexpr Field esusp = First::esusp;
        static constexpr Field usbsusp = First::usbsusp;
        static constexpr Field usbrst = First::usbrst;
        static constexpr Field enumdne = First::enumdne;
        static constexpr Field isoodrp = First::isoodrp;
        static constexpr Field eopf = First::eopf;
        static constexpr Field iepint = First::iepint;
        static constexpr Field oepint = First::oepint;
        static constexpr Field iisoixfr = First::iisoixfr;
        static constexpr Field ipxfr = First::ipxfr;
        static constexpr Field datafsusp = First::datafsusp;
        static constexpr Field rstdet{"RSTDET", 23, 1, Access::rc_w1};     ///< a reset seen in partial power-down
        static constexpr Field hprtint = First::hprtint;
        static constexpr Field hcint = First::hcint;
        static constexpr Field ptxfe = First::ptxfe;
        static constexpr Field lpmint{"LPMINT", 27, 1, Access::rc_w1};
        static constexpr Field cidschg = First::cidschg;
        static constexpr Field discint = First::discint;
        static constexpr Field srqint = First::srqint;
        static constexpr Field wkupint = First::wkupint;
        static constexpr Field fields[]{cmod,    mmis,   otgint,  sof,     rxflvl, nptxfe, ginakeff, gonakeff, esusp, usbsusp,
                                        usbrst,  enumdne, isoodrp, eopf,   iepint, oepint, iisoixfr, ipxfr, datafsusp, rstdet,
                                        hprtint, hcint,  ptxfe,   lpmint,  cidschg, discint, srqint, wkupint};
        static constexpr Register reg{"GINTSTS", 0x014, 0x0400'0020, fields};
    };

    /// Interrupt mask register (31.15.7).
    struct Gintmsk {
        using First = OtgV1Regs::Gintmsk;
        static constexpr Field mmism = First::mmism;
        static constexpr Field otgint = First::otgint;
        static constexpr Field sofm = First::sofm;
        static constexpr Field rxflvlm = First::rxflvlm;
        static constexpr Field nptxfem = First::nptxfem;
        static constexpr Field ginakeffm = First::ginakeffm;
        static constexpr Field gonakeffm = First::gonakeffm;
        static constexpr Field esuspm = First::esuspm;
        static constexpr Field usbsuspm = First::usbsuspm;
        static constexpr Field usbrst = First::usbrst;
        static constexpr Field enumdnem = First::enumdnem;
        static constexpr Field isoodrpm = First::isoodrpm;
        static constexpr Field eopfm = First::eopfm;
        static constexpr Field iepint = First::iepint;
        static constexpr Field oepint = First::oepint;
        static constexpr Field iisoixfrm = First::iisoixfrm;
        static constexpr Field ipxfrm = First::ipxfrm;
        static constexpr Field fsuspm = First::fsuspm;
        static constexpr Field rstdetm{"RSTDETM", 23};
        static constexpr Field prtim = First::prtim;
        static constexpr Field hcim = First::hcim;
        static constexpr Field ptxfem = First::ptxfem;
        static constexpr Field lpmintm{"LPMINTM", 27};
        static constexpr Field cidschgm = First::cidschgm;
        static constexpr Field discint = First::discint;
        static constexpr Field srqim = First::srqim;
        static constexpr Field wuim = First::wuim;
        static constexpr Field fields[]{mmism,  otgint,   sofm,     rxflvlm, nptxfem, ginakeffm, gonakeffm, esuspm, usbsuspm,
                                        usbrst, enumdnem, isoodrpm, eopfm,   iepint,  oepint,    iisoixfrm, ipxfrm, fsuspm,
                                        rstdetm, prtim,   hcim,     ptxfem,  lpmintm, cidschgm,  discint,   srqim,  wuim};
        static constexpr Register reg{"GINTMSK", 0x018, 0x0000'0000, fields};
    };

    /// Receive status in device mode (31.15.8, 31.15.10).
    struct Grxsts {
        using First = OtgV1Regs::Grxsts;
        static constexpr Field epnum = First::epnum;
        static constexpr Field bcnt = First::bcnt;
        static constexpr Field dpid = First::dpid;
        static constexpr Field pktsts = First::pktsts;
        static constexpr Field frmnum = First::frmnum;
        static constexpr Field stsphst{"STSPHST", 27, 1, Access::r};     ///< with out_done: a control write's status begins
        static constexpr Field fields[]{epnum, bcnt, dpid, pktsts, frmnum, stsphst};
    };
    struct Grxstsr {
        static constexpr Register reg{"GRXSTSR", 0x01C, 0x0000'0000, Grxsts::fields};
    };
    struct Grxstsp {
        static constexpr Register reg{"GRXSTSP", 0x020, 0x0000'0000, Grxsts::fields};
    };

    /// Endpoint 0's transmit FIFO (31.15.13): another reset value.
    struct Dieptxf0 {
        static constexpr Field tx0fsa = OtgV1Regs::Dieptxf0::tx0fsa;
        static constexpr Field tx0fd = OtgV1Regs::Dieptxf0::tx0fd;
        static constexpr Field fields[]{tx0fsa, tx0fd};
        static constexpr Register reg{"DIEPTXF0", 0x028, 0x0200'0200, fields};
    };

    /// General core configuration register (31.15.15). Its low half has no
    /// stated reset value, as in the first revision.
    struct Gccfg {
        static constexpr Field pwrdwn{"PWRDWN", 16};      ///< 1 = the transceiver is ON
        static constexpr Field vbden{"VBDEN", 21};        ///< 1 = the comparator on the VBUS pad decides the session
        static constexpr Field fields[]{pwrdwn, vbden};
        static constexpr Register reg{"GCCFG", 0x038, 0x0000'0000, fields};
    };
    /// 31.15.16.
    struct Cid {
        static constexpr Field product_id{"PRODUCT_ID", 0, 32};
        static constexpr Field fields[]{product_id};
        static constexpr Register reg{"CID", 0x03C, 0x0000'2000, fields};
    };
    /// Link power management (31.15.17). REMWAKE and BESL are read-only in
    /// device mode and written in host mode.
    struct Glpmcfg {
        static constexpr Field lpmen{"LPMEN", 0};
        static constexpr Field lpmack{"LPMACK", 1};
        static constexpr Field besl{"BESL", 2, 4};
        static constexpr Field remwake{"REMWAKE", 6};
        static constexpr Field l1ssen{"L1SSEN", 7};
        static constexpr Field beslthrs{"BESLTHRS", 8, 4};
        static constexpr Field l1dsen{"L1DSEN", 12};
        static constexpr Field lpmrsp{"LPMRSP", 13, 2, Access::r};
        static constexpr Field slpsts{"SLPSTS", 15, 1, Access::r};
        static constexpr Field l1rsmok{"L1RSMOK", 16, 1, Access::r};
        static constexpr Field lpmchidx{"LPMCHIDX", 17, 4};                 ///< host mode, as the three after it
        static constexpr Field lpmrcnt{"LPMRCNT", 21, 3};
        static constexpr Field sndlpm{"SNDLPM", 24, 1, Access::rs};
        static constexpr Field lpmrcntsts{"LPMRCNTSTS", 25, 3, Access::r};
        static constexpr Field enbesl{"ENBESL", 28};
        static constexpr Field fields[]{lpmen,  lpmack,  besl,     remwake, l1ssen, beslthrs,   l1dsen, lpmrsp,
                                        slpsts, l1rsmok, lpmchidx, lpmrcnt, sndlpm, lpmrcntsts, enbesl};
        static constexpr Register reg{"GLPMCFG", 0x054, 0x0000'0000, fields};
    };
    /// Host mode's periodic transmit FIFO (31.15.18).
    struct Hptxfsiz {
        static constexpr Field ptxsa{"PTXSA", 0, 16};
        static constexpr Field ptxfsiz{"PTXFSIZ", 16, 16};
        static constexpr Field fields[]{ptxsa, ptxfsiz};
        static constexpr Register reg{"HPTXFSIZ", 0x100, 0x0200'0400, fields};
    };
    /// Transmit FIFO n (31.15.19). The manual gives each copy a reset value of
    /// its own, 0x200 words that begin at 0x200 (n + 1); the word here is the
    /// first copy's.
    struct Dieptxf {
        static constexpr Field ineptxsa = OtgV1Regs::Dieptxf::ineptxsa;
        static constexpr Field ineptxfd = OtgV1Regs::Dieptxf::ineptxfd;
        static constexpr Field fields[]{ineptxsa, ineptxfd};
        static constexpr Register reg{"DIEPTXF", 0x104, 0x0200'0400, fields, {8, 4, 1}};
    };

    // ---- the device-mode registers ---------------------------------------------------

    /// Device configuration register (31.15.35).
    struct Dcfg {
        using First = OtgV1Regs::Dcfg;
        static constexpr Field dspd = First::dspd;
        static constexpr Field nzlsohsk = First::nzlsohsk;
        static constexpr Field dad = First::dad;
        static constexpr Field pfivl = First::pfivl;
        static constexpr Field xcvrdly{"XCVRDLY", 14};           ///< OTG_HS
        static constexpr Field erratim{"ERRATIM", 15};           ///< no early suspend for an erratic error
        static constexpr Field perschivl = First::perschivl;
        static constexpr Field fields[]{dspd, nzlsohsk, dad, pfivl, xcvrdly, erratim, perschivl};
        static constexpr Register reg{"DCFG", 0x800, 0x0220'0000, fields};
    };
    static constexpr uint32_t dspd_full_speed_internal_phy = OtgV1Regs::dspd_full_speed_internal_phy;

    /// Device control register (31.15.36): SDIS stands after a reset.
    struct Dctl {
        using First = OtgV1Regs::Dctl;
        static constexpr Field rwusig = First::rwusig;
        static constexpr Field sdis = First::sdis;
        static constexpr Field ginsts = First::ginsts;
        static constexpr Field gonsts = First::gonsts;
        static constexpr Field tctl = First::tctl;
        static constexpr Field sginak = First::sginak;
        static constexpr Field cginak = First::cginak;
        static constexpr Field sgonak = First::sgonak;
        static constexpr Field cgonak = First::cgonak;
        static constexpr Field poprgdne = First::poprgdne;
        static constexpr Field dsbeslrjct{"DSBESLRJCT", 18};
        static constexpr Field fields[]{rwusig, sdis,   ginsts, gonsts,   tctl,      sginak,
                                        cginak, sgonak, cgonak, poprgdne, dsbeslrjct};
        static constexpr Register reg{"DCTL", 0x804, 0x0000'0002, fields};
    };
    /// Device status register (31.15.37).
    struct Dsts {
        using First = OtgV1Regs::Dsts;
        static constexpr Field suspsts = First::suspsts;
        static constexpr Field enumspd = First::enumspd;
        static constexpr Field eerr = First::eerr;
        static constexpr Field fnsof = First::fnsof;
        static constexpr Field devlnsts{"DEVLNSTS", 22, 2, Access::r};     ///< the level of D- and of D+
        static constexpr Field fields[]{suspsts, enumspd, eerr, fnsof, devlnsts};
        static constexpr Register reg{"DSTS", 0x808, 0x0000'0010, fields};
    };
    /// 31.15.43: four bits wider.
    struct Dvbuspulse {
        static constexpr Field dvbusp{"DVBUSP", 0, 16};
        static constexpr Field fields[]{dvbusp};
        static constexpr Register reg{"DVBUSPULSE", 0x82C, 0x0000'05B8, fields};
    };
    /// Endpoint 1's own masks (31.15.48, 31.15.49), the OTG_HS's alone.
    struct Diepeachmsk1 {
        static constexpr Field xfrcm{"XFRCM", 0};
        static constexpr Field epdm{"EPDM", 1};
        static constexpr Field ahberrm{"AHBERRM", 2};
        static constexpr Field tom{"TOM", 3};
        static constexpr Field ittxfemsk{"ITTXFEMSK", 4};
        static constexpr Field inepnem{"INEPNEM", 6};
        static constexpr Field txfurm{"TXFURM", 8};
        static constexpr Field nakm{"NAKM", 13};
        static constexpr Field fields[]{xfrcm, epdm, ahberrm, tom, ittxfemsk, inepnem, txfurm, nakm};
        static constexpr Register reg{"DIEPEACHMSK1", 0x844, 0x0000'0000, fields};
    };
    struct Doepeachmsk1 {
        static constexpr Field xfrcm{"XFRCM", 0};
        static constexpr Field epdm{"EPDM", 1};
        static constexpr Field ahberrm{"AHBERRM", 2};
        static constexpr Field stupm{"STUPM", 3};
        static constexpr Field otepdm{"OTEPDM", 4};
        static constexpr Field b2bstupm{"B2BSTUPM", 6};
        static constexpr Field outpkterrm{"OUTPKTERRM", 8};
        static constexpr Field berrm{"BERRM", 12};
        static constexpr Field nakmsk{"NAKMSK", 13};
        static constexpr Field nyetmsk{"NYETMSK", 14};
        static constexpr Field fields[]{xfrcm, epdm, ahberrm, stupm, otepdm, b2bstupm, outpkterrm, berrm, nakmsk, nyetmsk};
        static constexpr Register reg{"DOEPEACHMSK1", 0x884, 0x0000'0000, fields};
    };

    // ---- the endpoints: the same registers, three copies more -----------------------------

    struct Diepctl : OtgV1Regs::Diepctl {              // 31.15.51
        static constexpr Register reg{"DIEPCTL", 0x920, 0x0000'0000, fields, {8, 0x20, 1}};
    };
    struct Diepint : OtgV1Regs::Diepint {              // 31.15.52
        static constexpr Register reg{"DIEPINT", 0x908, 0x0000'0080, fields, {9, 0x20, 0}};
    };
    struct Dieptsiz : OtgV1Regs::Dieptsiz {            // 31.15.56
        static constexpr Register reg{"DIEPTSIZ", 0x930, 0x0000'0000, fields, {8, 0x20, 1}};
    };
    struct Diepdma : OtgV1Regs::Diepdma {              // 31.15.54
        static constexpr Register reg{"DIEPDMA", 0x914, 0x0000'0000, fields, {9, 0x20, 0}};
    };
    struct Dtxfsts : OtgV1Regs::Dtxfsts {              // 31.15.55
        static constexpr Register reg{"DTXFSTS", 0x918, 0x0000'0200, fields, {9, 0x20, 0}};
    };
    struct Doepctl : OtgV1Regs::Doepctl {              // 31.15.61
        static constexpr Register reg{"DOEPCTL", 0xB20, 0x0000'0000, fields, {8, 0x20, 1}};
    };
    struct Doeptsiz : OtgV1Regs::Doeptsiz {            // 31.15.62
        static constexpr Register reg{"DOEPTSIZ", 0xB30, 0x0000'0000, fields, {8, 0x20, 1}};
    };
    struct Doepdma : OtgV1Regs::Doepdma {              // 31.15.60
        static constexpr Register reg{"DOEPDMA", 0xB14, 0x0000'0000, fields, {9, 0x20, 0}};
    };
    /// An OUT endpoint's interrupt register (31.15.58): one bit more.
    struct Doepint {
        using First = OtgV1Regs::Doepint;
        static constexpr Field xfrc = First::xfrc;
        static constexpr Field epdisd = First::epdisd;
        static constexpr Field ahberr = First::ahberr;
        static constexpr Field stup = First::stup;
        static constexpr Field otepdis = First::otepdis;
        static constexpr Field stsphsrx = First::stsphsrx;
        static constexpr Field b2bstup = First::b2bstup;
        static constexpr Field outpkterr = First::outpkterr;
        static constexpr Field berr = First::berr;
        static constexpr Field nak = First::nak;
        static constexpr Field nyet = First::nyet;
        static constexpr Field stpktrx{"STPKTRX", 15, 1, Access::rc_w1};     ///< OTG_HS, the core's own DMA
        static constexpr Field fields[]{xfrc,    epdisd,    ahberr, stup, otepdis, stsphsrx,
                                        b2bstup, outpkterr, berr,   nak,  nyet,    stpktrx};
        static constexpr Register reg{"DOEPINT", 0xB08, 0x0000'0080, fields, {9, 0x20, 0}};
    };

    // ---- power and clock gating, the FIFO windows ----------------------------------------

    /// 31.15.63.
    struct Pcgcctl {
        static constexpr Field stppclk{"STPPCLK", 0};
        static constexpr Field gatehclk{"GATEHCLK", 1};
        static constexpr Field physusp{"PHYSUSP", 4, 1, Access::r};
        static constexpr Field enl1gtg{"ENL1GTG", 5};
        static constexpr Field physleep{"PHYSLEEP", 6, 1, Access::r};
        static constexpr Field susp{"SUSP", 7, 1, Access::r};
        static constexpr Field fields[]{stppclk, gatehclk, physusp, enl1gtg, physleep, susp};
        static constexpr Register reg{"PCGCCTL", 0xE00, 0x200B'8000, fields};
    };
    struct Dfifo : OtgV1Regs::Dfifo {                  // table 229
        static constexpr Register reg{"DFIFO", 0x1000, 0x0000'0000, fields, {9, 0x1000, 0}};
    };

    static constexpr uint8_t endpoints_most = 9;

    static constexpr Register registers[]{
        Gotgctl::reg,  Gotgint::reg, Gahbcfg::reg,  Gusbcfg::reg,    Grstctl::reg,      Gintsts::reg,     Gintmsk::reg,
        Grxstsr::reg,  Grxstsp::reg, Grxfsiz::reg,  Dieptxf0::reg,   Hnptxsts::reg,     Gccfg::reg,       Cid::reg,
        Glpmcfg::reg,  Hptxfsiz::reg, Dieptxf::reg, Dcfg::reg,       Dctl::reg,         Dsts::reg,        Diepmsk::reg,
        Doepmsk::reg,  Daint::reg,   Daintmsk::reg, Dvbusdis::reg,   Dvbuspulse::reg,   Dthrctl::reg,     Diepempmsk::reg,
        Deachint::reg, Deachintmsk::reg, Diepeachmsk1::reg, Doepeachmsk1::reg, Diepctl0::reg, Diepctl::reg, Diepint::reg,
        Dieptsiz0::reg, Dieptsiz::reg, Diepdma::reg, Dtxfsts::reg,   Doepctl0::reg,     Doepctl::reg,     Doepint::reg,
        Doeptsiz0::reg, Doeptsiz::reg, Doepdma::reg, Pcgcctl::reg,   Dfifo::reg};
    static constexpr RegisterBlock block{"otg_v1_f446", OtgV1Regs::block_bytes, registers};
    static_assert(well_formed(block));

    /// One layout for both revisions. GLPMCFG falls in a stretch it leaves
    /// without a name: no driver of brio uses link power management.
    template <typename Word>
    using Block = OtgV1Regs::Block<Word>;
};

} // namespace brio
