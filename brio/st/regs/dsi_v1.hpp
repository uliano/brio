/*
 * dsi_v1.hpp
 *
 * The registers of ST's DSI Host, version 1: the MIPI DSI controller, the
 * D-PHY behind it and the wrapper that feeds it from the LTDC and holds its
 * regulator and its PLL. The STM32F469 and STM32F479 carry it. This file is
 * the description the driver (brio/st/dsi_v1.hpp), the host's model
 * (brio/host/sim_dsi_v1.hpp) and the suite are written against, in the words
 * of util/register.hpp.
 *
 * The source is the manual: RM0386 Rev 6 sections 18.15 (the host) and 18.16
 * (the wrapper). The device headers and the SVD file were compared with it
 * field by field (test/st_registers).
 *
 * What the description cannot say with a field: the fields under
 * `host_enabled` want WCR.DSIEN clear as well as CR.EN (18.16.1, 18.16.7);
 * CR.EN clear holds the host under reset (18.15.2); and ISR0 and ISR1 are
 * cleared by the read that returns them (18.13.2).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct DsiV1Regs {
    static constexpr Lock host_enabled{"CR.EN", 0x04, 1u << 0};
    static constexpr Lock pll_enabled{"WRPCR.PLLEN", 0x430, 1u << 0};

    // ---- the host ------------------------------------------------------------------

    /// Version register (18.15.1).
    struct Vr {
        static constexpr Field version{"VERSION", 0, 32, Access::r};
        static constexpr Field fields[]{version};
        static constexpr Register reg{"VR", 0x00, 0x3133'302A, fields};
    };
    /// Control register (18.15.2).
    struct Cr {
        static constexpr Field en{"EN", 0};
        static constexpr Field fields[]{en};
        static constexpr Register reg{"CR", 0x04, 0x0000'0000, fields};
    };
    /// Clock control register: the two dividers of the lane byte clock (18.15.3).
    struct Ccr {
        static constexpr Field txeckdiv{"TXECKDIV", 0, 8};
        static constexpr Field tockdiv{"TOCKDIV", 8, 8};
        static constexpr Field fields[]{txeckdiv, tockdiv};
        static constexpr Register reg{"CCR", 0x08, 0x0000'0000, fields};
    };
    /// The LTDC's virtual channel (18.15.4).
    struct Lvcidr {
        static constexpr Field vcid{"VCID", 0, 2};
        static constexpr Field fields[]{vcid};
        static constexpr Register reg{"LVCIDR", 0x0C, 0x0000'0000, fields};
    };
    /// The LTDC's colour coding (18.15.5).
    struct Lcolcr {
        static constexpr Field colc{"COLC", 0, 4};
        static constexpr Field lpe{"LPE", 8};
        static constexpr Field fields[]{colc, lpe};
        static constexpr Register reg{"LCOLCR", 0x10, 0x0000'0000, fields};
    };
    /// The LTDC's polarities, a 1 for active low (18.15.6).
    struct Lpcr {
        static constexpr Field dep{"DEP", 0};
        static constexpr Field vsp{"VSP", 1};
        static constexpr Field hsp{"HSP", 2};
        static constexpr Field fields[]{dep, vsp, hsp};
        static constexpr Register reg{"LPCR", 0x14, 0x0000'0000, fields};
    };
    /// The largest packets sent in low power, in bytes (18.15.7).
    struct Lpmcr {
        static constexpr Field vlpsize{"VLPSIZE", 0, 8};
        static constexpr Field lpsize{"LPSIZE", 16, 8};
        static constexpr Field fields[]{vlpsize, lpsize};
        static constexpr Register reg{"LPMCR", 0x18, 0x0000'0000, fields};
    };
    /// Protocol configuration register (18.15.8).
    struct Pcr {
        static constexpr Field ettxe{"ETTXE", 0};
        static constexpr Field etrxe{"ETRXE", 1};
        static constexpr Field btae{"BTAE", 2};
        static constexpr Field eccrxe{"ECCRXE", 3};
        static constexpr Field crcrxe{"CRCRXE", 4};
        static constexpr Field fields[]{ettxe, etrxe, btae, eccrxe, crcrxe};
        static constexpr Register reg{"PCR", 0x2C, 0x0000'0000, fields};
    };
    /// The generic interface's virtual channel (18.15.9).
    struct Gvcidr {
        static constexpr Field vcid{"VCID", 0, 2};
        static constexpr Field fields[]{vcid};
        static constexpr Register reg{"GVCIDR", 0x30, 0x0000'0000, fields};
    };
    /// Mode configuration register (18.15.10).
    struct Mcr {
        static constexpr Field cmdm{"CMDM", 0};
        static constexpr Field fields[]{cmdm};
        static constexpr Register reg{"MCR", 0x34, 0x0000'0001, fields};
    };
    /// Video mode configuration register (18.15.11).
    struct Vmcr {
        static constexpr Field vmt{"VMT", 0, 2};
        static constexpr Field lpvsae{"LPVSAE", 8};
        static constexpr Field lpvbpe{"LPVBPE", 9};
        static constexpr Field lpvfpe{"LPVFPE", 10};
        static constexpr Field lpvae{"LPVAE", 11};
        static constexpr Field lphbpe{"LPHBPE", 12};
        static constexpr Field lphfpe{"LPHFPE", 13};
        static constexpr Field fbtaae{"FBTAAE", 14};
        static constexpr Field lpce{"LPCE", 15};
        static constexpr Field pge{"PGE", 16};
        static constexpr Field pgm{"PGM", 20};
        static constexpr Field pgo{"PGO", 24};
        static constexpr Field fields[]{
            vmt, lpvsae, lpvbpe, lpvfpe, lpvae, lphbpe, lphfpe, fbtaae, lpce, pge, pgm, pgo};
        static constexpr Register reg{"VMCR", 0x38, 0x0000'0000, fields};
    };
    /// Pixels in a video packet (18.15.12).
    struct Vpcr {
        static constexpr Field vpsize{"VPSIZE", 0, 14};
        static constexpr Field fields[]{vpsize};
        static constexpr Register reg{"VPCR", 0x3C, 0x0000'0000, fields};
    };
    /// Chunks in a line (18.15.13).
    struct Vccr {
        static constexpr Field numc{"NUMC", 0, 13};
        static constexpr Field fields[]{numc};
        static constexpr Register reg{"VCCR", 0x40, 0x0000'0000, fields};
    };
    /// Bytes of a null packet (18.15.14).
    struct Vnpcr {
        static constexpr Field npsize{"NPSIZE", 0, 13};
        static constexpr Field fields[]{npsize};
        static constexpr Register reg{"VNPCR", 0x44, 0x0000'0000, fields};
    };
    /// Horizontal synchronization, in lane byte clocks (18.15.15).
    struct Vhsacr {
        static constexpr Field hsa{"HSA", 0, 12};
        static constexpr Field fields[]{hsa};
        static constexpr Register reg{"VHSACR", 0x48, 0x0000'0000, fields};
    };
    /// Horizontal back porch, in lane byte clocks (18.15.16).
    struct Vhbpcr {
        static constexpr Field hbp{"HBP", 0, 12};
        static constexpr Field fields[]{hbp};
        static constexpr Register reg{"VHBPCR", 0x4C, 0x0000'0000, fields};
    };
    /// A whole line, in lane byte clocks (18.15.17).
    struct Vlcr {
        static constexpr Field hline{"HLINE", 0, 15};
        static constexpr Field fields[]{hline};
        static constexpr Register reg{"VLCR", 0x50, 0x0000'0000, fields};
    };
    /// Vertical synchronization, in lines (18.15.18).
    struct Vvsacr {
        static constexpr Field vsa{"VSA", 0, 10};
        static constexpr Field fields[]{vsa};
        static constexpr Register reg{"VVSACR", 0x54, 0x0000'0000, fields};
    };
    /// Vertical back porch, in lines (18.15.19).
    struct Vvbpcr {
        static constexpr Field vbp{"VBP", 0, 10};
        static constexpr Field fields[]{vbp};
        static constexpr Register reg{"VVBPCR", 0x58, 0x0000'0000, fields};
    };
    /// Vertical front porch, in lines (18.15.20).
    struct Vvfpcr {
        static constexpr Field vfp{"VFP", 0, 10};
        static constexpr Field fields[]{vfp};
        static constexpr Register reg{"VVFPCR", 0x5C, 0x0000'0000, fields};
    };
    /// Active lines (18.15.21).
    struct Vvacr {
        static constexpr Field va{"VA", 0, 14};
        static constexpr Field fields[]{va};
        static constexpr Register reg{"VVACR", 0x60, 0x0000'0000, fields};
    };
    /// Pixels in one of the adapted command mode's memory writes (18.15.22).
    struct Lccr {
        static constexpr Field cmdsize{"CMDSIZE", 0, 16};
        static constexpr Field fields[]{cmdsize};
        static constexpr Register reg{"LCCR", 0x64, 0x0000'0000, fields};
    };
    /// Command mode configuration register: each kind of command in low power (18.15.23).
    struct Cmcr {
        static constexpr Field teare{"TEARE", 0};
        static constexpr Field are{"ARE", 1};
        static constexpr Field gsw0tx{"GSW0TX", 8};
        static constexpr Field gsw1tx{"GSW1TX", 9};
        static constexpr Field gsw2tx{"GSW2TX", 10};
        static constexpr Field gsr0tx{"GSR0TX", 11};
        static constexpr Field gsr1tx{"GSR1TX", 12};
        static constexpr Field gsr2tx{"GSR2TX", 13};
        static constexpr Field glwtx{"GLWTX", 14};
        static constexpr Field dsw0tx{"DSW0TX", 16};
        static constexpr Field dsw1tx{"DSW1TX", 17};
        static constexpr Field dsr0tx{"DSR0TX", 18};
        static constexpr Field dlwtx{"DLWTX", 19};
        static constexpr Field mrdps{"MRDPS", 24};
        static constexpr Field fields[]{
            teare, are, gsw0tx, gsw1tx, gsw2tx, gsr0tx, gsr1tx, gsr2tx, glwtx, dsw0tx, dsw1tx,
            dsr0tx, dlwtx, mrdps};
        static constexpr Register reg{"CMCR", 0x68, 0x0000'0000, fields};
    };
    /// A packet's header: the write that sends it (18.15.24).
    struct Ghcr {
        static constexpr Field dt{"DT", 0, 6};
        static constexpr Field vcid{"VCID", 6, 2};
        static constexpr Field wclsb{"WCLSB", 8, 8};
        static constexpr Field wcmsb{"WCMSB", 16, 8};
        static constexpr Field fields[]{dt, vcid, wclsb, wcmsb};
        static constexpr Register reg{"GHCR", 0x6C, 0x0000'0000, fields};
    };
    /// A packet's payload: a word to send, or a word received (18.15.25).
    struct Gpdr {
        static constexpr Field data1{"DATA1", 0, 8, Access::port};
        static constexpr Field data2{"DATA2", 8, 8, Access::port};
        static constexpr Field data3{"DATA3", 16, 8, Access::port};
        static constexpr Field data4{"DATA4", 24, 8, Access::port};
        static constexpr Field fields[]{data1, data2, data3, data4};
        static constexpr Register reg{"GPDR", 0x70, 0x0000'0000, fields};
    };
    /// The generic interface's status (18.15.26).
    struct Gpsr {
        static constexpr Field cmdfe{"CMDFE", 0, 1, Access::r};
        static constexpr Field cmdff{"CMDFF", 1, 1, Access::r};
        static constexpr Field pwrfe{"PWRFE", 2, 1, Access::r};
        static constexpr Field pwrff{"PWRFF", 3, 1, Access::r};
        static constexpr Field prdfe{"PRDFE", 4, 1, Access::r};
        static constexpr Field prdff{"PRDFF", 5, 1, Access::r};
        static constexpr Field rcb{"RCB", 6, 1, Access::r};
        static constexpr Field fields[]{cmdfe, cmdff, pwrfe, pwrff, prdfe, prdff, rcb};
        static constexpr Register reg{"GPSR", 0x74, 0x0000'0015, fields};
    };
    /// Time-out counters: a transmission in high speed, a reception in low power (18.15.27).
    struct Tccr0 {
        static constexpr Field lprx_tocnt{"LPRX_TOCNT", 0, 16};
        static constexpr Field hstx_tocnt{"HSTX_TOCNT", 16, 16};
        static constexpr Field fields[]{lprx_tocnt, hstx_tocnt};
        static constexpr Register reg{"TCCR0", 0x78, 0x0000'0000, fields};
    };
    /// Time-out after a read in high speed (18.15.28).
    struct Tccr1 {
        static constexpr Field hsrd_tocnt{"HSRD_TOCNT", 0, 16};
        static constexpr Field fields[]{hsrd_tocnt};
        static constexpr Register reg{"TCCR1", 0x7C, 0x0000'0000, fields};
    };
    /// Time-out after a read in low power (18.15.29).
    struct Tccr2 {
        static constexpr Field lprd_tocnt{"LPRD_TOCNT", 0, 16};
        static constexpr Field fields[]{lprd_tocnt};
        static constexpr Register reg{"TCCR2", 0x80, 0x0000'0000, fields};
    };
    /// Time-out after a write in high speed (18.15.30).
    struct Tccr3 {
        static constexpr Field hswr_tocnt{"HSWR_TOCNT", 0, 16};
        static constexpr Field pm{"PM", 24};
        static constexpr Field fields[]{hswr_tocnt, pm};
        static constexpr Register reg{"TCCR3", 0x84, 0x0000'0000, fields};
    };
    /// Time-out after a write in low power (18.15.31).
    struct Tccr4 {
        static constexpr Field lpwr_tocnt{"LPWR_TOCNT", 0, 16};
        static constexpr Field fields[]{lpwr_tocnt};
        static constexpr Register reg{"TCCR4", 0x88, 0x0000'0000, fields};
    };
    /// Time-out after a bus turn-around (18.15.32).
    struct Tccr5 {
        static constexpr Field bta_tocnt{"BTA_TOCNT", 0, 16};
        static constexpr Field fields[]{bta_tocnt};
        static constexpr Register reg{"TCCR5", 0x8C, 0x0000'0000, fields};
    };
    /// Clock lane configuration register (18.15.33).
    struct Clcr {
        static constexpr Field dpcc{"DPCC", 0};
        static constexpr Field acr{"ACR", 1};
        static constexpr Field fields[]{dpcc, acr};
        static constexpr Register reg{"CLCR", 0x94, 0x0000'0000, fields};
    };
    /// The clock lane's transition times, in lane byte clocks (18.15.34).
    struct Cltcr {
        static constexpr Field lp2hs_time{"LP2HS_TIME", 0, 10};
        static constexpr Field hs2lp_time{"HS2LP_TIME", 16, 10};
        static constexpr Field fields[]{lp2hs_time, hs2lp_time};
        static constexpr Register reg{"CLTCR", 0x98, 0x0000'0000, fields};
    };
    /// The data lanes' transition times, in lane byte clocks (18.15.35).
    struct Dltcr {
        static constexpr Field mrd_time{"MRD_TIME", 0, 15};
        static constexpr Field lp2hs_time{"LP2HS_TIME", 16, 8};
        static constexpr Field hs2lp_time{"HS2LP_TIME", 24, 8};
        static constexpr Field fields[]{mrd_time, lp2hs_time, hs2lp_time};
        static constexpr Register reg{"DLTCR", 0x9C, 0x0000'0000, fields};
    };
    /// The D-PHY's enables (18.15.36).
    struct Pctlr {
        static constexpr Field den{"DEN", 1};
        static constexpr Field cke{"CKE", 2};
        static constexpr Field fields[]{den, cke};
        static constexpr Register reg{"PCTLR", 0xA0, 0x0000'0000, fields};
    };
    /// The D-PHY's lanes and its wait in the stop state (18.15.37).
    struct Pconfr {
        static constexpr Field nl{"NL", 0, 2};
        static constexpr Field sw_time{"SW_TIME", 8, 8};
        static constexpr Field fields[]{nl, sw_time};
        static constexpr Register reg{"PCONFR", 0xA4, 0x0000'0001, fields};
    };
    /// Ultra-low-power state requests (18.15.38).
    struct Pucr {
        static constexpr Field urcl{"URCL", 0};
        static constexpr Field uecl{"UECL", 1};
        static constexpr Field urdl{"URDL", 2};
        static constexpr Field uedl{"UEDL", 3};
        static constexpr Field fields[]{urcl, uecl, urdl, uedl};
        static constexpr Register reg{"PUCR", 0xA8, 0x0000'0000, fields};
    };
    /// Transmission triggers (18.15.39).
    struct Pttcr {
        static constexpr Field tx_trig{"TX_TRIG", 0, 4};
        static constexpr Field fields[]{tx_trig};
        static constexpr Register reg{"PTTCR", 0xAC, 0x0000'0000, fields};
    };
    /// The D-PHY's status (18.15.40).
    struct Psr {
        static constexpr Field pd{"PD", 1, 1, Access::r};
        static constexpr Field pssc{"PSSC", 2, 1, Access::r};
        static constexpr Field uanc{"UANC", 3, 1, Access::r};
        static constexpr Field pss0{"PSS0", 4, 1, Access::r};
        static constexpr Field uan0{"UAN0", 5, 1, Access::r};
        static constexpr Field rue0{"RUE0", 6, 1, Access::r};
        static constexpr Field pss1{"PSS1", 7, 1, Access::r};
        static constexpr Field uan1{"UAN1", 8, 1, Access::r};
        static constexpr Field fields[]{pd, pssc, uanc, pss0, uan0, rue0, pss1, uan1};
        static constexpr Register reg{"PSR", 0xB0, 0x0000'1528, fields};
    };
    /// The panel's reports and the D-PHY's errors; a read clears them (18.15.41).
    struct Isr0 {
        static constexpr Field ae0{"AE0", 0, 1, Access::r};
        static constexpr Field ae1{"AE1", 1, 1, Access::r};
        static constexpr Field ae2{"AE2", 2, 1, Access::r};
        static constexpr Field ae3{"AE3", 3, 1, Access::r};
        static constexpr Field ae4{"AE4", 4, 1, Access::r};
        static constexpr Field ae5{"AE5", 5, 1, Access::r};
        static constexpr Field ae6{"AE6", 6, 1, Access::r};
        static constexpr Field ae7{"AE7", 7, 1, Access::r};
        static constexpr Field ae8{"AE8", 8, 1, Access::r};
        static constexpr Field ae9{"AE9", 9, 1, Access::r};
        static constexpr Field ae10{"AE10", 10, 1, Access::r};
        static constexpr Field ae11{"AE11", 11, 1, Access::r};
        static constexpr Field ae12{"AE12", 12, 1, Access::r};
        static constexpr Field ae13{"AE13", 13, 1, Access::r};
        static constexpr Field ae14{"AE14", 14, 1, Access::r};
        static constexpr Field ae15{"AE15", 15, 1, Access::r};
        static constexpr Field pe0{"PE0", 16, 1, Access::r};
        static constexpr Field pe1{"PE1", 17, 1, Access::r};
        static constexpr Field pe2{"PE2", 18, 1, Access::r};
        static constexpr Field pe3{"PE3", 19, 1, Access::r};
        static constexpr Field pe4{"PE4", 20, 1, Access::r};
        static constexpr Field fields[]{
            ae0, ae1, ae2, ae3, ae4, ae5, ae6, ae7, ae8, ae9, ae10, ae11, ae12, ae13, ae14,
            ae15, pe0, pe1, pe2, pe3, pe4};
        static constexpr Register reg{"ISR0", 0xBC, 0x0000'0000, fields};
    };
    /// The host's own errors; a read clears them (18.15.42).
    struct Isr1 {
        static constexpr Field tohstx{"TOHSTX", 0, 1, Access::r};
        static constexpr Field tolprx{"TOLPRX", 1, 1, Access::r};
        static constexpr Field eccse{"ECCSE", 2, 1, Access::r};
        static constexpr Field eccme{"ECCME", 3, 1, Access::r};
        static constexpr Field crce{"CRCE", 4, 1, Access::r};
        static constexpr Field pse{"PSE", 5, 1, Access::r};
        static constexpr Field eotpe{"EOTPE", 6, 1, Access::r};
        static constexpr Field lpwre{"LPWRE", 7, 1, Access::r};
        static constexpr Field gcwre{"GCWRE", 8, 1, Access::r};
        static constexpr Field gpwre{"GPWRE", 9, 1, Access::r};
        static constexpr Field gptxe{"GPTXE", 10, 1, Access::r};
        static constexpr Field gprde{"GPRDE", 11, 1, Access::r};
        static constexpr Field gprxe{"GPRXE", 12, 1, Access::r};
        static constexpr Field fields[]{
            tohstx, tolprx, eccse, eccme, crce, pse, eotpe, lpwre, gcwre, gpwre, gptxe, gprde,
            gprxe};
        static constexpr Register reg{"ISR1", 0xC0, 0x0000'0000, fields};
    };
    /// Interrupt enables of ISR0's errors (18.15.43).
    struct Ier0 {
        static constexpr Field ae0ie{"AE0IE", 0};
        static constexpr Field ae1ie{"AE1IE", 1};
        static constexpr Field ae2ie{"AE2IE", 2};
        static constexpr Field ae3ie{"AE3IE", 3};
        static constexpr Field ae4ie{"AE4IE", 4};
        static constexpr Field ae5ie{"AE5IE", 5};
        static constexpr Field ae6ie{"AE6IE", 6};
        static constexpr Field ae7ie{"AE7IE", 7};
        static constexpr Field ae8ie{"AE8IE", 8};
        static constexpr Field ae9ie{"AE9IE", 9};
        static constexpr Field ae10ie{"AE10IE", 10};
        static constexpr Field ae11ie{"AE11IE", 11};
        static constexpr Field ae12ie{"AE12IE", 12};
        static constexpr Field ae13ie{"AE13IE", 13};
        static constexpr Field ae14ie{"AE14IE", 14};
        static constexpr Field ae15ie{"AE15IE", 15};
        static constexpr Field pe0ie{"PE0IE", 16};
        static constexpr Field pe1ie{"PE1IE", 17};
        static constexpr Field pe2ie{"PE2IE", 18};
        static constexpr Field pe3ie{"PE3IE", 19};
        static constexpr Field pe4ie{"PE4IE", 20};
        static constexpr Field fields[]{
            ae0ie, ae1ie, ae2ie, ae3ie, ae4ie, ae5ie, ae6ie, ae7ie, ae8ie, ae9ie, ae10ie,
            ae11ie, ae12ie, ae13ie, ae14ie, ae15ie, pe0ie, pe1ie, pe2ie, pe3ie, pe4ie};
        static constexpr Register reg{"IER0", 0xC4, 0x0000'0000, fields};
    };
    /// Interrupt enables of ISR1's errors (18.15.44).
    struct Ier1 {
        static constexpr Field tohstxie{"TOHSTXIE", 0};
        static constexpr Field tolprxie{"TOLPRXIE", 1};
        static constexpr Field eccseie{"ECCSEIE", 2};
        static constexpr Field eccmeie{"ECCMEIE", 3};
        static constexpr Field crceie{"CRCEIE", 4};
        static constexpr Field pseie{"PSEIE", 5};
        static constexpr Field eotpeie{"EOTPEIE", 6};
        static constexpr Field lpwreie{"LPWREIE", 7};
        static constexpr Field gcwreie{"GCWREIE", 8};
        static constexpr Field gpwreie{"GPWREIE", 9};
        static constexpr Field gptxeie{"GPTXEIE", 10};
        static constexpr Field gprdeie{"GPRDEIE", 11};
        static constexpr Field gprxeie{"GPRXEIE", 12};
        static constexpr Field fields[]{
            tohstxie, tolprxie, eccseie, eccmeie, crceie, pseie, eotpeie, lpwreie, gcwreie,
            gpwreie, gptxeie, gprdeie, gprxeie};
        static constexpr Register reg{"IER1", 0xC8, 0x0000'0000, fields};
    };
    /// ISR0's errors forced (18.15.45).
    struct Fir0 {
        static constexpr Field fae0{"FAE0", 0, 1, Access::w};
        static constexpr Field fae1{"FAE1", 1, 1, Access::w};
        static constexpr Field fae2{"FAE2", 2, 1, Access::w};
        static constexpr Field fae3{"FAE3", 3, 1, Access::w};
        static constexpr Field fae4{"FAE4", 4, 1, Access::w};
        static constexpr Field fae5{"FAE5", 5, 1, Access::w};
        static constexpr Field fae6{"FAE6", 6, 1, Access::w};
        static constexpr Field fae7{"FAE7", 7, 1, Access::w};
        static constexpr Field fae8{"FAE8", 8, 1, Access::w};
        static constexpr Field fae9{"FAE9", 9, 1, Access::w};
        static constexpr Field fae10{"FAE10", 10, 1, Access::w};
        static constexpr Field fae11{"FAE11", 11, 1, Access::w};
        static constexpr Field fae12{"FAE12", 12, 1, Access::w};
        static constexpr Field fae13{"FAE13", 13, 1, Access::w};
        static constexpr Field fae14{"FAE14", 14, 1, Access::w};
        static constexpr Field fae15{"FAE15", 15, 1, Access::w};
        static constexpr Field fpe0{"FPE0", 16, 1, Access::w};
        static constexpr Field fpe1{"FPE1", 17, 1, Access::w};
        static constexpr Field fpe2{"FPE2", 18, 1, Access::w};
        static constexpr Field fpe3{"FPE3", 19, 1, Access::w};
        static constexpr Field fpe4{"FPE4", 20, 1, Access::w};
        static constexpr Field fields[]{
            fae0, fae1, fae2, fae3, fae4, fae5, fae6, fae7, fae8, fae9, fae10, fae11, fae12,
            fae13, fae14, fae15, fpe0, fpe1, fpe2, fpe3, fpe4};
        static constexpr Register reg{"FIR0", 0xD8, 0x0000'0000, fields};
    };
    /// ISR1's errors forced (18.15.46).
    struct Fir1 {
        static constexpr Field ftohstx{"FTOHSTX", 0, 1, Access::w};
        static constexpr Field ftolprx{"FTOLPRX", 1, 1, Access::w};
        static constexpr Field feccse{"FECCSE", 2, 1, Access::w};
        static constexpr Field feccme{"FECCME", 3, 1, Access::w};
        static constexpr Field fcrce{"FCRCE", 4, 1, Access::w};
        static constexpr Field fpse{"FPSE", 5, 1, Access::w};
        static constexpr Field feotpe{"FEOTPE", 6, 1, Access::w};
        static constexpr Field flpwre{"FLPWRE", 7, 1, Access::w};
        static constexpr Field fgcwre{"FGCWRE", 8, 1, Access::w};
        static constexpr Field fgpwre{"FGPWRE", 9, 1, Access::w};
        static constexpr Field fgptxe{"FGPTXE", 10, 1, Access::w};
        static constexpr Field fgprde{"FGPRDE", 11, 1, Access::w};
        static constexpr Field fgprxe{"FGPRXE", 12, 1, Access::w};
        static constexpr Field fields[]{
            ftohstx, ftolprx, feccse, feccme, fcrce, fpse, feotpe, flpwre, fgcwre, fgpwre,
            fgptxe, fgprde, fgprxe};
        static constexpr Register reg{"FIR1", 0xDC, 0x0000'0000, fields};
    };
    /// Video shadow control register (18.15.47).
    struct Vscr {
        static constexpr Field en{"EN", 0};
        static constexpr Field ur{"UR", 8};
        static constexpr Field fields[]{en, ur};
        static constexpr Register reg{"VSCR", 0x100, 0x0000'0000, fields};
    };
    /// LVCIDR in force (18.15.48).
    struct Lcvcidr {
        static constexpr Field vcid{"VCID", 0, 2};
        static constexpr Field fields[]{vcid};
        static constexpr Register reg{"LCVCIDR", 0x10C, 0x0000'0000, fields};
    };
    /// LCOLCR in force (18.15.49).
    struct Lcccr {
        static constexpr Field colc{"COLC", 0, 4, Access::r};
        static constexpr Field lpe{"LPE", 8, 1, Access::r};
        static constexpr Field fields[]{colc, lpe};
        static constexpr Register reg{"LCCCR", 0x110, 0x0000'0000, fields};
    };
    /// LPMCR in force (18.15.50).
    struct Lpmccr {
        static constexpr Field vlpsize{"VLPSIZE", 0, 8, Access::r};
        static constexpr Field lpsize{"LPSIZE", 16, 8, Access::r};
        static constexpr Field fields[]{vlpsize, lpsize};
        static constexpr Register reg{"LPMCCR", 0x118, 0x0000'0000, fields};
    };
    /// VMCR in force, its fields in other places (18.15.51).
    struct Vmccr {
        static constexpr Field vmt{"VMT", 0, 2, Access::r};
        static constexpr Field lpvsae{"LPVSAE", 2, 1, Access::r};
        static constexpr Field lpvbpe{"LPVBPE", 3, 1, Access::r};
        static constexpr Field lpvfpe{"LPVFPE", 4, 1, Access::r};
        static constexpr Field lpvae{"LPVAE", 5, 1, Access::r};
        static constexpr Field lphbpe{"LPHBPE", 6, 1, Access::r};
        static constexpr Field lphfe{"LPHFE", 7, 1, Access::r};
        static constexpr Field fbtaae{"FBTAAE", 8, 1, Access::r};
        static constexpr Field lpce{"LPCE", 9, 1, Access::r};
        static constexpr Field fields[]{vmt, lpvsae, lpvbpe, lpvfpe, lpvae, lphbpe, lphfe, fbtaae, lpce};
        static constexpr Register reg{"VMCCR", 0x138, 0x0000'0000, fields};
    };
    /// VPCR in force (18.15.52).
    struct Vpccr {
        static constexpr Field vpsize{"VPSIZE", 0, 14, Access::r};
        static constexpr Field fields[]{vpsize};
        static constexpr Register reg{"VPCCR", 0x13C, 0x0000'0000, fields};
    };
    /// VCCR in force (18.15.53).
    struct Vcccr {
        static constexpr Field numc{"NUMC", 0, 13, Access::r};
        static constexpr Field fields[]{numc};
        static constexpr Register reg{"VCCCR", 0x140, 0x0000'0000, fields};
    };
    /// VNPCR in force (18.15.54).
    struct Vnpccr {
        static constexpr Field npsize{"NPSIZE", 0, 13, Access::r};
        static constexpr Field fields[]{npsize};
        static constexpr Register reg{"VNPCCR", 0x144, 0x0000'0000, fields};
    };
    /// VHSACR in force (18.15.55).
    struct Vhsaccr {
        static constexpr Field hsa{"HSA", 0, 12, Access::r};
        static constexpr Field fields[]{hsa};
        static constexpr Register reg{"VHSACCR", 0x148, 0x0000'0000, fields};
    };
    /// VHBPCR in force (18.15.56).
    struct Vhbpccr {
        static constexpr Field hbp{"HBP", 0, 12, Access::r};
        static constexpr Field fields[]{hbp};
        static constexpr Register reg{"VHBPCCR", 0x14C, 0x0000'0000, fields};
    };
    /// VLCR in force (18.15.57).
    struct Vlccr {
        static constexpr Field hline{"HLINE", 0, 15, Access::r};
        static constexpr Field fields[]{hline};
        static constexpr Register reg{"VLCCR", 0x150, 0x0000'0000, fields};
    };
    /// VVSACR in force (18.15.58).
    struct Vvsaccr {
        static constexpr Field vsa{"VSA", 0, 10, Access::r};
        static constexpr Field fields[]{vsa};
        static constexpr Register reg{"VVSACCR", 0x154, 0x0000'0000, fields};
    };
    /// VVBPCR in force (18.15.59).
    struct Vvbpccr {
        static constexpr Field vbp{"VBP", 0, 10, Access::r};
        static constexpr Field fields[]{vbp};
        static constexpr Register reg{"VVBPCCR", 0x158, 0x0000'0000, fields};
    };
    /// VVFPCR in force (18.15.60).
    struct Vvfpccr {
        static constexpr Field vfp{"VFP", 0, 10, Access::r};
        static constexpr Field fields[]{vfp};
        static constexpr Register reg{"VVFPCCR", 0x15C, 0x0000'0000, fields};
    };
    /// VVACR in force (18.15.61).
    struct Vvaccr {
        static constexpr Field va{"VA", 0, 14, Access::r};
        static constexpr Field fields[]{va};
        static constexpr Register reg{"VVACCR", 0x160, 0x0000'0000, fields};
    };
    // ---- the wrapper ---------------------------------------------------------------

    /// Wrapper configuration register (18.16.1).
    struct Wcfgr {
        static constexpr Field dsim{"DSIM", 0, 1, host_enabled};
        static constexpr Field colmux{"COLMUX", 1, 3, host_enabled};
        static constexpr Field tesrc{"TESRC", 4, 1, host_enabled};
        static constexpr Field tepol{"TEPOL", 5, 1, host_enabled};
        static constexpr Field ar{"AR", 6, 1, host_enabled};
        static constexpr Field vspol{"VSPOL", 7, 1, host_enabled};
        static constexpr Field fields[]{dsim, colmux, tesrc, tepol, ar, vspol};
        static constexpr Register reg{"WCFGR", 0x400, 0x0000'0000, fields};
    };
    /// Wrapper control register (18.16.2).
    struct Wcr {
        static constexpr Field colm{"COLM", 0};
        static constexpr Field shtdn{"SHTDN", 1};
        static constexpr Field ltdcen{"LTDCEN", 2, 1, Access::rs};
        static constexpr Field dsien{"DSIEN", 3};
        static constexpr Field fields[]{colm, shtdn, ltdcen, dsien};
        static constexpr Register reg{"WCR", 0x404, 0x0000'0000, fields};
    };
    /// Wrapper interrupt enable register (18.16.3).
    struct Wier {
        static constexpr Field teie{"TEIE", 0};
        static constexpr Field erie{"ERIE", 1};
        static constexpr Field plllie{"PLLLIE", 9};
        static constexpr Field plluie{"PLLUIE", 10};
        static constexpr Field rrie{"RRIE", 13};
        static constexpr Field fields[]{teie, erie, plllie, plluie, rrie};
        static constexpr Register reg{"WIER", 0x408, 0x0000'0000, fields};
    };
    /// Wrapper interrupt and status register (18.16.4).
    struct Wisr {
        static constexpr Field teif{"TEIF", 0, 1, Access::r};
        static constexpr Field erif{"ERIF", 1, 1, Access::r};
        static constexpr Field busy{"BUSY", 2, 1, Access::r};
        static constexpr Field pllls{"PLLLS", 8, 1, Access::r};
        static constexpr Field plllif{"PLLLIF", 9, 1, Access::r};
        static constexpr Field plluif{"PLLUIF", 10, 1, Access::r};
        static constexpr Field rrs{"RRS", 12, 1, Access::r};
        static constexpr Field rrif{"RRIF", 13, 1, Access::r};
        static constexpr Field fields[]{teif, erif, busy, pllls, plllif, plluif, rrs, rrif};
        static constexpr Register reg{"WISR", 0x40C, 0x0000'0000, fields};
        /// The five flags WIFCR clears, at WIFCR's own positions; the rest is
        /// status.
        static constexpr uint32_t flags = teif | erif | plllif | plluif | rrif;
    };
    /// Wrapper interrupt flag clear register (18.16.5).
    struct Wifcr {
        static constexpr Field cteif{"CTEIF", 0, 1, Access::w};
        static constexpr Field cerif{"CERIF", 1, 1, Access::w};
        static constexpr Field cplllif{"CPLLLIF", 9, 1, Access::w};
        static constexpr Field cplluif{"CPLLUIF", 10, 1, Access::w};
        static constexpr Field crrif{"CRRIF", 13, 1, Access::w};
        static constexpr Field fields[]{cteif, cerif, cplllif, cplluif, crrif};
        static constexpr Register reg{"WIFCR", 0x410, 0x0000'0000, fields};
    };
    /// D-PHY configuration: the unit interval, the lanes' pins, the custom times' enables (18.16.6).
    struct Wpcr0 {
        static constexpr Field uix4{"UIX4", 0, 6};
        static constexpr Field swcl{"SWCL", 6};
        static constexpr Field swdl0{"SWDL0", 7};
        static constexpr Field swdl1{"SWDL1", 8};
        static constexpr Field hsicl{"HSICL", 9};
        static constexpr Field hsidl0{"HSIDL0", 10};
        static constexpr Field hsidl1{"HSIDL1", 11};
        static constexpr Field ftxsmcl{"FTXSMCL", 12};
        static constexpr Field ftxsmdl{"FTXSMDL", 13};
        static constexpr Field cdoffdl{"CDOFFDL", 14};
        static constexpr Field tddl{"TDDL", 16};
        static constexpr Field pden{"PDEN", 18};
        static constexpr Field tclkprepen{"TCLKPREPEN", 19};
        static constexpr Field tclkzeroen{"TCLKZEROEN", 20};
        static constexpr Field thsprepen{"THSPREPEN", 21};
        static constexpr Field thstrailen{"THSTRAILEN", 22};
        static constexpr Field thszeroen{"THSZEROEN", 23};
        static constexpr Field tlpxden{"TLPXDEN", 24};
        static constexpr Field thsexiten{"THSEXITEN", 25};
        static constexpr Field tlpxcen{"TLPXCEN", 26};
        static constexpr Field tclkposten{"TCLKPOSTEN", 27};
        static constexpr Field fields[]{
            uix4, swcl, swdl0, swdl1, hsicl, hsidl0, hsidl1, ftxsmcl, ftxsmdl, cdoffdl, tddl,
            pden, tclkprepen, tclkzeroen, thsprepen, thstrailen, thszeroen, tlpxden, thsexiten,
            tlpxcen, tclkposten};
        static constexpr Register reg{"WPCR0", 0x418, 0x0000'0000, fields};
    };
    /// D-PHY configuration: delays and slew rates (18.16.7).
    struct Wpcr1 {
        static constexpr Field hstxdcl{"HSTXDCL", 0, 2, host_enabled};
        static constexpr Field hstxddl{"HSTXDDL", 2, 2, host_enabled};
        static constexpr Field lpsrccl{"LPSRCCL", 6, 2, host_enabled};
        static constexpr Field lpsrcdl{"LPSRCDL", 8, 2, host_enabled};
        static constexpr Field sddc{"SDDC", 12, 1, host_enabled};
        static constexpr Field hstxsrccl{"HSTXSRCCL", 16, 2, host_enabled};
        static constexpr Field hstxsrcdl{"HSTXSRCDL", 18, 2, host_enabled};
        static constexpr Field flprxlpm{"FLPRXLPM", 22, 1, host_enabled};
        static constexpr Field lprxft{"LPRXFT", 25, 2, host_enabled};
        static constexpr Field fields[]{
            hstxdcl, hstxddl, lpsrccl, lpsrcdl, sddc, hstxsrccl, hstxsrcdl, flprxlpm, lprxft};
        static constexpr Register reg{"WPCR1", 0x41C, 0x0000'0000, fields};
    };
    /// D-PHY custom times (18.16.8).
    struct Wpcr2 {
        static constexpr Field tclkprep{"TCLKPREP", 0, 8, host_enabled};
        static constexpr Field tclkzero{"TCLKZERO", 8, 8, host_enabled};
        static constexpr Field thsprep{"THSPREP", 16, 8, host_enabled};
        static constexpr Field thstrail{"THSTRAIL", 24, 8, host_enabled};
        static constexpr Field fields[]{tclkprep, tclkzero, thsprep, thstrail};
        static constexpr Register reg{"WPCR2", 0x420, 0x0000'0000, fields};
    };
    /// D-PHY custom times (18.16.9).
    struct Wpcr3 {
        static constexpr Field thszero{"THSZERO", 0, 8, host_enabled};
        static constexpr Field tlpxd{"TLPXD", 8, 8, host_enabled};
        static constexpr Field thsexit{"THSEXIT", 16, 8, host_enabled};
        static constexpr Field tlpxc{"TLPXC", 24, 8, host_enabled};
        static constexpr Field fields[]{thszero, tlpxd, thsexit, tlpxc};
        static constexpr Register reg{"WPCR3", 0x424, 0x0000'0000, fields};
    };
    /// D-PHY custom times (18.16.10).
    struct Wpcr4 {
        static constexpr Field tclkpost{"TCLKPOST", 0, 8, host_enabled};
        static constexpr Field fields[]{tclkpost};
        static constexpr Register reg{"WPCR4", 0x428, 0x0000'0000, fields};
    };
    /// The regulator and the PLL (18.16.11).
    struct Wrpcr {
        static constexpr Field pllen{"PLLEN", 0};
        static constexpr Field ndiv{"NDIV", 2, 7, pll_enabled};
        static constexpr Field idf{"IDF", 11, 4, pll_enabled};
        static constexpr Field odf{"ODF", 16, 2, pll_enabled};
        static constexpr Field regen{"REGEN", 24};
        static constexpr Field fields[]{pllen, ndiv, idf, odf, regen};
        static constexpr Register reg{"WRPCR", 0x430, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{
        Vr::reg, Cr::reg, Ccr::reg, Lvcidr::reg, Lcolcr::reg, Lpcr::reg, Lpmcr::reg, Pcr::reg,
        Gvcidr::reg, Mcr::reg, Vmcr::reg, Vpcr::reg, Vccr::reg, Vnpcr::reg, Vhsacr::reg,
        Vhbpcr::reg, Vlcr::reg, Vvsacr::reg, Vvbpcr::reg, Vvfpcr::reg, Vvacr::reg, Lccr::reg,
        Cmcr::reg, Ghcr::reg, Gpdr::reg, Gpsr::reg, Tccr0::reg, Tccr1::reg, Tccr2::reg,
        Tccr3::reg, Tccr4::reg, Tccr5::reg, Clcr::reg, Cltcr::reg, Dltcr::reg, Pctlr::reg,
        Pconfr::reg, Pucr::reg, Pttcr::reg, Psr::reg, Isr0::reg, Isr1::reg, Ier0::reg,
        Ier1::reg, Fir0::reg, Fir1::reg, Vscr::reg, Lcvcidr::reg, Lcccr::reg, Lpmccr::reg,
        Vmccr::reg, Vpccr::reg, Vcccr::reg, Vnpccr::reg, Vhsaccr::reg, Vhbpccr::reg, Vlccr::reg,
        Vvsaccr::reg, Vvbpccr::reg, Vvfpccr::reg, Vvaccr::reg, Wcfgr::reg, Wcr::reg, Wier::reg,
        Wisr::reg, Wifcr::reg, Wpcr0::reg, Wpcr1::reg, Wpcr2::reg, Wpcr3::reg, Wpcr4::reg,
        Wrpcr::reg};
    static constexpr RegisterBlock block{"dsi_v1", 0x434, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word VR;
        Word CR;
        Word CCR;
        Word LVCIDR;
        Word LCOLCR;
        Word LPCR;
        Word LPMCR;
        Word reserved0[4];
        Word PCR;
        Word GVCIDR;
        Word MCR;
        Word VMCR;
        Word VPCR;
        Word VCCR;
        Word VNPCR;
        Word VHSACR;
        Word VHBPCR;
        Word VLCR;
        Word VVSACR;
        Word VVBPCR;
        Word VVFPCR;
        Word VVACR;
        Word LCCR;
        Word CMCR;
        Word GHCR;
        Word GPDR;
        Word GPSR;
        Word TCCR[6];
        Word reserved1;
        Word CLCR;
        Word CLTCR;
        Word DLTCR;
        Word PCTLR;
        Word PCONFR;
        Word PUCR;
        Word PTTCR;
        Word PSR;
        Word reserved2[2];
        Word ISR[2];
        Word IER[2];
        Word reserved3[3];
        Word FIR[2];
        Word reserved4[8];
        Word VSCR;
        Word reserved5[2];
        Word LCVCIDR;
        Word LCCCR;
        Word reserved6;
        Word LPMCCR;
        Word reserved7[7];
        Word VMCCR;
        Word VPCCR;
        Word VCCCR;
        Word VNPCCR;
        Word VHSACCR;
        Word VHBPCCR;
        Word VLCCR;
        Word VVSACCR;
        Word VVBPCCR;
        Word VVFPCCR;
        Word VVACCR;
        Word reserved8[167];
        Word WCFGR;
        Word WCR;
        Word WIER;
        Word WISR;
        Word WIFCR;
        Word reserved9;
        Word WPCR[5];
        Word reserved10;
        Word WRPCR;
    };
};

static_assert(well_formed(DsiV1Regs::block));
static_assert(offsetof(DsiV1Regs::Block<MmioWord>, PCR) == DsiV1Regs::Pcr::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, CLCR) == DsiV1Regs::Clcr::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, ISR) == DsiV1Regs::Isr0::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, FIR) == DsiV1Regs::Fir0::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, VSCR) == DsiV1Regs::Vscr::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, LCVCIDR) == DsiV1Regs::Lcvcidr::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, LPMCCR) == DsiV1Regs::Lpmccr::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, VMCCR) == DsiV1Regs::Vmccr::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, WCFGR) == DsiV1Regs::Wcfgr::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, WPCR) == DsiV1Regs::Wpcr0::reg.offset &&
                  offsetof(DsiV1Regs::Block<MmioWord>, WRPCR) == DsiV1Regs::Wrpcr::reg.offset &&
                  sizeof(DsiV1Regs::Block<MmioWord>) == DsiV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
