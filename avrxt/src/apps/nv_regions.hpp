// nv_regions.hpp - which suite of this project writes which flash, so
// that no two of them write the same page.
//
// Flash outlives an image: what one suite leaves in a page is what the
// next image flashed on the same board finds there, and a suite that
// judges what it finds (test_avr_nvheap's mount, its letter v) judges
// whatever wrote that page last. So each page a suite writes is that
// suite's alone. Under the bench geometry (BOOTSIZE = 128, CODESIZE = 0;
// docs/avrxt/nvm.md) every image's code and .data initializers sit below
// the BOOT boundary and its .rodata from 0x18000 up, and the hole between
// them - the scratch region of test_avr_nvm, the middle zone of
// test_avr_nvheap - is split at a fixed page:
//
//   BOOT end .. + nvm_scratch_pages   test_avr_nvm's letters d, e and m
//   the rest of the hole, up to the   test_avr_nvheap's heap (and its map
//   .rodata; the map home under FLASHEND  home); the tail zone above the
//                                      .rodata is not given to the heap,
//                                      because a longer .rodata of another
//                                      image is flashed over its bottom
//
// test_avr_nvm's letter g works on two pages of its own above the .rodata
// (docs/avrxt/nvm.md, its wear budget) and is outside both suites' `z`.
// The EEPROM is test_avr_nvm's alone; the User Row is written by its
// letter u only, outside `z`, and every suite reads the label back.
#pragma once

#include <stdint.h>

/// The pages, from the BOOT boundary up, that test_avr_nvm erases and
/// programs: 32, the largest erase command's block (FLMPER32), so its
/// 32-page leg takes exactly the suite's own pages.
inline constexpr uint16_t nvm_scratch_pages = 32;
