// The suites of the DMA on a CH32 (test/wch/dma_engines_suite.hpp, and in it
// test/st/bdma_v1_suite.hpp) on a PC chip with
// one controller of seven channels, as a CH32V003 or a CH32V006 has (brio/host/sim_dma_wch.hpp): the
// letters a board runs, under cores of different speeds. A letter must pass on
// all of them, and the driver must break no rule of the manual on the way.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include "../wch/sim_dma_desk.hpp"

using namespace brio;

using Desk = SimWchDmaDesk<false>;
using Suite = WchDmaSuite<Desk>;

TEST_CASE("the DMA's suites on a PC chip laid out as a CH32") { sim_run_letters<Desk, Suite>(); }
