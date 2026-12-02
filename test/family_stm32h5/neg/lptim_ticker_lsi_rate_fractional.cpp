// A stated LSI rate that is not a whole number of ticks a second (33000 is
// not a multiple of 2^5): the kernel would convert time with a rate slower
// than the ticks run, and wake early.
// mcu: stm32h562xx
#include "stm32h5/lptim_ticker.hpp"
using Tb = brio::LptimTicker<brio::LptimTickerConfig{.source = brio::LptimTickerSource::lsi, .lsi_hz = 33'000}>;
unsigned f() { return Tb::ticks(); }
