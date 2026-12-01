// A stated LSI rate outside DS14258 table 47's 29.76..33.6 kHz is not this
// oscillator.
// mcu: stm32h562xx
#include "stm32h5/lptim_ticker.hpp"
using Tb = brio::LptimTicker<brio::LptimTickerConfig{.source = brio::LptimTickerSource::lsi, .lsi_hz = 40'000}>;
unsigned f() { return Tb::ticks(); }
