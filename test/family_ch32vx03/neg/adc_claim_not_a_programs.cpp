// mcu: ch32v203f6 ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A STREAM STARTED BY HAND. claim_stream(), the quiet and the engine's arming,
// is start_stream()'s first half and not a program's verb: a quiet claimed
// twice would read the hardware trigger it had held off as never armed and
// lose it, the stream then never starting. A program's call must not compile.
#include "ch32vx03/adc.hpp"
#include "ch32vx03/dma.hpp"

using Row = brio::DmaRequestOf<brio::DmaRequest::adc1>;
using Source = brio::DmaPingPongEngine<Row::controller, Row::channel, uint16_t>;
void f() { (void)brio::Adc<1>::claim_stream<Source>(); }
