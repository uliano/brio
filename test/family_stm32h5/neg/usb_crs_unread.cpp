// The USB device on an RM0481 part other than the STM32H562/H563: the
// block is there, but its 48 MHz is the HSI48 trimmed by the CRS, whose
// tolerance limit is the HSI48's trimming step, a data-sheet figure read
// for those two parts alone - so Usb::init() is refused by name, on its
// own message (the H573 shares the H563's peripheral set, the H523 is the
// smallest class with the block).
// mcu: stm32h573xx stm32h523xx
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
struct D {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = brio::usb_configuration_head(9, 0);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
void f() { (void)brio::Usb::init<D>(brio::Clock<brio::ClockSource::hsi, 32'000'000>{}); }
