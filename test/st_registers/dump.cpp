// dump - prints every register description of brio/st/regs/ as text, one
// line per block, register and field, for compare.py to hold against ST's
// device headers and SVD files. A new description is included here and
// added to the list in main().
//
//     block <version> <size>
//     reg <name> <offset> <reset> <count> <stride> <first> <view or ->
//     field <name> <position> <width> <access> <lock or ->

#include <stdio.h>

#include "st/regs/spi_v3.hpp"

namespace {

using namespace brio;

const char* access_name(Access a) {
    switch (a) {
        case Access::rw: return "rw";
        case Access::r: return "r";
        case Access::w: return "w";
        case Access::rc_w0: return "rc_w0";
        case Access::rc_w1: return "rc_w1";
        case Access::rs: return "rs";
        case Access::port: return "port";
    }
    return "?";
}

void print_block(const RegisterBlock& b) {
    printf("block %s 0x%x\n", b.name, b.size);
    for (uint8_t i = 0; i < b.register_count; ++i) {
        const Register& r = b.registers[i];
        printf("reg %s 0x%x 0x%x %u 0x%x %u %s\n", r.name, r.offset, static_cast<unsigned>(r.reset), r.repeat.count,
               r.repeat.stride, r.repeat.first, r.view != nullptr ? r.view : "-");
        for (uint8_t f = 0; f < r.field_count; ++f) {
            const Field& x = r.fields[f];
            printf("field %s %u %u %s %s\n", x.name, x.pos, x.width, access_name(x.access),
                   x.lock != nullptr ? x.lock->name : "-");
        }
    }
}

} // namespace

int main() {
    print_block(SpiV3Regs::block);
    return 0;
}
