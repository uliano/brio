// mcu: ch32x035r8 ch32x035c8 ch32x035g8u ch32x035g8r ch32x035f8 ch32x035f7 ch32x033f8
// A chip whose pads move by column refuses a table that has no route() of the
// shape st_route() asks for (st/chip.hpp): here its argument is an enum, which
// a column number does not turn into.
#include "ch32x035/chip.hpp"

enum class Column : uint8_t { first };
struct Table : brio::Ch32x035Chip {
    template <uint8_t n>
    static bool route(Column) {
        return n != 0u;
    }
};
bool f() { return brio::st_route<Table, 1>(0); }
