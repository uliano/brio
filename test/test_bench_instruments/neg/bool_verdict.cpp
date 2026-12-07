// A typed verdict judges a number; a flag is verdict()'s.
// refused: a typed verdict takes an integer
#include "util/testbench.hpp"

struct Sink {
    static bool write_byte(uint8_t) { return true; }
};

void f() {
    brio::TestBench<Sink> bench;
    bench.equals("a flag", true, true);
}
