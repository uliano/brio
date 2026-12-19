// The host tests of qingke/delay.hpp's wait over the QingKe V2's
// thirty-two-bit counter (CNT and CMP, the CH32V00x): test_qingke_delay's
// source, built for that width.
// Run with: ctest --preset host (or ctest --preset host -R test_qingke_delay_v2)

#define BRIO_TEST_STK32 1
#include "../test_qingke_delay/main.cpp"
