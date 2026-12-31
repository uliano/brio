version = Version(
    families=["stm32h5"],
    instances=r"RNG",
    prefixes=["RNG"],
    structs=[("RNG_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32H562.svd:RNG", "CR", "", "reset", "RM0481 36.7.1 gives 0x00800D00"),
    ] + [
        # Another generator, with health test registers of its own, which
        # RM0481 describes apart in its chapter 37 for the STM32H543 and H553;
        # the STM32H5E4, H5E5, H5F4 and H5F5 headers declare the same
        # registers. The STM32H5's table refuses it.
        Known(source, "*", "*", what, "the generator of RM0481 chapter 37, not this one")
        for source in ("stm32h5[45]3xx.h", "stm32h5[ef][45]xx.h")
        for what in ("extra", "position")
    ] + [
        Known("stm32h5[ef][45]xx.h", "NSCR", "EN_OSC*", "absent", "not this generator"),
    ],
)
