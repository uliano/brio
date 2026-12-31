version = Version(
    families=["stm32f4", "stm32g0", "stm32g4"],
    instances=r"RNG",
    prefixes=["RNG"],
    structs=[("RNG_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("stm32f4*.h", "CR", "CED", "absent", "reserved on the STM32F4: RM0090 24.4.1"),
        Known("STM32F4*.svd:RNG", "CR", "CED", "absent", "reserved on the STM32F4: RM0090 24.4.1"),
        # The STM32G071 has no generator; its SVD file describes one all the same.
        Known("STM32G071.svd:RNG", "CR", "BYP", "extra", "bit 6 is reserved: RM0444 19.7.1"),
    ],
)
