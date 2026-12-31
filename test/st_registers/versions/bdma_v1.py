BY_BIT = "10.6.1, 10.6.2: the file numbers the flags by their bit, not by their channel"

version = Version(
    families=["stm32g0", "stm32g4"],
    instances=r"DMA\d?",
    prefixes=["DMA"],
    structs=[("DMA_TypeDef", 0x00, 1, 0, 0), ("DMA_Channel_TypeDef", 0x08, 8, 0x14, 1)],
    known=[
        # The channels a part has not (RM0444 table 49, RM0440 table 87): the block is described with eight.
        Known("STM32G031.svd:*", "C*[678]", "", "absent", "five channels on the G03x and G04x"),
        Known("STM32G071.svd:*", "C*8", "", "absent", "seven channels on the G0"),
        Known("STM32G0B1.svd:*", "C*8", "", "absent", "the same"),
        Known("stm32g0*.h", "ISR", "*IF8", "absent", "the same"),
        Known("stm32g0*.h", "IFCR", "*IF8", "absent", "the same"),
        Known("STM32G0[7B]1.svd:*", "ISR", "*IF8", "absent", "the same"),
        Known("STM32G0B1.svd:*", "IFCR", "*IF8", "absent", "the same"),
        Known("stm32g4[134]1x[bx].h", "ISR", "*IF[78]", "absent", "six channels on category 2"),
        Known("stm32g4[134]1x[bx].h", "IFCR", "*IF[78]", "absent", "the same"),
        Known("stm32gbk1cb.h", "ISR", "*IF[78]", "absent", "the same"),
        Known("stm32gbk1cb.h", "IFCR", "*IF[78]", "absent", "the same"),
        Known("STM32G031.svd:*", "ISR", "*", "absent", BY_BIT),
        Known("STM32G031.svd:*", "ISR", "*", "extra", BY_BIT),
        Known("STM32G031.svd:*", "ISR", "*", "position", BY_BIT),
        Known("STM32G0[37]1.svd:*", "IFCR", "*", "absent", BY_BIT),
        Known("STM32G0[37]1.svd:*", "IFCR", "*", "extra", BY_BIT),
        Known("STM32G0[37]1.svd:*", "IFCR", "*", "position", BY_BIT),
        Known("STM32G0[37]1.svd:*", "IFCR", "*", "access", "w: 10.6.2"),
        Known("STM32G474.svd:*", "IFCR", "C*", "absent", "12.6.2: the file leaves the C of CGIFx out"),
        Known("STM32G474.svd:*", "IFCR", "[GTH]*", "extra", "the same"),
    ],
)
