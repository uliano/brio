ACK = "bit 20 is reserved: 10.5.5"

version = Version(
    families=["stm32f4"],
    instances=r"DMA[12]",
    prefixes=["DMA"],
    structs=[("DMA_TypeDef", 0x00, 1, 0, 0), ("DMA_Stream_TypeDef", 0x10, 8, 0x18, 0)],
    known=[
        Known("*", "SxCR*", "ACK", "extra", ACK),
        # RM0430, the manual of those two parts, was not read: the driver leaves the bit at 0 and
        # reaches channels 0 to 7, as on every other part.
        Known("stm32f4[12]3xx.h", "SxCR*", "CHSEL", "position",
              "three bits in 10.5.5; the STM32F413 and F423 alone have a fourth, for channels 8 to 15"),
    ],
)
