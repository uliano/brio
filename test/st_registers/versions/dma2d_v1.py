version = Version(
    families=["stm32f4"],
    instances=r"DMA2D",
    prefixes=["DMA2D"],
    structs=[("DMA2D_TypeDef", 0x00, 1, 0, 0)],
    names={
        "OCOLR.APLHA": "ALPHA",    # 11.5.15; its register map prints the same slip
        "FGCLUT.APLHA": "ALPHA",   # 11.3.5, table 57
        "BGCLUT.APLHA": "ALPHA",
    },
    known=[
        Known("*.h", "[FB]GCLUT*", "", "extra", "words 1 to 255 of the 256 of 11.3.5, described by the first"),
    ],
)
