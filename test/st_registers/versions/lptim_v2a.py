version = Version(
    families=["stm32h5"],
    instances=r"LPTIM\d",
    prefixes=["LPTIM"],
    structs=[("LPTIM_TypeDef", 0x00, 1, 0, 0)],
    known=[
        # The file has two registers at each of these offsets, one per mode; the one read last is the input
        # mode's, which has no compare handshake.
        Known("STM32H562.svd:*", "ISR", "CMP2OK", "absent", "bit 19: 48.7.2"),
        Known("STM32H562.svd:*", "ICR", "CMP2OKCF", "absent", "bit 19: 48.7.5"),
        Known("STM32H562.svd:*", "DIER", "CMP2OKIE", "absent", "bit 19: 48.7.8"),
    ],
)
