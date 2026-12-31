# The two names of a bit whose name follows FIFOEN, a field the headers
# spell their own way, and a field an SVD spells its own way.
version = Version(
    families=["stm32g0", "stm32g4", "stm32h5"],
    instances=r"US?ART\d+",
    prefixes=["USART"],
    structs=[("USART_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CR1.RXNEIE_RXFNEIE": "RXNEIE",    # 33.8.1, 33.8.2: one bit, two names
        "CR1.TXEIE_TXFNFIE": "TXEIE",
        "CR1.RXFNEIE": "RXNEIE",
        "CR1.TXFNFIE": "TXEIE",
        "ISR.RXNE_RXFNE": "RXNE",          # 33.8.9, 33.8.10
        "ISR.TXE_TXFNF": "TXE",
        "ISR.RXFNE": "RXNE",
        "ISR.TXFNF": "TXE",
        "ISR.NF": "NE",
        "ICR.NCF": "NECF",                 # 33.8.11
        "CR2.ABRMODE": "ABRMOD",           # 33.8.3
        "CR2.TAINV": "DATAINV",
    },
    known=[
        # 33.8.1: M is bits 28 and 12, which the headers' one macro spells
        # as a mask of two bits from bit 12 on.
        Known("stm32*.h", "CR1", "M", "extra", "bits 28 and 12, described as M1 and M0: 33.8.1"),
        # The headers name the LPUART's wider divisor and the two halves of
        # this one; 33.8.5 has one field of 16 bits.
        Known("stm32*.h", "BRR", "BRR", "absent", "33.8.5"),
        Known("stm32*.h", "BRR", "LPUART", "extra", "the LPUART's divisor: 34.7.5"),
        Known("STM32G*.svd:*", "BRR", "BRR", "absent", "in two halves there: 33.8.5"),
        Known("STM32G0*.svd:*", "BRR", "BRR_*", "extra", "33.8.5"),
        Known("STM32G474.svd:*", "BRR", "DIV_*", "extra", "33.8.5"),
        # Fields an SVD gives bit by bit or in halves.
        Known("STM32G474.svd:*", "CR1", "DE[AD]T", "absent", "bit by bit there: 40.8.1"),
        Known("STM32G474.svd:*", "CR1", "DE[AD]T[0-4]", "extra", "40.8.1"),
        Known("STM32G474.svd:*", "CR2", "ABRMOD", "absent", "bit by bit there: 40.8.3"),
        Known("STM32G474.svd:*", "CR2", "ABRMOD[01]", "extra", "40.8.3"),
        Known("STM32G*.svd:*", "CR2", "ADD", "absent", "in two halves there: 33.8.3"),
        Known("STM32G*.svd:*", "CR2", "ADD*_*", "extra", "33.8.3"),
        Known("STM32H562.svd:*", "CR3", "WUS", "absent", "bit by bit there: 56.8.4"),
        Known("STM32H562.svd:*", "CR3", "WUS[01]", "extra", "56.8.4"),
        # These files carry the FIFOEN = 0 view alone.
        Known("STM32G474.svd:*", "ISR", "", "reset", "0x000000C0: 40.8.10"),
    ],
)
