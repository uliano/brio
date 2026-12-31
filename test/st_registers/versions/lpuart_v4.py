# The headers have one struct and one set of macros for the USART and the
# LPUART: every USART field the LPUART has not is in them, and the
# manual's register pages (34.7) are what says that the LPUART reserves it.
usart_only = {
    "CR1": ["OVER8", "RTOIE", "EOBIE"],
    "CR2": ["SLVEN", "DIS_NSS", "LBDL", "LBDIE", "LBCL", "CPHA", "CPOL", "CLKEN", "LINEN", "ABREN", "ABRMODE", "RTOEN"],
    "CR3": ["IREN", "IRLP", "NACK", "SCEN", "ONEBIT", "SCARCNT", "TCBGTIE"],
    "RQR": ["ABRRQ"],
    "ISR": ["LBDF", "RTOF", "EOBF", "UDR", "ABRE", "ABRF", "TCBGT"],
    "ICR": ["TXFECF", "TCBGTCF", "LBDCF", "RTOCF", "EOBCF", "UDRCF"],
    "GTPR": [""],
    "RTOR": [""],
}

version = Version(
    families=["stm32g0", "stm32g4", "stm32h5"],
    instances=r"LPUART\d*",
    prefixes=["USART"],
    structs=[("USART_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CR1.RXNEIE_RXFNEIE": "RXNEIE",    # 34.7.1, 34.7.2: one bit, two names
        "CR1.TXEIE_TXFNFIE": "TXEIE",
        "CR1.RXFNEIE": "RXNEIE",
        "CR1.TXFNFIE": "TXEIE",
        "CR1.DEDT0": "DEDT",
        "ISR.RXNE_RXFNE": "RXNE",          # 34.7.7, 34.7.8
        "ISR.TXE_TXFNF": "TXE",
        "ISR.RXFNE": "RXNE",
        "ISR.TXFNF": "TXE",
        "ISR.NF": "NE",
        "ICR.NCF": "NECF",                 # 34.7.9
        "CR2.TAINV": "DATAINV",            # 34.7.3
        "BRR.LPUART": "BRR",               # 34.7.5
    },
    known=[
        *[Known("stm32*.h", register, field, "extra", "the USART's: 34.7 reserves it")
          for register, fields in usart_only.items() for field in fields],
        Known("stm32*.h", "CR1", "M", "extra", "bits 28 and 12, described as M1 and M0: 34.7.1"),
        Known("stm32*.h", "BRR", "BRR", "position", "the USART's 16 bits; 20 here: 41.7.5, 57.7.6"),
        # Fields an SVD gives bit by bit or in halves.
        Known("STM32G474.svd:*", "CR1", "DEDT", "position", "bit by bit there: 41.7.1"),
        Known("STM32G474.svd:*", "CR1", "DEAT", "absent", "bit by bit there: 41.7.1"),
        Known("STM32G474.svd:*", "CR1", "DE[AD]T[0-4]", "extra", "41.7.1"),
        Known("STM32G*.svd:*", "CR2", "ADD", "absent", "in two halves there: 34.7.3"),
        Known("STM32G*.svd:*", "CR2", "ADD*_*", "extra", "34.7.3"),
        Known("STM32H562.svd:*", "CR3", "WUS", "absent", "bit by bit there: 57.7.4"),
        Known("STM32H562.svd:*", "CR3", "WUS[01]", "extra", "57.7.4"),
        # A request the LPUART has no auto baud rate for.
        Known("STM32G0[37]1.svd:*", "RQR", "ABRRQ", "extra", "reserved: 34.7.6"),
        # These files carry the FIFOEN = 0 view alone, and two of them that
        # view under the other one's reset value.
        Known("STM32G0B1.svd:*", "ISR", "", "reset", "0x000000C0 with FIFOEN = 0: 34.7.8"),
        Known("STM32H562.svd:*", "ISR", "", "reset", "0x000000C0 with FIFOEN = 0: 57.7.9"),
        Known("STM32G071.svd:*", "HWCFGR[12]", "", "extra", "an identification register no manual documents"),
        Known("STM32G071.svd:*", "VERR", "", "extra", "the same"),
        Known("STM32G071.svd:*", "IPIDR", "", "extra", "the same"),
        Known("STM32G071.svd:*", "SIDR", "", "extra", "the same"),
    ],
)
