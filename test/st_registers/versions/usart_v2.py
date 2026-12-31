# A flag the headers name after the sampling table, and two fields they and
# the SVD files print in mixed case.
version = Version(
    families=["stm32f4"],
    instances=r"US?ART\d+",
    prefixes=["USART"],
    structs=[("USART_TypeDef", 0x00, 1, 0, 0)],
    names={
        "SR.NE": "NF",                       # 25.6.1
        "BRR.DIV_Mantissa": "DIV_MANTISSA",  # 25.6.3
        "BRR.DIV_Fraction": "DIV_FRACTION",
    },
    known=[
        # The files give the two set bits sixteen places too high, as three of
        # the four manuals' headings do; their register maps have them at 7
        # and 6.
        Known("STM32F4*.svd:*", "SR", "", "reset", "0x000000C0: 25.6.8", 0x00C00000),
        # The files describe what a UART lacks by leaving it out.
        Known("STM32F4*.svd:UART*", "SR", "CTS", "absent", "a UART reserves it: 25.6.1"),
        Known("STM32F4*.svd:UART*", "CR2", "CLKEN", "absent", "25.6.5"),
        Known("STM32F4*.svd:UART*", "CR2", "CPOL", "absent", "25.6.5"),
        Known("STM32F4*.svd:UART*", "CR2", "CPHA", "absent", "25.6.5"),
        Known("STM32F4*.svd:UART*", "CR2", "LBCL", "absent", "25.6.5"),
        Known("STM32F4*.svd:UART*", "CR3", "SCEN", "absent", "25.6.6"),
        Known("STM32F4*.svd:UART*", "CR3", "NACK", "absent", "25.6.6"),
        Known("STM32F4*.svd:UART*", "CR3", "CTS*", "absent", "no flow control: RM0090 30.5"),
        Known("STM32F4*.svd:UART*", "CR3", "RTSE", "absent", "RM0090 30.5"),
        Known("STM32F4*.svd:UART*", "GTPR", "", "absent", "its PSC is the IrDA mode's: 25.6.7"),
    ],
)
