# Most of the SVD files spell a pad's field with its register's name.
SPELLED = {"MODER": ("MODER", "MODE"), "OSPEEDR": ("OSPEEDR", "OSPEED"), "PUPDR": ("PUPDR", "PUPD"),
           "IDR": ("IDR", "ID"), "ODR": ("ODR", "OD"), "AFRL": ("AFRL", "AFSEL"), "AFRH": ("AFRH", "AFSEL")}

version = Version(
    families=["stm32f4", "stm32g0", "stm32g4", "stm32h5"],
    instances=r"GPIO[A-K]",
    prefixes=["GPIO"],
    structs=[("GPIO_TypeDef", 0x00, 1, 0, 0)],
    names={f"{register}.{theirs}{pad}": f"{ours}{pad}"
           for register, (theirs, ours) in SPELLED.items() for pad in range(16)},
    known=[
        # A register the family has not got.
        Known("STM32F4*.svd:*", "BRR", "", "absent", "RM0090 8.4: the STM32F4's port ends at AFRH"),
        Known("STM32F4*.svd:*", "HSLVR", "", "absent", "RM0090 8.4: the same"),
        Known("STM32F4*.svd:*", "SECCFGR", "", "absent", "RM0090 8.4: the same"),
        Known("STM32G0*.svd:*", "HSLVR", "", "absent", "RM0444 7.5: the STM32G0's port ends at BRR"),
        Known("STM32G0*.svd:*", "SECCFGR", "", "absent", "RM0444 7.5: the same"),
        Known("STM32G4*.svd:*", "HSLVR", "", "absent", "RM0440 9.4: the STM32G4's port ends at BRR"),
        Known("STM32G4*.svd:*", "SECCFGR", "", "absent", "RM0440 9.4: the same"),
        Known("STM32H562.svd:GPIOI", "AFRH", "", "absent",
              "the register map of RM0481 13.4.14 has it on ports A to H; port I has pads 0 to 11, and 13.4.9 only AFRL"),
        # A reset value that is a port's and not the block's: the chips' tables hold them (GpioV2Reset).
        Known("STM32F4*.svd:GPIOA", "MODER", "", "reset", "RM0090 8.4.1", 0xA8000000),
        Known("STM32F4*.svd:GPIOB", "MODER", "", "reset", "RM0090 8.4.1", 0x00000280),
        Known("STM32F4*.svd:GPIO[C-K]", "MODER", "", "reset", "RM0090 8.4.1: an STM32F4's pads come up as inputs", 0),
        Known("STM32G0*.svd:GPIOA", "MODER", "", "reset", "RM0444 7.5.1", 0xEBFFFFFF),
        Known("STM32G4*.svd:GPIOA", "MODER", "", "reset", "RM0440 9.4.1", 0xABFFFFFF),
        Known("STM32G4*.svd:GPIOB", "MODER", "", "reset", "RM0440 9.4.1", 0xFFFFFEBF),
        Known("STM32G[04]*.svd:GPIOA", "OSPEEDR", "", "reset", "RM0444 7.5.3, RM0440 9.4.3", 0x0C000000),
        Known("STM32F4*.svd:GPIOB", "OSPEEDR", "", "reset", "RM0090 8.4.3", 0x000000C0),
        Known("STM32G4*.svd:GPIOB", "OSPEEDR", "", "reset", "RM0440 9.4.3 says 0 for this port", 0x000000C0),
        Known("STM32G0*.svd:GPIOA", "PUPDR", "", "reset", "RM0444 7.5.4", 0x24000000),
        Known("STM32[FG]4*.svd:GPIOA", "PUPDR", "", "reset", "RM0090 8.4.4, RM0440 9.4.4", 0x64000000),
        Known("STM32[FG]4*.svd:GPIOB", "PUPDR", "", "reset", "RM0090 8.4.4, RM0440 9.4.4", 0x00000100),
        # The STM32H562's file gives every port the values of port A.
        Known("STM32H562.svd:GPIOA", "MODER", "", "reset", "RM0481 13.4.1", 0xABFFFFFF),
        Known("STM32H562.svd:GPIOA", "OSPEEDR", "", "reset", "RM0481 13.4.3", 0x0C000000),
        Known("STM32H562.svd:GPIOA", "PUPDR", "", "reset", "RM0481 13.4.4", 0x64000000),
        Known("STM32H562.svd:GPIO[B-I]", "MODER", "", "reset",
              "RM0481 13.4.1: 0xFFFFFEBF for port B, 0x00FFFFFF for port I, 0xFFFFFFFF for the others", 0xABFFFFFF),
        Known("STM32H562.svd:GPIO[B-I]", "OSPEEDR", "", "reset", "RM0481 13.4.3: 0xC0 for port B, 0 for the others",
              0x0C000000),
        Known("STM32H562.svd:GPIO[B-I]", "PUPDR", "", "reset", "RM0481 13.4.4: 0x100 for port B, 0 for the others",
              0x64000000),
    ],
)
