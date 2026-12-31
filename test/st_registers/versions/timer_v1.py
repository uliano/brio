version = Version(
    families=["stm32f4"],
    instances=r"TIM\d+",
    prefixes=["TIM"],
    structs=[("TIM_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CCR.CCR1": "CCR", "CCR.CCR2": "CCR", "CCR.CCR3": "CCR", "CCR.CCR4": "CCR",
        "CCMR1.ICPCS": "IC1PSC", "CCMR1.IC2PCS": "IC2PSC", "CCMR2.O24CE": "OC4CE",
        "OR.IT4_RMP": "TI4_RMP", "OR.RMP": "TI1_RMP",
    },
    known=[
        # The description is the largest timer; TIM1 and TIM8 are held to all of it.
        Known("*.svd:TIM[2-79]", "*", "*", "absent", "a smaller timer lacks it: 18.4, 19.4, 20.4"),
        Known("*.svd:TIM1[0-4]", "*", "*", "absent", "a smaller timer lacks it: 19.4, 19.5"),
        Known("*.svd:TIM[2-5]", "*", "*_[HL]", "extra", "the two halves of a 32-bit register: 18.4.10"),
        Known("*.svd:TIM[16789]", "*", "*", "position", "16 bits, the 32-bit register's low half; ICxF is 4: 19.4.6"),
        Known("*.svd:TIM1[0-4]", "*", "*", "position", "the same"),
        Known("*.svd:TIM[2-5]", "DMAR", "DMAB", "position", "the same: 18.4.18"),
        Known("*.h", "CCR*", "CCR", "position", "32 bits on TIM2 and TIM5: 18.4.13"),
        Known("*.h", "DMAR", "DMAB", "position", "32 bits on TIM1 and TIM8: 17.4.20"),
        Known("*.svd:*", "ARR", "", "reset", "all ones, over the counter's width: 17.4.12, 18.4.12"),
        Known("*.svd:TIM[18]", "CCER", "CC4NP", "absent", "bit 15: 17.4.9"),
        Known("*.svd:TIM[18]", "OR", "", "absent", "TIM2's, TIM5's and TIM11's: 18.4.19, 18.4.20, 19.5.11"),
        Known("stm32f410*.h", "OR", "ITR1_RMP", "absent", "a part without TIM2"),
    ],
)
