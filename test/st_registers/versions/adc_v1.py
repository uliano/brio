version = Version(
    families=["stm32f4"],
    instances=r"ADC\d",
    prefixes=["ADC"],
    structs=[("ADC_TypeDef", 0x00, 1, 0, 0)],
    names={
        **{f"JOFR.JOFFSET{k}": "JOFFSET" for k in range(1, 5)},
        **{f"JDR.JDATA{k}": "JDATA" for k in range(1, 5)},
    },
    known=[
        Known("*.h", "DR", "ADC2DATA", "extra", "bits 31 to 16 are reserved: 13.13.14; the pair's data are ADC_CDR's"),
        Known("*.svd:*", "SMPR[12]", "SMP[0-9]*", "absent", "three bits a channel: 13.13.4, 13.13.5"),
        Known("*.svd:*", "SMPR[12]", "SMPx_x", "extra", "the files give the whole word one name"),
    ],
)
