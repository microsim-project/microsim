//! The PY32F002B's description against Puya's SVD of it, the witness.
//!
//! "manual" is the PY32F002B Reference Manual V1.0.

use microsim_desc::Chip;

use crate::svd;

/// The PY32F002B's description, as the crate's files give it.
fn description() -> Chip {
    microsim_py32::f0::py32f002b().unwrap_or_else(|error| panic!("{error}"))
}

/// Where the description and the SVD differ, and why the description is
/// right.
const DIFFERENCES: &[&str] = &[
    // Manual section 13.10.8.
    "ADC.CHSELR: reset 0x00000000/0xFFFFFFFF, SVD 0x0FFF0000/0xFFFFFFFF",
    // Manual section 11.1.3: interrupt 12 is the ADC's and the comparators',
    // which come through EXTI lines 17 and 18.
    "COMP1: interrupts [], SVD [12]",
    "COMP2: interrupts [], SVD [12]",
    // Manual section 22.9.1 gives no value.
    "DBG.IDCODE: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 11.1.3, as for the comparators.
    "EXTI: interrupts [5, 6, 7, 12], SVD [5, 6, 7]",
    // Manual section 11.3.7.
    "EXTI.IMR: reset 0x20000000/0xFFFFFFFF, SVD 0xFFF80000/0xFFFFFFFF",
    // Manual section 4.8.1.
    "FLASH.ACR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000600/0xFFFFFFFF",
    // Manual sections 4.8.6 to 4.8.9: loaded from the option bytes.
    "FLASH.OPTR: reset 0x00000000/0xFFFF0000, SVD 0x4F55B0AA/0xFFFFFFFF",
    "FLASH.SDKR: reset 0x00000000/0xFFFFE0E0, SVD 0xFFE0001F/0xFFFFFFFF",
    "FLASH.BTCR: reset 0x00000000/0xFFFF3FF8, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.WRPR: reset 0x00000000/0xFFFF0000, SVD 0x0000FFFF/0xFFFFFFFF",
    // Manual sections 4.8.11 to 4.8.19: the low halves are not given.
    "FLASH.TS0: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.TS1: reset 0x00000000/0xFFFF0000, SVD 0x000001B0/0xFFFFFFFF",
    "FLASH.TS2P: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.TPS3: reset 0x00000000/0xFFFF0000, SVD 0x000006C0/0xFFFFFFFF",
    "FLASH.TS3: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.PERTPE: reset 0x00010000/0xFFFF0000, SVD 0x00014820/0xFFFFFFFF",
    "FLASH.SMERTPE: reset 0x00010000/0xFFFF0000, SVD 0x00014820/0xFFFFFFFF",
    "FLASH.PRGTPE: reset 0x00000000/0xFFFF0000, SVD 0x00005DC0/0xFFFFFFFF",
    "FLASH.PRETPE: reset 0x00000000/0xFFFF0000, SVD 0x000012C0/0xFFFFFFFF",
    // Manual sections 9.4.1, 9.4.3 to 9.4.5 and 9.4.10. The SVD gives every
    // port the values that port A has on the PY32F030.
    "GPIOA.MODER: reset 0x0000FFEF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOA.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOA.PUPDR: reset 0x00000020/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOA.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOA.AFRH: not in the SVD",
    "GPIOB.MODER: reset 0x0000EFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOB.OSPEEDR: reset 0x00003000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOB.PUPDR: reset 0x00001000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOB.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.AFRH: not in the SVD",
    "GPIOC.MODER: reset 0x0000000F/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOC.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOC.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOC.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOC.AFRH: not in the SVD",
    // Manual section 19.5.8.
    "I2C.TRISE: reset 0x00000000/0xFFFFFFFF, SVD 0x00000002/0xFFFFFFFF",
    // Manual section 6.6.1.
    "PWR.CR1: reset 0x00070000/0xFFFFFFFF, SVD 0x00030000/0xFFFFFFFF",
    // Manual sections 8.6.2, 8.6.4 and 8.6.13. ICSCR and ECSCR are not checked:
    // see `what_is_unchecked_is_known`.
    "RCC.ICSCR: reset 0x00FF10FF/0xFFFFFFFF, SVD 0x10000000/0xFFFFFFFF",
    "RCC.ECSCR: reset 0x00010000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "RCC.AHBENR: reset 0x00000300/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 3.3, the table of peripheral addresses.
    "SYSCFG: size Some(200), SVD Some(30)",
    // Manual section 10.1.1: MEM_MODE is as the chip has booted.
    "SYSCFG.CFGR1: reset 0x00000000/0xFFFFFFFC, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 15.4.13.
    "TIM1.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x0000FFFF/0x0000FFFF",
    // Manual section 20.5.2: "undefined".
    "USART1.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
];

#[test]
#[ignore = "needs Puya's SVD, named by PY32F002B_SVD"]
fn the_description_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F002B_SVD", "PY32F002Bxx.svd");
    assert_eq!(svd::differences(&description(), &svd), DIFFERENCES);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    assert_eq!(
        description().unchecked(),
        [
            // No document gives the core's revision or says whether it has
            // VTOR.
            "core",
            // The manual gives no identity code.
            "register DBG.IDCODE",
            // Manual section 8.6.2 gives one value, but also has the hardware
            // load the factory's trims.
            "register RCC.ICSCR",
            // Manual section 8.6.4 contradicts its own table of bits.
            "register RCC.ECSCR",
            // Manual section 8.6.18 gives 0, without the flag of the reset
            // that a program starts from.
            "register RCC.CSR",
        ]
    );
}
