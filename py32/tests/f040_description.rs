//! The PY32F040's description against Puya's SVD of it, the witness.
//!
//! "manual" is the PY32F040 Reference Manual V0.2 and "datasheet" the PY32F040
//! Datasheet V1.1.

use microsim_desc::Chip;

use crate::svd;

/// The PY32F040's description, as the crate's files give it.
fn description() -> Chip {
    microsim_py32::f0::py32f040().unwrap_or_else(|error| panic!("{error}"))
}

/// Where the description and the SVD differ, and why the description is
/// right.
const DIFFERENCES: &[&str] = &[
    // Manual section 14.11.8.
    "ADC.HTR: reset 0x00000FFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 12.1.3: interrupt 12 is the ADC's and the comparators',
    // which come through EXTI lines 17, 18 and 20.
    "COMP1: interrupts [], SVD [12]",
    "COMP2: interrupts [], SVD [12]",
    // PY32F07x Reference Manual V0.2 section 9.4.3. Not checked: see
    // `what_is_unchecked_is_known`.
    "CTC.SR: reset 0x00008000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 31.9.1 gives no value.
    "DBG.IDCODE: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 18.4.2.
    "DIV.SOR: reset 0x00000001/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 12.1.3, as for the comparators.
    "EXTI: interrupts [1, 5, 6, 7, 12], SVD [1, 5, 6, 7]",
    // Manual section 12.3.4: "undefined".
    "EXTI.PR: reset 0x00000000/0xFFE80000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 12.3.9.
    "EXTI.IMR: reset 0x20080000/0xFFFFFFFF, SVD 0xFFF80000/0xFFFFFFFF",
    // Manual sections 4.7.1 and 4.7.5.
    "FLASH.ACR: reset 0x00000700/0xFFFFFFFF, SVD 0x00000500/0xFFFFFFFF",
    "FLASH.CR: reset 0xC0000000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 4.7.6 to 4.7.8: loaded from the option bytes.
    "FLASH.OPTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.SDKR: reset 0x00000000/0xFFFF00C0, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.WRPR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 4.7.15 to 4.7.17.
    "FLASH.PERTPE: reset 0x00014820/0xFFFFFFFF, SVD 0x0000EA60/0xFFFFFFFF",
    "FLASH.SMERTPE: reset 0x00014820/0xFFFFFFFF, SVD 0x0000FD20/0xFFFFFFFF",
    "FLASH.PRGTPE: reset 0x00005DC0/0xFFFFFFFF, SVD 0x00008CA0/0xFFFFFFFF",
    // Manual section 9.4.5: the levels at the pins.
    "GPIOA.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 9.4.1 and 9.4.3 to 9.4.5. The SVD gives every port the
    // values of port A.
    "GPIOB.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOB.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOB.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOB.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOC.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOC.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOC.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOC.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOF.MODER: reset 0x000CFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOF.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOF.PUPDR: reset 0x00020000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOF.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 28.5.3 and 28.5.9.
    "I2C1.OAR1: reset 0x00004000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "I2C1.TRISE: reset 0x00000000/0xFFFFFFFF, SVD 0x00000002/0xFFFFFFFF",
    "I2C2.OAR1: reset 0x00004000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "I2C2.TRISE: reset 0x00000000/0xFFFFFFFF, SVD 0x00000002/0xFFFFFFFF",
    // Manual sections 15.10.1 and 15.10.3 to 15.10.5.
    "LCD.CR0: reset 0x000000C2/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "LCD.INTCLR: reset 0x00000400/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "LCD.POEN0: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "LCD.POEN1: reset 0x00001FFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 3.2, the table of peripheral addresses, and section
    // 17.4.1.
    "OPA: size Some(100), SVD Some(400)",
    "OPA.CR0: reset 0x00000000/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    // Manual section 6.6.1.
    "PWR.CR1: reset 0x00000000/0xFFFFFFFF, SVD 0x00030000/0xFFFFFFFF",
    // Manual sections 8.5.2, 8.5.5 and 8.5.14. ICSCR is not checked: see
    // `what_is_unchecked_is_known`.
    "RCC.ICSCR: reset 0x00FF1080/0xFFFFFFFF, SVD 0x10000000/0xFFFFFFFF",
    "RCC.ECSCR: reset 0x00030003/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "RCC.AHBENR: reset 0x00000300/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 10.1.1 to 10.1.4. MEM_MODE follows the boot mode.
    "SYSCFG.CFGR1: reset 0x00000000/0xFFFFFFFC, SVD 0x00FF0000/0xFFFFFFFF",
    "SYSCFG.CFGR2: reset 0x00000000/0xFFFFFFFF, SVD 0x00000004/0xFFFFFFFF",
    "SYSCFG.CFGR3: reset 0x3F3F3F3F/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "SYSCFG.CFGR4: reset 0x003F3F3F/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 19.4.13, 23.7.12 and 23.8.11.
    "TIM1.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x0000FFFF/0x0000FFFF",
    "TIM15.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x0000FFFF/0x0000FFFF",
    "TIM16.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x0000FFFF/0x0000FFFF",
    "TIM17.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x0000FFFF/0x0000FFFF",
    // Manual section 30.5.2: "undefined".
    "USART1.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
    "USART2.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
    "USART3.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
    "USART4.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
];

#[test]
#[ignore = "needs Puya's SVD, named by PY32F040_SVD"]
fn the_description_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F040_SVD", "PY32F040xx.svd");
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
            // Manual sections 14.11.15 and 14.11.16 have them on the offsets
            // of the injected data registers. The SVD's offsets fit.
            "register ADC.DR",
            "register ADC.CCSR",
            // The manual has no chapter on the CTC. Its registers are from the
            // PY32F07x's.
            "register CTC.CTL0",
            "register CTC.CTL1",
            "register CTC.SR",
            "register CTC.INTC",
            // Manual section 31.9.1 gives no value.
            "register DBG.IDCODE",
            // Manual section 8.5.2 gives 0x00FF_1080, but the hardware loads
            // the factory's trimming, and the SVD has 0x1000_0000.
            "register RCC.ICSCR",
            // Manual section 8.5.16 contradicts its own table of bits.
            "register RCC.APBENR2",
            // Manual section 8.5.19 gives 0, without the flag of the reset
            // that a program starts from.
            "register RCC.CSR",
            // No document says what the exposed pads are connected to.
            "package QFN32_K1",
            "package QFN32_K2",
            "package QFN48_C1",
        ]
    );
}
