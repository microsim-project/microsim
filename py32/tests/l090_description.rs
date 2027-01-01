//! The PY32L090's description against Puya's SVD of it, the witness.
//!
//! "manual" is the PY32L090 Reference Manual (Chinese) V0.2 and "datasheet" the
//! PY32L090 Datasheet V1.4.

use crate::svd;

/// Where the description and the SVD differ, and why the description is right.
const DIFFERENCES: &[&str] = &[
    // The SVD has the tamper unit and LPTIM1 twice, under two names, and a
    // touch controller and a TIM14 that are not in the manual's table 3-2.
    "BKP_TAMP: only in the SVD",
    "COMP_COMMON: only in the SVD",
    "LPTIM1: only in the SVD",
    "TIM14: only in the SVD",
    "TK: only in the SVD",
    // Manual section 14.5.3 has the comparators' common register among COMP1's.
    // Interrupt 12 is theirs through EXTI lines 17 and 18: section 10.1.3.
    "COMP1: size Some(10), SVD Some(8)",
    "COMP1: interrupts [], SVD [12]",
    "COMP1.CCSR: not in the SVD",
    "COMP2: interrupts [], SVD [12]",
    // Manual table 3-2 for the sizes, and section 10.1.3 for the interrupts.
    "DBG: size Some(400), SVD Some(10)",
    "EXTI: interrupts [1, 5, 6, 7, 12], SVD [1, 5, 6, 7]",
    "GPIOB: size Some(400), SVD Some(30)",
    "GPIOC: size Some(400), SVD Some(30)",
    "GPIOD: size Some(400), SVD Some(30)",
    "IWDG: interrupts [0], SVD []",
    "LPTIM1: not in the SVD",
    "LPTIM2: interrupts [18], SVD []",
    // Manual section 32.4 has neither of the two registers.
    "LPUART1: size Some(400), SVD Some(40)",
    "LPUART1: interrupts [29], SVD []",
    "LPUART1: SVD has LPWKUP_BRR at 0x10",
    "LPUART1: SVD has DBG at 0x30",
    "LPUART2: size Some(400), SVD Some(40)",
    "LPUART2: interrupts [30], SVD []",
    "LPUART2: SVD has LPWKUP_BRR at 0x10",
    "LPUART2: SVD has DBG at 0x30",
    // Manual section 15.3 does not have it.
    "OPA: SVD has TMR at 0x40",
    "PWM: size Some(400), SVD Some(50)",
    "PWM: interrupts [19], SVD []",
    // Manual section 8.1.4.
    "SYSCFG.CFGR4: not in the SVD",
    // Under the name BKP_TAMP.
    "TAMP: not in the SVD",
    // Manual sections 19.4.12 and 19.4.16 to 19.4.19.
    "TIM15.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x0000FFFF/0x0000FFFF",
    "TIM15.TISEL: not in the SVD",
    "TIM15.AF1: not in the SVD",
    "TIM15.DCR: not in the SVD",
    "TIM15.DMAR: not in the SVD",
    "TIM15: SVD has DCR at 0x48",
    "TIM15: SVD has DMAR at 0x4C",
    // Manual section 21.4.2.
    "TIM6.CR2: not in the SVD",
    "TIM7.CR2: not in the SVD",
    "UART1: size Some(400), SVD Some(30)",
    "UART1: interrupts [29], SVD []",
    "UART2: size Some(400), SVD Some(30)",
    "UART2: interrupts [30], SVD []",
    "VREFBUF: size Some(400), SVD Some(10)",
    // Manual section 26.4.3.
    "WWDG.SR: 32 bits, SVD 16",
];

#[test]
#[ignore = "needs Puya's SVD, named by PY32L090_SVD"]
fn the_description_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32L090_SVD", "PY32L090xx.svd");
    let mut found = svd::differences(&crate::description("PY32L090"), &svd);
    // This SVD has a reset value of 0 for nearly every register, whatever the
    // manual says, so that it tells nothing about them.
    found.retain(|difference| !difference.ends_with("SVD 0x00000000/0xFFFFFFFF"));
    assert_eq!(found, DIFFERENCES);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    assert_eq!(
        crate::description("PY32L090").unchecked(),
        [
            // No document gives the core's revision.
            "core",
            // Manual section 35.9.1 gives no value.
            "register DBG.IDCODE",
            // Manual section 10.3.4 has it undefined.
            "register EXTI.PR",
            // Manual section 7.3.8 gives 0x00CC.
            "register GPIOA.LCKR",
            "register GPIOB.LCKR",
            "register GPIOC.LCKR",
            "register GPIOD.LCKR",
            // Manual section 24.6.9 gives the offset of CNT.
            "register LPTIM1.OR",
            "register LPTIM2.OR",
            // Manual section 5.4.4 gives 0x0500, which has no bits there, and
            // section 5.4.5 no flag of the power-on.
            "register PWR.CR4",
            "register PWR.SR",
            // Manual section 6.4.12 gives the value of APBENR2, and section
            // 6.4.16 gives 1 for that, where the SVD has 0.
            "register RCC.APBRSTR2",
            "register RCC.APBENR2",
            // Manual section 6.4.19 gives no flag of the reset that a program
            // starts from.
            "register RCC.CSR",
            // Manual section 30.5.1 gives C0h, and 1 for TXLSEF, its bit 31.
            // Section 30.5.2 has DR undefined.
            "register USART1.SR",
            "register USART1.DR",
            "register USART2.SR",
            "register USART2.DR",
        ]
    );
}
