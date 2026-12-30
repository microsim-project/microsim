//! The PY32F032's description against Puya's SVD of it, the witness.
//!
//! "manual" is the PY32F032 Reference Manual (Chinese) V0.3 and "datasheet" the
//! PY32F032 Datasheet V0.11.

use crate::svd;

/// Where the description and the SVD differ, and why the description is right.
const DIFFERENCES: &[&str] = &[
    // The SVD has one COMP and one OPA for two each, other names for LPTIM1 and
    // LPUART1, and a UART2, a USART2 and no VREFBUF. Manual section 3.2.
    "COMP: only in the SVD",
    "LPTIM: only in the SVD",
    "LPUART: only in the SVD",
    "OPA: only in the SVD",
    "UART2: only in the SVD",
    "USART2: only in the SVD",
    // Manual section 12.1.3.
    "ADC: interrupts [8], SVD [12]",
    "COMP1: not in the SVD",
    "COMP2: not in the SVD",
    // Manual section 32.9.4.
    "DBG.APB_FZ2: not in the SVD",
    "DBG: SVD has DBG_APB_FZ2 at 0x10",
    // Manual section 12.1.3. Interrupt 12 is the comparators', which come
    // through EXTI lines 17 and 18.
    "DMA: interrupts [9, 10, 11], SVD [9, 10]",
    "EXTI: interrupts [1, 5, 6, 7, 12], SVD [1, 5, 6, 7]",
    "I2C1: interrupts [23, 24], SVD [23]",
    // The manual does not have them.
    "IWDG: SVD has ICNTR at 0x10",
    "IWDG: SVD has ICR at 0x14",
    "LPTIM1: not in the SVD",
    "LPUART1: not in the SVD",
    "OPA1: not in the SVD",
    "OPA2: not in the SVD",
    // Manual section 3.2.
    "SYSCFG: size Some(200), SVD Some(190)",
    // Manual sections 3.2 and 12.1.3.
    "TIM3: size Some(400), SVD Some(3F0)",
    "TIM3: interrupts [16], SVD []",
    "UART1: size Some(400), SVD Some(30)",
    "UART1: interrupts [28], SVD []",
    "VREFBUF: not in the SVD",
    // Manual section 24.4.3.
    "WWDG.SR: 32 bits, SVD 16",
];

#[test]
#[ignore = "needs Puya's SVD, named by PY32F032_SVD"]
fn the_description_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F032_SVD", "PY32F032xx.svd");
    let mut found = svd::differences(&crate::description("PY32F032"), &svd);
    // This SVD has a reset value of 0 for every register, whatever the manual
    // says, so that it tells nothing about them.
    found.retain(|difference| !difference.ends_with("SVD 0x00000000/0xFFFFFFFF"));
    assert_eq!(found, DIFFERENCES);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    assert_eq!(
        crate::description("PY32F032").unchecked(),
        [
            // No document gives the core's revision or says whether it has
            // VTOR.
            "core",
            // Manual section 32.9.1 gives no value.
            "register DBG.IDCODE",
            // Manual section 11.4.3 has no value for PL.
            "register DMA.CCR1",
            "register DMA.CCR2",
            "register DMA.CCR3",
            // Manual section 4.7.10 gives 0x0000_2800, and the table under it 6
            // for LPRUN_EXITT and LPRUN_ENTERT.
            "register FLASH.LPCR",
            // Manual section 6.4.1 gives 0x0201_0000, and the table under it 0
            // for MR_VSEL.
            "register PWR.CR1",
            // Manual section 8.7.16 gives 1. It does so for the PY32F031 too,
            // whose SVD has 0.
            "register RCC.APBENR2",
            // Manual section 8.7.19 gives no flag of the reset that a program
            // starts from.
            "register RCC.CSR",
        ]
    );
}
