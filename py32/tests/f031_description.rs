//! The PY32F031's description against Puya's SVD of it, the witness.
//!
//! "manual" is the PY32F031 Reference Manual V0.6 and "datasheet" the PY32F031
//! Datasheet V1.1.

use crate::svd;

/// Where the description and the SVD differ, and why the description is right.
const DIFFERENCES: &[&str] = &[
    // Manual section 14.11.9. The SVD's is ADC_TR's.
    "ADC.CHSELR: reset 0x00000000/0xFFFFFFFF, SVD 0x0FFF0000/0xFFFFFFFF",
    // The manual does not have them.
    "ADC: SVD has CALRR1 at 0x48",
    "ADC: SVD has CALRR2 at 0x4C",
    "ADC: SVD has CALFIR1 at 0x50",
    "ADC: SVD has CALFIR2 at 0x54",
    // Manual section 31.4.1.
    "CORDIC.CR: reset 0x00000018/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 32.9.1 gives no value.
    "DBG.IDCODE: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 30.4.2.
    "DIV.SOR: reset 0x00000001/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 12.1.3: interrupt 12 is the ADC's and the comparators',
    // which come through EXTI lines 17 and 18.
    "EXTI: interrupts [1, 5, 6, 7, 12], SVD [1, 5, 6, 7]",
    // Manual section 12.3.4: "undefined".
    "EXTI.PR: reset 0x00000000/0xFFE80000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 12.3.9.
    "EXTI.IMR: reset 0x20080000/0xFFFFFFFF, SVD 0xFFF80000/0xFFFFFFFF",
    // Manual section 4.8.1.
    "FLASH.ACR: reset 0x00000700/0xFFFFFFFF, SVD 0x00000600/0xFFFFFFFF",
    // Manual sections 4.8.6 to 4.8.8: loaded from the option bytes.
    "FLASH.OPTR: reset 0x00000000/0xFFF00000, SVD 0x4F55B0AA/0xFFFFFFFF",
    "FLASH.SDKR: reset 0x00000000/0xFFFFE0E0, SVD 0xFFE0001F/0xFFFFFFFF",
    "FLASH.WRPR: reset 0x00000000/0xFFFF0000, SVD 0x0000FFFF/0xFFFFFFFF",
    // Manual section 4.8.9.
    "FLASH.STCR: reset 0x00005000/0xFFFFFFFF, SVD 0x00006400/0xFFFFFFFF",
    // Manual sections 4.8.10 to 4.8.18: without the values of the bits that the
    // factory's words replace.
    "FLASH.TS0: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.TS1: reset 0x00000000/0xFFFF0000, SVD 0x000001B0/0xFFFFFFFF",
    "FLASH.TS2P: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.TPS3: reset 0x00000000/0xFFFF0000, SVD 0x000006C0/0xFFFFFFFF",
    "FLASH.TS3: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.PERTPE: reset 0x00010000/0xFFFF0000, SVD 0x0000EA60/0xFFFFFFFF",
    "FLASH.SMERTPE: reset 0x00010000/0xFFFF0000, SVD 0x0000FD20/0xFFFFFFFF",
    "FLASH.PRGTPE: reset 0x00000000/0xFFFF0000, SVD 0x00008CA0/0xFFFFFFFF",
    "FLASH.PRETPE: reset 0x00000000/0xFFFF0000, SVD 0x000012C0/0xFFFFFFFF",
    // Manual section 9.4.5: the levels at the pins.
    "GPIOA.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 9.4.1 and 9.4.3 to 9.4.5. The SVD gives every port the
    // values of port A.
    "GPIOB.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOB.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOB.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOB.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOF.MODER: reset 0x00FF3FFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOF.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOF.PUPDR: reset 0x00008000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOF.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 27.5.4 and 27.5.9.
    "I2C1.OAR2: not in the SVD",
    "I2C1.TRISE: reset 0x00000082/0xFFFFFFFF, SVD 0x00000002/0xFFFFFFFF",
    "I2C2.OAR2: not in the SVD",
    "I2C2.TRISE: reset 0x00000082/0xFFFFFFFF, SVD 0x00000002/0xFFFFFFFF",
    // Manual sections 17.4.1 to 17.4.5.
    "LCD.CR0: reset 0x000000C2/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "LCD.INTCLR: reset 0x00000400/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "LCD.POEN0: reset 0x0FFFFFFF/0x0FFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "LCD.POEN1: reset 0x00001FFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 3.2.
    "OPA: size Some(100), SVD Some(400)",
    // Manual section 6.6.1.
    "PWR.CR1: reset 0x00040000/0xFFFFFFFF, SVD 0x00030000/0xFFFFFFFF",
    // Manual sections 8.6.2 and 8.6.14.
    "RCC.ICSCR: reset 0x01001100/0xFFFFFFFF, SVD 0x00FF1080/0xFFFFFFFF",
    "RCC.AHBENR: reset 0x00000300/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 29.5.2 and 29.5.5.
    "SPI1.CR2: reset 0x00000700/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "SPI1.CRCPR: reset 0x00000007/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "SPI2.CR2: reset 0x00000700/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "SPI2.CRCPR: reset 0x00000007/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 3.2, 10.1.1 and 10.1.3.
    "SYSCFG: size Some(200), SVD Some(30)",
    "SYSCFG.CFGR1: reset 0x00000000/0xFFFFFFFC, SVD 0x00000000/0xFFFFFFFF",
    "SYSCFG.CFGR3: reset 0x003F3F3F/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 18.4.12, 20.4.9, 21.4.10 and 19.4.12.
    "TIM1.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM14.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM16.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM17.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM2.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 28.5.2: "undefined". It has no USART_GTPR.
    "USART1.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
    "USART1: SVD has GTPR at 0x18",
    "USART2.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
    "USART2: SVD has GTPR at 0x18",
    "USART3.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
    "USART3: SVD has GTPR at 0x18",
];

#[test]
#[ignore = "needs Puya's SVD, named by PY32F031_SVD"]
fn the_description_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F031_SVD", "PY32F031xx.svd");
    let found = svd::differences(&crate::description("PY32F031"), &svd);
    assert_eq!(found, DIFFERENCES);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    assert_eq!(
        crate::description("PY32F031").unchecked(),
        [
            // No document gives the core's revision or says whether it has
            // VTOR.
            "core",
            // Manual section 14.11.7 gives 0x0FFF_0000, whose bits are reserved
            // there. The SVD gives 0.
            "register ADC.SMPR1",
            // Manual section 32.9.1 gives no value.
            "register DBG.IDCODE",
            // Manual section 17.4.4 gives 0xFFFFFFF, a digit short.
            "register LCD.POEN0",
            // Manual section 8.6.2 gives 0x0100_1100, but the hardware loads
            // the factory's trimming.
            "register RCC.ICSCR",
            // Manual section 8.6.16 gives 1, and the SVD 0.
            "register RCC.APBENR2",
            // Manual section 8.6.19 gives 0, without the flag of the reset that
            // a program starts from.
            "register RCC.CSR",
            // No document says what the exposed pads are connected to.
            "package QFN32_K1",
            "package QFN32_K2",
            "package QFN40_H1",
            "package QFN48_C1",
            "package QFN48_C2",
        ]
    );
}
