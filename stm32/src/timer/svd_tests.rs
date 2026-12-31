//! The bits of the registers in the timers' capability tables against ST's
//! SVDs, the witness.
//!
//! A halfword write puts a copy in the other half of the word, and the model
//! drops what lands in a reserved bit. A bit that a table lacks by mistake
//! would be dropped without a fault.

use std::path::Path;

use super::*;

type Timer = (&'static str, &'static Capabilities, &'static [ModelledRegister]);

/// The bits that the SVD `file` has and `timers` lack, one line for each
/// register.
fn missing(file: &str, timers: &[Timer]) -> Vec<String> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/stm").join(file);
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    let svd = microsim_svd::parse(&xml).unwrap();
    let mut missing = Vec::new();
    for &(name, caps, registers) in timers {
        let theirs = svd.peripheral(name).unwrap();
        // TIMx_DMAR stands for other registers.
        for register in registers.iter().filter(|register| register.name != "DMAR") {
            // TIMx_CCMRx is there twice, for inputs and for outputs.
            let views = theirs.registers.iter().filter(|view| view.offset == register.offset);
            let mut bits = views.fold(0, |bits, view| bits | view.bits.unwrap());
            // UIFCPY is read-only, as in RM0490 rev 6 section 18.4.13. Where it
            // is CNT[31] too, the table has it as part of the counter.
            if register.offset == reg::CNT {
                bits &= !(1 << 31);
            }
            let ours = caps.bits(caps.generation.register(register.offset).unwrap());
            if bits & !ours != 0 {
                missing.push(format!("{name}.{}: {:#X}", register.name, bits & !ours));
            }
        }
    }
    missing
}

#[test]
fn the_c031s_tables_have_the_bits_of_the_svd() {
    let timers = [
        ("TIM1", &c0::TIM1, TIM1_REGISTERS),
        ("TIM3", &c0::TIM3, TIM3_REGISTERS),
        ("TIM14", &c0::TIM14, TIM14_REGISTERS),
        ("TIM16", &c0::TIM16, TIM16_REGISTERS),
        ("TIM17", &c0::TIM17, TIM16_REGISTERS),
    ];
    assert_eq!(missing("stm32c0/svd/STM32C031.svd", &timers), [""; 0]);
}

#[test]
fn the_g071s_tables_have_the_bits_of_the_svd() {
    let timers = [
        ("TIM1", &g0::TIM1, G0_TIM1_REGISTERS),
        ("TIM2", &g0::TIM2, G0_TIM2_REGISTERS),
        ("TIM3", &g0::TIM3, G0_TIM3_REGISTERS),
        ("TIM6", &g0::TIM6, G0_TIM6_REGISTERS),
        ("TIM7", &g0::TIM6, G0_TIM6_REGISTERS),
        ("TIM14", &g0::TIM14, TIM14_REGISTERS),
        ("TIM15", &g0::TIM15, G0_TIM15_REGISTERS),
        ("TIM16", &g0::TIM16, TIM16_REGISTERS),
        ("TIM17", &g0::TIM17, TIM16_REGISTERS),
    ];
    // The SVD derives TIM3 from TIM2, whose counter is 32 bits wide. RM0444
    // rev 6 section 22.2 gives TIM3 16. Section 21.4.28 reserves bit 8 of
    // TIM1_AF2, and sections 25.6.17 and 25.6.19 bit 8 of TIMx_AF1. BKCMP3E and
    // BKCMP3P in TIM15_AF1 are for COMP3, which is on the G0B1 and G0C1 only.
    // Section 25.6.3 has no COMDE, and sections 25.6.18 and 25.6.20 no TI2SEL.
    let expected = [
        "TIM1.AF2: 0x100",
        "TIM3.CNT: 0x7FFF0000",
        "TIM3.ARR: 0xFFFF0000",
        "TIM3.CCR1: 0xFFFF0000",
        "TIM3.CCR2: 0xFFFF0000",
        "TIM3.CCR3: 0xFFFF0000",
        "TIM3.CCR4: 0xFFFF0000",
        "TIM15.AF1: 0x1008",
        "TIM16.DIER: 0x2000",
        "TIM16.AF1: 0x100",
        "TIM16.TISEL: 0xF00",
        "TIM17.DIER: 0x2000",
        "TIM17.AF1: 0x100",
        "TIM17.TISEL: 0xF00",
    ];
    assert_eq!(missing("stm32g0/svd/STM32G071.svd", &timers), expected);
}

#[test]
fn the_f303s_tables_have_the_bits_of_the_svd() {
    let timers = [
        ("TIM1", &f3::TIM1, F3_TIM1_REGISTERS),
        ("TIM2", &f3::TIM2, F3_TIM2_REGISTERS),
        ("TIM3", &f3::TIM3, F3_TIM3_REGISTERS),
        ("TIM4", &f3::TIM4, F3_TIM3_REGISTERS),
        ("TIM6", &f3::TIM6, G0_TIM6_REGISTERS),
        ("TIM7", &f3::TIM6, G0_TIM6_REGISTERS),
        ("TIM8", &f3::TIM8, F3_TIM1_REGISTERS),
        ("TIM15", &f3::TIM15, F3_TIM15_REGISTERS),
        ("TIM16", &f3::TIM16, F3_TIM16_REGISTERS),
        ("TIM17", &f3::TIM17, F3_TIM17_REGISTERS),
    ];
    // The SVD derives TIM3 and TIM4 from TIM2, whose counter is 32 bits wide.
    // RM0316 rev 10 section 21.2 gives them 16. Section 23.5.4 has no CC2DE,
    // and section 23.6.3 no TIE, TDE nor COMDE, as section 23.6.5 has no TG.
    // Sections 23.5.16 and 23.6.14 reserve the bits of BKF.
    let expected = [
        "TIM3.CNT: 0x7FFF0000",
        "TIM3.ARR: 0xFFFF0000",
        "TIM3.CCR1: 0xFFFF0000",
        "TIM3.CCR2: 0xFFFF0000",
        "TIM3.CCR3: 0xFFFF0000",
        "TIM3.CCR4: 0xFFFF0000",
        "TIM4.CNT: 0x7FFF0000",
        "TIM4.ARR: 0xFFFF0000",
        "TIM4.CCR1: 0xFFFF0000",
        "TIM4.CCR2: 0xFFFF0000",
        "TIM4.CCR3: 0xFFFF0000",
        "TIM4.CCR4: 0xFFFF0000",
        "TIM15.DIER: 0x400",
        "TIM15.BDTR: 0xF0000",
        "TIM16.DIER: 0x6040",
        "TIM16.EGR: 0x40",
        "TIM16.BDTR: 0xF0000",
        "TIM17.DIER: 0x6040",
        "TIM17.EGR: 0x40",
        "TIM17.BDTR: 0xF0000",
    ];
    assert_eq!(missing("stm32f3/svd/STM32F303.svd", &timers), expected);
}

#[test]
fn the_f411s_tables_have_the_bits_of_the_svd() {
    let timers = [
        ("TIM1", &f4::TIM1, F4_TIM1_REGISTERS),
        ("TIM2", &f4::TIM2, F4_TIM2_REGISTERS),
        ("TIM3", &f4::TIM3, F3_TIM3_REGISTERS),
        ("TIM4", &f4::TIM4, F3_TIM3_REGISTERS),
        ("TIM5", &f4::TIM5, F4_TIM2_REGISTERS),
        ("TIM9", &f4::TIM9, F4_TIM9_REGISTERS),
        ("TIM10", &f4::TIM10, F4_TIM10_REGISTERS),
        ("TIM11", &f4::TIM11, F4_TIM11_REGISTERS),
    ];
    // The SVD has the 32 bits of TIM2 and TIM5 for TIM3 and TIM4 too. RM0383
    // rev 4 section 13.2 gives those 16.
    let expected = [
        "TIM3.CNT: 0x7FFF0000",
        "TIM3.ARR: 0xFFFF0000",
        "TIM3.CCR1: 0xFFFF0000",
        "TIM3.CCR2: 0xFFFF0000",
        "TIM3.CCR3: 0xFFFF0000",
        "TIM3.CCR4: 0xFFFF0000",
        "TIM4.CNT: 0x7FFF0000",
        "TIM4.ARR: 0xFFFF0000",
        "TIM4.CCR1: 0xFFFF0000",
        "TIM4.CCR2: 0xFFFF0000",
        "TIM4.CCR3: 0xFFFF0000",
        "TIM4.CCR4: 0xFFFF0000",
    ];
    assert_eq!(missing("stm32f4/svd/STM32F411.svd", &timers), expected);
}

#[cfg(feature = "stm32u5")]
#[test]
fn the_u545s_tables_have_the_bits_of_the_svd() {
    let timers = [
        ("TIM1", &u5::TIM1, u5::TIM1_REGISTERS),
        ("TIM2", &u5::TIM2, u5::TIM2_REGISTERS),
        ("TIM3", &u5::TIM3, u5::TIM2_REGISTERS),
        ("TIM4", &u5::TIM4, u5::TIM2_REGISTERS),
        ("TIM5", &u5::TIM5, u5::TIM2_REGISTERS),
        ("TIM6", &u5::TIM6, G0_TIM6_REGISTERS),
        ("TIM7", &u5::TIM6, G0_TIM6_REGISTERS),
        ("TIM8", &u5::TIM8, u5::TIM1_REGISTERS),
        ("TIM15", &u5::TIM15, u5::TIM15_REGISTERS),
        ("TIM16", &u5::TIM16, u5::TIM16_REGISTERS),
        ("TIM17", &u5::TIM16, u5::TIM16_REGISTERS),
    ];
    // RM0456 rev 7 section 56.7.3 has no OCCS in TIM15_SMCR, section 56.7.4 no
    // CC2DE, and section 56.8.3 no COMDE.
    let expected =
        ["TIM15.SMCR: 0x200", "TIM15.DIER: 0x400", "TIM16.DIER: 0x2000", "TIM17.DIER: 0x2000"];
    assert_eq!(missing("stm32u5/svd/STM32U545.svd", &timers), expected);
}
