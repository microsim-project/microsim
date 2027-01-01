//! The bits of the registers in the timers' capability tables against Puya's
//! SVDs, the witness, as the STM32's are against ST's.

use microsim_stm32::timer::Capabilities;

use super::*;
use crate::timer::{f032, f040 as model, l090};

type Timer = (&'static str, &'static Capabilities);

/// The bits that the SVD which the environment variable `variable` names has
/// and `timers` lack, one line for each register.
fn missing(variable: &str, timers: &[Timer]) -> Vec<String> {
    let path = std::env::var_os(variable)
        .unwrap_or_else(|| panic!("{variable} names an SVD of Puya's pack PY32F0xx_DFP.1.2.8"));
    let svd = microsim_svd::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
    let mut missing = Vec::new();
    for &(name, caps) in timers {
        for register in &svd.peripheral(name).unwrap().registers {
            // TIMx_DMAR stands for other registers.
            let known = caps.generation.register(register.offset);
            let bits = register.bits.unwrap() & !known.map_or(0, |known| caps.bits(known));
            if known != Some(reg::DMAR) && bits != 0 {
                missing.push(format!("{name}.{}: {bits:#X}", register.name));
            }
        }
    }
    missing
}

const F030: [Timer; 5] =
    [("TIM1", &TIM1), ("TIM3", &TIM3), ("TIM14", &TIM14), ("TIM16", &TIM16), ("TIM17", &TIM16)];
const F040_E: [Timer; 9] = [
    ("TIM1", &model::TIM1_C),
    ("TIM2", &model::TIM2_E),
    ("TIM3", &model::TIM3_C),
    ("TIM6", &model::TIM6),
    ("TIM7", &model::TIM6),
    ("TIM14", &model::TIM14),
    ("TIM15", &model::TIM15_E),
    ("TIM16", &model::TIM16_C),
    ("TIM17", &model::TIM16_C),
];
const F040: [Timer; 9] = [
    ("TIM1", &model::TIM1),
    ("TIM2", &model::TIM2),
    ("TIM3", &model::TIM3),
    ("TIM6", &model::TIM6),
    ("TIM7", &model::TIM6),
    ("TIM14", &model::TIM14),
    ("TIM15", &model::TIM15),
    ("TIM16", &model::TIM16),
    ("TIM17", &model::TIM16),
];

/// What Puya's SVDs give the smaller timers of the PY32F040 and the PY32F07x,
/// whose registers have the fields of a timer with four channels there.
/// PY32F040 Reference Manual V0.2 reserves these bits: sections 21.4.1 to
/// 21.4.5 for TIM6 and TIM7, 22.4.1 to 22.4.5 for TIM14, 23.7.1 to 23.7.6 for
/// TIM15 and 23.8.1 to 23.8.6 for TIM16 and TIM17.
const RESERVED: [&str; 32] = [
    "TIM6.CR1: 0x370",
    "TIM6.CR2: 0x88",
    "TIM6.DIER: 0x5E5E",
    "TIM6.SR: 0xFF0000",
    "TIM6.EGR: 0x5E",
    "TIM7.CR1: 0x370",
    "TIM7.CR2: 0x88",
    "TIM7.DIER: 0x5E5E",
    "TIM7.SR: 0xFF0000",
    "TIM7.EGR: 0x5E",
    "TIM14.CR1: 0x78",
    "TIM14.DIER: 0x5F5C",
    "TIM14.EGR: 0x5C",
    "TIM14.CCMR1_OUTPUT: 0xFF00",
    "TIM14.CCMR1_INPUT: 0xFF00",
    "TIM15.CR1: 0x70",
    "TIM15.CR2: 0x80",
    "TIM15.SMCR: 0xFF00",
    "TIM15.DIER: 0x1818",
    "TIM15.EGR: 0x18",
    "TIM16.CR1: 0x70",
    "TIM16.CR2: 0xF0",
    "TIM16.DIER: 0x5C5C",
    "TIM16.EGR: 0x5C",
    "TIM16.CCMR1_OUTPUT: 0xFF00",
    "TIM16.CCMR1_INPUT: 0xFF00",
    "TIM17.CR1: 0x70",
    "TIM17.CR2: 0xF0",
    "TIM17.DIER: 0x5C5C",
    "TIM17.EGR: 0x5C",
    "TIM17.CCMR1_OUTPUT: 0xFF00",
    "TIM17.CCMR1_INPUT: 0xFF00",
];

#[test]
#[ignore = "needs Puya's SVD in PY32F030_SVD"]
fn the_f030s_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F030_SVD", &F030), [""; 0]);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F003_SVD"]
fn the_f003s_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F003_SVD", &F030), [""; 0]);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F002A_SVD"]
fn the_f002as_tables_have_the_bits_of_the_svd() {
    let timers = [("TIM1", &TIM1_F002A), ("TIM16", &TIM16_F002A)];
    assert_eq!(missing("PY32F002A_SVD", &timers), [""; 0]);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F002B_SVD"]
fn the_f002bs_tables_have_the_bits_of_the_svd() {
    let timers = [("TIM1", &TIM1_F002B), ("TIM14", &TIM14_F002B)];
    assert_eq!(missing("PY32F002B_SVD", &timers), [""; 0]);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F032_SVD"]
fn the_f032s_tables_have_the_bits_of_the_svd() {
    // The SVD gives the other timers the fields of TIM1 too.
    assert_eq!(missing("PY32F032_SVD", &[("TIM1", &f032::TIM1)]), [""; 0]);
}

#[test]
#[ignore = "needs Puya's SVD in PY32L090_SVD"]
fn the_l090s_tables_have_the_bits_of_the_svd() {
    let timers = [("TIM1", &l090::TIM1), ("TIM2", &l090::TIM2)];
    assert_eq!(missing("PY32L090_SVD", &timers), [""; 0]);
    // The SVD gives it the fields of TIM2, which PY32L090 Reference Manual V0.2
    // reserves in sections 19.4.1 to 19.4.8.
    let reserved = [
        "TIM15.CR1: 0x70",
        "TIM15.CR2: 0x80",
        "TIM15.DIER: 0x1818",
        "TIM15.SR: 0xFF0000",
        "TIM15.EGR: 0x18",
        "TIM15.CCER: 0x3300",
    ];
    assert_eq!(missing("PY32L090_SVD", &[("TIM15", &l090::TIM15)]), reserved);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F040_SVD"]
fn the_f040s_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F040_SVD", &F040), RESERVED);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F040E_SVD"]
fn the_f040_es_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F040E_SVD", &F040_E), RESERVED);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F071_SVD"]
fn the_f071s_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F071_SVD", &F040), RESERVED);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F072_SVD"]
fn the_f072s_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F072_SVD", &F040), RESERVED);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F071E_SVD"]
fn the_f071_es_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F071E_SVD", &F040_E), RESERVED);
}

#[test]
#[ignore = "needs Puya's SVD in PY32F072E_SVD"]
fn the_f072_es_tables_have_the_bits_of_the_svd() {
    assert_eq!(missing("PY32F072E_SVD", &F040_E), RESERVED);
}
