//! The PY32F071's and PY32F072's descriptions against Puya's SVDs of them, the
//! witnesses.
//!
//! "manual" is the PY32F07X Reference Manual V0.2, and "datasheets" the
//! PY32F071 Datasheet V0.8 and the PY32F072 Datasheet V1.3.

use crate::{f040_description, svd};

/// Where the descriptions and the SVDs differ beyond what the PY32F040's do,
/// and why the descriptions are right. The PY32F07x's manual has the registers
/// of [`f040_description::DIFFERENCES`] as the PY32F040's has them.
pub const DIFFERENCES: &[&str] = &[
    // Manual section 13.1.3: interrupt 12 is the ADC's and the comparators',
    // which come through EXTI lines 17, 18 and 20.
    "COMP3: interrupts [], SVD [12]",
    // Manual section 11.1.9.
    "SYSCFG.EIIC: not in the SVD",
    // Manual sections 34.5.1 and 34.5.3.
    "USB.CR: reset 0x00000000/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "USB.INTRE: reset 0x003F3E06/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
];

/// The same for CAN, which only the PY32F072 has.
pub const CAN_DIFFERENCES: &[&str] = &[
    // Manual section 33.4.11.
    "CAN.TTTR: reset 0x02020003/0xFFFFFFFF, SVD 0xFFFF0000/0xFFFFFFFF",
    // Manual sections 33.4.14 and 33.4.15.
    "CAN.ACFC: not in the SVD",
    "CAN.ACFM: not in the SVD",
];

#[test]
#[ignore = "needs Puya's SVD, named by PY32F071_SVD"]
fn the_py32f071_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F071_SVD", "PY32F071xx.svd");
    check(&svd::differences(&crate::description("PY32F071"), &svd), DIFFERENCES);
}

#[test]
#[ignore = "needs Puya's SVD, named by PY32F072_SVD"]
fn the_py32f072_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F072_SVD", "PY32F072xx.svd");
    let expected = [CAN_DIFFERENCES, DIFFERENCES].concat();
    check(&svd::differences(&crate::description("PY32F072"), &svd), &expected);
}

/// Checks that `found` has the differences of the PY32F040, and of others
/// those `expected`.
fn check(found: &[String], expected: &[&str]) {
    let known = f040_description::DIFFERENCES;
    let (common, others): (Vec<&str>, Vec<&str>) =
        found.iter().map(String::as_str).partition(|difference| known.contains(difference));
    assert_eq!(common, known);
    assert_eq!(others, expected);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_of_the_py32f07x_is_known() {
    // These are as the PY32F040's: the core, the ADC's registers whose offsets
    // manual sections 16.11.15 and 16.11.16 misprint, DBG_IDCODE, and the RCC's
    // registers whose reset values manual sections 8.5.2, 8.5.16 and 8.5.19
    // have otherwise.
    let common = [
        "core",
        "register ADC.DR",
        "register ADC.CCSR",
        "register DBG.IDCODE",
        "register RCC.ICSCR",
        "register RCC.APBENR2",
        "register RCC.CSR",
    ];
    // No document says what the exposed pads are connected to.
    let f071 = ["QFN32_K1", "QFN48_C1", "QFN56_P1", "QFN64_R1"];
    let f072 = ["QFN32_K1", "QFN32_K3", "QFN48_C1"];
    for (chip, packages) in [("PY32F071", &f071[..]), ("PY32F072", &f072)] {
        let mut expected: Vec<String> = common.map(str::to_owned).to_vec();
        expected.extend(packages.iter().map(|name| format!("package {name}")));
        assert_eq!(crate::description(chip).unchecked(), expected, "{chip}");
    }
}
