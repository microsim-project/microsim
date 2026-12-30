//! The PY32F071-E's and PY32F072-E's descriptions against Puya's SVDs of them,
//! the witnesses.
//!
//! "manual" is the PY32F07X-E Reference Manual V0.2.

use crate::{f07x_description, f040_description, f040_e_description, svd};

#[test]
#[ignore = "needs Puya's SVD, named by PY32F071E_SVD"]
fn the_py32f071_e_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F071E_SVD", "PY32F071Exx.svd");
    check(&svd::differences(&crate::description("PY32F071-E"), &svd), &[]);
}

#[test]
#[ignore = "needs Puya's SVD, named by PY32F072E_SVD"]
fn the_py32f072_e_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F072E_SVD", "PY32F072Exx.svd");
    let can = f07x_description::CAN_DIFFERENCES;
    check(&svd::differences(&crate::description("PY32F072-E"), &svd), can);
}

/// Checks that `found` has the differences of the PY32F040, of the PY32F040-E
/// and of the PY32F07x, and of others those `expected`. The manual has the
/// registers as those chips' manuals have them.
#[track_caller]
fn check(found: &[String], expected: &[&str]) {
    let others = f040_e_description::OTHERS;
    let common = f040_description::DIFFERENCES.iter();
    let common = common.filter(|line| !others.iter().any(|register| line.starts_with(register)));
    let added = [f040_e_description::DIFFERENCES, f07x_description::DIFFERENCES, expected];
    let mut known: Vec<&str> = common.chain(added.into_iter().flatten()).copied().collect();
    let mut found: Vec<&str> = found.iter().map(String::as_str).collect();
    known.sort_unstable();
    found.sort_unstable();
    assert_eq!(found, known);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_of_the_py32f07x_e_is_known() {
    // These are as the PY32F040-E's: the core, the ADC's registers whose
    // offsets manual sections 16.11.15 and 16.11.16 misprint, and the RCC's
    // registers whose reset values manual sections 8.5.2, 8.5.16 and 8.5.19
    // have otherwise.
    let common = [
        "core",
        "register ADC.DR",
        "register ADC.CCSR",
        "register RCC.ICSCR",
        "register RCC.APBENR2",
        "register RCC.CSR",
    ];
    // No document says what the exposed pads are connected to, but for that of
    // the QFN24.
    let f071 = ["QFN32_K3", "QFN48_C1", "QFN64_R1"];
    let f072 = ["QFN32_K3", "QFN48_C1"];
    for (chip, packages) in [("PY32F071-E", &f071[..]), ("PY32F072-E", &f072)] {
        let mut expected: Vec<String> = common.map(str::to_owned).to_vec();
        expected.extend(packages.iter().map(|name| format!("package {name}")));
        assert_eq!(crate::description(chip).unchecked(), expected, "{chip}");
    }
}
