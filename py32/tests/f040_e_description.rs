//! The PY32F040-E's description against Puya's SVD of it, the witness.
//!
//! "manual" is the PY32F040-E Reference Manual V0.2 and "datasheet" the
//! PY32F040-E Datasheet V1.2.

use crate::{f040_description, svd};

/// Where the description and the SVD differ otherwise than the PY32F040's do,
/// and why the description is right. The manual has the registers of
/// [`f040_description::DIFFERENCES`] as the PY32F040's has them, apart from
/// those in `OTHERS`.
pub const DIFFERENCES: &[&str] = &[
    // Manual section 32.9.1.
    "DBG.IDCODE: reset 0x06188061/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 4.7.7: loaded from the option bytes.
    "FLASH.BORCR: reset 0x00000000/0xFFFF1FDF, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 4.7.15 to 4.7.17.
    "FLASH.PERTPE: reset 0x00011940/0xFFFFFFFF, SVD 0x0000EA60/0xFFFFFFFF",
    "FLASH.SMERTPE: reset 0x00011940/0xFFFFFFFF, SVD 0x0000FD20/0xFFFFFFFF",
    "FLASH.PRGTPE: reset 0x0000A8C0/0xFFFFFFFF, SVD 0x00008CA0/0xFFFFFFFF",
];

/// The registers that the PY32F040-E has otherwise, or, as FLASH_SDKR, not at
/// all.
pub const OTHERS: &[&str] =
    &["DBG.IDCODE:", "FLASH.SDKR:", "FLASH.PERTPE:", "FLASH.SMERTPE:", "FLASH.PRGTPE:"];

#[test]
#[ignore = "needs Puya's SVD, named by PY32F040E_SVD"]
fn the_description_differs_from_the_svd_only_where_the_documents_say_so() {
    let svd = svd::read("PY32F040E_SVD", "PY32F040Exx.svd");
    let mut known = f040_description::DIFFERENCES.to_vec();
    known.retain(|difference| !OTHERS.iter().any(|register| difference.starts_with(register)));
    let found = svd::differences(&crate::description("PY32F040-E"), &svd);
    let (common, others): (Vec<&str>, Vec<&str>) =
        found.iter().map(String::as_str).partition(|difference| known.contains(difference));
    assert_eq!(common, known);
    assert_eq!(others, DIFFERENCES);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    assert_eq!(
        crate::description("PY32F040-E").unchecked(),
        [
            // No document gives the core's revision or says whether it has
            // VTOR.
            "core",
            // Manual sections 15.11.15 and 15.11.16 have them on the offsets
            // of the injected data registers. The SVD's offsets fit.
            "register ADC.DR",
            "register ADC.CCSR",
            // Manual chapter 9 has the CTC, but the datasheet does not.
            "register CTC.CTL0",
            "register CTC.CTL1",
            "register CTC.SR",
            "register CTC.INTC",
            // Manual section 8.5.2 gives 0x00FF_1080, but the hardware loads
            // the factory's trimming, and the SVD has 0x1000_0000.
            "register RCC.ICSCR",
            // Manual section 8.5.16 contradicts its own table of bits.
            "register RCC.APBENR2",
            // Manual section 8.5.19 gives 0, without the flag of the reset
            // that a program starts from.
            "register RCC.CSR",
            // No document says what the exposed pads are connected to.
            "package QFN32_K2",
            "package QFN32_K3",
            "package QFN48_C1",
        ]
    );
}
