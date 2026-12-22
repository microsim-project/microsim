//! The PY32F002B's description against Puya's SVD of it, the witness.
//!
//! "manual" is the PY32F002B Reference Manual V1.0.

use microsim_desc::Chip;

mod svd;

/// The PY32F002B's description, as the crate's files give it.
fn description() -> Chip {
    microsim_py32::f0::py32f002b().unwrap_or_else(|error| panic!("{error}"))
}

/// Where the description and the SVD differ, and why the description is
/// right.
// TODO: this has not been compared yet, and the first run lists what differs.
const DIFFERENCES: &[&str] = &[];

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
