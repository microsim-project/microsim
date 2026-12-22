//! What the PY32F002B-C's description leaves unchecked. There is no SVD of it
//! to compare it with.
//!
//! "manual" is the PY32F002B-C Reference Manual V1.0.

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    let chip = microsim_py32::f0::py32f002b_c().unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(
        chip.unchecked(),
        [
            // No document gives the core's revision or says whether it has
            // VTOR.
            "core",
            // Manual section 8.6.2 gives one value, but also has the hardware
            // load the factory's trims.
            "register RCC.ICSCR",
            // Manual section 8.6.18 gives 0, without the flag of the reset
            // that a program starts from.
            "register RCC.CSR",
        ]
    );
}
