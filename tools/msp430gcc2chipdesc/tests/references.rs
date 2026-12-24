//! The references drafted from their own support files, TI's, which are not
//! in the repository: the tests are ignored, and need `MSP430_SUPPORT_FILES`
//! to name the `include` directory of TI's
//! `msp430-gcc-support-files-1.207.zip`. `nix develop` sets it, and CI
//! downloads the archive.
//!
//! A draft of a reference is the reference, but for where TI's files and the
//! description differ, which `microsim-msp430`'s `ti_support_files` lists
//! with the documents that decide it, and for what the draft leaves out.

use std::path::{Path, PathBuf};

/// The draft of the reference of the family in `msp430/chips/{family}`, and
/// the reference's chip file, as tables.
fn drafted(family: &str) -> (msp430gcc2chipdesc::Draft, toml::Table, toml::Table) {
    let Some(support) = std::env::var_os("MSP430_SUPPORT_FILES") else {
        panic!(
            "MSP430_SUPPORT_FILES is not set. It names the include directory of TI's \
             msp430-gcc-support-files archive, which nix develop sets"
        )
    };
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../msp430/chips").join(family);
    let files = msp430gcc2chipdesc::read(&dir).unwrap();
    let theirs = microsim_msp430_gcc::load(&PathBuf::from(support), &files.reference_name).unwrap();
    let name = files.reference_name.to_uppercase();
    let draft =
        msp430gcc2chipdesc::draft(&files.family(), &theirs, &theirs, &name, "the tests").unwrap();
    let table = draft.files[0].1.parse().unwrap();
    let reference = files.reference.parse().unwrap();
    (draft, table, reference)
}

/// Where the draft's peripherals and memories differ from the reference's,
/// one line each, by what the chip file gives of them but `checked` and
/// `reset`.
fn differences(draft: &toml::Table, reference: &toml::Table) -> Vec<String> {
    let mut differences = Vec::new();
    let ours = draft["peripheral"].as_table().unwrap();
    let theirs = reference["peripheral"].as_table().unwrap();
    for (name, entry) in theirs {
        let Some(drafted) = ours.get(name) else {
            differences.push(format!("{name}: not drafted"));
            continue;
        };
        for key in ["kind", "n", "base", "at", "interrupts"] {
            if entry.get(key) != drafted.get(key) {
                differences.push(format!("{name}.{key}: {:?}", drafted.get(key)));
            }
        }
    }
    differences.extend(
        ours.keys()
            .filter(|name| !theirs.contains_key(*name))
            .map(|n| format!("{n}: drafted only")),
    );
    for (name, memory) in reference["memory"].as_table().unwrap() {
        let at = |memory: &toml::Value| (memory.get("start").cloned(), memory.get("size").cloned());
        if draft["memory"].get(name).map(at) != Some(at(memory)) {
            differences.push(format!("memory {name}: {:?}", draft["memory"].get(name)));
        }
    }
    differences
}

#[test]
#[ignore = "needs TI's support files in MSP430_SUPPORT_FILES"]
fn the_msp430g2553_drafts_as_its_description() {
    let (draft, table, reference) = drafted("x2xx");
    assert_eq!(
        differences(&table, &reference),
        // TI's header leaves out ADC10AE1.
        [
            r#"ADC10.at: Some(Table({"ADC10AE0": Integer(74), "ADC10DTC0": Integer(72), "ADC10DTC1": Integer(73)}))"#
        ]
    );
    assert_eq!(
        draft.notes,
        [
            "ADC10: ADC10AE1 is not in TI's files",
            "TRAPINT_VECTOR (16): no peripheral's interrupt",
            "the reference gives P2 reset values of its own",
            "the reference gives SFR reset values of its own",
        ]
    );
}

#[test]
#[ignore = "needs TI's support files in MSP430_SUPPORT_FILES"]
fn the_msp430fr2433_drafts_as_its_description() {
    let (draft, table, reference) = drafted("fr2xx");
    assert_eq!(
        differences(&table, &reference),
        // PMMIE and SYSBERRIV, which the description leaves out.
        [
            "PMM_POWER_MANAGEMENT_SYSTEM_FOR_FR2XX_FR4XX: drafted only",
            "SYS_SYSTEM_MODULE: drafted only",
        ]
    );
    assert_eq!(
        draft.notes,
        [
            "P1: P1SELC is not in TI's files",
            "P2: P2SELC is not in TI's files",
            "P3: P3SELC is not in TI's files",
            "TLV: copied from the reference, as TI's files have none of its registers",
            "pmm_power_management_system_for_fr2xx_fr4xx: a kind of TI's registers that no kind \
             file has",
            "sys_system_module: a kind of TI's registers that no kind file has",
            "the reference has [revisions], which the draft leaves out",
            "the reference gives TLV reset values of its own",
        ]
    );
}
