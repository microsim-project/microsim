//! The signature of a chip in an ELF file.

use microsim_loader::LoadError;

/// Check the bytes `data` of an ELF file's `.signature` section, from the byte
/// `offset`, against the `signature` of the chip `name`.
///
/// avr-libc's `<avr/signature.h>` stores the signature the last byte first, as
/// SIGNATURE_2, SIGNATURE_1 and SIGNATURE_0.
pub(crate) fn signature_check(
    name: &str,
    signature: &[u8],
    offset: u32,
    data: &[u8],
) -> Result<(), LoadError> {
    let section: Vec<u8> = signature.iter().rev().copied().collect();
    let start = offset as usize;
    if section.get(start..start + data.len()) == Some(data) {
        return Ok(());
    }
    let hex = |bytes: &[u8]| bytes.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" ");
    Err(LoadError::Refused(format!(
        "the ELF file's .signature section has {} from byte {offset}, not {}, the signature of \
         the {name} with its last byte first",
        hex(data),
        hex(&section)
    )))
}
