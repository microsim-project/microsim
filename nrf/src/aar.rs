//! AAR, which finds the key that a private resolvable address of Bluetooth was
//! made with.
//!
//! 4413_417 v1.11 section 6.2. The address follows the three bytes S0, L and S1
//! of a packet, with its hash first and prand after it, each with the least
//! significant byte first. An IRK fits if the hash is `ah` of it and prand
//! (Bluetooth Core Specification, volume 3 part H, section 2.2.2). The bytes of
//! an IRK are in the order of FIPS 197.
//!
//! The IRKs are tried in their order until one fits, which takes 1 µs and tAAR
//! for each. STATUS is the number of the one that fits. The scratch area is not
//! written here, as the document does not say what the AAR keeps there.

use crate::aes::{array_read, buffer_check, encrypt};
use crate::ccm_aar::{CcmAar, CcmAarCx, US, end};
use crate::interface::{Io, Refused};
use crate::nvmc::Area;

pub(crate) const START: u32 = 0x000;
const END: u32 = 0x100;
const RESOLVED: u32 = 0x104;
const NOTRESOLVED: u32 = 0x108;

/// The offset of the address in the packet, and its size.
const ADDRESS: u32 = 3;
const ADDRESS_SIZE: u32 = 6;
const IRK_SIZE: u32 = 16;

/// "A space of minimum 3 bytes must be reserved."
const SCRATCH_SIZE: u32 = 3;

/// The time before the first IRK, and tAAR.
const OVERHEAD: u64 = US;
const RESOLUTION: u64 = 6 * US;

/// What a START has the AAR do.
#[derive(Clone, Copy)]
pub(crate) struct Resolution {
    irks: u32,
    count: u32,
    /// The address of the resolvable address.
    address: u32,
}

impl Resolution {
    pub fn new(registers: &CcmAar, ram: Area) -> Result<Resolution, Refused> {
        let count = registers.nirk_mode;
        if !(1..=16).contains(&count) {
            return Err(Refused::Undefined("a reserved value of NIRK"));
        }
        let (irks, packet) = (registers.irkptr_cnfptr, registers.addrptr_outptr);
        buffer_check(ram, irks, count * IRK_SIZE)?;
        buffer_check(ram, packet, ADDRESS + ADDRESS_SIZE)?;
        buffer_check(ram, registers.scratchptr, SCRATCH_SIZE)?;
        Ok(Resolution { irks, count, address: packet + ADDRESS })
    }
}

/// Whether `address` was made with `irk`.
fn is_made_with(address: [u8; 6], irk: &[u8; 16]) -> bool {
    let [h0, h1, h2, p0, p1, p2] = address;
    let mut block = [0; 16];
    block[13..].copy_from_slice(&[p2, p1, p0]);
    encrypt(irk, block)[13..] == [h2, h1, h0]
}

/// Try the IRKs.
pub(crate) async fn resolve(cx: &CcmAarCx, resolution: Resolution, start: u64) {
    let address = array_read(cx, resolution.address).await;
    let mut now = start + OVERHEAD;
    let mut found = None;
    for n in 0..resolution.count {
        let irk = array_read(cx, resolution.irks + n * IRK_SIZE).await;
        now += RESOLUTION;
        cx.until(now).await;
        if is_made_with(address, &irk) {
            found = Some(n);
            break;
        }
    }
    end(cx, |registers, io: &mut Io| {
        if let Some(n) = found {
            registers.status = n;
        }
        io.event(if found.is_some() { RESOLVED } else { NOTRESOLVED });
        io.event(END);
    });
}
