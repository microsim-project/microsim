//! AAR, which finds the key that a private resolvable address of Bluetooth was
//! made with.
//!
//! 4413_417 v1.11 section 6.2. The address follows the three bytes S0, L and S1
//! of a packet, with its hash first and prand after it, each with the least
//! significant byte first. An IRK fits if the hash is `ah` of it and prand
//! (Bluetooth Core Specification, volume 3 part H, section 2.2.2). The bytes of
//! an IRK are in the order of FIPS 197.
//!
//! The IRKs are tried in their order until one fits, which takes tAAR for each
//! and [`OVERHEAD`]. STATUS is the number of the one that fits. The scratch
//! area has the last hash that was calculated, as on an nRF52840-QIAA-D. The
//! document does not say what the AAR keeps there.
//!
//! A STOP and disabling the AAR end the resolution without an event, as on that
//! chip.

use crate::aes::{array_read, buffer_check, bytes_write, encrypt};
use crate::ccm_aar::{CcmAar, CcmAarCx, Started, US, end, lasts};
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

/// The time that is not for an IRK, which section 6.2.6.1 has as 1 µs and was
/// 0.6 µs on an nRF52840-QIAA-D, and tAAR.
const OVERHEAD: u64 = 40;
const RESOLUTION: u64 = 6 * US;

/// What a START has the AAR do.
#[derive(Clone, Copy)]
pub(crate) struct Resolution {
    irks: u32,
    count: u32,
    /// The address of the resolvable address.
    address: u32,
    scratch: u32,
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
        let scratch = registers.scratchptr;
        Ok(Resolution { irks, count, address: packet + ADDRESS, scratch })
    }
}

/// The hash `ah` of `irk` and the prand of `address`, with the least
/// significant byte first.
fn hash(address: [u8; 6], irk: &[u8; 16]) -> [u8; 3] {
    let mut block = [0; 16];
    block[13..].copy_from_slice(&[address[5], address[4], address[3]]);
    let encrypted = encrypt(irk, block);
    [encrypted[15], encrypted[14], encrypted[13]]
}

/// Try the IRKs.
pub(crate) async fn resolve(cx: &CcmAarCx, resolution: Resolution, started: Started) {
    let address: [u8; 6] = array_read(cx, resolution.address).await;
    let mut now = started.at + OVERHEAD;
    let mut found = None;
    for n in 0..resolution.count {
        let irk = array_read(cx, resolution.irks + n * IRK_SIZE).await;
        now += RESOLUTION;
        if !lasts(cx, started, now).await {
            return;
        }
        let hash = hash(address, &irk);
        bytes_write(cx, resolution.scratch, &hash).await;
        if hash == address[..3] {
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
