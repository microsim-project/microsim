//! The AAR. 4413_417 v1.11 section 6.2.

use microsim_core::peripheral::Reset;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bytes_set, idle, skip, until};
use crate::ecb;

const AAR: u32 = 0x4000_F000;
const START: u32 = AAR;
const STOP: u32 = AAR + 0x008;
const END: u32 = AAR + 0x100;
const RESOLVED: u32 = AAR + 0x104;
const NOTRESOLVED: u32 = AAR + 0x108;
const INTENSET: u32 = AAR + 0x304;
const STATUS: u32 = AAR + 0x400;
const ENABLE: u32 = AAR + 0x500;
const NIRK: u32 = AAR + 0x504;
const IRKPTR: u32 = AAR + 0x508;
const ADDRPTR: u32 = AAR + 0x510;
const SCRATCHPTR: u32 = AAR + 0x514;

const IRKS: u32 = 0x2000_0100;
const PACKET: u32 = 0x2000_0300;
const SCRATCH: u32 = 0x2000_0400;

/// The sample data of the Bluetooth Core Specification 5.4, volume 3 part H,
/// section D.7: the IRK, and the address of its prand and hash, 0x708194 and
/// 0x0DFBAA, after S0, L and S1.
const IRK: [u8; 16] = [
    0xEC, 0x02, 0x34, 0xA3, 0x57, 0xC8, 0xAD, 0x05, 0x34, 0x10, 0x10, 0xA6, 0x0A, 0x39, 0x7D, 0x9B,
];
const ADDRESS: [u8; 9] = [0x40, 6, 0, 0xAA, 0xFB, 0x0D, 0x94, 0x81, 0x70];

/// The cycles of a microsecond.
const US: u64 = 64;

/// A chip with `count` IRKs, of which the one with the number `fitting` made
/// the address.
fn chip(count: u32, fitting: Option<u32>) -> Standalone {
    let mut mcu = idle();
    for n in 0..count {
        let irk = if Some(n) == fitting { IRK } else { [n as u8; 16] };
        bytes_set(&mut mcu, IRKS + 16 * n, &irk);
    }
    bytes_set(&mut mcu, PACKET, &ADDRESS);
    let registers = [(NIRK, count), (IRKPTR, IRKS), (ADDRPTR, PACKET), (SCRATCHPTR, SCRATCH)];
    for (register, value) in registers.into_iter().chain([(ENABLE, 3)]) {
        mcu.set(register, value);
    }
    mcu
}

fn events(mcu: &mut Standalone) -> [u32; 3] {
    [END, RESOLVED, NOTRESOLVED].map(|event| mcu.get(event))
}

/// Start the AAR, and check that it ends after `us` with `ended`.
#[track_caller]
fn resolve(mcu: &mut Standalone, us: u64, ended: [u32; 3]) {
    let start = mcu.cycles();
    mcu.set(START, 1);
    until(mcu, start + us * US - 1);
    assert_eq!(events(mcu), [0; 3]);
    until(mcu, start + us * US + 1);
    assert_eq!(events(mcu), ended);
}

/// Section 6.2.2: "AAR will use the IRK specified in the register IRK0 to IRK15
/// starting from IRK0" and "will stop as soon as it has managed to resolve",
/// and STATUS is "The IRK that was used last time an address was resolved".
/// Section 6.2.6.1: 1 µs and tAAR for each IRK.
#[test]
fn an_address_is_resolved_with_the_irk_that_made_it() {
    for (count, fitting) in [(1, 0), (4, 0), (4, 2), (16, 15)] {
        let mut mcu = chip(count, Some(fitting));
        resolve(&mut mcu, 1 + 6 * (u64::from(fitting) + 1), [1, 1, 0]);
        assert_eq!(mcu.get(STATUS), fitting);
    }
}

/// Section 6.2.6.1: 8 IRKs take 49 µs.
#[test]
fn an_address_that_no_irk_made_is_not_resolved() {
    let mut mcu = chip(8, None);
    mcu.set(INTENSET, 1 << 2);
    resolve(&mut mcu, 49, [1, 0, 1]);
    assert!(mcu.requested(15));
}

/// Only the first NIRK keys are tried.
#[test]
fn irks_after_the_last_are_not_tried() {
    let mut mcu = chip(4, Some(3));
    mcu.set(NIRK, 3);
    resolve(&mut mcu, 19, [1, 0, 1]);
}

/// Section 6.7.1: "The ECB will always have lowest priority, and if there is a
/// sharing conflict during encryption, the ECB operation will be aborted and an
/// ERRORECB event will be generated."
#[test]
fn the_aar_takes_the_aes_core_from_the_ecb() {
    let mut mcu = chip(1, Some(0));
    ecb::prepare(&mut mcu);
    mcu.set(ecb::STARTECB, 1);
    skip(&mut mcu, 100);
    mcu.set(START, 1);
    skip(&mut mcu, 2);
    assert_eq!(ecb::events(&mut mcu), [0, 1]);
    // Section 6.7.4.1: "If a crypto operation is already running in the AES
    // core, the STARTECB task will not start a new encryption".
    mcu.set(ecb::ERRORECB, 0);
    mcu.set(ecb::STARTECB, 1);
    assert_eq!(ecb::events(&mut mcu), [0, 1]);
    skip(&mut mcu, 7 * US);
    assert_eq!(events(&mut mcu), [1, 1, 0]);
    mcu.set(ecb::ERRORECB, 0);
    mcu.set(ecb::STARTECB, 1);
    skip(&mut mcu, 500);
    assert_eq!(ecb::events(&mut mcu), [1, 0]);
}

/// A reset ends the resolution, and leaves the AES core to the ECB.
#[test]
fn a_reset_ends_the_resolution() {
    let mut mcu = chip(16, None);
    mcu.set(START, 1);
    skip(&mut mcu, 100);
    mcu.reset(Reset::Software).unwrap();
    skip(&mut mcu, 100 * US);
    assert_eq!(events(&mut mcu), [0; 3]);
    assert_eq!([mcu.get(ENABLE), mcu.get(NIRK)], [0, 1]);
    ecb::prepare(&mut mcu);
    mcu.set(ecb::STARTECB, 1);
    skip(&mut mcu, 500);
    assert_eq!(ecb::events(&mut mcu), [1, 0]);
}

/// A STOP after the end does nothing.
#[test]
fn a_stop_of_an_idle_aar_does_nothing() {
    let mut mcu = chip(1, Some(0));
    mcu.set(STOP, 1);
    resolve(&mut mcu, 7, [1, 1, 0]);
    mcu.set(STOP, 1);
}

/// What the document does not define.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let outside = 0x2004_0000;
    let refused = [(NIRK, 0), (NIRK, 17), (ENABLE, 0), (IRKPTR, 0), (IRKPTR, outside - 63)];
    for (register, value) in refused.into_iter().chain([(ADDRPTR, outside - 8), (SCRATCHPTR, 0)]) {
        let mut mcu = chip(4, None);
        mcu.set(register, value);
        assert!(mcu.try_set(START, 1).is_err(), "{register:#x}");
    }
    for (register, value) in [(START, 1), (STOP, 1), (ENABLE, 0)] {
        let mut mcu = chip(4, None);
        mcu.set(START, 1);
        assert!(mcu.try_set(register, value).is_err(), "{register:#x}");
    }
    for (register, value) in [(AAR + 0x004, 1), (ENABLE, 1), (ENABLE, 2), (STATUS, 0)] {
        let mut mcu = chip(4, None);
        assert!(mcu.try_set(register, value).is_err(), "{register:#x}");
    }
}
