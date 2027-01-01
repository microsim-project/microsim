//! The ECB. 4413_417 v1.11 section 6.7.

use microsim_core::peripheral::Reset;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bytes, bytes_set, idle, skip, until};

const ECB: u32 = 0x4000_E000;
pub const STARTECB: u32 = ECB;
const STOPECB: u32 = ECB + 0x004;
pub const ENDECB: u32 = ECB + 0x100;
pub const ERRORECB: u32 = ECB + 0x104;
const INTENSET: u32 = ECB + 0x304;
const ECBDATAPTR: u32 = ECB + 0x504;

/// The data structure of table 18, apart from what the tests of the CCM and the
/// AAR have in the RAM.
const DATA: u32 = 0x2000_0800;
const CIPHERTEXT: u32 = DATA + 32;

/// The example of FIPS 197, appendix C.1.
const RESULT: [u8; 16] = [
    0x69, 0xC4, 0xE0, 0xD8, 0x6A, 0x7B, 0x04, 0x30, 0xD8, 0xCD, 0xB7, 0x80, 0x70, 0xB4, 0xC5, 0x5A,
];

/// tECB in cycles: at most 7.2 µs (section 6.7.5.1), and 6.3 µs on an
/// nRF52840-QIAA-D.
const T_ECB: u64 = 404;

/// Give the ECB the key and the cleartext of the example.
pub fn prepare(mcu: &mut Standalone) {
    let key: [u8; 16] = std::array::from_fn(|n| n as u8);
    bytes_set(mcu, DATA, &key);
    bytes_set(mcu, DATA + 16, &key.map(|byte| 0x11 * byte));
    mcu.set(ECBDATAPTR, DATA);
}

fn chip() -> Standalone {
    let mut mcu = idle();
    prepare(&mut mcu);
    mcu
}

pub fn events(mcu: &mut Standalone) -> [u32; 2] {
    [ENDECB, ERRORECB].map(|event| mcu.get(event))
}

/// Section 6.7: "When output data has been written back to memory, the ENDECB
/// event is triggered", tECB after STARTECB.
#[test]
fn a_block_is_encrypted_with_its_key() {
    let mut mcu = chip();
    mcu.set(INTENSET, 1);
    let start = mcu.cycles();
    mcu.set(STARTECB, 1);
    until(&mut mcu, start + T_ECB - 1);
    assert_eq!(events(&mut mcu), [0, 0]);
    until(&mut mcu, start + T_ECB + 1);
    assert_eq!(events(&mut mcu), [1, 0]);
    assert!(mcu.requested(14));
    assert_eq!(bytes(&mcu, CIPHERTEXT, 16), RESULT);
}

/// Section 6.7: "At the STARTECB task, data and key is loaded".
#[test]
fn the_data_is_taken_at_the_start() {
    let mut mcu = chip();
    mcu.set(STARTECB, 1);
    skip(&mut mcu, 10);
    bytes_set(&mut mcu, DATA, &[0; 32]);
    mcu.set(ECBDATAPTR, 0x2000_1000);
    skip(&mut mcu, T_ECB);
    assert_eq!(bytes(&mcu, CIPHERTEXT, 16), RESULT);
}

/// Section 6.7.4.2: "If a running ECB operation is aborted by STOPECB, the
/// ERRORECB event is triggered."
#[test]
fn a_stop_aborts_the_encryption() {
    let mut mcu = chip();
    mcu.set(STARTECB, 1);
    skip(&mut mcu, T_ECB / 2);
    mcu.set(STOPECB, 1);
    assert_eq!(events(&mut mcu), [0, 1]);
    skip(&mut mcu, 2 * T_ECB);
    assert_eq!(events(&mut mcu), [0, 1]);
    assert_eq!(bytes(&mcu, CIPHERTEXT, 16), [0; 16]);
}

/// The one after an aborted encryption takes its whole time.
#[test]
fn an_encryption_can_follow_an_aborted_one() {
    let mut mcu = chip();
    mcu.set(STARTECB, 1);
    skip(&mut mcu, T_ECB / 2);
    mcu.set(STOPECB, 1);
    mcu.set(ERRORECB, 0);
    let start = mcu.cycles();
    mcu.set(STARTECB, 1);
    until(&mut mcu, start + T_ECB - 1);
    assert_eq!(events(&mut mcu), [0, 0]);
    until(&mut mcu, start + T_ECB + 1);
    assert_eq!(events(&mut mcu), [1, 0]);
    assert_eq!(bytes(&mcu, CIPHERTEXT, 16), RESULT);
}

/// Section 6.7.4.2: only "a running ECB operation" is aborted. Zephyr's driver
/// has a STOPECB before each STARTECB.
#[test]
fn a_stop_does_nothing_without_an_encryption() {
    let mut mcu = chip();
    mcu.set(STOPECB, 1);
    skip(&mut mcu, T_ECB);
    assert_eq!(events(&mut mcu), [0, 0]);
}

/// Section 6.7.4.1: "If a crypto operation is already running in the AES core,
/// the STARTECB task will not start a new encryption and an ERRORECB event will
/// be triggered." On an nRF52840-QIAA-D there is no ERRORECB if that is the
/// ECB's own.
#[test]
fn a_second_start_leaves_the_first_running() {
    let mut mcu = chip();
    let start = mcu.cycles();
    mcu.set(STARTECB, 1);
    skip(&mut mcu, T_ECB / 2);
    mcu.set(STARTECB, 1);
    assert_eq!(events(&mut mcu), [0, 0]);
    until(&mut mcu, start + T_ECB + 1);
    assert_eq!(events(&mut mcu), [1, 0]);
    assert_eq!(bytes(&mcu, CIPHERTEXT, 16), RESULT);
}

#[test]
fn a_reset_ends_the_encryption() {
    let mut mcu = chip();
    mcu.set(STARTECB, 1);
    skip(&mut mcu, T_ECB / 2);
    mcu.reset(Reset::Software).unwrap();
    skip(&mut mcu, 2 * T_ECB);
    assert_eq!(events(&mut mcu), [0, 0]);
    assert_eq!(mcu.get(ECBDATAPTR), 0);
}

/// Section 6.7.2: "If the ECBDATAPTR is not pointing to the Data RAM region, an
/// EasyDMA transfer may result in a HardFault or RAM corruption."
#[test]
fn data_outside_the_ram_is_a_fault() {
    for address in [0, 0x1FFF_FFFF, 0x2004_0000 - 47, 0xFFFF_FFF0] {
        let mut mcu = idle();
        mcu.set(ECBDATAPTR, address);
        assert!(mcu.try_set(STARTECB, 1).is_err(), "{address:#x}");
    }
    let mut mcu = idle();
    mcu.set(ECBDATAPTR, 0x2004_0000 - 48);
    mcu.set(STARTECB, 1);
}
