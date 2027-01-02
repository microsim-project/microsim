//! The SHA accelerator. TRM 1.4 chapter 21.

use microsim_core::sim::Time;
use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, assert_refuses, idle, wait};

const SHA: u32 = 0x6003_B000;
const MODE: u32 = SHA;
const START: u32 = SHA + 0x10;
const CONTINUE: u32 = SHA + 0x14;
const BUSY: u32 = SHA + 0x18;
const DMA_START: u32 = SHA + 0x1C;
const H_0: u32 = SHA + 0x40;
const M_0: u32 = SHA + 0x80;

const PERIP_CLK_EN1: u32 = 0x600C_0014;
const PERIP_RST_EN1: u32 = 0x600C_001C;

/// A chip whose SHA has its clock and is out of reset.
fn sha() -> Standalone {
    let mut mcu = idle();
    mcu.set(PERIP_CLK_EN1, 0x204);
    mcu.set(PERIP_RST_EN1, 0x1CA);
    mcu
}

/// Table 16.3-2: a reset of the digital signature or of the HMAC resets SHA
/// too. Both are in reset from the start (register 16.6), and SHA did not work
/// on an ESP32-C3 of revision 0.4 before they were let out of it.
#[test]
fn the_resets_of_the_digital_signature_and_the_hmac_hold_it_too() {
    let mut mcu = sha();
    mcu.set(H_0, 0x123);
    for reset in [1 << 2, 1 << 4, 1 << 5] {
        mcu.set(PERIP_RST_EN1, 0x1CA | reset);
        assert_refuses(mcu.try_get(H_0), "held in reset");
        mcu.set(PERIP_RST_EN1, 0x1CA);
        assert_eq!(mcu.get(H_0), 0);
    }
}

/// `message` with its padding (section 21.4.1.1), in blocks.
fn padded(message: &[u8]) -> Vec<[u8; 64]> {
    let mut bytes = message.to_vec();
    bytes.push(0x80);
    while bytes.len() % 64 != 56 {
        bytes.push(0);
    }
    bytes.extend((8 * message.len() as u64).to_be_bytes());
    bytes.as_chunks().0.to_vec()
}

fn block_write(mcu: &mut Standalone, block: &[u8; 64]) {
    for (n, &word) in block.as_chunks().0.iter().enumerate() {
        mcu.set(M_0 + 4 * n as u32, u32::from_le_bytes(word));
    }
}

/// The digest of `message` by the algorithm `mode`, as section 21.4.2.1 has a
/// program go about it.
fn digest(mcu: &mut Standalone, mode: u32, message: &[u8], words: u32) -> String {
    mcu.set(MODE, mode);
    for (n, block) in padded(message).iter().enumerate() {
        block_write(mcu, block);
        mcu.set(if n == 0 { START } else { CONTINUE }, 1);
        while mcu.get(BUSY) != 0 {
            wait(mcu, Time::from_us(1));
        }
    }
    let bytes = (0..words).flat_map(|n| mcu.get(H_0 + 4 * n).to_le_bytes());
    bytes.map(|byte| format!("{byte:02x}")).collect()
}

/// Table 21.3-2 has the numbers of the algorithms, and NIST's examples for FIPS
/// 180-4 the digests of "abc".
#[test]
fn the_three_algorithms_give_the_digests_of_fips_180_4() {
    let mut mcu = sha();
    assert_eq!(digest(&mut mcu, 0, b"abc", 5), "a9993e364706816aba3e25717850c26c9cd0d89d");
    assert_eq!(
        digest(&mut mcu, 1, b"abc", 7),
        "23097d223405d8228642a477bda255b32aadbce4bda0b3f7e36c9da7"
    );
    assert_eq!(
        digest(&mut mcu, 2, b"abc", 8),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
}

/// Section 21.4.2.1: the blocks after the first are added with
/// SHA_CONTINUE_REG. The message is that of two blocks in NIST's examples.
#[test]
fn a_message_of_two_blocks_is_continued() {
    let message = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    assert_eq!(
        digest(&mut sha(), 2, message, 8),
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
    );
}

/// Section 21.4.2.1: "the software can also write the next message block (to be
/// processed) in registers SHA_M_n_REG, if any, while the hardware starts SHA
/// calculation". The digest is not there yet.
#[test]
fn a_busy_accelerator_takes_the_next_block_and_keeps_the_digest_back() {
    let mut mcu = sha();
    mcu.set(MODE, 2);
    mcu.set(START, 1);
    assert_eq!(mcu.get(BUSY), 1);
    mcu.set(M_0, 7);
    // The boot ROM does this too.
    mcu.set(MODE, 2);
    assert_refuses(mcu.try_get(H_0), "the SHA's digest while it is busy");
    let mut mcu = sha();
    mcu.set(MODE, 2);
    mcu.set(START, 1);
    assert_refuses(mcu.try_set(MODE, 1), "a change of SHA_MODE while the SHA is busy");
}

#[test]
fn what_has_no_model_of_the_sha_is_a_fault() {
    assert_refuses(sha().try_set(DMA_START, 1), "the working mode DMA-SHA");
    let mut mcu = sha();
    mcu.set(MODE, 3);
    assert_refuses(mcu.try_set(START, 1), "a SHA_MODE above 2");
}
