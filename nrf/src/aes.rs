//! The AES core that the ECB, the CCM and the AAR share, and how they reach the
//! RAM.
//!
//! 4413_417 v1.11 section 6.7.1: "The ECB will always have lowest priority, and
//! if there is a sharing conflict during encryption, the ECB operation will be
//! aborted". The CCM and the AAR share an ID, so that only one of them works at
//! a time.

use aes::Aes128;
use aes::cipher::{BlockCipherEncrypt, KeyInit};
use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;

use crate::interface::{Block, Model, Refused};
use crate::nvmc::Area;

/// Who uses the core, as far as the others see it.
#[derive(Clone, Copy, Default)]
pub(crate) struct Core {
    /// The CCM or the AAR does.
    pub is_claimed: bool,
}

/// `block` encrypted with `key`, both with the first byte first, as FIPS 197
/// has them.
pub(crate) fn encrypt(key: &[u8; 16], block: [u8; 16]) -> [u8; 16] {
    let mut block = block.into();
    Aes128::new(&(*key).into()).encrypt_block(&mut block);
    block.into()
}

/// Refuse a buffer of `size` bytes at `address` that is not in `ram`: "an
/// EasyDMA transfer may result in a HardFault or RAM corruption."
pub(crate) fn buffer_check((start, all): Area, address: u32, size: u32) -> Result<(), Refused> {
    let offset = address.checked_sub(start);
    if offset.is_some_and(|offset| offset <= all && size <= all - offset) {
        return Ok(());
    }
    Err(Refused::Undefined("an EasyDMA buffer outside the RAM"))
}

/// The `N` bytes at `address`, which are in the RAM.
pub(crate) async fn array_read<M: Model, const N: usize>(
    cx: &Cx<Block<M>>,
    address: u32,
) -> [u8; N] {
    let mut bytes = [0; N];
    bytes_read(cx, address, &mut bytes).await;
    bytes
}

/// Fill `bytes` with those at `address`, which are in the RAM.
pub(crate) async fn bytes_read<M: Model>(cx: &Cx<Block<M>>, address: u32, bytes: &mut [u8]) {
    for (address, byte) in (address..).zip(bytes) {
        let read = cx.bus_read(address, Size::Byte).await;
        *byte = read.expect("the buffer is in the RAM") as u8;
    }
}

/// Write `bytes` to `address`, where there is RAM for them.
pub(crate) async fn bytes_write<M: Model>(cx: &Cx<Block<M>>, address: u32, bytes: &[u8]) {
    for (address, &byte) in (address..).zip(bytes) {
        let written = cx.bus_write(address, Size::Byte, byte.into()).await;
        written.expect("the buffer is in the RAM");
    }
}
