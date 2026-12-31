//! Which of the memory a program or an erase may change: the tables on pages 16
//! to 18.

use std::ops::Range;

use super::super::serial_nor::is_block_protected;
use super::SIZE;

/// The sizes of a sector and of a block.
pub const SECTOR: usize = 4 * 1024;
pub const BLOCK: usize = 64 * 1024;

/// WPS, S18, in Status Register-3, page 15.
const WPS: u8 = 1 << 2;

/// The individual locks of page 18, one for each sector of the first and the
/// last block, and one for each block between them.
///
/// "All individual block/sector lock bits are set to 1 by default after power
/// up".
#[derive(Clone, Copy, Debug)]
pub struct Locks(u64);

impl Locks {
    pub const ALL: Locks = Locks(u64::MAX);
    pub const NONE: Locks = Locks(0);

    /// The bit of the lock that has `address`.
    fn bit(address: usize) -> u64 {
        const SECTORS: usize = BLOCK / SECTOR;
        const LAST: usize = SIZE / BLOCK - 1;
        let sector = address % BLOCK / SECTOR;
        1 << match address / BLOCK {
            0 => sector,
            LAST => SECTORS + LAST - 1 + sector,
            block => SECTORS + block - 1,
        }
    }

    pub fn set(&mut self, address: usize, locked: bool) {
        self.0 = if locked { self.0 | Self::bit(address) } else { self.0 & !Self::bit(address) };
    }

    pub fn get(self, address: usize) -> bool {
        self.0 & Self::bit(address) != 0
    }
}

/// Whether any of `range` is protected, by the status registers `status` or
/// with WPS by `locks`.
///
/// Notes 3 on pages 16 and 17: "If any Erase or Program command specifies a
/// memory region that contains protected data portion, this command will be
/// ignored."
pub fn is_protected(range: Range<usize>, status: [u8; 3], locks: Locks) -> bool {
    if status[2] & WPS != 0 {
        return range.step_by(SECTOR).any(|address| locks.get(address));
    }
    is_block_protected(&range, [status[0], status[1]], SIZE)
}
