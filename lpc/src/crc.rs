//! The CRC engine: UM11126 rev 2.8 chapter 45.
//!
//! A write to WR_DATA has the engine work through its bytes, the lowest first,
//! as NXP's `fsl_crc.c` needs it, and each with its highest bit first unless
//! BIT_RVS_WR reverses them. A byte takes a clock (section 45.2). A read of SUM
//! waits for the end. So does the next write here, as the engine has a buffer
//! for one, by its block diagram, where the manual only says that writes can
//! come "back-to-back". An access from outside the core cannot wait, which is a
//! fault.
//!
//! SUM has 16 bits with a polynomial of 16, and BIT_RVS_SUM and CMPL_SUM change
//! those.
//!
//! What is written to SEED is where the calculation starts from. By table 865
//! that is after "a selected bit order and 1's complement pre-processes". But
//! CRC_GetConfig of `fsl_crc.c` has the plain sum be a seed to go on from,
//! whatever MODE says, and with CMPL_SUM as a pre-process the settings that
//! section 45.7.3 has for a CRC-32 would not give one.
//!
//! What the engine does if the polynomial or the order of the data changes
//! while it calculates has no model, and is a fault.
// TODO: measure on hardware: a seed that is not the same reversed, the upper 16
// bits of SUM with a polynomial of 16, and how long a write after a write and a
// read after a write take.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Size};

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::fifos::check;

const MODE: u32 = 0x0;
const SEED: u32 = 0x4;
/// SUM to read, and WR_DATA to write.
const SUM: u32 = 0x8;

/// Table 863.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "MODE", offset: MODE, reset: Some(0) },
    Modelled { name: "SEED", offset: SEED, reset: Some(SEED_RESET) },
    Modelled { name: "SUM_WR_DATA", offset: SUM, reset: Some(SEED_RESET) },
];

/// MODE (table 864).
const CRC_POLY: u32 = 3;
const BIT_RVS_WR: u32 = 1 << 2;
const CMPL_WR: u32 = 1 << 3;
const BIT_RVS_SUM: u32 = 1 << 4;
const CMPL_SUM: u32 = 1 << 5;
const MODE_BITS: u32 = 0x3F;
const SEED_RESET: u32 = 0xFFFF;

const BUSY: Refused = Refused::Unmodelled(
    "a change of the CRC engine's polynomial or data order while it calculates (MODE)",
);

#[derive(Clone)]
pub(crate) struct Crc {
    mode: u32,
    seed: u32,
    /// The plain sum, which has the bytes that the engine is yet to work
    /// through.
    sum: u32,
    /// The clock at which the engine has done so.
    done_at: u64,
}

impl Crc {
    pub fn new() -> Crc {
        Crc { mode: 0, seed: SEED_RESET, sum: SEED_RESET, done_at: 0 }
    }

    /// The polynomial, and the bits that it does not have.
    fn polynomial(&self) -> (u32, u32) {
        match self.mode & CRC_POLY {
            0 => (0x1021, 16),
            1 => (0x8005, 16),
            _ => (0x04C1_1DB7, 0),
        }
    }

    /// The sum as MODE has it read.
    fn sum_read(&self) -> u32 {
        let (_, unused) = self.polynomial();
        let mut sum = self.sum << unused;
        if self.mode & BIT_RVS_SUM != 0 {
            sum = sum.reverse_bits() << unused;
        }
        if self.mode & CMPL_SUM != 0 {
            sum = !sum;
        }
        sum >> unused
    }

    fn byte_add(&mut self, mut byte: u8) {
        if self.mode & BIT_RVS_WR != 0 {
            byte = byte.reverse_bits();
        }
        if self.mode & CMPL_WR != 0 {
            byte = !byte;
        }
        // The sum is at the top of a word, whatever its size.
        let (polynomial, unused) = self.polynomial();
        let mut sum = (self.sum << unused) ^ (u32::from(byte) << 24);
        for _ in 0..8 {
            let carry = sum >> 31;
            sum = (sum << 1) ^ (carry * (polynomial << unused));
        }
        self.sum = sum >> unused;
    }

    /// Read SUM, or write `data` to WR_DATA. The engine is done.
    fn access(&mut self, size: Size, data: Option<u32>, cx: &BusCx) -> u32 {
        let Some(data) = data else { return self.sum_read() };
        let bytes = &data.to_le_bytes()[..size.bytes() as usize];
        bytes.iter().for_each(|&byte| self.byte_add(byte));
        self.done_at = cx.cycle + bytes.len() as u64;
        0
    }

    /// The same, or have the access wait for the engine.
    fn access_start(
        &mut self,
        size: Size,
        data: Option<u32>,
        cx: &mut BusCx,
    ) -> Result<u32, Refused> {
        if cx.cycle >= self.done_at {
            return Ok(self.access(size, data, cx));
        }
        cx.defer().map_err(|_| {
            Refused::Unmodelled("an access from outside the core while the CRC engine calculates")
        })?;
        Ok(0)
    }
}

/// Answer the accesses that wait for the engine.
pub(crate) async fn run(cx: Cx<Bus<Crc>>) {
    loop {
        let deferred = cx.deferred().await;
        cx.until(cx.regs(|bus| bus.block.done_at)).await;
        let answer = cx.access(|bus, cx| bus.block.access(deferred.size, deferred.write, cx));
        cx.answer(deferred, Ok(answer));
    }
}

impl Block for Crc {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            MODE => Ok(self.mode),
            SEED => Ok(self.seed),
            SUM => self.access_start(Size::Word, None, cx),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            MODE => {
                check(value, MODE_BITS, &[])?;
                let of_data = !(BIT_RVS_SUM | CMPL_SUM);
                if cx.cycle < self.done_at && (value ^ self.mode) & of_data != 0 {
                    return Err(BUSY);
                }
                self.mode = value;
            }
            // It "will overrule the current CRC calculation".
            SEED => (self.seed, self.sum, self.done_at) = (value, value, cx.cycle),
            SUM => return self.access_start(Size::Word, Some(value), cx).map(drop),
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// "Any write size (8, 16 or 32-bit) is allowed" for WR_DATA.
    fn narrow_write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        match offset {
            SUM => self.access_start(size, Some(value), cx).map(drop),
            _ => Err(Refused::Unmodelled("a write of less than a word, but to WR_DATA")),
        }
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Crc::new();
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        *self = Crc::new();
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        0
    }
}
