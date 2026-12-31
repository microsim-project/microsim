//! The CRC calculation unit, as on the STM32C0: RM0490 rev 6 chapter 15.
//! Each write to CRC_DR feeds the data written into a CRC of a programmable
//! polynomial, and a read of CRC_DR gives the CRC so far.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function answers the accesses that have
//! to wait for a computation.
//!
//! A write of a word, a half-word or a byte to CRC_DR is computed in 4, 2 or
//! 1 HCLK cycles, from the cycle of the write (section 15.3.3). An input
//! buffer takes one more write while a computation runs, and its computation
//! follows. A write while the buffer is full, and a read of CRC_DR before the
//! computations end, wait for them: the core stalls. An access from outside
//! the core cannot wait, so for the DMA or a debugger that is a fault.
// TODO: measure on hardware: the cycle at which a computation starts after
// the write, and so how long a read of CRC_DR right after a write stalls.
//!
//! The polynomial in CRC_POL has the size that POLYSIZE gives, and the CRC
//! is kept in that many bits of CRC_DR. Each item of data goes in most
//! significant bit first, after the bit reversal that REV_IN chooses: the
//! algorithm of AN4187 rev 2 figure 2, where a word is the same as its four
//! bytes, most significant first, as RM0490 section 15.3.3 has it. REV_OUT
//! reverses CRC_DR as it is read. A write to CRC_INIT, and RESET in CRC_CR,
//! load CRC_DR from CRC_INIT. CRC_IDR keeps what is written to it.
// TODO: measure on hardware: a 7-bit polynomial, which neither RM0490 nor
// AN4187 works through (the model: as the other sizes), and what CRC_DR's
// bits above the polynomial's size read (the model: 0 after a computation).
//!
//! The STM32F3's CRC is the same, with 8 bits in CRC_IDR (RM0316 rev 10 chapter
//! 6). A revision Y STM32F303RET6 on a NUCLEO-F303RE keeps only those of a
//! write to it. That chip also keeps bit 1 of CRC_CR, which section 6.4.3 has
//! reserved, and what it does is not known.
//!
//! The STM32U5's is that of the STM32C0 (RM0456 rev 7 chapter 24).
//!
//! The STM32F4's has a fixed polynomial: see [`fixed`].
//!
//! Not modelled, and a fault: accesses narrower than a word to registers
//! other than CRC_DR, and to CRC_DR other than right-aligned ones (section
//! 15.4); an even polynomial, which section 15.3.3 says is not supported,
//! and bits of CRC_POL above its size; changing the polynomial, its size,
//! the input reversal or the initial value while a computation runs, which
//! section 15.3.3 rules out; reversing the input in units wider than the
//! data written, and REV_OUT with a polynomial narrower than 32 bits, which
//! neither document describes.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};

use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription};

pub mod fixed;

pub mod reg {
    pub const DR: u32 = 0x00;
    pub const IDR: u32 = 0x04;
    pub const CR: u32 = 0x08;
    pub const INIT: u32 = 0x10;
    pub const POL: u32 = 0x14;
}

// CRC_CR, section 15.4.3.
pub const RESET: u32 = 1 << 0;
pub const POLYSIZE: u32 = 0b11 << 3;
pub const REV_IN: u32 = 0b11 << 5;
pub const REV_OUT: u32 = 1 << 7;

/// The polynomial of CRC-32 (Ethernet), CRC_POL's reset value (section
/// 15.4.5).
pub const CRC32: u32 = 0x04C1_1DB7;

/// The registers of the CRC, with the reset values of section 15.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0xFFFF_FFFF) },
    ModelledRegister { name: "IDR", offset: reg::IDR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "INIT", offset: reg::INIT, reset: Some(0xFFFF_FFFF) },
    ModelledRegister { name: "POL", offset: reg::POL, reset: Some(CRC32) },
];

/// Add the CRC.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(description, cx, u32::MAX);
}

/// CRC_IDR's bits on the STM32F3: RM0316 rev 10 section 6.4.2.
pub const F3_IDR: u32 = 0xFF;

/// Add the CRC of the STM32F3, whose CRC_IDR has 8 bits.
pub fn f3_add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(description, cx, F3_IDR);
}

/// Add a CRC whose CRC_IDR has the bits `idr`.
fn add_with(description: &PeripheralDescription, cx: &mut Context, idr: u32) {
    let mut regs = Regs::new(description);
    regs.idr_bits = idr;
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Answer each access that had to wait, at the cycle it can be made.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let access = cx.deferred().await;
        let cycle = cx.access(|regs, _| regs.ready_for(&access));
        if cx.now() < cycle {
            cx.until(cycle).await;
        }
        let answer = cx.access(|regs, bus| regs.make(&access, bus));
        cx.answer(access, answer);
    }
}

/// The registers, and the computations under way.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    /// The CRC after every computation that has started, in the low bits of
    /// the polynomial's size, or what CRC_INIT loaded.
    dr: u32,
    idr: u32,
    /// CRC_IDR's bits. The others are reserved.
    idr_bits: u32,
    cr: u32,
    init: u32,
    pol: u32,
    /// The cycle at which the last computation starts, and that at which it
    /// ends. A computation that starts after the cycle being processed is in
    /// the input buffer.
    starts: u64,
    ends: u64,
}

impl Regs {
    fn new(description: &PeripheralDescription) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            dr: 0xFFFF_FFFF,
            idr: 0,
            idr_bits: u32::MAX,
            cr: 0,
            init: 0xFFFF_FFFF,
            pol: CRC32,
            starts: 0,
            ends: 0,
        }
    }

    /// The polynomial's size in bits (section 15.4.3).
    fn size(&self) -> u32 {
        match (self.cr & POLYSIZE) >> 3 {
            0b00 => 32,
            0b01 => 16,
            0b10 => 8,
            _ => 7,
        }
    }

    /// The bits a CRC of the polynomial's size keeps.
    fn mask(&self) -> u32 {
        u32::MAX >> (32 - self.size())
    }

    /// Whether a computation runs at `cycle`, or waits in the buffer.
    fn computing(&self, cycle: u64) -> bool {
        cycle < self.ends
    }

    /// The cycle at which a deferred access can be made: a read once the
    /// computations end, and a write once the buffered one starts.
    fn ready_for(&self, access: &Deferred) -> u64 {
        if access.write.is_some() { self.starts } else { self.ends }
    }

    /// Make a deferred access, which can be made now.
    fn make(&mut self, access: &Deferred, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match access.write {
            Some(value) => self.feed(access.size, value, cx).map(|()| 0),
            None => Ok(self.dr_read(access.size)),
        }
    }

    /// The input data as the computation takes it, reversed as REV_IN says
    /// (section 15.3.3).
    fn reversed_input(&self, size: Size, value: u32) -> Result<u32, PeripheralFault> {
        let width = bits(size);
        let unit = match (self.cr & REV_IN) >> 5 {
            0b00 => return Ok(value),
            0b01 => 8,
            0b10 => 16,
            _ => 32,
        };
        if unit > width {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to CRC_DR narrower than the unit of REV_IN's bit reversal",
            });
        }
        Ok((0..width / unit).fold(0, |reversed, i| {
            let shift = i * unit;
            // Reversing all 32 bits brings the unit's to the top, and the
            // shift drops the others.
            reversed | (value >> shift).reverse_bits() >> (32 - unit) << shift
        }))
    }

    /// Feed `value` of `size` into the CRC at the cycle being processed,
    /// which must not be before the buffered computation starts.
    fn feed(&mut self, size: Size, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let size_bits = self.size();
        let pol = self.pol & self.mask();
        if self.pol != pol {
            return Err(PeripheralFault::Unmodelled {
                what: "bits of CRC_POL above the polynomial's size",
            });
        }
        if pol & 1 == 0 {
            // Section 15.3.3: "Even polynomials are not supported."
            return Err(PeripheralFault::Unmodelled { what: "an even polynomial in CRC_POL" });
        }
        let data = self.reversed_input(size, value & mask(size))?;
        self.dr = crc(self.dr & self.mask(), data, bits(size), pol, size_bits);
        // Section 15.3.3: "4 AHB clock cycles for 32 bits", 2 for 16 and 1 for
        // 8.
        let cycles = u64::from(size.bytes());
        self.starts = self.ends.max(cx.cycle);
        self.ends = self.starts + cycles;
        Ok(())
    }

    /// CRC_DR as it reads, reversed if REV_OUT says so, in the access's
    /// lanes.
    fn dr_read(&self, size: Size) -> u32 {
        let dr = if self.cr & REV_OUT != 0 { self.dr.reverse_bits() } else { self.dr };
        dr & mask(size)
    }

    /// PeripheralFault if the computation runs at the cycle being processed, as
    /// section 15.3.3 rules out changing what it uses then.
    fn idle(&self, cx: &BusCx, what: &'static str) -> Result<(), PeripheralFault> {
        if self.computing(cx.cycle) { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
    }

    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        if offset == reg::DR {
            if self.cr & REV_OUT != 0 && self.size() < 32 {
                return Err(PeripheralFault::Unmodelled {
                    what: "REV_OUT with a polynomial narrower than 32 bits",
                });
            }
            if self.computing(cx.cycle) {
                cx.defer()?;
                return Ok(0);
            }
            return Ok(self.dr_read(size));
        }
        Regs::word_only(offset, size)?;
        Ok(match offset {
            reg::IDR => self.idr,
            reg::CR => self.cr,
            reg::INIT => self.init,
            reg::POL => self.pol,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        if offset == reg::DR {
            if cx.cycle < self.starts {
                // The input buffer is full.
                cx.defer()?;
                return Ok(());
            }
            return self.feed(size, value, cx);
        }
        Regs::word_only(offset, size)?;
        match offset {
            reg::IDR => {
                if value & !self.idr_bits != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "a reserved bit of CRC_IDR" });
                }
                self.idr = value;
            }
            reg::CR => {
                if value & !(RESET | POLYSIZE | REV_IN | REV_OUT) != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "a reserved bit of CRC_CR" });
                }
                let changed = (self.cr ^ value) & (POLYSIZE | REV_IN);
                if changed != 0 {
                    self.idle(cx, "a change of POLYSIZE or REV_IN while a CRC computation runs")?;
                }
                // RESET "can only be set, it is automatically cleared by
                // hardware" (section 15.4.3).
                self.cr = value & !RESET;
                if value & RESET != 0 {
                    // The computations under way are abandoned.
                    self.dr = self.init;
                    self.starts = cx.cycle;
                    self.ends = cx.cycle;
                }
            }
            reg::INIT => {
                self.idle(cx, "a write to CRC_INIT while a CRC computation runs")?;
                // Section 15.3.3: "The CRC_DR register is automatically
                // initialized upon CRC_INIT register write access."
                self.init = value;
                self.dr = value;
            }
            reg::POL => {
                self.idle(cx, "a write to CRC_POL while a CRC computation runs")?;
                self.pol = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Section 15.4: "For the other registers only 32-bit accesses are
    /// allowed." CRC_DR takes "right-aligned half-words and right-aligned
    /// bytes" too.
    fn word_only(offset: u32, size: Size) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            return Err(PeripheralFault::Unmodelled {
                what: if offset & !3 == reg::DR {
                    "an access to CRC_DR that is not right-aligned"
                } else {
                    "an access narrower than a word to a CRC register other than CRC_DR"
                },
            });
        }
        Ok(())
    }
}

/// The bits of an access of `size`.
fn bits(size: Size) -> u32 {
    8 * size.bytes()
}

/// The lanes of an access of `size`, from bit 0.
fn mask(size: Size) -> u32 {
    u32::MAX >> (32 - bits(size))
}

/// The CRC of the polynomial `pol` of `size` bits, from `crc`, after the
/// `bits` low bits of `data`, most significant first.
pub fn crc(mut crc: u32, data: u32, bits: u32, pol: u32, size: u32) -> u32 {
    let mask = u32::MAX >> (32 - size);
    for i in (0..bits).rev() {
        let feedback = (crc >> (size - 1) ^ data >> i) & 1;
        crc = crc << 1 & mask;
        if feedback != 0 {
            crc ^= pol;
        }
    }
    crc
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.register_write(addr, size, value, cx)
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests;
#[cfg(all(test, feature = "stm32u5"))]
mod u5_tests;
