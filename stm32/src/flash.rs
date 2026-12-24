//! The flash memory interface of the STM32C0 and G0: RM0490 rev 6 section 4
//! and RM0444 rev 6 chapter 3. The sections cited are RM0490's.
//!
//! Only the access control register, FLASH_ACR, is modelled, which the two
//! families lay out alike (RM0444 section 3.7.1). Its LATENCY sets the wait
//! states a flash read takes, which limit HCLK in the voltage range (see
//! [`crate::clocks::FlashLimits`]): running HCLK faster than they allow is a
//! fault, as flash reads would fail on the chip. The check works both ways: RCC
//! refuses to raise HCLK beyond what LATENCY allows, and FLASH refuses to lower
//! LATENCY below what HCLK needs.
//!
//! What wait states cost in time is not modelled: instructions take the
//! cycles they take with none. On the chip, flash is read 64 bits at a
//! time, with a prefetch buffer (PRFTEN) and a two-line instruction cache
//! (ICEN, on after reset) in front of it; a hit costs nothing and a miss
//! "at least" the number of wait states (RM0490 rev 6 section 4.3.3). So with
//! one wait state, code from flash runs at most as fast as the model says,
//! and code with many branches slower.
// TODO: measure on hardware what a wait state costs with and without the
// prefetch buffer and the cache, and model it.
//!
//! The other registers, for programming and erasing flash and the option
//! bytes, are a fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const ACR: u32 = 0x00;

/// FLASH_ACR after reset (RM0490 rev 6 section 4.7.1): DBG_SWEN, ICEN, and bit
/// 10, which is reserved. EMPTY reads 0: the main flash holds firmware.
const ACR_RESET: u32 = 0x0004_0600;
const LATENCY: u32 = 0b111;
const ICEN: u32 = 1 << 9;
const ICRST: u32 = 1 << 11;
/// LATENCY, PRFTEN, ICEN, ICRST, EMPTY and DBG_SWEN. The other bits are
/// reserved, "must be kept at reset value".
const ACR_FIELDS: u32 = LATENCY | 1 << 8 | ICEN | ICRST | 1 << 16 | 1 << 18;

pub struct Flash {
    base: u32,
    names: Names,
    gate: Gate,
    acr: u32,
}

/// The one register the model implements. The others, for programming flash,
/// are faults.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "ACR", offset: ACR, reset: Some(ACR_RESET) }];

pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let flash = Flash::new(description, cx.gate(&description.name));
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, flash);
}

impl Flash {
    fn new(description: &PeripheralDescription, gate: Gate) -> Self {
        Flash { base: description.base, names: Names::new(description), gate, acr: ACR_RESET }
    }

    fn write_acr(&mut self, new: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if (new ^ ACR_RESET) & !ACR_FIELDS != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "changing a reserved bit of FLASH_ACR",
            });
        }
        let latency = new & LATENCY;
        if latency >= cx.shared::<Shared>().clocks.limits().latencies() {
            return Err(PeripheralFault::Unmodelled { what: "a reserved FLASH_ACR LATENCY value" });
        }
        if new & ICRST != 0 && new & ICEN != 0 {
            // "This bit can be written only when the instruction cache is
            // disabled."
            return Err(PeripheralFault::Unmodelled {
                what: "resetting the instruction cache while it is enabled (FLASH_ACR ICRST)",
            });
        }
        // TODO: on hardware, how long until the new LATENCY reads back
        // ("a new write into the bitfield becomes effective when it returns
        // the same value upon read"). The model makes it at once.
        cx.shared_mut::<Shared>().clocks.set_flash_latency(latency)?;
        self.acr = new;
        Ok(())
    }
}

impl Flash {
    fn read_register(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "the flash interface with its clock disabled in RCC",
            });
        }
        if offset & !3 != ACR {
            return Err(self.names.no_model(offset));
        }
        let (mask, shift) = crate::rcc::lanes(offset, size);
        Ok((self.acr & mask) >> shift)
    }

    fn write_register(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "the flash interface with its clock disabled in RCC",
            });
        }
        if offset & !3 != ACR {
            return Err(self.names.no_model(offset));
        }
        let (mask, shift) = crate::rcc::lanes(offset, size);
        self.write_acr((self.acr & !mask) | (value << shift & mask), cx)
    }
}

/// FLASH_ACR takes byte, halfword and word accesses. The other registers,
/// for programming flash, are faults.
impl MemoryMapped for Flash {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.read_register(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.write_register(addr, size, value, cx)
    }
}

/// Nothing here changes over time.
impl Peripheral for Flash {
    fn poll(&mut self, _: &mut BusCx) {}

    /// FLASH_ACR goes back to its reset value. The flash latency it sets
    /// is the clock tree's, which the chip puts back itself.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.acr = ACR_RESET;
        Ok(())
    }
}

pub mod f3;
pub mod f4;
pub mod u5;

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::clocks::TOO_FAST;
    use crate::stm32c031::device;

    /// FLASH refusing something it does not model.
    fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what })
    }

    /// A FLASH register the model does not implement.
    fn no_model<T>(register: &str, offset: u32) -> Result<T, PeripheralFault> {
        Err(PeripheralFault::NoModel { register: Some(register.into()), offset })
    }

    struct Bench {
        sim: Sim,
        clock: Clock,
        flash: Flash,
        shared: Shared,
    }

    fn bench() -> Bench {
        let flash = Flash::new(device().peripheral("FLASH").unwrap(), Gate::ALWAYS_ON);
        let shared = Shared::new(12_000_000, crate::Family::C0, crate::lsi::TEST);
        Bench { sim: Sim::new(), clock: Clock::new(12_000_000), flash, shared }
    }

    impl Bench {
        fn read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.flash.read(0x4002_2000 + offset, size, &mut cx)
        }

        fn write(&mut self, offset: u32, size: Size, value: u32) -> Result<(), PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.flash.write(0x4002_2000 + offset, size, value, &mut cx)
        }
    }

    /// RM0490 rev 6 section 4.7.1.
    #[test]
    fn acr_starts_with_its_reset_value() {
        let mut b = bench();
        assert_eq!(b.read(ACR, Size::Word), Ok(0x0004_0600));
        assert_eq!(b.read(ACR + 1, Size::Byte), Ok(0x06));
    }

    /// RM0490 rev 6 section 4.7.1: FLASH_ACR's reset value holds for every
    /// reset.
    #[test]
    fn a_reset_puts_acr_back() {
        let mut b = bench();
        b.write(ACR, Size::Word, 0x0004_0501).unwrap(); // PRFTEN, a wait state, cache off
        let mut effects = vec![];
        let mut cx = BusCx::new(1, b.sim.nets(), &b.clock, &mut effects);
        b.flash.reset(Reset::External, &mut cx).unwrap();
        assert_eq!(b.read(ACR, Size::Word), Ok(0x0004_0600));
    }

    /// LATENCY sets the flash wait states the clock tree checks HCLK against.
    ///
    /// RM0490 rev 6 section 4.7.1 and table 14: one wait state is needed above
    /// 24 MHz, so LATENCY cannot drop to 0 while HCLK is 48 MHz.
    #[test]
    fn latency_is_shared_with_the_clock_tree() {
        let mut b = bench();
        b.write(ACR, Size::Byte, 1).unwrap();
        assert_eq!(
            (b.read(ACR, Size::Word), b.shared.clocks.flash_latency()),
            (Ok(0x0004_0601), 1)
        );
        b.shared.clocks.set_hclk(48_000_000).unwrap();
        // RM0490 rev 6 table 14: 48 MHz needs one wait state.
        assert_eq!(b.write(ACR, Size::Word, 0x0004_0600), refused(TOO_FAST));
        assert_eq!(b.read(ACR, Size::Word), Ok(0x0004_0601), "a refused write changes nothing");
        b.shared.clocks.set_hclk(24_000_000).unwrap();
        assert_eq!(b.write(ACR, Size::Word, 0x0004_0600), Ok(()));
        assert_eq!(b.shared.clocks.flash_latency(), 0);
    }

    /// PRFTEN, ICEN and ICRST read back as written.
    ///
    /// RM0490 rev 6 section 4.7.1: the three bits are read/write. Prefetch and
    /// the cache change only timing, which the model does not count.
    #[test]
    fn prefetch_and_cache_bits_are_kept() {
        let mut b = bench();
        b.write(ACR, Size::Word, 0x0004_0500).unwrap(); // PRFTEN, cache off
        b.write(ACR, Size::Word, 0x0004_0D00).unwrap(); // and reset it
        assert_eq!(b.read(ACR, Size::Word), Ok(0x0004_0D00));
    }

    /// Reserved latencies, a cache reset while the cache is on, reserved bits
    /// and the registers without a model are refused.
    ///
    /// RM0490 rev 6 section 4.7.1: LATENCY values other than 000 and 001 are
    /// reserved, and ICRST "can be written only when the instruction cache is
    /// disabled".
    #[test]
    fn unmodelled_writes_are_refused() {
        let mut b = bench();
        let refusal = refused("a reserved FLASH_ACR LATENCY value");
        assert_eq!(b.write(ACR, Size::Word, 0x0004_0602), refusal);
        let refusal =
            refused("resetting the instruction cache while it is enabled (FLASH_ACR ICRST)");
        assert_eq!(b.write(ACR, Size::Word, 0x0004_0E00), refusal);
        let refusal = refused("changing a reserved bit of FLASH_ACR");
        assert_eq!(b.write(ACR, Size::Word, 0x0004_0200), refusal, "clearing bit 10");
        assert_eq!(b.write(0x08, Size::Word, 0x4567_0123), no_model("KEYR", 0x08));
        assert_eq!(b.read(0x10, Size::Word), no_model("SR", 0x10));
        assert_eq!(b.read(ACR, Size::Word), Ok(0x0004_0600));
    }
}
