//! The flash memory interface of the STM32F4: RM0383 rev 4 chapter 3.
//!
//! Only the access control register, FLASH_ACR, is modelled. Its LATENCY sets
//! the wait states of a flash read, which limit HCLK by the supply voltage
//! (table 5): see [`crate::clocks::FlashLimits::F4`] and [`crate::supply`]. The
//! check works both ways: RCC refuses to raise HCLK beyond what LATENCY allows,
//! and FLASH refuses to lower LATENCY below what HCLK needs. What wait states
//! cost in time is not modelled, nor what the prefetch and the caches save.
//!
//! PRFTEN, ICEN and DCEN are kept. "The prefetch buffer must be disabled when
//! the supply voltage is below 2.1 V" (section 3.4.1), so setting PRFTEN there
//! is a fault. ICRST and DCRST "can be written only when" their cache "is
//! disabled" (section 3.8.1), and setting one with its cache enabled is a
//! fault. ICRST is write-only, and reads 0.
//!
//! The other registers, for programming and erasing flash and the option bytes,
//! are a fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, supply};

const ACR: u32 = 0x00;

// FLASH_ACR, section 3.8.1.
const LATENCY: u32 = 0b1111;
const PRFTEN: u32 = 1 << 8;
const ICEN: u32 = 1 << 9;
const DCEN: u32 = 1 << 10;
const ICRST: u32 = 1 << 11;
const DCRST: u32 = 1 << 12;

/// The lowest supply that the prefetch works at, in microvolts.
const PREFETCH_MIN: i64 = 2_100_000;

/// The one register the model implements. The others, for programming flash,
/// are faults.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "ACR", offset: ACR, reset: Some(0) }];

/// The flash interface of the STM32F4, of which only FLASH_ACR is modelled.
pub struct Flash {
    base: u32,
    names: Names,
    acr: u32,
}

pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let flash = Flash::new(description);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, flash);
}

/// FLASH refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Flash {
    fn new(description: &PeripheralDescription) -> Self {
        Flash { base: description.base, names: Names::new(description), acr: 0 }
    }

    /// The offset of an access at `addr`, if it is FLASH_ACR's.
    fn acr(&self, addr: u32) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        if offset & !3 == ACR { Ok(offset) } else { Err(self.names.no_model(offset)) }
    }

    /// Take a new FLASH_ACR.
    fn write_acr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(LATENCY | PRFTEN | ICEN | DCEN | ICRST | DCRST) != 0 {
            return refused("setting a reserved bit of FLASH_ACR");
        }
        let enabled = |cache| (self.acr | value) & cache != 0;
        if value & ICRST != 0 && enabled(ICEN) || value & DCRST != 0 && enabled(DCEN) {
            return refused("a reset of a flash cache that is enabled (FLASH_ACR ICRST or DCRST)");
        }
        if value & PRFTEN != 0 && supply::vdd(cx).is_some_and(|vdd| vdd < PREFETCH_MIN) {
            return refused(
                "the flash prefetch at a supply below 2.1 V (FLASH_ACR PRFTEN, RM0383 rev 4 \
                 section 3.4.1)",
            );
        }
        supply::follow(cx)?;
        cx.shared_mut::<Shared>().clocks.set_flash_latency(value & LATENCY)?;
        self.acr = value & !ICRST;
        Ok(())
    }
}

/// FLASH_ACR takes words, half-words and bytes (section 3.8.1).
impl MemoryMapped for Flash {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (mask, shift) = crate::rcc::lanes(self.acr(addr)?, size);
        Ok((self.acr & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (mask, shift) = crate::rcc::lanes(self.acr(addr)?, size);
        self.write_acr(self.acr & !mask | value << shift & mask, cx)
    }
}

/// Nothing here changes over time.
impl Peripheral for Flash {
    fn poll(&mut self, _: &mut BusCx) {}

    /// FLASH_ACR goes back to its reset value. The flash latency it sets is
    /// the clock tree's, which the chip puts back itself.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.acr = 0;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::clocks::TOO_FAST;
    use crate::stm32f411::device;

    struct Bench {
        sim: Sim,
        clock: Clock,
        flash: Flash,
        shared: Shared,
    }

    /// FLASH of a chip with a supply of `volts`.
    fn bench(volts: f64) -> Bench {
        let mut sim = Sim::new();
        let flash = Flash::new(device().peripheral("FLASH").unwrap());
        let mut shared = Shared::new(16_000_000, crate::Family::F4, crate::lsi::TEST);
        shared.rails = Some(sim.add_supply("VDD", "GND", volts));
        Bench { sim, clock: Clock::new(16_000_000), flash, shared }
    }

    impl Bench {
        fn read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.flash.read(0x4002_3C00 + offset, size, &mut cx)
        }

        fn write_sized(
            &mut self,
            offset: u32,
            size: Size,
            value: u32,
        ) -> Result<(), PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.flash.write(0x4002_3C00 + offset, size, value, &mut cx)
        }

        fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
            self.write_sized(offset, Size::Word, value)
        }
    }

    /// RM0383 rev 4 section 3.8.1: FLASH_ACR resets to 0, and takes "word,
    /// half-word and byte access". PRFTEN is bit 8, ICEN bit 9 and DCEN bit 10.
    #[test]
    fn acr_starts_at_0_and_takes_bytes_and_half_words() {
        let mut b = bench(3.3);
        assert_eq!(b.read(ACR, Size::Word), Ok(0));
        b.write_sized(ACR, Size::Byte, 3).unwrap();
        b.write_sized(ACR + 1, Size::Byte, 0b111).unwrap();
        assert_eq!((b.read(ACR, Size::Word), b.read(ACR, Size::Half)), (Ok(0x703), Ok(0x703)));
        assert_eq!(b.shared.clocks.flash_latency(), 3);
    }

    /// RM0383 rev 4 table 5: from 2.7 V, 100 MHz need 3 wait states. From 2.4 V
    /// they need 4, from 2.1 V 5, and below 6. Each range begins at its lower
    /// voltage.
    #[test]
    fn the_supply_decides_the_wait_states_for_100_mhz() {
        for (volts, needed) in
            [(3.6, 3), (2.7, 3), (2.69, 4), (2.4, 4), (2.39, 5), (2.1, 5), (2.09, 6), (1.8, 6)]
        {
            let mut b = bench(volts);
            b.write(ACR, needed - 1).unwrap();
            assert_eq!(b.shared.clocks.set_hclk(100_000_000), refused(TOO_FAST), "{volts} V");
            b.write(ACR, needed).unwrap();
            assert_eq!(b.shared.clocks.set_hclk(100_000_000), Ok(()), "{volts} V");
            assert_eq!(b.write(ACR, needed - 1), refused(TOO_FAST), "{volts} V");
            assert_eq!(b.read(ACR, Size::Word), Ok(needed), "a refused write changes nothing");
        }
    }

    /// RM0383 rev 4 section 3.8.1: LATENCY goes up to 15 wait states.
    #[test]
    fn latency_takes_up_to_15_wait_states() {
        let mut b = bench(3.3);
        b.write(ACR, 15).unwrap();
        assert_eq!((b.read(ACR, Size::Word), b.shared.clocks.flash_latency()), (Ok(15), 15));
    }

    /// RM0383 rev 4 section 3.4.1: "The prefetch buffer must be disabled when
    /// the supply voltage is below 2.1 V."
    #[test]
    fn the_prefetch_needs_a_supply_of_2_1_v() {
        assert_eq!(bench(2.1).write(ACR, PRFTEN), Ok(()));
        let refusal = refused(
            "the flash prefetch at a supply below 2.1 V (FLASH_ACR PRFTEN, RM0383 rev 4 section \
             3.4.1)",
        );
        assert_eq!(bench(2.0).write(ACR, PRFTEN), refusal);
    }

    /// RM0383 rev 4 section 3.8.1: ICRST and DCRST "can be written only when"
    /// the cache "is disabled". ICRST is write-only.
    #[test]
    fn a_cache_is_reset_only_while_it_is_disabled() {
        let mut b = bench(3.3);
        b.write(ACR, ICRST | DCRST).unwrap();
        assert_eq!(b.read(ACR, Size::Word), Ok(DCRST));
        b.write(ACR, ICEN | DCEN).unwrap();
        let what = "a reset of a flash cache that is enabled (FLASH_ACR ICRST or DCRST)";
        for reset in [ICRST, DCRST] {
            assert_eq!(b.write(ACR, ICEN | DCEN | reset), refused(what));
        }
    }

    /// RM0383 rev 4 section 3.8.1: bits 31:13 and 7:4 are reserved. Section
    /// 3.8.2: FLASH_KEYR is at 0x04, and section 3.8.4: FLASH_SR at 0x0C.
    #[test]
    fn unmodelled_writes_are_refused() {
        let mut b = bench(3.3);
        for bit in [4, 7, 13] {
            assert_eq!(b.write(ACR, 1 << bit), refused("setting a reserved bit of FLASH_ACR"));
        }
        let no_model = |register: &str, offset| PeripheralFault::NoModel {
            register: Some(register.into()),
            offset,
        };
        assert_eq!(b.write(0x04, 0x4567_0123), Err(no_model("KEYR", 0x04)));
        assert_eq!(b.read(0x0C, Size::Word), Err(no_model("SR", 0x0C)));
    }

    /// RM0383 rev 4 section 6.1.1: "A system reset sets all registers to their
    /// reset values".
    #[test]
    fn a_reset_puts_acr_back() {
        let mut b = bench(3.3);
        b.write(ACR, ICEN | 1).unwrap();
        let mut effects = vec![];
        let mut cx = BusCx::new(1, b.sim.nets(), &b.clock, &mut effects);
        b.flash.reset(Reset::External, &mut cx).unwrap();
        assert_eq!(b.read(ACR, Size::Word), Ok(0));
    }
}
