//! The flash memory interface of the STM32F3: RM0316 rev 10 chapter 4.
//!
//! Only the access control register, FLASH_ACR, is modelled. Its LATENCY sets
//! the wait states of a flash read, which limit HCLK to 24, 48 or 72 MHz
//! (section 4.5.1): see [`crate::clocks::FlashLimits::F3`]. As on the C0, the
//! check works both ways: RCC refuses to raise HCLK beyond what LATENCY
//! allows, and FLASH refuses to lower LATENCY below what HCLK needs. What wait
//! states cost in time is not modelled.
//!
//! ES0261 rev 5 section 2.1.2 has the STM32F303xD/E's prefetch buffer "kept
//! always ON whatever the CPU clock", without a workaround, so clearing PRFTBE
//! is a fault. PRFTBS, its status, reads as PRFTBE. The half-cycle access of
//! HLFCYA, which section 4.2.2 rules out with an AHB prescaler, is not
//! modelled, and setting it is a fault.
//!
//! The registers take word accesses only (section 4.5). The others, for
//! programming and erasing flash and the option bytes, are a fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const ACR: u32 = 0x00;

/// FLASH_ACR after reset (RM0316 rev 10 section 4.5.1): the prefetch buffer
/// enabled, and its status.
const ACR_RESET: u32 = PRFTBS | PRFTBE;
const LATENCY: u32 = 0b111;
const HLFCYA: u32 = 1 << 3;
const PRFTBE: u32 = 1 << 4;
const PRFTBS: u32 = 1 << 5;

/// The one register the model implements. The others, for programming flash,
/// are faults.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "ACR", offset: ACR, reset: Some(ACR_RESET) }];

/// The flash interface of the STM32F3, of which only FLASH_ACR is modelled.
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
        Flash { base: description.base, names: Names::new(description), acr: ACR_RESET }
    }

    /// Check that an access at `addr` is a word access of FLASH_ACR.
    fn acr(&self, addr: u32, size: Size) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        if offset & !3 != ACR {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("a byte or half-word access to FLASH (RM0316 rev 10 section 4.5)");
        }
        Ok(())
    }

    /// Take a new FLASH_ACR. PRFTBS is read-only.
    fn write_acr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(LATENCY | HLFCYA | PRFTBE | PRFTBS) != 0 {
            return refused("setting a reserved bit of FLASH_ACR");
        }
        if value & PRFTBE == 0 {
            return refused(
                "clearing FLASH_ACR PRFTBE, as the prefetch buffer must be kept on (ES0261 rev 5 \
                 section 2.1.2)",
            );
        }
        if value & HLFCYA != 0 {
            return refused("the flash half-cycle access (FLASH_ACR HLFCYA)");
        }
        let latency = value & LATENCY;
        if latency >= cx.shared::<Shared>().clocks.limits().latencies() {
            return refused("a reserved FLASH_ACR LATENCY value");
        }
        cx.shared_mut::<Shared>().clocks.set_flash_latency(latency)?;
        self.acr = latency | PRFTBE | PRFTBS;
        Ok(())
    }
}

/// FLASH_ACR takes word accesses. The other registers, for programming flash,
/// are faults.
impl MemoryMapped for Flash {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.acr(addr, size)?;
        Ok(self.acr)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.acr(addr, size)?;
        self.write_acr(value, cx)
    }
}

/// Nothing here changes over time.
impl Peripheral for Flash {
    fn poll(&mut self, _: &mut BusCx) {}

    /// FLASH_ACR goes back to its reset value. The flash latency it sets is
    /// the clock tree's, which the chip puts back itself.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.acr = ACR_RESET;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::clocks::TOO_FAST;
    use crate::stm32f303::device;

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
        let flash = Flash::new(device().peripheral("FLASH").unwrap());
        let shared = Shared::new(8_000_000, crate::Family::F3, crate::lsi::TEST);
        Bench { sim: Sim::new(), clock: Clock::new(8_000_000), flash, shared }
    }

    impl Bench {
        fn read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.flash.read(0x4002_2000 + offset, size, &mut cx)
        }

        fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.flash.write(0x4002_2000 + offset, Size::Word, value, &mut cx)
        }
    }

    /// RM0316 rev 10 section 4.5.1: "Reset value: 0x0000 0030", the prefetch
    /// buffer enabled and its status set.
    #[test]
    fn acr_starts_with_the_prefetch_buffer_on() {
        assert_eq!(bench().read(ACR, Size::Word), Ok(0x30));
    }

    /// RM0316 rev 10 section 4.5: "half-word and byte accesses are not
    /// allowed".
    #[test]
    fn flash_takes_word_accesses_only() {
        let mut b = bench();
        let what = "a byte or half-word access to FLASH (RM0316 rev 10 section 4.5)";
        assert_eq!(b.read(ACR, Size::Byte), refused(what));
        assert_eq!(b.read(ACR, Size::Half), refused(what));
        let mut effects = vec![];
        let mut cx = BusCx::new(1, b.sim.nets(), &b.clock, &mut effects).with_shared(&mut b.shared);
        assert_eq!(b.flash.write(0x4002_2000, Size::Byte, 0x31, &mut cx), refused(what));
    }

    /// RM0316 rev 10 section 4.5.1: LATENCY 001 for 24 to 48 MHz, 010 for 48
    /// to 72 MHz. HCLK cannot be raised past what LATENCY allows, nor LATENCY
    /// lowered below what HCLK needs.
    #[test]
    fn latency_limits_hclk_to_24_48_and_72_mhz() {
        let mut b = bench();
        assert_eq!(b.shared.clocks.set_hclk(48_000_000), refused(TOO_FAST));
        b.write(ACR, 0x31).unwrap();
        assert_eq!(b.shared.clocks.flash_latency(), 1);
        assert_eq!(b.shared.clocks.set_hclk(48_000_000), Ok(()));
        assert_eq!(b.shared.clocks.set_hclk(72_000_000), refused(TOO_FAST));
        b.write(ACR, 0x32).unwrap();
        assert_eq!(b.shared.clocks.set_hclk(72_000_000), Ok(()));
        assert_eq!(b.write(ACR, 0x31), refused(TOO_FAST));
        assert_eq!(b.read(ACR, Size::Word), Ok(0x32), "a refused write changes nothing");
    }

    /// RM0316 rev 10 section 4.5.1: LATENCY has the values 000 to 010 only.
    #[test]
    fn a_latency_above_two_wait_states_is_refused() {
        let mut b = bench();
        assert_eq!(b.write(ACR, 0x33), refused("a reserved FLASH_ACR LATENCY value"));
    }

    /// ES0261 rev 5 section 2.1.2: "The prefetch buffer must be kept always ON
    /// whatever the CPU clock."
    #[test]
    fn clearing_prftbe_is_refused() {
        let mut b = bench();
        let refusal = refused(
            "clearing FLASH_ACR PRFTBE, as the prefetch buffer must be kept on (ES0261 rev 5 \
             section 2.1.2)",
        );
        assert_eq!(b.write(ACR, 0x20), refusal);
        assert_eq!(b.read(ACR, Size::Word), Ok(0x30));
    }

    /// RM0316 rev 10 section 4.5.1: PRFTBS is read-only, the status of the
    /// prefetch buffer, so a write that leaves it clear changes nothing.
    #[test]
    fn prftbs_reads_as_the_prefetch_buffer_is() {
        let mut b = bench();
        b.write(ACR, 0x11).unwrap();
        assert_eq!(b.read(ACR, Size::Word), Ok(0x31));
    }

    /// The half-cycle access, reserved bits and the registers without a model
    /// are refused. RM0316 rev 10 section 4.5.1: "Bits 31:6 Reserved, must be
    /// kept at reset value". Section 4.5.4: FLASH_SR at 0x0C.
    #[test]
    fn unmodelled_writes_are_refused() {
        let mut b = bench();
        assert_eq!(b.write(ACR, 0x38), refused("the flash half-cycle access (FLASH_ACR HLFCYA)"));
        assert_eq!(b.write(ACR, 0x70), refused("setting a reserved bit of FLASH_ACR"));
        assert_eq!(b.write(0x04, 0x4567_0123), no_model("KEYR", 0x04));
        assert_eq!(b.read(0x0C, Size::Word), no_model("SR", 0x0C));
        assert_eq!(b.read(ACR, Size::Word), Ok(0x30));
    }

    /// RM0316 rev 10 section 4.5.1: FLASH_ACR's reset value holds for every
    /// reset.
    #[test]
    fn a_reset_puts_acr_back() {
        let mut b = bench();
        b.write(ACR, 0x31).unwrap();
        let mut effects = vec![];
        let mut cx = BusCx::new(1, b.sim.nets(), &b.clock, &mut effects);
        b.flash.reset(Reset::External, &mut cx).unwrap();
        assert_eq!(b.read(ACR, Size::Word), Ok(0x30));
    }
}
