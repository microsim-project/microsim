//! The power controller of the STM32F3: RM0316 rev 10 chapter 7.
//!
//! PWR_CR's DBP lifts the write protection of the RTC domain (section 7.4.1):
//! see [`Shared::dbp`]. PDDS and LPDS select what deep sleep enters, and are
//! kept, but Stop and Standby are not modelled: RCC refuses them (see
//! [`crate::rcc::f3`]). As the chip never enters Standby and has no wake-up
//! pin, PWR_CSR's SBF and WUF read 0, and CSBF and CWUF have nothing to clear.
//! PLS is kept, as it does nothing while the PVD is off.
//!
//! PWR_CSR's PVDO reads 0, as it does while the PVD is off (section 7.4.2).
//! VREFINTRDYF is "set when VREFINT is ready", and reads 1. Section 7.4.2 gives
//! the register the reset value 0, but a revision Y STM32F303RET6 on a
//! NUCLEO-F303RE reads 0x0000_0008, also when the debugger reads it straight
//! out of reset.
//!
//! Every reset and RCC's PWRRST put the registers back to 0. Section 7.4.1
//! has PWR_CR "reset by wake-up from Standby mode", which a system reset is
//! too (section 9.1.2), and section 7.4.2 the EWUPx bits "reset by a system
//! Reset".
//!
//! Not modelled, and a fault: the PVD (PVDE), the wake-up pins (EWUPx), byte
//! accesses, which section 7.4 rules out ("accessed by half-words (16-bit) or
//! words (32-bit)"), and accesses with the clock disabled in RCC.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const CR: u32 = 0x00;
const CSR: u32 = 0x04;

const LPDS: u32 = 1 << 0;
const PDDS: u32 = 1 << 1;
const CWUF: u32 = 1 << 2;
const CSBF: u32 = 1 << 3;
const PVDE: u32 = 1 << 4;
const PLS: u32 = 0b111 << 5;
const DBP: u32 = 1 << 8;

/// PWR_CSR's EWUP1, EWUP2 and EWUP3.
const EWUP: u32 = 0b111 << 8;
/// PWR_CSR's flags, which are read-only: VREFINTRDYF, PVDO, SBF and WUF.
const CSR_FLAGS: u32 = 0b1111;
/// PWR_CSR's VREFINTRDYF.
const VREFINTRDYF: u32 = 1 << 3;

/// The registers the model implements, with the reset values of RM0316 rev 10
/// sections 7.4.1 and 7.4.2, but VREFINTRDYF set.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(0) },
    ModelledRegister { name: "CSR", offset: CSR, reset: Some(VREFINTRDYF) },
];

/// The power controller of the STM32F3, without its low-power modes.
pub struct Pwr {
    base: u32,
    names: Names,
    gate: Gate,
    cr: u32,
}

pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let pwr = Pwr::new(description, cx.gate(&description.name));
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, pwr);
}

/// PWR refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Pwr {
    fn new(description: &PeripheralDescription, gate: Gate) -> Self {
        Pwr { base: description.base, names: Names::new(description), gate, cr: 0 }
    }

    /// The offset of the register an access at `addr` reaches, if PWR takes
    /// it.
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_APB1ENR");
        }
        let offset = addr - self.base;
        if offset & !3 != CR && offset & !3 != CSR {
            return Err(self.names.no_model(offset));
        }
        if size == Size::Byte {
            return refused("a byte access to PWR (RM0316 rev 10 section 7.4)");
        }
        Ok(offset)
    }

    /// Take a new PWR_CR. CSBF and CWUF read 0, and have no flag to clear.
    fn write_cr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(DBP | PLS | PVDE | CSBF | CWUF | PDDS | LPDS) != 0 {
            return refused("setting a reserved bit of PWR_CR");
        }
        if value & PVDE != 0 {
            return refused("the programmable voltage detector (PWR_CR PVDE)");
        }
        cx.shared_mut::<Shared>().dbp = value & DBP != 0;
        self.cr = value & !(CSBF | CWUF);
        Ok(())
    }

    /// Take a new PWR_CSR, whose flags are read-only.
    fn write_csr(value: u32) -> Result<(), PeripheralFault> {
        if value & !(EWUP | CSR_FLAGS) != 0 {
            return refused("setting a reserved bit of PWR_CSR");
        }
        if value & EWUP != 0 {
            return refused("a wake-up pin (PWR_CSR EWUPx)");
        }
        Ok(())
    }

    fn register(&self, offset: u32) -> u32 {
        if offset & !3 == CR { self.cr } else { VREFINTRDYF }
    }
}

/// PWR_CR and PWR_CSR take half-word and word accesses.
impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        let (mask, shift) = crate::rcc::lanes(offset, size);
        Ok((self.register(offset) & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        let (mask, shift) = crate::rcc::lanes(offset, size);
        let value = (self.register(offset) & !mask) | (value << shift & mask);
        if offset & !3 == CR { self.write_cr(value, cx) } else { Pwr::write_csr(value) }
    }
}

/// Nothing here changes over time.
impl Peripheral for Pwr {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Every reset clears PWR_CR. The chip clears DBP, which is shared.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr = 0;
        Ok(())
    }

    /// RCC's PWRRST clears PWR_CR, and DBP with it.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr = 0;
        cx.shared_mut::<Shared>().dbp = false;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::stm32f303::device;

    struct Bench {
        sim: Sim,
        clock: Clock,
        pwr: Pwr,
        shared: Shared,
    }

    fn bench() -> Bench {
        let pwr = Pwr::new(device().peripheral("PWR").unwrap(), Gate::ALWAYS_ON);
        let shared = Shared::new(8_000_000, crate::Family::F3, crate::lsi::TEST);
        Bench { sim: Sim::new(), clock: Clock::new(8_000_000), pwr, shared }
    }

    impl Bench {
        fn read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.pwr.read(0x4000_7000 + offset, size, &mut cx)
        }

        fn write(&mut self, offset: u32, size: Size, value: u32) -> Result<(), PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.pwr.write(0x4000_7000 + offset, size, value, &mut cx)
        }
    }

    /// RM0316 rev 10 sections 7.4.1 and 7.4.2: both registers reset to 0, but
    /// VREFINTRDYF, "set when VREFINT is ready". A revision Y STM32F303RET6 on
    /// a NUCLEO-F303RE reads PWR_CSR as 0x0000_0008, also straight out of
    /// reset.
    #[test]
    fn the_registers_start_at_0_with_vrefint_ready() {
        let mut b = bench();
        assert_eq!(b.read(CR, Size::Word), Ok(0));
        assert_eq!(b.read(CSR, Size::Word), Ok(VREFINTRDYF));
        assert!(!b.shared.dbp);
    }

    /// RM0316 rev 10 section 7.4.1: DBP "must be set to enable write access"
    /// to the RTC domain.
    #[test]
    fn dbp_lifts_the_rtc_domain_write_protection() {
        let mut b = bench();
        b.write(CR, Size::Word, DBP).unwrap();
        assert_eq!((b.read(CR, Size::Word), b.shared.dbp), (Ok(0x100), true));
        b.write(CR, Size::Word, 0).unwrap();
        assert!(!b.shared.dbp);
    }

    /// RM0316 rev 10 section 7.4: "accessed by half-words (16-bit) or words
    /// (32-bit)". DBP is in the low half-word of PWR_CR.
    #[test]
    fn pwr_takes_half_word_and_word_accesses() {
        let mut b = bench();
        b.write(CR, Size::Half, DBP).unwrap();
        assert!(b.shared.dbp);
        assert_eq!(b.read(CR + 2, Size::Half), Ok(0));
        let what = "a byte access to PWR (RM0316 rev 10 section 7.4)";
        assert_eq!(b.read(CR + 1, Size::Byte), refused(what));
        assert_eq!(b.write(CR + 1, Size::Byte, 1), refused(what));
    }

    /// RM0316 rev 10 section 7.4.1: PLS, PDDS and LPDS are read/write, and
    /// CSBF and CWUF are "always read as 0".
    #[test]
    fn cr_keeps_its_fields_and_reads_the_clear_bits_as_0() {
        let mut b = bench();
        b.write(CR, Size::Word, PLS | CSBF | CWUF | PDDS | LPDS).unwrap();
        assert_eq!(b.read(CR, Size::Word), Ok(0xE3));
    }

    /// RM0316 rev 10 section 7.4.2: the flags of PWR_CSR are read-only, so a
    /// write of them changes nothing.
    #[test]
    fn the_flags_of_csr_are_read_only() {
        let mut b = bench();
        b.write(CSR, Size::Word, 0xF).unwrap();
        assert_eq!(b.read(CSR, Size::Word), Ok(VREFINTRDYF));
    }

    /// The PVD, the wake-up pins, reserved bits and the registers PWR does not
    /// have are refused. RM0316 rev 10 section 7.4.1: "Bits 31:9 Reserved",
    /// and section 7.4.2: "Bits 31:11 Reserved".
    #[test]
    fn unmodelled_writes_are_refused() {
        let mut b = bench();
        let pvd = refused("the programmable voltage detector (PWR_CR PVDE)");
        assert_eq!(b.write(CR, Size::Word, PVDE), pvd);
        assert_eq!(b.write(CR, Size::Word, 1 << 9), refused("setting a reserved bit of PWR_CR"));
        assert_eq!(b.write(CSR, Size::Word, 1 << 8), refused("a wake-up pin (PWR_CSR EWUPx)"));
        let reserved = refused("setting a reserved bit of PWR_CSR");
        assert_eq!(b.write(CSR, Size::Word, 1 << 4), reserved);
        let past = Err(PeripheralFault::NoModel { register: None, offset: 0x08 });
        assert_eq!(b.read(0x08, Size::Word), past, "table 22: PWR has two registers");
        assert_eq!(b.read(CR, Size::Word), Ok(0));
    }

    /// RM0316 rev 10 section 7.4.1: PWR_CR resets to 0, and DBP with it.
    #[test]
    fn pwrrst_clears_cr_and_dbp() {
        let mut b = bench();
        b.write(CR, Size::Word, DBP | LPDS).unwrap();
        let mut effects = vec![];
        let mut cx = BusCx::new(1, b.sim.nets(), &b.clock, &mut effects).with_shared(&mut b.shared);
        b.pwr.reset_alone(&mut cx).unwrap();
        assert_eq!((b.read(CR, Size::Word), b.shared.dbp), (Ok(0), false));
    }
}
