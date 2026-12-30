//! The power controller of the STM32F4: RM0383 rev 4 chapter 5.
//!
//! PWR_CR's VOS selects the regulator's voltage scale, which limits HCLK to 64,
//! 84 or 100 MHz (section 5.4.1). It "can be modified only when the PLL is
//! OFF", and is "active only when the PLL is ON": RCC checks HCLK against it
//! (see [`crate::rcc::f4`]). PWR_CSR's VOSRDY says that the scale is ready.
//! When it rises, the manual does not say. On an STM32F411RET6 it does 20.8 µs
//! after RCC_CR's PLLON is set, whatever the VCO's frequency is and even if the
//! PLL cannot lock, and it reads 0 while the PLL is off.
//!
//! DBP lifts the write protection of the backup domain: see [`Shared::dbp`].
//! PDDS, LPDS, FPDS, LPLVDS and MRLVDS select what deep sleep does, and are
//! kept, but Stop and Standby are not modelled: RCC refuses them. As the chip
//! never enters Standby and has no wake-up pin, PWR_CSR's SBF and WUF read 0,
//! and CSBF and CWUF have nothing to clear. PLS is kept, as it does nothing
//! while the PVD is off.
//!
//! Every reset and RCC's PWRRST put the registers back.
//!
//! Not modelled, and a fault: the PVD (PVDE), ADCDC1, stopping the flash
//! (FMSSR, FISSR), the wake-up pin (EWUP), the backup regulator (BRE) and
//! accesses with the clock disabled in RCC.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;

use crate::gate::Gate;
use crate::rcc::lanes;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const CR: u32 = 0x00;
const CSR: u32 = 0x04;

// PWR_CR, section 5.4.1.
const LPDS: u32 = 1 << 0;
const PDDS: u32 = 1 << 1;
const CWUF: u32 = 1 << 2;
const CSBF: u32 = 1 << 3;
const PVDE: u32 = 1 << 4;
const PLS: u32 = 0b111 << 5;
const DBP: u32 = 1 << 8;
const FPDS: u32 = 1 << 9;
const LPLVDS: u32 = 1 << 10;
const MRLVDS: u32 = 1 << 11;
const ADCDC1: u32 = 1 << 13;
const VOS: u32 = 0b11 << 14;
const FMSSR: u32 = 1 << 20;
const FISSR: u32 = 1 << 21;
/// The bits that PWR_CR keeps.
const CR_KEPT: u32 = LPDS | PDDS | PLS | DBP | FPDS | LPLVDS | MRLVDS | VOS;
/// PWR_CR after reset: scale 2.
const CR_RESET: u32 = 0b10 << 14;
/// VOS for scale 3.
const VOS_SCALE_3: u32 = 0b01 << 14;

// PWR_CSR, section 5.4.2.
const WUF: u32 = 1 << 0;
const SBF: u32 = 1 << 1;
const PVDO: u32 = 1 << 2;
const BRR: u32 = 1 << 3;
const EWUP: u32 = 1 << 8;
const BRE: u32 = 1 << 9;
const VOSRDY: u32 = 1 << 14;
/// PWR_CSR's flags, which are read-only.
const CSR_FLAGS: u32 = WUF | SBF | PVDO | BRR | VOSRDY;

/// The registers the model implements, with the reset values of RM0383 rev 4
/// sections 5.4.1 and 5.4.2.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(CR_RESET) },
    ModelledRegister { name: "CSR", offset: CSR, reset: Some(0) },
];

/// The time from PLLON to VOSRDY, as measured on an STM32F411RET6: 333 cycles
/// of the 16 MHz HSI.
const VOS_READY: Time = Time::from_ns(20_800);

/// The fault of a new voltage scale while the PLL is on.
const PLL_ON: &str = "a change of PWR_CR's VOS while the PLL is on (RM0383 rev 4 section 5.4.1)";

/// The power controller of the STM32F4, without its low-power modes.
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

/// The voltage scale that `cr` selects, from 1. Its VOS is not 00.
fn scale(cr: u32) -> u32 {
    4 - ((cr & VOS) >> 14)
}

impl Pwr {
    fn new(description: &PeripheralDescription, gate: Gate) -> Self {
        Pwr { base: description.base, names: Names::new(description), gate, cr: CR_RESET }
    }

    /// The offset of the register an access at `addr` reaches, if PWR takes
    /// it.
    fn check(&self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_APB1ENR");
        }
        let offset = addr - self.base;
        if offset & !3 != CR && offset & !3 != CSR {
            return Err(self.names.no_model(offset));
        }
        Ok(offset & !3)
    }

    /// Take a new PWR_CR. CSBF and CWUF read 0, and have no flag to clear.
    ///
    /// Section 5.4.1 has VOS 00 as "Reserved (Scale 3 mode selected)". An
    /// STM32F411RET6 reads 01 after it.
    fn cr_write(&mut self, mut value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CR_KEPT | CSBF | CWUF | PVDE | ADCDC1 | FMSSR | FISSR) != 0 {
            return refused("setting a reserved bit of PWR_CR");
        }
        if value & PVDE != 0 {
            return refused("the programmable voltage detector (PWR_CR PVDE)");
        }
        if value & ADCDC1 != 0 {
            return refused("the ADC's noise setting (PWR_CR ADCDC1)");
        }
        if value & (FMSSR | FISSR) != 0 {
            return refused("stopping the flash while the system runs (PWR_CR FMSSR or FISSR)");
        }
        if value & VOS == 0 {
            value |= VOS_SCALE_3;
        }
        let scale = scale(value);
        let shared = cx.shared_mut::<Shared>();
        if scale != shared.voltage_scale && shared.pll_since.is_some() {
            return refused(PLL_ON);
        }
        (shared.voltage_scale, shared.dbp) = (scale, value & DBP != 0);
        self.cr = value & CR_KEPT;
        Ok(())
    }

    /// Take a new PWR_CSR, whose flags are read-only.
    fn csr_write(value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & !(EWUP | BRE | CSR_FLAGS) != 0 {
            return refused("setting a reserved bit of PWR_CSR");
        }
        if value & EWUP != 0 {
            return refused("the wake-up pin (PWR_CSR EWUP)");
        }
        // "The DBP bit of the PWR_CR register must be set before BRE can be
        // written."
        if value & BRE != 0 && cx.shared::<Shared>().dbp {
            return refused("the backup regulator (PWR_CSR BRE)");
        }
        Ok(())
    }

    fn csr(cx: &BusCx) -> u32 {
        let now = cx.clock.time_of_edge(cx.cycle);
        let ready = cx.shared::<Shared>().pll_since.is_some_and(|since| now >= since + VOS_READY);
        if ready { VOSRDY } else { 0 }
    }
}

/// PWR takes words, half-words and bytes, of which section 5.4 says nothing: on
/// an STM32F411RET6, a narrow write to PWR_CR changes only its own bytes.
// TODO: measure on hardware the "additional APB cycles" of a read of PWR_CSR
// (section 5.4.2). The model has none.
impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = if self.check(addr, cx)? == CR { self.cr } else { Pwr::csr(cx) };
        let (mask, shift) = lanes(addr - self.base, size);
        Ok((value & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check(addr, cx)?;
        let (mask, shift) = lanes(addr - self.base, size);
        let value = value << shift & mask;
        match offset {
            // A narrow write keeps the other bytes.
            CR => self.cr_write(self.cr & !mask | value, cx),
            _ => Pwr::csr_write(value, cx),
        }
    }
}

/// Nothing here changes over time.
impl Peripheral for Pwr {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Every reset puts PWR_CR back. The chip puts back what is shared.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr = CR_RESET;
        Ok(())
    }

    /// RCC's PWRRST puts PWR_CR back, and DBP and the voltage scale with it.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr_write(CR_RESET, cx)
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim, Time};

    use super::*;
    use crate::stm32f411::device;

    struct Bench {
        sim: Sim,
        clock: Clock,
        pwr: Pwr,
        shared: Shared,
        cycle: u64,
    }

    fn bench() -> Bench {
        let pwr = Pwr::new(device().peripheral("PWR").unwrap(), Gate::ALWAYS_ON);
        let shared = Shared::new(16_000_000, crate::Family::F4, crate::lsi::TEST);
        Bench { sim: Sim::new(), clock: Clock::new(16_000_000), pwr, shared, cycle: 16 }
    }

    impl Bench {
        /// Have PWR do `what` at the bench's cycle.
        fn with<T>(&mut self, what: impl FnOnce(&mut Pwr, &mut BusCx) -> T) -> T {
            let mut effects = vec![];
            let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            what(&mut self.pwr, &mut cx)
        }

        fn read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
            self.with(|pwr, cx| pwr.read(0x4000_7000 + offset, Size::Word, cx))
        }

        fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
            self.with(|pwr, cx| pwr.write(0x4000_7000 + offset, Size::Word, value, cx))
        }
    }

    /// RM0383 rev 4 sections 5.4.1 and 5.4.2: PWR_CR resets to 0x0000_8000,
    /// scale 2, and PWR_CSR to 0.
    #[test]
    fn the_registers_start_in_voltage_scale_2() {
        let mut b = bench();
        assert_eq!((b.read(CR), b.read(CSR)), (Ok(0x8000), Ok(0)));
        assert_eq!((b.shared.voltage_scale, b.shared.dbp), (2, false));
    }

    /// RM0383 rev 4 section 5.4.1: VOS 01 is scale 3, 10 scale 2 and 11 scale
    /// 1. 00 is reserved, and reads as 01 on an STM32F411RET6.
    #[test]
    fn vos_selects_the_voltage_scale() {
        let mut b = bench();
        for (vos, scale) in [(0b01, 3), (0b10, 2), (0b11, 1)] {
            b.write(CR, vos << 14).unwrap();
            assert_eq!((b.read(CR), b.shared.voltage_scale), (Ok(vos << 14), scale));
        }
        b.write(CR, 0).unwrap();
        assert_eq!((b.read(CR), b.shared.voltage_scale), (Ok(0b01 << 14), 3));
    }

    /// RM0383 rev 4 section 5.4.1: VOS "can be modified only when the PLL is
    /// OFF". The other bits may change.
    #[test]
    fn vos_stays_while_the_pll_is_on() {
        let mut b = bench();
        b.shared.pll_since = Some(Time::from_us(1));
        assert_eq!(b.write(CR, 0b11 << 14), refused(PLL_ON));
        assert_eq!(b.write(CR, 0b10 << 14 | DBP), Ok(()));
        assert_eq!(b.read(CR), Ok(0x8100));
    }

    /// RM0383 rev 4 section 5.4.1: a new scale "is active only when the PLL is
    /// ON". Section 5.4.2 has VOSRDY as "Regulator voltage scaling output
    /// selection ready bit", and does not say when it rises. On an
    /// STM32F411RET6 it does 333 cycles of 16 MHz after PLLON, with the VCO at
    /// 192 or 432 MHz.
    #[test]
    fn vosrdy_rises_20_8_us_after_pllon() {
        let mut b = bench();
        assert_eq!(b.read(CSR), Ok(0));
        b.shared.pll_since = Some(Time::ZERO);
        b.cycle = 332;
        assert_eq!(b.read(CSR), Ok(0));
        b.cycle = 333;
        assert_eq!(b.read(CSR), Ok(VOSRDY));
        b.shared.pll_since = None;
        assert_eq!(b.read(CSR), Ok(0));
    }

    /// RM0383 rev 4 section 5.4.1: DBP "must be set to enable write access" to
    /// the backup domain.
    #[test]
    fn dbp_lifts_the_backup_domain_write_protection() {
        let mut b = bench();
        b.write(CR, CR_RESET | DBP).unwrap();
        assert!(b.shared.dbp);
        b.write(CR, CR_RESET).unwrap();
        assert!(!b.shared.dbp);
    }

    /// RM0383 rev 4 section 5.4.1: the bits for Stop and Standby mode and PLS
    /// are read/write. CSBF and CWUF are "always read as 0".
    #[test]
    fn cr_keeps_its_fields_and_reads_the_clear_bits_as_0() {
        let mut b = bench();
        b.write(CR, 0x8000 | MRLVDS | LPLVDS | FPDS | PLS | CSBF | CWUF | PDDS | LPDS).unwrap();
        assert_eq!(b.read(CR), Ok(0x8EE3));
    }

    /// RM0383 rev 4 section 5.4.2: the flags of PWR_CSR are read-only, and BRE
    /// is written only while DBP is set.
    #[test]
    fn the_flags_of_csr_and_bre_without_dbp_ignore_a_write() {
        let mut b = bench();
        b.write(CSR, CSR_FLAGS | BRE).unwrap();
        assert_eq!(b.read(CSR), Ok(0));
        b.write(CR, CR_RESET | DBP).unwrap();
        assert_eq!(b.write(CSR, BRE), refused("the backup regulator (PWR_CSR BRE)"));
    }

    /// What the model leaves out is a fault, as are reserved bits: RM0383 rev 4
    /// sections 5.4.1 and 5.4.2.
    #[test]
    fn unmodelled_writes_are_refused() {
        let mut b = bench();
        let flash = "stopping the flash while the system runs (PWR_CR FMSSR or FISSR)";
        for (offset, value, what) in [
            (CR, PVDE, "the programmable voltage detector (PWR_CR PVDE)"),
            (CR, ADCDC1, "the ADC's noise setting (PWR_CR ADCDC1)"),
            (CR, FMSSR, flash),
            (CR, FISSR, flash),
            (CR, 1 << 12, "setting a reserved bit of PWR_CR"),
            (CR, 1 << 16, "setting a reserved bit of PWR_CR"),
            (CSR, EWUP, "the wake-up pin (PWR_CSR EWUP)"),
            (CSR, 1 << 4, "setting a reserved bit of PWR_CSR"),
        ] {
            assert_eq!(b.write(offset, value), refused(what), "{value:#x}");
        }
        let past = Err(PeripheralFault::NoModel { register: None, offset: 0x08 });
        assert_eq!(b.read(0x08), past, "table 20: PWR has two registers");
    }

    /// RM0383 rev 4 section 5.4 does not say which accesses PWR takes besides
    /// words. On an STM32F411RET6 a half-word and a byte written to PWR_CR
    /// change only their own bits.
    #[test]
    fn pwr_takes_half_words_and_bytes() {
        let mut b = bench();
        b.with(|pwr, cx| pwr.write(0x4000_7000, Size::Half, 0xC001, cx)).unwrap();
        assert_eq!(b.read(CR), Ok(0xC001));
        b.with(|pwr, cx| pwr.write(0x4000_7001, Size::Byte, 0x41, cx)).unwrap();
        assert_eq!(b.read(CR), Ok(0x4101));
        assert_eq!((b.shared.voltage_scale, b.shared.dbp), (3, true));
        assert_eq!(b.with(|pwr, cx| pwr.read(0x4000_7001, Size::Byte, cx)), Ok(0x41));
        assert_eq!(b.with(|pwr, cx| pwr.read(0x4000_7000, Size::Half, cx)), Ok(0x4101));
    }

    /// RM0383 rev 4 section 6.3.7: PWRRST resets the power interface, and with
    /// it DBP and VOS, which stays while the PLL is on.
    #[test]
    fn pwrrst_puts_cr_dbp_and_the_voltage_scale_back() {
        let mut b = bench();
        b.write(CR, 0b11 << 14 | DBP).unwrap();
        b.with(Pwr::reset_alone).unwrap();
        assert_eq!((b.read(CR), b.shared.voltage_scale, b.shared.dbp), (Ok(0x8000), 2, false));
        b.write(CR, 0b11 << 14).unwrap();
        b.shared.pll_since = Some(Time::ZERO);
        assert_eq!(b.with(Pwr::reset_alone), refused(PLL_ON));
    }
}
