//! The power controller, PWR, as on the STM32C031: RM0490 rev 6 chapter 5.
//!
//! PWR selects the low-power mode that deep sleep enters, the wake-up pins
//! that end Standby and Shutdown, and the pulls that hold the pins there.
//! Standby and Shutdown are not modelled, so the internal wake-up line
//! (EIWUL), the wake-up pins' polarities in PWR_CR4, and the pulls of
//! PWR_PUCRx and PWR_PDCRx while APC is clear are kept, and change nothing.
//! The backup registers PWR_BKPxR keep what is written to them.
//!
//! Deep sleep with LPMS at 0 is Stop mode, which "stops all the clocks in
//! the VCORE domain" (section 6.3). HCLK and PCLK stop, and with them the
//! core, SysTick and the peripherals of [`stops`], which hold where they
//! were. The LSI and the LSE run on as they are enabled, and so do the IWDG
//! and the RTC on them. The pins keep their levels. RCC makes HSISYS the
//! system clock (see [`crate::rcc`]).
//!
//! An interrupt from an EXTI line wakes the chip: of a pin, or the RTC's
//! alarm through line 19 (tables 28 and 29). HCLK runs again, and the core
//! with it, [`WAKE_UP_FLASH_ON`] or [`WAKE_UP_FLASH_OFF`] after that, as
//! FPD_STOP left the flash memory on or powered it down.
// TODO: measure on hardware: the wake-up time at another HCLK than 12 MHz,
// the only one DS13867 rev 4 table 36 has (the model: the same time); when
// HCLK reaches the peripherals as the chip wakes (the model: as the core
// runs); and how the edges of PCLK fall after it.
//!
//! The model does not tell where the code that runs next is. DS13867 rev 4
//! table 36 gives code in the SRAM a wake-up time of its own, 2.5 µs, and
//! the model takes the flash memory's for it too.
//!
//! A peripheral that Stop mode would leave in a state the model does not
//! have refuses it, by its own name: an EXTI line or the RTC's alarm that
//! is pending already, with which "the low-power mode entry is aborted"
//! (section 5.3), an alarm whose EXTI line is masked, an I2C or a USART
//! receiver that is on, a timer that captures or has a break input, and
//! DBG_STOP, which keeps HCLK running.
//!
//! The status flags read as after power-on. SBF is set only by Standby, and
//! the wake-up flags only for the wake-up pins and the internal wake-up line,
//! the first of which the model refuses, and the second of which matters in
//! Standby and Shutdown. PWR_SR2's FLASH_RDY reads 1, as the flash memory is
//! powered down only in Stop mode, when nothing reads it. Section 5.4.6 gives
//! the register the reset value 0, whose FLASH_RDY would mean "Flash memory in
//! power-down".
// TODO: measure on hardware: PWR_SR2 after reset.
//!
//! Every reset puts the registers back. Section 6.1.2: "System reset sets
//! all registers to their reset values" but RCC_CSR2's flags and the RTC
//! domain. Only SBF survives one (section 5.4.5), and it is never set.
//!
//! Not modelled, and a fault: Standby and Shutdown mode, byte accesses, which
//! section 5.4 rules out ("accessed by half-words (16-bit) or words (32-bit)"),
//! and accesses with the clock disabled in RCC. So are the reserved values of
//! LPMS, the flash power-down in Sleep (FPD_SLP), which the core enters and
//! whose wake-up the model does not delay, and the wake-up pins (EWUPx in
//! PWR_CR3): table 28 aborts Standby on a wake-up flag already set, so the
//! flags can rise while the chip runs, and the model does not raise them. So is
//! APC with a pull set, as sections 5.4.8 to 5.4.17 do not say whether the
//! pulls act outside Standby and Shutdown.
//!
//! Sections 5.4.3 to 5.4.18 give accesses to most registers extra APB
//! cycles, which [`extra_apb_cycles`] says. The DMA takes them. The core's
//! accesses to peripherals take no bus time (see `docs/peripherals.md`).

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::Time;

use crate::gate::Gate;
use crate::rcc::lanes;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR3: u32 = 0x08;
    pub const CR4: u32 = 0x0C;
    pub const SR1: u32 = 0x10;
    pub const SR2: u32 = 0x14;
    pub const SCR: u32 = 0x18;
    pub const PUCRA: u32 = 0x20;
    pub const PDCRA: u32 = 0x24;
    pub const PUCRB: u32 = 0x28;
    pub const PDCRB: u32 = 0x2C;
    pub const PUCRC: u32 = 0x30;
    pub const PDCRC: u32 = 0x34;
    pub const PUCRD: u32 = 0x38;
    pub const PDCRD: u32 = 0x3C;
    pub const PUCRF: u32 = 0x48;
    pub const PDCRF: u32 = 0x4C;
    pub const BKP0R: u32 = 0x70;
    pub const BKP3R: u32 = 0x7C;
}

// PWR_CR1, section 5.4.1.
pub const LPMS: u32 = 0b111;
pub const LPMS_STOP: u32 = 0b000;
pub const LPMS_STANDBY: u32 = 0b011;
pub const LPMS_SHUTDOWN: u32 = 0b100;
pub const FPD_STOP: u32 = 1 << 3;
pub const FPD_SLP: u32 = 1 << 5;
/// PWR_CR1 after reset: FPD_STOP, and the reserved bit 9.
pub const CR1_RESET: u32 = 0x0000_0208;

// PWR_CR3, section 5.4.3. EWUP1 is bit 0, up to EWUP6 at bit 5.
pub const APC: u32 = 1 << 10;
pub const EIWUL: u32 = 1 << 15;
pub const CR3_RESET: u32 = EIWUL;

// PWR_SR2, section 5.4.6.
pub const FLASH_RDY: u32 = 1 << 7;

// PWR_SCR, section 5.4.7. CWUF1 is bit 0, up to CWUF6 at bit 5.
pub const CSBF: u32 = 1 << 8;

/// How long the chip takes to wake from Stop mode with FPD_STOP clear.
///
/// DS13867 rev 4 table 36, tWULPSTOP: typically 2.7 µs and at most 3.1 µs,
/// "the latency between the event and the execution of the first user
/// instruction", with HCLK at 12 MHz.
pub const WAKE_UP_FLASH_ON: Time = Time::from_ns(2_700);

/// How long the chip takes to wake from Stop mode with FPD_STOP set.
///
/// DS13867 rev 4 table 36, tWULPSTOP: typically 5.9 µs and at most 6.4 µs.
pub const WAKE_UP_FLASH_OFF: Time = Time::from_ns(5_900);

/// Whether a peripheral of `kind` runs on HCLK or PCLK alone, so that Stop
/// mode freezes it.
///
/// The others stay on the chip's clock, which goes on in Stop mode as a
/// measure of time. The IWDG and the RTC count the LSI or the LSE, EXTI and
/// the ports see the pins, and RCC and PWR stop and start the clocks. CRC,
/// SYSCFG, DBG and FLASH do nothing by themselves.
pub fn stops(kind: &str) -> bool {
    kind.starts_with("tim") || matches!(kind, "usart" | "spi" | "i2c" | "dma" | "dmamux" | "wwdg")
}

/// The bits of PWR_BKPxR, section 5.4.18.
pub const BKP: u32 = 0xFFFF;

/// The APB clock cycles that an access to the register at `offset`, a
/// write if `write`, takes beyond a standard APB access.
///
/// Sections 5.4.1 to 5.4.18: none for PWR_CR1 and PWR_SR2, two for PWR_SR1,
/// three for PWR_SCR, and "three (writing) or two (reading)" for the others.
pub fn extra_apb_cycles(offset: u32, write: bool) -> u64 {
    match offset & !3 {
        reg::CR1 | reg::SR2 => 0,
        reg::SR1 => 2,
        reg::SCR => 3,
        _ if write => 3,
        _ => 2,
    }
}

/// The wake-up pins of the STM32C031, by bit of EWUPx, WPx, WUFx and CWUFx:
/// WKUP1 to WKUP4 and WKUP6. Sections 5.4.3 to 5.4.7 give WKUP5 to the
/// STM32C071 only, and DS13867 rev 4 table 12 has no WKUP5.
pub const WKUP: u32 = 0b10_1111;

/// The pull bits of the STM32C031's ports, by port, as the notes of
/// sections 5.4.8 to 5.4.17 give them.
///
/// Not settled: section 5.4.16 gives port F "only PU2 to PU0", but DS13867
/// rev 4 table 12 has a pad PF3 on the 48-pin packages. The model refuses
/// PF3's bits.
pub const PULLS: [(char, u32, u32); 5] = [
    ('A', reg::PUCRA, 0xFFFF),
    ('B', reg::PUCRB, 0xFFFF),
    // PC15 to PC13, PC7 and PC6.
    ('C', reg::PUCRC, 0b1110_0000_1100_0000),
    ('D', reg::PUCRD, 0b1111),
    ('F', reg::PUCRF, 0b111),
];

/// The registers of PWR.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(CR3_RESET) },
    ModelledRegister { name: "CR4", offset: reg::CR4, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(FLASH_RDY) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
    ModelledRegister { name: "PUCRA", offset: reg::PUCRA, reset: Some(0) },
    ModelledRegister { name: "PDCRA", offset: reg::PDCRA, reset: Some(0) },
    ModelledRegister { name: "PUCRB", offset: reg::PUCRB, reset: Some(0) },
    ModelledRegister { name: "PDCRB", offset: reg::PDCRB, reset: Some(0) },
    ModelledRegister { name: "PUCRC", offset: reg::PUCRC, reset: Some(0) },
    ModelledRegister { name: "PDCRC", offset: reg::PDCRC, reset: Some(0) },
    ModelledRegister { name: "PUCRD", offset: reg::PUCRD, reset: Some(0) },
    ModelledRegister { name: "PDCRD", offset: reg::PDCRD, reset: Some(0) },
    ModelledRegister { name: "PUCRF", offset: reg::PUCRF, reset: Some(0) },
    ModelledRegister { name: "PDCRF", offset: reg::PDCRF, reset: Some(0) },
    ModelledRegister { name: "BKP0R", offset: reg::BKP0R, reset: Some(0) },
    ModelledRegister { name: "BKP1R", offset: reg::BKP0R + 4, reset: Some(0) },
    ModelledRegister { name: "BKP2R", offset: reg::BKP0R + 8, reset: Some(0) },
    ModelledRegister { name: "BKP3R", offset: reg::BKP3R, reset: Some(0) },
];

/// Add PWR.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    // The wake-up pins and the pull bits are the STM32C031's.
    assert!(chip.name.starts_with("STM32C031"), "PWR is modelled for the STM32C031 only");
    let pwr = Pwr {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        cr1: CR1_RESET,
        cr3: CR3_RESET,
        cr4: 0,
        pulls: [0; 12],
        bkp: [0; 4],
        waker: None,
        starts: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, pwr);
}

/// PWR's registers.
#[derive(Clone, Debug)]
pub struct Pwr {
    base: u32,
    names: Names,
    gate: Gate,
    cr1: u32,
    cr3: u32,
    cr4: u32,
    /// PWR_PUCRx and PWR_PDCRx, by `(offset - PUCRA) / 4`, with port E's
    /// unused.
    pulls: [u32; 12],
    bkp: [u32; 4],
    waker: Option<Waker>,
    /// The last cycle without HCLK, while the chip wakes from Stop mode.
    starts: Option<u64>,
}

/// The bits of the pull register at `offset`, if the chip has it.
fn pull_bits(offset: u32) -> Option<u32> {
    let pucr = offset & !4;
    PULLS.iter().find(|&&(_, at, _)| at == pucr).map(|&(.., bits)| bits)
}

impl Pwr {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "PWR with its clock disabled in RCC_APBENR1",
            });
        }
        if size == Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "a byte access to PWR" });
        }
        Ok(())
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR3 => self.cr3,
            reg::CR4 => self.cr4,
            // No flag is ever set: see the module's documentation.
            reg::SR1 | reg::SCR => 0,
            reg::SR2 => FLASH_RDY,
            reg::BKP0R..=reg::BKP3R => self.bkp[((offset - reg::BKP0R) / 4) as usize],
            _ if pull_bits(offset).is_some() => self.pulls[((offset - reg::PUCRA) / 4) as usize],
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// Whether a pull is set in any of PWR_PUCRx and PWR_PDCRx.
    fn any_pull(&self) -> bool {
        self.pulls.iter().any(|&pulls| pulls != 0)
    }

    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        const APPLIED: PeripheralFault = PeripheralFault::Unmodelled {
            what: "PWR_CR3's APC with a pull set in PWR_PUCRx or PWR_PDCRx, which the manual \
                   does not say acts outside Standby and Shutdown",
        };
        match offset {
            reg::CR1 => {
                // Bit 9 is reserved, and 1 after reset: "must be kept at
                // reset value".
                let kept = LPMS | FPD_STOP | FPD_SLP;
                if value & !kept != CR1_RESET & !kept {
                    return Err(PeripheralFault::Unmodelled { what: "a reserved bit of PWR_CR1" });
                }
                if matches!(value & LPMS, 0b001 | 0b010) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved value of PWR_CR1's LPMS",
                    });
                }
                if value & FPD_SLP != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "PWR_CR1's FPD_SLP, the flash memory powered down in Sleep mode",
                    });
                }
                self.cr1 = value;
            }
            reg::CR3 => {
                reserved(EIWUL | APC | WKUP, "a reserved bit of PWR_CR3")?;
                if value & WKUP != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a wake-up pin enabled in PWR_CR3, whose flag the model does not set",
                    });
                }
                if value & APC != 0 && self.any_pull() {
                    return Err(APPLIED);
                }
                self.cr3 = value;
            }
            reg::CR4 => {
                reserved(WKUP, "a reserved bit of PWR_CR4")?;
                self.cr4 = value;
            }
            // Read-only.
            reg::SR1 | reg::SR2 => {}
            // The flags it clears are never set.
            reg::SCR => reserved(CSBF | WKUP, "a reserved bit of PWR_SCR")?,
            reg::BKP0R..=reg::BKP3R => {
                reserved(BKP, "a reserved bit of PWR_BKPxR")?;
                self.bkp[((offset - reg::BKP0R) / 4) as usize] = value;
            }
            _ => {
                let Some(bits) = pull_bits(offset) else {
                    return Err(self.names.no_model(offset));
                };
                let what = if offset & 4 == 0 {
                    "a reserved bit of PWR_PUCRx"
                } else {
                    "a reserved bit of PWR_PDCRx"
                };
                reserved(bits, what)?;
                if value != 0 && self.cr3 & APC != 0 {
                    return Err(APPLIED);
                }
                self.pulls[((offset - reg::PUCRA) / 4) as usize] = value;
            }
        }
        Ok(())
    }
}

impl Pwr {
    fn read_register(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    /// A half-word write keeps the other half as it reads.
    fn write_lanes(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let register = offset & !3;
        let old = self.register(register)?;
        self.write_register(register, (old & !mask) | (value << shift & mask))
    }
}

impl MemoryMapped for Pwr {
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
        self.write_lanes(addr, size, value, cx)
    }
}

impl Pwr {
    /// Go into the mode that LPMS selects.
    fn enter(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match self.cr1 & LPMS {
            LPMS_STOP => {}
            LPMS_STANDBY => {
                return Err(PeripheralFault::Unmodelled {
                    what: "Standby mode (deep sleep with PWR_CR1's LPMS at 0b011)",
                });
            }
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "Shutdown mode (deep sleep with PWR_CR1's LPMS at 0b1xx)",
                });
            }
        }
        cx.gate(Pwr::stopped(cx), false);
        Ok(())
    }

    /// Wake from Stop mode, on HSISYS, which RCC selected on the way in.
    fn wake(&mut self, cx: &mut BusCx) {
        let time = if self.cr1 & FPD_STOP == 0 { WAKE_UP_FLASH_ON } else { WAKE_UP_FLASH_OFF };
        let hz = u128::from(cx.shared::<Shared>().clocks.hclk());
        let cycles = (u128::from(time.as_ps()) * hz).div_ceil(1_000_000_000_000) as u64;
        cx.halt_core(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
    }

    /// The domain of what Stop mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("a chip with a PWR has the domain")
    }
}

impl Peripheral for Pwr {
    /// HCLK starts again once the chip has woken.
    fn poll(&mut self, cx: &mut BusCx) {
        let Some(cycle) = self.starts else { return };
        if cx.cycle >= cycle {
            self.starts = None;
            cx.gate(Pwr::stopped(cx), true);
        } else if let Some(waker) = &self.waker {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
    }

    fn set_waker(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) => self.enter(cx)?,
            None => self.wake(cx),
        }
        Ok(())
    }

    /// Every reset puts the registers back: RM0490 rev 6 section 6.1.2.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr1 = CR1_RESET;
        self.cr3 = CR3_RESET;
        self.cr4 = 0;
        self.pulls = [0; 12];
        self.bkp = [0; 4];
        self.starts = None;
        Ok(())
    }
}

#[cfg(test)]
mod stop_tests;
#[cfg(test)]
mod tests;
