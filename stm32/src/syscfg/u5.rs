//! The system configuration controller of the STM32U5: RM0456 rev 7 chapter 15.
//!
//! The Fm+ bits of SYSCFG_CFGR1 raise the drive of PB6 to PB9 (section 15.3.2).
//! SYSCFG drives a net for each, which has the GPIO port drive the pin through
//! a stronger output (see [`crate::strength`]).
//!
//! BOOSTEN and ANASWVDD select the supply of the I/O analog switches, which are
//! those of the analog peripherals' inputs. The signals [`BOOSTEN`] and
//! [`ANASWVDD`] tell their models.
//!
//! SYSCFG requests the FPU interrupt while one of FPSCR's flags that
//! SYSCFG_FPUIMR enables is set (section 15.3.3), as a level, as the STM32F3's
//! does on a revision Y STM32F303RET6.
// TODO: measure on hardware that the interrupt is a level here too.
//!
//! SYSCFG_CFGR2's lock bits are set by software and cleared by a system reset
//! (section 15.3.6). A lockup ends the run with a fault in the model, and the
//! flash has no ECC errors, so CLL and ECCL are only kept. SPL makes a double
//! ECC error of an SRAM a break of the timers: see `crate::ramcfg`. PVDL
//! locks the PVD and makes it one too: see `pwr::u5::monitor`.
//!
//! The I/O compensation cells are off after reset (section 15.3.8), so that
//! SYSCFG_CCVR reads 0, and the codes that software gives them are only kept.
//!
//! SYSCFG_OTGHSPHYCR sets up the PHY of the OTG_HS, on the chips that have it:
//! see [`crate::otg::hs`]. The thresholds and the current in
//! SYSCFG_OTGHSPHYTUNER2 are of high speed, and only kept.
//!
//! What stands in front of this model has SYSCFG_SECCFGR, SYSCFG_CSLCKR and
//! SYSCFG_RSSCMDR, and says who reaches the other registers: see
//! `crate::trustzone::aware`.
//!
//! Not modelled, and a fault: accesses narrower than a word, of which chapter
//! 15 says nothing, and accesses with the clock disabled in RCC; enabling a
//! compensation cell; the locks of the MPU and VTOR (SYSCFG_CNSLCKR);
//! SYSCFG_MESR, as the erase of the memories after a power-on is not modelled;
//! and reserved bits.
// TODO: measure on hardware how long a compensation cell takes until RDYx, and
// what SYSCFG_MESR reads after a power-on. RM0456 and DS14216 do not say.

use microsim_arm::fp_flags;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use crate::gate::Gate;
use crate::pwr::u5::monitor::PVD_LOCK;
use crate::strength::{Pads, Strength};
use crate::syscfg::fpu_requests;
use crate::u5::Line;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip, which nothing outside loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

const SECCFGR: u32 = 0x00;
const CFGR1: u32 = 0x04;
const FPUIMR: u32 = 0x08;
const CNSLCKR: u32 = 0x0C;
const CSLCKR: u32 = 0x10;
const CFGR2: u32 = 0x14;
const MESR: u32 = 0x18;
const CCCSR: u32 = 0x1C;
const CCVR: u32 = 0x20;
const CCCR: u32 = 0x24;
const RSSCMDR: u32 = 0x2C;
const OTGHSPHYCR: u32 = 0x74;
const OTGHSPHYTUNER2: u32 = 0x7C;

// SYSCFG_OTGHSPHYCR, section 15.3.12.
pub const PHY_EN: u32 = 1 << 0;
/// What the PHY does in suspend, which shows nowhere.
const PDCTRL: u32 = 1 << 1;
pub const CLKSEL: u32 = 0b1111 << 2;
/// The signal that is high while EN is set.
pub const PHY_ENABLED: &str = "SYSCFG_OTGHSPHY_EN";

// SYSCFG_OTGHSPHYTUNER2, section 15.3.13, whose reserved bits are not all 0.
const TUNER2_RESET: u32 = 0x81CD_06B1;
const TXPREEMPAMPTUNE: u32 = 0b11 << 13;
const SQRXTUNE: u32 = 0b111 << 4;
const COMPDISTUNE: u32 = 0b111;

/// The signals that are high while BOOSTEN and ANASWVDD are set, bits 8 and 9
/// of SYSCFG_CFGR1: section 15.3.2.
pub const BOOSTEN: &str = "SYSCFG_BOOSTEN";
pub const ANASWVDD: &str = "SYSCFG_ANASWVDD";
/// ENDCAP and SRAMCACHED, on the STM32U59x and STM32U5Ax. The latter is for
/// DCACHE2, which those without graphics do not have, and "must be kept at
/// reset value" there.
const ENDCAP: u32 = 0b11 << 24;
const SRAMCACHED: u32 = 1 << 28;
const ANALOG_SWITCHES: u32 = 0b11 << FIRST_SWITCH;
const FIRST_SWITCH: u32 = 8;
/// PB6_FMP to PB9_FMP, section 15.3.2.
const FMP: u32 = 0b1111 << FIRST_FMP;
const FIRST_FMP: u32 = 16;

/// Section 15.3.3. The inexact interrupt is off after reset.
const FPU_IE: u32 = 0b11_1111;
const FPUIMR_RESET: u32 = 0b01_1111;

/// LOCKNSVTOR and LOCKNSMPU, section 15.3.4.
const CORE_LOCKS: u32 = 0b11;

/// CLL, SPL, PVDL and ECCL, section 15.3.6.
const LOCKS: u32 = 0b1111;
const SPL: u32 = 1 << 1;
const PVDL: u32 = 1 << 2;

/// The I/O compensation cells of a chip: sections 15.3.8 and 15.3.10. The
/// STM32U59x and STM32U5Ax have a third, for the pins of the HSPI.
#[derive(Clone, Copy)]
struct Cells {
    /// EN1 and up.
    on: u32,
    /// CS1 and up, which are set after reset.
    codes: u32,
    /// RDY1 and up, which are read-only.
    ready: u32,
    /// What SYSCFG_CCCR has after reset.
    cccr: u32,
}

const TWO_CELLS: Cells = Cells { on: 0b0101, codes: 0b1010, ready: 0b11 << 8, cccr: 0x7878 };
const THREE_CELLS: Cells =
    Cells { on: 0b1_0101, codes: 0b10_1010, ready: 0b111 << 8, cccr: 0x78_7878 };

/// What the Fm+ bits of SYSCFG_CFGR1 make stronger, from bit 16 up.
pub const FAST_MODE_PLUS: &[Strength] = &[
    fast_mode_plus("SYSCFG_PB6_FMP", "PB6"),
    fast_mode_plus("SYSCFG_PB7_FMP", "PB7"),
    fast_mode_plus("SYSCFG_PB8_FMP", "PB8"),
    fast_mode_plus("SYSCFG_PB9_FMP", "PB9"),
];

/// Those, and the pins of an I2C with FMP set in I2C_CR1: section 13.3.20, "An
/// I/O is in Fm+ mode when it is configured as I2C alternate function, with
/// FMP=1 in I2C_CR1 register".
pub const STRENGTHS: &[Strength] = &[
    FAST_MODE_PLUS[0],
    FAST_MODE_PLUS[1],
    FAST_MODE_PLUS[2],
    FAST_MODE_PLUS[3],
    of_i2c("I2C1_FMP", &["I2C1_SCL", "I2C1_SDA"]),
    of_i2c("I2C2_FMP", &["I2C2_SCL", "I2C2_SDA"]),
    of_i2c("I2C3_FMP", &["I2C3_SCL", "I2C3_SDA"]),
    of_i2c("I2C4_FMP", &["I2C4_SCL", "I2C4_SDA"]),
    of_i2c("I2C5_FMP", &["I2C5_SCL", "I2C5_SDA"]),
    of_i2c("I2C6_FMP", &["I2C6_SCL", "I2C6_SDA"]),
];

const FM_PLUS: &[&str] = &["FM_plus"];

const fn fast_mode_plus(signal: &'static str, pad: &'static str) -> Strength {
    Strength { signal, pads: Pads::Named(pad), kinds: FM_PLUS }
}

const fn of_i2c(signal: &'static str, signals: &'static [&'static str]) -> Strength {
    Strength { signal, pads: Pads::Carrying(signals), kinds: FM_PLUS }
}

/// The registers of SYSCFG, with the reset values of section 15.3 that every
/// chip has.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SECCFGR", offset: SECCFGR, reset: Some(0) },
    ModelledRegister { name: "CFGR1", offset: CFGR1, reset: None },
    ModelledRegister { name: "FPUIMR", offset: FPUIMR, reset: Some(FPUIMR_RESET) },
    ModelledRegister { name: "CNSLCKR", offset: CNSLCKR, reset: Some(0) },
    ModelledRegister { name: "CSLCKR", offset: CSLCKR, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: CFGR2, reset: Some(0) },
    ModelledRegister { name: "MESR", offset: MESR, reset: None },
    ModelledRegister { name: "CCCSR", offset: CCCSR, reset: None },
    ModelledRegister { name: "CCVR", offset: CCVR, reset: Some(0) },
    ModelledRegister { name: "CCCR", offset: CCCR, reset: None },
    ModelledRegister { name: "RSSCMDR", offset: RSSCMDR, reset: Some(0) },
];

/// Those of the PHY of the OTG_HS.
pub const PHY_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "OTGHSPHYCR", offset: OTGHSPHYCR, reset: Some(0) },
    ModelledRegister { name: "OTGHSPHYTUNER2", offset: OTGHSPHYTUNER2, reset: Some(TUNER2_RESET) },
];

/// The frequency of the clock that CLKSEL of SYSCFG_OTGHSPHYCR, `value`, has
/// the PHY of the OTG_HS expect, unless it is reserved.
pub fn phy_clock_hz(value: u32) -> Option<u64> {
    Some(match (value & CLKSEL) >> CLKSEL.trailing_zeros() {
        0b0011 => 16_000_000,
        0b1000 => 19_200_000,
        0b1001 => 20_000_000,
        0b1010 => 24_000_000,
        0b1110 => 26_000_000,
        0b1011 => 32_000_000,
        _ => return None,
    })
}

/// What software has set, which a system reset puts back.
#[derive(Clone, Copy)]
struct Setup {
    cfgr1: u32,
    fpuimr: u32,
    cfgr2: u32,
    cccsr: u32,
    cccr: u32,
    /// SYSCFG_OTGHSPHYCR and SYSCFG_OTGHSPHYTUNER2.
    phy: u32,
    phy_tune: u32,
}

impl Setup {
    fn after_reset(is_u595: bool) -> Setup {
        let (cfgr1, cells) = if is_u595 { (SRAMCACHED, THREE_CELLS) } else { (0, TWO_CELLS) };
        let Cells { codes, cccr, .. } = cells;
        Setup {
            cfgr1,
            fpuimr: FPUIMR_RESET,
            cfgr2: 0,
            cccsr: codes,
            cccr,
            phy: 0,
            phy_tune: TUNER2_RESET,
        }
    }
}

/// The system configuration controller of the STM32U5.
pub struct Syscfg {
    base: u32,
    names: Names,
    gate: Gate,
    /// The drivers of the nets of [`FAST_MODE_PLUS`].
    fast: Vec<DriverId>,
    /// The drivers of [`BOOSTEN`] and [`ANASWVDD`].
    switches: Vec<DriverId>,
    /// The driver of [`PVD_LOCK`].
    pvd_lock: DriverId,
    /// The driver of [`PHY_ENABLED`].
    phy_enabled: DriverId,
    has_otg_hs: bool,
    setup: Setup,
    /// The chip is an STM32U595 or STM32U5A5.
    is_u595: bool,
    cells: Cells,
    /// FPSCR's flags, as the core told them last.
    fp_flags: u32,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let mut low = |signal: &str| {
        let net = cx.signal(signal);
        let driver = cx.sim.driver_add(net, INTERNAL);
        let now = cx.sim.now();
        cx.sim.nets_mut().drive(driver, Drive::Low, now);
        driver
    };
    let fast = FAST_MODE_PLUS.iter().map(|strength| low(strength.signal)).collect::<Vec<_>>();
    let switches = [BOOSTEN, ANASWVDD].map(&mut low).to_vec();
    let pvd_lock = low(PVD_LOCK);
    let phy_enabled = low(PHY_ENABLED);
    let gate = cx.gate(&description.name);
    let names = Names::new(description);
    let base = description.base;
    let is_u595 = cx.shared.u5.line == Line::U595;
    let syscfg = Syscfg {
        base,
        names,
        gate,
        fast,
        switches,
        pvd_lock,
        phy_enabled,
        has_otg_hs: chip.peripheral("OTG_HS").is_some(),
        setup: Setup::after_reset(is_u595),
        is_u595,
        cells: if is_u595 { THREE_CELLS } else { TWO_CELLS },
        fp_flags: 0,
    };
    let id = cx.add(description, syscfg);
    cx.builder.hears_core(id);
}

/// SYSCFG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

const ERASE_STATUS: &str = "the erase status of the memories (SYSCFG_MESR)";

impl Syscfg {
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("SYSCFG with its clock disabled in RCC_APB3ENR");
        }
        let offset = addr - self.base;
        let optional = if self.has_otg_hs { PHY_REGISTERS } else { &[] };
        if !REGISTERS.iter().chain(optional).any(|register| register.offset == offset & !3) {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to SYSCFG narrower than a word");
        }
        Ok(offset)
    }

    fn cfgr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.is_u595 && value & ENDCAP != 0 {
            return refused("the decoupling capacitance of the HSPI (SYSCFG_CFGR1 ENDCAP)");
        }
        let kept = if self.is_u595 { SRAMCACHED } else { 0 };
        if value & !(FMP | ANALOG_SWITCHES) != kept {
            return refused("setting a reserved bit of SYSCFG_CFGR1");
        }
        self.setup.cfgr1 = value;
        self.cfgr1_drive(cx);
        Ok(())
    }

    /// Drive the nets of Fm+ and of the analog switches as SYSCFG_CFGR1 says.
    fn cfgr1_drive(&self, cx: &mut BusCx) {
        let switches = self.switches.iter().zip(FIRST_SWITCH..);
        for (&driver, bit) in self.fast.iter().zip(FIRST_FMP..).chain(switches) {
            let is_set = self.setup.cfgr1 >> bit & 1 != 0;
            cx.drive(driver, if is_set { Drive::High } else { Drive::Low });
        }
    }

    fn cfgr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !LOCKS != 0 {
            return refused("setting a reserved bit of SYSCFG_CFGR2");
        }
        // Software can only set the locks.
        self.setup.cfgr2 |= value;
        if value & SPL != 0 {
            cx.shared_mut::<Shared>().u5.srams.breaks_timers = true;
        }
        if value & PVDL != 0 {
            cx.drive(self.pvd_lock, Drive::High);
        }
        Ok(())
    }

    /// Take a new SYSCFG_OTGHSPHYCR. Section 15.2.3 has CLKSEL set before EN.
    // TODO: measure on hardware what a change of CLKSEL does with EN set.
    fn phy_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(PHY_EN | PDCTRL | CLKSEL) != 0 {
            return refused("setting a reserved bit of SYSCFG_OTGHSPHYCR");
        }
        if value & self.setup.phy & PHY_EN != 0 && (value ^ self.setup.phy) & CLKSEL != 0 {
            return refused("a change of SYSCFG_OTGHSPHYCR's CLKSEL with EN set");
        }
        if value & PHY_EN != 0 && phy_clock_hz(value).is_none() {
            return refused("the PHY of the OTG_HS with a reserved CLKSEL of SYSCFG_OTGHSPHYCR");
        }
        self.setup.phy = value;
        self.phy_tell(cx);
        Ok(())
    }

    /// Tell the OTG_HS how its PHY is set up.
    fn phy_tell(&self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().u5.otg_hs_phy = self.setup.phy;
        let is_on = self.setup.phy & PHY_EN != 0;
        cx.drive(self.phy_enabled, if is_on { Drive::High } else { Drive::Low });
    }

    fn phy_tune_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if (value ^ TUNER2_RESET) & !(TXPREEMPAMPTUNE | SQRXTUNE | COMPDISTUNE) != 0 {
            return refused("a change of a reserved bit of SYSCFG_OTGHSPHYTUNER2");
        }
        let squelch = (value & SQRXTUNE) >> SQRXTUNE.trailing_zeros();
        if !matches!(squelch, 0b000 | 0b011) || !matches!(value & COMPDISTUNE, 0b001 | 0b010) {
            return refused("a reserved value of a field of SYSCFG_OTGHSPHYTUNER2");
        }
        self.setup.phy_tune = value;
        Ok(())
    }

    fn cccsr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let Cells { on, codes, ready, .. } = self.cells;
        if value & on != 0 {
            return refused("an I/O compensation cell (SYSCFG_CCCSR EN1, EN2, EN3)");
        }
        if value & !(codes | ready) != 0 {
            return refused("setting a reserved bit of SYSCFG_CCCSR");
        }
        self.setup.cccsr = value & codes;
        Ok(())
    }
}

/// SYSCFG's registers take word accesses only.
impl MemoryMapped for Syscfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match self.check(addr, size, cx)? {
            CFGR1 => self.setup.cfgr1,
            FPUIMR => self.setup.fpuimr,
            CFGR2 => self.setup.cfgr2,
            MESR => return refused(ERASE_STATUS),
            CCCSR => self.setup.cccsr,
            CCCR => self.setup.cccr,
            OTGHSPHYCR => self.setup.phy,
            OTGHSPHYTUNER2 => self.setup.phy_tune,
            _ => 0,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.check(addr, size, cx)? {
            CFGR1 => return self.cfgr1_write(value, cx),
            FPUIMR if value & !FPU_IE != 0 => {
                return refused("setting a reserved bit of SYSCFG_FPUIMR");
            }
            FPUIMR => self.setup.fpuimr = value,
            CNSLCKR if value & !CORE_LOCKS != 0 => {
                return refused("setting a reserved bit of SYSCFG_CNSLCKR");
            }
            CNSLCKR if value != 0 => return refused("locking the MPU or VTOR (SYSCFG_CNSLCKR)"),
            CFGR2 => return self.cfgr2_write(value, cx),
            MESR => return refused(ERASE_STATUS),
            CCCSR => return self.cccsr_write(value),
            CCCR if value & !(if self.is_u595 { 0xFF_FFFF } else { 0xFFFF }) != 0 => {
                return refused("setting a reserved bit of SYSCFG_CCCR");
            }
            CCCR => self.setup.cccr = value,
            OTGHSPHYCR => return self.phy_write(value, cx),
            OTGHSPHYTUNER2 => return self.phy_tune_write(value),
            // Secure code's or read-only.
            _ => {}
        }
        Ok(())
    }
}

/// Nothing here changes over time.
impl Peripheral for Syscfg {
    fn poll(&mut self, _: &mut BusCx) {}

    /// The FPU interrupt, SYSCFG's only one, which is IRQ 95 and so its line 0.
    fn interrupts(&self, _cycle: u64) -> u64 {
        fpu_requests(self.setup.fpuimr, self.fp_flags).into()
    }

    /// The core tells FPSCR's flags.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal.number != fp_flags::FP_FLAGS {
            return refused("a signal to SYSCFG other than FPSCR's flags");
        }
        self.fp_flags = signal.data[0];
        Ok(())
    }

    /// FPSCR's flags are clear after a reset, as the core's are.
    fn reset(&mut self, _cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.setup = Setup::after_reset(self.is_u595);
        self.fp_flags = 0;
        self.cfgr1_drive(cx);
        cx.drive(self.pvd_lock, Drive::Low);
        self.phy_tell(cx);
        Ok(())
    }

    /// RCC's SYSCFGRST puts back the registers. FPSCR keeps its flags.
    // TODO: measure on hardware whether it clears the locks of SYSCFG_CFGR2.
    // Section 15.3.6 has them "cleared only by a system reset".
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.setup.cfgr2 != 0 {
            return refused("a reset of SYSCFG alone with a lock of SYSCFG_CFGR2 set");
        }
        self.setup = Setup::after_reset(self.is_u595);
        self.cfgr1_drive(cx);
        self.phy_tell(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
