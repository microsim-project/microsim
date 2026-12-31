//! The system control module, SYS, with the causes of resets.
//!
//! It has the vector generators of the resets and the NMIs, SYSRSTIV, SYSSNIV
//! and SYSUNIV, and the registers SYSCTL and SYSCFG0. SLAU445I sections 1.2,
//! 1.3.7, 1.15 and 1.16.2, and SLASE59F table 6-9.
//!
//! A reset is a BOR, a POR or a PUC, each deeper than the next: "A POR is
//! always generated when a BOR is generated", and "A PUC is always generated
//! when a POR is generated", SLAU445I section 1.2. Each bit of a register
//! says which resets it: the user's guide marks one that a PUC resets with
//! `-0`, a POR with `-(0)`, a BOR with `-[0]`, and one that only a brownout
//! does, at power-on, with `-{0}` (table 0-1). See [`Depth`].
//!
//! Each cause of a reset sets a flag of its own, which SYSRSTIV gives as its
//! value in SLASE59F table 6-9: "Reading SYSRSTIV ... automatically resets
//! the highest pending interrupt flag", and "Writing to the SYSRSTIV ...
//! register automatically resets all pending interrupt flags of the group",
//! SLAU445I section 1.3.7. The flags are what the peripherals share, see
//! [`Shared`], as those of a PMM's resets are also its PMMIFG's (see
//! [`crate::fr2xx::pmm`]): a reset that a peripheral asks for sets its flag as
//! the peripheral resets. A brownout clears all of them but its own.
//!
//! SYSUNIV gives the user NMI's sources: the NMI pin's NMIIFG, 02h, ahead of
//! the oscillator fault's OFIFG, 04h, each while it and its enable are set,
//! as "Disabled interrupts do not affect the SYSRSTIV, SYSSNIV, SYSUNIV
//! values", and the read clears the flag it gives, SLASE59F table 6-9. A
//! write clears both: "Writing to this register clears all pending user NMI
//! flags", SLAU445I table 1-20. SVSH, which table 6-9 gives NMIIFG to as
//! well, has no model (see [`crate::fr2xx::pmm`]).
//!
//! SYSSNIV gives the system NMI's sources in the same way: vacant memory's
//! VMAIFG, 12h, ahead of the JTAG mailbox's JMBINIFG, 14h, and JMBOUTIFG, 16h,
//! and a write clears all three. Its other sources are never set: the FRAM
//! has no bit errors (see [`crate::fr2xx::frctl`]), and the SVS has no
//! low-power reset entry (see [`crate::fr2xx::pmm`]).
//!
//! The JTAG mailbox is as without a debugger, SLAU445I section 1.10: nothing
//! reads the outgoing messages or sends incoming ones. A message written to
//! SYSJMBO0 or SYSJMBO1, its upper byte or the word, clears JMBOUT0FG or
//! JMBOUT1FG in SYSJMBC, which then stays clear, and SYSJMBI0 and SYSJMBI1
//! read as 0. The message clears JMBOUTIFG too, in 16-bit mode as SYSJMBO0
//! is written, and in 32-bit mode, JMBMODE set, once both are, section
//! 1.10.4. A write that changes JMBOUT0FG or JMBOUT1FG is undefined, as
//! figure 1-23 has them read-only and table 1-15 "RW". One that sets
//! JMBIN0FG or JMBIN1FG faults, as only a debugger's message sets them.
//!
//! SYSCFG2's ADCPCTLx makes the pin of the ADC's input Ax analog, SLASE59F
//! table 6-17 and SLAU445I section 21.3.14, whose layout of SYSCFG2 the
//! datasheet's ADCPCTLx follow rather than that of section 1.16.4. SYS drives
//! a net of its own for each, named like `ADC.A3.AE`, which the pin's port
//! reads to disable the pin's buffers (see [`crate::port`]). ADCPCTLx of a
//! channel that no pin carries, such as A8, and LCDPCTL, of an LCD the chip
//! does not have, are undefined. SYSCFG2 is `-0`, reset by a PUC.
//!
//! The boot loader's SYSBSLC, and SYSCFG1, which belongs to the infrared
//! modulation, have no model.

use std::collections::BTreeSet;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId};
use microsim_desc::{Chip, Peripheral as Description};

use super::cs::Clocks;
use super::sfr::{IE1, IFG1, ie1, ifg1};
use super::{lane_read, lane_write};

/// The values of SYSRSTIV, each a cause of a reset. SLASE59F table 6-9.
pub mod source {
    /// A brownout: power-on, or a supply too low.
    pub const BOR: u16 = 0x02;
    /// RST/NMI low in its reset function.
    pub const RST: u16 = 0x04;
    /// A wake-up from LPM3.5 or LPM4.5, a BOR.
    pub const LPMX5: u16 = 0x08;
    /// PMMSWBOR, a software BOR.
    pub const PMMSWBOR: u16 = 0x06;
    /// PMMSWPOR, a software POR.
    pub const PMMSWPOR: u16 = 0x14;
    /// A watchdog timeout.
    pub const WDT: u16 = 0x16;
    /// A wrong password written to WDTCTL, or a byte written to it.
    pub const WDTPW: u16 = 0x18;
    /// A wrong password written to FRCTL0, or an FRAM controller's register
    /// written while FRCTL0 is locked.
    pub const FRCTLPW: u16 = 0x1A;
    /// An instruction fetched from the peripherals' addresses.
    pub const FETCH: u16 = 0x1E;
    /// A wrong password written to PMMCTL0, or a PMM register written while
    /// PMMCTL0 is locked.
    pub const PMMPW: u16 = 0x20;
}

/// The flag of the cause of a reset `source`, as SYSRSTIV gives it, among
/// [`Shared::resets`].
pub fn flag(source: u16) -> u32 {
    1 << (source / 2)
}

/// How deep a reset goes, from the shallowest. SLAU445I section 1.2 and
/// table 0-1.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Depth {
    Puc,
    Por,
    Bor,
    /// A brownout, at power-on: a BOR that also resets the bits marked `-{0}`.
    Brownout,
}

/// How deep a reset after `cause` goes.
///
/// A watchdog's reset and a software reset are PUCs, SLAU445I section 1.2,
/// which [`Reset::Software`] stands for whatever its source. LPM3.5 and
/// LPM4.5, [`Reset::Standby`] and
/// [`Reset::Shutdown`], lose "The register content of all modules", and
/// "Any exit from LPMx.5 causes a BOR", section 1.4.3: a BOR, which the
/// chip enters the mode with.
pub fn depth(cause: Reset) -> Result<Depth, PeripheralFault> {
    match cause {
        Reset::PowerOn => Ok(Depth::Brownout),
        Reset::External | Reset::SoftwareBrownout | Reset::Standby | Reset::Shutdown => {
            Ok(Depth::Bor)
        }
        Reset::SoftwarePowerOn => Ok(Depth::Por),
        Reset::Software | Reset::Watchdog => Ok(Depth::Puc),
        Reset::WindowWatchdog | Reset::OptionBytes => Err(PeripheralFault::Unmodelled {
            what: "a reset by a window watchdog or for option bytes, which the chip does not have",
        }),
        Reset::BrownOut => Err(PeripheralFault::Unmodelled { what: "a reset by a low supply" }),
        _ => Err(PeripheralFault::Unmodelled {
            what: "a reset by a cause that the chip does not have",
        }),
    }
}

/// What the peripherals of an MSP430FR2xx share.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Shared {
    /// SFRIE1, SFRIFG1 and SFRRPCR, by their offsets halved: see
    /// [`crate::fr2xx::sfr`].
    pub sfr: [u16; 3],
    /// The flags of the causes of resets, see [`flag`]: as after power-on,
    /// a brownout's.
    pub resets: u32,
    /// SYSCFG0's DFWP and PFWP, which protect the information memory and the
    /// main memory from writes.
    pub write_protect: u16,
    /// The clocks that the clock system gives the peripherals.
    pub clocks: Clocks,
    /// The watchdog is in interval timer mode, so that WDTIFG requests its
    /// interrupt.
    pub wdt_interval: bool,
    /// FRCTL0's NWAITS, the wait states of an access to FRAM: see
    /// [`crate::fr2xx::frctl`].
    pub nwaits: u8,
    /// GCCTL0's UBDRSTEN, UBDIE and CBDIE, which the FRAM controller sets:
    /// see [`crate::fr2xx::frctl`].
    pub ecc: u16,
    /// The inputs of peripherals that the ports give pins to, named like
    /// `TA0.CCI1A`: see [`crate::port`].
    pub inputs: BTreeSet<String>,
    /// PMMCTL0's PMMREGOFF, with which LPM4's bits enter LPM3.5 or LPM4.5:
    /// see [`crate::fr2xx::pmm`].
    pub regulator_off: bool,
    /// LPM3.5 or LPM4.5, while the chip is in it.
    pub lpmx5: Option<Lpmx5>,
    /// What PMMCTL2 enables for the ADC: see [`crate::fr2xx::pmm`].
    pub reference: Reference,
}

/// The internal reference and the temperature sensor, as PMMCTL2 enables
/// them. See [`crate::fr2xx::pmm`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reference {
    /// When INTREFEN was set, while it is.
    pub since: Option<Time>,
    /// TSENSOREN.
    pub sensor: bool,
    /// EXTREFEN, which puts the 1.2-V reference on A4.
    pub external: bool,
}

/// LPM3.5 or LPM4.5, which the chip is in. See [`crate::fr2xx::pmm`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lpmx5 {
    /// LPM3.5, in which the RTC counts, rather than LPM4.5.
    pub rtc: bool,
    /// The chip entered it with SVSHE set.
    pub svs: bool,
    /// When a wake-up event came, if one has.
    pub woken: Option<Time>,
}

impl Shared {
    /// Whether the low-power mode `mode`, SR's bits from CPUOFF, is LPM3.5
    /// or LPM4.5: LPM4's bits with PMMREGOFF set. SLAU445I table 1-2.
    pub fn enters_lpmx5(&self, mode: u32) -> bool {
        self.regulator_off && mode & LPM4 == LPM4
    }

    /// Whether the chip is in LPM3.5 or LPM4.5, and nothing has woken it.
    pub fn asleep_in_lpmx5(&self) -> bool {
        self.lpmx5.is_some_and(|lpmx5| lpmx5.woken.is_none())
    }

    /// Wake the chip from LPM3.5 or LPM4.5 by an event at `time`, unless
    /// an earlier one has.
    pub fn wake_from_lpmx5(&mut self, time: Time) {
        if let Some(lpmx5) = &mut self.lpmx5 {
            lpmx5.woken.get_or_insert(time);
        }
    }
}

/// LPM4's bits of SR, CPUOFF, OSCOFF, SCG0 and SCG1, from CPUOFF.
const LPM4: u32 = 0b1111;

impl Shared {
    /// What the peripherals of `device` share after power-on, as the
    /// description's reset values of the SFRs give it, with `clocks`.
    pub fn new(device: &Chip, clocks: Clocks) -> Result<Shared, String> {
        let sfr = device.peripherals.iter().find(|p| p.kind == "sfr");
        let Some(sfr) = sfr else { return Err("it has no SFRs".to_owned()) };
        let mut values = [0; 3];
        for (value, name) in values.iter_mut().zip(["SFRIE1", "SFRIFG1", "SFRRPCR"]) {
            let register = sfr.registers.iter().find(|r| r.name == name);
            let Some(register) = register else { return Err(format!("its SFRs have no {name}")) };
            *value = register.reset.value as u16;
        }
        Ok(Shared {
            sfr: values,
            resets: flag(source::BOR),
            write_protect: syscfg0::DFWP | syscfg0::PFWP,
            clocks,
            wdt_interval: false,
            nwaits: 0,
            ecc: 0,
            inputs: BTreeSet::new(),
            regulator_off: false,
            lpmx5: None,
            reference: Reference::default(),
        })
    }
}

/// The bits of SYSCTL. SLAU445I section 1.15.1.
mod sysctl {
    pub const SYSRIVECT: u16 = 0x0001;
    pub const SYSPMMPE: u16 = 0x0004;
    pub const SYSBSLIND: u16 = 0x0010;
    pub const SYSJTAGPIN: u16 = 0x0020;
}

/// The bits of SYSCFG0. SLAU445I section 1.16.2.1.
pub mod syscfg0 {
    /// Protects the main memory.
    pub const PFWP: u16 = 0x0001;
    /// Protects the information memory.
    pub const DFWP: u16 = 0x0002;
    /// FRWPOA, which "are valid in MSP430FR2522 and MSP430FR2422 devices".
    pub const FRWPOA: u16 = 0x00FC;
    /// FRWPPW, the password, which "Always reads as 096h".
    pub const READ_PASSWORD: u16 = 0x9600;
    /// The password that unlocks the protection: "Write with 0A5h".
    pub const PASSWORD: u16 = 0xA500;
}

/// SYSUNIV's sources, each its enable, its flag and its value, from the
/// highest priority. SLASE59F table 6-9.
const UNIV: [(u16, u16, u32); 2] =
    [(ie1::NMIIE, ifg1::NMIIFG, 0x02), (ie1::OFIE, ifg1::OFIFG, 0x04)];

/// SYSSNIV's sources that can be set, in the same way. SLASE59F table 6-9.
const SNIV: [(u16, u16, u32); 3] = [
    (ie1::VMAIE, ifg1::VMAIFG, 0x12),
    (ie1::JMBINIE, ifg1::JMBINIFG, 0x14),
    (ie1::JMBOUTIE, ifg1::JMBOUTIFG, 0x16),
];

/// The flags of the system NMI's sources, which a write to SYSSNIV clears.
const SNIV_FLAGS: u16 = ifg1::VMAIFG | ifg1::JMBINIFG | ifg1::JMBOUTIFG;

/// The value of a vector generator of `sources` with SFRIE1 and SFRIFG1 at
/// `sfr`: that of the highest source that is set and enabled, whose flag the
/// read clears, or 0.
fn vector_of(sfr: &mut [u16; 3], sources: &[(u16, u16, u32)]) -> u32 {
    let pending = sfr[IE1] & sfr[IFG1];
    let Some(&(_, bit, value)) = sources.iter().find(|(_, bit, _)| pending & bit != 0) else {
        return 0;
    };
    sfr[IFG1] &= !bit;
    value
}

/// The bits of SYSJMBC. SLAU445I section 1.15.3.
mod sysjmbc {
    pub const JMBIN0FG: u16 = 0x0001;
    pub const JMBIN1FG: u16 = 0x0002;
    pub const JMBOUT0FG: u16 = 0x0004;
    pub const JMBOUT1FG: u16 = 0x0008;
    pub const JMBMODE: u16 = 0x0010;
    /// The bits that the chip has.
    pub const BITS: u16 = 0x00DF;
}

/// The offsets of the registers that have a model.
const SYSCTL: u32 = 0x00;
const SYSJMBC: u32 = 0x06;
const SYSJMBI0: u32 = 0x08;
const SYSJMBI1: u32 = 0x0A;
const SYSJMBO0: u32 = 0x0C;
const SYSJMBO1: u32 = 0x0E;
const SYSUNIV: u32 = 0x1A;
const SYSSNIV: u32 = 0x1C;
const SYSRSTIV: u32 = 0x1E;
const SYSCFG0: u32 = 0x20;
const SYSCFG2: u32 = 0x24;

/// The bits of SYSCFG2. SLAU445I section 21.3.14, table 21-16.
pub mod syscfg2 {
    pub const LCDPCTL: u16 = 0x1000;
    pub const ADCPCTL: u16 = 0x03FF;
}

/// The system control module.
#[derive(Clone, Debug)]
pub struct Sys {
    base: u32,
    /// The address, size in bytes and name of each register.
    registers: Vec<(u32, u32, String)>,
    sysctl: u16,
    sysjmbc: u16,
    /// SYSJMBC after power-on.
    sysjmbc_reset: u16,
    /// SYSJMBO0 and SYSJMBO1.
    sysjmbo: [u16; 2],
    /// The flags of the causes of resets, as the module last saw them: a
    /// reset other than a brownout keeps them.
    resets: u32,
    syscfg2: u16,
    /// The drivers of the nets that make the pins of the ADC's inputs
    /// analog, with the bit of ADCPCTLx of each.
    enables: Vec<(u16, DriverId)>,
}

impl Sys {
    /// SYS `description`, which drives the analog enables of the ADC's
    /// inputs with `enables`, each with its bit of ADCPCTLx.
    pub fn new(description: &Description, enables: Vec<(u16, DriverId)>) -> Result<Sys, String> {
        let Some(base) = description.base else { return Err("its SYS has no base".to_owned()) };
        let registers = description.registers.iter();
        let registers = registers.map(|r| (r.address, r.size / 8, r.name.clone())).collect();
        let sysjmbc = description.registers.iter().find(|r| r.name == "SYSJMBC");
        let Some(sysjmbc) = sysjmbc else { return Err("its SYS has no SYSJMBC".to_owned()) };
        let sysjmbc = sysjmbc.reset.value as u16;
        Ok(Sys {
            base,
            registers,
            sysctl: 0,
            sysjmbc,
            sysjmbc_reset: sysjmbc,
            sysjmbo: [0; 2],
            resets: flag(source::BOR),
            syscfg2: 0,
            enables,
        })
    }

    /// Drive the analog enables as ADCPCTLx says.
    fn enables_drive(&self, cx: &mut BusCx) {
        for &(bit, driver) in &self.enables {
            cx.drive(driver, if self.syscfg2 & bit != 0 { Drive::High } else { Drive::Low });
        }
    }

    fn syscfg2_write(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & syscfg2::LCDPCTL != 0 {
            return Err(PeripheralFault::Undefined {
                what: "LCDPCTL in SYSCFG2, of an LCD that the chip does not have",
            });
        }
        let carried = self.enables.iter().fold(0, |bits, &(bit, _)| bits | bit);
        if value & syscfg2::ADCPCTL & !carried != 0 {
            return Err(PeripheralFault::Undefined {
                what: "ADCPCTLx in SYSCFG2 of an ADC input that no pin of the chip carries",
            });
        }
        self.syscfg2 = value & syscfg2::ADCPCTL;
        self.enables_drive(cx);
        Ok(())
    }

    /// The fault for an access at `addr` to a register without a model.
    fn no_model(&self, addr: u32) -> PeripheralFault {
        let register =
            self.registers.iter().find(|(start, size, _)| (*start..start + size).contains(&addr));
        PeripheralFault::NoModel {
            register: register.map(|(_, _, name)| name.clone()),
            offset: addr - self.base,
        }
    }
}

/// What a byte access to a vector generator faults with: SLAU445I table
/// 1-12 gives them word access only.
const BYTE_VECTOR: PeripheralFault =
    PeripheralFault::Undefined { what: "a byte access to SYSRSTIV, SYSSNIV or SYSUNIV" };

impl MemoryMapped for Sys {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        match offset & !1 {
            SYSCTL => Ok(lane_read(self.sysctl, offset, size)),
            SYSUNIV | SYSSNIV | SYSRSTIV if size == Size::Byte => Err(BYTE_VECTOR),
            SYSJMBC => Ok(lane_read(self.sysjmbc, offset, size)),
            SYSJMBI0 | SYSJMBI1 => Ok(0),
            SYSJMBO0 | SYSJMBO1 => {
                let n = ((offset & !1) - SYSJMBO0) as usize / 2;
                Ok(lane_read(self.sysjmbo[n], offset, size))
            }
            SYSUNIV => Ok(vector_of(&mut cx.shared_mut::<Shared>().sfr, &UNIV)),
            SYSSNIV => Ok(vector_of(&mut cx.shared_mut::<Shared>().sfr, &SNIV)),
            SYSRSTIV => {
                let resets = &mut cx.shared_mut::<Shared>().resets;
                // The lowest value is the highest priority, SLASE59F table 6-9.
                let lowest = resets.trailing_zeros();
                if lowest == u32::BITS {
                    return Ok(0);
                }
                *resets &= !(1 << lowest);
                self.resets = *resets;
                Ok(2 * lowest)
            }
            SYSCFG0 => {
                let value = syscfg0::READ_PASSWORD | cx.shared::<Shared>().write_protect;
                Ok(lane_read(value, offset, size))
            }
            SYSCFG2 => Ok(lane_read(self.syscfg2, offset, size)),
            _ => Err(self.no_model(addr)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        match offset & !1 {
            SYSCTL => {
                let sysctl = lane_write(self.sysctl, offset, size, value);
                if sysctl & sysctl::SYSRIVECT != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "SYSRIVECT, interrupt vectors at the top of RAM",
                    });
                }
                if sysctl & sysctl::SYSPMMPE != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "SYSPMMPE, which leaves the PMM's registers to the boot loader",
                    });
                }
                if sysctl & sysctl::SYSJTAGPIN != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "SYSJTAGPIN, the JTAG pins" });
                }
                self.sysctl = sysctl & sysctl::SYSBSLIND;
                Ok(())
            }
            SYSUNIV | SYSSNIV | SYSRSTIV if size == Size::Byte => Err(BYTE_VECTOR),
            SYSUNIV => {
                cx.shared_mut::<Shared>().sfr[IFG1] &= !(ifg1::OFIFG | ifg1::NMIIFG);
                Ok(())
            }
            SYSSNIV => {
                cx.shared_mut::<Shared>().sfr[IFG1] &= !SNIV_FLAGS;
                Ok(())
            }
            SYSJMBC => self.sysjmbc_write(lane_write(self.sysjmbc, offset, size, value)),
            SYSJMBI0 | SYSJMBI1 => Err(PeripheralFault::Undefined {
                what: "a write to SYSJMBI0 or SYSJMBI1, whose bits are read-only",
            }),
            SYSJMBO0 | SYSJMBO1 => {
                let n = ((offset & !1) - SYSJMBO0) as usize / 2;
                self.sysjmbo[n] = lane_write(self.sysjmbo[n], offset, size, value);
                if size != Size::Byte || offset & 1 != 0 {
                    self.sent(n, cx);
                }
                Ok(())
            }
            SYSRSTIV => {
                cx.shared_mut::<Shared>().resets = 0;
                self.resets = 0;
                Ok(())
            }
            // "The password must be written with the FRAM protection bits in
            // a word in a single operation", SLAU445I table 1-29, note 2.
            SYSCFG0 => {
                let value = value as u16;
                if size == Size::Byte || value & 0xFF00 != syscfg0::PASSWORD {
                    return Err(PeripheralFault::Undefined {
                        what: "a write to SYSCFG0 without its password in the same word",
                    });
                }
                if value & syscfg0::FRWPOA != 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "FRWPOA in SYSCFG0, which only the MSP430FR2522 and MSP430FR2422 \
                               have",
                    });
                }
                cx.shared_mut::<Shared>().write_protect = value & (syscfg0::DFWP | syscfg0::PFWP);
                Ok(())
            }
            SYSCFG2 => self.syscfg2_write(lane_write(self.syscfg2, offset, size, value), cx),
            _ => Err(self.no_model(addr)),
        }
    }
}

impl Sys {
    /// Write `value` to SYSJMBC.
    fn sysjmbc_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let new = value & sysjmbc::BITS;
        let out = sysjmbc::JMBOUT0FG | sysjmbc::JMBOUT1FG;
        if (self.sysjmbc ^ new) & out != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a write that changes JMBOUT0FG or JMBOUT1FG, which SLAU445I figure 1-23 \
                       has read-only and table 1-15 \"RW\"",
            });
        }
        if !self.sysjmbc & new & (sysjmbc::JMBIN0FG | sysjmbc::JMBIN1FG) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "JMBIN0FG or JMBIN1FG set by firmware, as the JTAG mailbox has no debugger",
            });
        }
        self.sysjmbc = new;
        Ok(())
    }

    /// A message was written to SYSJMBO0 or SYSJMBO1, by `n`: it is not
    /// ready for another, and JMBOUTIFG clears once the mode's messages are
    /// all written. SLAU445I sections 1.10.4 and 1.15.3.
    fn sent(&mut self, n: usize, cx: &mut BusCx) {
        let out = [sysjmbc::JMBOUT0FG, sysjmbc::JMBOUT1FG];
        self.sysjmbc &= !out[n];
        let all = match self.sysjmbc & sysjmbc::JMBMODE != 0 {
            true => self.sysjmbc & (out[0] | out[1]) == 0,
            false => n == 0,
        };
        if all {
            cx.shared_mut::<Shared>().sfr[IFG1] &= !ifg1::JMBOUTIFG;
        }
    }
}

impl Peripheral for Sys {
    /// Keeps the flags of the causes of resets as they are, which a PMM's
    /// PMMIFG changes too.
    fn poll(&mut self, cx: &mut BusCx) {
        self.resets = cx.shared::<Shared>().resets;
    }

    /// What the peripherals share is as after power-on already, with the
    /// flag of a brownout, and the flags that peripherals that reset before
    /// SYS set for the resets they asked for. A reset other than a brownout
    /// has the flags as they were instead, and sets that of its own cause
    /// where the cause says it. SYSCTL's bits are all `-[0]`, SLAU445I figure
    /// 1-21.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let depth = depth(cause)?;
        if depth >= Depth::Bor {
            self.sysctl = 0;
        }
        self.syscfg2 = 0;
        self.enables_drive(cx);
        // SYSJMBC's JMBMODE is `-0`, its other bits `-(0)` and `-(1)`, and
        // SYSJMBO0 and SYSJMBO1 are `-0`, SLAU445I figures 1-23 to 1-27.
        self.sysjmbo = [0; 2];
        self.sysjmbc = match depth >= Depth::Por {
            true => self.sysjmbc_reset,
            false => self.sysjmbc & !sysjmbc::JMBMODE,
        };
        let shared = cx.shared_mut::<Shared>();
        if depth != Depth::Brownout {
            let own = match cause {
                Reset::External => flag(source::RST),
                Reset::SoftwareBrownout => flag(source::PMMSWBOR),
                Reset::SoftwarePowerOn => flag(source::PMMSWPOR),
                Reset::Watchdog => flag(source::WDT),
                _ => 0,
            };
            shared.resets = shared.resets & !flag(source::BOR) | self.resets | own;
        }
        self.resets = shared.resets;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
