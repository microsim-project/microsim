//! SYSCON, the system configuration: UM11126 rev 2.8 chapter 4.
//!
//! It turns the clocks of the peripherals and of most of the RAM on and off,
//! with AHBCLKCTRL, and holds peripherals in reset, with PRESETCTRL. A register
//! of either has a second and a third that set and clear its bits.
//!
//! The clocks of SRAM 1 to 4 and of the USB's RAM are off after reset (tables
//! 55 and 57), but a program starts with those of SRAM 1 to 4 on. The manual
//! does not say that the boot ROM leaves them on. Two programs that run on the
//! chip do: the start-up code of NXP's SDK has its stack in SRAM 3 and pushes
//! to it before it turns the clock on, and the firmware of the Solo 2 uses all
//! four and never does. An access to a RAM without its clock, or that is held
//! in reset, is a fault, as the manual does not say what one does. SRAM 0 and
//! SRAM X always have theirs.
//!
//! The clock of the analog control "is enabled during boot time by the boot
//! loader" (section 11.3), and is off after reset in table 57.
//!
//! SWR_RESET resets the chip, if the PMC's RESETCTRL lets it. DEVICE_ID0 and
//! DIEID name the silicon revision.
//!
//! The registers of the clocks are in [`crate::clocks`], and those of CPU1 in
//! [`crate::cpu1`].
//!
//! NMISRC selects an interrupt as the NMI, but enabling that is a fault.
//! FUNCRETENTIONCTRL, for power-down mode, only reads.
//!
//! Not modelled, and faults: turning the clocks of the flash and its controller
//! off, or resetting them, and an SWR_RESET that RESETCTRL does not let
//! through.
// TODO: measure on hardware what a program finds in AHBCLKCTRL0 to 2.

use microsim_core::peripheral::{BusCx, Guard, MemoryRequest, Reset};
use microsim_desc::{Chip, Peripheral};

use crate::bus::{Block, Modelled, Refused};
use crate::clocks::RESERVED;
use crate::cpu1::Cpu1;
use crate::pads::port_reset;
use crate::power::LowPower;
use crate::{Shared, comparator, gpio};

const NMISRC: u32 = 0x48;
/// The registers for the clocks and the resets, each in threes.
const PRESETCTRL: u32 = 0x100;
const PRESETCTRLSET: u32 = 0x120;
const PRESETCTRLCLR: u32 = 0x140;
const SWR_RESET: u32 = 0x160;
const AHBCLKCTRL: u32 = 0x200;
const AHBCLKCTRLSET: u32 = 0x220;
const AHBCLKCTRLCLR: u32 = 0x240;
const FUNCRETENTIONCTRL: u32 = 0x704;
const COMP_INT_CTRL: u32 = 0xB10;
const COMP_INT_STATUS: u32 = 0xB14;
const DEVICE_ID0: u32 = 0xFF8;
const DIEID: u32 = 0xFFC;

/// "Write 0x5A00_0001 to generate a software reset" (table 54).
const SWR_RESET_KEY: u32 = 0x5A00_0001;

/// NMISRC (table 44): IRQCPU0 and IRQCPU1, and NMIENCPU1 and NMIENCPU0.
const IRQCPU: u32 = 0x3F3F;
const NMIENCPU: u32 = 3 << 30;
/// What FUNCRETENTIONCTRL has after reset (table 135).
const RETENTION: u32 = 0x0050_C000;

/// The bits of AHBCLKCTRL0 to 2 (tables 55 to 57).
const CLOCKS: [u32; 3] = [0x0CFF_E9FA, 0x0E47_FC07, 0x79FF_A1FE];
/// The bits of PRESETCTRL0 to 2 (tables 45 to 47). GPIO 2 and 3 have none.
const RESETS: [u32; 3] = [CLOCKS[0] & !(3 << 16), CLOCKS[1], CLOCKS[2]];
/// FLASH and FMC, whose clocks are the ones that are on after reset.
const FLASH: u32 = 1 << 8 | 1 << 7;
const CLOCKS_RESET: [u32; 3] = [FLASH, 0, 0];
/// What the boot ROM leaves on besides: SRAM_CTRL1 to 4 and ANALOG_CTRL.
const CLOCKS_BOOT: [u32; 3] = [0xF << 3, 0, 1 << 27];

/// The RAMs with a clock enable, by their names in the description: the number
/// of its register and its bit.
const RAMS: [(&str, usize, u32); 5] = [
    ("sram1", 0, 1 << 3),
    ("sram2", 0, 1 << 4),
    ("sram3", 0, 1 << 5),
    ("sram4", 0, 1 << 6),
    ("usb_sram", 2, 1 << 6),
];

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "NMISRC", offset: NMISRC, reset: Some(0) },
    Modelled { name: "PRESETCTRL0", offset: 0x100, reset: Some(0) },
    Modelled { name: "PRESETCTRL1", offset: 0x104, reset: Some(0) },
    Modelled { name: "PRESETCTRL2", offset: 0x108, reset: Some(0) },
    Modelled { name: "PRESETCTRLSET0", offset: 0x120, reset: None },
    Modelled { name: "PRESETCTRLSET1", offset: 0x124, reset: None },
    Modelled { name: "PRESETCTRLSET2", offset: 0x128, reset: None },
    Modelled { name: "PRESETCTRLCLR0", offset: 0x140, reset: None },
    Modelled { name: "PRESETCTRLCLR1", offset: 0x144, reset: None },
    Modelled { name: "PRESETCTRLCLR2", offset: 0x148, reset: None },
    Modelled { name: "SWR_RESET", offset: SWR_RESET, reset: Some(0) },
    Modelled { name: "AHBCLKCTRL0", offset: 0x200, reset: Some(CLOCKS_RESET[0]) },
    Modelled { name: "AHBCLKCTRL1", offset: 0x204, reset: Some(0) },
    Modelled { name: "AHBCLKCTRL2", offset: 0x208, reset: Some(0) },
    Modelled { name: "AHBCLKCTRLSET0", offset: 0x220, reset: None },
    Modelled { name: "AHBCLKCTRLSET1", offset: 0x224, reset: None },
    Modelled { name: "AHBCLKCTRLSET2", offset: 0x228, reset: None },
    Modelled { name: "AHBCLKCTRLCLR0", offset: 0x240, reset: None },
    Modelled { name: "AHBCLKCTRLCLR1", offset: 0x244, reset: None },
    Modelled { name: "AHBCLKCTRLCLR2", offset: 0x248, reset: None },
    Modelled { name: "FUNCRETENTIONCTRL", offset: FUNCRETENTIONCTRL, reset: Some(RETENTION) },
    Modelled { name: "COMP_INT_CTRL", offset: COMP_INT_CTRL, reset: Some(0) },
    Modelled { name: "COMP_INT_STATUS", offset: COMP_INT_STATUS, reset: Some(0) },
    Modelled { name: "DEVICE_ID0", offset: DEVICE_ID0, reset: Some(REVISION_1B.device_id0) },
    Modelled { name: "DIEID", offset: DIEID, reset: Some(REVISION_1B.number) },
];

/// What differs between the silicon revisions of the LPC55S69.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Silicon {
    /// REV_ID of DIEID (table 154). The rest of the register "is undefined",
    /// and is 0 here.
    pub number: u32,
    /// DEVICE_ID0 (table 153).
    pub device_id0: u32,
    /// The highest system clock, in hertz (data sheet section 3).
    pub max_hz: u64,
    /// The pins whose analog switch is closed with ASW clear, and open with it
    /// set (table 337), counted through both ports.
    pub inverted_switches: &'static [usize],
    /// CALOFS of the ADC is not always cleared (erratum ADC.2).
    pub has_adc2: bool,
    /// A hidden key is only for Secure privileged accesses of the AES engine
    /// (erratum AES.1).
    pub has_aes1: bool,
    /// The hysteresis of the comparator can be enabled (erratum CMP.1).
    pub has_hysteresis: bool,
}

pub(crate) const REVISION_0A: Silicon = Silicon {
    number: 0,
    device_id0: 0x0500_0000,
    max_hz: 100_000_000,
    inverted_switches: &[9, 11, 12, 15, 18, 31, 32, 41],
    has_adc2: true,
    has_aes1: true,
    has_hysteresis: false,
};
pub(crate) const REVISION_1B: Silicon = Silicon {
    number: 1,
    device_id0: 0x5010_00C5,
    max_hz: 150_000_000,
    inverted_switches: &[],
    has_adc2: false,
    has_aes1: false,
    has_hysteresis: true,
};

/// The clock enable of a peripheral: a bit of an AHBCLKCTRL register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Gate {
    register: usize,
    mask: u32,
}

impl Gate {
    /// The bit `bit` of AHBCLKCTRL`register`.
    pub const fn new(register: usize, bit: u32) -> Gate {
        Gate { register, mask: 1 << bit }
    }

    /// That of `peripheral`, if its description has one.
    pub fn of(peripheral: &Peripheral) -> Option<Result<Gate, String>> {
        let gate = peripheral.gate.as_ref()?;
        let registers = ["AHBCLKCTRL0", "AHBCLKCTRL1", "AHBCLKCTRL2"];
        let register = registers.iter().position(|register| gate.register == *register);
        let new = register.filter(|_| gate.peripheral == "SYSCON").filter(|&register| {
            let mask = 1 << gate.bit;
            let at_reset = CLOCKS_RESET[register] & mask != 0;
            CLOCKS[register] & mask != 0 && gate.on_when_set && gate.on_at_reset == at_reset
        });
        let refused = || format!("its {} has a clock enable that SYSCON has not", peripheral.name);
        Some(new.map(|register| Gate::new(register, gate.bit)).ok_or_else(refused))
    }

    /// Whether PRESETCTRL, whose bits are the same, holds it in reset.
    pub fn is_held(self, gates: &Gates) -> bool {
        gates.held[self.register] & self.mask != 0
    }

    /// Check that the clock is on, or say what an access without it is.
    pub fn check(self, gates: &Gates) -> Result<(), &'static str> {
        match gates.clocks[self.register] & self.mask {
            0 => Err([
                "an access to it while its clock is off (AHBCLKCTRL0)",
                "an access to it while its clock is off (AHBCLKCTRL1)",
                "an access to it while its clock is off (AHBCLKCTRL2)",
            ][self.register]),
            _ => Ok(()),
        }
    }
}

/// The clocks and the resets of the peripherals, which all of them see.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Gates {
    /// AHBCLKCTRL0 to 2.
    clocks: [u32; 3],
    /// PRESETCTRL0 to 2.
    held: [u32; 3],
}

impl Gates {
    /// As a program finds them after a reset, when the boot ROM has run.
    pub const BOOTED: Gates = {
        let ([a, b, c], [d, e, f]) = (CLOCKS_RESET, CLOCKS_BOOT);
        Gates { clocks: [a | d, b | e, c | f], held: [0; 3] }
    };

    /// Why a RAM behind `mask` of the registers `register` cannot be used, if
    /// it cannot.
    fn ram_refusal(&self, register: usize, mask: u32) -> Option<&'static str> {
        if self.clocks[register] & mask == 0 {
            Some("an access to a RAM whose clock is off in AHBCLKCTRL of SYSCON")
        } else if self.held[register] & mask != 0 {
            Some("an access to a RAM that PRESETCTRL of SYSCON holds in reset")
        } else {
            None
        }
    }
}

/// The registers of SYSCON.
pub(crate) struct Syscon {
    /// The peripherals that PRESETCTRL resets, by the number of the register,
    /// the bit and the base address.
    resets: Vec<(usize, u32, u32)>,
    rams: Vec<Ram>,
    silicon: Silicon,
    cpu1: Cpu1,
    nmisrc: u32,
}

/// One of the [`RAMS`].
struct Ram {
    start: u32,
    register: usize,
    mask: u32,
    /// Why an access to it faults, as the memory was last told.
    refuses: Option<&'static str>,
}

impl Syscon {
    /// That of `chip`, of the revision `silicon`.
    pub fn new(chip: &Chip, silicon: Silicon) -> Result<Syscon, String> {
        let mut resets = Vec::new();
        for peripheral in &chip.peripherals {
            if let (Some(gate), Some(base)) = (Gate::of(peripheral), peripheral.base) {
                let gate = gate?;
                resets.push((gate.register, gate.mask, base));
            }
        }
        let rams = RAMS.iter().map(|&(name, register, mask)| {
            let ram = chip.memories.iter().find(|memory| memory.name == name);
            let ram = ram.ok_or_else(|| format!("its description has no memory {name}"))?;
            Ok(Ram { start: ram.start, register, mask, refuses: None })
        });
        let rams = rams.collect::<Result<_, String>>()?;
        Ok(Syscon { resets, rams, silicon, cpu1: Cpu1::RESET, nmisrc: 0 })
    }

    /// Have the clocks and the resets be `new`.
    fn gates_set(&self, new: Gates, cx: &mut BusCx) -> Result<(), Refused> {
        for (new, bits) in [(new.clocks, CLOCKS), (new.held, RESETS)] {
            if new.iter().zip(bits).any(|(new, bits)| new & !bits != 0) {
                let what = "setting a reserved bit of AHBCLKCTRL or PRESETCTRL";
                return Err(Refused::Unmodelled(what));
            }
        }
        if new.clocks[0] & FLASH != FLASH {
            return Err(Refused::Unmodelled("turning the clock of the flash off"));
        }
        if new.held[0] & FLASH != 0 {
            return Err(Refused::Unmodelled("holding the flash controller in reset"));
        }
        let old = cx.shared::<Shared>().gates;
        for &(register, mask, base) in &self.resets {
            if (old.held[register] ^ new.held[register]) & mask != 0 {
                cx.peripheral_reset(base, new.held[register] & mask != 0);
            }
        }
        // The ports of the GPIO have a bit each, and the description no gate.
        for port in 0..2 {
            let mask = 1 << (gpio::GPIO0_BIT + port);
            if new.held[0] & !old.held[0] & mask != 0 {
                port_reset(cx, port as usize);
            }
        }
        if comparator::GATE.is_held(&new) && !comparator::GATE.is_held(&old) {
            comparator::reset_alone(cx);
        }
        cx.shared_mut::<Shared>().gates = new;
        Ok(())
    }
}

/// Have an access to the RAM at `start` fault with `what`, or let it through.
fn ram_refuse(start: u32, what: Option<&'static str>, cx: &mut BusCx) {
    let guard = |what| Guard { private: None, own_code: true, read_only: Vec::new(), what };
    cx.memory(MemoryRequest::Guard { addr: start, guard: what.map(guard) });
    cx.memory(MemoryRequest::ForbidCode { addr: start, what });
}

/// Which of three registers is at `offset`, if one of those from `first` on is.
fn index(offset: u32, first: u32) -> Option<usize> {
    let index = offset.checked_sub(first)? / 4;
    (index < 3).then_some(index as usize)
}

impl Block for Syscon {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let Shared { gates, clocks, .. } = cx.shared::<Shared>();
        if let Some(value) = clocks.read(offset, cx.time()) {
            return Ok(value);
        }
        if let Some(value) = self.cpu1.read(offset) {
            return Ok(value);
        }
        if let Some(index) = index(offset, PRESETCTRL) {
            return Ok(gates.held[index]);
        }
        if let Some(index) = index(offset, AHBCLKCTRL) {
            return Ok(gates.clocks[index]);
        }
        match offset {
            DEVICE_ID0 => return Ok(self.silicon.device_id0),
            DIEID => return Ok(self.silicon.number),
            NMISRC => return Ok(self.nmisrc),
            FUNCRETENTIONCTRL => return Ok(RETENTION),
            SWR_RESET => return Ok(0),
            COMP_INT_CTRL => return comparator::interrupt_read(cx),
            COMP_INT_STATUS => return comparator::status_read(cx),
            _ => {}
        }
        let write_only = [PRESETCTRLSET, PRESETCTRLCLR, AHBCLKCTRLSET, AHBCLKCTRLCLR];
        if write_only.iter().any(|&first| index(offset, first).is_some()) {
            return Err(Refused::Unmodelled("a read of a register that is only written"));
        }
        Err(Refused::NoModel)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let &Shared { mut gates, clocks, software_reset, .. } = cx.shared::<Shared>();
        match offset {
            COMP_INT_CTRL => return comparator::interrupt_write(value, cx),
            DEVICE_ID0 | DIEID | COMP_INT_STATUS => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            NMISRC if value & NMIENCPU != 0 => {
                return Err(Refused::Unmodelled("an interrupt as the NMI (NMISRC)"));
            }
            NMISRC if value & !IRQCPU != 0 => return Err(Refused::Unmodelled(RESERVED)),
            NMISRC => {
                self.nmisrc = value;
                return Ok(());
            }
            FUNCRETENTIONCTRL => {
                return Err(Refused::Unmodelled(
                    "a change of what power-down mode retains (FUNCRETENTIONCTRL)",
                ));
            }
            SWR_RESET if value != SWR_RESET_KEY => return Ok(()),
            SWR_RESET if !software_reset => {
                return Err(Refused::Unmodelled(
                    "a software reset while SWRRESETENABLE of the PMC's RESETCTRL is 0",
                ));
            }
            SWR_RESET => {
                cx.hold_in_reset(Reset::Software);
                return Ok(());
            }
            _ => {}
        }
        if let Some(clocks) = clocks.written(offset, value) {
            return clocks.map_err(Refused::Unmodelled)?.set(cx);
        }
        if let Some(written) = self.cpu1.write(offset, value, cx) {
            return written;
        }
        if let Some(index) = index(offset, PRESETCTRL) {
            gates.held[index] = value;
        } else if let Some(index) = index(offset, PRESETCTRLSET) {
            gates.held[index] |= value;
        } else if let Some(index) = index(offset, PRESETCTRLCLR) {
            gates.held[index] &= !value;
        } else if let Some(index) = index(offset, AHBCLKCTRL) {
            gates.clocks[index] = value;
        } else if let Some(index) = index(offset, AHBCLKCTRLSET) {
            gates.clocks[index] |= value;
        } else if let Some(index) = index(offset, AHBCLKCTRLCLR) {
            gates.clocks[index] &= !value;
        } else {
            return Err(Refused::NoModel);
        }
        self.gates_set(gates, cx)
    }

    fn sleep(&mut self, _: LowPower, _: &mut BusCx) -> Result<(), Refused> {
        if self.cpu1.is_out() {
            return Err(Refused::Unmodelled("a low-power mode while CPU1 is out of reset"));
        }
        Ok(())
    }

    /// The chip lets go of the peripherals and puts back what they share
    /// itself.
    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.nmisrc = 0;
        self.cpu1.reset(cx);
    }

    /// Tell the RAMs whose clock or reset changed, which a poll can only do.
    fn poll(&mut self, cx: &mut BusCx) {
        let gates = cx.shared::<Shared>().gates;
        for ram in &mut self.rams {
            let refuses = gates.ram_refusal(ram.register, ram.mask);
            if std::mem::replace(&mut ram.refuses, refuses) != refuses {
                ram_refuse(ram.start, refuses, cx);
            }
        }
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        unreachable!("nothing holds SYSCON in reset")
    }
}
