//! A megaAVR part as its description gives it, and which of our models take
//! which of its registers.
//!
//! [`Device::new`] works out the whole chip from a description and the part:
//! the memories, the pins of the part's package, and for each peripheral whose
//! kind has a model, the registers, vectors and pins that model takes. Every
//! problem shows here, so that building a chip from a [`Device`] cannot fail.
//! A model takes only what the description has checked against the
//! datasheet.
//!
//! A model claims registers by their names in the description. Every
//! register no model claims stays a fault that names it, as does every
//! address in the I/O range with no register at all.

use std::collections::{BTreeMap, BTreeSet};

use microsim_core::chip::SupplyPin;
use microsim_core::sim::net::Thresholds;
use microsim_desc as desc;
use microsim_desc::Chip;

use crate::ccp::CCP;
use crate::clock_switch::ClockSwitch;
use crate::eeprom::Eeprom;
pub use crate::error::Error;
use crate::fast_pll::FastPll;
use crate::fuses::{self, FuseByte, FuseField};
use crate::gpior::Gpior;
use crate::layout::{Layout, ModelledRegister};
use crate::pll::{self, Pll};
use crate::ram_interface::{self, RAMAR, RAMDR};
use crate::revision::{Errata, chip_as};
use crate::sleep::Mode;
use crate::system::{self, BodWakeUp, Control, System};
use crate::{
    adc, clkcr, clkcsr, comparator, cpu, exint, fast_timer, gtccr, lin, power, remap, spi, spm,
    timer8, timer8_16, timer10, timer16, tocpm, twi, twi_slave, ulp_erratum, usart, usb, usi, vlm,
    wdt, xmem,
};

/// An instruction set that a CPU core runs, and what of the data space is that
/// core's.
#[derive(Debug)]
struct Instructions {
    /// Its name in DS40002198B table 5-1.
    name: &'static str,
    /// Whether it has the multiply instructions.
    multiply: bool,
    /// The first address of the I/O space, after the CPU's registers r0 to r31
    /// where the data space has them.
    io_start: u16,
    /// The registers the CPU core handles itself, before the bus, at the
    /// addresses the core has them (`cpu.rs`): SP and SREG. SP starts at the
    /// end of SRAM, which [`cpu_plan`] checks.
    registers: [ModelledRegister; 2],
}

const fn sp(bytes: &'static [u16]) -> ModelledRegister {
    ModelledRegister { name: "SP", bytes, reset: None }
}

const fn sreg(bytes: &'static [u16]) -> ModelledRegister {
    ModelledRegister { name: "SREG", bytes, reset: Some(0) }
}

/// EIND, which the core has where the description does. DS40002211A section
/// 7.6.2: it resets to 0.
const EIND_REGISTER: ModelledRegister =
    ModelledRegister { name: "EIND", bytes: &[cpu::EIND], reset: Some(0) };

/// RAMPZ, which the core has where the description does. DS40002211A
/// section 7.6.1: it resets to 0.
const RAMPZ_REGISTER: ModelledRegister =
    ModelledRegister { name: "RAMPZ", bytes: &[cpu::RAMPZ], reset: Some(0) };

/// The most flash, in words, that Z reaches as a byte address.
const Z_WORDS: u32 = 0x8000;

/// The most flash, in words, that a 16-bit program counter reaches.
/// DS40002198B section 6.32: devices with a 16-bit PC have at most 128 KB of
/// program memory, and those with a 22-bit PC up to 8 MB.
const PC16_WORDS: u32 = 0x1_0000;

/// AVRe, which AVRe+ is with the multiply instructions.
const AVRE: Instructions = Instructions {
    name: "AVRe",
    multiply: false,
    io_start: 0x20,
    registers: [sp(&[cpu::SPL, cpu::SPH]), sreg(&[cpu::SREG])],
};

/// The instruction sets the CPU cores run.
const INSTRUCTION_SETS: &[Instructions] = &[
    AVRE,
    Instructions { name: "AVRe+", multiply: true, ..AVRE },
    #[cfg(feature = "rc")]
    Instructions {
        name: "AVRrc",
        multiply: false,
        io_start: 0,
        registers: [sp(&[cpu::reduced::SPL, cpu::reduced::SPH]), sreg(&[cpu::reduced::SREG])],
    },
];

/// A megaAVR part that a chip can be built from.
#[derive(Debug)]
pub struct Device {
    /// The chip's name, such as `"ATmega328P"`.
    pub name: String,
    /// The part's name, such as `"ATmega328P-AU"`.
    pub part: String,
    /// The silicon revision, such as `"C"`, if the description lists any.
    pub(crate) revision: Option<String>,
    /// The errata of that revision.
    pub(crate) errata: Errata,
    /// The part as each older revision that the description lists.
    pub(crate) older: Vec<Device>,
    /// The supply pins of the part's package.
    pub(crate) supplies: Vec<SupplyPin>,
    /// Flash size in 16-bit words.
    pub(crate) flash_words: u32,
    /// The instruction set, and what of the data space is the CPU core's.
    instructions: &'static Instructions,
    /// The first address of the I/O registers.
    pub(crate) io_start: u16,
    /// The first address of SRAM. Everything below is registers and I/O.
    pub(crate) ram_start: u16,
    /// The last address of SRAM.
    pub(crate) ram_end: u16,
    /// The non-volatile memories that the data space has too, after SRAM.
    pub(crate) mapped: Vec<Mapped>,
    /// The name of each I/O register, by address from `io_start` up to SRAM.
    io_names: Vec<Option<String>>,
    /// The fuse bytes, by their addresses from 0.
    pub(crate) fuses: Vec<FuseByte>,
    /// The lock bit bytes, by their addresses from 0.
    pub(crate) locks: Vec<FuseByte>,
    /// The signature bytes, from the one at address 0.
    pub(crate) signature: Vec<u8>,
    /// The first and the last address of the unique serial number in the
    /// signature row, where the chip has one.
    pub(crate) serial_number: Option<(u32, u32)>,
    /// The parameters of the chip's datasheet that are checked.
    pub(crate) parameters: Vec<desc::Parameter>,
    /// What the pads drive through.
    pub(crate) outputs: desc::Outputs,
    /// How many words an interrupt vector takes: one or two.
    pub(crate) vector_words: u32,
    /// The size of the boot loader section in words, by the value of the BOOTSZ
    /// fuses. Empty on a chip without one.
    pub(crate) boot_words: Vec<u32>,
    /// Whether the chip has SPH.
    pub(crate) sph: bool,
    /// The bits of EIND that exist, or 0 where the chip has no EIND.
    pub(crate) eind_mask: u8,
    /// The bits of RAMPZ that exist, or 0 where the chip has no RAMPZ.
    pub(crate) rampz_mask: u8,
    pub(crate) ports: Vec<PlannedPort>,
    /// The thresholds of the ports' inputs, by supply, as
    /// [`Nets::read`](microsim_core::sim::net::Nets::read) takes them.
    pub(crate) thresholds: Vec<(f64, Thresholds)>,
    /// The thresholds of the RESET pin's input while it is RESET, as
    /// `thresholds` are given.
    pub(crate) reset_thresholds: Vec<(f64, Thresholds)>,
    /// The thresholds of XTAL1 as the input of a clock, as `thresholds` are
    /// given.
    pub(crate) xtal1_thresholds: Vec<(f64, Thresholds)>,
    pub(crate) models: Vec<Planned>,
    /// The pin that carries the chip's RESET signal, if a pin does.
    pub(crate) reset_pin: Option<SignalPin>,
    /// XTAL1, the input of its crystal oscillator and of an external clock.
    pub(crate) xtal1: SignalPin,
    /// XTAL2, the output of its crystal oscillator, if it has one.
    pub(crate) xtal2: Option<SignalPin>,
    /// The port pin that carries HWB, which selects the boot loader as a
    /// reset ends while the HWBE fuse is programmed, if a pin does.
    pub(crate) hwb: Option<Pin>,
    /// The pins of the JTAG interface, if the chip has one.
    pub(crate) jtag: Option<JtagPins>,
    /// The clock sources its CKSEL fuses select from.
    pub(crate) clocks: fuses::Clocks,
    /// The bits that OSCCAL has.
    pub(crate) osccal_bits: u8,
    /// The sleep modes besides idle, each with the vectors that wake the
    /// chip from it, a bit each.
    pub(crate) sleep_modes: Vec<(Mode, u64)>,
    /// The peripherals whose clocks the power reduction registers stop.
    pub(crate) power: PowerReduction,
    /// The pin with the erratum of [`crate::ulp_erratum`], with what a finding
    /// says of it.
    pub(crate) needs_ulp: Option<(Pin, &'static str)>,
}

/// A non-volatile memory in the data space, which reads it there: DS40002060A
/// section 6.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Mapped {
    pub nvm: Nvm,
    /// Its first address.
    pub start: u16,
    /// Its bytes.
    pub size: u16,
}

/// The non-volatile memories that a data space may have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Nvm {
    Flash,
    /// The lock bits, in the lowest byte.
    Locks,
    /// The fuses, in the lowest byte.
    Configuration,
    /// The RC oscillator's calibration, in the lowest byte.
    Calibration,
    /// The signature.
    DeviceId,
}

/// The names of the memories in the descriptions.
const MAPPED: [(&str, Nvm); 5] = [
    ("mapped_flash", Nvm::Flash),
    ("mapped_lock_bits", Nvm::Locks),
    ("mapped_configuration", Nvm::Configuration),
    ("mapped_calibration", Nvm::Calibration),
    ("mapped_device_id", Nvm::DeviceId),
];

/// The peripherals whose clocks the power reduction registers stop, and what
/// belongs to each.
#[derive(Debug, Default)]
pub(crate) struct PowerReduction {
    pub gated: Vec<Gated>,
    /// Whether PRR has the bits PRE, through which firmware controls a boost
    /// converter.
    pub boost: bool,
    /// The first address of the I/O space.
    io_start: u16,
    /// For each byte of the I/O space up to SRAM, whose register it is, as an
    /// index into `gated`.
    registers: Vec<Option<u8>>,
    /// For each vector, whose it is, as an index into `gated`.
    vectors: Vec<Option<u8>>,
}

/// A peripheral whose clock a bit of the power reduction registers stops.
#[derive(Debug)]
pub(crate) struct Gated {
    pub name: String,
    pub bit: power::Bit,
}

impl PowerReduction {
    /// Take the gates of the chip's peripherals from its description, which
    /// has the ones without a model too.
    fn new(chip: &Chip, io_start: u16, ram_start: u16) -> Result<Self, Error> {
        let mut power = PowerReduction {
            gated: Vec::new(),
            boost: chip.peripherals.iter().flat_map(|p| &p.registers).any(|register| {
                register.name == "PRR" && register.fields.iter().any(|field| field.name == "PRE")
            }),
            io_start,
            registers: vec![None; usize::from(ram_start - io_start)],
            vectors: vec![None; u64::BITS as usize],
        };
        for peripheral in &chip.peripherals {
            let Some(gate) = &peripheral.gate else { continue };
            let name = &peripheral.name;
            let first = match &gate.register[..] {
                "PRR" | "PRR0" => 0,
                "PRR1" => 8,
                other => return unsupported(format!("{name}'s clock is stopped by {other}")),
            };
            if gate.on_when_set || !gate.on_at_reset || gate.bit >= 8 {
                return unsupported(format!("{name}'s clock is not one that a set bit stops"));
            }
            let index = Some(power.gated.len() as u8);
            power.gated.push(Gated { name: name.clone(), bit: first + gate.bit as u8 });
            for register in &peripheral.registers {
                let start = (register.address - u32::from(io_start)) as usize;
                power.registers[start..][..register.size as usize / 8].fill(index);
            }
            for interrupt in &peripheral.interrupts {
                if let Some(vector) = power.vectors.get_mut(interrupt.number as usize) {
                    *vector = index;
                }
            }
        }
        Ok(power)
    }

    /// The bits that the registers have, PRR0's from 0 and PRR1's from 8.
    pub fn bits(&self) -> u16 {
        self.gated.iter().fold(0, |bits, gated| bits | 1 << gated.bit)
    }

    /// The peripheral with the register at the data-space address `addr`, if
    /// its clock can be stopped.
    pub fn with_register(&self, addr: u16) -> Option<&Gated> {
        let index = usize::from(addr.checked_sub(self.io_start)?);
        self.registers.get(index)?.map(|index| &self.gated[usize::from(index)])
    }

    /// The peripheral that requests the interrupt `vector`, if its clock can be
    /// stopped.
    pub fn with_vector(&self, vector: u32) -> Option<&Gated> {
        self.vectors.get(vector as usize)?.map(|index| &self.gated[usize::from(index)])
    }
}

/// The pin that carries a signal of the chip's own, such as RESET.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SignalPin {
    /// A port pin, which the port has while the fuses give the signal none.
    Port(Pin),
    /// A pin of its own, named like the signal.
    Dedicated,
}

impl SignalPin {
    pub fn on_port(self) -> Option<Pin> {
        match self {
            SignalPin::Port(pin) => Some(pin),
            SignalPin::Dedicated => None,
        }
    }
}

/// The pins of a JTAG interface, which it takes from their port while it
/// is enabled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct JtagPins {
    pub tck: Pin,
    pub tms: Pin,
    pub tdi: Pin,
    pub tdo: Pin,
}

/// A pin, by its port and bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub port: char,
    pub bit: u8,
}

/// An I/O port: PINx, with DDRx and PORTx after it.
#[derive(Debug)]
pub(crate) struct PlannedPort {
    pub name: String,
    pub letter: char,
    pub pinx: u16,
    /// PUEx, which enables the pull-ups in place of PORTx on a chip that has
    /// it.
    pub pue: Option<u16>,
    /// Which bits have a pad on the chip.
    pub pins: u8,
    /// Which of them have a pin on the part's package.
    pub packaged: u8,
}

/// A peripheral with a model, and the addresses it claims.
#[derive(Debug)]
pub(crate) struct Planned {
    pub name: String,
    pub addresses: Vec<u16>,
    pub model: Model,
}

/// The pins of a USART's hardware flow control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlowPins {
    pub rts: Pin,
    pub cts: Pin,
    /// Whether the USART makes RTS an output and CTS an input whatever DDRx
    /// says, as Atmel-7799E table 12-10 has it. Otherwise the program sets
    /// DDRx: Atmel-7766J section 18.11.5.
    pub override_direction: bool,
}

/// What a bit of PORTCR does, to the port of a letter or to a pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PortControl {
    /// PUDx.
    PullUpDisable(char),
    /// BBMx.
    BreakBeforeMake(char),
    /// ADCnD, for the pin of ADCn.
    InputDisable(Pin),
}

#[derive(Debug)]
pub(crate) enum Model {
    Timer8 {
        layout: Layout,
        vectors: timer8::Vectors,
        kind: timer8::Kind,
        /// The external clock input, Tn, where the timer has one.
        t: Option<Pin>,
        /// The pins of the compare units' outputs, OCnA and OCnB, where
        /// they have one.
        outputs: [Option<Pin>; 2],
        /// TOSC1 and TOSC2, the pins of Timer/Counter2's oscillator.
        tosc: Option<[Pin; 2]>,
        /// The other timers of the prescaler that TCCRnB's PSR resets, each by
        /// the address of one of its registers, where it has the bit.
        sharing: Option<Vec<u16>>,
    },
    Timer16 {
        layout: Layout,
        vectors: timer16::Vectors,
        /// The compare units, two or three.
        channels: usize,
        icp: Pin,
        /// The external clock input, Tn, where the timer has one.
        t: Option<Pin>,
        /// The pins of the compare units' outputs, OCnA to OCnC, where
        /// they have one.
        outputs: [Option<Pin>; 3],
        /// Those that REMAP in GTCCR moves it to, where it can.
        alternative: Option<Timer16Pins>,
        /// Whether its outputs have their pins before those of another timer
        /// and XCK. Where no timer's do, both driving a pin is a contention.
        outranks: bool,
    },
    FastTimer {
        layout: Layout,
        vectors: fast_timer::Vectors,
        /// The pin of each output, in the order of [`fast_timer::PINS`].
        outputs: [Option<Pin>; 4],
    },
    /// Timer/Counter0 of the ATtiny261A family, and Timer/Counter1 of the
    /// ATtiny40.
    Timer8Or16 {
        kind: timer8_16::Kind,
        layout: Layout,
        vectors: timer8_16::Vectors,
        icp: Pin,
        t: Option<Pin>,
    },
    Timer10 {
        layout: Layout,
        vectors: timer10::Vectors,
        /// The pins of the outputs in the order of `timer10::PINS`, /OC4A,
        /// OC4A, /OC4B, OC4B, /OC4D and OC4D, where they have one.
        outputs: [Option<Pin>; 6],
        /// The vector of the fault protection, and the pin that triggers it,
        /// where the unit is modelled.
        protection: Option<(u32, Pin)>,
    },
    Usb {
        kind: usb::Kind,
        layout: Layout,
        vectors: usb::Vectors,
        dpram: usb::endpoints::Dpram,
        /// Whether the part's package has the VBUS pad.
        vbus: bool,
    },
    Usart {
        layout: Layout,
        vectors: usart::Vectors,
        /// The vector of start frame detection, on a USART that has it.
        start: Option<u32>,
        /// Whether SBI and CBI change a bit of its registers.
        bit_access: bool,
        txd: Pin,
        rxd: Pin,
        /// The pins of TXD and RXD that REMAP moves it to, where it can.
        alternative: Option<[Pin; 2]>,
        xck: Pin,
        /// On a USART with hardware flow control.
        flow: Option<FlowPins>,
    },
    Spi {
        layout: Layout,
        vector: u32,
        /// The pins of SS, SCK, MOSI and MISO.
        ss: Pin,
        sck: Pin,
        mosi: Pin,
        miso: Pin,
        /// Those that REMAP moves it to, where it can, in the same order.
        alternative: Option<[Pin; 4]>,
    },
    /// The LIN and UART controller.
    Lin {
        layout: Layout,
        vectors: lin::Vectors,
        txd: Pin,
        rxd: Pin,
    },
    /// The timers' output compare pin multiplexer, with TOCC0 on, or TCCR1D.
    Tocpm {
        layout: Layout,
        /// The timers whose outputs it has.
        timers: &'static [&'static str],
        pins: [Pin; tocpm::CHANNELS],
        /// Whether the outputs of a USART come before the timers' on a pin that
        /// has both.
        after_usart: bool,
    },
    /// REMAP, by each bit it has as a mask, with a register of the peripheral
    /// whose pins it selects.
    Remap {
        bits: Vec<(u8, u16)>,
    },
    Twi {
        layout: Layout,
        vector: u32,
        /// The pins of SCL and SDA.
        scl: Pin,
        sda: Pin,
        /// Whether another interrupt that wakes the chip aborts the receiving
        /// of an address.
        wake_aborts: bool,
        /// Whether it has TWHSR.
        high_speed: bool,
    },
    /// The TWI that is a slave only.
    TwiSlave {
        layout: Layout,
        vector: u32,
        /// Whether TWSCRB has TWHNM.
        has_twhnm: bool,
        /// The pins of SCL and SDA.
        scl: Pin,
        sda: Pin,
    },
    Wdt {
        layout: Layout,
        kind: wdt::Kind,
        vector: u32,
    },
    /// The VCC level monitor.
    Vlm {
        vector: u32,
    },
    System {
        layout: Layout,
        /// Whether the chip has a clock switch, whose registers the layout
        /// has too.
        clock_switch: bool,
        /// Which of CLKCR and CLKSR the chip has, if one, which the layout has
        /// too.
        clkcr: Option<clkcr::Kind>,
        /// Whether the chip has CLKCSR and CLKSELR, which the layout has then.
        clkcsr: bool,
        /// Whether the chip has a PLL, whose registers the layout has too.
        pll: Option<pll::Kind>,
        /// Whether the chip has the ATtiny85's PLL, whose register the layout
        /// has too.
        fast_pll: bool,
        /// Which bits MCUCR has.
        control: Control,
        /// A register of the external interrupts, where MCUCR has the sense
        /// control of INT0.
        exint: Option<u16>,
    },
    Gpior {
        layout: Layout,
    },
    /// PORTCR, by each bit it has as a mask.
    Portcr {
        bits: Vec<(u8, PortControl)>,
    },
    /// CCP, which protects registers of other models.
    Ccp {
        /// Whether it has the signature of self-programming.
        has_spm: bool,
    },
    /// RAMAR and RAMDR, by their addresses.
    RamInterface {
        ramar: u16,
        ramdr: u16,
    },
    Gtccr {
        /// The bits it has.
        bits: u8,
        timers: gtccr::Timers,
        /// Whether it has REMAP, in the place of PSRASY.
        has_remap: bool,
    },
    Spm {
        layout: Layout,
        flash: spm::Flash,
    },
    Exint {
        layout: Layout,
        vectors: exint::Vectors,
        int: [Option<Pin>; exint::INTS],
        /// The pins of the pin change interrupts, by the group times eight plus
        /// the bit in PCMSKx, which is n of PCINTn but on the ATtiny2313A.
        pcint: Vec<(u32, Pin)>,
        /// The INTn, a bit each, whose edges only a running clkI/O detects.
        synchronous: u8,
        /// Where GIMSK and GIFR have their bits.
        bits: exint::General,
        /// Whether it has GIMSK, and MCUCR the sense control of INT0.
        general: bool,
    },
    Usi {
        layout: Layout,
        vectors: usi::Vectors,
        /// Its sets of pins, of which USIPOS selects one where there are two.
        pins: Vec<usi::Pins>,
    },
    Eeprom {
        layout: Layout,
        vector: u32,
        size: usize,
        eear_bits: u16,
    },
    /// The analog comparator, where it does not share the ADC's multiplexer.
    Ac {
        layout: Layout,
        vector: u32,
        /// The pin of AIN0, and those of AIN1 on, which ACMUX selects from
        /// where there are several.
        ain0: Pin,
        negatives: Vec<Pin>,
        /// Whether ACBG selects a bandgap reference.
        has_acbg: bool,
    },
    /// The ADC, with the analog comparator, which shares its multiplexer.
    Adc {
        layout: Layout,
        vector: u32,
        kind: adc::Kind,
        /// The pins of its channels from ADC0 on, or `None` for one that the
        /// chip or the part's package has no pin for.
        inputs: Vec<Option<SignalPin>>,
        /// The comparator's vector, and the pins of AIN0 to AIN2, of which
        /// every chip has the first.
        comparator: u32,
        /// The vector of a second comparator, whose pins `ain` has after the
        /// first's.
        second: Option<u32>,
        ain: Vec<Pin>,
        /// The port pin that AREF shares, if it does.
        aref: Option<Pin>,
        /// The pin of the comparator's output, if it has one.
        aco: Option<Pin>,
    },
    Xmem {
        layout: Layout,
        /// The pins of AD0 to AD7, A8 to A15, ALE, RD and WR.
        ad: [Pin; 8],
        a: [Pin; 8],
        ale: Pin,
        rd: Pin,
        wr: Pin,
        /// The first address of external memory, after SRAM. External
        /// memory goes on to the end of the data space.
        external: u16,
    },
}

/// The fuse that enables self-programming, in the descriptions.
pub(crate) const SELFPROGEN: &str = "SELFPROGEN";

/// The second set of pins of a 16-bit timer with two compare units, ICPn, Tn,
/// OCnA and OCnB.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Timer16Pins {
    pub icp: Pin,
    pub t: Pin,
    pub outputs: [Pin; 2],
}

#[cfg(test)]
mod tests;

fn unsupported<T>(why: impl Into<String>) -> Result<T, Error> {
    Err(Error::Unsupported(why.into()))
}

impl Device {
    /// The names of the port pins that the part's package has, such as `"PB5"`.
    pub(crate) fn pads(&self) -> Vec<String> {
        let names = |&PlannedPort { letter, packaged, .. }: &PlannedPort| {
            let bits = (0..8).filter(move |bit| packaged & 1 << bit != 0);
            bits.map(move |bit| format!("P{letter}{bit}"))
        };
        self.ports.iter().flat_map(names).collect()
    }

    /// Work out a chip from its description, for the part named `part`,
    /// such as `"ATmega328P-AU"`.
    ///
    /// A chip keeps a `&'static Device`, for the names in its faults. To
    /// build chips from a device made at run time, leak it once with
    /// `Box::leak`.
    ///
    /// It is of the newest silicon revision that the description lists.
    pub fn new(chip: &Chip, part: &str) -> Result<Device, Error> {
        let Some((newest, older)) = chip.revisions.split_last() else {
            return Device::plan(chip, part);
        };
        let as_revision = |name: &str| {
            let mut device = Device::plan(&chip_as(chip, name), part)?;
            device.revision = Some(name.to_owned());
            device.errata = Errata::of(&chip.name, name);
            Ok(device)
        };
        let older = older.iter().map(|revision| as_revision(&revision.name));
        let older = older.collect::<Result<_, Error>>()?;
        Ok(Device { older, ..as_revision(&newest.name)? })
    }

    fn plan(chip: &Chip, part: &str) -> Result<Device, Error> {
        let mut planner = Planner::new(chip, part)?;
        for (kind, plan) in MODELS {
            for peripheral in chip.peripherals.iter().filter(|p| p.kind == kind) {
                plan(&mut planner, peripheral)?;
            }
        }
        gtccr_plan(&mut planner)?;
        prescaler_plan(&mut planner)?;
        remap_plan(&mut planner)?;
        planner.finish()
    }

    /// Whether calls, returns and interrupts move the program counter as
    /// three bytes: the flash is larger than a 16-bit program counter
    /// reaches. DS40002211A section 7.6: two bytes on the ATmega1280's 64K
    /// words, three on the ATmega2560's 128K.
    pub(crate) fn three_byte_pc(&self) -> bool {
        self.flash_words > PC16_WORDS
    }

    /// Whether the core has JMP and CALL: a chip that has them has room for a
    /// JMP in each vector. DS40002269A chapter 23 and table 9-1 have neither
    /// JMP nor CALL, and vectors of one word, as RJMP reaches the whole flash.
    pub(crate) fn long_jumps(&self) -> bool {
        self.vector_words == 2
    }

    /// The name of the instruction set, such as `"AVRe+"`.
    pub(crate) fn instructions(&self) -> &'static str {
        self.instructions.name
    }

    /// Whether the core has the multiply instructions: AVRe+ does, AVRe does
    /// not.
    pub(crate) fn multiply(&self) -> bool {
        self.instructions.multiply
    }

    /// Whether the chip has an EEPROM.
    pub(crate) fn has_eeprom(&self) -> bool {
        self.models.iter().any(|planned| matches!(planned.model, Model::Eeprom { .. }))
    }

    /// Whether the chip has the fuse `name`, such as `"JTAGEN"`.
    pub fn has_fuse(&self, name: &str) -> bool {
        fuses::find(self, name).is_some()
    }

    /// Whether the chip can change its clock source while it runs.
    pub(crate) fn changes_clock(&self) -> bool {
        self.models.iter().any(|planned| {
            matches!(
                planned.model,
                Model::System { clock_switch: true, .. }
                    | Model::System { clkcr: Some(_), .. }
                    | Model::System { clkcsr: true, .. }
            )
        })
    }

    /// Whether the chip has an ADC of `kind`.
    pub(crate) fn has_adc(&self, kind: adc::Kind) -> bool {
        self.models
            .iter()
            .any(|planned| matches!(planned.model, Model::Adc { kind: its, .. } if its == kind))
    }

    /// Whether the chip has a watchdog with a model.
    pub(crate) fn has_watchdog(&self) -> bool {
        self.models.iter().any(|planned| matches!(planned.model, Model::Wdt { .. }))
    }

    /// The name of the I/O register at a data-space address, if there is
    /// one. A register of two bytes is named by its bytes, as in the
    /// datasheet's register summary: `UBRR0L` and `UBRR0H`.
    pub(crate) fn io_name(&self, addr: u16) -> Option<&str> {
        let index = usize::from(addr.checked_sub(self.io_start)?);
        self.io_names.get(index)?.as_deref()
    }
}

/// How a model takes a peripheral of its kind.
type Plan = fn(&mut Planner, &desc::Peripheral) -> Result<(), Error>;

/// The models, by the kind they model. The ports come first: other models
/// take pins over.
const MODELS: [(&str, Plan); 46] = [
    ("port", port_plan),
    ("jtag", jtag_plan),
    ("xmem", xmem_plan),
    ("exint", exint_plan),
    ("eeprom", eeprom_plan),
    ("adc", adc_plan),
    ("adc_single_ended", adc_plan),
    ("adc_bipolar", adc_plan),
    ("adc_polarity", adc_plan),
    ("adc_internal", adc_plan),
    ("adc_gain", adc_plan),
    ("adc_two_comparators", adc_plan),
    ("adc_28_channels", adc_plan),
    ("adc_12_channels", adc_plan),
    ("adc_xref", adc_plan),
    ("adc_battery", adc_plan),
    ("adc_8_bits", adc_plan),
    ("adc_8_channels", adc_plan),
    ("adc_4_references", adc_plan),
    ("ac", ac_plan),
    ("ac_pins", ac_plan),
    ("tc8", timer8_plan),
    ("tc8_async", timer8_async_plan),
    ("tc8_async_one_unit", timer8_one_unit_plan),
    ("tc8_compare", timer8_compare_plan),
    ("tc8_16", timer8_16_plan),
    ("tc16", timer16_plan),
    ("tc16_8_outputs", timer16_8_outputs_plan),
    ("tc10", timer10_plan),
    ("tc10_protected", timer10_protected_plan),
    ("tc8_fast", fast_timer_plan),
    ("tocpm", tocpm_plan),
    ("usart", usart_plan),
    ("lin", lin_plan),
    ("spi", spi_plan),
    ("twi", twi_plan),
    ("twi_slave", twi_slave_plan),
    ("usi", usi_plan),
    ("wdt", wdt_plan),
    ("vlm", vlm_plan),
    ("usb_device", usb_plan),
    ("usb_controller", usb_controller_plan),
    ("pll", pll_plan),
    ("usb_pll", usb_pll_plan),
    ("fast_pll", fast_pll_plan),
    ("cpu", cpu_plan),
];

fn port_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let Some(letter) = peripheral.n.as_deref().and_then(single_char) else {
        return unsupported(format!("{name} has no letter"));
    };
    // PINx reads the pins. DDRx and PORTx start clear (`gpio.rs`).
    let registers = [("PIN", None), ("DDR", Some(0)), ("PORT", Some(0))]
        .map(|(register, reset)| (format!("{register}{letter}"), reset));
    let registers = planner.claim(peripheral, name, &registers)?;
    let pinx = registers[0];
    if registers != [pinx, pinx + 1, pinx + 2] {
        return unsupported(format!("{name}'s registers are not PINx, DDRx and PORTx in a row"));
    }
    let pue = format!("PUE{letter}");
    let pue = has_register(peripheral, &pue)
        .then(|| planner.claim(peripheral, name, &[(pue, Some(0))]))
        .transpose()?
        .map(|addresses| addresses[0]);
    let (mut pins, mut packaged) = (0, 0);
    for pad in &planner.chip.pads {
        let Some(port) = pad.port.as_ref().filter(|port| port.peripheral == *name) else {
            continue;
        };
        if port.bit >= 8 {
            return unsupported(format!("{name} has a pin {}", pad.name));
        }
        if !pad.checked {
            return unsupported(format!("pad {} is not checked", pad.name));
        }
        pins |= 1 << port.bit;
        if planner.packaged.contains(&pad.name) {
            packaged |= 1 << port.bit;
        }
    }
    planner.ports.push(PlannedPort { name: name.clone(), letter, pinx, pue, pins, packaged });
    Ok(())
}

/// The JTAG interface, of which only the TAP controller's Test-Logic-Reset
/// state is modelled (`jtag.rs`). It claims no registers: OCDR, which the
/// on-chip debug system has, stays a fault.
fn jtag_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    if !peripheral.checked {
        return unsupported(format!("peripheral {} is not checked", peripheral.name));
    }
    if planner.jtag.is_some() {
        return unsupported("there are two JTAG interfaces");
    }
    let [tck, tms, tdi, tdo] =
        ["TCK", "TMS", "TDI", "TDO"].map(|signal| planner.signal(peripheral, signal));
    planner.jtag = Some(JtagPins { tck: tck?, tms: tms?, tdi: tdi?, tdo: tdo? });
    Ok(())
}

/// The external interrupts INT0 to INT7 and the pin change interrupts in up
/// to four groups of eight, those the description has vectors for.
fn exint_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let has = |vector: &str| peripheral.interrupts.iter().any(|interrupt| interrupt.name == vector);
    let mut vectors = exint::Vectors { int: [None; exint::INTS], pcint: [None; exint::GROUPS] };
    for (n, vector) in vectors.int.iter_mut().enumerate() {
        if has(&format!("INT{n}")) {
            *vector = Some(planner.vector(peripheral, &format!("INT{n}"))?);
        }
    }
    for (group, vector) in vectors.pcint.iter_mut().enumerate() {
        if has(&format!("PCINT{group}")) {
            *vector = Some(planner.vector(peripheral, &format!("PCINT{group}"))?);
        }
    }
    if has("PCINT") {
        let vector = planner.vector(peripheral, "PCINT")?;
        vectors.pcint[..3].fill(Some(vector));
    }
    let general = peripheral.registers.iter().any(|register| register.name == "GIMSK");
    if general && vectors.int[2..].iter().any(Option::is_some) {
        return unsupported(format!("{name} has GIMSK for more than INT0 and INT1"));
    }
    let bits =
        if general { general_bits(peripheral, &vectors)? } else { exint::General::of(&vectors) };
    // One group, with a mask of another name than where there are several.
    let has_pcmsk = has_register(peripheral, "PCMSK");
    let registers = exint::registers(&vectors, general, has_pcmsk);
    let (layout, addresses) = planner.layout(peripheral, name, &registers)?;
    let mut int = [None; exint::INTS];
    for (n, pin) in planner.signals(peripheral, "INT")? {
        if vectors.int.get(n as usize).copied().flatten().is_none() {
            return unsupported(format!("{name} has a pin for INT{n}, but no vector"));
        }
        int[n as usize] = Some(pin);
    }
    if let Some(n) = (0..exint::INTS).find(|&n| vectors.int[n].is_some() && int[n].is_none()) {
        return unsupported(format!("{name} has a vector for INT{n}, but no pin"));
    }
    let mut pcint = Vec::new();
    for (index, pin) in planner.signals(peripheral, "PCINT")? {
        // PCINT12 on are a group of their own: see `exint::Vectors::is_joined`.
        let apart = if vectors.is_joined() && index >= 12 { 8 } else { 0 };
        let place = pcint_place(peripheral, index) + apart;
        let group = place as usize / 8;
        if vectors.pcint.get(group).copied().flatten().is_none() {
            return unsupported(format!("{name} has PCINT{index}, but no vector PCINT{group}"));
        }
        pcint.push((place, pin));
    }
    // What wakes the chip while clkI/O is stopped: "For INT7:4, only level
    // interrupt" in note 3 of DS40002211A table 11-1, with the same for the
    // ATmega32U4's INT6 in Atmel-7766J table 7-1 and for INT7:4 in
    // Atmel-7799E table 9-1. Note 1 of DS40002269A table 7-1 has it of the
    // ATtiny84A's INT0.
    let synchronous = match peripheral.variant.as_deref() {
        Some("synchronous_edges") => 0b1111_0011,
        _ => 0b1111_0000,
    };
    planner.add(
        name,
        addresses,
        Model::Exint { layout, vectors, int, pcint, synchronous, bits, general },
    );
    Ok(())
}

/// Where GIMSK and GIFR have the bits of the interrupts `vectors`, by their
/// fields, if the description names those.
fn general_bits(
    peripheral: &desc::Peripheral,
    vectors: &exint::Vectors,
) -> Result<exint::General, Error> {
    let name = &peripheral.name;
    let fields = |register: &str| {
        let found = peripheral.registers.iter().find(|found| found.name == register);
        found.map_or(&[][..], |found| &found.fields[..])
    };
    let (enable, flags) = (fields("GIMSK"), fields("GIFR"));
    if enable.is_empty() && flags.is_empty() {
        return Ok(exint::General::of(vectors));
    }
    let mask = |fields: &[desc::Field], bit: String| {
        let found = fields.iter().find(|field| field.name == bit);
        match found.map(desc::Field::mask) {
            Some(mask) if mask.is_power_of_two() && mask < 1 << 8 => Ok(mask as u8),
            _ => unsupported(format!("{name} has GIMSK or GIFR without one bit {bit}")),
        }
    };
    let int0 = mask(enable, "INT0".to_owned())?;
    if mask(flags, "INTF0".to_owned())? != int0 || vectors.int[1].is_some() {
        return unsupported(format!("{name} has INT0 and INTF0 apart, or INT1, with named bits"));
    }
    let (mut pcie, mut pcif) = ([0; exint::GROUPS], [0; exint::GROUPS]);
    for group in (0..exint::GROUPS).filter(|&group| vectors.pcint[group].is_some()) {
        pcie[group] = mask(enable, format!("PCIE{group}"))?;
        pcif[group] = mask(flags, format!("PCIF{group}"))?;
    }
    Ok(exint::General { int0: int0.trailing_zeros() as u8, pcie, pcif })
}

/// The group of PCINT`index` times eight plus its bit in the group's PCMSKx: of
/// the field with its name, or `index` where the description names none.
///
/// The ATtiny2313A has PCINT11 in bit 0 of PCMSK2 (doc8246B section 9.3.4).
fn pcint_place(peripheral: &desc::Peripheral, index: u32) -> u32 {
    let name = format!("PCINT{index}");
    let named = (0..exint::GROUPS as u32).find_map(|group| {
        let mask = format!("PCMSK{group}");
        let register = peripheral.registers.iter().find(|register| register.name == mask)?;
        let field = register.fields.iter().find(|field| field.name == name)?;
        Some(group * 8 + field.mask().trailing_zeros())
    });
    named.unwrap_or(index)
}

/// The external memory interface, which has the data space from the end of
/// SRAM on. DS40002211A section 9.1.
fn xmem_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (layout, addresses) = planner.layout(peripheral, name, &xmem::REGISTERS)?;
    let mut ad = Vec::new();
    let mut a = Vec::new();
    for bit in 0..8 {
        ad.push(planner.signal(peripheral, &format!("AD{bit}"))?);
        a.push(planner.signal(peripheral, &format!("A{}", bit + 8))?);
    }
    let [ale, rd, wr] = ["ALE", "RD", "WR"].map(|signal| planner.signal(peripheral, signal));
    let Some(external) = planner.ram_end.checked_add(1) else {
        return unsupported("an external memory interface with SRAM to the end of the data space");
    };
    let model = Model::Xmem {
        layout,
        ad: ad.try_into().expect("eight"),
        a: a.try_into().expect("eight"),
        ale: ale?,
        rd: rd?,
        wr: wr?,
        external,
    };
    planner.add(name, addresses, model);
    Ok(())
}

/// The EEPROM, which the description has as a memory of its own.
fn eeprom_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (start, size) = planner.memory("eeprom", "eeprom")?;
    if start != 0 || !size.is_power_of_two() || size > 0x1_0000 {
        return unsupported(format!("EEPROM of {size:#x} bytes from {start:#x}"));
    }
    // EEARL alone where one byte addresses it all, DS40002307A section 5.5.1,
    // which doc8246B section 5.4.1 calls EEAR.
    let is_byte = |register: &desc::Register| register.name == "EEAR" && register.size == 8;
    let eear = if has_register(peripheral, "EEARL") {
        Eeprom::EEARL
    } else if peripheral.registers.iter().any(is_byte) {
        ModelledRegister { name: "EEAR", ..Eeprom::EEARL }
    } else {
        Eeprom::EEAR
    };
    let registers = [eear, Eeprom::EEDR, Eeprom::EECR];
    let (layout, addresses) = planner.layout(peripheral, name, &registers)?;
    let vector = planner.vector_of(peripheral, &["EE_READY", "EE_RDY"])?;
    // The bits of EEAR that reset undefined are those that can be written.
    let eear_bits = undefined_bits(planner.register(peripheral, eear.name)?);
    let mask = (size - 1) as u16;
    if eear_bits & mask != mask {
        return unsupported(format!("EEAR has the bits {eear_bits:#x}, too few for {size} bytes"));
    }
    let model = Model::Eeprom { layout, vector, size: size as usize, eear_bits };
    planner.add(name, addresses, model);
    Ok(())
}

/// Which ADC `peripheral` is, whose comparator has as many pins for its inputs
/// as `inputs`.
fn adc_kind(peripheral: &desc::Peripheral, inputs: usize) -> adc::Kind {
    let has_didr2 = peripheral.registers.iter().any(|register| register.name == "DIDR2");
    match (&peripheral.kind[..], has_didr2, inputs) {
        ("adc_single_ended", ..) => adc::Kind::Attiny13,
        ("adc_bipolar", ..) => adc::Kind::Attiny24,
        ("adc_polarity", ..) => adc::Kind::Attiny25,
        ("adc_internal", ..) => adc::Kind::Attiny48,
        ("adc_gain", ..) => adc::Kind::Attiny261,
        ("adc_two_comparators", ..) => adc::Kind::Attiny441,
        ("adc_28_channels", ..) => adc::Kind::Attiny828,
        ("adc_12_channels", true, _) => adc::Kind::Attiny1634,
        ("adc_12_channels", false, _) => adc::Kind::Attiny40,
        ("adc_8_channels", ..) => adc::Kind::Attiny20,
        ("adc_xref", ..) => adc::Kind::Attiny167,
        ("adc_battery", ..) => adc::Kind::Attiny43,
        ("adc_8_bits", ..) => adc::Kind::Attiny10,
        ("adc_4_references", ..) => adc::Kind::Attiny102,
        (_, true, 2..) => adc::Kind::Atmega640,
        (_, true, _) => adc::Kind::Atmega16u4,
        (_, false, _) => adc::Kind::Atmega48,
    }
}

/// The ADC of the ATmega640 family (DS40002211A chapter 26), that of the
/// ATmega48 family (DS40002061B chapter 24), which has no DIDR2, or that of the
/// ATmega16U4/32U4 (Atmel-7766J chapter 24), whose comparator has no AIN1, or
/// that of the ATtiny24A (DS40002269A chapter 16) or ATtiny25 (doc2586Q chapter
/// 17) family, of the ATtiny13A (DS40002307A chapter 14) or of the ATtiny48 and
/// 88 (doc8008H chapter 17), or that of the ATtiny5 and 10 (DS40002060A chapter
/// 14) or of the ATtiny102 and 104 (doc42505D chapter 19).
///
/// With it comes the analog comparator, the peripheral of kind `ac` or
/// `ac_pins`, which shares its multiplexer (DS40002211A section 25.1,
/// DS40002061B section 23.2, Atmel-7766J section 23.2).
fn adc_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let chip = planner.chip;
    let Some(ac) = chip.peripherals.iter().find(|p| matches!(&p.kind[..], "ac" | "ac_pins")) else {
        return unsupported(format!("{} has no analog comparator for {name}", chip.name));
    };
    let two = peripheral.kind == "adc_two_comparators";
    let ain = if two {
        let pins = ["AIN00", "AIN01", "AIN10", "AIN11"].map(|signal| planner.signal(ac, signal));
        pins.into_iter().collect::<Result<_, _>>()?
    } else {
        let mut ain = vec![planner.signal(ac, "AIN0")?];
        for signal in ["AIN1", "AIN2"] {
            ain.extend(planner.optional_pin(ac, signal)?);
        }
        ain
    };
    let kind = adc_kind(peripheral, ain.len());
    let mut inputs = Vec::new();
    for channel in 0..kind.pins() {
        if !kind.has_pin(channel) {
            inputs.push(None);
            continue;
        }
        let signal = format!("ADC{channel}");
        let carries =
            |f: &desc::Function| f.peripheral.as_ref() == Some(name) && f.signal == signal;
        if !chip.pads.iter().any(|pad| pad.functions.iter().any(carries)) {
            return unsupported(format!("no pad of {} carries {name}'s {signal}", chip.name));
        }
        inputs.push(planner.pin_signal(Some(name), &signal)?);
    }
    let compares = match kind {
        // Those of the ATtiny167 are in the ADC's DIDR0.
        adc::Kind::Attiny13
        | adc::Kind::Attiny24
        | adc::Kind::Attiny25
        | adc::Kind::Attiny43
        | adc::Kind::Attiny10
        | adc::Kind::Attiny167 => &comparator::WITHOUT_DIDR1[..],
        adc::Kind::Attiny261 => &comparator::WITH_ACSRB[..],
        adc::Kind::Attiny441 => &comparator::TWO[..],
        // The ADC has its DIDR1, or the DIDR0 of the ATtiny20, 40 and 102 is
        // for its inputs too.
        adc::Kind::Attiny828
        | adc::Kind::Attiny1634
        | adc::Kind::Attiny20
        | adc::Kind::Attiny40
        | adc::Kind::Attiny102 => &comparator::WITH_ACSRB[..2],
        _ => &comparator::WITH_ADC[..],
    };
    let parts = [(peripheral, kind.registers()), (ac, compares)];
    let (layout, addresses) = planner.layout_of(name, &parts)?;
    let vector = planner.vector(peripheral, "ADC")?;
    let comparator = planner.vector_of(ac, &["ANALOG_COMP", "ANA_COMP", "ANA_COMP0"])?;
    let second = two.then(|| planner.vector(ac, "ANA_COMP1")).transpose()?;
    if kind == adc::Kind::Attiny43 && !planner.dedicated_pad(peripheral, "VBAT")? {
        return unsupported(format!("no pad of {} carries {name}'s VBAT", chip.name));
    }
    // AREF shares a pin where the peripheral has it as a signal.
    let aref = match kind {
        kind if kind.has_aref_on_port() => Some(planner.signal(peripheral, "AREF")?),
        _ => None,
    };
    // The ATtiny441's output is not modelled.
    let aco = (kind == adc::Kind::Attiny102).then(|| planner.signal(ac, "ACO")).transpose()?;
    let model = Model::Adc { layout, vector, kind, inputs, comparator, second, ain, aref, aco };
    planner.add(name, addresses, model);
    Ok(())
}

/// The analog comparator of a chip without an ADC: that of the ATmega8U2
/// family, whose ACMUX selects the negative input (Atmel-7799E section 22.2.2),
/// or that of the ATtiny2313A, which has AIN1 alone (doc8246B chapter 17), or
/// that of the ATtiny4 and 9, which has no bandgap reference (DS40002060A
/// chapter 13).
/// [`adc_plan`] takes one that shares the ADC's multiplexer.
fn ac_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    if planner.chip.peripherals.iter().any(|other| other.kind.starts_with("adc")) {
        return Ok(());
    }
    let has_acbg = peripheral.kind != "ac_pins";
    let (registers, expected) = if has_register(peripheral, "ACMUX") {
        (&comparator::REGISTERS[..], 0..7)
    } else if !has_acbg {
        (&comparator::WITH_DIDR0[..], 0..2)
    } else {
        (&comparator::WITHOUT_ACMUX[..], 0..2)
    };
    let inputs = planner.signals(peripheral, "AIN")?;
    let numbers: Vec<u32> = inputs.iter().map(|&(number, _)| number).collect();
    if numbers != Vec::from_iter(expected.clone()) {
        let last = expected.end - 1;
        return unsupported(format!("{name} has the inputs {numbers:?}, not AIN0 to AIN{last}"));
    }
    let (layout, addresses) = planner.layout(peripheral, name, registers)?;
    let vector = planner.vector_of(peripheral, &["ANALOG_COMP", "ANA_COMP"])?;
    let ain0 = inputs[0].1;
    let negatives = inputs[1..].iter().map(|&(_, pin)| pin).collect();
    planner.add(name, addresses, Model::Ac { layout, vector, ain0, negatives, has_acbg });
    Ok(())
}

/// An 8-bit timer.
fn timer8_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    plan_8_bits(planner, peripheral, timer8::Kind::Pwm)
}

/// Timer/Counter2, the 8-bit timer with asynchronous operation.
fn timer8_async_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    plan_8_bits(planner, peripheral, timer8::Kind::Asynchronous)
}

/// Timer/Counter0 of the ATtiny87 and 167, which has asynchronous operation and
/// one compare unit.
fn timer8_one_unit_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    plan_8_bits(planner, peripheral, timer8::Kind::AsynchronousOneUnit)
}

/// Timer/Counter0 of the ATtiny48 and 88, an 8-bit timer without compare
/// outputs or PWM.
fn timer8_compare_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    plan_8_bits(planner, peripheral, timer8::Kind::CompareOnly)
}

fn plan_8_bits(
    planner: &mut Planner,
    peripheral: &desc::Peripheral,
    kind: timer8::Kind,
) -> Result<(), Error> {
    let name = &peripheral.name;
    let registers = kind.registers();
    let flags = [
        (timer8::TOV, "TOV{n}", "TOIE{n}"),
        (timer8::OCFA, "OCF{n}A", "OCIE{n}A"),
        (timer8::OCFB, "OCF{n}B", "OCIE{n}B"),
    ];
    let flags = &flags[..=kind.units()];
    let (layout, addresses) = planner.timer_layout(peripheral, registers, flags)?;
    let has_two = kind.units() == 2;
    let vectors = timer8::Vectors {
        compa: planner.vector(peripheral, "COMPA")?,
        compb: has_two.then(|| planner.vector(peripheral, "COMPB")).transpose()?,
        ovf: planner.vector(peripheral, "OVF")?,
    };
    let t = planner.optional_pin(peripheral, "T")?;
    let outputs =
        [planner.optional_pin(peripheral, "OCA")?, planner.optional_pin(peripheral, "OCB")?];
    let tosc = match [
        planner.optional_pin(peripheral, "TOSC1")?,
        planner.optional_pin(peripheral, "TOSC2")?,
    ] {
        [Some(tosc1), Some(tosc2)] => Some([tosc1, tosc2]),
        [None, None] => None,
        _ => return unsupported(format!("{name} has one of TOSC1 and TOSC2 without the other")),
    };
    let sharing = has_prescaler_reset(planner, peripheral)?.then(Vec::new);
    let model = Model::Timer8 { layout, vectors, kind, t, outputs, tosc, sharing };
    planner.add(name, addresses, model);
    Ok(())
}

/// Whether the 8-bit timer `peripheral` has TSM and PSR in its TCCRnB, which
/// the description names then.
fn has_prescaler_reset(planner: &Planner, peripheral: &desc::Peripheral) -> Result<bool, Error> {
    let n = peripheral.n.as_deref().unwrap_or_default();
    let name = format!("TCCR{n}B");
    if !has_register(peripheral, &name) {
        return Ok(false);
    }
    let fields = &planner.register(peripheral, &name)?.fields;
    let mask = |name: &str| fields.iter().find(|field| field.name == name).map(desc::Field::mask);
    match (mask("TSM"), mask("PSR")) {
        (None, None) => Ok(false),
        (Some(tsm), Some(psr)) if [tsm, psr] == [timer8::TSM, timer8::PSR].map(u32::from) => {
            Ok(true)
        }
        _ => unsupported(format!("TSM and PSR of {name} are not where the model has them")),
    }
}

/// A 16-bit timer, with a third compare unit where the description has
/// OCRnC.
fn timer16_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let n = peripheral.n.as_deref().unwrap_or_default();
    let has = |register: &str| peripheral.registers.iter().any(|r| r.name == register);
    let channels = if has(&format!("OCR{n}C")) { 3 } else { 2 };
    let registers = timer16::registers(channels);
    let flags = [
        (timer16::TOV, "TOV{n}", "TOIE{n}"),
        (timer16::OCFA, "OCF{n}A", "OCIE{n}A"),
        (timer16::OCFB, "OCF{n}B", "OCIE{n}B"),
        (timer16::ICF, "ICF{n}", "ICIE{n}"),
        (timer16::OCFC, "OCF{n}C", "OCIE{n}C"),
    ];
    let flags = &flags[..channels + 2];
    let (layout, addresses) = planner.timer_layout(peripheral, registers, flags)?;
    let vector = |vector| planner.vector(peripheral, vector);
    let compc = if channels == 3 { Some(vector("COMPC")?) } else { None };
    let vectors = timer16::Vectors {
        capt: vector("CAPT")?,
        compa: vector("COMPA")?,
        compb: vector("COMPB")?,
        compc,
        ovf: vector("OVF")?,
    };
    let icp = planner.signal(peripheral, "ICP")?;
    // The external clock input, which Timer/Counter3 of the ATmega32U4
    // does not have.
    let t = planner.optional_pin(peripheral, "T")?;
    let mut outputs = [None; 3];
    for (x, signal) in ["OCA", "OCB", "OCC"].into_iter().enumerate().take(channels) {
        outputs[x] = planner.optional_pin(peripheral, signal)?;
    }
    let outranks = peripheral.variant.as_deref() == Some("outputs_first");
    let alternative = match planner.optional_pin(peripheral, "ICP_ALT")? {
        Some(icp) => {
            let signal = |signal| planner.signal(peripheral, signal);
            let outputs = [signal("OCA_ALT")?, signal("OCB_ALT")?];
            Some(Timer16Pins { icp, t: signal("T_ALT")?, outputs })
        }
        None => None,
    };
    let model =
        Model::Timer16 { layout, vectors, channels, icp, t, outputs, alternative, outranks };
    planner.add(name, addresses, model);
    Ok(())
}

/// Timer/Counter1 of the ATtiny87 and 167, whose two outputs have four pins
/// each, with TCCR1D, which enables them.
fn timer16_8_outputs_plan(
    planner: &mut Planner,
    peripheral: &desc::Peripheral,
) -> Result<(), Error> {
    timer16_plan(planner, peripheral)?;
    let pins = tocpm::TCCR1D_OUTPUTS.map(|signal| planner.signal(peripheral, signal));
    let pins: Vec<Pin> = pins.into_iter().collect::<Result<_, _>>()?;
    let pins = pins.try_into().expect("eight outputs");
    let register = tocpm::TCCR1D_REGISTER;
    let (layout, addresses) = planner.timer_layout(peripheral, &register, &[])?;
    let model = Model::Tocpm { layout, timers: &["TC1"], pins, after_usart: false };
    planner.add(&format!("{} outputs", peripheral.name), addresses, model);
    Ok(())
}

/// Timer/Counter0 of the ATtiny261A family, of 8 or 16 bits, or Timer/Counter1
/// of the ATtiny40, which has no TCCRnB.
fn timer8_16_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let n = peripheral.n.as_deref().unwrap_or_default();
    let (kind, icie) = if has_register(peripheral, &format!("TCCR{n}B")) {
        (timer8_16::Kind::Attiny261, "TICIE{n}")
    } else {
        (timer8_16::Kind::Attiny40, "ICIE{n}")
    };
    let flags = [
        (timer8_16::TOV, "TOV{n}", "TOIE{n}"),
        (timer8_16::OCFA, "OCF{n}A", "OCIE{n}A"),
        (timer8_16::OCFB, "OCF{n}B", "OCIE{n}B"),
        (timer8_16::ICF, "ICF{n}", icie),
    ];
    let (layout, addresses) = planner.timer_layout(peripheral, kind.registers(), &flags)?;
    let vector = |vector| planner.vector(peripheral, vector);
    let vectors = timer8_16::Vectors {
        compa: vector("COMPA")?,
        compb: vector("COMPB")?,
        ovf: vector("OVF")?,
        capt: vector("CAPT")?,
    };
    let icp = planner.signal(peripheral, "ICP")?;
    let t = planner.optional_pin(peripheral, "T")?;
    planner.add(name, addresses, Model::Timer8Or16 { kind, layout, vectors, icp, t });
    Ok(())
}

/// The 10-bit high speed timer of the ATtiny261A family, with its fault
/// protection.
fn timer10_protected_plan(
    planner: &mut Planner,
    peripheral: &desc::Peripheral,
) -> Result<(), Error> {
    let flags = [
        (timer10::TOV, "TOV{n}", "TOIE{n}"),
        (timer10::OCFA, "OCF{n}A", "OCIE{n}A"),
        (timer10::OCFB, "OCF{n}B", "OCIE{n}B"),
        (timer10::OCFD, "OCF{n}D", "OCIE{n}D"),
    ];
    let vector = planner.vector_of(peripheral, &["FAULT_PROTECTION"])?;
    let fault = planner.signal(peripheral, "FAULT")?;
    let placed = planner.timer_layout(peripheral, &timer10::REGISTERS, &flags)?;
    timer10_add(planner, peripheral, placed, Some((vector, fault)))
}

/// The 10-bit high speed timer. Its fault protection interrupt has no
/// vector in the model, as the unit is not modelled.
fn timer10_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let placed = planner.layout(peripheral, &peripheral.name, &timer10::REGISTERS)?;
    timer10_add(planner, peripheral, placed, None)
}

fn timer10_add(
    planner: &mut Planner,
    peripheral: &desc::Peripheral,
    (layout, addresses): (Layout, Vec<u16>),
    protection: Option<(u32, Pin)>,
) -> Result<(), Error> {
    let vector = |vector| planner.vector(peripheral, vector);
    let vectors = timer10::Vectors {
        compa: vector("COMPA")?,
        compb: vector("COMPB")?,
        compd: vector("COMPD")?,
        ovf: vector("OVF")?,
    };
    let mut outputs = [None; 6];
    for (i, signal) in ["_OCA", "OCA", "_OCB", "OCB", "_OCD", "OCD"].into_iter().enumerate() {
        outputs[i] = planner.optional_pin(peripheral, signal)?;
    }
    let model = Model::Timer10 { layout, vectors, outputs, protection };
    planner.add(&peripheral.name, addresses, model);
    Ok(())
}

/// The ATtiny85's 8-bit high speed timer, which has some of GTCCR's bits.
fn fast_timer_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let flags = [
        (fast_timer::TOV, "TOV{n}", "TOIE{n}"),
        (fast_timer::OCFA, "OCF{n}A", "OCIE{n}A"),
        (fast_timer::OCFB, "OCF{n}B", "OCIE{n}B"),
    ];
    let (layout, addresses) = planner.timer_layout(peripheral, &fast_timer::REGISTERS, &flags)?;
    let vector = |vector| planner.vector(peripheral, vector);
    let vectors = fast_timer::Vectors {
        compa: vector("COMPA")?,
        compb: vector("COMPB")?,
        ovf: vector("OVF")?,
    };
    let mut outputs = [None; 4];
    for (output, signal) in outputs.iter_mut().zip(["OCA", "_OCA", "OCB", "_OCB"]) {
        *output = planner.optional_pin(peripheral, signal)?;
    }
    planner.add(name, addresses, Model::FastTimer { layout, vectors, outputs });
    Ok(())
}

/// A USART. UCSRnD tells one with hardware flow control, and UCSRA the only one
/// of a chip, whose registers have no number. The variant `no_bit_access` is
/// one whose registers SBI and CBI cannot access.
fn usart_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (mut registers, control_d) = if has_register(peripheral, "UCSRA") {
        (usart::UNNUMBERED.to_vec(), usart::UNNUMBERED_CONTROL_D)
    } else {
        (usart::REGISTERS.to_vec(), usart::CONTROL_D)
    };
    if has_register(peripheral, "UBRR") {
        registers.retain(|register| !register.name.starts_with("UBRR"));
        registers.push(usart::UNNUMBERED_UBRR);
    }
    // It has flow control, or start frame detection.
    let n = peripheral.n.as_deref().unwrap_or_default();
    let ucsrnd = control_d.name.replace("{n}", n);
    let ucsrnd = peripheral.registers.iter().find(|register| register.name == ucsrnd);
    let mut flow = None;
    let mut start = None;
    registers.extend(ucsrnd.map(|_| control_d));
    if ucsrnd.is_some_and(|register| register.fields.iter().any(|field| field.name == "SFDE")) {
        start = Some(planner.vector(peripheral, "START")?);
    } else if ucsrnd.is_some() {
        flow = Some(FlowPins {
            rts: planner.signal(peripheral, "RTS")?,
            cts: planner.signal(peripheral, "CTS")?,
            override_direction: peripheral.variant.as_deref()
                == Some("flow_control_sets_direction"),
        });
    }
    let (layout, addresses) = planner.layout(peripheral, name, &registers)?;
    let [rx, udre, tx] = usart::Vectors::NAMES.map(|vector| planner.vector(peripheral, vector));
    let vectors = usart::Vectors { rx: rx?, udre: udre?, tx: tx? };
    let [txd, rxd, xck] = ["TXD", "RXD", "XCK"].map(|signal| planner.signal(peripheral, signal));
    let alternative = match planner.optional_pin(peripheral, "TXD_ALT")? {
        Some(txd) => Some([txd, planner.signal(peripheral, "RXD_ALT")?]),
        None => None,
    };
    let (txd, rxd, xck) = (txd?, rxd?, xck?);
    let bit_access = peripheral.variant.as_deref() != Some("no_bit_access");
    let model =
        Model::Usart { layout, vectors, start, bit_access, txd, rxd, alternative, xck, flow };
    planner.add(name, addresses, model);
    Ok(())
}

/// The LIN and UART controller.
fn lin_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (layout, addresses) = planner.layout(peripheral, name, &lin::REGISTERS)?;
    let vectors = lin::Vectors {
        complete: planner.vector(peripheral, "LIN_TC")?,
        error: planner.vector(peripheral, "LIN_ERR")?,
    };
    let [txd, rxd] = ["TXD", "RXD"].map(|signal| planner.signal(peripheral, signal));
    planner.add(name, addresses, Model::Lin { layout, vectors, txd: txd?, rxd: rxd? });
    Ok(())
}

/// The SPI, with its four pins.
fn spi_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (layout, addresses) = planner.layout(peripheral, name, &spi::REGISTERS)?;
    let vector = planner.vector(peripheral, "STC")?;
    let [ss, sck, mosi, miso] =
        ["SS", "SCK", "MOSI", "MISO"].map(|signal| planner.signal(peripheral, signal));
    let alternative = match planner.optional_pin(peripheral, "SS_ALT")? {
        Some(ss) => {
            let signal = |signal| planner.signal(peripheral, signal);
            Some([ss, signal("SCK_ALT")?, signal("MOSI_ALT")?, signal("MISO_ALT")?])
        }
        None => None,
    };
    let (ss, sck, mosi, miso) = (ss?, sck?, mosi?, miso?);
    let model = Model::Spi { layout, vector, ss, sck, mosi, miso, alternative };
    planner.add(name, addresses, model);
    Ok(())
}

/// The output compare pin multiplexer, with the pins it has OCnx on.
fn tocpm_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (layout, addresses) = planner.layout(peripheral, name, &tocpm::REGISTERS)?;
    let pins = planner.signals(peripheral, "TOCC")?;
    let numbers = pins.iter().map(|&(number, _)| number as usize);
    if !numbers.eq(0..tocpm::CHANNELS) {
        return unsupported(format!("{name} has other outputs than TOCC0 to TOCC7"));
    }
    let pins = std::array::from_fn(|channel| pins[channel].1);
    let after_usart = peripheral.variant.as_deref() == Some("after_usart");
    let timers = &["TC0", "TC1", "TC2"];
    planner.add(name, addresses, Model::Tocpm { layout, timers, pins, after_usart });
    Ok(())
}

/// REMAP, whose bits each select the pins of a peripheral with two sets.
fn remap_plan(planner: &mut Planner) -> Result<(), Error> {
    let name = remap::REMAP;
    let Some(shared) = planner.chip.shared.iter().find(|shared| shared.register.name == name)
    else {
        return Ok(());
    };
    let register = &shared.register;
    if !register.checked
        || register.size != 8
        || register.reset != (desc::Reset { value: 0, defined: 0xFF })
    {
        return unsupported("REMAP is not a checked byte that resets to 0");
    }
    let mut bits = Vec::new();
    for field in &register.fields {
        // U0MAP is USART0's, and SPIMAP the SPI's.
        let user = match field.name.strip_suffix("MAP") {
            Some("SPI") => "SPI".to_owned(),
            Some(usart) => usart.replacen('U', "USART", 1),
            None => return unsupported(format!("REMAP has a field {}", field.name)),
        };
        let planned = planner.models.iter().find(|planned| planned.name == user);
        let has_two = planned.is_some_and(|planned| match &planned.model {
            Model::Spi { alternative, .. } => alternative.is_some(),
            Model::Usart { alternative, .. } => alternative.is_some(),
            _ => false,
        });
        match planned {
            Some(planned) if has_two && field.mask().is_power_of_two() => {
                bits.push((field.mask() as u8, planned.addresses[0]));
            }
            _ => return unsupported(format!("REMAP has a field {}, but not two sets", field.name)),
        }
    }
    let address = register.address as u16;
    let by = shared.by.clone();
    for user in &by {
        planner.share(address, user)?;
    }
    planner.add(name, vec![address], Model::Remap { bits });
    Ok(())
}

/// The USI, with its pins under the names of the three-wire mode.
fn usi_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let mut registers = usi::REGISTERS.to_vec();
    let has_usipp = has_register(peripheral, usi::USIPP_REGISTER.name);
    registers.extend(has_usipp.then_some(usi::USIPP_REGISTER));
    let (layout, addresses) = planner.layout(peripheral, name, &registers)?;
    let start = planner.vector_of(peripheral, &["USI_STR", "USI_START"])?;
    let overflow = planner.vector(peripheral, "USI_OVF")?;
    let pins = |[data_in, data_out, usck]: [&str; 3]| -> Result<usi::Pins, Error> {
        Ok(usi::Pins {
            data_in: planner.signal(peripheral, data_in)?,
            data_out: planner.signal(peripheral, data_out)?,
            usck: planner.signal(peripheral, usck)?,
        })
    };
    let mut sets = vec![pins(["DI", "DO", "USCK"])?];
    if has_usipp {
        sets.push(pins(["DI_ALT", "DO_ALT", "USCK_ALT"])?);
    }
    let vectors = usi::Vectors { start, overflow };
    let model = Model::Usi { layout, vectors, pins: sets };
    planner.add(name, addresses, model);
    Ok(())
}

fn twi_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let high_speed = has_register(peripheral, twi::TWHSR_REGISTER.name);
    let mut registers = twi::REGISTERS.to_vec();
    registers.extend(high_speed.then_some(twi::TWHSR_REGISTER));
    let (layout, addresses) = planner.layout(peripheral, name, &registers)?;
    let vector = planner.vector(peripheral, "TWI")?;
    let [scl, sda] = ["SCL", "SDA"].map(|signal| planner.signal(peripheral, signal));
    let wake_aborts = peripheral.variant.as_deref() == Some("wake_aborts");
    let model = Model::Twi { layout, vector, scl: scl?, sda: sda?, wake_aborts, high_speed };
    planner.add(name, addresses, model);
    Ok(())
}

fn twi_slave_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (layout, addresses) = planner.layout(peripheral, name, &twi_slave::REGISTERS)?;
    let vector = planner.vector(peripheral, "TWI_SLAVE")?;
    let [scl, sda] = ["SCL", "SDA"].map(|signal| planner.signal(peripheral, signal));
    // A description that names the bits of TWSCRB says whether it has TWHNM.
    let fields = &planner.register(peripheral, "TWSCRB")?.fields;
    let has_twhnm = fields.is_empty() || fields.iter().any(|field| field.name == "TWHNM");
    let model = Model::TwiSlave { layout, vector, has_twhnm, scl: scl?, sda: sda? };
    planner.add(name, addresses, model);
    Ok(())
}

/// The USB device controller, with its VBUS pad. Its pads have no port.
fn usb_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    usb_plan_of(planner, peripheral, usb::Kind::WithVbus)
}

/// The ATmega16U2's USB controller, which has no VBUS pad (Atmel-7799E
/// chapter 20).
fn usb_controller_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    usb_plan_of(planner, peripheral, usb::Kind::WithoutVbus)
}

/// A USB controller of `kind`. The descriptions do not give the endpoints'
/// memory: each kind has its family's.
fn usb_plan_of(
    planner: &mut Planner,
    peripheral: &desc::Peripheral,
    kind: usb::Kind,
) -> Result<(), Error> {
    let name = &peripheral.name;
    let (layout, addresses) = planner.layout(peripheral, name, kind.registers())?;
    let vectors = usb::Vectors {
        general: planner.vector(peripheral, "GEN")?,
        endpoint: planner.vector(peripheral, "COM")?,
    };
    for signal in ["DP", "DM"] {
        if !planner.dedicated_pad(peripheral, signal)? {
            return unsupported(format!("no pin carries {name}'s {signal}"));
        }
    }
    let vbus = match kind {
        usb::Kind::WithVbus => planner.dedicated_pad(peripheral, "VBUS")?,
        usb::Kind::WithoutVbus => false,
    };
    let dpram = kind.dpram();
    planner.add(name, addresses, Model::Usb { kind, layout, vectors, dpram, vbus });
    Ok(())
}

/// The PLL, whose registers the system model has, as the PLL takes its
/// input from the clock switch (Atmel-7766J section 6.9.1).
fn pll_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    pll_plan_of(planner, peripheral, pll::Kind::Frequency)
}

/// The ATmega16U2's PLL, which makes the USB controller's clock only
/// (Atmel-7799E section 8.10).
fn usb_pll_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    pll_plan_of(planner, peripheral, pll::Kind::Prescaled)
}

/// The ATtiny85's PLL, whose register the system model has, as it follows the
/// system clock (doc2586Q section 6.1.5).
fn fast_pll_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    if !peripheral.checked {
        return unsupported(format!("peripheral {} is not checked", peripheral.name));
    }
    if planner.fast_pll.replace(peripheral.name.clone()).is_some() {
        return unsupported("there are two PLLs");
    }
    Ok(())
}

fn pll_plan_of(
    planner: &mut Planner,
    peripheral: &desc::Peripheral,
    kind: pll::Kind,
) -> Result<(), Error> {
    if !peripheral.checked {
        return unsupported(format!("peripheral {} is not checked", peripheral.name));
    }
    if planner.pll.is_some() {
        return unsupported("there are two PLLs");
    }
    planner.pll = Some((peripheral.name.clone(), kind));
    Ok(())
}

/// The watchdog. WDTCKD tells one with an early warning interrupt and a clock
/// divider, as on the ATmega16U2.
///
/// With CCP, the variant `free_time_out` is one whose time-out changes without
/// it while WDTON is unprogrammed, as on the ATtiny10.
fn wdt_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let has_divider = peripheral.registers.iter().any(|register| register.name == "WDTCKD");
    let is_protected = planner
        .chip
        .peripherals
        .iter()
        .any(|other| other.kind == "cpu" && has_register(other, CCP));
    let kind = match (has_divider, is_protected) {
        (true, _) => wdt::Kind::EarlyWarning,
        (false, true) if peripheral.variant.as_deref() == Some("free_time_out") => {
            wdt::Kind::ProtectedDisable
        }
        (false, true) => wdt::Kind::Protected,
        (false, false) => wdt::Kind::Single,
    };
    let name = &peripheral.name;
    let mut registers = kind.registers().to_vec();
    // The ATtiny25 family's name for it (doc2586Q section 8.5.2).
    if peripheral.registers.iter().any(|register| register.name == "WDTCR") {
        registers[0].name = "WDTCR";
    }
    let (layout, addresses) = planner.layout(peripheral, name, &registers)?;
    let vector = planner.vector(peripheral, "WDT")?;
    planner.add(name, addresses, Model::Wdt { layout, kind, vector });
    Ok(())
}

/// The VCC level monitor of the ATtiny10's family (DS40002060A section 9.2.2),
/// whose one register is wherever the description has it.
fn vlm_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = &peripheral.name;
    let (_, addresses) = planner.layout(peripheral, name, &vlm::REGISTERS)?;
    let vector = planner.vector(peripheral, "VLM")?;
    planner.add(name, addresses, Model::Vlm { vector });
    Ok(())
}

/// SP and SREG, which the CPU core has. A chip without SPH has SPL in place of
/// SP: DS40002269A section 4.5, and 8235F section 4.8.2.
fn core_registers_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    planner.sph = !has_register(peripheral, "SPL");
    let [sp, sreg] = planner.instructions.registers;
    let spl = ModelledRegister { name: "SPL", bytes: &sp.bytes[..1], reset: None };
    let (sp, core, defined) =
        if planner.sph { ("SP", [sp, sreg], 0xFFFF) } else { ("SPL", [spl, sreg], 0xFF) };
    let (layout, _) = planner.layout(peripheral, "the CPU core", &core)?;
    if layout != Layout::as_on_the_atmega328p() {
        return unsupported("SP and SREG are not where the CPU core has them");
    }
    // DS40002061B section 7.5.1: the stack pointer starts at RAMEND.
    let reset = planner.register(peripheral, sp)?.reset;
    if reset != (desc::Reset { value: planner.ram_end.into(), defined }) {
        return unsupported(format!(
            "{sp} resets to {reset:?}, not the end of SRAM, {:#x}",
            planner.ram_end
        ));
    }
    Ok(())
}

/// The registers of `cpu` that our [`System`] model has, with OSCCAL as
/// `osccal`, but for CLKCR and the PLL's.
fn system_registers(cpu: &desc::Peripheral, osccal: &'static str) -> Vec<ModelledRegister> {
    let has = |name| has_register(cpu, name);
    let mut registers = System::REGISTERS.to_vec();
    // The ATtiny10 has no MCUCR, and names of its own for two others:
    // DS40002060A sections 7.5.3 and 9.4.3.
    registers.retain(|register| register.name != "MCUCR" || has("MCUCR") || !has("SMCR"));
    for register in &mut registers {
        register.name = match register.name {
            "OSCCAL" => osccal,
            "MCUSR" if has("RSTFLR") => "RSTFLR",
            "CLKPR" if has("CLKPSR") => "CLKPSR",
            name => name,
        };
    }
    if has("CLKCSR") {
        registers.extend(clkcsr::REGISTERS);
    }
    for register in [system::SMCR_REGISTER, system::BODCR_REGISTER] {
        if has(register.name) {
            registers.push(register);
        }
    }
    if has("PRR") {
        registers.push(power::PRR_REGISTER);
    } else {
        registers.extend(power::PRR_REGISTERS);
    }
    if has("CLKSEL0") {
        registers.extend(ClockSwitch::REGISTERS);
        if has("RCCTRL") {
            registers.push(ClockSwitch::RCCTRL);
        }
    }
    registers
}

/// The CPU's registers are the core's own, and some that our [`System`] and
/// [`Gpior`] models have. The system model has the PLL's too.
fn cpu_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let has = |name| has_register(peripheral, name);
    core_registers_plan(planner, peripheral)?;
    if has("EIND") {
        eind_plan(planner, peripheral)?;
    }
    if has("RAMPZ") {
        rampz_plan(planner, peripheral)?;
    }
    let clock_switch = has("CLKSEL0");
    let clkcr = [clkcr::REGISTER, clkcr::CLKSR_REGISTER, clkcr::CLKMSR_REGISTER];
    let clkcr = clkcr.into_iter().find(|register| has(register.name));
    let clkcr_kind = clkcr.map(|register| match register.name {
        "CLKSR" => clkcr::Kind::Clksr,
        "CLKMSR" => clkcr::Kind::Clkmsr,
        _ => clkcr::Kind::Clkcr,
    });
    let clkcsr = has("CLKCSR");
    // The ATtiny841's name for it, which has a calibration register for another
    // oscillator too (doc8495H section 6.6.3).
    let osccal = if has("OSCCAL0") { "OSCCAL0" } else { "OSCCAL" };
    if has("RCCTRL") && !clock_switch {
        return unsupported("RCCTRL without the clock switch");
    }
    let mut registers = system_registers(peripheral, osccal);
    registers.extend(clkcr);
    let chip = planner.chip;
    let pll = planner.pll.as_ref().map(|(name, kind)| {
        let pll = chip.peripherals.iter().find(|p| &p.name == name).expect("the PLL was planned");
        (pll, *kind)
    });
    let mut parts: Vec<(&desc::Peripheral, &[ModelledRegister])> = vec![(peripheral, &registers)];
    match pll {
        Some(_) if !clock_switch => return unsupported("a PLL without the clock switch"),
        Some((pll, kind)) => parts.push((pll, Pll::registers(kind))),
        None => {}
    }
    let fast_pll = planner.fast_pll.as_ref().map(|name| {
        chip.peripherals.iter().find(|p| &p.name == name).expect("the PLL was planned")
    });
    if fast_pll.is_some() && (clock_switch || pll.is_some()) {
        return unsupported("the ATtiny85's PLL with the clock switch or another PLL");
    }
    parts.extend(fast_pll.map(|pll| (pll, FastPll::REGISTERS.as_slice())));
    let fast_pll = fast_pll.is_some();
    let (layout, addresses) = planner.layout_of("SYSTEM", &parts)?;
    let pll = pll.map(|(_, kind)| kind);
    let (control, exint) = control_plan(planner, peripheral)?;
    let clkcr = clkcr_kind;
    let model =
        Model::System { layout, clock_switch, clkcr, clkcsr, pll, fast_pll, control, exint };
    planner.add("SYSTEM", addresses, model);
    // The calibration value, which the description leaves undefined.
    planner.osccal_bits = undefined_bits(planner.register(peripheral, osccal)?) as u8;
    if let Some(clocks) = &avr_core(planner.chip)?.0.clocks {
        check_rc_by_osccal(&clocks.rc_by_osccal, planner.osccal_bits)?;
    }
    if has("GPIOR0") {
        let (layout, addresses) = planner.layout(peripheral, "GPIOR", &Gpior::REGISTERS)?;
        planner.add("GPIOR", addresses, Model::Gpior { layout });
    }
    if has(CCP) {
        let addresses = planner.claim(peripheral, CCP, &[(CCP.to_owned(), Some(0))])?;
        // Only these have a fuse that enables it, doc42505D table 20-5.
        let fuses = &planner.chip.fuses;
        let has_spm = fuses.iter().flat_map(|byte| &byte.fields).any(|f| f.name == SELFPROGEN);
        planner.add(CCP, addresses, Model::Ccp { has_spm });
    }
    if has("PORTCR") {
        portcr_plan(planner, peripheral)?;
    }
    if has(RAMAR) {
        ram_interface_plan(planner, peripheral)?;
    }
    if has("SPMCSR") {
        spm_plan(planner, peripheral)?;
    }
    Ok(())
}

/// RAMAR and RAMDR, which reach an SRAM of 256 bytes from 0x40 on.
fn ram_interface_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    if (planner.ram_start, planner.ram_end) != (0x40, 0x40 + ram_interface::SIZE - 1) {
        return unsupported("RAMAR without an SRAM of 256 bytes at 0x40");
    }
    // Sections 5.4.1 and 5.4.2: the initial values of both are undefined.
    let registers = [RAMAR, RAMDR].map(|name| (name.to_owned(), None));
    let addresses = planner.claim(peripheral, "RAM", &registers)?;
    let model = Model::RamInterface { ramar: addresses[0], ramdr: addresses[1] };
    planner.add("RAM", addresses, model);
    Ok(())
}

/// PORTCR, whose fields say which ports or channels of the ADC each bit is for.
fn portcr_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let name = "PORTCR";
    let register = planner.register(peripheral, name)?;
    let mut bits = Vec::new();
    for field in &register.fields {
        let port = |prefix: &str| {
            let letter = field.name.strip_prefix(prefix).and_then(single_char)?;
            planner.ports.iter().any(|port| port.letter == letter).then_some(letter)
        };
        let control = port("PUD")
            .map(PortControl::PullUpDisable)
            .or_else(|| port("BBM").map(PortControl::BreakBeforeMake));
        let control = match field.name.strip_suffix('D').filter(|name| name.starts_with("ADC")) {
            Some(channel) => {
                let pin = planner.pin_signal(Some("ADC"), channel)?;
                pin.and_then(SignalPin::on_port).map(PortControl::InputDisable)
            }
            None => control,
        };
        match control {
            Some(control) if field.mask().is_power_of_two() => {
                bits.push((field.mask() as u8, control));
            }
            _ => return unsupported(format!("PORTCR has a field {}", field.name)),
        }
    }
    if bits.is_empty() {
        return unsupported("the description does not say which bits PORTCR has");
    }
    let addresses = planner.claim(peripheral, name, &[(name.to_owned(), Some(0))])?;
    planner.add(name, addresses, Model::Portcr { bits });
    Ok(())
}

/// Which bits MCUCR has, and a register of the external interrupts where it has
/// the sense control of INT0.
fn control_plan(
    planner: &Planner,
    peripheral: &desc::Peripheral,
) -> Result<(Control, Option<u16>), Error> {
    let has = |name| has_register(peripheral, name);
    let bod_sleep = bod_wake_up(peripheral);
    if has("SMCR") && has(CCP) && !has("MCUCR") {
        return Ok((Control::attiny10(), None));
    }
    if has("SMCR") && has(CCP) {
        return Ok((Control::attiny828(), None));
    }
    if has("SMCR") {
        let control = Control::atmega(bod_sleep);
        let has_boot = !planner.boot_words.is_empty();
        return Ok((if has_boot { control } else { control.without_ivsel() }, None));
    }
    let control = if has("BODCR") {
        let fields = &planner.register(peripheral, "MCUCR")?.fields;
        let sm0 = fields.iter().find(|field| field.name == "SM0").map(desc::Field::mask);
        match sm0 {
            Some(0x10) => Control::attiny2313(),
            _ => Control::attiny_with_bodcr(),
        }
    } else if has(CCP) {
        let fields = &planner.register(peripheral, "MCUCR")?.fields;
        let sm0 = fields.iter().find(|field| field.name == "SM0").map(desc::Field::mask);
        match sm0 {
            Some(0x20) => Control::attiny1634(),
            Some(0x02) => Control::attiny20(),
            _ => Control::attiny_with_ccp(),
        }
    } else {
        Control::attiny(bod_sleep)
    };
    Ok((control, Some(general_exint(planner)?)))
}

/// Refuse a pin for HWB without the fuse HWBE, and the other way round.
fn check_hwb(hwb: Option<Pin>, has_fuse: bool) -> Result<(), Error> {
    match hwb {
        Some(Pin { port, bit }) if !has_fuse => {
            unsupported(format!("HWB is on P{port}{bit}, but there is no fuse HWBE"))
        }
        None if has_fuse => unsupported("there is a fuse HWBE, but no pin carries HWB"),
        _ => Ok(()),
    }
}

/// The pin with the erratum of [`crate::ulp_erratum`], which the variant of the
/// CPU's registers names, such as `pd3_needs_ulp`.
fn needs_ulp(chip: &Chip) -> Result<Option<(Pin, &'static str)>, Error> {
    let mut cpus = chip.peripherals.iter().filter(|peripheral| peripheral.kind == "cpu");
    let variant = cpus.find_map(|cpu| cpu.variant.as_deref());
    let Some(name) = variant.and_then(|variant| variant.strip_suffix("_needs_ulp")) else {
        return Ok(None);
    };
    let pad = chip.pads.iter().find(|pad| pad.name.eq_ignore_ascii_case(name));
    let port = pad.and_then(|pad| pad.port.as_ref());
    let pin = port.and_then(|port| {
        let letter = port.peripheral.strip_prefix("PORT").and_then(single_char)?;
        Some(Pin { port: letter, bit: port.bit as u8 })
    });
    match pin.and_then(|pin| Some((pin, ulp_erratum::by(pin)?))) {
        Some(found) => Ok(Some(found)),
        None => unsupported(format!("no pin {name} is known to need the ULP oscillator")),
    }
}

/// Refuse a curve of the RC oscillator's frequency that does not reach over all
/// that OSCCAL can hold in its `bits`.
fn check_rc_by_osccal(curve: &[(u8, u64)], bits: u8) -> Result<(), Error> {
    let (Some(&(first, _)), Some(&(last, _))) = (curve.first(), curve.last()) else {
        return Ok(());
    };
    let rises = curve.windows(2).all(|pair| pair[0].0 < pair[1].0);
    if first != 0 || last != bits || !rises || curve.iter().any(|&(_, hz)| hz == 0) {
        return unsupported(format!(
            "rc_by_osccal, which has to give a frequency from 0 to {bits:#04x}, by rising values"
        ));
    }
    Ok(())
}

/// The bits of a register of up to 16 bits that reset undefined.
fn undefined_bits(register: &desc::Register) -> u16 {
    (!register.reset.defined & ((1 << register.size) - 1)) as u16
}

/// Whether `peripheral` has the register `name`.
fn has_register(peripheral: &desc::Peripheral, name: &str) -> bool {
    peripheral.registers.iter().any(|register| register.name == name)
}

/// How a chip wakes whose firmware can turn the brown-out detector off in
/// sleep, as the variant of its CPU's registers says.
fn bod_wake_up(cpu: &desc::Peripheral) -> Option<BodWakeUp> {
    match cpu.variant.as_deref()? {
        "bod_sleep" | "bod_sleep_short_sp" => Some(BodWakeUp::Fixed),
        "bod_sleep_as_reset" | "bod_sleep_as_reset_short_sp" => Some(BodWakeUp::AsReset),
        _ => None,
    }
}

/// A register of the external interrupts of a chip whose MCUCR has their sense
/// control.
fn general_exint(planner: &Planner) -> Result<u16, Error> {
    let general = planner.models.iter().find_map(|planned| match &planned.model {
        Model::Exint { general: true, .. } => Some(planned.addresses[0]),
        _ => None,
    });
    match general {
        Some(address) => Ok(address),
        None => unsupported("the CPU has no SMCR, and the external interrupts have no GIMSK"),
    }
}

/// GTCCR, which the timers share whose prescalers it resets, or which the only
/// timer of a chip has to itself.
fn gtccr_plan(planner: &mut Planner) -> Result<(), Error> {
    let name = "GTCCR";
    let shared = planner.chip.shared.iter().find(|shared| shared.register.name == name);
    let own = || {
        planner.chip.peripherals.iter().find_map(|peripheral| {
            let register = peripheral.registers.iter().find(|register| register.name == name)?;
            Some((register, vec![peripheral.name.clone()]))
        })
    };
    let shared = shared.map(|desc::Shared { register, by }| (register, by.clone()));
    let Some((register, by)) = shared.or_else(own) else {
        return Ok(());
    };
    if !register.checked {
        return unsupported("GTCCR is not checked");
    }
    let named = register.fields.iter().map(desc::Field::mask).reduce(|bits, mask| bits | mask);
    let Some(bits) = register.bits.or(named) else {
        return unsupported("the description does not say which bits GTCCR has");
    };
    if register.size != 8 || register.reset != (desc::Reset { value: 0, defined: 0xFF }) {
        return unsupported("GTCCR is not a byte that resets to 0");
    }
    let address = register.address as u16;
    let mut bits = bits as u8;
    let mut timers = gtccr::Timers::default();
    let mut sharing = Vec::new();
    for user in &by {
        let planned = planner.models.iter().find(|planned| planned.name == *user);
        match planned.map(|planned| (&planned.model, planned.addresses[0])) {
            Some((Model::Timer8 { kind, .. }, address)) if kind.is_asynchronous() => {
                timers.asynchronous.push(address);
            }
            Some((Model::Timer8 { .. } | Model::Timer16 { .. }, address)) => {
                timers.synchronous.push(address);
            }
            // It has claimed its bits, which it handles itself.
            Some((Model::FastTimer { .. }, _)) => {
                bits &= !fast_timer::GTCCR_BITS;
                continue;
            }
            _ => return unsupported(format!("GTCCR resets the prescaler of {user}")),
        }
        sharing.push(user);
    }
    if !timers.asynchronous.is_empty() && bits & gtccr::PSRASY == 0 {
        return unsupported("GTCCR has no PSRASY for the timer with a prescaler of its own");
    }
    if sharing.len() == by.len() {
        planner.take(address, name)?;
    } else {
        for user in sharing {
            planner.share(address, user)?;
        }
    }
    let has_remap = register.fields.iter().any(|field| field.name == remap::REMAP);
    let has_two =
        |planned: &Planned| matches!(planned.model, Model::Timer16 { alternative: Some(_), .. });
    if has_remap != planner.models.iter().any(has_two) {
        return unsupported(
            "GTCCR has REMAP without a timer with two sets of pins, or not with it",
        );
    }
    planner.add(name, vec![address], Model::Gtccr { bits, timers, has_remap });
    Ok(())
}

/// The timers that share the prescaler with one whose TCCRnB resets it.
fn prescaler_plan(planner: &mut Planner) -> Result<(), Error> {
    let resets =
        |planned: &&Planned| matches!(planned.model, Model::Timer8 { sharing: Some(_), .. });
    let Some(reset) = planner.models.iter().find(resets).map(|planned| planned.name.clone()) else {
        return Ok(());
    };
    let mut others = Vec::new();
    for planned in planner.models.iter().filter(|planned| planned.name != reset) {
        match &planned.model {
            Model::Timer8Or16 { kind: timer8_16::Kind::Attiny40, .. } => {
                others.push(planned.addresses[0]);
            }
            Model::Timer8 { .. } | Model::Timer16 { .. } | Model::Timer8Or16 { .. } => {
                return unsupported(format!("{reset} resets the prescaler of {}", planned.name));
            }
            _ => {}
        }
    }
    for planned in &mut planner.models {
        if let Model::Timer8 { sharing: Some(sharing), .. } = &mut planned.model {
            sharing.clone_from(&others);
        }
    }
    Ok(())
}

/// Self-programming, where the description gives the flash's pages, and its No
/// Read-While-Write section if it has a boot loader section. Elsewhere SPMCSR
/// is left to no model, so that firmware that touches it faults, and so does
/// SPM.
///
/// DS40002211A section 29.3.1: "The Boot Loader section is always located in
/// the NRWW section."
///
/// The interrupt has the name that the chip's datasheet and ATDF give it:
/// SPM_Ready in DS40002061B table 12-6, and SPM READY in the others.
fn spm_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    let (core, _) = avr_core(planner.chip)?;
    let Some(page_words) = core.page_words else {
        return Ok(());
    };
    let words = planner.flash_words;
    if !page_words.is_power_of_two() || !words.is_multiple_of(page_words) {
        return unsupported(format!("pages of {page_words} words, in flash of {words}"));
    }
    let one = planner.boot_words.is_empty();
    let sections = match (core.nrww_words, core.spm_lock_bits) {
        (None, None) if one => spm::Sections::One { has_rsig: true },
        (Some(_), _) | (_, Some(_)) if one => {
            return unsupported("an NRWW section or boot lock bits without a boot section");
        }
        (None, _) => return Ok(()),
        (Some(_), None) => {
            return unsupported("flash pages without the lock bits that SPM programs");
        }
        (Some(nrww_words), Some(lock_bits)) => {
            two_sections(planner, peripheral, page_words, nrww_words, lock_bits)?
        }
    };
    let (layout, addresses) = planner.layout(peripheral, "SPM", &spm::REGISTERS)?;
    // A description that names the bits of SPMCSR says whether it has RSIG.
    let fields = &planner.register(peripheral, "SPMCSR")?.fields;
    let sections = match sections {
        spm::Sections::One { .. } => {
            let has_rsig = fields.is_empty() || fields.iter().any(|field| field.name == "RSIG");
            spm::Sections::One { has_rsig }
        }
        two => two,
    };
    let erase_pages = core.spm_erase_pages;
    if !(words / page_words).is_multiple_of(erase_pages) || !one && erase_pages != 1 {
        return unsupported(format!("a page erase of {erase_pages} pages"));
    }
    let flash = spm::Flash {
        page_words,
        words,
        erase_pages,
        sections,
        buffer_survives_eeprom_write: core.spm_buffer_survives_eeprom_write,
        ignores_other_commands: core.spm_ignores_other_commands,
    };
    planner.add("SPM", addresses, Model::Spm { layout, flash });
    Ok(())
}

/// The sections of a flash with a boot loader section, which is within the
/// `nrww_words` at its end.
fn two_sections(
    planner: &Planner,
    peripheral: &desc::Peripheral,
    page_words: u32,
    nrww_words: u32,
    lock_bits: u8,
) -> Result<spm::Sections, Error> {
    let words = planner.flash_words;
    if !nrww_words.is_multiple_of(page_words) || nrww_words > words {
        return unsupported(format!("a No Read-While-Write section of {nrww_words} words"));
    }
    if let Some(boot) = planner.boot_words.iter().find(|&&boot| boot > nrww_words) {
        return unsupported(format!("a boot section of {boot} words, past the NRWW section"));
    }
    let vector = planner.vector_of(peripheral, &["SPM_Ready", "SPM_READY"])?;
    Ok(spm::Sections::Two { rww_words: words - nrww_words, lock_bits, vector })
}

/// EIND, which only a chip with a 22-bit program counter can use.
///
/// DS40002211A section 7.6.2: "The actual number of bits is implementation
/// dependent." The bits that exist are those that reach the flash: EIND0 on
/// the ATmega2560's 128K words, as chapter 33 has it.
fn eind_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    if planner.flash_words <= PC16_WORDS {
        return unsupported("EIND on a chip with a 16-bit program counter");
    }
    let (layout, _) = planner.layout(peripheral, "the CPU core", &[EIND_REGISTER])?;
    if layout != Layout::as_on_the_atmega328p() {
        return unsupported("EIND is not where the CPU core has it");
    }
    planner.eind_mask = ((planner.flash_words - 1) >> 16) as u8;
    Ok(())
}

/// RAMPZ, where the chip has more flash than Z reaches.
///
/// DS40002211A section 7.6.1: "The actual number of bits is implementation
/// dependent." The bits that exist are those that reach the flash: RAMPZ1
/// and RAMPZ0 on the ATmega2560's 256 kB, as chapter 33 has it.
///
/// On a chip whose flash Z reaches, RAMPZ is left to no model, so that
/// firmware that touches it faults, and the core has no ELPM. The ATmega32U4's
/// datasheet disagrees with itself there: Atmel-7766J section 4.6.1 and
/// chapter 31 give it RAMPZ, with RAMPZ1 and RAMPZ0, and chapter 32 ELPM, but
/// section 27.6 says "the RAMPZ register is only implemented when the program
/// space is larger than 64KB", and it has 32 kB.
fn rampz_plan(planner: &mut Planner, peripheral: &desc::Peripheral) -> Result<(), Error> {
    if planner.flash_words <= Z_WORDS {
        return Ok(());
    }
    let (layout, _) = planner.layout(peripheral, "the CPU core", &[RAMPZ_REGISTER])?;
    if layout != Layout::as_on_the_atmega328p() {
        return unsupported("RAMPZ is not where the CPU core has it");
    }
    planner.rampz_mask = ((planner.flash_words * 2 - 1) >> 16) as u8;
    Ok(())
}

/// The sleep modes besides idle, each with the vectors that wake the chip
/// from it, a bit each. One that no interrupt wakes it from is not of the
/// chip: the ATmega16U2 has no ADC noise reduction mode.
fn sleep_modes(chip: &Chip) -> Result<Vec<(Mode, u64)>, Error> {
    let mut modes = Mode::ALL.map(|mode| (mode, 0));
    for interrupt in chip.peripherals.iter().flat_map(|peripheral| &peripheral.interrupts) {
        let Some(vector) = 1u64.checked_shl(interrupt.number) else {
            return unsupported(format!("vector {} is past the 64th", interrupt.name));
        };
        for name in &interrupt.wakeup {
            let Some((_, wake)) = modes.iter_mut().find(|(mode, _)| mode.name() == name) else {
                return unsupported(format!("{} wakes from the mode {name}", interrupt.name));
            };
            *wake |= vector;
        }
    }
    Ok(modes.into_iter().filter(|&(_, wake)| wake != 0).collect())
}

/// Check that a register resets as its model has it, in the bits the
/// description defines.
fn reset_check(
    peripheral: &desc::Peripheral,
    register: &desc::Register,
    model: u32,
) -> Result<(), Error> {
    let reset = register.reset;
    if (model ^ reset.value) & reset.defined == 0 {
        return Ok(());
    }
    let digits = register.size as usize / 4 + 2;
    unsupported(format!(
        "{}.{} resets to {:#0digits$x}, but its model to {model:#0digits$x}",
        peripheral.name, register.name, reset.value
    ))
}

/// The name of each byte of the I/O space, which ends at `ram_start`, by its
/// address from `io_start`.
fn io_names(chip: &Chip, io_start: u16, ram_start: u16) -> Result<Vec<Option<String>>, Error> {
    let mut io_names = vec![None; usize::from(ram_start - io_start)];
    let registers = chip
        .peripherals
        .iter()
        .flat_map(|p| &p.registers)
        .chain(chip.shared.iter().map(|s| &s.register));
    for register in registers {
        let address = u16::try_from(register.address)
            .ok()
            .filter(|&address| address >= io_start)
            .filter(|&address| u32::from(address) + register.size / 8 <= u32::from(ram_start));
        let Some(address) = address else {
            return unsupported(format!("{} is not in the I/O range", register.name));
        };
        let names = match register.size {
            8 => vec![register.name.clone()],
            16 => register.byte_names.clone(),
            size => return unsupported(format!("{} has {size} bits", register.name)),
        };
        for (byte, name) in (address..).zip(names) {
            io_names[usize::from(byte - io_start)] = Some(name);
        }
    }
    Ok(io_names)
}

/// The fuse bytes as `part` is shipped, which have to be checked bytes at the
/// addresses from 0, with the fuses the models need and no others than they
/// know.
/// A chip with CLKMSR selects its clock with that, and has none of the fuses
/// that others need for it: DS40002060A section 7.2.5 and table 16-6.
fn fuses(chip: &Chip, part: &desc::Part) -> Result<Vec<FuseByte>, Error> {
    let bytes = fuse_bytes("fuse", &chip.fuses_of(part))?;
    let of_bits = |width: u8| if width == 1 { "1 bit".into() } else { format!("{width} bits") };
    for field in bytes.iter().flat_map(|byte| &byte.fields) {
        let known = fuses::KNOWN.iter().find(|(name, ..)| *name == field.name);
        if known.is_none_or(|(_, widths, _)| !widths.contains(&field.width)) {
            return unsupported(format!(
                "{} has a fuse {} of {}, which no model knows",
                chip.name,
                field.name,
                of_bits(field.width)
            ));
        }
    }
    for (name, widths, effect) in fuses::KNOWN {
        let has = bytes.iter().flat_map(|byte| &byte.fields).any(|field| field.name == name);
        if effect == fuses::Effect::Clock && has == has_clkmsr(chip) {
            if has {
                return unsupported(format!("{} has CLKMSR, but a fuse {name}", chip.name));
            }
            let width = of_bits(*widths.last().expect("a fuse has a width"));
            return unsupported(format!("{} has no fuse {name} of {width}", chip.name));
        }
    }
    Ok(bytes)
}

/// The bytes of fuses or lock bits, `what`, which have to be checked bytes at
/// the addresses from 0.
fn fuse_bytes(what: &str, described: &[desc::Fuse]) -> Result<Vec<FuseByte>, Error> {
    let mut bytes = Vec::new();
    for (address, fuse) in described.iter().enumerate() {
        let name = &fuse.name;
        if !fuse.checked {
            return unsupported(format!("{what} {name} is not checked"));
        }
        if (fuse.address, fuse.size) != (address as u32, 8) {
            return unsupported(format!("{what} {name} is not a byte after the others"));
        }
        let fields = fuse.fields.iter().map(|field| FuseField {
            name: field.name.clone(),
            bit: field.bit as u8,
            width: field.width as u8,
        });
        bytes.push(FuseByte {
            name: name.clone(),
            shipped: fuse.shipped as u8,
            fields: fields.collect(),
        });
    }
    Ok(bytes)
}

/// The thresholds of the ports' inputs, which a chip with ports must give,
/// checked.
fn thresholds(chip: &Chip, has_ports: bool) -> Result<Vec<(f64, Thresholds)>, Error> {
    let name = &chip.name;
    if has_ports && chip.thresholds.is_empty() {
        return unsupported(format!("{name} has ports, but gives no input thresholds"));
    }
    checked(name, "thresholds", &chip.thresholds)
}

/// The thresholds of the RESET pin's input, which a chip with a RESET pin
/// must give, checked. Where RSTDISBL makes the pin a port's, it reads as
/// the port's other pins do.
fn reset_thresholds(chip: &Chip, has_pin: bool) -> Result<Vec<(f64, Thresholds)>, Error> {
    let name = &chip.name;
    let given = chip.signal_thresholds.get("RESET").map_or(&[][..], Vec::as_slice);
    if has_pin && given.is_empty() {
        return unsupported(format!("{name} has a RESET pin, but gives no thresholds for it"));
    }
    checked(name, "thresholds of RESET", given)
}

/// The thresholds of XTAL1 as the input of a clock, which a chip must give,
/// checked.
fn xtal1_thresholds(chip: &Chip) -> Result<Vec<(f64, Thresholds)>, Error> {
    let name = &chip.name;
    let given = chip.signal_thresholds.get("CPU.XTAL1").map_or(&[][..], Vec::as_slice);
    if given.is_empty() {
        return unsupported(format!("{name} gives no thresholds for XTAL1"));
    }
    checked(name, "thresholds of XTAL1", given)
}

/// Thresholds as the nets take them, which errors name as `what`, if they
/// are all checked.
fn checked(
    name: &str,
    what: &str,
    given: &[desc::Thresholds],
) -> Result<Vec<(f64, Thresholds)>, Error> {
    let mut thresholds = Vec::new();
    for given in given {
        if !given.checked {
            return unsupported(format!("{name}'s {what} from {} V are not checked", given.vcc));
        }
        thresholds.push(given.by_supply());
    }
    Ok(thresholds)
}

/// The chip's AVR core, and its instruction set.
fn avr_core(chip: &Chip) -> Result<(&desc::AvrCore, &'static Instructions), Error> {
    let name = &chip.name;
    let core = match &chip.core {
        desc::Core::Avr(core) if !core.checked => {
            return unsupported(format!("{name}'s core is not checked"));
        }
        desc::Core::Avr(core) => core,
        _ => {
            return unsupported(format!("{name} is not an AVR"));
        }
    };
    if let Some(instructions) = INSTRUCTION_SETS.iter().find(|set| set.name == core.instruction_set)
    {
        return Ok((core, instructions));
    }
    let known: Vec<_> = INSTRUCTION_SETS.iter().map(|set| set.name).collect();
    unsupported(format!(
        "{name} runs {}, where the CPU cores run {}",
        core.instruction_set,
        known.join(", ")
    ))
}

/// Whether the chip has CLKMSR, which selects its clock in place of fuses.
fn has_clkmsr(chip: &Chip) -> bool {
    let mut cpus = chip.peripherals.iter().filter(|peripheral| peripheral.kind == "cpu");
    cpus.any(|cpu| has_register(cpu, clkcr::CLKMSR_REGISTER.name))
}

/// The clock sources that the CKSEL fuses of the chip select from, or its
/// CLKMSR, as its description gives them.
fn clocks(chip: &Chip, core: &desc::AvrCore, fuses: &[FuseByte]) -> Result<fuses::Clocks, Error> {
    let (name, has_clkmsr) = (&chip.name, has_clkmsr(chip));
    let Some(clocks) = &core.clocks else {
        return unsupported(format!("{name}'s core does not describe its clock sources"));
    };
    let mut sources = [fuses::Source::Reserved; 16];
    let cksel = fuses.iter().flat_map(|byte| &byte.fields).find(|field| field.name == "CKSEL");
    let width = if has_clkmsr { Some(clkcr::CLKMS_WIDTH) } else { cksel.map(|field| field.width) };
    if width.is_none_or(|width| clocks.cksel.len() != 1 << width) {
        return unsupported(format!("CKSEL selects from {} clock sources", clocks.cksel.len()));
    }
    for (source, named) in sources.iter_mut().zip(&clocks.cksel) {
        let Some(known) = fuses::Source::named(named) else {
            return unsupported(format!("a clock source {named}"));
        };
        *source = known;
    }
    let sut = fuses.iter().flat_map(|byte| &byte.fields).find(|field| field.name == "SUT");
    let has_short_sut = sut.is_some_and(|field| field.width == 1);
    let given = [
        ("full swing", "full_swing_crystal_hz", clocks.full_swing_crystal_hz.is_some()),
        ("low-frequency", "low_frequency_crystal_ck", clocks.low_frequency_crystal_ck.is_some()),
    ];
    let sources_of = [fuses::Source::FullSwingCrystal, fuses::Source::LowFrequencyCrystal];
    for ((what, field, given), source) in given.into_iter().zip(sources_of) {
        match (sources.contains(&source), given) {
            (true, false) => {
                return unsupported(format!(
                    "CKSEL selects the {what} crystal oscillator, without {field}"
                ));
            }
            (false, true) => {
                return unsupported(format!(
                    "{field}, where CKSEL selects no {what} crystal oscillator"
                ));
            }
            _ => {}
        }
    }
    Ok(fuses::Clocks {
        sources,
        external_max_hz: clocks.external_max_hz,
        full_swing_crystal_hz: clocks.full_swing_crystal_hz,
        low_frequency_ck: clocks.low_frequency_crystal_ck,
        reset_ck: clocks.reset_ck.unwrap_or(14),
        rc_by_osccal: clocks.rc_by_osccal.clone().leak(),
        has_short_sut,
        has_clkmsr,
    })
}

/// How many words an interrupt vector takes: one, for an RJMP, or two, for a
/// JMP.
fn vector_words(name: &str, core: &desc::AvrCore) -> Result<u32, Error> {
    match core.vector_words {
        words @ (1 | 2) => Ok(words),
        words => unsupported(format!("{name} has interrupt vectors of {words} words")),
    }
}

/// The boot loader section's sizes, one for each value of the BOOTSZ fuses,
/// each in the flash. A chip without such a section has none, nor the fuses
/// BOOTRST and BOOTSZ.
fn boot_words(
    name: &str,
    core: &desc::AvrCore,
    fuses: &[FuseByte],
    flash_words: u32,
) -> Result<Vec<u32>, Error> {
    let sizes = &core.boot_words;
    let has = |fuse| fuses.iter().flat_map(|byte| &byte.fields).any(|field| field.name == fuse);
    match (has("BOOTRST"), has("BOOTSZ")) {
        (true, true) => {}
        (false, false) if sizes.is_empty() => return Ok(Vec::new()),
        (false, false) => {
            return unsupported(format!("{name} has boot sizes, but no fuses BOOTRST and BOOTSZ"));
        }
        _ => return unsupported(format!("{name} has one of BOOTRST and BOOTSZ without the other")),
    }
    let bootsz = fuses.iter().flat_map(|byte| &byte.fields).find(|field| field.name == "BOOTSZ");
    if bootsz.is_some_and(|bootsz| sizes.len() != 1 << bootsz.width) {
        return unsupported(format!(
            "{name} has {} boot sizes, not one for each BOOTSZ",
            sizes.len()
        ));
    }
    if let Some(size) = sizes.iter().find(|&&size| size == 0 || size > flash_words) {
        return unsupported(format!("a boot section of {size} words, in flash of {flash_words}"));
    }
    Ok(sizes.clone())
}

fn bytes(count: u32) -> String {
    if count == 1 { "1 byte".to_owned() } else { format!("{count} bytes") }
}

fn single_char(text: &str) -> Option<char> {
    let mut chars = text.chars();
    chars.next().filter(|_| chars.next().is_none())
}

struct Planner<'a> {
    chip: &'a Chip,
    /// The part's memory sizes, where its chip leaves them to its parts.
    part: &'a desc::Part,
    /// The pads on the pins of the part's package.
    packaged: BTreeSet<String>,
    /// Who has claimed each address.
    claimed: BTreeMap<u16, String>,
    /// Who shares each address that several models have bits of.
    shared: BTreeMap<u16, Vec<String>>,
    instructions: &'static Instructions,
    flash_words: u32,
    ram_start: u16,
    ram_end: u16,
    mapped: Vec<Mapped>,
    io_names: Vec<Option<String>>,
    fuses: Vec<FuseByte>,
    locks: Vec<FuseByte>,
    signature: Vec<u8>,
    serial_number: Option<(u32, u32)>,
    vector_words: u32,
    boot_words: Vec<u32>,
    sph: bool,
    eind_mask: u8,
    rampz_mask: u8,
    clocks: fuses::Clocks,
    osccal_bits: u8,
    ports: Vec<PlannedPort>,
    models: Vec<Planned>,
    jtag: Option<JtagPins>,
    /// The name of the PLL, which the system model takes with the CPU's
    /// registers.
    pll: Option<(String, pll::Kind)>,
    /// The name of the ATtiny85's PLL.
    fast_pll: Option<String>,
}

impl<'a> Planner<'a> {
    /// Work out the core, the memories and the registers' names.
    fn new(chip: &'a Chip, part: &str) -> Result<Self, Error> {
        let name = &chip.name;
        let (core, instructions) = avr_core(chip)?;
        let Some(part) = chip.parts.iter().find(|p| p.name == part) else {
            return unsupported(format!("{name} has no part {part}"));
        };
        if !part.checked {
            return unsupported(format!("part {} is not checked", part.name));
        }
        let package = chip.packages.iter().find(|p| p.name == part.package);
        let package = package.expect("the description gives each part's package");
        if !package.checked {
            return unsupported(format!("package {} is not checked", package.name));
        }
        let fuses = fuses(chip, part)?;
        let clocks = clocks(chip, core, &fuses)?;
        let packaged = package.pins.iter().flat_map(|(_, pads)| pads.iter().cloned()).collect();

        let mut planner = Planner {
            chip,
            part,
            packaged,
            claimed: BTreeMap::new(),
            shared: BTreeMap::new(),
            instructions,
            flash_words: 0,
            ram_start: 0,
            ram_end: 0,
            mapped: Vec::new(),
            io_names: Vec::new(),
            fuses,
            locks: Vec::new(),
            signature: core.signature.clone(),
            serial_number: core.serial_number,
            vector_words: vector_words(name, core)?,
            boot_words: Vec::new(),
            sph: true,
            eind_mask: 0,
            rampz_mask: 0,
            clocks,
            osccal_bits: 0,
            ports: Vec::new(),
            models: Vec::new(),
            jtag: None,
            pll: None,
            fast_pll: None,
        };
        let (start, size) = planner.memory("flash", "prog")?;
        if start != 0 || !(size / 2).is_power_of_two() {
            return unsupported(format!("flash of {size:#x} bytes from {start:#x}"));
        }
        planner.flash_words = size / 2;
        let (start, size) = planner.memory("sram", "data")?;
        let end = u64::from(start) + u64::from(size) - 1;
        if start < u32::from(instructions.io_start) || end > 0xFFFF {
            return unsupported(format!("SRAM at {start:#x}..={end:#x}"));
        }
        (planner.ram_start, planner.ram_end) = (start as u16, end as u16);

        planner.mapped = planner.mapped()?;
        planner.io_names = io_names(chip, instructions.io_start, planner.ram_start)?;
        planner.locks = fuse_bytes("lock", &chip.locks_of(part))?;
        planner.boot_words = boot_words(name, core, &planner.fuses, planner.flash_words)?;
        Ok(planner)
    }

    /// The non-volatile memories that the data space has, each after SRAM.
    fn mapped(&self) -> Result<Vec<Mapped>, Error> {
        let mut mapped = Vec::new();
        for (name, nvm) in MAPPED {
            if !self.chip.memories.iter().any(|memory| memory.name == name) {
                continue;
            }
            let (start, size) = self.memory(name, "data")?;
            let end = u64::from(start) + u64::from(size) - 1;
            if start <= u32::from(self.ram_end) || end > 0xFFFF {
                return unsupported(format!("{name} at {start:#x}..={end:#x}"));
            }
            if nvm == Nvm::Flash && size != self.flash_words * 2 {
                return unsupported(format!("{name} of {size:#x} bytes, which is not the flash"));
            }
            mapped.push(Mapped { nvm, start: start as u16, size: size as u16 });
        }
        Ok(mapped)
    }

    /// The start and size of the memory `name` in the address space
    /// `space`, which has to be checked.
    fn memory(&self, name: &str, space: &str) -> Result<(u32, u32), Error> {
        let chip = &self.chip.name;
        let Some(memory) = self.chip.memories.iter().find(|m| m.name == name) else {
            return unsupported(format!("{chip} has no memory {name}"));
        };
        if memory.space != space {
            return unsupported(format!("{chip}'s {name} is in {}, not {space}", memory.space));
        }
        if !memory.checked {
            return unsupported(format!("memory {name} is not checked"));
        }
        let size = memory.size.or_else(|| self.part.memory.get(name).copied());
        Ok((memory.start, size.expect("the description gives each memory's size")))
    }

    /// Claim registers of one byte of a peripheral for `by`, by name and
    /// with the reset value the model gives each, and return their
    /// addresses.
    fn claim(
        &mut self,
        peripheral: &desc::Peripheral,
        by: &str,
        registers: &[(String, Option<u32>)],
    ) -> Result<Vec<u16>, Error> {
        let mut addresses = Vec::new();
        for (name, reset) in registers {
            let register = self.register(peripheral, name)?;
            if register.size != 8 {
                let width = bytes(register.size / 8);
                return unsupported(format!("{name} of {} has {width}", peripheral.name));
            }
            if let Some(reset) = *reset {
                reset_check(peripheral, register, reset)?;
            }
            addresses.push(register.address as u16);
        }
        for &address in &addresses {
            self.take(address, by)?;
        }
        Ok(addresses)
    }

    /// Claim the registers a model has, by name, and return where they are
    /// on this device and every address they cover.
    fn layout(
        &mut self,
        peripheral: &desc::Peripheral,
        by: &str,
        registers: &[ModelledRegister],
    ) -> Result<(Layout, Vec<u16>), Error> {
        self.layout_of(by, &[(peripheral, registers)])
    }

    /// Claim the registers a model has in several peripherals, as
    /// [`Planner::layout`] does in one.
    fn layout_of(
        &mut self,
        by: &str,
        parts: &[(&desc::Peripheral, &[ModelledRegister])],
    ) -> Result<(Layout, Vec<u16>), Error> {
        let mut pairs = Vec::new();
        for &(peripheral, registers) in parts {
            pairs.extend(self.pairs(peripheral, registers)?);
        }
        let addresses: Vec<u16> = pairs.iter().map(|&(address, _)| address).collect();
        for &address in &addresses {
            self.take(address, by)?;
        }
        Ok((Layout::new(pairs), addresses))
    }

    /// Claim the registers of a timer, as [`Planner::layout`] does, where TIFRn
    /// and TIMSKn may be ones that it shares with others, TIFR and TIMSK, and
    /// GTCCR is one.
    ///
    /// `flags` has each of its flags, as the model knows it, with its name and
    /// that of its enable bit. They are where the description's fields of the
    /// two say. Without fields, which a register of its own can do without,
    /// they are where the model has them.
    fn timer_layout(
        &mut self,
        peripheral: &desc::Peripheral,
        registers: &[ModelledRegister],
        flags: &[(u8, &str, &str)],
    ) -> Result<(Layout, Vec<u16>), Error> {
        let name = &peripheral.name[..];
        let n = peripheral.n.as_deref().unwrap_or_default();
        let is_shared = |register: &ModelledRegister| {
            let name = register.name.strip_suffix("{n}").unwrap_or(register.name);
            self.shared_register(name, peripheral)
        };
        let (mut own, mut shared) = (Vec::new(), Vec::new());
        for &register in registers {
            match is_shared(&register) {
                Some(found) => shared.push((register, found)),
                None => own.push(register),
            }
        }
        let mut pairs = self.pairs(peripheral, &own)?;
        for &(address, _) in &pairs {
            self.take(address, name)?;
        }
        for (register, found) in &shared {
            reset_check(peripheral, found, register.reset.expect("a timer's registers reset"))?;
            if !found.checked || found.size != 8 {
                return unsupported(format!("{} is not checked, or not a byte", found.name));
            }
            self.share(found.address as u16, name)?;
            pairs.push((found.address as u16, register.bytes[0]));
        }
        let addresses = pairs.iter().map(|&(address, _)| address).collect();
        let register = |pattern: &str| -> Result<&desc::Register, Error> {
            let shared = shared.iter().find(|(register, _)| register.name == pattern);
            match shared {
                Some((_, found)) => Ok(found),
                None => self.register(peripheral, &pattern.replace("{n}", n)),
            }
        };
        let places = |pattern: &str, names: Vec<String>| -> Result<Vec<Option<u8>>, Error> {
            let fields = &register(pattern)?.fields;
            let place = |name: &String| {
                let field = fields.iter().find(|field| field.name == *name);
                field.map(|field| field.mask() as u8)
            };
            Ok(names.iter().map(place).collect())
        };
        let numbered = |pattern: &&str| pattern.replace("{n}", n);
        let raised = places("TIFR{n}", flags.iter().map(|(_, flag, _)| numbered(flag)).collect())?;
        let enabled =
            places("TIMSK{n}", flags.iter().map(|(.., enable)| numbered(enable)).collect())?;
        if raised != enabled {
            return unsupported(format!("{name}'s flags and their enable bits differ in place"));
        }
        let layout = Layout::new(pairs);
        let placed: Option<Vec<u8>> = raised.iter().copied().collect();
        match placed {
            Some(placed) => {
                let model = flags.iter().map(|&(flag, ..)| flag);
                Ok((layout.with_flags(placed.into_iter().zip(model)), addresses))
            }
            None if raised.iter().all(Option::is_none) && shared.is_empty() => {
                Ok((layout, addresses))
            }
            None => unsupported(format!("the description does not place all of {name}'s flags")),
        }
    }

    /// The register `name` that `peripheral` shares with others, if it does.
    fn shared_register(
        &self,
        name: &str,
        peripheral: &desc::Peripheral,
    ) -> Option<&'a desc::Register> {
        let shared = self.chip.shared.iter().find(|shared| shared.register.name == name)?;
        shared.by.contains(&peripheral.name).then_some(&shared.register)
    }

    /// The pairs of the address on the device and the address the model
    /// knows it by, for every byte of a peripheral's registers that a model
    /// has.
    fn pairs(
        &self,
        peripheral: &desc::Peripheral,
        registers: &[ModelledRegister],
    ) -> Result<Vec<(u16, u16)>, Error> {
        let mut pairs = Vec::new();
        for &ModelledRegister { name, bytes, reset } in registers {
            let name = match (&peripheral.n, name.contains("{n}")) {
                (Some(n), true) => name.replace("{n}", n),
                (None, true) => {
                    return unsupported(format!("{} has no number for {name}", peripheral.name));
                }
                (_, false) => name.to_owned(),
            };
            let name = &name[..];
            let register = self.register(peripheral, name)?;
            if register.size as usize != bytes.len() * 8 {
                return unsupported(format!(
                    "{name} of {}: {} in the description, {} in our model",
                    peripheral.name,
                    self::bytes(register.size / 8),
                    self::bytes(bytes.len() as u32),
                ));
            }
            if let Some(reset) = reset {
                reset_check(peripheral, register, reset)?;
            }
            pairs.extend((register.address as u16..).zip(bytes.iter().copied()));
        }
        Ok(pairs)
    }

    /// A peripheral's register, which has to be checked.
    fn register(
        &self,
        peripheral: &'a desc::Peripheral,
        name: &str,
    ) -> Result<&'a desc::Register, Error> {
        let peripheral_name = &peripheral.name;
        match peripheral.registers.iter().find(|register| register.name == name) {
            Some(register) if register.checked => Ok(register),
            Some(_) => unsupported(format!("{peripheral_name}.{name} is not checked")),
            None => unsupported(format!("{peripheral_name} has no register {name}")),
        }
    }

    /// Claim the register at `address`, which others claim too, for `by`.
    fn share(&mut self, address: u16, by: &str) -> Result<(), Error> {
        let sharers = self.shared.entry(address).or_default();
        sharers.push(by.to_owned());
        if sharers.len() == 1 { self.take(address, by) } else { Ok(()) }
    }

    fn take(&mut self, address: u16, by: &str) -> Result<(), Error> {
        if let Some(other) = self.claimed.insert(address, by.to_owned()) {
            let name = &self.io_names[usize::from(address - self.instructions.io_start)];
            let name = name.as_deref().unwrap_or("");
            return unsupported(format!("both {other} and {by} claim {name} at {address:#x}"));
        }
        Ok(())
    }

    /// The number of a peripheral's vector, from 0 for RESET.
    fn vector(&self, peripheral: &desc::Peripheral, name: &str) -> Result<u32, Error> {
        if !peripheral.checked {
            return unsupported(format!("{} is not checked", peripheral.name));
        }
        match peripheral.interrupts.iter().find(|interrupt| interrupt.name == name) {
            // The chip passes the interrupt requests as one bit a vector.
            Some(interrupt) if interrupt.number >= u64::BITS => unsupported(format!(
                "{}'s {name} is vector {}, past the chip's {}",
                peripheral.name,
                interrupt.number,
                u64::BITS
            )),
            Some(interrupt) => Ok(interrupt.number),
            None => unsupported(format!("{} has no interrupt {name}", peripheral.name)),
        }
    }

    /// The vector of a peripheral's interrupt that the chips' datasheets name
    /// differently: one of `names`.
    fn vector_of(&self, peripheral: &desc::Peripheral, names: &[&str]) -> Result<u32, Error> {
        let named = |name: &&&str| peripheral.interrupts.iter().any(|i| i.name == **name);
        self.vector(peripheral, names.iter().find(named).unwrap_or(&names[0]))
    }

    /// The pin of a peripheral's `signal`, if the part has one.
    fn optional_pin(
        &self,
        peripheral: &desc::Peripheral,
        signal: &str,
    ) -> Result<Option<Pin>, Error> {
        match self.pins_of(peripheral, signal)?[..] {
            [] => Ok(None),
            [pin] => Ok(Some(pin)),
            _ => unsupported(format!("several pins carry {}'s {signal}", peripheral.name)),
        }
    }

    /// Whether a checked pad of the part's package, one that is not on a
    /// port, carries a peripheral's signal `signal`.
    fn dedicated_pad(&self, peripheral: &desc::Peripheral, signal: &str) -> Result<bool, Error> {
        let carries = |pad: &&desc::Pad| {
            pad.functions.iter().any(|function| {
                function.peripheral.as_ref() == Some(&peripheral.name) && function.signal == signal
            })
        };
        let pads: Vec<_> = self.pads().filter(|pad| carries(pad)).collect();
        match pads[..] {
            [] => Ok(false),
            [pad] if !pad.checked => unsupported(format!("pad {} is not checked", pad.name)),
            [pad] if pad.port.is_some() => {
                unsupported(format!("{}'s {signal} is on a port pin", peripheral.name))
            }
            [_] => Ok(true),
            _ => unsupported(format!("several pins carry {}'s {signal}", peripheral.name)),
        }
    }

    /// The pads that a peripheral's signal can be on: those with a pin on the
    /// part's package, and those of the ports, which the chip has in every
    /// package.
    fn pads(&self) -> impl Iterator<Item = &'a desc::Pad> {
        let reachable = |pad: &&desc::Pad| pad.port.is_some() || self.packaged.contains(&pad.name);
        self.chip.pads.iter().filter(reachable)
    }

    /// The port pins that carry a peripheral's signal
    /// `signal`, such as `"TXD"` or `"PCINT16"`, each on a port. Their pads
    /// have to be checked.
    fn pins_of(&self, peripheral: &desc::Peripheral, signal: &str) -> Result<Vec<Pin>, Error> {
        let mut pins = Vec::new();
        for pad in self.pads() {
            let carries = pad.functions.iter().any(|function| {
                function.peripheral.as_ref() == Some(&peripheral.name) && function.signal == signal
            });
            if !carries {
                continue;
            }
            if !pad.checked {
                return unsupported(format!("pad {} is not checked", pad.name));
            }
            let port = pad.port.as_ref().and_then(|port| {
                let letter = self.ports.iter().find(|p| p.name == port.peripheral)?.letter;
                Some(Pin { port: letter, bit: u8::try_from(port.bit).ok()? })
            });
            match port {
                Some(pin) => pins.push(pin),
                None => {
                    return unsupported(format!(
                        "{}'s {signal} is on {}, not a port pin",
                        peripheral.name, pad.name
                    ));
                }
            }
        }
        Ok(pins)
    }

    /// The one pin that carries a peripheral's signal.
    fn signal(&self, peripheral: &desc::Peripheral, signal: &str) -> Result<Pin, Error> {
        match self.pins_of(peripheral, signal)?[..] {
            [pin] => Ok(pin),
            [] => unsupported(format!(
                "no pin of {} carries {}'s {signal}",
                self.part.name, peripheral.name
            )),
            _ => unsupported(format!("several pins carry {}'s {signal}", peripheral.name)),
        }
    }

    /// The pins of a peripheral's numbered signals, such as `PCINT0` to
    /// `PCINT23` for `"PCINT"`, by number.
    fn signals(
        &self,
        peripheral: &desc::Peripheral,
        group: &str,
    ) -> Result<Vec<(u32, Pin)>, Error> {
        let mut numbers = BTreeSet::new();
        for pad in self.pads() {
            for function in &pad.functions {
                if function.peripheral.as_ref() != Some(&peripheral.name) {
                    continue;
                }
                let number =
                    function.signal.strip_prefix(group).and_then(|n| n.parse::<u32>().ok());
                if let Some(number) = number {
                    numbers.insert(number);
                }
            }
        }
        let mut signals = Vec::new();
        for number in numbers {
            let signal = format!("{group}{number}");
            match self.pins_of(peripheral, &signal)?[..] {
                [pin] => signals.push((number, pin)),
                _ => {
                    return unsupported(format!(
                        "several pins carry {}'s {signal}",
                        peripheral.name
                    ));
                }
            }
        }
        Ok(signals)
    }

    fn add(&mut self, name: &str, addresses: Vec<u16>, model: Model) {
        self.models.push(Planned { name: name.to_owned(), addresses, model });
    }

    /// Refuse a chip with a register of which some models have their bits, and
    /// other bits belong to a peripheral without one: nothing would fault an
    /// access to those.
    fn shared_check(&self) -> Result<(), Error> {
        for desc::Shared { register, by } in &self.chip.shared {
            let Some(sharers) = self.shared.get(&(register.address as u16)) else { continue };
            if let Some(user) = by.iter().find(|user| !sharers.contains(user)) {
                return unsupported(format!("no model has {user}'s bits of {}", register.name));
            }
        }
        Ok(())
    }

    fn finish(self) -> Result<Device, Error> {
        if !self.models.iter().any(|planned| matches!(planned.model, Model::System { .. })) {
            return unsupported("there are no system registers: MCUSR, MCUCR and CLKPR");
        }
        self.shared_check()?;
        let reset_pin = self.pin_signal(None, "RESET")?;
        let cpu = |signal| self.pin_signal(Some("CPU"), signal);
        let xtal2 = cpu("XTAL2")?;
        let Some(xtal1) = cpu("XTAL1")?.filter(|_| xtal2.is_some() || !self.clocks.has_crystal())
        else {
            return unsupported("no pins carry XTAL1 and XTAL2");
        };
        let has_fuse =
            |name| self.fuses.iter().flat_map(|byte| &byte.fields).any(|fuse| fuse.name == name);
        let rstdisbl = has_fuse("RSTDISBL");
        match reset_pin {
            Some(SignalPin::Port(_)) if !rstdisbl => {
                return unsupported("RESET is on a port pin, but there is no fuse RSTDISBL");
            }
            Some(SignalPin::Dedicated) if rstdisbl => {
                return unsupported("there is a fuse RSTDISBL, but RESET is a pin of its own");
            }
            _ => {}
        }
        let hwb = self.hwb_pin()?;
        check_hwb(hwb, has_fuse("HWBE"))?;
        let jtagen = has_fuse("JTAGEN");
        match self.jtag {
            Some(_) if !jtagen => {
                return unsupported("there is a JTAG interface, but no fuse JTAGEN");
            }
            None if jtagen => return unsupported("there is a fuse JTAGEN, but no JTAG interface"),
            _ => {}
        }
        let thresholds = thresholds(self.chip, !self.ports.is_empty())?;
        let reset_thresholds = reset_thresholds(self.chip, reset_pin.is_some())?;
        let xtal1_thresholds = xtal1_thresholds(self.chip)?;
        Ok(Device {
            name: self.chip.name.clone(),
            part: self.part.name.clone(),
            revision: None,
            errata: Errata::default(),
            older: Vec::new(),
            supplies: self.chip.supply_pins_of(self.part),
            flash_words: self.flash_words,
            instructions: self.instructions,
            io_start: self.instructions.io_start,
            ram_start: self.ram_start,
            ram_end: self.ram_end,
            mapped: self.mapped,
            io_names: self.io_names,
            fuses: self.fuses,
            locks: self.locks,
            signature: self.signature,
            serial_number: self.serial_number,
            parameters: self.chip.checked_parameters_of(self.part),
            outputs: self.chip.checked_outputs_of(self.part).or_else(unsupported)?,
            sph: self.sph,
            eind_mask: self.eind_mask,
            rampz_mask: self.rampz_mask,
            vector_words: self.vector_words,
            boot_words: self.boot_words,
            ports: self.ports,
            thresholds,
            reset_thresholds,
            xtal1_thresholds,
            models: self.models,
            reset_pin,
            xtal1,
            xtal2,
            hwb,
            jtag: self.jtag,
            clocks: self.clocks,
            osccal_bits: self.osccal_bits,
            sleep_modes: sleep_modes(self.chip)?,
            power: PowerReduction::new(self.chip, self.instructions.io_start, self.ram_start)?,
            needs_ulp: needs_ulp(self.chip)?,
        })
    }

    /// The pin that carries `signal` of `peripheral`, or of the chip itself,
    /// such as RESET, if a pin of the part's package does: a port pin, or a
    /// pad of no port.
    fn pin_signal(
        &self,
        peripheral: Option<&str>,
        signal: &str,
    ) -> Result<Option<SignalPin>, Error> {
        let Some(pad) = self.pad_with(peripheral, signal)? else {
            return Ok(None);
        };
        if pad.port.is_none() {
            return Ok(Some(SignalPin::Dedicated));
        }
        Ok(Some(SignalPin::Port(self.port_pin(pad, signal)?)))
    }

    /// The port pin that carries the chip's HWB signal, if a pin of the
    /// part's package does.
    fn hwb_pin(&self) -> Result<Option<Pin>, Error> {
        match self.pad_with(None, "HWB")? {
            Some(pad) => Ok(Some(self.port_pin(pad, "HWB")?)),
            None => Ok(None),
        }
    }

    /// The checked pad of the part's package that carries `signal` of
    /// `peripheral`, or of the chip itself, if one does.
    fn pad_with(
        &self,
        peripheral: Option<&str>,
        signal: &str,
    ) -> Result<Option<&'a desc::Pad>, Error> {
        let carries = |pad: &&desc::Pad| {
            pad.functions
                .iter()
                .any(|f| f.peripheral.as_deref() == peripheral && f.signal == signal)
        };
        let pads: Vec<_> = self.pads().filter(|pad| carries(pad)).collect();
        let pad = match pads[..] {
            [] => return Ok(None),
            [pad] => pad,
            _ => return unsupported(format!("several pins carry {signal}")),
        };
        if !pad.checked {
            return unsupported(format!("pad {} is not checked", pad.name));
        }
        Ok(Some(pad))
    }

    /// The port pin of `pad`, which carries `signal`.
    fn port_pin(&self, pad: &desc::Pad, signal: &str) -> Result<Pin, Error> {
        let port = pad.port.as_ref();
        let pin = port.and_then(|port| {
            let planned = self.ports.iter().find(|p| p.name == port.peripheral)?;
            Some(Pin { port: planned.letter, bit: u8::try_from(port.bit).ok()? })
        });
        match pin {
            Some(pin) => Ok(pin),
            None => unsupported(format!("{signal} is on {}, not a pin of a port", pad.name)),
        }
    }
}
