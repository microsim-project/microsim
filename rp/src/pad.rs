//! The pads of the QSPI bank, and what selects their function: RP2040
//! datasheet sections 2.19.2 and 2.19.4.
//!
//! A pad is the chip's side of a pin. Its control register, in PADS_QSPI,
//! enables its pulls and its input, and can disable its output. Its
//! register in IO_QSPI selects the function whose output and output
//! enable it gets, and can override either (figure 36). The peripherals
//! share the pads: the SIO drives the pins through them, and reads them.
//!
//! With the XIP function a pad follows an output of the SSI, which is a
//! net inside the chip: driven, it is the output's level with the output
//! enabled, and released, the output is not enabled. The pads' own
//! peripheral, PADS_QSPI, follows those nets.
//!
//! The override of the input and bus keeper mode (section 2.19.4.1) are
//! not modelled. The
//! override of the interrupt is held and does nothing, as the pins'
//! interrupts have no model. Drive strength, slew rate and the Schmitt
//! trigger change nothing here, as a net has a level and no voltage.
// TODO: check on hardware what a pad with its input disabled reads as.
// The datasheet does not say, so reading one is a fault.
// TODO: check on hardware when a write reaches the pin. The model changes
// the pin at the edge that ends the write.
// TODO: check on hardware how old the level is that a read returns. The
// model reads the level at the start of the reading cycle, without the
// delay of the synchroniser inputs have on the chip.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};

use crate::bus::Refused;

/// The pins of the QSPI bank, in the order the SIO and IO_QSPI have them
/// (table 20): "SCLK, SSn, SD0, SD1, SD2, SD3". The names are those of
/// section 2.19.1. The table of the pins, table 637, has them too, but
/// calls QSPI_SS QSPI_CSn. It gives SCLK's pull-down and the chip select's
/// pull-up as the pins' state in reset.
pub(crate) const QSPI: [&str; 6] =
    ["QSPI_SCLK", "QSPI_SS", "QSPI_SD0", "QSPI_SD1", "QSPI_SD2", "QSPI_SD3"];

/// The pads' controls after reset, in that order (tables 351 to 356). All
/// have their input enabled, 4 mA drive and the Schmitt trigger. SCLK is
/// pulled down, SS pulled up, and SD0 to SD3 have no pull.
pub(crate) const QSPI_RESET: [u8; 6] = [0x56, 0x5A, 0x52, 0x52, 0x52, 0x52];

/// The pads' registers in IO_QSPI after reset (tables 329, 331 and 333 to
/// 336): no function, and no override.
pub(crate) const IO_RESET: u32 = FUNCSEL_NULL;

/// The bits of a pad's register in IO_QSPI that are not reserved: IRQOVER,
/// INOVER, OEOVER, OUTOVER and FUNCSEL.
pub(crate) const IO_BITS: u32 = 3 << 28 | INOVER | 3 << OEOVER | 3 << OUTOVER | FUNCSEL;

const INOVER: u32 = 3 << 16;
/// Where OEOVER and OUTOVER start. Each has two bits.
const OEOVER: u32 = 12;
const OUTOVER: u32 = 8;
const FUNCSEL: u32 = 0x1F;
/// The functions a pin of the QSPI bank has (table 282), by their numbers
/// in FUNCSEL.
const FUNCSEL_XIP: u32 = 0;
const FUNCSEL_SIO: u32 = 5;
const FUNCSEL_NULL: u32 = 31;

/// OD: "Output disable. Has priority over output enable from peripherals".
const OD: u8 = 1 << 7;
/// IE: "Input enable".
const IE: u8 = 1 << 6;
/// PUE: "Pull up enable".
const PUE: u8 = 1 << 3;
/// PDE: "Pull down enable".
const PDE: u8 = 1 << 2;

/// A pad, with the net of its pin.
#[derive(Clone, Copy)]
pub(crate) struct Pad {
    pub net: NetId,
    /// The pad's driver on the net.
    pub driver: DriverId,
    /// Bits 7 to 0 of the pad's control register. The others are
    /// reserved.
    pub control: u8,
    /// The pad's register in IO_QSPI.
    pub io: u32,
    /// The SIO's output level and output enable for the pin.
    pub out: bool,
    pub oe: bool,
    /// The net of the SSI's output for the pin.
    pub xip: NetId,
}

impl Pad {
    /// Whether the model has what a control register's value asks for.
    pub fn check(control: u8) -> Result<(), Refused> {
        match control & (PUE | PDE) == PUE | PDE {
            true => Err(Refused::Unmodelled("a pad's bus keeper mode, with both pulls enabled")),
            false => Ok(()),
        }
    }

    /// Whether the model has what a value of the register in IO_QSPI asks
    /// for.
    pub fn check_io(io: u32) -> Result<(), Refused> {
        match io & FUNCSEL {
            FUNCSEL_XIP | FUNCSEL_SIO | FUNCSEL_NULL => {}
            _ => return Err(Refused::Unmodelled("a function that the pin does not have")),
        }
        match io & INOVER {
            0 => Ok(()),
            _ => Err(Refused::Unmodelled("an override of a pin's input")),
        }
    }

    /// What the pad does to its pin.
    ///
    /// The selected function gives an output level and an output enable,
    /// either of which the register in IO_QSPI can invert or force. With
    /// the output enabled, and not disabled by the pad's control, the pad
    /// drives the level. Otherwise it pulls: "A pull-up or pull-down can
    /// be enabled, to set the output signal level when the output driver
    /// is disabled" (section 2.19.4).
    pub fn drive(&self, nets: &Nets) -> Drive {
        // Without a function the output is not enabled, as the pins have
        // only their pulls in reset (table 637). No level is known for it.
        let (out, oe) = match self.io & FUNCSEL {
            FUNCSEL_XIP => match nets.level(self.xip) {
                Level::High => (Some(true), true),
                Level::Low => (Some(false), true),
                _ => (None, false),
            },
            FUNCSEL_SIO => (Some(self.out), self.oe),
            _ => (None, false),
        };
        let oe = match self.io >> OEOVER & 3 {
            0 => oe,
            1 => !oe,
            2 => false,
            _ => true,
        };
        let out = match self.io >> OUTOVER & 3 {
            0 => out,
            1 => out.map(|out| !out),
            2 => Some(false),
            _ => Some(true),
        };
        if oe && self.control & OD == 0 {
            return match out {
                Some(true) => Drive::High,
                Some(false) => Drive::Low,
                None => Drive::Unknown,
            };
        }
        match (self.control & PUE != 0, self.control & PDE != 0) {
            (true, false) => Drive::PullUp,
            (false, true) => Drive::PullDown,
            // Both is bus keeper mode, which no control gets to hold.
            _ => Drive::HighZ,
        }
    }

    /// Have the pin driven as the control says.
    pub fn settle(&self, cx: &mut BusCx) {
        let drive = self.drive(cx.nets);
        if cx.nets.drive_of(self.driver) != drive {
            cx.drive(self.driver, drive);
        }
    }

    /// The level the chip sees on the pin, read by `by`.
    ///
    /// A floating pin reads as 0, but on hardware it would be noise: if
    /// something on the board is connected to it, that is a finding. A pin
    /// nothing is connected to is usually one the firmware does not look
    /// at, although it reads the whole register. A pin driven to a level
    /// nobody knows reads as 0 and is always a finding.
    pub fn input(&self, by: &'static str, cx: &mut BusCx) -> Result<bool, Refused> {
        if self.control & IE == 0 {
            return Err(Refused::Unmodelled("a read of a pin whose pad has its input disabled"));
        }
        let time = cx.time();
        match cx.nets.level_at(self.net, time) {
            Level::High => return Ok(true),
            Level::Low => {}
            Level::Floating => {
                if cx.nets.driver_count(self.net) > 1 {
                    cx.report(Finding::floating_input(self.net, time, by));
                }
            }
            Level::Unknown | Level::Conflict => {
                cx.report(Finding::unknown_input(self.net, time, by));
            }
        }
        Ok(false)
    }
}
