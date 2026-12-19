//! The pads of the user bank and the QSPI bank, and what selects their
//! function: RP2040 datasheet sections 2.19.2 and 2.19.4.
//!
//! A pad is the chip's side of a pin. Its control register, in PADS_BANK0
//! or PADS_QSPI, enables its pulls and its input, and can disable its
//! output. Its register in IO_BANK0 or IO_QSPI selects the function whose
//! output and output enable it gets, and can override either (figure 36).
//! The peripherals share the pads: the SIO drives the pins through them,
//! and reads them.
//!
//! With the XIP function a pad of the QSPI bank follows an output of the
//! SSI, which is a net inside the chip: driven, it is the output's level
//! with the output enabled, and released, the output is not enabled. The
//! pads' own peripheral, PADS_QSPI, follows those nets.
//!
//! Of the functions of the user bank's pins (table 280), the SIO, the
//! SPIs, the UARTs' data, the I2Cs, PWM and the PIO blocks have a model. A pin
//! that is an SPI's SCK, CSn or TX drives the level of the SPI's output, a net
//! inside the chip, with its output enabled. A pin that is its RX is an
//! input, which the SPI samples. A pin that is a UART's
//! transmit data follows the UART's output, a net inside the chip, as the
//! QSPI bank's pins do the SSI's. A pin that is its receive data is an
//! input, which IO_BANK0 passes on to the UART. A pin that is an I2C's
//! SCL or SDA follows the I2C's output for it, a net inside the chip:
//! low, the pad drives low with its output enabled, and otherwise its
//! output is not enabled: "The output drivers are open-drain" (section
//! 4.3.3).
//! The I2C reads the pin itself. A pin with PIO0 or PIO1 as
//! its function follows the block's output level and output enable for it,
//! two nets inside the chip. A pin with PWM as its function drives the
//! level of the slice's output for it, a net inside the chip, with its
//! output enabled. Where the slice does not drive the net, as B of a slice
//! whose B pin is an input, the output is not enabled.
//!
//! The override of the input and bus keeper mode (section 2.19.4.1) are
//! not modelled, and nor is the override of the interrupt of a pin of the
//! user bank. That of a pin of the QSPI bank is held and does nothing, as
//! those pins' interrupts have no model. Drive strength, slew rate and the
//! Schmitt trigger change nothing here, as a net has a level and no voltage.
// TODO: check on hardware what a pad with its input disabled reads as.
// The datasheet does not say, so reading one is a fault.
// TODO: check on hardware when a write reaches the pin. The model changes
// the pin at the edge that ends the write.
// TODO: check on hardware how old the level is that a read returns. The
// model reads the level at the start of the reading cycle, without the
// delay of the synchroniser inputs have on the chip.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets, Resistances};
use microsim_core::sim::{self, Time};

use crate::bus::Refused;
use crate::spi;

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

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

/// The pins of the user bank, GPIO0 to GPIO29 (section 2.19.1).
pub(crate) const GPIOS: [&str; 30] = [
    "GPIO0", "GPIO1", "GPIO2", "GPIO3", "GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO8", "GPIO9",
    "GPIO10", "GPIO11", "GPIO12", "GPIO13", "GPIO14", "GPIO15", "GPIO16", "GPIO17", "GPIO18",
    "GPIO19", "GPIO20", "GPIO21", "GPIO22", "GPIO23", "GPIO24", "GPIO25", "GPIO26", "GPIO27",
    "GPIO28", "GPIO29",
];

/// The control of a pad of the user bank after reset (table 346): input
/// enabled, 4 mA drive, pulled down, with the Schmitt trigger.
pub(crate) const GPIO_RESET: u8 = 0x56;

/// The pads' registers in IO_BANK0 and IO_QSPI after reset (tables 286,
/// 329, 331 and 333 to 336): no function, and no override.
pub(crate) const IO_RESET: u32 = FUNCSEL_NULL;

/// The bits of a pad's register in IO_BANK0 or IO_QSPI that are not
/// reserved: IRQOVER, INOVER, OEOVER, OUTOVER and FUNCSEL.
pub(crate) const IO_BITS: u32 = IRQOVER | INOVER | 3 << OEOVER | 3 << OUTOVER | FUNCSEL;

const IRQOVER: u32 = 3 << 28;
const INOVER: u32 = 3 << 16;
/// Where OEOVER and OUTOVER start. Each has two bits.
const OEOVER: u32 = 12;
const OUTOVER: u32 = 8;
const FUNCSEL: u32 = 0x1F;
/// The functions with a model, by their numbers in FUNCSEL. A pin of the
/// QSPI bank has XIP, the SIO and none (table 282). One of the user bank
/// has the SIO as its function 5 too, an SPI as its function 1, a UART as
/// its function 2, an I2C as its function 3, PWM as its function 4, PIO0 and
/// PIO1 as its functions 6 and 7, and no XIP (table 280).
const FUNCSEL_XIP: u32 = 0;
const FUNCSEL_SPI: u32 = 1;
const FUNCSEL_UART: u32 = 2;
const FUNCSEL_I2C: u32 = 3;
const FUNCSEL_PWM: u32 = 4;
const FUNCSEL_SIO: u32 = 5;
const FUNCSEL_PIO0: u32 = 6;
const FUNCSEL_PIO1: u32 = 7;
const FUNCSEL_NULL: u32 = 31;

/// OD: "Output disable. Has priority over output enable from peripherals".
const OD: u8 = 1 << 7;
/// IE: "Input enable".
const IE: u8 = 1 << 6;
/// PUE: "Pull up enable".
const PUE: u8 = 1 << 3;
/// PDE: "Pull down enable".
const PDE: u8 = 1 << 2;

/// The signal a pin has besides the SIO's.
#[derive(Clone, Copy)]
pub(crate) enum Signal {
    /// The SSI's output for a pin of the QSPI bank, a net.
    Xip(NetId),
    /// A UART's transmit data, the net of its output.
    UartTx(NetId),
    /// The receive data of UART0 or UART1.
    UartRx(usize),
    /// A UART's CTS or RTS, for hardware flow control, which has no
    /// model.
    UartFlow,
}

impl Signal {
    /// The signal of GPIO `pin` with function 2, where `tx` are the nets
    /// of the UARTs' outputs.
    ///
    /// Table 280: the pins are a UART's TX, RX, CTS and RTS in turn, and
    /// GPIO0 to GPIO3, GPIO12 to GPIO19, GPIO28 and GPIO29 are UART0's.
    pub fn of_gpio(pin: usize, tx: [NetId; 2]) -> Signal {
        let uart = (pin + 4) / 8 % 2;
        match pin % 4 {
            0 => Signal::UartTx(tx[uart]),
            1 => Signal::UartRx(uart),
            _ => Signal::UartFlow,
        }
    }
}

/// What a pin of the user bank is with an SPI as its function.
#[derive(Clone, Copy)]
pub(crate) enum SpiSignal {
    /// SCK, CSn or TX, the net of the SPI's output.
    Out(NetId),
    /// The receive data of SPI0 or SPI1.
    Rx(usize),
}

impl SpiSignal {
    /// The signal of GPIO `pin` with function 1, where `outputs` are the
    /// SPIs' outputs.
    ///
    /// Table 280: the pins are an SPI's RX, CSn, SCK and TX in turn, and
    /// GPIO0 to GPIO7 and GPIO16 to GPIO23 are SPI0's.
    pub fn of_gpio(pin: usize, outputs: [spi::Outputs; 2]) -> SpiSignal {
        let spi = pin / 8 % 2;
        match pin % 4 {
            0 => SpiSignal::Rx(spi),
            role => SpiSignal::Out(outputs[spi].of_role(role)),
        }
    }
}

/// The nets that carry a PIO block's output level and output enable for a
/// pin, inside the chip.
#[derive(Clone, Copy)]
pub(crate) struct PioNets {
    pub out: NetId,
    pub oe: NetId,
}

/// A pad, with the net of its pin.
#[derive(Clone, Copy)]
pub(crate) struct Pad {
    pub net: NetId,
    /// The pad's driver on the net.
    pub driver: DriverId,
    /// Bits 7 to 0 of the pad's control register. The others are
    /// reserved.
    pub control: u8,
    /// The pad's register in IO_BANK0 or IO_QSPI.
    pub io: u32,
    /// The SIO's output level and output enable for the pin.
    pub out: bool,
    pub oe: bool,
    /// The nets of PIO0's and PIO1's output level and output enable for
    /// the pin, which only the user bank's pins have.
    pub pio: Option<[PioNets; 2]>,
    /// The net of the PWM's output for the pin, which only the user bank's
    /// pins have.
    pub pwm: Option<NetId>,
    /// What the pin is with an SPI as its function, which only the user
    /// bank's pins have.
    pub spi: Option<SpiSignal>,
    /// The net of the I2C's SCL or SDA that the pin is with an I2C as its
    /// function, which only the user bank's pins have.
    pub i2c: Option<NetId>,
    /// What the pin is besides the SIO's.
    pub signal: Signal,
}

impl Pad {
    /// A pad on `net` with `control` as its control register, as after
    /// reset, pulling its pin as that says.
    pub fn new(sim: &mut sim::Builder, net: NetId, control: u8, signal: Signal) -> Pad {
        let driver = sim.add_driver(net, RESISTANCES);
        let (out, oe, pio, pwm, spi, i2c) = (false, false, None, None, None, None);
        let io = IO_RESET;
        let pad = Pad { net, driver, control, io, out, oe, pio, pwm, spi, i2c, signal };
        let (drive, now) = (pad.drive(sim.nets()), sim.now());
        sim.nets_mut().drive(pad.driver, drive, now);
        pad
    }

    /// Whether the model has what a control register's value asks for.
    pub fn check(control: u8) -> Result<(), Refused> {
        match control & (PUE | PDE) == PUE | PDE {
            true => Err(Refused::Unmodelled("a pad's bus keeper mode, with both pulls enabled")),
            false => Ok(()),
        }
    }

    /// Whether the model has what a value of the pad's register in
    /// IO_BANK0 or IO_QSPI asks for.
    pub fn check_io(&self, io: u32) -> Result<(), Refused> {
        match (io & FUNCSEL, self.signal) {
            (FUNCSEL_SIO | FUNCSEL_NULL, _)
            | (
                FUNCSEL_SPI | FUNCSEL_I2C | FUNCSEL_PWM | FUNCSEL_PIO0 | FUNCSEL_PIO1,
                Signal::UartTx(_) | Signal::UartRx(_) | Signal::UartFlow,
            )
            | (FUNCSEL_XIP, Signal::Xip(_))
            | (FUNCSEL_UART, Signal::UartTx(_) | Signal::UartRx(_)) => {}
            (_, Signal::Xip(_)) => {
                return Err(Refused::Unmodelled("a function that the pin does not have"));
            }
            (FUNCSEL_UART, _) => {
                return Err(Refused::Unmodelled("a pin for a UART's hardware flow control"));
            }
            _ => {
                return Err(Refused::Unmodelled(
                    "a function of a pin other than the SIO, an SPI, a UART, an I2C, PWM and PIO",
                ));
            }
        }
        if io & INOVER != 0 {
            return Err(Refused::Unmodelled("an override of a pin's input"));
        }
        match (io & IRQOVER, self.signal) {
            (0, _) | (_, Signal::Xip(_)) => Ok(()),
            _ => Err(Refused::Unmodelled("an override of a pin's interrupt")),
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
        let (out, oe) = match (self.io & FUNCSEL, self.signal) {
            (FUNCSEL_XIP, Signal::Xip(net)) | (FUNCSEL_UART, Signal::UartTx(net)) => {
                match nets.level(net) {
                    Level::High => (Some(true), true),
                    Level::Low => (Some(false), true),
                    _ => (None, false),
                }
            }
            (FUNCSEL_SIO, _) => (Some(self.out), self.oe),
            (FUNCSEL_SPI, _) => match self.follows_spi().map(|net| nets.level(net)) {
                Some(Level::High) => (Some(true), true),
                Some(Level::Low) => (Some(false), true),
                _ => (None, false),
            },
            // The I2C drives its lines low or not at all: "drivers drive
            // a signal low, or when not driven the signal will be pulled
            // high" (section 4.3.1.3).
            (FUNCSEL_I2C, _) => match self.follows_i2c().map(|net| nets.level(net)) {
                Some(Level::Low) => (Some(false), true),
                Some(Level::High) => (Some(true), false),
                _ => (None, false),
            },
            (FUNCSEL_PWM, _) => match self.follows_pwm().map(|net| nets.level(net)) {
                Some(Level::High) => (Some(true), true),
                Some(Level::Low) => (Some(false), true),
                _ => (None, false),
            },
            (FUNCSEL_PIO0 | FUNCSEL_PIO1, _) => match self.follows_pio() {
                Some(pio) => {
                    let out = match nets.level(pio.out) {
                        Level::High => Some(true),
                        Level::Low => Some(false),
                        _ => None,
                    };
                    (out, nets.level(pio.oe) == Level::High)
                }
                None => (None, false),
            },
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

    /// The nets of the PIO block whose output the pin follows, if it has
    /// PIO0 or PIO1 as its function.
    pub fn follows_pio(&self) -> Option<PioNets> {
        let block = match self.io & FUNCSEL {
            FUNCSEL_PIO0 => 0,
            FUNCSEL_PIO1 => 1,
            _ => return None,
        };
        self.pio.map(|pio| pio[block])
    }

    /// The net of the PWM's output that the pin follows, if it has PWM as
    /// its function.
    pub fn follows_pwm(&self) -> Option<NetId> {
        match self.io & FUNCSEL {
            FUNCSEL_PWM => self.pwm,
            _ => None,
        }
    }

    /// The net of the I2C's SCL or SDA that the pin follows, if it has an
    /// I2C as its function.
    pub fn follows_i2c(&self) -> Option<NetId> {
        match self.io & FUNCSEL {
            FUNCSEL_I2C => self.i2c,
            _ => None,
        }
    }

    /// The net of the SPI's output that the pin follows, if it has an SPI
    /// as its function and is its SCK, CSn or TX.
    pub fn follows_spi(&self) -> Option<NetId> {
        match (self.io & FUNCSEL, self.spi) {
            (FUNCSEL_SPI, Some(SpiSignal::Out(net))) => Some(net),
            _ => None,
        }
    }

    /// The SPI whose receive data the pin is, if it has that function.
    pub fn receives_for_spi(&self) -> Option<usize> {
        match (self.io & FUNCSEL, self.spi) {
            (FUNCSEL_SPI, Some(SpiSignal::Rx(spi))) => Some(spi),
            _ => None,
        }
    }

    /// The UART whose receive data the pin is, if it has that function.
    pub fn receives_for(&self) -> Option<usize> {
        match (self.io & FUNCSEL, self.signal) {
            (FUNCSEL_UART, Signal::UartRx(uart)) => Some(uart),
            _ => None,
        }
    }

    /// Whether the pad's input is enabled.
    pub fn input_enabled(&self) -> bool {
        self.control & IE != 0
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
        self.input_at(by, cx.time(), cx)
    }

    /// The level the chip saw on the pin at `time`, which is not in the
    /// future, read by `by` as [`Pad::input`] reads it.
    pub fn input_at(&self, by: &'static str, time: Time, cx: &mut BusCx) -> Result<bool, Refused> {
        if self.control & IE == 0 {
            return Err(Refused::Unmodelled("a read of a pin whose pad has its input disabled"));
        }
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
