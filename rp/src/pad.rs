//! The pads of the user bank and the QSPI bank, and what selects their
//! function: RP2040 datasheet sections 2.19.2 and 2.19.4, and those of the
//! RP2350, chapter 9 of its datasheet. Without another word, sections and
//! tables are the RP2040's.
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
//! SPIs, the UARTs' data, the I2Cs, PWM, the PIO blocks, the clock inputs and
//! the clock outputs have a model. A pin that is an SPI's SCK, CSn or TX drives
//! the level of the SPI's output, a net inside the chip, with its output
//! enabled. A pin that is its RX is an input, which the SPI samples. A pin that
//! is a UART's transmit data follows the UART's output, a net inside the chip,
//! as the QSPI bank's pins do the SSI's. A pin that is its receive data is an
//! input, which IO_BANK0 passes on to the UART. A pin that is an I2C's
//! SCL or SDA follows the I2C's output for it, a net inside the chip:
//! low, the pad drives low with its output enabled, and otherwise its
//! output is not enabled: "The output drivers are open-drain" (section
//! 4.3.3).
//! The I2C reads the pin itself. A pin with a PIO block as
//! its function follows the block's output level and output enable for it,
//! two nets inside the chip. A pin with PWM as its function drives the
//! level of the slice's output for it, a net inside the chip, with its
//! output enabled. Where the slice does not drive the net, as B of a slice
//! whose B pin is an input, the output is not enabled. One of the four pins
//! with a clock output as its function carries the clock of its net, which
//! cannot be inverted. One of the two with a clock input as its function is an
//! input, whose clock the clock generators take from the pin's net: see
//! [`crate::clocks`].
//!
//! The override of the input and bus keeper mode (section 2.19.4.1) are
//! not modelled, and nor is the override of the interrupt of a pin of the
//! user bank. That of a pin of the QSPI bank is held and does nothing, as
//! those pins' interrupts have no model. Slew rate and the Schmitt trigger
//! change nothing here, as a net has no slopes.
//!
//! DRIVE in a pad's control selects what it drives its pin through: "Drive
//! strength", 2, 4, 8 or 12 mA (table 346). A pad has a driver for each, of
//! which one drives.
//!
//! # The RP2350
//!
//! It has a third PIO block, which is function 8 of every pin. The clocks have
//! no model as functions of a pin.
//!
//! Its pads have isolation latches (section 9.7): while ISO of a pad's control
//! is set, as after reset, the output enable, the output level, the pulls, the
//! input enable and the drive strength that reach the pad are those of when it
//! was set. "The input signal from the pad back into the switched core domain
//! is not isolated."
//!
//! On revision A2 a pin of the user bank whose input is enabled leaks (erratum
//! RP2350-E9): once it was high, its pad's pull-down does not get it low again.
//! The net goes low here all the same, but reading the pin, or having its
//! interrupt enabled, is then a finding, unless something else drives it low. A
//! resistor on the pin is taken to be the 8.2 kohm or less that overcome the
//! leakage.
// TODO: check on hardware when a write reaches the pin. The model changes
// the pin at the edge that ends the write.

use std::iter;

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Nets, Thresholds, Wave};
use microsim_core::sim::{self, Time};
use microsim_desc::{PadDrivers, STANDARD};

use crate::bus::Refused;
use crate::spi;

/// What the datasheet gives for the digital pins, table 646.
pub(crate) struct Characteristics {
    /// The input thresholds, each at a voltage of IOVDD.
    pub thresholds: Vec<(f64, Thresholds)>,
    /// Those that VOLTAGE_SELECT selects for 1.8 V.
    pub low_thresholds: Vec<(f64, Thresholds)>,
    /// Those of XIN for a clock that is driven into it, table 649.
    pub xin_thresholds: Vec<(f64, Thresholds)>,
    /// What each pin pulls through.
    pub pad_drivers: PadDrivers,
}

/// The chip's external reset.
pub(crate) const RUN: &str = "RUN";

/// The pins of the QSPI bank, in the order the SIO and IO_QSPI have them
/// (table 20): "SCLK, SSn, SD0, SD1, SD2, SD3". The names are those of
/// section 2.19.1. The table of the pins, table 637, has them too, but
/// calls QSPI_SS QSPI_CSn. It gives SCLK's pull-down and the chip select's
/// pull-up as the pins' state in reset.
pub(crate) const QSPI: [&str; 6] =
    ["QSPI_SCLK", "QSPI_SS", "QSPI_SD0", "QSPI_SD1", "QSPI_SD2", "QSPI_SD3"];

/// The pins of the user bank. The RP2040 has GPIO0 to GPIO29 (section 2.19.1),
/// the RP2350A too, and the RP2350B all.
pub(crate) const GPIOS: [&str; 48] = [
    "GPIO0", "GPIO1", "GPIO2", "GPIO3", "GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO8", "GPIO9",
    "GPIO10", "GPIO11", "GPIO12", "GPIO13", "GPIO14", "GPIO15", "GPIO16", "GPIO17", "GPIO18",
    "GPIO19", "GPIO20", "GPIO21", "GPIO22", "GPIO23", "GPIO24", "GPIO25", "GPIO26", "GPIO27",
    "GPIO28", "GPIO29", "GPIO30", "GPIO31", "GPIO32", "GPIO33", "GPIO34", "GPIO35", "GPIO36",
    "GPIO37", "GPIO38", "GPIO39", "GPIO40", "GPIO41", "GPIO42", "GPIO43", "GPIO44", "GPIO45",
    "GPIO46", "GPIO47",
];

/// What differs between the pads of the chips, and between their registers.
pub(crate) struct Variant {
    /// The bits of a pad's control that are not reserved.
    control: u16,
    /// Where OUTOVER and OEOVER start in a pad's register in IO_BANK0 or
    /// IO_QSPI. Each has two bits.
    outover: u32,
    oeover: u32,
    /// The controls of the QSPI bank's pads after reset, in the order of
    /// [`QSPI`], and that of the user bank's.
    pub qspi_reset: [u16; 6],
    /// The pins of the QSPI bank have interrupts with a model.
    qspi_interrupts: bool,
    /// What a function of theirs other than XIP and the SIO is.
    qspi_function: &'static str,
    /// What a function without a model of one of the user bank's is.
    gpio_function: &'static str,
    pub gpio_reset: u16,
}

pub(crate) static RP2040: Variant = Variant {
    control: 0xFF,
    outover: 8,
    oeover: 12,
    // Tables 351 to 356: all have their input enabled, 4 mA drive and the
    // Schmitt trigger. SCLK is pulled down, SS pulled up, and SD0 to SD3 have
    // no pull.
    qspi_reset: [0x56, 0x5A, 0x52, 0x52, 0x52, 0x52],
    qspi_interrupts: false,
    qspi_function: "a function that the pin does not have",
    gpio_function: "a function of a pin other than the SIO, an SPI, a UART, an I2C, PWM, PIO and a \
                    clock",
    // Table 346: input enabled, 4 mA drive, pulled down, with the Schmitt
    // trigger.
    gpio_reset: 0x56,
};

pub(crate) static RP2350: Variant = Variant {
    control: 0x1FF,
    // Table 683.
    outover: 12,
    oeover: 14,
    // Section 9.3: SCK, SD0 and SD1 are pulled down, and SD2, SD3 and CSn up.
    // Tables 937 to 942: isolated, input enabled, 4 mA, Schmitt trigger.
    qspi_reset: [0x156, 0x15A, 0x156, 0x156, 0x15A, 0x15A],
    qspi_interrupts: true,
    // Table 679 has a UART and an I2C for some.
    qspi_function: "a function of a pin other than XIP and the SIO",
    gpio_function: "a function of a pin other than the SIO, an SPI, a UART, an I2C, PWM and \
                    PIO",
    // Table 885: isolated, input disabled, 4 mA, pulled down, Schmitt trigger.
    gpio_reset: 0x116,
};

/// The pads' registers in IO_BANK0 and IO_QSPI after reset (tables 286,
/// 329, 331 and 333 to 336, and tables 683 and 856 of the RP2350): no function,
/// and no override.
pub(crate) const IO_RESET: u32 = FUNCSEL_NULL;

const IRQOVER: u32 = 3 << 28;
const INOVER: u32 = 3 << 16;
const FUNCSEL: u32 = 0x1F;
/// The functions with a model, by their numbers in FUNCSEL. A pin of the
/// QSPI bank has XIP, the SIO and none (table 282). One of the user bank
/// has the SIO as its function 5 too, an SPI as its function 1, a UART as
/// its function 2, an I2C as its function 3, PWM as its function 4, PIO0 and
/// PIO1 as its functions 6 and 7, and no XIP (table 280). The clocks are
/// function 8 of some. On the RP2350 function 11 is a UART too, on the pins
/// that are its CTS and RTS as function 2 (RP2350 datasheet, table 678).
const FUNCSEL_XIP: u32 = 0;
const FUNCSEL_SPI: u32 = 1;
const FUNCSEL_UART: u32 = 2;
const FUNCSEL_I2C: u32 = 3;
const FUNCSEL_PWM: u32 = 4;
const FUNCSEL_SIO: u32 = 5;
const FUNCSEL_PIO0: u32 = 6;
const FUNCSEL_PIO1: u32 = 7;
const FUNCSEL_CLOCK: u32 = 8;
/// PIO2 of the RP2350, whose clocks are function 9 (RP2350 datasheet, table
/// 678).
const FUNCSEL_PIO2: u32 = 8;
const FUNCSEL_UART_AUX: u32 = 11;
const FUNCSEL_NULL: u32 = 31;

/// ISO: "Pad isolation control. Remove this once the pad is configured by
/// software" (RP2350 datasheet, table 885).
const ISO: u16 = 1 << 8;
/// OD: "Output disable. Has priority over output enable from peripherals".
const OD: u16 = 1 << 7;
/// IE: "Input enable".
const IE: u16 = 1 << 6;
/// Where DRIVE starts, which has two bits.
const DRIVE: u16 = 4;
/// The kinds of output of the chip's description that DRIVE selects.
const STRENGTHS: [&str; 4] = ["drive_2mA", STANDARD, "drive_8mA", "drive_12mA"];
/// PUE: "Pull up enable".
const PUE: u16 = 1 << 3;
/// PDE: "Pull down enable".
const PDE: u16 = 1 << 2;

/// The signal a pin has besides the SIO's.
#[derive(Clone, Copy)]
pub(crate) enum Signal {
    /// The SSI's or the QMI's output for a pin of the QSPI bank, a net.
    Xip(NetId),
    /// A UART's transmit data, the net of its output.
    UartTx(NetId),
    /// The receive data of UART0 or UART1.
    UartRx(usize),
    /// A UART's CTS or RTS, for hardware flow control, which has no
    /// model.
    UartFlow,
    /// None with a model.
    None,
}

impl Signal {
    /// The signal of GPIO `pin` with function 2, where `tx` are the nets
    /// of the UARTs' outputs.
    ///
    /// Table 280: the pins are a UART's TX, RX, CTS and RTS in turn, and
    /// GPIO0 to GPIO3, GPIO12 to GPIO19, GPIO28 and GPIO29 are UART0's. RP2350
    /// datasheet, table 678: it goes on like that up to GPIO47.
    pub fn of_gpio(pin: usize, tx: [NetId; 2]) -> Signal {
        let uart = uart_of_gpio(pin);
        match pin % 4 {
            0 => Signal::UartTx(tx[uart]),
            1 => Signal::UartRx(uart),
            _ => Signal::UartFlow,
        }
    }

    /// The signal of GPIO `pin` of the RP2350 with function 11, if it has one.
    ///
    /// RP2350 datasheet, table 678: the pins that are a UART's CTS and RTS as
    /// function 2 are its TX and RX.
    pub fn of_gpio_aux(pin: usize, tx: [NetId; 2]) -> Option<Signal> {
        let uart = uart_of_gpio(pin);
        match pin % 4 {
            2 => Some(Signal::UartTx(tx[uart])),
            3 => Some(Signal::UartRx(uart)),
            _ => None,
        }
    }
}

/// Which UART GPIO `pin` can be of.
fn uart_of_gpio(pin: usize) -> usize {
    (pin + 4) / 8 % 2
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
    /// GPIO0 to GPIO7 and GPIO16 to GPIO23 are SPI0's. RP2350 datasheet, table
    /// 678: it goes on like that up to GPIO47.
    pub fn of_gpio(pin: usize, outputs: [spi::Outputs; 2]) -> SpiSignal {
        let spi = pin / 8 % 2;
        match pin % 4 {
            0 => SpiSignal::Rx(spi),
            role => SpiSignal::Out(outputs[spi].of_role(role)),
        }
    }
}

/// What a pin of the user bank is with a clock as its function.
#[derive(Clone, Copy)]
pub(crate) enum ClockSignal {
    /// CLOCK GPOUT0 to GPOUT3: which one, and the net of its generator's
    /// output.
    Out(usize, NetId),
    /// CLOCK GPIN0 or GPIN1.
    In(usize),
}

/// The nets that carry a PIO block's output level and output enable for a
/// pin, inside the chip.
#[derive(Clone, Copy)]
pub(crate) struct PioNets {
    pub out: NetId,
    pub oe: NetId,
}

/// Add the input of a digital pin on `net` to the chip being built, which
/// reads by the voltage between the chip's rails.
pub(crate) fn input_add(
    sim: &mut sim::Builder,
    net: NetId,
    thresholds: &[(f64, Thresholds)],
) -> InputId {
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let now = sim.now();
    sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now)
}

/// Add the input of a digital pin as [`input_add`] does, for a pin whose
/// bank's VOLTAGE_SELECT switches it to other thresholds: see
/// [`crate::voltage_select`].
pub(crate) fn input_add_switched(
    sim: &mut sim::Builder,
    net: NetId,
    characteristics: &Characteristics,
) -> InputId {
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let now = sim.now();
    let Characteristics { thresholds, low_thresholds, .. } = characteristics;
    let sets = vec![thresholds.clone(), low_thresholds.clone()];
    sim.nets_mut().input_add_switched(net, rails, sets, now)
}

/// What an isolated pad holds.
#[derive(Clone, Copy)]
pub(crate) struct Latch {
    /// The pad's control as it was isolated.
    control: u16,
    /// What the pad did to its pin.
    drive: Drive,
}

/// A pad, with the net of its pin.
#[derive(Clone, Copy)]
pub(crate) struct Pad {
    pub net: NetId,
    /// The pad's drivers on the net, one for each value of DRIVE.
    pub drivers: [DriverId; 4],
    /// What the pad reads the pin as, whether or not its input is enabled.
    pub reads: InputId,
    variant: &'static Variant,
    /// The pad's control register, and what it is after reset.
    control: u16,
    reset: u16,
    /// What the pad has instead while ISO of its control is set.
    latch: Option<Latch>,
    /// When the pad's input was last enabled.
    input_since: Time,
    /// The pad's input leaks: erratum RP2350-E9.
    pub leaks: bool,
    /// The pad's register in IO_BANK0 or IO_QSPI.
    pub io: u32,
    /// The SIO's output level and output enable for the pin.
    pub out: bool,
    pub oe: bool,
    /// The nets of each PIO block's output level and output enable for the
    /// pin, which only the user bank's pins have. The RP2040 has no PIO2.
    pub pio: [Option<PioNets>; 3],
    /// The net of the PWM's output for the pin, which only the user bank's
    /// pins have.
    pub pwm: Option<NetId>,
    /// What the pin is with an SPI as its function, which only the user
    /// bank's pins have.
    pub spi: Option<SpiSignal>,
    /// The net of the I2C's SCL or SDA that the pin is with an I2C as its
    /// function, which only the user bank's pins have.
    pub i2c: Option<NetId>,
    /// The clock that the pin has as its function 8, if it has one.
    pub clock: Option<ClockSignal>,
    /// What the pin is besides the SIO's.
    pub signal: Signal,
    /// The UART's signal that the pin is with function 11, if it has one.
    pub uart_aux: Option<Signal>,
}

impl Pad {
    /// The pad of the pin `name`, on `net`, with the pins' `characteristics`,
    /// and `reset` as its control register, as after reset, pulling its pin
    /// as that says.
    pub fn new(
        sim: &mut sim::Builder,
        (name, net): (&str, NetId),
        characteristics: &Characteristics,
        (variant, reset): (&'static Variant, u16),
        signal: Signal,
    ) -> Pad {
        let drivers = STRENGTHS
            .map(|kind| sim.driver_add(net, characteristics.pad_drivers.of_kind(name, kind)));
        let reads = input_add_switched(sim, net, characteristics);
        let (out, oe, pio, pwm, spi, i2c) = (false, false, [None; 3], None, None, None);
        let io = IO_RESET;
        let mut pad = Pad {
            net,
            drivers,
            reads,
            variant,
            control: reset,
            reset,
            latch: None,
            input_since: Time::ZERO,
            leaks: false,
            io,
            out,
            oe,
            pio,
            pwm,
            spi,
            i2c,
            clock: None,
            signal,
            uart_aux: None,
        };
        if reset & ISO != 0 {
            pad.latch = Some(Latch { control: reset, drive: pad.drive(sim.nets()) });
        }
        let (drive, now) = (pad.drive(sim.nets()), sim.now());
        sim.nets_mut().drive(pad.driver(), drive, now);
        pad
    }

    /// The driver of the strength that the control selects.
    fn driver(&self) -> DriverId {
        self.drivers[usize::from(self.arrived() >> DRIVE & 3)]
    }

    /// The pad's control register.
    pub fn control(&self) -> u32 {
        self.control.into()
    }

    /// The control as it reaches the pad: what the latch holds, if it is
    /// isolated.
    fn arrived(&self) -> u16 {
        self.latch.map_or(self.control, |latch| latch.control)
    }

    /// Take the write of `value` to the control register at `time`, if the
    /// model has what it asks for.
    pub fn control_set(&mut self, value: u32, nets: &Nets, time: Time) -> Result<(), Refused> {
        let control = value as u16 & self.variant.control;
        if control & (PUE | PDE) == PUE | PDE {
            return Err(Refused::Unmodelled("a pad's bus keeper mode, with both pulls enabled"));
        }
        let enabled = self.input_enabled();
        match (self.latch, control & ISO != 0) {
            // "The control signals currently presented to that pad are latched"
            // (section 9.7), which does not say of a write that changes them
            // too which ones those are.
            (None, true) if (control ^ self.control) & !ISO != 0 => {
                let what = "a write that isolates a pad and changes the rest of its control";
                return Err(Refused::Unmodelled(what));
            }
            (None, true) => {
                self.latch = Some(Latch { control: self.control, drive: self.drive(nets) });
            }
            (Some(_), false) => self.latch = None,
            _ => {}
        }
        self.control = control;
        if !enabled && self.input_enabled() {
            self.input_since = time;
        }
        Ok(())
    }

    /// What the isolation latches hold as the switched core goes off, "the
    /// control signals currently presented" to them (section 9.7). A clock
    /// stops then, at a level that nobody knows.
    pub fn latched(&self, nets: &Nets) -> Latch {
        let drive = match self.drive(nets) {
            Drive::Clock(_) => Drive::Unknown,
            drive => drive,
        };
        Latch { control: self.arrived(), drive }
    }

    /// Have the pad, which is as after a reset, hold `latch`: "the pre-power
    /// down state continues to be maintained until user software starts up and
    /// clears the ISO bit" (section 9.7).
    pub fn latch_keep(&mut self, latch: Latch) {
        self.latch = Some(latch);
    }

    /// Reset the control register, as RESETS does. "The ISO control bits are
    /// not reset by the PADS register block reset", which "has no effect on
    /// isolated pads" (section 9.7).
    pub fn control_reset(&mut self) {
        self.control = self.reset & !ISO | self.control & ISO;
    }

    /// The bits of the pad's register in IO_BANK0 or IO_QSPI that are not
    /// reserved: IRQOVER, INOVER, OEOVER, OUTOVER and FUNCSEL.
    pub fn io_bits(&self) -> u32 {
        let Variant { outover, oeover, .. } = self.variant;
        IRQOVER | INOVER | 3 << oeover | 3 << outover | FUNCSEL
    }

    /// Whether the model has what a value of the pad's register in
    /// IO_BANK0 or IO_QSPI asks for.
    pub fn io_check(&self, io: u32) -> Result<(), Refused> {
        match (io & FUNCSEL, self.signal) {
            (FUNCSEL_SIO | FUNCSEL_NULL, _)
            | (FUNCSEL_XIP, Signal::Xip(_))
            | (FUNCSEL_UART, Signal::UartTx(_) | Signal::UartRx(_)) => {}
            (FUNCSEL_UART_AUX, _) if self.uart_aux.is_some() => {}
            (FUNCSEL_SPI, _) if self.spi.is_some() => {}
            (FUNCSEL_I2C, _) if self.i2c.is_some() => {}
            (FUNCSEL_PWM, _) if self.pwm.is_some() => {}
            (function, _) if self.pio_of(function).is_some() => {}
            (FUNCSEL_CLOCK, _) if self.clock.is_some() => {
                let inverted = io >> self.variant.outover & 3 == 1;
                if matches!(self.clock, Some(ClockSignal::Out(..))) && inverted {
                    return Err(Refused::Unmodelled("an inverted clock output (OUTOVER)"));
                }
            }
            (_, Signal::Xip(_)) => {
                return Err(Refused::Unmodelled(self.variant.qspi_function));
            }
            (FUNCSEL_UART, Signal::UartFlow) => {
                return Err(Refused::Unmodelled("a pin for a UART's hardware flow control"));
            }
            _ => return Err(Refused::Unmodelled(self.variant.gpio_function)),
        }
        if io & INOVER != 0 {
            return Err(Refused::Unmodelled("an override of a pin's input"));
        }
        match (io & IRQOVER, self.signal) {
            (0, _) => Ok(()),
            (_, Signal::Xip(_)) if !self.variant.qspi_interrupts => Ok(()),
            _ => Err(Refused::Unmodelled("an override of a pin's interrupt")),
        }
    }

    /// What the pad does to its pin: what the latch holds, if it is isolated.
    ///
    /// The selected function gives an output level and an output enable,
    /// either of which the register in IO_QSPI can invert or force. With
    /// the output enabled, and not disabled by the pad's control, the pad
    /// drives the level. Otherwise it pulls: "A pull-up or pull-down can
    /// be enabled, to set the output signal level when the output driver
    /// is disabled" (section 2.19.4).
    pub fn drive(&self, nets: &Nets) -> Drive {
        if let Some(latch) = self.latch {
            return latch.drive;
        }
        // Without a function the output is not enabled, as the pins have
        // only their pulls in reset (table 637). No level is known for it.
        let (out, oe) = match (self.io & FUNCSEL, self.selected()) {
            (FUNCSEL_XIP, Signal::Xip(net))
            | (FUNCSEL_UART | FUNCSEL_UART_AUX, Signal::UartTx(net)) => match nets.level(net) {
                Level::High => (Some(true), true),
                Level::Low => (Some(false), true),
                _ => (None, false),
            },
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
            (FUNCSEL_CLOCK, _) if self.follows_clock().is_some() => (None, true),
            _ => match self.follows_pio() {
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
        };
        let oe = match self.io >> self.variant.oeover & 3 {
            0 => oe,
            1 => !oe,
            2 => false,
            _ => true,
        };
        let out = match self.io >> self.variant.outover & 3 {
            0 => out,
            1 => out.map(|out| !out),
            2 => Some(false),
            _ => Some(true),
        };
        if oe && self.control & OD == 0 {
            return match out {
                Some(true) => Drive::High,
                Some(false) => Drive::Low,
                None => self.follows_clock().map_or(Drive::Unknown, |net| match nets.wave(net) {
                    Wave::Clock { clock, .. } => Drive::Clock(clock),
                    Wave::Steady(Level::Low) => Drive::Low,
                    Wave::Steady(_) => Drive::Unknown,
                }),
            };
        }
        match (self.control & PUE != 0, self.control & PDE != 0) {
            (true, false) => Drive::PullUp,
            (false, true) => Drive::PullDown,
            // Both is bus keeper mode, which no control gets to hold.
            _ => Drive::HighZ,
        }
    }

    /// What the pin is besides the SIO's, with the function that it has.
    fn selected(&self) -> Signal {
        match self.io & FUNCSEL {
            FUNCSEL_UART_AUX => self.uart_aux.unwrap_or(Signal::None),
            _ => self.signal,
        }
    }

    /// Whether the pin has a function whose signals are nets inside the chip:
    /// any but the SIO's.
    pub fn has_inner_signal(&self) -> bool {
        !matches!(self.io & FUNCSEL, FUNCSEL_SIO | FUNCSEL_NULL)
    }

    /// The nets of the PIO block whose output the pin follows, if it has
    /// one as its function.
    pub fn follows_pio(&self) -> Option<PioNets> {
        self.pio_of(self.io & FUNCSEL)
    }

    /// The nets of the PIO block that is the function `function` of the pin, if
    /// one is.
    fn pio_of(&self, function: u32) -> Option<PioNets> {
        match function {
            FUNCSEL_PIO0 => self.pio[0],
            FUNCSEL_PIO1 => self.pio[1],
            FUNCSEL_PIO2 => self.pio[2],
            _ => None,
        }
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

    /// The net of the clock output that the pin follows, if it has one as its
    /// function.
    pub fn follows_clock(&self) -> Option<NetId> {
        match (self.io & FUNCSEL, self.clock) {
            (FUNCSEL_CLOCK, Some(ClockSignal::Out(_, net))) => Some(net),
            _ => None,
        }
    }

    /// Which clock output the pin has as its function, if it has one.
    pub fn clock_output(&self) -> Option<usize> {
        match (self.io & FUNCSEL, self.clock) {
            (FUNCSEL_CLOCK, Some(ClockSignal::Out(index, _))) => Some(index),
            _ => None,
        }
    }

    /// Which clock input the pin has as its function, if it has one.
    pub fn clock_input(&self) -> Option<usize> {
        match (self.io & FUNCSEL, self.clock) {
            (FUNCSEL_CLOCK, Some(ClockSignal::In(index))) => Some(index),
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
        match (self.io & FUNCSEL, self.selected()) {
            (FUNCSEL_UART | FUNCSEL_UART_AUX, Signal::UartRx(uart)) => Some(uart),
            _ => None,
        }
    }

    /// Whether the pad's input is enabled.
    pub fn input_enabled(&self) -> bool {
        self.arrived() & IE != 0
    }

    /// Have the pin driven as the control says, at the time being processed,
    /// as no clock is between a function's output and its pin.
    pub fn settle(&self, cx: &mut BusCx) {
        for (driver, drive) in self.drives(cx.nets) {
            if cx.nets.drive_of(driver) != drive {
                cx.pass_on(driver, drive);
            }
        }
    }

    /// What each of the pad's drivers does. The one that the control selects is
    /// the first, so that a change of the strength never lets go of the pin.
    pub fn drives(&self, nets: &Nets) -> impl Iterator<Item = (DriverId, Drive)> + use<> {
        let selected = self.driver();
        let others = self.drivers.into_iter().filter(move |&driver| driver != selected);
        iter::once((selected, self.drive(nets))).chain(others.map(|driver| (driver, Drive::HighZ)))
    }

    /// The level the chip sees on the pin, read by `by`.
    ///
    /// A floating pin reads as 0, but on hardware it would be noise: if
    /// something on the board is connected to it, that is a finding. A pin
    /// nothing is connected to is usually one the firmware does not look
    /// at, although it reads the whole register. A pin at a voltage between
    /// the pad's thresholds, or driven to a level nobody knows, reads as 0
    /// and is always a finding.
    ///
    /// A pad whose input is disabled gives a 0, whatever is on its pin. On an
    /// RP2040 B1 GPIO_IN reads as 0 then, and GPIOx_STATUS has INFROMPAD and
    /// INTOPERI clear. The RP2350's GPIO_IN is 0 after reset, when every pad of
    /// its user bank has its input disabled (table 19 of its datasheet).
    pub fn input(&self, by: &'static str, cx: &mut BusCx) -> bool {
        self.input_at(by, cx.time(), cx)
    }

    /// The level the chip saw on the pin at `time`, which is not in the
    /// future, read by `by` as [`Pad::input`] reads it.
    pub fn input_at(&self, by: &'static str, time: Time, cx: &mut BusCx) -> bool {
        if !self.input_enabled() {
            return false;
        }
        match cx.nets.reading_at(self.reads, time) {
            Level::High => return true,
            Level::Low if self.leaks && self.is_held_by_leakage(time, cx.nets) => {
                cx.report(Finding::unknown_input(self.net, time, by));
            }
            Level::Low => {}
            Level::Floating => {
                if cx.nets.component_count(self.net) > 1 {
                    cx.report(Finding::floating_input(self.net, time, by));
                }
            }
            Level::Unknown | Level::Conflict => {
                cx.report(Finding::unknown_input(self.net, time, by));
            }
        }
        false
    }

    /// Whether the leakage of the pad's input may move the pin's voltage now.
    ///
    /// RP2350 datasheet, erratum RP2350-E9: with the input enabled "and the
    /// voltage on the pad [...] within the undefined logic region", the pad
    /// sources some 120 uA. What drives or supplies the pin overcomes that.
    pub fn leaks_between_thresholds(&self, nets: &Nets) -> bool {
        self.leaks
            && self.input_enabled()
            && nets.reading(self.reads) == Level::Unknown
            && nets.forcing(self.net).is_empty()
            && !nets.is_held(self.net)
    }

    /// Whether the pin, which would be low at `time`, stays between the
    /// thresholds by the leakage of the pad's input.
    ///
    /// RP2350 datasheet, erratum RP2350-E9: the "leakage will hold the pad at
    /// around 2.2 V", which "the pad pull-down" "isn't strong enough" against.
    /// It starts between VIL and VIH, and so when the pin comes down from high,
    /// and ends when the input is disabled. A pin that nothing is connected to
    /// is left alone, as in [`Pad::input`].
    fn is_held_by_leakage(&self, time: Time, nets: &Nets) -> bool {
        if self.drive(nets) != Drive::PullDown
            || nets.component_count(self.net) < 2
            || !nets.forcing(self.net).is_empty()
            || nets.is_held(self.net)
            || nets.elements_on(self.net).next().is_some()
        {
            return false;
        }
        let was_low = |level| level == Level::Low;
        !was_low(nets.reading_at(self.reads, self.input_since))
            || nets
                .reading_changes_in(self.reads, self.input_since..=time)
                .any(|change| !was_low(change.to))
    }
}

#[cfg(all(test, feature = "rp2040"))]
pub(crate) mod tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_core::peripheral::Size;
    use microsim_core::sim::Sim;
    use microsim_core::sim::net::SourceId;
    use microsim_core::{ComponentFault, Fault, FindingKind};

    use super::*;
    use crate::rp2040::RUN;
    use crate::tests::{config, release, rom_with};

    const GPIO_IN: u32 = 0xD000_0004;
    const GPIO_HI_IN: u32 = 0xD000_0008;
    const GPIO0_PAD: u32 = 0x4001_C004;
    const INTR0: u32 = 0x4001_40F0;

    /// VIL and VIH by IOVDD: RP2040-datasheet build 4c5ccacb2c2f table 646.
    const TABLE_646: [(f64, f64, f64); 2] = [(2.5, 0.7, 1.7), (3.3, 0.8, 2.0)];

    /// A chip that loops for ever with its IOVDD at `supply` volts, with a
    /// source that holds `pin` at `volts` above GND. No driver but the chip's
    /// own is on the pin. USB_VDD, pin 48, is on 3.3 V of its own, as it needs
    /// 3.135 V (table 655).
    pub(crate) fn held(supply: f64, pin: &str, volts: f64) -> (Standalone, SourceId) {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", supply);
        let net = sim.net_add("HELD");
        let source = sim.source_add(net, rails.gnd, volts);
        let usb = sim.net_add("USB_VDD");
        sim.source_add(usb, rails.gnd, 3.3);
        // nop, and a branch back to it.
        let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
        let id = Mcu::builder("U1", config(&rom))
            .pad(pin, net)
            .supply("48", usb)
            .rails(rails)
            .build(&mut sim)
            .unwrap();
        (Standalone { sim, id, rails }, source)
    }

    /// Assert that `result` is the finding of an unknown level on the held pin.
    #[track_caller]
    pub(crate) fn assert_unknown<T>(result: Result<T, Fault>, what: &str) {
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, .. }, .. }) = result
        else {
            panic!("no finding: {what}")
        };
        assert_eq!((kind, net.as_deref()), (FindingKind::UnknownInput, Some("HELD")), "{what}");
    }

    /// A pin of either bank reads low up to VIL and high from VIH, whatever its
    /// pull. Table 646. GPIO0 is pulled down after reset, and QSPI_SS up
    /// (tables 346 and 356).
    #[test]
    fn a_pin_reads_low_up_to_vil_and_high_from_vih() {
        for (supply, vil, vih) in TABLE_646 {
            for (pin, register, bit) in [("GPIO0", GPIO_IN, 1), ("QSPI_SS", GPIO_HI_IN, 2)] {
                for (volts, level) in [(0.0, 0), (vil, 0), (vih, bit), (supply, bit)] {
                    let (mut chip, _) = held(supply, pin, volts);
                    let read = chip.read(register, Size::Word);
                    assert_eq!(read, Ok(level), "{pin} at {volts} V of {supply} V");
                }
            }
        }
    }

    /// A pin between VIL and VIH is a finding, as table 646 does not say what
    /// it reads as. A 1.8 V output on a chip at 3.3 V is one.
    #[test]
    fn a_pin_between_vil_and_vih_is_a_finding() {
        for (supply, vil, vih) in TABLE_646 {
            for volts in [vil + 0.01, vih - 0.01] {
                let (mut chip, _) = held(supply, "GPIO0", volts);
                assert_unknown(chip.read(GPIO_IN, Size::Word), &format!("{volts} of {supply}"));
            }
        }
        let (mut chip, _) = held(3.3, "GPIO0", 1.8);
        assert_unknown(chip.read(GPIO_IN, Size::Word), "1.8 of 3.3");
    }

    /// With the default thresholds, a chip on less than 2.5 V reads only a pin
    /// at a rail. Its RUN is at one, so the chip runs.
    ///
    /// Section 2.19.4: "By default the pad input thresholds are valid for an
    /// IOVDD voltage between 2.5 V and 3.3 V. Using a voltage of 1.8 V with the
    /// default input thresholds is a safe operating mode, though it will result
    /// in input thresholds that don't meet specification."
    #[test]
    fn below_2v5_the_default_thresholds_are_sure_only_at_the_rails() {
        for supply in [1.62, 1.8, 2.49] {
            for (volts, level) in [(0.0, 0), (supply, 1)] {
                let (mut chip, _) = held(supply, "GPIO0", volts);
                assert_eq!(chip.read(GPIO_IN, Size::Word), Ok(level), "{volts} of {supply}");
            }
            for volts in [0.01, supply - 0.01] {
                let (mut chip, _) = held(supply, "GPIO0", volts);
                assert_unknown(chip.read(GPIO_IN, Size::Word), &format!("{volts} of {supply}"));
            }
            let (mut chip, _) = held(supply, RUN, supply);
            chip.advance_to(Time::from_us(10)).unwrap();
            assert!(!chip.chip.held_in_reset());
            let (mut chip, _) = held(supply, RUN, supply - 0.01);
            assert_unknown(chip.advance_to(Time::from_us(10)), "RUN");
        }
    }

    /// A pin without a pull that only another supply holds has that supply's
    /// level. Table 346: with 0x40 only the pad's input is enabled.
    #[test]
    fn a_pin_without_a_pull_reads_the_supply_it_is_tied_to() {
        let (mut chip, _) = held(3.3, "GPIO0", 2.5);
        release(&mut chip, "PADS_BANK0");
        chip.write(GPIO0_PAD, Size::Word, 0x40).unwrap();
        assert_eq!(chip.read(GPIO_IN, Size::Word), Ok(1));
    }

    /// The interrupts see a pin's edges and levels by its voltage too. Table
    /// 287: bits 0 to 3 of INTR0 are GPIO0's LEVEL_LOW, LEVEL_HIGH, EDGE_LOW
    /// and EDGE_HIGH.
    #[test]
    fn an_interrupt_sees_a_pin_rise_past_vih() {
        let (mut chip, source) = held(3.3, "GPIO0", 0.8);
        release(&mut chip, "IO_BANK0");
        let time = chip.sim.now() + Time::from_us(1);
        chip.advance_to(time).unwrap();
        assert_eq!(chip.read(INTR0, Size::Word).map(|intr| intr & 0xF), Ok(0b0001));
        // The read took the chip a few cycles past `time`.
        chip.advance_to(time + Time::from_us(1)).unwrap();
        chip.sim.source_set(source, 2.0);
        chip.advance_to(time + Time::from_us(2)).unwrap();
        assert_eq!(chip.read(INTR0, Size::Word).map(|intr| intr & 0xF), Ok(0b1010));
    }

    /// RUN holds the chip in reset up to VIL and lets it run from VIH, and
    /// between them the chip may do either. Table 646, and table 635, which
    /// has RUN as a digital pin.
    #[test]
    fn run_holds_the_chip_in_reset_up_to_vil() {
        for (supply, vil, vih) in TABLE_646 {
            for (volts, in_reset) in [(vil, true), (vih, false)] {
                let (mut chip, _) = held(supply, RUN, volts);
                chip.advance_to(Time::from_us(10)).unwrap();
                assert_eq!(chip.chip.held_in_reset(), in_reset, "{volts} V of {supply} V");
            }
            let (mut chip, _) = held(supply, RUN, vih - 0.01);
            assert_unknown(chip.advance_to(Time::from_us(10)), "RUN");
        }
    }

    /// TESTEN enables the test mode from VIH, and the debug pins leave their
    /// idle level at VIL. Tables 635 and 646.
    #[test]
    fn testen_and_the_debug_pins_read_by_their_voltage() {
        for (supply, vil, vih) in TABLE_646 {
            for (pin, idle, other) in [("TESTEN", vil, vih), ("SWCLK", vih, vil), ("SWD", vih, vil)]
            {
                let run = |volts| held(supply, pin, volts).0.advance_to(Time::from_us(10));
                assert!(run(idle).is_ok(), "{pin} at {idle} V of {supply} V");
                let fault = run(other).err();
                let Some(Fault::Component {
                    fault: ComponentFault::Peripheral { peripheral, .. },
                    ..
                }) = fault
                else {
                    panic!("{pin} at {other} V of {supply} V does not fault")
                };
                assert_eq!(peripheral, pin);
                assert_unknown(run(vih - 0.01), pin);
            }
        }
    }
}
