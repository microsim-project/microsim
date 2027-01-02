//! An AVR chip, built from a [`Device`]: memories, peripherals and the
//! top-level machine.
//!
//! Modelled peripherals: the I/O ports, the external and pin change interrupts,
//! the EEPROM, Timer/Counter0, the 16-bit Timer/Counters with their PWM modes,
//! compare outputs and input capture, USART0, the general purpose I/O
//! registers, the system registers for sleep, MCU control and the clock
//! prescaler, the watchdog, the JTAG interface's pins with its TAP controller
//! held in Test-Logic-Reset, and the reset logic: the start-up time after
//! power-on, the RESET pin and the watchdog's reset. An access to any other I/O
//! register is a fault that names the register: a register without a model
//! that acted as plain memory could make broken firmware look like it works.
//!
//! The chip is a device in a [`Sim`], run by
//! [`microsim_core::chip`] like every other chip. Peripherals read the nets
//! and change their own registers; what they want changed outside the chip
//! (pin drivers) they ask for as effects, which the simulation applies after
//! they have run.

use std::collections::BTreeMap;
use std::sync::Arc;

use microsim_core::chip::{
    self, BoardClock, BuildError, Chip, Core, DomainId, Io, IoAccess, Machine, NoSuchPad, Request,
    SharedState, StartCx, Step, oscillator,
};
use microsim_core::param::{Param, Parameter, Params};
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::task::Async;
use microsim_core::peripheral::{AddressMap, MemoryRequest, PeripheralId, Peripherals, Size};
pub use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, NetId, Rails, Square};
use microsim_core::sim::{Builder, Measured, Rate, Sim, Time};
use microsim_core::{ComponentId, FindingKind, Lines, PeripheralFault};
use microsim_desc::{PadDrivers, param_set};
use microsim_loader::{LoadError, Segment};
use microsim_proto::usb::{Connection, Pins as UsbPins};

use super::cpu::{self, AvrCpu, Cpu, InstructionSet, Snapshot, flag};
use super::device::{
    Device, FlowPins, Gated, Mapped, Model, Nvm, Pin, Planned, PortControl, SELFPROGEN, SignalPin,
    Timer16Pins,
};
pub use super::eeprom::Eeprom;
use super::fuses::{self, Place, Selected};
use super::gpio::{self, Pins, Takeover};
use super::gpior::Gpior;
use super::gtccr::Gtccr;
use super::sleep::{Asleep, Mode, Slept};
use super::system::{Jtd, NO_CALIBRATION, System};
use super::{
    Bus, ComponentFault, Cycles, adc, comparator, eeprom, exint, fast_timer, jtag, lin, reset, spi,
    spm, timer, timer8, timer10, timer16, twi, twi_slave, usart, usb, usi, vlm, wdt, xmem, xtal1,
};
use crate::ccp::Ccp;
use crate::clock_switch::Fused;
use crate::fast_pll::{CpuSource, FastPll};
use crate::portcr::Portcr;
use crate::power::{self, Gate, Reduction};
use crate::ram_interface::RamInterface;
use crate::rc::RcOscillator;
use crate::remap::Remap;
use crate::signature::signature_check;
use crate::{Shared, Vectors, didr, edge_detector, timer8_16, tocpm, ulp_erratum};

/// The electrical characteristics of the bus keepers, whose strength the
/// datasheet does not give.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// A megaAVR chip: a device in a [`Sim`].
pub type Mcu = Machine<Cpu>;

/// A simulation with a single megaAVR chip in it.
pub type Standalone = chip::Standalone<Cpu>;

/// The same with the reduced core, AVRrc, of the ATtiny10 and its like.
#[cfg(feature = "rc")]
pub mod reduced {
    use microsim_core::chip::{self, Machine};

    use crate::ReducedCpu;

    /// A chip with the reduced core: a device in a
    /// [`Sim`](microsim_core::sim::Sim).
    pub type Mcu = Machine<ReducedCpu>;

    /// A simulation with a single such chip in it.
    pub type Standalone = chip::Standalone<ReducedCpu>;
}

/// What a chip is built from: the device, its fuses and the clock the board
/// may drive into it.
///
/// The fuses start as the chip is shipped: running from the internal RC
/// oscillator at 8 MHz, divided by 8 (DS40002061B section 9.2.1). How far that
/// oscillator is off 8 MHz is the parameter fRC. The methods change the fuses
/// by name, as the device's description has them:
///
/// ```
/// # use microsim_avr::atmega328p;
/// # use microsim_avr::chip::Config;
/// // The full swing crystal oscillator, not divided.
/// let config = Config::new(atmega328p::device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8");
/// assert_eq!(config.fuse_value("CKSEL"), 0b0111);
/// ```
///
/// A crystal is a part of the board, between the nets of XTAL1 and XTAL2,
/// which are PB6 and PB7 on the ATmega328P. The chip looks for it as it
/// starts, so it may be placed after the chip:
///
/// ```
/// # use microsim_avr::atmega328p::{Config, Standalone, Stop, device};
/// use microsim_core::chip::oscillator::{Pins, crystal_add};
/// use microsim_core::sim::net::Crystal;
/// use microsim_core::units::{Capacitance, Frequency};
///
/// let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8");
/// let mut mcu = Standalone::new(config)?;
/// let (input, output, ground) = (mcu.pad("PB6")?, mcu.pad("PB7")?, mcu.rails.gnd);
/// let crystal = Crystal::new(Frequency::from_mhz(16));
/// let mut y1 = mcu.sim.component_build("Y1", None);
/// crystal_add(&mut y1, Pins { input, output, ground }, crystal, Capacitance::from_pf(22));
/// mcu.start()?;
/// assert_eq!(mcu.chip.clock().hz(), 16_000_000);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// A method given a fuse the device does not have, or a value that does not
/// fit it, panics. Building a chip whose fuses select one whose effect is not
/// modelled fails. A chip whose fuses select a crystal that is not on the
/// board, or is outside the range they select, faults as it starts.
///
/// With the fuses that select an external clock, CKSEL = 0000, the chip runs
/// from the [clock](microsim_core::sim::net::Drive::Clock) on the net of XTAL1,
/// such as that of an oscillator or of another chip. If it is not there from
/// power-on, that is a [`FindingKind::NoClock`]. Allowing it has the chip wait
/// for the clock.
///
/// The start-up time counts cycles of the crystal from power-on, as the
/// datasheets give no time for a crystal to start to oscillate. A time that
/// the crystal gives is added as the chip wakes from power-down and
/// power-save mode, which stop the oscillator, but not at power-on, where no
/// measurement has it.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Device,
    /// The device as its newest silicon revision.
    newest: &'static Device,
    /// The fuse bytes, by their addresses.
    fuses: Vec<u8>,
    params: Params,
    /// Whether the chip runs at once after power-on.
    skip_start_up: bool,
    /// The calibration byte of the RC oscillator in the signature row.
    calibration: Option<u8>,
    /// The unique serial number in the signature row, where the chip has one.
    unique_id: [u8; 10],
    /// The temperature that the ADC's temperature sensor reads, in °C.
    temperature: Option<Measured<f64>>,
}

/// The unique serial number of a chip whose test chooses none.
///
/// It is made up: Atmel-7799E section 23.8.10 gives its length and not what
/// is in it.
pub const UNIQUE_ID: [u8; 10] = *b"SIM0000000";

impl Config {
    /// A chip as it is shipped, whose pins are on nets of their own, with its
    /// parameters as the simulation chooses them.
    pub fn new(device: &'static Device) -> Self {
        Config {
            device,
            newest: device,
            fuses: device.fuses.iter().map(|byte| byte.shipped).collect(),
            params: Params::default(),
            skip_start_up: false,
            calibration: None,
            unique_id: UNIQUE_ID,
            temperature: None,
        }
    }

    /// Build the chip as its silicon revision `name`, as the chip is marked,
    /// such as `"B"`. Refused if the description does not list it.
    ///
    /// Without it, the chip is of the newest revision that the description
    /// lists. Choose it before the parameters, as their limits may differ.
    pub fn revision(mut self, name: &str) -> Result<Self, SetupError> {
        let newest = self.newest;
        if newest.revision.is_none() {
            let why = "its description lists no silicon revisions";
            return Err(SetupError::unsupported(Item::Revision, why));
        }
        let revisions = || newest.older.iter().chain([newest]);
        let known = |device: &'static Device| device.revision.as_deref().unwrap_or_default();
        match revisions().find(|device| known(device) == name) {
            Some(device) => self.device = device,
            None => {
                let known = revisions().map(known);
                return Err(SetupError::unknown(&newest.name, Item::Revision, name, known));
            }
        }
        Ok(self)
    }

    /// Give the chip `byte` as the calibration byte of its RC oscillator,
    /// which the factory programs into each chip's signature row and OSCCAL
    /// resets to (DS40002211A section 10.13.1). Without it, a read of either
    /// faults, as the byte differs from chip to chip.
    ///
    /// With this byte in OSCCAL the oscillator has the chip's own frequency.
    /// Firmware that writes another value changes it as the datasheet's typical
    /// curve does, and without the byte that faults.
    ///
    /// The ATtiny13A's OSCCAL has seven bits, and a chip with a byte above 0x7F
    /// is refused.
    pub fn calibration(mut self, byte: u8) -> Self {
        self.calibration = Some(byte);
        self
    }

    /// Set the chip's unique serial number to `id`, its bytes in the order of
    /// their addresses in the signature row, from 0x0E (Atmel-7799E section
    /// 23.8.10 and table 23-6). Firmware can use it as its USB serial number.
    ///
    /// Without it the chip has [`UNIQUE_ID`], the same in every run and in
    /// every chip. Refused if the chip has no serial number, as most have none,
    /// or if `id` is not ten bytes long.
    pub fn unique_id(mut self, id: &[u8]) -> Result<Self, SetupError> {
        let name = &self.device.name;
        if self.device.serial_number.is_none() {
            let why = format!("the {name} has no unique ID");
            return Err(SetupError::unsupported(Item::UniqueId, why));
        }
        self.unique_id = id.try_into().map_err(|_| SetupError::Bytes {
            part: Some(name.clone()),
            item: Item::UniqueId,
            bytes: UNIQUE_ID.len(),
            given: id.len(),
        })?;
        Ok(self)
    }

    /// The temperature that the ADC's temperature sensor reads, in °C, its
    /// errors included. It is one value for the whole run, or a
    /// [`Quantity`](microsim_core::sim::Quantity) that changes. Without it,
    /// converting the sensor faults.
    pub fn temperature(mut self, celsius: impl Into<Measured<f64>>) -> Self {
        self.temperature = Some(celsius.into());
        self
    }

    /// Run the first instruction at power-on, without the start-up time
    /// that the fuses select (DS40002061B section 11.3), as hardware never
    /// does: for tests that count cycles from power-on, and for comparisons
    /// with simulators that start at once. Unless skipped, the time-out in
    /// it is as long as the watchdog oscillator makes it, whose frequency is
    /// the parameter fWDT.
    pub fn skip_start_up(mut self) -> Self {
        self.skip_start_up = true;
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as
    /// `"fWDT"`, the frequency of the watchdog oscillator, to one of the
    /// datasheet's values or to a value of its own within the datasheet's
    /// limits. See [`microsim_core::param`].
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Self, SetupError> {
        self.param_set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`Config::param`] does, but to a value
    /// outside the datasheet's limits too, as of a chip out of its
    /// specification.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Self, SetupError> {
        self.param_set(symbol, &value, true)
    }

    /// Choose which of its datasheet's values each parameter takes that is
    /// not set by itself, in place of the simulation's choice.
    pub fn params(mut self, param: Param) -> Self {
        self.params.all(param);
        self
    }

    fn param_set(
        mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<Self, SetupError> {
        let device = self.device;
        param_set(
            &device.name,
            &device.parameters,
            &device.pads(),
            &mut self.params,
            symbol,
            value,
            force,
        )?;
        Ok(self)
    }

    /// Set every fuse byte, in the order of their addresses: low, high and
    /// extended on the ATmega328P, as avrdude and avr-gcc's `FUSES` give
    /// them.
    #[track_caller]
    pub fn fuses(mut self, bytes: &[u8]) -> Self {
        let device = self.device;
        assert_eq!(
            bytes.len(),
            device.fuses.len(),
            "the {} has {} fuse bytes",
            device.name,
            device.fuses.len()
        );
        self.fuses = bytes.to_vec();
        self
    }

    /// Set the fuse `name`, such as `"CKSEL"`, to `value`, in the bits as the
    /// datasheet writes them: 0 for a programmed bit.
    ///
    /// The name of a fuse byte, `"LOW"`, `"HIGH"` or `"EXTENDED"`, sets all the
    /// fuses in it, as avrdude does. Of a byte and a fuse in it, the one set
    /// last counts.
    ///
    /// # Panics
    ///
    /// If the chip has no such fuse, or the value does not fit in it.
    /// [`Config::fuse_set`] returns an error instead.
    #[track_caller]
    pub fn fuse(mut self, name: &str, value: u8) -> Self {
        if let Err(why) = self.fuse_set(name, value) {
            panic!("{why}");
        }
        self
    }

    /// Set the fuse `name` to `value`, as [`Config::fuse`] does, or say
    /// why not: the chip has no such fuse, or the value does not fit in it.
    pub fn fuse_set(&mut self, name: &str, value: u8) -> Result<(), SetupError> {
        self.fuse_bits_set(name, value.into())
    }

    /// Set the fuse `name` to `value`, of any width, as [`Config::fuse_set`]
    /// does.
    pub(crate) fn fuse_bits_set(&mut self, name: &str, value: u32) -> Result<(), SetupError> {
        let Some((index, field)) = fuses::place(self.device, name) else {
            let bytes = self.device.fuses.iter().map(|byte| &byte.name[..]);
            let fields = self.device.fuses.iter().flat_map(|byte| &byte.fields);
            let known = bytes.chain(fields.map(|field| &field.name[..]));
            return Err(SetupError::unknown(&self.device.name, Item::Fuse, name, known));
        };
        let mask = field.mask();
        let bits = u32::from(field.width);
        let Some(value) = u8::try_from(value).ok().filter(|value| u32::from(*value) >> bits == 0)
        else {
            return Err(SetupError::Bits { item: Item::Fuse, name: name.to_owned(), bits, value });
        };
        self.fuses[index] = self.fuses[index] & !mask | value << field.bit;
        Ok(())
    }

    /// Program the fuse bit `name`, such as `"CKDIV8"`: make it 0.
    #[track_caller]
    pub fn program(self, name: &str) -> Self {
        self.bit(name);
        self.fuse(name, 0)
    }

    /// Unprogram the fuse bit `name`: make it 1.
    #[track_caller]
    pub fn unprogram(self, name: &str) -> Self {
        self.bit(name);
        self.fuse(name, 1)
    }

    /// The value of the fuse `name`, such as `"CKSEL"`, or of the fuse byte
    /// `name`, such as `"LOW"`.
    #[track_caller]
    pub fn fuse_value(&self, name: &str) -> u8 {
        let (index, field) = self.field(name);
        (self.fuses[index] & field.mask()) >> field.bit
    }

    /// The fuse bytes, in the order of their addresses.
    pub fn fuse_bytes(&self) -> &[u8] {
        &self.fuses
    }

    /// The frequency in Hz of the oscillator whose parameter is `symbol`, fRC
    /// or fWDT, for the chip that is `component` in `sim`: its description's
    /// checked parameter of that name.
    fn oscillator_hz(
        &self,
        symbol: &str,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<u64, String> {
        let mut parameters = self.device.parameters.iter();
        let found = parameters.find(|parameter| parameter.symbol == symbol);
        let Some(found) = found.filter(|parameter| parameter.frequency().is_some()) else {
            return Err(format!("its description needs a checked parameter {symbol}, a frequency"));
        };
        match found.frequency_in(&self.params, sim, component)?.as_hz() {
            0 => Err(format!("parameter {symbol}: an oscillator does not run at 0 Hz")),
            hz => Ok(hz),
        }
    }

    /// What the I/O pins of the chip that is `component` in `sim` pull up and
    /// drive through, and what the driver of its RESET pin is like. An AVR has
    /// no pull-downs.
    fn pad_drivers(
        &self,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<(PadDrivers, Electrical), String> {
        let (device, params) = (self.device, &self.params);
        let Device { parameters, outputs, .. } = device;
        let pads = device.pads();
        let pad_drivers =
            PadDrivers::new(["RPU", "RPD"], &pads, outputs, parameters, params, sim, component)?;
        let mut reset = Electrical::PLACEHOLDER;
        if let Some(pull_up) = parameters.iter().find(|parameter| parameter.symbol == "RRST") {
            reset.pull_up = pull_up.resistance_in(params, sim, component)?.as_ohms();
        }
        Ok((pad_drivers, reset))
    }

    /// tSPM, how long a page erase or write by SPM takes, for the chip that
    /// `sim` builds, if it has a model of self-programming: its description's
    /// checked parameter of that name.
    fn spm_time(&self, sim: &Builder) -> Result<Option<Time>, String> {
        if !self.device.models.iter().any(|planned| matches!(planned.model, Model::Spm { .. })) {
            return Ok(None);
        }
        self.time("tSPM", sim).map(Some)
    }

    /// How long the EEPROM takes in each programming mode, for the chip that
    /// `sim` builds, if it has an EEPROM: its description's checked parameters
    /// tEEPROM, tEEPROM_ERASE and tEEPROM_WRITE.
    fn eeprom_times(&self, sim: &Builder) -> Result<Option<eeprom::Times>, String> {
        if !self.device.models.iter().any(|planned| matches!(planned.model, Model::Eeprom { .. })) {
            return Ok(None);
        }
        Ok(Some(eeprom::Times {
            erase_and_write: self.time("tEEPROM", sim)?,
            erase: self.time("tEEPROM_ERASE", sim)?,
            write: self.time("tEEPROM_WRITE", sim)?,
        }))
    }

    /// VEEPROM, the lowest voltage at which the EEPROM can be written, if the
    /// description has it.
    fn eeprom_least_voltage(&self, sim: &Builder) -> Result<Option<f64>, String> {
        if self.parameter("VEEPROM").is_err() {
            return Ok(None);
        }
        self.reference("VEEPROM", sim).map(Some)
    }

    /// The parameter `symbol`, a time, for the chip that `sim` builds: its
    /// description's checked parameter of that name.
    fn time(&self, symbol: &str, sim: &Builder) -> Result<Time, String> {
        let mut parameters = self.device.parameters.iter();
        let found = parameters.find(|parameter| parameter.symbol == symbol);
        let Some(found) = found.filter(|parameter| parameter.time().is_some()) else {
            return Err(format!("its description needs a checked parameter {symbol}, a time"));
        };
        found.time_in(&self.params, sim, sim.component())
    }

    /// The ADC's internal references and its comparator's propagation delay,
    /// for the chip that `sim` builds, if it has a model of the ADC: its
    /// description's checked parameters VINT1 and VINT2, or VINT where it has
    /// one internal reference, VBG, tBG and tACID, and VSTOP where there is a
    /// boost converter.
    fn adc_references(&self, sim: &Builder) -> Result<Option<adc::References>, String> {
        let kind = self.device.models.iter().find_map(|planned| match planned.model {
            Model::Adc { kind, .. } => Some(kind),
            _ => None,
        });
        let Some(kind) = kind else { return Ok(None) };
        let reference = |symbol| self.reference(symbol, sim).map(Some);
        let internal = match kind {
            adc::Kind::Atmega640
            | adc::Kind::Attiny25
            | adc::Kind::Attiny261
            | adc::Kind::Attiny167 => [reference("VINT1")?, reference("VINT2")?, None],
            adc::Kind::Atmega48 | adc::Kind::Atmega16u4 => [None, reference("VINT")?, None],
            adc::Kind::Attiny13
            | adc::Kind::Attiny43
            | adc::Kind::Attiny24
            | adc::Kind::Attiny48
            | adc::Kind::Attiny828
            | adc::Kind::Attiny1634
            | adc::Kind::Attiny20
            | adc::Kind::Attiny40 => [reference("VINT")?, None, None],
            adc::Kind::Attiny441 | adc::Kind::Attiny102 => {
                [reference("VINT1")?, reference("VINT2")?, reference("VINT3")?]
            }
            adc::Kind::Attiny10 => [None; 3],
        };
        Ok(Some(adc::References {
            internal,
            temperature: self.temperature.clone(),
            bandgap: (kind != adc::Kind::Attiny10).then(|| self.bandgap(sim)).transpose()?,
            comparator_delay: self.time("tACID", sim)?,
            boost_stop: match kind {
                adc::Kind::Attiny43 => reference("VSTOP")?,
                _ => None,
            },
        }))
    }

    /// The bandgap reference and the propagation delay, tACID, of an analog
    /// comparator that is not part of the ADC, if the chip has one.
    fn comparator_parameters(
        &self,
        sim: &Builder,
    ) -> Result<Option<comparator::Parameters>, String> {
        let mut models = self.device.models.iter();
        let has_acbg = models.find_map(|planned| match planned.model {
            Model::Ac { has_acbg, .. } => Some(has_acbg),
            _ => None,
        });
        let Some(has_acbg) = has_acbg else { return Ok(None) };
        let bandgap = has_acbg.then(|| self.bandgap(sim)).transpose()?;
        Ok(Some(comparator::Parameters { bandgap, delay: self.time("tACID", sim)? }))
    }

    /// The bandgap reference: its description's checked parameters VBG and
    /// tBG. It is on whatever the peripherals do while BODLEVEL enables the
    /// brown-out detector (DS40002211A section 12.3.1, Atmel-7799E section
    /// 10.3.1), which all its bits unprogrammed disable (DS40002211A table
    /// 31-6, Atmel-7799E table 26-4).
    fn bandgap(&self, sim: &Builder) -> Result<comparator::Bandgap, String> {
        // Doc42505D gives the ATtiny102 and 104 no time, only that the voltage
        // takes "a certain time" to stabilise (section 18.4.2).
        let start_up = if self.device.has_adc(adc::Kind::Attiny102) {
            Time::ZERO
        } else {
            self.parameter("tBG")?.time_in(&self.params, sim, sim.component())?
        };
        let always_on = self.bodlevel().is_some();
        Ok(comparator::Bandgap { volts: self.reference("VBG", sim)?, start_up, always_on })
    }

    /// BODLEVEL, if it enables the brown-out detector: not all its bits are
    /// unprogrammed (DS40002061B table 29-12).
    ///
    /// On a chip with BODACT and BODPD those enable it, and BODLEVEL has no
    /// such value (doc8495H section 8.2.4).
    fn bodlevel(&self) -> Option<u8> {
        if fuses::find(self.device, "BODACT").is_some() {
            let disabled = |fuse| fuses::value(self.device, &self.fuses, fuse) == 0b11;
            let is_off = disabled("BODACT") && disabled("BODPD");
            return (!is_off).then(|| fuses::value(self.device, &self.fuses, "BODLEVEL"));
        }
        let (_, field) = fuses::find(self.device, "BODLEVEL")?;
        let value = fuses::value(self.device, &self.fuses, "BODLEVEL");
        (value != field.mask() >> field.bit).then_some(value)
    }

    /// Whether BODACT enables the brown-out detector while the chip is active
    /// or idle, and BODPD in the other sleep modes: doc8495H tables 8-1 and
    /// 8-2. On a chip without them, BODLEVEL alone enables it.
    fn bod_modes(&self) -> Result<[bool; 2], String> {
        if fuses::find(self.device, "BODACT").is_none() {
            return Ok([self.bodlevel().is_some(); 2]);
        }
        let mut modes = [false; 2];
        for (mode, fuse) in modes.iter_mut().zip(["BODACT", "BODPD"]) {
            let value = fuses::value(self.device, &self.fuses, fuse);
            let setting = fuses::setting(self.device, fuse, value);
            *mode = match value {
                0b11 => false,
                0b10 => true,
                0b01 => {
                    return Err(format!(
                        "{setting} selects the sampled brown-out detector, which is not modelled"
                    ));
                }
                _ => return Err(format!("{setting} is reserved")),
            };
        }
        if modes == [false, true] {
            return Err("BODPD enables the brown-out detector in sleep where BODACT does not \
                        while the chip is active, which is not modelled"
                .into());
        }
        Ok(modes)
    }

    /// The levels of the VCC level monitor, in volts, and how long each takes
    /// to settle, if the chip has one: its description's checked parameters
    /// VLM1L, VLM1H, VLM2 and VLM3, and tVLM1 and tVLM2.
    fn vlm_levels(&self, sim: &Builder) -> Result<Option<[(f64, Time); 4]>, String> {
        if !self.device.models.iter().any(|planned| matches!(planned.model, Model::Vlm { .. })) {
            return Ok(None);
        }
        let level = |symbol| self.reference(symbol, sim);
        let (resets, flags) = (self.time("tVLM1", sim)?, self.time("tVLM2", sim)?);
        Ok(Some([
            (level("VLM1L")?, resets),
            (level("VLM1H")?, resets),
            (level("VLM2")?, flags),
            (level("VLM3")?, flags),
        ]))
    }

    /// What the brown-out detector goes by, if BODLEVEL enables it: its
    /// description's checked parameters VBOT of the value of BODLEVEL, such as
    /// VBOT(101), VHYST of that value or for all of them, and tBOD if it has
    /// one. A value without VBOT is reserved.
    fn brown_out(&self, sim: &Builder) -> Result<Option<reset::Levels>, String> {
        let Some(bodlevel) = self.bodlevel() else { return Ok(None) };
        let setting = fuses::setting(self.device, "BODLEVEL", bodlevel);
        let vbot = format!("VBOT({})", setting.trim_start_matches("BODLEVEL = "));
        let of_level = vbot.replacen("VBOT", "VHYST", 1);
        let has = |symbol: &str| self.parameter(symbol).is_ok();
        if !has(&vbot) {
            return Err(format!("{setting} is reserved"));
        }
        let shortest_drop = if has("tBOD") { self.time("tBOD", sim)? } else { Time::ZERO };
        Ok(Some(reset::Levels {
            vbot: self.reference(&vbot, sim)?,
            hysteresis: self.reference(if has(&of_level) { &of_level } else { "VHYST" }, sim)?,
            shortest_drop,
        }))
    }

    /// The description's checked parameter `symbol`, a voltage, in volts.
    fn reference(&self, symbol: &str, sim: &Builder) -> Result<f64, String> {
        let volts = self.parameter(symbol)?.voltage_in(&self.params, sim, sim.component())?;
        Ok(volts.as_volts())
    }

    /// The description's checked parameter `symbol`.
    fn parameter(&self, symbol: &str) -> Result<&microsim_desc::Parameter, String> {
        let found = self.device.parameters.iter().find(|parameter| parameter.symbol == symbol);
        found.ok_or_else(|| format!("its description needs a checked parameter {symbol}"))
    }

    /// The clock source the fuses select, with an RC oscillator of `rc` and a
    /// watchdog oscillator of `watchdog_hz`, or why the chip would not run as
    /// they ask.
    pub(crate) fn clock_source(&self, rc: Rate, watchdog_hz: u64) -> Result<Selected, String> {
        fuses::clock_source(self.device, &self.fuses, rc, watchdog_hz)
    }

    /// How long the chip stays in reset after a reset, as the fuses select
    /// for a clock source of `source_hz` and a watchdog oscillator of
    /// `watchdog_hz`.
    pub(crate) fn delay(&self, source_hz: u64, watchdog_hz: u64) -> Result<reset::Delay, String> {
        fuses::delay(self.device, &self.fuses, source_hz, watchdog_hz)
    }

    /// What the fuses and settings give the chip to run from, for the one that
    /// `sim` builds, or why it would not run as they ask.
    fn clocking(&self, sim: &Builder) -> Result<Clocking, String> {
        let calibration = self.calibration.unwrap_or_default();
        if calibration & !self.device.osccal_bits != 0 {
            return Err(format!("OSCCAL has too few bits for the calibration {calibration:#04x}"));
        }
        let watchdog_hz = self.oscillator_hz("fWDT", sim, sim.component())?;
        let nominal_hz = self.device.clocks.rc_hz();
        let rc = Rate { hz: self.oscillator_hz("fRC", sim, sim.component())?, nominal_hz };
        let selected = self.clock_source(rc, watchdog_hz)?;
        let source = match selected {
            Selected::Internal(rate) => Some(rate),
            Selected::Crystal(_) | Selected::External { .. } => None,
        };
        let clkps = fuses::initial_clkps(self.device, &self.fuses);
        let clock = fuses::SystemClock { source: source.unwrap_or(NOT_FOUND), clkps };
        let mut delay = self.delay(clock.source.hz, watchdog_hz)?;
        // A chip whose parts differ in it, by the nominal cycles of the
        // watchdog oscillator, which times it.
        if let Ok(parameter) = self.parameter("tTOUT") {
            let time = parameter.time_in(&self.params, sim, sim.component())?;
            let cycles = u128::from(time.as_ps()) * u128::from(fuses::WATCHDOG_HZ);
            delay.time_out = (cycles / 1_000_000_000_000) as u64;
        }
        Ok(Clocking { rc, watchdog_hz, selected, clock, delay })
    }

    /// The word address the CPU starts from after reset, as the fuses select.
    pub(crate) fn reset_vector(&self) -> u32 {
        fuses::reset_vector(self.device, &self.fuses)
    }

    #[track_caller]
    fn field(&self, name: &str) -> (usize, fuses::FuseField) {
        match fuses::place(self.device, name) {
            Some(found) => found,
            None => panic!("the {} has no fuse {name}", self.device.name),
        }
    }

    #[track_caller]
    fn bit(&self, name: &str) {
        let width = self.field(name).1.width;
        assert_eq!(width, 1, "fuse {name} has {width} bits: give its value");
    }
}

/// Stands for the frequency of a clock that the chip has not found yet.
const NOT_FOUND: Rate = Rate { hz: 0, nominal_hz: 0 };

/// What a chip runs from as it starts.
struct Clocking {
    /// The frequency of the RC oscillator.
    rc: Rate,
    /// The frequency of the watchdog oscillator.
    watchdog_hz: u64,
    selected: Selected,
    /// The frequency of a crystal or an external clock is [`NOT_FOUND`] until
    /// the chip has found it, and nothing runs before. See [`FromBoard`].
    clock: fuses::SystemClock,
    /// How long the chip stays in reset.
    delay: reset::Delay,
}

impl From<&'static Device> for Config {
    /// The device as it is shipped. See [`Config::new`].
    fn from(device: &'static Device) -> Self {
        Config::new(device)
    }
}

/// The cycles of an interrupt's response that pass before the CPU sees the
/// request. DS40002061B section 7.7.1 gives the response as "four clock
/// cycles minimum", and peripherals make a flag raised at one clock edge
/// visible from the next, so the minimum counts from the edge that raises
/// the flag. Microchip's simulator core agrees: it reaches the vector three
/// cycles after the instruction boundary where it takes the interrupt.
// TODO: confirm on hardware.
const UNSEEN: u64 = 1;

/// The cycles of the chip's clock that pass, as the CPU wakes from a mode that
/// stops clkI/O, before clkI/O runs again. They are part of the cycles that
/// waking adds to the response (`AvrCpu::perform`). An Elegoo Mega 2560
/// (`tests/firmware/sleep.c`) counts 2 fewer cycles of clkI/O from SLEEP to
/// the handler, from those modes, than the CPU takes.
const CLOCKS_LATER: u64 = 2;

/// The interrupts of `lines` that wake the chip from `mode`: those of `wake`,
/// the datasheet's table for it, and in ADC noise reduction mode any. An
/// Elegoo Mega 2560 (`tests/firmware/sleep.c`) wakes from that mode as SLEEP
/// finds Timer/Counter0's overflow requested, which is not of its table. From
/// the modes that stop the main clock it does not, and takes the interrupt as
/// one of the table wakes it, after that one, as their priorities have it.
fn waking(mode: Mode, wake: u64, lines: u64) -> u64 {
    if mode == Mode::AdcNoiseReduction { lines } else { lines & wake }
}

/// The core of `device`, which starts from the word address `reset_vector`.
fn core_config(device: &Device, reset_vector: u32) -> cpu::Config {
    cpu::Config {
        pc_mask: device.flash_words - 1,
        sp_reset: device.ram_end,
        sph: device.sph,
        ram_start: device.ram_start,
        reset_vector,
        three_byte_pc: device.three_byte_pc(),
        eind_mask: device.eind_mask,
        rampz_mask: device.rampz_mask,
        multiply: device.multiply(),
        long_jumps: device.long_jumps(),
    }
}

/// A program for a megaAVR: what its flash and EEPROM hold.
///
/// It is built once from the segments of an ELF file. Chips loaded from one
/// image share its flash, so a board of thousands of chips running the same
/// firmware keeps one copy. A chip that writes to its flash gets a copy of its
/// own first.
#[derive(Clone, Debug)]
pub struct Image {
    device: &'static Device,
    flash: Arc<[u16]>,
    /// The segments for the EEPROM, with addresses relative to it.
    eeprom: Vec<Segment>,
    /// The segments for the fuses, with addresses relative to them, for each
    /// chip loaded from the image to check against its own.
    fuses: Vec<Segment>,
    /// The lock bytes, as the segments for them leave them.
    locks: Vec<u8>,
}

impl Image {
    /// The program the segments make up, for `device`: flash that they
    /// leave out is erased. Segments from the address avr-gcc links the
    /// `.eeprom` section at are for the EEPROM.
    ///
    /// The `.fuse`, `.lock` and `.signature` sections are checked. The
    /// fuses have to be those of each chip the image is loaded into, as a
    /// chip takes its fuses from its [`Config`]. The signature has to be
    /// the device's. Lock bits are refused unless they concern only a
    /// programmer, and kept for software to read. Lock bytes that the
    /// segments leave out are as shipped, as after a chip erase.
    pub fn new(device: &'static Device, segments: &[Segment]) -> Result<Image, LoadError> {
        // Erased flash reads as all ones.
        let mut flash = vec![0xFFFF; device.flash_words as usize];
        let mut eeprom = Vec::new();
        let mut fuses = Vec::new();
        let mut locks = shipped_locks(device);
        for segment in segments {
            let data = &segment.data;
            match Place::of(segment.addr, data.len())? {
                Place::Flash(addr) => flash_write(&mut flash, addr, data)?,
                Place::Eeprom(addr) => eeprom.push(Segment { addr, data: data.clone() }),
                Place::Fuses(addr) => fuses.push(Segment { addr, data: data.clone() }),
                Place::Locks(offset) => {
                    fuses::locks_check(device, offset, data)?;
                    locks_write(&mut locks, offset, data);
                }
                Place::Signature(offset) => {
                    signature_check(&device.name, &device.signature, offset, data)?;
                }
            }
        }
        Ok(Image { device, flash: flash.into(), eeprom, fuses, locks })
    }

    pub fn device(&self) -> &'static Device {
        self.device
    }
}

/// The lock bytes of `device` as it is shipped: a chip erase leaves them so,
/// as the programmer's does before it writes a program.
fn shipped_locks(device: &Device) -> Vec<u8> {
    device.locks.iter().map(|byte| byte.shipped).collect()
}

/// Write the lock bytes of an ELF file from the lock byte `offset`, which
/// [`fuses::locks_check`] has checked.
fn locks_write(locks: &mut [u8], offset: u32, data: &[u8]) {
    locks[offset as usize..offset as usize + data.len()].copy_from_slice(data);
}

/// Write bytes into flash at a byte address.
fn flash_write(flash: &mut [u16], addr: u32, bytes: &[u8]) -> Result<(), LoadError> {
    let end = addr as usize + bytes.len();
    if end > flash.len() * 2 {
        return Err(LoadError::OutOfRange { addr, len: bytes.len() });
    }
    for (i, &byte) in bytes.iter().enumerate() {
        let byte_addr = addr as usize + i;
        let mut word = flash[byte_addr / 2].to_le_bytes();
        word[byte_addr % 2] = byte;
        flash[byte_addr / 2] = u16::from_le_bytes(word);
    }
    Ok(())
}

/// Write bytes into the EEPROM at an offset.
fn eeprom_write(io: &mut Io, offset: u32, bytes: &[u8]) -> Result<(), LoadError> {
    let out_of_range =
        LoadError::OutOfRange { addr: eeprom::ELF_ADDRESS + offset, len: bytes.len() };
    let eeprom = io.peripherals.find("EEPROM").ok_or(out_of_range.clone())?;
    let eeprom = io.peripherals.typed_mut::<Async<Eeprom>>(eeprom).registers_mut();
    let contents = eeprom.contents_mut();
    let start = offset as usize;
    let target = contents.get_mut(start..start + bytes.len()).ok_or(out_of_range)?;
    target.copy_from_slice(bytes);
    Ok(())
}

/// Flash and SRAM.
pub struct Memory {
    device: &'static Device,
    /// Shared with other chips loaded from the same [`Image`], until a
    /// write.
    flash: Arc<[u16]>,
    /// Data memory by address. Below SRAM it is unused: the CPU registers
    /// are the core's, and the I/O registers belong to the peripherals.
    data: Vec<u8>,
    /// The fuse bytes the chip was built with, for checking those of a program.
    fuses: Vec<u8>,
    /// The lock bytes, as the last program left them.
    locks: Vec<u8>,
    /// The calibration byte of the RC oscillator, if the chip was given one.
    calibration: Option<u8>,
    /// The unique serial number, for a chip that has one.
    unique_id: [u8; 10],
    /// Unmodelled I/O registers as plain memory, by data-space address
    /// from that of the first, for comparing against simulators that model them
    /// that way. `None`, the default, makes them faults.
    plain_io: Option<Vec<u8>>,
    /// The external memory interface, which shows accesses to internal
    /// memory on its pins while it is on.
    xmem: Option<PeripheralId>,
    /// The watchdog, if it has a model, which WDR restarts.
    watchdog: Option<PeripheralId>,
    /// Self-programming, if it has a model, which SPM reaches.
    spm: Option<SelfProgramming>,
    /// The system registers, which say what clocks are stopped.
    system: Option<PeripheralId>,
    /// The RAM interface, if it has a model, with the address of RAMDR, which
    /// reaches SRAM.
    ram_interface: Option<(PeripheralId, u16)>,
}

/// What the flash is to self-programming.
#[derive(Clone, Copy)]
struct SelfProgramming {
    /// The model.
    id: PeripheralId,
    /// The word address of the boot loader section, from which SPM acts. 0 on a
    /// chip whose flash is one section, where it acts from anywhere.
    boot: u32,
    /// Whether SPM acts at all: the SELFPRGEN fuse is programmed, or the chip
    /// has none.
    enabled: bool,
    /// The words of the Read-While-Write section, from 0.
    rww_words: u32,
    /// The model has the Read-While-Write section closed, while RWWSB is
    /// set.
    closed: bool,
}

impl Memory {
    fn new(device: &'static Device, fuses: Vec<u8>) -> Self {
        Memory {
            device,
            // Erased flash reads as all ones.
            flash: vec![0xFFFF; device.flash_words as usize].into(),
            data: vec![0; usize::from(device.ram_end) + 1],
            fuses,
            locks: shipped_locks(device),
            calibration: None,
            unique_id: UNIQUE_ID,
            plain_io: None,
            xmem: None,
            watchdog: None,
            spm: None,
            system: None,
            ram_interface: None,
        }
    }

    /// Let I/O registers without a model, reserved ones included, act as
    /// plain memory instead of faulting. Only for comparing against a
    /// simulator that does the same: firmware that relies on this would
    /// work here and not on the chip.
    pub fn unmodelled_io_as_memory(&mut self) {
        self.plain_io = Some(vec![0; usize::from(self.device.ram_start - self.device.io_start)]);
    }

    /// Write bytes into flash at a byte address. The rest of flash keeps
    /// what it holds.
    pub fn flash_load(&mut self, addr: u32, bytes: &[u8]) -> Result<(), LoadError> {
        flash_write(Arc::make_mut(&mut self.flash), addr, bytes)
    }

    /// Whether this memory's flash is the image's, not a copy.
    pub fn shares_flash_with(&self, image: &Image) -> bool {
        Arc::ptr_eq(&self.flash, &image.flash)
    }

    /// Put an image's program into flash, and its EEPROM contents into the
    /// EEPROM. Flash is the image's from then on, shared.
    fn image_load(&mut self, image: &Image, io: &mut Io) -> Result<(), LoadError> {
        assert!(
            std::ptr::eq(image.device, self.device),
            "an image for the {} cannot be loaded into the {}",
            image.device.name,
            self.device.name,
        );
        for segment in &image.fuses {
            fuses::fuses_check(self.device, &self.fuses, segment.addr, &segment.data)?;
        }
        for segment in &image.eeprom {
            eeprom_write(io, segment.addr, &segment.data)?;
        }
        self.flash = image.flash.clone();
        self.locks.clone_from(&image.locks);
        Ok(())
    }

    /// Read SRAM without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        (addr >= self.device.ram_start).then(|| self.data.get(usize::from(addr)).copied()).flatten()
    }

    /// Read one word of flash.
    pub fn flash_word(&self, word_addr: u32) -> Option<u16> {
        self.flash.get(word_addr as usize).copied()
    }

    /// Read one word of flash for the core, which cannot read the
    /// Read-While-Write section while self-programming has it closed:
    /// "the software might end up in an unknown state" (DS40002211A section
    /// 29.3.1).
    #[expect(
        clippy::unnecessary_lazy_evaluations,
        reason = "dropping the fault of each fetch takes up to 4% of a benchmark's instructions"
    )]
    fn core_word(&self, word_addr: u32) -> Result<u16, ComponentFault> {
        if self.spm.is_some_and(|spm| spm.closed && word_addr < spm.rww_words) {
            return Err(ComponentFault::Undefined {
                what: "a read of the Read-While-Write section while RWWSB is set",
            });
        }
        self.flash_word(word_addr).ok_or_else(|| ComponentFault::BadProgramAddress { word_addr })
    }

    /// The boot lock bits `name`, BLB0 for the application section and BLB1
    /// for the boot loader section: whether SPM may not write the section,
    /// with BLBx1 programmed, and whether (E)LPM from the other section may
    /// not read it, with BLBx2 programmed (DS40002211A tables 29-2 and 29-3).
    fn boot_lock(&self, name: &str) -> (bool, bool) {
        let byte = self.device.locks.first();
        let Some(field) = byte.and_then(|byte| byte.fields.iter().find(|f| f.name == name)) else {
            return (false, false);
        };
        let bits = (self.locks[0] & field.mask()) >> field.bit;
        (bits & 1 == 0, bits & 2 == 0)
    }

    /// Whether the word address `word` is in the boot loader section.
    fn in_boot(&self, word: u32) -> bool {
        self.spm.is_some_and(|spm| word >= spm.boot)
    }

    /// The boot lock bits of the section of the word address `word`.
    fn boot_lock_of(&self, word: u32) -> (bool, bool) {
        self.boot_lock(if self.in_boot(word) { "BLB1" } else { "BLB0" })
    }

    /// Whether the boot lock bits keep an (E)LPM at the word address `pc`
    /// from reading the word address `word`: one in the other section.
    fn lpm_locked(&self, pc: u32, word: u32) -> bool {
        self.in_boot(pc) != self.in_boot(word) && self.boot_lock_of(word).1
    }

    /// Whether the boot lock bits disable interrupts at the word address
    /// `pc`, with the vectors in the boot loader section if `vectors_in_boot`.
    /// DS40002211A table 29-3: with BLB12 programmed, "If Interrupt Vectors
    /// are placed in the Application section, interrupts are disabled while
    /// executing from the Boot Loader section". Table 29-2 has the same of
    /// BLB02, with the sections the other way round.
    fn interrupts_locked(&self, pc: u32, vectors_in_boot: bool) -> bool {
        self.in_boot(pc) != vectors_in_boot && self.boot_lock_of(pc).1
    }

    /// The word address of `vector`. The vectors are two words apart in
    /// DS40002061B table 12-6, and one in DS40002269A table 9-1. DS40002061B
    /// tables 12-6 and 12-7: with IVSEL set, they are at the same addresses
    /// from the start of the boot loader section.
    fn vector_address(&self, vector: u32, in_boot: bool) -> Result<u32, ComponentFault> {
        let start = match self.spm {
            _ if !in_boot => 0,
            Some(spm) => spm.boot,
            None => {
                return Err(ComponentFault::Unmodelled {
                    what: "interrupt vectors in the boot loader section (IVSEL) without \
                           self-programming",
                });
            }
        };
        Ok(start + vector * self.device.vector_words)
    }

    /// The byte at the byte address `z` of `row`, which an LPM reads after a
    /// write of SPMCSR asks for it.
    ///
    /// DS40002211A section 29.6.9 has the fuses and lock bits at 0 to 3: the
    /// low fuse byte, the lock bits, the extended and the high fuse byte, as
    /// DS40002061B section 27.8.9 has them on the ATmega328P. Table 29-5 has
    /// the signature bytes at 0, 2 and 4, and the RC oscillator's calibration
    /// byte at 1. "All other addresses are reserved". The ATtiny84A has the
    /// same at the same addresses (DS40002269A section 18.6 and table 19-6).
    ///
    /// On the ATmega16U2, Atmel-7799E table 23-6 has the unique serial number
    /// "From 0x000E to 0x0018", eleven addresses, and section 23.8.10 gives it
    /// ten bytes. The last address therefore faults. The ATmega32U4 has ten
    /// addresses: see its description. On the ATtiny441 one of the ten, 0x14,
    /// is reserved. Its doc8495H table 23-6 has 0x00 reserved too, and no
    /// address for the signature, but section 23.3.1 has firmware read the
    /// signature in the same table. The model has it where the other chips do.
    fn row_byte(&self, row: spm::Row, z: u32) -> Result<u8, ComponentFault> {
        let byte = match (row, z) {
            (spm::Row::FusesAndLocks, 0) => self.fuses.first(),
            (spm::Row::FusesAndLocks, 1) => self.locks.first(),
            (spm::Row::FusesAndLocks, 2) => self.fuses.get(2),
            (spm::Row::FusesAndLocks, 3) => self.fuses.get(1),
            (spm::Row::Signature, 0 | 2 | 4) => self.device.signature.get(z as usize / 2),
            (spm::Row::Signature, 1) => match &self.calibration {
                Some(byte) => Some(byte),
                None => return Err(ComponentFault::Unmodelled { what: NO_CALIBRATION }),
            },
            // Doc2586Q table 20-6.
            (spm::Row::Signature, 3) if self.device.clocks.has_attiny15() => {
                return Err(ComponentFault::Unmodelled {
                    what: "a read of the RC oscillator's calibration byte at 6.4 MHz",
                });
            }
            // Doc8246B table 20-6.
            (spm::Row::Signature, 3) if self.device.clocks.has_4_mhz() => {
                return Err(ComponentFault::Unmodelled {
                    what: "a read of the RC oscillator's calibration byte at 4 MHz",
                });
            }
            // DS40002167A table 20-1.
            (spm::Row::Signature, 3 | 5) if self.device.has_adc(adc::Kind::Attiny167) => {
                return Err(ComponentFault::Unmodelled {
                    what: "a read of the calibration data of the temperature sensor",
                });
            }
            // Doc8371A table 92.
            (spm::Row::Signature, 3 | 5)
                if self.device.clocks.has_ulp()
                    && fuses::find(self.device, "ULPOSCSEL").is_none() =>
            {
                return Err(ComponentFault::Unmodelled {
                    what: "a read of the calibration data of the RC oscillator's temperature \
                           compensation",
                });
            }
            // Doc8495H table 23-6.
            (spm::Row::Signature, 0x14) if self.device.clocks.has_ulp() => None,
            (spm::Row::Signature, 0x07 | 0x2C | 0x2D) if self.device.clocks.has_ulp() => {
                return Err(ComponentFault::Unmodelled {
                    what: "a read of the calibration data of the 32 kHz oscillator or of the \
                           temperature sensor",
                });
            }
            (spm::Row::Signature, z) => match self.device.serial_number {
                Some((first, last)) if (first..=last).contains(&z) => {
                    let byte = self.unique_id.get((z - first) as usize);
                    Some(byte.ok_or(ComponentFault::Unmodelled {
                        what: "a read of the eleventh address of the unique serial number, \
                               which has ten bytes",
                    })?)
                }
                _ => None,
            },
            _ => None,
        };
        byte.copied().ok_or(ComponentFault::Undefined {
            what: "a read of a reserved address of the fuses, lock bits or signature",
        })
    }

    /// The words of flash from the byte address `addr` for `len` bytes, all
    /// of which a page erase or write reaches.
    fn page(&mut self, addr: u32, len: usize) -> Result<&mut [u16], ComponentFault> {
        let start = addr as usize / 2;
        let words = Arc::make_mut(&mut self.flash);
        (addr.is_multiple_of(2) && len.is_multiple_of(2))
            .then(|| words.get_mut(start..start + len / 2))
            .flatten()
            .ok_or(ComponentFault::BadDataAddress { addr })
    }

    /// The non-volatile memory that the data space has at `addr`, if any, and
    /// where in it that is.
    fn mapped_at(&self, addr: u16) -> Option<(Nvm, usize)> {
        self.device.mapped.iter().find_map(|&Mapped { nvm, start, size }| {
            let offset = addr.checked_sub(start).filter(|&offset| offset < size)?;
            Some((nvm, usize::from(offset)))
        })
    }

    /// The byte of non-volatile memory that the data space has at `addr`, if
    /// any. DS40002060A sections 16.3.1 to 16.3.5: the high byte of the lock
    /// bits', the configuration's and the calibration's word is reserved, and
    /// so is the byte after the signature. Doc42505D section 20.3.4.1 has a
    /// serial number further on.
    fn mapped(&self, addr: u16) -> Result<Option<u8>, ComponentFault> {
        let Some((nvm, offset)) = self.mapped_at(addr) else { return Ok(None) };
        let bytes = match nvm {
            Nvm::Flash => {
                let word = self.flash[offset / 2].to_le_bytes();
                return Ok(Some(word[offset % 2]));
            }
            Nvm::Locks => &self.locks[..],
            Nvm::Configuration => &self.fuses[..],
            Nvm::Calibration => match &self.calibration {
                Some(byte) => std::slice::from_ref(byte),
                None if offset == 0 => {
                    return Err(ComponentFault::Unmodelled { what: NO_CALIBRATION });
                }
                None => &[],
            },
            Nvm::DeviceId => &self.device.signature[..],
        };
        if let (Nvm::DeviceId, Some((first, last))) = (nvm, self.device.serial_number)
            && (first..=last).contains(&(offset as u32))
        {
            return Ok(Some(self.unique_id[offset - first as usize]));
        }
        let reserved = "a read of a reserved byte of the non-volatile memory";
        bytes
            .get(offset)
            .map(|&byte| Some(byte))
            .ok_or(ComponentFault::Unmodelled { what: reserved })
    }

    /// The SRAM bytes an access of `size` at `addr` covers, if all of them
    /// are SRAM.
    fn sram(&self, addr: u32, size: Size) -> Option<std::ops::Range<usize>> {
        let start = usize::try_from(addr).ok()?;
        let end = start.checked_add(size.bytes() as usize)?;
        (start >= usize::from(self.device.ram_start) && end <= self.data.len())
            .then_some(start..end)
    }
}

impl chip::Memory for Memory {
    /// Program memory, and the EEPROM from the address avr-gcc links its
    /// `.eeprom` section at. Data memory starts out cleared, and EEPROM
    /// that the segments leave out keeps what it had. The `.fuse`, `.lock`
    /// and `.signature` sections are checked, as for an [`Image`], before
    /// anything is loaded.
    fn load(&mut self, segments: &[Segment], io: &mut Io) -> Result<(), LoadError> {
        for segment in segments {
            let data = &segment.data;
            match Place::of(segment.addr, data.len())? {
                Place::Flash(_) | Place::Eeprom(_) => {}
                Place::Fuses(offset) => fuses::fuses_check(self.device, &self.fuses, offset, data)?,
                Place::Locks(offset) => fuses::locks_check(self.device, offset, data)?,
                Place::Signature(offset) => {
                    signature_check(&self.device.name, &self.device.signature, offset, data)?;
                }
            }
        }
        self.locks = shipped_locks(self.device);
        for segment in segments {
            match Place::of(segment.addr, segment.data.len())? {
                Place::Flash(addr) => self.flash_load(addr, &segment.data)?,
                Place::Eeprom(offset) => eeprom_write(io, offset, &segment.data)?,
                Place::Locks(offset) => locks_write(&mut self.locks, offset, &segment.data),
                Place::Fuses(_) | Place::Signature(_) => {}
            }
        }
        Ok(())
    }

    /// SRAM, little-endian for accesses wider than a byte.
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        let bytes = &self.data[self.sram(addr, size)?];
        Some(bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        let range = self.sram(addr, size)?;
        for (i, byte) in self.data[range].iter_mut().enumerate() {
            *byte = (value >> (8 * i)) as u8;
        }
        Some(Ok(()))
    }

    /// SRAM is as nothing has written it. Flash, the EEPROM and the lock bits
    /// keep what they hold.
    fn power_off(&mut self) {
        self.data.fill(0);
        if let Some(plain) = &mut self.plain_io {
            plain.fill(0);
        }
    }

    /// What self-programming asks of the flash: to close and open the
    /// Read-While-Write section, which the address 0 names, and to erase and
    /// write a page. Flash erases to all ones. A page write to flash that is
    /// not erased faults: "Before programming a page with the data stored in
    /// the temporary page buffer, the page must be erased" (DS40002211A
    /// section 29.6).
    fn request(&mut self, request: MemoryRequest) -> Result<(), ComponentFault> {
        let refused = || ComponentFault::Unmodelled { what: "a request to the flash" };
        let spm = self.spm.as_mut().ok_or_else(refused)?;
        match request {
            MemoryRequest::Close(0) => spm.closed = true,
            MemoryRequest::Open(0) => spm.closed = false,
            MemoryRequest::Close(_)
            | MemoryRequest::Open(_)
            | MemoryRequest::Hide { .. }
            | MemoryRequest::Guard { .. }
            | MemoryRequest::Partition { .. }
            | MemoryRequest::ForbidCode { .. }
            | MemoryRequest::Restrict { .. }
            | MemoryRequest::Show { .. }
            | MemoryRequest::WaitStates { .. }
            | MemoryRequest::PowerOff(_)
            | MemoryRequest::PowerOffPart { .. } => {
                return Err(refused());
            }
            MemoryRequest::Erase { addr, len } => self.page(addr, len as usize)?.fill(0xFFFF),
            // The lock bits that are clear are programmed. None is
            // unprogrammed but by a chip erase (DS40002211A section 29.4).
            MemoryRequest::Program { addr: fuses::LOCK_ADDRESS, data } => {
                self.locks[0] &= data[0];
            }
            MemoryRequest::Program { addr, data } => {
                let page = self.page(addr, data.len())?;
                if page.iter().any(|&word| word != 0xFFFF) {
                    return Err(ComponentFault::Undefined {
                        what: "a page write to flash that is not erased",
                    });
                }
                for (word, bytes) in page.iter_mut().zip(data.chunks(2)) {
                    *word = u16::from_le_bytes([bytes[0], bytes[1]]);
                }
            }
        }
        Ok(())
    }

    /// An I/O register that no peripheral has: plain memory if unmodelled
    /// registers act as such, otherwise a fault that names the register.
    fn unclaimed(&mut self, access: IoAccess) -> Result<u32, ComponentFault> {
        let addr = u16::try_from(access.addr())
            .ok()
            .filter(|&addr| (self.device.io_start..self.device.ram_start).contains(&addr))
            .ok_or(ComponentFault::BadDataAddress { addr: access.addr() })?;
        let Some(plain) = &mut self.plain_io else {
            return Err(ComponentFault::Unmodelled {
                what: self.device.io_name(addr).unwrap_or("a reserved I/O register"),
            });
        };
        let byte = &mut plain[usize::from(addr - self.device.io_start)];
        match access {
            IoAccess::Read(..) => return Ok(u32::from(*byte)),
            IoAccess::Write(_, _, value) => *byte = value as u8,
            IoAccess::WriteBit(_, bit, value) => {
                *byte = if value { *byte | 1 << bit } else { *byte & !(1 << bit) };
            }
        }
        Ok(0)
    }
}

/// What ends an instruction early on a chip.
enum Stopped {
    Fault(ComponentFault),
    /// The instruction needs the chip to do something at this cycle.
    Waiting(u64, Request),
}

impl From<ComponentFault> for Stopped {
    fn from(fault: ComponentFault) -> Self {
        Stopped::Fault(fault)
    }
}

/// An instruction, or an interrupt entry, that waits for the chip.
///
/// The core goes back to where it started and does it again once the chip
/// has answered, with the answers so far in hand. Doing it again changes
/// nothing else: it reads and writes the same SRAM with the same values,
/// and it makes the requests it made before in the same order, which get
/// the same answers without reaching the chip again.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Replay {
    /// The core as it was when it started.
    before: Snapshot,
    /// What it does: enter this handler, or execute the instruction at the
    /// program counter.
    entry: Option<Entry>,
    /// The requests it made, with their cycles, in order.
    asked: [Option<(u64, Request)>; MAX_REQUESTS],
    /// The answers to all but the last of them.
    answers: [u32; MAX_REQUESTS],
    /// For each answer, how many cycles after its request it came: 0 unless
    /// the peripheral held the access, as the external memory interface
    /// does.
    waited: [u64; MAX_REQUESTS],
    answered: usize,
}

/// An interrupt that the CPU takes.
#[derive(Clone, Copy, Debug)]
struct Entry {
    vector: u32,
    /// The word address of its vector.
    address: u32,
}

/// What the findings of the CPU name as having noticed them.
const BY: &str = "an AVR CPU";

/// The most requests an instruction, or interrupt entry, makes: an
/// interrupt entry with its stack in the I/O registers reports that, pushes
/// two bytes there, then has its interrupt acknowledged.
const MAX_REQUESTS: usize = 4;

impl Replay {
    fn new(before: Snapshot, entry: Option<Entry>) -> Self {
        Replay {
            before,
            entry,
            asked: [None; MAX_REQUESTS],
            answers: [0; MAX_REQUESTS],
            waited: [0; MAX_REQUESTS],
            answered: 0,
        }
    }

    /// It waits for `request` at `cycle`.
    fn ask(&mut self, cycle: u64, request: Request) {
        let slot = self.asked.get_mut(self.answered);
        *slot.expect("an instruction makes at most four requests") = Some((cycle, request));
    }

    /// The chip answered what it waits for, `waited` cycles after it
    /// asked.
    fn answer(&mut self, answer: u32, waited: u64) {
        self.answers[self.answered] = answer;
        self.waited[self.answered] = waited;
        self.answered += 1;
    }
}

/// What an instruction reaches: SRAM and flash at once, and the I/O
/// registers and external memory through requests, which the chip performs
/// while the instruction waits.
struct InstructionBus<'a> {
    mem: &'a mut Memory,
    io: &'a Io,
    /// The cycle the instruction, or interrupt entry, started at.
    start: u64,
    /// The requests it made before it was done again, their answers, and
    /// how long each answer took.
    asked: &'a [Option<(u64, Request)>],
    answers: &'a [u32],
    waited: &'a [u64],
    /// How many of those it has made again.
    made: usize,
    /// Its accesses to external memory so far.
    external: External,
    /// The cycles for which an SPM halted the CPU, until a page erase or
    /// write in the No Read-While-Write section was over.
    halted: u64,
    /// Whether it ends with a read of the non-volatile memory in the data
    /// space, which delays the fetch of the next one by a cycle.
    delays_fetch: bool,
    /// The sleep mode other than idle that it entered.
    slept: Option<Asleep>,
}

/// The accesses of one instruction to external memory, above SRAM.
///
/// Each takes a bus cycle of the external memory interface, which starts
/// in T1 and lasts until the interface answers. DS40002211A figure 9-3: T1
/// is the cycle before the one in which an access to SRAM is made. The
/// bus cycles of one instruction follow each other.
///
/// The instruction takes as long as with SRAM, less one cycle more than it
/// has external accesses, plus their bus cycles. That is what an ATmega2560
/// does: with bus cycles of 3 + n cycles for n wait states, LDS, STS, PUSH
/// and POP take 1 + n cycles more than with SRAM, and RCALL and an
/// interrupt with the stack in external memory 5 + 3n. Microchip's
/// simulator core does the same. Section 8.2 has the first, but gives the
/// second as 3, 5, 7 and 9: the hardware disagrees. The hardware test is
/// `tests/firmware/xmem-timing.c`.
#[derive(Clone, Copy, Default)]
struct External {
    /// How many there were.
    count: u64,
    /// Their bus cycles together.
    cycles: u64,
    /// The cycle the last one ended at.
    end: u64,
}

impl External {
    /// How much longer the accesses make the instruction than with SRAM.
    fn lengthens(self) -> u64 {
        if self.count == 0 { 0 } else { self.cycles.saturating_sub(self.count + 1) }
    }
}

impl InstructionBus<'_> {
    /// The answer to `request` at `cycle`, if the chip has given it.
    fn request(&mut self, cycle: u64, request: Request) -> Result<u32, Stopped> {
        let Some(&answer) = self.answers.get(self.made) else {
            return Err(Stopped::Waiting(cycle, request));
        };
        assert_eq!(
            self.asked[self.made],
            Some((cycle, request)),
            "an instruction done again makes the requests it made before",
        );
        self.made += 1;
        Ok(answer)
    }

    /// Make `access` to external memory, whose access to SRAM would be in
    /// `cycle` of the instruction.
    fn external(&mut self, access: IoAccess, cycle: Cycles) -> Result<u32, Stopped> {
        let t1 = (self.start + u64::from(cycle)).saturating_sub(1).max(self.external.end);
        let answer = self.request(t1, Request::Access(access))?;
        let waited = self.waited[self.made - 1];
        self.external.count += 1;
        self.external.cycles += waited;
        self.external.end = t1 + waited;
        Ok(answer)
    }

    /// Show an access to internal memory at `addr`, which writes the value
    /// `write` or reads, and whose access to SRAM is in `cycle` of the
    /// instruction, on the pins of the external memory interface, if the chip
    /// has one and it is on. It takes no longer than without.
    ///
    /// Only what the interface was told counts when the instruction is done
    /// again, as SRE may have changed since.
    fn internal(&mut self, addr: u16, write: Option<u8>, cycle: Cycles) -> Result<(), Stopped> {
        let Some(xmem) = self.mem.xmem else {
            return Ok(());
        };
        let t1 = (self.start + u64::from(cycle)).saturating_sub(1).max(self.external.end);
        let request = Request::Signal(xmem, xmem::internal(addr, write));
        let shown = if self.made < self.answers.len() {
            self.asked[self.made] == Some((t1, request))
        } else {
            self.io.peripherals.typed::<xmem::Xmem>(xmem).regs(xmem::Regs::enabled)
        };
        if shown {
            self.request(t1, request)?;
        }
        Ok(())
    }

    /// Fault with `what` if a power reduction register stops the clock of the
    /// peripheral `gated`. See [`power`](crate::power).
    fn needs_clock(&self, gated: Option<&Gated>, what: &'static str) -> Result<(), Stopped> {
        let Some(Gated { name, bit }) = gated else { return Ok(()) };
        let system = self.mem.system.expect("the chip has its system registers");
        if self.io.peripherals.typed::<System>(system).stops(*bit) {
            let (peripheral, fault) = (name.clone(), PeripheralFault::Undefined { what });
            return Err(ComponentFault::Peripheral { peripheral, fault }.into());
        }
        Ok(())
    }

    /// An access to the I/O register at `addr` needs its peripheral's clock.
    fn clock_check(&self, addr: u16) -> Result<(), Stopped> {
        self.needs_clock(self.mem.device.power.with_register(addr), power::STOPPED_ACCESS)
    }

    /// The byte of SRAM that an access of the I/O register at `addr` is one of,
    /// if that is RAMDR.
    fn through_ramdr(&mut self, addr: u16) -> Result<Option<&mut u8>, Stopped> {
        let Some((id, _)) = self.mem.ram_interface.filter(|&(_, ramdr)| ramdr == addr) else {
            return Ok(None);
        };
        let peripherals = &self.io.peripherals;
        let address = peripherals.typed::<RamInterface>(id).data_address().map_err(|fault| {
            ComponentFault::Peripheral { peripheral: peripherals.name(id).to_owned(), fault }
        })?;
        Ok(Some(&mut self.mem.data[usize::from(address)]))
    }

    /// The core has entered the handler for `vector` at `cycle`.
    fn acknowledge(&mut self, cycle: u64, vector: u32) -> Result<(), Stopped> {
        self.needs_clock(self.mem.device.power.with_vector(vector), power::STOPPED_INTERRUPT)?;
        self.request(cycle, Request::Acknowledge(vector)).map(|_| ())
    }
}

impl Bus for InstructionBus<'_> {
    type Error = Stopped;

    fn fetch(&mut self, word_addr: u32) -> Result<u16, Stopped> {
        Ok(self.mem.core_word(word_addr)?)
    }

    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, Stopped> {
        let access = IoAccess::Read(u32::from(addr), Size::Byte);
        if addr > self.mem.device.ram_end {
            if let Some(byte) = self.mem.mapped(addr)? {
                // DS40002060A section 16.2: "The CPU execution is here delayed
                // by one system clock cycle", as the memory has one read port.
                self.delays_fetch = true;
                return Ok(byte);
            }
            return self.external(access, cycle).map(|value| value as u8);
        }
        if addr >= self.mem.device.ram_start {
            return Ok(self.mem.data[usize::from(addr)]);
        }
        if let Some(byte) = self.through_ramdr(addr)? {
            return Ok(*byte);
        }
        self.clock_check(addr)?;
        self.request(self.start + u64::from(cycle), Request::Access(access))
            .map(|value| value as u8)
    }

    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Stopped> {
        let access = IoAccess::Write(u32::from(addr), Size::Byte, u32::from(value));
        if addr > self.mem.device.ram_end {
            if self.mem.mapped_at(addr).is_some() {
                // Doc42505D section 20.5: with CCP, a write of flash programs
                // it.
                if fuses::find(self.mem.device, SELFPROGEN).is_some() {
                    return Err(ComponentFault::Unmodelled {
                        what: "self-programming, a write of the flash in data memory",
                    }
                    .into());
                }
                // DS40002060A section 16.2: "Internal write or erase operations
                // of the NVM will not be successful".
                return Err(ComponentFault::Undefined {
                    what: "a write to the non-volatile memory, which the program cannot make",
                }
                .into());
            }
            return self.external(access, cycle).map(|_| ());
        }
        if addr >= self.mem.device.ram_start {
            self.mem.data[usize::from(addr)] = value;
            return Ok(());
        }
        if let Some(byte) = self.through_ramdr(addr)? {
            *byte = value;
            return Ok(());
        }
        self.clock_check(addr)?;
        // The write takes effect at the edge that ends its cycle. Events at
        // that same edge still see the old value.
        let edge = self.start + u64::from(cycle) + 1;
        self.request(edge, Request::Access(access)).map(|_| ())
    }

    fn data_space(&mut self, addr: u16, write: Option<u8>, cycle: Cycles) -> Result<(), Stopped> {
        // Accesses above SRAM are the interface's anyway.
        if addr > self.mem.device.ram_end {
            return Ok(());
        }
        self.internal(addr, write, cycle)
    }

    fn load_precedes_fetch(&mut self) {
        self.delays_fetch = false;
    }

    fn bit_write(&mut self, addr: u16, bit: u8, value: bool, cycle: Cycles) -> Result<(), Stopped> {
        let edge = self.start + u64::from(cycle) + 1;
        let access = IoAccess::WriteBit(u32::from(addr), bit, value);
        if self.through_ramdr(addr)?.is_some() {
            // doc8263B section 5.3 has SBI and CBI "only operate on the
            // specified bit". In Microchip's simulator core they replace the
            // whole byte.
            return Err(ComponentFault::Peripheral {
                peripheral: "RAM".to_owned(),
                fault: PeripheralFault::Undefined {
                    what: "SBI or CBI on RAMDR, which may change other bits of the byte too",
                },
            }
            .into());
        }
        self.clock_check(addr)?;
        self.request(edge, Request::Access(access)).map(|_| ())
    }

    fn report(&mut self, kind: FindingKind, cycle: Cycles) -> Result<(), Stopped> {
        self.request(self.start + u64::from(cycle), Request::Report(kind, BY)).map(|_| ())
    }

    /// The sleep-enable bit is the core's to change, so it is as the core
    /// left it.
    ///
    /// The core asks the system registers directly, so the chip names them in
    /// their fault.
    fn sleep(&mut self) -> Result<bool, Stopped> {
        let peripherals = &self.io.peripherals;
        let system = peripherals.find("SYSTEM").expect("the chip has its system registers");
        let slept = peripherals.typed::<System>(system).slept().map_err(|fault| {
            let peripheral = peripherals.name(system).to_owned();
            ComponentFault::Peripheral { peripheral, fault }
        })?;
        let Slept::In(mode) = slept else {
            return Ok(false);
        };
        self.request(self.start + 1, Request::Sleep(Some(mode.code())))?;
        let wake = if mode == Mode::Idle {
            u64::MAX
        } else {
            let modes = &self.mem.device.sleep_modes;
            let found = modes.iter().find(|&&(of, _)| of == mode);
            found.expect("SLEEP faults otherwise").1
        };
        self.slept = Some(Asleep::In { mode, wake });
        Ok(true)
    }

    /// An LPM soon after a write of SPMCSR that asks for it reads the fuses,
    /// lock bits or signature, and tells the model, which clears SPMEN
    /// (DS40002211A sections 29.6.9 and 29.6.10, and `spm.rs` for how soon).
    /// Any other reads the flash.
    ///
    /// One that the boot lock bits keep from reading the other section
    /// faults, as the datasheet does not say what it reads.
    fn lpm(&mut self, at: u32, byte_addr: u32) -> Result<u8, Stopped> {
        let row = match self.mem.spm {
            Some(spm) => {
                let regs = self.io.peripherals.typed::<spm::Spm>(spm.id);
                let row = regs.regs(|regs| regs.row_at(self.start));
                row.map_err(|what| ComponentFault::Undefined { what })?.map(|row| (spm.id, row))
            }
            None => None,
        };
        let Some((id, row)) = row else {
            if self.mem.lpm_locked(at, byte_addr >> 1) {
                return Err(ComponentFault::Undefined {
                    what: "an (E)LPM of a section that the boot lock bits protect",
                }
                .into());
            }
            let word = self.fetch(byte_addr >> 1)?;
            return Ok(word.to_le_bytes()[(byte_addr & 1) as usize]);
        };
        self.request(self.start, Request::Signal(id, spm::read()))?;
        Ok(self.mem.row_byte(row, byte_addr)?)
    }

    /// A chip without a model of self-programming faults, as SPM is not
    /// modelled there. The model hears of every SPM, which acts only from
    /// the boot loader section, or with the SELFPRGEN fuse programmed
    /// (DS40002269A chapter 18). It may answer later, for as long as it halts
    /// the CPU.
    fn spm(&mut self, at: u32, z: u32, data: u16) -> Result<(), Stopped> {
        let Some(spm) = self.mem.spm else {
            return Err(ComponentFault::Unsupported { pc: at, what: "SPM" }.into());
        };
        let enabled = spm.enabled && at >= spm.boot;
        let regs = self.io.peripherals.typed::<spm::Spm>(spm.id);
        let word = z / 2 % self.mem.device.flash_words;
        if enabled && regs.regs(|regs| regs.writes_at(self.start)) && self.mem.boot_lock_of(word).0
        {
            return Err(ComponentFault::Undefined {
                what: "an SPM erase or write of a section that the boot lock bits protect",
            }
            .into());
        }
        let signal = spm::store(z, data, enabled);
        self.request(self.start, Request::Signal(spm.id, signal))?;
        self.halted += self.waited[self.made - 1];
        Ok(())
    }

    /// A watchdog without a model cannot run, as its registers fault, and
    /// then WDR does nothing.
    fn watchdog_restart(&mut self) -> Result<(), Stopped> {
        let Some(watchdog) = self.mem.watchdog else {
            return Ok(());
        };
        self.request(self.start + 1, Request::Signal(watchdog, wdt::RESTART)).map(|_| ())
    }
}

impl<S: InstructionSet> AvrCpu<S> {
    /// Whether this core runs the instruction set of `device`.
    pub(crate) fn runs(device: &Device) -> bool {
        S::NAMES.contains(&device.instructions())
    }

    /// Enter the handler for `entry`, or else execute one instruction.
    fn perform(&mut self, entry: Option<Entry>, bus: &mut InstructionBus) -> Result<(), Stopped> {
        let Some(Entry { vector, address }) = entry else {
            self.cycles += u64::from(self.step(bus)?)
                + bus.external.lengthens()
                + bus.halted
                + u64::from(bus.delays_fetch);
            self.asleep = bus.slept;
            return Ok(());
        };
        // An interrupt that wakes the CPU takes its response's cycles again
        // (`AvrCpu::interrupt_cycles`), and the CPU sees its flag no earlier
        // than the edge after the one that raised it: the cycle that
        // `UNSEEN` hides awake passes too. An Elegoo Mega 2560
        // (`tests/firmware/sleep.c`) enters a handler from idle mode 6 cycles
        // later than awake.
        //
        // The datasheets give the response alone: DS40002211A section 7.8.1
        // "increased by five clock cycles", and DS40002061B section 7.7.1 for
        // the ATmega328P four. Microchip's simulator core for the ATmega168P
        // takes six. The model follows the ATmega2560's measurement on every
        // AVR, as they share the core.
        // TODO: measure on an ATmega328P.
        let woken = self.sleeping;
        if woken {
            let passed = std::mem::take(&mut self.woken_for);
            self.cycles += u64::from(self.interrupt_cycles()) - passed;
        }
        bus.start = self.cycles;
        self.cycles += u64::from(self.interrupt(bus, address)?) + bus.external.lengthens();
        if !woken {
            self.cycles -= UNSEEN;
        }
        // The CPU has entered the handler.
        bus.acknowledge(self.cycles, vector)
    }

    /// The interrupts of `lines` that are not held, by the boot lock bits or
    /// by a write of IVCE or IVSEL, and whether the vectors are in the boot
    /// loader section.
    fn not_held(
        &self,
        lines: u64,
        mem: &Memory,
        chip: &Chip,
    ) -> Result<(u64, bool), ComponentFault> {
        let Vectors { in_boot, held_until } = chip.shared::<Shared>().vectors;
        let what = if mem.interrupts_locked(self.pc, in_boot) {
            "an interrupt in sleep while the boot lock bits disable interrupts"
        } else if self.cycles < held_until {
            "an interrupt in sleep while a write of IVCE disables interrupts"
        } else if chip.shared::<Shared>().unprotected_until.is_some_and(|end| self.cycles < end) {
            // Doc8495H section 4.8.1: "After these cycles interrupts are
            // automatically handled again by the CPU, and any pending
            // interrupts will be executed".
            return Ok((0, in_boot));
        } else {
            return Ok((lines, in_boot));
        };
        // Whether an interrupt still wakes the chip, the datasheet does not
        // say.
        if self.sleeping || matches!(self.asleep, Some(Asleep::In { .. })) {
            return Err(ComponentFault::Undefined { what });
        }
        Ok((0, in_boot))
    }

    /// Whether an idle core has something to do with `lines` requested, one
    /// bit per vector. See [`Core::has_work`].
    fn woken_by(&self, lines: u64) -> bool {
        match self.asleep {
            Some(Asleep::Waking(at)) => self.cycles >= at,
            Some(Asleep::In { mode, wake }) => waking(mode, wake, lines) != 0 && self.flag(flag::I),
            _ => lines != 0 && self.flag(flag::I),
        }
    }

    /// Go on in a sleep mode, with `lines` requested: the
    /// step to take, or `None` once the CPU runs again. See
    /// [`crate::sleep`].
    #[cold]
    fn sleep_on(
        &mut self,
        asleep: Asleep,
        lines: u64,
        chip: &Chip,
    ) -> Result<Option<Step>, ComponentFault> {
        let at = match asleep {
            Asleep::In { .. } if !self.woken_by(lines) => return Ok(Some(Step::Idle(1))),
            Asleep::In { mode, .. } => {
                let peripherals = &chip.io.peripherals;
                let system = peripherals.find("SYSTEM").expect("the chip has its system registers");
                let start_up = peripherals.typed::<System>(system).wake_up_time(mode);
                let clock = chip.clock();
                let at = clock.edge_at_or_after(clock.time_of_edge(self.cycles) + start_up);
                // The CPU wakes, and clkI/O runs again a little later.
                let later = if mode.stops_io() { CLOCKS_LATER } else { 0 };
                let at = at + later;
                self.woken_for = later;
                self.asleep = Some(Asleep::Waking(at));
                at
            }
            Asleep::Waking(at) => at,
            Asleep::Woken => {
                // With the request gone, there is no interrupt to take.
                if !self.woken_by(lines) {
                    (self.sleeping, self.asleep, self.woken_for) = (false, None, 0);
                }
                return Ok(None);
            }
        };
        let due = self.cycles >= at;
        Ok(Some(if due { Step::Waiting(self.cycles, Request::Sleep(None)) } else { Step::Idle(1) }))
    }

    /// What became of an instruction, or interrupt entry, that `replay`
    /// describes and that has just been done.
    fn performed(
        &mut self,
        result: Result<(), Stopped>,
        mut replay: Replay,
    ) -> Result<Step, ComponentFault> {
        match result {
            Ok(()) => Ok(Step::Running),
            Err(Stopped::Fault(fault)) => Err(fault),
            Err(Stopped::Waiting(cycle, request)) => {
                replay.ask(cycle, request);
                self.restore(replay.before);
                self.waiting = Some(replay);
                Ok(Step::Waiting(cycle, request))
            }
        }
    }
}

/// What an AVR chip has that other chips do not, reached from the chip.
pub trait Avr {
    /// The EEPROM. Panics if the chip has none.
    fn eeprom(&self) -> &Eeprom;

    /// The EEPROM, to change what it holds. Panics if the chip has none.
    fn eeprom_mut(&mut self) -> &mut Eeprom;

    /// Load a program built once for many chips, then reset the core. Unlike
    /// [`Machine::load`], this replaces all of flash: it is the image's,
    /// shared with every chip loaded from it. EEPROM that the image leaves
    /// out keeps what it had. Panics if the image is for another device.
    fn image_load(&mut self, image: &Image) -> Result<(), LoadError>;
}

impl<S: InstructionSet> Avr for Machine<AvrCpu<S>> {
    fn eeprom(&self) -> &Eeprom {
        let peripherals = &self.chip.io.peripherals;
        let eeprom = peripherals.find("EEPROM").expect("the chip has an EEPROM");
        peripherals.typed::<Async<Eeprom>>(eeprom).registers()
    }

    fn eeprom_mut(&mut self) -> &mut Eeprom {
        let peripherals = &mut self.chip.io.peripherals;
        let eeprom = peripherals.find("EEPROM").expect("the chip has an EEPROM");
        peripherals.typed_mut::<Async<Eeprom>>(eeprom).registers_mut()
    }

    fn image_load(&mut self, image: &Image) -> Result<(), LoadError> {
        self.mem.image_load(image, &mut self.chip.io)?;
        self.core_reset();
        Ok(())
    }
}

/// The chip's pins, each on the board's net that `board` gives for it, or else
/// on a net of its own.
struct ChipPins {
    /// The pins of each port.
    ports: BTreeMap<char, Pins>,
    /// The nets of the chip's pins, by name.
    names: BTreeMap<String, NetId>,
    /// The RESET pin's net and the input that reads it, if the chip has the
    /// pin.
    reset: Option<(NetId, InputId)>,
    /// The nets of XTAL1 and XTAL2, or of GND in place of an XTAL2 that the
    /// chip does not have, which only a crystal is looked for on.
    xtal: oscillator::Pins,
    /// What reads XTAL1 as the input of a clock, unless a port always has the
    /// pin.
    xtal1: Option<InputId>,
    /// The USB controller's pads, if the chip has one.
    usb: Option<(usb::Pads, usb::bus::Wires)>,
}

/// Put the chip's pins on the board's nets, or refuse a board that names a
/// pin the part's package does not have. A pin of a port that the package
/// leaves out is on a net of its own. `taken` are the port pins that are not
/// their port's, and with `has_switch` the chip changes its clock while it
/// runs. The drivers of the ports' pins are `pad_drivers`.
fn chip_pins(
    device: &Device,
    reset_pin: Option<SignalPin>,
    taken: &[Pin],
    has_switch: bool,
    mut board: BTreeMap<String, NetId>,
    pad_drivers: &PadDrivers,
    sim: &mut Builder,
) -> Result<ChipPins, BuildError> {
    let mut names = BTreeMap::new();
    let mut pins = BTreeMap::new();
    for planned in &device.ports {
        let letter = planned.letter;
        let pin_nets = std::array::from_fn(|bit| {
            let name = format!("P{letter}{bit}");
            let has_pin = planned.packaged & 1 << bit != 0;
            let on_board = if has_pin { board.remove(&name) } else { None };
            on_board.unwrap_or_else(|| sim.net_add(name))
        });
        for bit in (0..8).filter(|&bit| planned.pins & 1 << bit != 0) {
            names.insert(format!("P{letter}{bit}"), pin_nets[bit]);
        }
        let on_port = taken.iter().filter(|pin| pin.port == letter);
        let taken = on_port.fold(0, |bits, pin| bits | 1 << pin.bit);
        let electrical = std::array::from_fn(|bit| pad_drivers.of(&format!("P{letter}{bit}")));
        let mask = planned.pins & !taken;
        let gated = disabled_by_didr(device).into_iter().flatten().flatten();
        let gated = gated.filter(|pin| pin.port == letter).fold(0, |bits, pin| bits | 1 << pin.bit);
        let thresholds = &device.thresholds;
        pins.insert(letter, Pins::new(sim, pin_nets, mask, gated, thresholds, electrical));
    }
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let mut net_of = |pin: SignalPin, name: &str| match pin {
        SignalPin::Port(pin) => names[&port_pin_name(&pin)],
        SignalPin::Dedicated => {
            let net = board.remove(name).unwrap_or_else(|| sim.net_add(name));
            names.insert(name.to_owned(), net);
            net
        }
    };
    let xtal = oscillator::Pins {
        input: net_of(device.xtal1, "XTAL1"),
        output: device.xtal2.map_or(rails.gnd, |pin| net_of(pin, "XTAL2")),
        ground: rails.gnd,
    };
    let models = device.models.iter();
    let adc = models.filter_map(|planned| match &planned.model {
        Model::Adc { inputs, .. } => Some(inputs),
        _ => None,
    });
    for (channel, pin) in adc.flat_map(|inputs| inputs.iter().enumerate()) {
        if let Some(pin) = pin {
            net_of(*pin, &format!("ADC{channel}"));
        }
    }
    if device.has_adc(adc::Kind::Attiny43) {
        // The boost converter's (doc8048C sections 1.1.6 and 1.1.7).
        for name in ["VBAT", "LSW"] {
            net_of(SignalPin::Dedicated, name);
        }
    }
    let reset = reset_pin.map(|pin| net_of(pin, "RESET"));
    // The USB controller's pads, which have no port (Atmel-7766J sections
    // 2.2.8, 2.2.9 and 2.2.13).
    let usb = device.models.iter().find_map(|planned| match planned.model {
        Model::Usb { kind, vbus, .. } => Some((kind, vbus)),
        _ => None,
    });
    let usb = usb.map(|(kind, has_vbus)| {
        let [dp, dm] = ["DP", "DM"].map(|name| net_of(SignalPin::Dedicated, name));
        let vbus = has_vbus.then(|| net_of(SignalPin::Dedicated, "VBUS"));
        (kind, dp, dm, vbus)
    });
    let reset = reset.map(|net| {
        let now = sim.now();
        let thresholds = device.reset_thresholds.clone();
        (net, sim.nets_mut().input_add(net, rails, thresholds, now))
    });
    let free = device.xtal1.on_port().is_none_or(|pin| taken.contains(&pin));
    let xtal1 = (free || has_switch).then(|| {
        let (now, thresholds) = (sim.now(), device.xtal1_thresholds.clone());
        sim.nets_mut().input_add(xtal.input, rails, thresholds, now)
    });
    let usb = usb.map(|(kind, dp, dm, vbus)| usb_wires(kind, dp, dm, vbus, sim));
    if let Some(name) = board.keys().next() {
        return Err(BuildError::NoSuchPad(NoSuchPad {
            chip: device.part.clone(),
            pad: name.clone(),
            pads: packaged(device, names).into_keys().collect(),
        }));
    }
    Ok(ChipPins { ports: pins, names, reset, xtal, xtal1, usb })
}

/// Those of the chip's pins `names` that the part's package has.
fn packaged(device: &Device, mut names: BTreeMap<String, NetId>) -> BTreeMap<String, NetId> {
    for planned in &device.ports {
        for bit in (0..8).filter(|&bit| planned.packaged & 1 << bit == 0) {
            names.remove(&format!("P{}{bit}", planned.letter));
        }
    }
    names
}

/// Wire up the USB controller of `kind`, its registers and its side of the
/// bus, whose pads are on the nets `dp`, `dm` and `vbus`.
fn usb_wires(
    kind: usb::Kind,
    dp: NetId,
    dm: NetId,
    vbus: Option<NetId>,
    sim: &mut Builder,
) -> (usb::Pads, usb::bus::Wires) {
    let [dp_pull_up, dm_pull_up] = [dp, dm].map(|net| sim.driver_add(net, usb::PULL_UP));
    let pins = UsbPins { dp, dm };
    let connection = Connection::new(sim, pins, "the USB controller");
    let mut internal = |name| {
        let net = sim.net_add(name);
        let driver = sim.driver_add(net, INTERNAL);
        sim.drive(driver, Drive::Low);
        (net, driver)
    };
    let (attached_net, attached) = internal("USB ATTACHED");
    let (wake_up_net, wake_up) = internal("USB WAKE-UP");
    let (heard_net, heard) = internal("USB HEARD");
    let reset_after = kind.reset_after();
    let pads =
        usb::Pads { dp, dm, dp_pull_up, dm_pull_up, vbus, attached, wake_up, heard: heard_net };
    let wires = usb::bus::Wires {
        pins,
        connection,
        attached: attached_net,
        wake_up: wake_up_net,
        heard,
        reset_after,
    };
    (pads, wires)
}

/// The pins whose digital inputs DIDR0, DIDR1 and DIDR2 disable, by bit.
///
/// ADC0 to ADC7 are DIDR0's, AIN0 on are DIDR1's and ADC8 to ADC15 are DIDR2's.
/// The channels that are pins of their own, ADC6 and ADC7 of the ATmega328P,
/// have no digital input (DS40002061B section 24.9.5). The ATtiny84A has DIDR0
/// alone, whose ADC1D and ADC2D are for AIN0 and AIN1 too (DS40002269A section
/// 15.2.3), and so has the ATtiny20 (doc8235F section 14.2.3). So have the
/// ATtiny85 and the ATtiny13A, in an order of their own
/// (doc2586Q section 17.13.5, DS40002307A section 14.12.5). The ATtiny861A has
/// AREF in DIDR0, and ADC7 to ADC10 in the high bits of DIDR1 (doc8197C
/// sections 15.13.5 and 15.13.6). The ATtiny841 has ADC8 to ADC11 in an order
/// of their own in DIDR1 (doc8495H section 16.13.7). The ATtiny828 has eight
/// channels in each, in order (doc8371A sections 15.13.6 to 15.13.9). The
/// ATtiny1634 has AREF, AIN0 and AIN1 below ADC0 in DIDR0 (doc8303H sections
/// 19.13.5 to 19.13.7). The ATtiny167 has ADC8 to ADC10 in bits 4 to 6 of DIDR1
/// (DS40002167A sections 17.11.5 and 17.11.6). The ATtiny43U has AIN0 and AIN1
/// above ADC3 in DIDR0 (doc8048C section 16.13.5). The ATtiny10 has ADC0 to
/// ADC3 alone (DS40002060A section 14.12.5). The ATtiny40 has ADC0 to ADC7 in
/// DIDR0, and ADC8 to ADC11 in PORTCR (doc8263B sections 15.13.5 and 15.13.6),
/// which is the last here. The ATtiny102 has ADC0 to ADC7, of which the first
/// two are AIN0 and AIN1 too (doc42505D sections 18.4.3 and 19.15.6).
fn disabled_by_didr(device: &Device) -> [[Option<Pin>; 8]; 5] {
    let mut pins = [[None; 8]; 5];
    for planned in &device.models {
        match &planned.model {
            Model::Adc { kind, inputs, ain, aref, .. } => {
                let adc = |channel: usize| inputs[channel].and_then(SignalPin::on_port);
                if matches!(kind, adc::Kind::Attiny13 | adc::Kind::Attiny25) {
                    let bits = [Some(ain[0]), Some(ain[1]), adc(1), adc(3), adc(2), adc(0)];
                    pins[0][..6].copy_from_slice(&bits);
                    continue;
                }
                if *kind == adc::Kind::Attiny10 {
                    pins[0][..4].copy_from_slice(&std::array::from_fn::<_, 4, _>(adc));
                    continue;
                }
                if matches!(kind, adc::Kind::Attiny40 | adc::Kind::Attiny102) {
                    pins[0] = std::array::from_fn(adc);
                    continue;
                }
                if *kind == adc::Kind::Attiny43 {
                    let bits = [adc(0), adc(1), adc(2), adc(3), Some(ain[0]), Some(ain[1])];
                    pins[0][..6].copy_from_slice(&bits);
                    continue;
                }
                if *kind == adc::Kind::Attiny261 {
                    pins[0] = [adc(0), adc(1), adc(2), *aref, adc(3), adc(4), adc(5), adc(6)];
                    pins[1][4..].copy_from_slice(&[adc(7), adc(8), adc(9), adc(10)]);
                    continue;
                }
                if *kind == adc::Kind::Attiny167 {
                    pins[0] = std::array::from_fn(adc);
                    pins[1][4..7].copy_from_slice(&[adc(8), adc(9), adc(10)]);
                    continue;
                }
                if *kind == adc::Kind::Attiny441 {
                    pins[0] = std::array::from_fn(adc);
                    pins[1][..4].copy_from_slice(&[adc(11), adc(10), adc(8), adc(9)]);
                    continue;
                }
                if *kind == adc::Kind::Attiny828 {
                    for channel in 0..inputs.len() {
                        pins[channel / 8][channel % 8] = adc(channel);
                    }
                    continue;
                }
                if *kind == adc::Kind::Attiny1634 {
                    pins[0][..3].copy_from_slice(&[*aref, Some(ain[0]), Some(ain[1])]);
                    pins[0][3..].copy_from_slice(&std::array::from_fn::<_, 5, _>(adc));
                    pins[1][..4].copy_from_slice(&[adc(5), adc(6), adc(7), adc(8)]);
                    pins[2][..3].copy_from_slice(&[adc(9), adc(10), adc(11)]);
                    continue;
                }
                for (channel, pin) in inputs.iter().enumerate() {
                    let register = if channel < 8 { 0 } else { 2 };
                    pins[register][channel % 8] = pin.and_then(SignalPin::on_port);
                }
                if !matches!(kind, adc::Kind::Attiny24 | adc::Kind::Attiny20) {
                    for (bit, pin) in pins[1].iter_mut().zip(ain) {
                        *bit = Some(*pin);
                    }
                }
            }
            Model::Ac { ain0, negatives, .. } => {
                pins[1][0] = Some(*ain0);
                for (bit, pin) in pins[1][1..].iter_mut().zip(negatives) {
                    *bit = Some(*pin);
                }
            }
            Model::Portcr { bits } => {
                for &(bit, control) in bits {
                    if let PortControl::InputDisable(pin) = control {
                        pins[4][bit.trailing_zeros() as usize] = Some(pin);
                    }
                }
            }
            _ => {}
        }
    }
    pins
}

/// The nets of the ADC's channels and of the comparator's pins, the
/// comparator's crossing, the chip's rails, and what DIDRn disable. A channel
/// that the chip or the part's package has no pin for is on a net that nothing
/// else is on.
///
/// With them, the nets of the auto trigger sources, and the drivers of those
/// that the comparator does not drive.
fn adc_wires(
    device: &Device,
    names: &BTreeMap<String, NetId>,
    didr: [didr::Bits; 4],
    [capture, second_capture]: [Option<Capture>; 2],
    aref: Option<NetId>,
    [aref_taken, output]: [Option<DriverId>; 2],
    sim: &mut Builder,
) -> (adc::Wires, Triggers) {
    let planned = device.models.iter().find(|planned| matches!(planned.model, Model::Adc { .. }));
    let Some(Model::Adc { kind, inputs, second, ain, aref: aref_pin, .. }) =
        planned.map(|planned| &planned.model)
    else {
        unreachable!("the chip has a model of the ADC");
    };
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let crossing = sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
    let second = second.map(|_| {
        let nets = sim.nets_mut();
        let crossing = nets.crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
        (crossing, second_capture.map(|capture| capture.drivers))
    });
    let net = |pin: &Pin| names[&port_pin_name(pin)];
    let channels = inputs.iter().enumerate().map(|(channel, pin)| {
        let name = format!("ADC{channel}");
        match pin {
            Some(SignalPin::Port(pin)) => net(pin),
            Some(SignalPin::Dedicated) => names[&name],
            None => sim.net_add(name),
        }
    });
    let inputs = channels.collect();
    let sources = kind.sources();
    let mut nets = |what: &str| -> Vec<(NetId, DriverId)> {
        let nets = sources.iter().map(|flag| sim.net_add(format!("ADC {what} {flag}")));
        let nets: Vec<NetId> = nets.collect();
        nets.into_iter().map(|net| (net, sim.driver_add(net, INTERNAL))).collect()
    };
    let (triggers, drivers): (Vec<_>, Vec<_>) = nets("TRIGGER").into_iter().unzip();
    let (selected, selects): (Vec<_>, Vec<_>) = nets("FOLLOWS").into_iter().unzip();
    let wired = drivers.iter().zip(&selected);
    let wired = wired.map(|(&driver, &selected)| adc::Trigger { driver, selected });
    let flags = Triggers(sources.iter().copied().zip(wired).collect());
    let mut selects: Vec<_> = selects.into_iter().map(Some).collect();
    // The comparator is part of the ADC, and needs not be told.
    selects[0] = None;
    let aref = aref.or_else(|| aref_pin.as_ref().map(net));
    let battery = (*kind == adc::Kind::Attiny43).then(|| {
        let ohms = adc::DIVIDER_OHMS;
        let electrical = Electrical { pull_down: ohms, ..INTERNAL };
        let net = names["VBAT"];
        adc::Battery { net, divider: sim.driver_add(net, electrical) }
    });
    let wires = adc::Wires {
        capture: capture.map(|capture| capture.drivers),
        second,
        inputs,
        ain: ain.iter().map(net).collect(),
        aref: aref.unwrap_or_else(|| sim.net_add("AREF")),
        aref_taken,
        battery,
        output,
        crossing,
        rails,
        triggers,
        aci: drivers[0],
        selects,
        didr,
    };
    (wires, flags)
}

/// The nets through which timers follow the analog comparator, high while ACIC
/// is set, on a chip that has it, and while ACO is, with the comparator's
/// drivers of them.
#[derive(Clone, Copy)]
struct Capture {
    drivers: comparator::Capture,
    acic: Option<NetId>,
    aco: NetId,
}

/// The nets of [`Capture`] where the chip has a comparator and a timer that
/// follows it: a 16-bit Timer/Counter1 (DS40002211A section 17.6.1), the
/// ATtiny10's 16-bit Timer/Counter0 (DS40002060A section 13.1.1), or the
/// ATtiny261A's timers, which have the choice of ACO in registers of their own
/// (doc8197C sections 11.5.1 and 12.10.1), or the ATtiny40's Timer/Counter1
/// (doc8263B section 14.2.1). Timer/Counter2 of the ATtiny441 and
/// 841 follows the second comparator (doc8495H section 15.1.1).
fn comparator_captures(device: &Device, sim: &mut Builder) -> [Option<Capture>; 2] {
    let has_two = device
        .models
        .iter()
        .any(|planned| matches!(planned.model, Model::Adc { second: Some(_), .. }));
    let second = has_two.then(|| capture_nets(true, "1", sim));
    [comparator_capture(device, sim), second]
}

/// The nets of the first comparator's capture.
fn comparator_capture(device: &Device, sim: &mut Builder) -> Option<Capture> {
    let models = || device.models.iter();
    let has_acic = models().any(|planned| match planned.model {
        Model::Timer16 { .. } => matches!(&planned.name[..], "TC0" | "TC1"),
        Model::Timer8Or16 { kind, .. } => kind == timer8_16::Kind::Attiny40,
        _ => false,
    });
    let own = models().any(|planned| matches!(planned.model, Model::Timer8Or16 { .. }));
    let comparator =
        models().any(|planned| matches!(planned.model, Model::Adc { .. } | Model::Ac { .. }));
    ((has_acic || own) && comparator).then(|| capture_nets(has_acic, "", sim))
}

/// The nets of a capture, named with the comparator's `number`, with that of
/// ACIC if `has_acic`.
fn capture_nets(has_acic: bool, number: &str, sim: &mut Builder) -> Capture {
    let mut net = |name: &str| {
        let net = sim.net_add(format!("{name}{number}"));
        (net, sim.driver_add(net, INTERNAL))
    };
    let (acic, acic_driver) = has_acic.then(|| net("ACIC")).unzip();
    let (aco, aco_driver) = net("ACO");
    let drivers = comparator::Capture { acic: acic_driver, aco: aco_driver };
    Capture { drivers, acic, aco }
}

/// The ADC's auto trigger sources, by the names of [`adc::Kind::sources`], with
/// what each is wired to. Without an ADC there are none.
#[derive(Clone, Debug, Default)]
struct Triggers(Vec<(&'static str, adc::Trigger)>);

impl Triggers {
    /// What the flag `name` is wired to, if it triggers the ADC.
    fn of_flag(&self, name: &str) -> Option<adc::Trigger> {
        self.0.iter().find(|&&(flag, _)| flag == name).map(|&(_, trigger)| trigger)
    }

    /// The flags of the timer named `name`, of 10 bits if `is_10_bits`, that
    /// trigger the ADC, with what they are wired to.
    fn of_timer(&self, name: &str, is_10_bits: bool) -> Vec<(u8, adc::Trigger)> {
        let flags: &[(u8, &str)] = match name {
            "TC0" => &[
                (timer::OCFA, "OCF0A"),
                (timer::OCFB, "OCF0B"),
                (timer::TOV, "TOV0"),
                (timer::ICF, "ICF0"),
            ],
            "TC1" if is_10_bits => &[(timer10::TOV, "TOV1")],
            "TC1" => &[
                (timer::OCFA, "OCF1A"),
                (timer::OCFB, "OCF1B"),
                (timer::TOV, "TOV1"),
                (timer::ICF, "ICF1"),
            ],
            "TC4" => &[
                (timer10::TOV, "TOV4"),
                (timer10::OCFA, "OCF4A"),
                (timer10::OCFB, "OCF4B"),
                (timer10::OCFD, "OCF4D"),
            ],
            _ => &[],
        };
        let wired = |&(flag, name): &(u8, &str)| Some((flag, self.of_flag(name)?));
        flags.iter().filter_map(wired).collect()
    }
}

/// The nets of the comparator that is not part of the ADC, its crossing, and
/// the nets of its inputs, AIN0 on.
fn comparator_wires(
    device: &Device,
    names: &BTreeMap<String, NetId>,
    sim: &mut Builder,
) -> (comparator::Wires, Vec<NetId>) {
    let planned = device.models.iter().find(|planned| matches!(planned.model, Model::Ac { .. }));
    let Some(Model::Ac { ain0, negatives, .. }) = planned.map(|planned| &planned.model) else {
        unreachable!("the chip has a model of the comparator");
    };
    let gnd = sim.rails(sim.component()).expect("a chip is built on its rails").gnd;
    let crossing = sim.nets_mut().crossing_add_movable(gnd, gnd, 1.0, Time::ZERO);
    let net = |pin: &Pin| names[&port_pin_name(pin)];
    let inputs = std::iter::once(ain0).chain(negatives).map(net).collect();
    (comparator::Wires { crossing, gnd }, inputs)
}

/// What the VCC level monitor compares VCC with, each of `levels` a voltage and
/// how long it takes to settle, and the nets that tell the reset logic of those
/// that reset the chip, with their voltages.
fn vlm_wires(
    levels: [(f64, Time); 4],
    sim: &mut Builder,
) -> (vlm::Wires, [(NetId, f64); vlm::RESETS]) {
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let now = sim.now();
    let triggers = levels.map(|(volts, settling)| {
        let input = sim.nets_mut().crossing_add(rails.vcc, rails.gnd, volts, now);
        vlm::Trigger { input, settling }
    });
    let nets = ["VLM1L", "VLM1H"].map(|name| sim.net_add(name));
    let resets = nets.map(|net| sim.driver_add(net, INTERNAL));
    let monitored = std::array::from_fn(|index| (nets[index], levels[index].0));
    (vlm::Wires { vcc: rails.vcc, triggers, resets }, monitored)
}

/// Such as `PB5`.
fn port_pin_name(pin: &Pin) -> String {
    format!("P{}{}", pin.port, pin.bit)
}

/// The nets through which each USART takes its pins over, which the ports
/// have to know before they are built. RTS shares the net of the timers'
/// outputs in `output_nets` where the program sets its pin's direction. So does
/// XCK where its pin has a compare output, as XCK0 and OC0A on PC0 of the
/// ATtiny1634. Doc8303H table 10-12 has no order for the two, so that both
/// driving the pin with different levels is a contention. Doc42505D table 14-10
/// has OC0A before XCK0, which has a net of its own there.
fn usart_pins<'a>(
    device: &'a Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
    output_nets: &mut OutputNets,
) -> BTreeMap<&'a str, (usart::Wires, Option<usart::Wires>)> {
    let mut usarts = BTreeMap::new();
    for planned in &device.models {
        let Model::Usart { txd, rxd, alternative, xck, flow, .. } = &planned.model else {
            continue;
        };
        let name = &planned.name[..];
        let mut data = |[txd, rxd]: [&Pin; 2], set: &str| {
            let txd_net = sim.net_add(format!("{name}_TXD{set}"));
            let rxen_net = sim.net_add(format!("{name}_RXEN{set}"));
            let mut port = |pin: &Pin, takeover| {
                let port = pins.get_mut(&pin.port).expect("a pin is on a port");
                port.take_over(pin.bit, takeover);
                port.input(pin.bit)
            };
            port(txd, Takeover::Output(txd_net));
            let rxd = port(rxd, Takeover::Input(rxen_net));
            (sim.driver_add(txd_net, INTERNAL), sim.driver_add(rxen_net, INTERNAL), rxd)
        };
        let (txd, rxen, rxd) = data([txd, rxd], "");
        let alternative = alternative.map(|[txd, rxd]| data([&txd, &rxd], "_ALT"));
        let mut port = |pin: &Pin, takeover| {
            let port = pins.get_mut(&pin.port).expect("a pin is on a port");
            port.take_over(pin.bit, takeover);
            port.input(pin.bit)
        };
        let mut flow_wires = None;
        if let Some(FlowPins { rts, cts, override_direction }) = *flow {
            let ctsen_net = sim.net_add(format!("{name}_CTSEN"));
            let ctsen = sim.driver_add(ctsen_net, INTERNAL);
            let rts_net = if override_direction {
                let net = sim.net_add(format!("{name}_RTS"));
                port(&rts, Takeover::Output(net));
                port(&cts, Takeover::Input(ctsen_net));
                net
            } else {
                output_net(&rts, sim, pins, output_nets)
            };
            let rts = sim.driver_add(rts_net, INTERNAL);
            sim.push_pull(rts, "a USART's RTS");
            let cts = pins[&cts.port].input(cts.bit);
            flow_wires = Some(usart::FlowWires { rts, ctsen, cts });
        }
        let is_shared = is_compare_output(device, xck);
        let xck_net = if is_shared {
            output_net(xck, sim, pins, output_nets)
        } else {
            sim.net_add(format!("{name}_XCK"))
        };
        let port = pins.get_mut(&xck.port).expect("a pin is on a port");
        if !is_shared {
            port.take_over(xck.bit, Takeover::PortValue(xck_net));
        }
        let xck_output = port.direction(xck.bit, sim);
        let xck_in = port.input(xck.bit);
        let xck = sim.driver_add(xck_net, INTERNAL);
        if is_shared {
            sim.push_pull(xck, "a USART's XCK");
        }
        let wires = usart::Wires { txd, rxen, rxd, xck, xck_output, xck_in, flow: flow_wires };
        let other = alternative.map(|(txd, rxen, rxd)| usart::Wires { txd, rxen, rxd, ..wires });
        usarts.insert(name, (wires, other));
    }
    usarts
}

/// The wires of the LIN and UART controller, if the chip has one, and the port
/// pins it takes over.
fn lin_pins(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<lin::Wires> {
    let (txd, rxd) = device.models.iter().find_map(|planned| match &planned.model {
        Model::Lin { txd, rxd, .. } => Some((txd, rxd)),
        _ => None,
    })?;
    let mut port = |pin: &Pin, takeover| {
        let port = pins.get_mut(&pin.port).expect("a pin is on a port");
        port.take_over(pin.bit, takeover);
        port.input(pin.bit)
    };
    let [txd_net, rxen_net, loopback_net] =
        ["LIN_TXD", "LIN_RXEN", "LIN_LOOPBACK"].map(|name| sim.net_add(name));
    port(txd, Takeover::Output(txd_net));
    let rxd = port(rxd, Takeover::Input(rxen_net));
    let [txd, rxen, loopback] =
        [txd_net, rxen_net, loopback_net].map(|net| sim.driver_add(net, INTERNAL));
    Some(lin::Wires { txd, rxen, rxd, loopback, loopback_net })
}

/// The wires of the SPI, if the chip has one, and the port pins it takes
/// over.
///
/// DS40002061B tables 14-4 and 14-5: as master the SPI overrides the port
/// values of SCK and MOSI and makes MISO an input, and as slave it makes
/// SCK, MOSI and SS inputs and overrides MISO's port value. Section 19.3.2:
/// the SPI needs to know whether SS is an input, which the port reports.
fn spi_pins(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<(spi::Wires, Option<spi::Wires>)> {
    let Model::Spi { ss, sck, mosi, miso, alternative, .. } =
        &device.models.iter().find(|planned| matches!(planned.model, Model::Spi { .. }))?.model
    else {
        unreachable!("found above");
    };
    let mut wires = |[ss, sck, mosi, miso]: [&Pin; 4], set: &str| {
        let net = |sim: &mut Builder, name: &str| {
            let net = sim.net_add(format!("SPI_{name}{set}"));
            (net, sim.driver_add(net, INTERNAL))
        };
        let (master_net, master) = net(sim, "MASTER");
        let (slave_net, slave) = net(sim, "SLAVE");
        let mut wire = |sim: &mut Builder, pin: &Pin, name: &str, input: NetId| {
            let (value, driver) = net(sim, name);
            let port = pins.get_mut(&pin.port).expect("a pin is on a port");
            port.take_over(pin.bit, Takeover::Input(input));
            port.take_over(pin.bit, Takeover::PortValue(value));
            (driver, port.input(pin.bit))
        };
        let (sck, sck_in) = wire(sim, sck, "SCK", slave_net);
        let (mosi, mosi_in) = wire(sim, mosi, "MOSI", slave_net);
        let (miso, miso_in) = wire(sim, miso, "MISO", master_net);
        let port = pins.get_mut(&ss.port).expect("a pin is on a port");
        port.take_over(ss.bit, Takeover::Input(slave_net));
        let (ss_output, ss_in) = (port.direction(ss.bit, sim), port.input(ss.bit));
        spi::Wires { sck, mosi, miso, master, slave, sck_in, mosi_in, miso_in, ss_in, ss_output }
    };
    let first = wires([ss, sck, mosi, miso], "");
    Some((first, alternative.as_ref().map(|pins| wires(pins.each_ref(), "_ALT"))))
}

/// The wires of whichever TWI the chip has.
#[derive(Clone, Copy)]
enum TwiWires {
    Twi(twi::Wires),
    Slave(twi_slave::Wires),
}

/// The TWI's wires: a net of the chip's own that says the TWI has SCL and
/// SDA, and one for each that it pulls low or lets go. Both pins are then the
/// TWI's whatever DDRx says, with their pull-ups as PORTx says (DS40002061B
/// table 14-7).
///
/// SCL and SDA are analog inputs in that table, so the TWI has inputs of its
/// own, which DIDR0 does not disable. Those of a TWI that is a slave only have
/// thresholds of their own, and there are two for each pin.
fn twi_pins(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<TwiWires> {
    let (scl, sda, is_slave) = device.models.iter().find_map(|planned| match &planned.model {
        Model::Twi { scl, sda, .. } => Some((scl, sda, false)),
        Model::TwiSlave { scl, sda, .. } => Some((scl, sda, true)),
        _ => None,
    })?;
    let net = |sim: &mut Builder, name: &str| {
        let net = sim.net_add(format!("TWI_{name}"));
        (net, sim.driver_add(net, INTERNAL))
    };
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let (enabled_net, enabled) = net(sim, "ENABLED");
    let mut wire = |sim: &mut Builder, pin: &Pin, name: &str| {
        let (value, driver) = net(sim, name);
        let port = pins.get_mut(&pin.port).expect("a pin is on a port");
        port.take_over(pin.bit, Takeover::Bus { enabled: enabled_net, value });
        (driver, port.net(pin.bit))
    };
    let (scl, scl_net) = wire(sim, scl, "SCL");
    let (sda, sda_net) = wire(sim, sda, "SDA");
    let now = sim.now();
    let mut input =
        |net, thresholds: &[_]| sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now);
    Some(if is_slave {
        let [scl_in, sda_in] = [scl_net, sda_net]
            .map(|net| twi_slave::THRESHOLDS.map(|given| input(net, &given.always())));
        TwiWires::Slave(twi_slave::Wires { enabled, scl, sda, scl_in, sda_in })
    } else {
        let [scl_in, sda_in] = [scl_net, sda_net].map(|net| input(net, &device.thresholds));
        TwiWires::Twi(twi::Wires { enabled, scl, sda, scl_in, sda_in })
    })
}

/// The USI's wires, if the chip has one, and those of Timer/Counter0, whose
/// compare matches A can clock it.
///
/// DS40002269A tables 10-4 and 10-5: DO overrides the port value of its pin in
/// three-wire mode, before the timer's compare output, whose net the port has
/// already. The two-wire modes take over the pins of SDA and SCL.
fn usi_pins(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<UsiPins> {
    let Model::Usi { pins: sets, .. } =
        &device.models.iter().find(|planned| matches!(planned.model, Model::Usi { .. }))?.model
    else {
        unreachable!("found above");
    };
    let net = |sim: &mut Builder, name: &str| {
        let net = sim.net_add(format!("USI_{name}"));
        (net, sim.driver_add(net, INTERNAL))
    };
    let (matches, matches_driver) = net(sim, "TC0_MATCHES");
    let (selected, counts_matches) = net(sim, "COUNTS_TC0");
    let mut wires = sets.iter().enumerate().map(|(set, usi::Pins { data_in, data_out, usck })| {
        let of_set = |name: &str| if set == 0 { name.to_owned() } else { format!("{name}_{set}") };
        let (two_wire_net, two_wire) = net(sim, &of_set("TWO_WIRE"));
        let mut wire = |sim: &mut Builder, pin: &Pin, name: &str| {
            let (value, driver) = net(sim, &of_set(name));
            let port = pins.get_mut(&pin.port).expect("a pin is on a port");
            port.take_over(pin.bit, Takeover::OpenDrain { enabled: two_wire_net, value });
            (driver, port.input(pin.bit))
        };
        let (sda, data_in) = wire(sim, data_in, "SDA");
        let (scl, usck_in) = wire(sim, usck, "SCL");
        let (data_out_net, data_out_driver) = net(sim, &of_set("DO"));
        let port = pins.get_mut(&data_out.port).expect("a pin is on a port");
        port.take_over(data_out.bit, Takeover::PortValue(data_out_net));
        let port = device.ports.iter().find(|port| port.letter == usck.port);
        usi::Wires {
            data_out: data_out_driver,
            two_wire,
            sda,
            scl,
            data_in,
            usck: usck_in,
            matches,
            counts_matches,
            port: port.expect("a pin is on a port").pinx,
            bit: usck.bit,
        }
    });
    let sets = [wires.next(), wires.next()];
    Some(UsiPins { sets, matches: adc::Trigger { driver: matches_driver, selected } })
}

/// The USI's wires. See [`usi_pins`].
#[derive(Clone, Copy)]
struct UsiPins {
    /// Its sets of pins, of which every USI has the first.
    sets: [Option<usi::Wires>; 2],
    /// Those of the compare matches A of Timer/Counter0.
    matches: adc::Trigger,
}

/// The nets that override pins' PORTx bits, by port and bit.
type OutputNets = BTreeMap<(char, u8), NetId>;

/// Whether a timer has a compare output on `pin`, and does not come before the
/// pin's other functions.
fn is_compare_output(device: &Device, pin: &Pin) -> bool {
    device.models.iter().any(|planned| match &planned.model {
        Model::Timer8 { outputs, .. } => outputs.contains(&Some(*pin)),
        Model::Timer16 { outputs, outranks: false, .. } => outputs.contains(&Some(*pin)),
        _ => false,
    })
}

/// The net that overrides `pin`'s PORTx bit, for a peripheral's output there.
fn output_net(
    pin: &Pin,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
    output_nets: &mut OutputNets,
) -> NetId {
    *output_nets.entry((pin.port, pin.bit)).or_insert_with(|| {
        let net = sim.net_add(format!("P{}{}_OC", pin.port, pin.bit));
        let port = pins.get_mut(&pin.port).expect("a pin is on a port");
        port.take_over(pin.bit, Takeover::PortValue(net));
        net
    })
}

/// The drivers of each timer's compare outputs, `None` for an output without
/// a pin.
///
/// A timer's compare outputs override their pins' PORTx bits through a net of
/// the chip's own for each pin. Where two timers have an output on one pin, as
/// Timer/Counter1 and 4 on PB6 (Atmel-7766J table 10-3), each drives the net,
/// and their driving it at once is a contention: table 10-4 does not say how
/// the two combine. Where the datasheet has one of them before the other, as
/// OC1B before OC0A on the ATtiny20's PB2 (doc8235F table 10-8), that one has a
/// net of its own.
///
/// With them, the wires of the pin multiplexer of a chip that has one, whose
/// timers drive nets that it follows.
fn timer_outputs<'a>(
    device: &'a Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
    output_nets: &mut OutputNets,
) -> (BTreeMap<&'a str, Vec<Option<DriverId>>>, Option<tocpm::Wires>) {
    let mut timer_outputs = BTreeMap::new();
    let tocpm = device.models.iter().find_map(|planned| match &planned.model {
        Model::Tocpm { timers, pins, .. } => Some((timers, pins)),
        _ => None,
    });
    let tocpm = tocpm.map(|(timers, channels)| {
        let has = |timer: &&str| device.models.iter().any(|planned| planned.name == *timer);
        let timers = timers.iter().copied().filter(has);
        let compares = timers.map(|timer| {
            let nets = ["A", "B"].map(|x| sim.net_add(format!("{timer}_OC{x}")));
            let mut drivers: Vec<_> =
                nets.iter().map(|&net| Some(sim.driver_add(net, INTERNAL))).collect();
            // A 16-bit timer has room for a third unit.
            let units = device.models.iter().find(|planned| planned.name == timer);
            if matches!(units.map(|planned| &planned.model), Some(Model::Timer16 { .. })) {
                drivers.push(None);
            }
            timer_outputs.insert(timer, drivers);
            nets
        });
        let compares = compares.collect();
        let channels = channels.map(|pin| {
            let net = output_net(&pin, sim, pins, output_nets);
            let port = pins.get_mut(&pin.port).expect("a pin is on a port");
            (sim.driver_add(net, INTERNAL), port.direction(pin.bit, sim))
        });
        tocpm::Wires { compares, pins: channels }
    });
    // Of two nets that take a pin over, the later one has it.
    let outranks =
        |planned: &&Planned| matches!(planned.model, Model::Timer16 { outranks: true, .. });
    let (first, others): (Vec<_>, Vec<_>) = device.models.iter().partition(outranks);
    for planned in others.into_iter().chain(first) {
        let outputs = match &planned.model {
            Model::Timer8 { outputs, .. } => outputs.to_vec(),
            // Those of its second set of pins come after the first's.
            Model::Timer16 { outputs, alternative, .. } => {
                let others = alternative.iter().flat_map(|others| others.outputs).map(Some);
                outputs.iter().copied().chain(others).collect()
            }
            Model::Timer10 { outputs, .. } => outputs.to_vec(),
            Model::FastTimer { outputs, .. } => outputs.to_vec(),
            _ => continue,
        };
        if timer_outputs.contains_key(&planned.name[..]) {
            continue;
        }
        let drivers: Vec<_> = outputs
            .iter()
            .map(|&pin| {
                let pin = pin?;
                let net = if outranks(&planned) && output_nets.contains_key(&(pin.port, pin.bit)) {
                    let net = sim.net_add(format!("P{}{}_OC_FIRST", pin.port, pin.bit));
                    let port = pins.get_mut(&pin.port).expect("a pin is on a port");
                    port.take_over(pin.bit, Takeover::PortValue(net));
                    net
                } else {
                    output_net(&pin, sim, pins, output_nets)
                };
                let driver = sim.driver_add(net, INTERNAL);
                sim.push_pull(driver, "a timer's compare output");
                Some(driver)
            })
            .collect();
        timer_outputs.insert(&planned.name[..], drivers);
    }
    (timer_outputs, tocpm)
}

/// The JTAG interface's nets, if JTAGEN is programmed: JTAG_ENABLED, its
/// driver, and the nets of TCK and TMS.
///
/// Atmel-7766J section 26.5.1: the JTAG interface is enabled while
/// JTAGEN is programmed and JTD is clear, as it is after a reset. It
/// takes its pins over through a net of the chip's own, which the
/// system model drives.
fn jtag_pins(
    device: &Device,
    fuses: &[u8],
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<(NetId, DriverId, NetId, NetId)> {
    device.jtag.filter(|_| fuses::programmed(device, fuses, "JTAGEN")).map(|on| {
        let enabled = sim.net_add("JTAG_ENABLED");
        let driver = sim.driver_add(enabled, INTERNAL);
        // Table 10-14: TDI, TMS and TCK have their pull-ups, and TDO is
        // tri-stated.
        let pull_ups = [(on.tck, true), (on.tms, true), (on.tdi, true), (on.tdo, false)];
        for (pin, pull_up) in pull_ups {
            let port = pins.get_mut(&pin.port).expect("a pin is on a port");
            port.take_over(pin.bit, Takeover::Detached { enabled, pull_up, reads: false });
        }
        let net = |pin: Pin| pins[&pin.port].net(pin.bit);
        (enabled, driver, net(on.tck), net(on.tms))
    })
}

/// A port pin that a source of the chip's clock can take from its port.
#[derive(Clone, Copy)]
struct Clocked {
    pin: Pin,
    /// The net of the chip's own that is high while one has it, and its driver.
    net: NetId,
    driver: DriverId,
    /// Whether the source that the fuses select has it.
    at_reset: bool,
}

/// XTAL1 and XTAL2, where they are port pins on a chip that changes its clock
/// source while it runs. `used` are those that the fuses' source has.
fn clocked_pins(
    device: &Device,
    used: [bool; 2],
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> [Option<Clocked>; 2] {
    if !device.changes_clock() {
        return [None; 2];
    }
    let mut clocked = |pin: Option<SignalPin>, name, at_reset| {
        let pin = pin.and_then(SignalPin::on_port)?;
        let net = sim.net_add(name);
        pins.get_mut(&pin.port).expect("a pin is on a port").clocked_by(pin.bit, net);
        Some(Clocked { pin, net, driver: sim.driver_add(net, INTERNAL), at_reset })
    };
    [
        clocked(Some(device.xtal1), "XTAL1 CLOCK", used[0]),
        clocked(device.xtal2, "XTAL2 CLOCK", used[1]),
    ]
}

/// Timer/Counter2's oscillator pins, where the chip has them, with nets of the
/// chip's own that the timer drives to detach them from their port.
///
/// DS40002211A tables 13-22 and 13-23: AS2 detaches TOSC1 from the port,
/// without its pull-up, and TOSC2 too unless EXCLK is set. With EXCLK, PINx
/// still reads TOSC1: DIEOV is EXCLK. The extract of the tables has lost the
/// bar over EXCLK in TOSC2's "AS2 • EXCLK", which the clock on TOSC1 alone
/// needs. DS40002061B section 9.10: on a chip whose TOSC1 and TOSC2 are XTAL1
/// and XTAL2 they are the timer's only while the chip runs from its internal
/// RC oscillator.
fn tosc_pins(
    device: &Device,
    clock_pins: &[Pin],
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<Tosc> {
    let tosc = device.models.iter().find_map(|planned| match &planned.model {
        Model::Timer8 { tosc, .. } => *tosc,
        _ => None,
    })?;
    if tosc.iter().any(|pin| clock_pins.contains(pin)) {
        return Some(Tosc::Clock);
    }
    let crystal = sim.net_add("TOSC CRYSTAL");
    let external = sim.net_add("TOSC EXCLK");
    let net = |pin: Pin| pins[&pin.port].net(pin.bit);
    let ground = sim.rails(sim.component()).expect("a chip is built on its rails").gnd;
    let nets = oscillator::Pins { input: net(tosc[0]), output: net(tosc[1]), ground };
    let [tosc1, tosc2] = tosc;
    let detach = |enabled, reads| Takeover::Detached { enabled, pull_up: false, reads };
    let port = pins.get_mut(&tosc1.port).expect("a pin is on a port");
    port.take_over(tosc1.bit, detach(crystal, false));
    port.take_over(tosc1.bit, detach(external, true));
    let port = pins.get_mut(&tosc2.port).expect("a pin is on a port");
    port.take_over(tosc2.bit, detach(crystal, false));
    let taken = [crystal, external];
    let [crystal, external] = taken.map(|net| sim.driver_add(net, INTERNAL));
    Some(Tosc::Free { pins: tosc, nets, crystal, external, taken, clocked: None })
}

/// The driver with which the ADC takes the pin of AREF from its port, if they
/// share it. The pin has no pull-up then and is no output, but PINx reads it
/// (DS40002269A table 10-6).
fn aref_pin(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<DriverId> {
    let pin = device.models.iter().find_map(|planned| match planned.model {
        Model::Adc { aref, .. } => aref,
        _ => None,
    })?;
    let enabled = sim.net_add("AREF TAKEN");
    let port = pins.get_mut(&pin.port).expect("a pin is on a port");
    port.take_over(pin.bit, Takeover::Detached { enabled, pull_up: false, reads: true });
    Some(sim.driver_add(enabled, INTERNAL))
}

/// The driver with which the analog comparator has the pin of ACO as an output,
/// if it has one (doc42505D table 14-9).
fn aco_pin(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<DriverId> {
    let pin = device.models.iter().find_map(|planned| match planned.model {
        Model::Adc { aco, .. } => aco,
        _ => None,
    })?;
    let net = sim.net_add("ACO OUTPUT");
    let port = pins.get_mut(&pin.port).expect("a pin is on a port");
    port.take_over(pin.bit, Takeover::Output(net));
    Some(sim.driver_add(net, INTERNAL))
}

/// The external memory interface's wires, if the chip has one, and the
/// port pins it takes over.
///
/// DS40002211A tables 13-4 to 13-23: SRE makes AD7:0 the interface's, to
/// drive or let go, and A15:8, ALE, RD and WR outputs that it drives. XMM
/// gives high address lines back to the port, which the interface does by
/// letting their nets go.
fn xmem_pins(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Option<xmem::Wires> {
    let Model::Xmem { ad, a, ale, rd, wr, .. } =
        &device.models.iter().find(|planned| matches!(planned.model, Model::Xmem { .. }))?.model
    else {
        unreachable!("found above");
    };
    let net = |sim: &mut Builder, name: &str| {
        let net = sim.net_add(format!("XMEM_{name}"));
        (net, sim.driver_add(net, INTERNAL))
    };
    let (sre, enabled) = net(sim, "SRE");
    let mut output = |sim: &mut Builder, pin: &Pin, name: &str| {
        let (net, driver) = net(sim, name);
        let port = pins.get_mut(&pin.port).expect("a pin is on a port");
        port.take_over(pin.bit, Takeover::Output(net));
        driver
    };
    let a = std::array::from_fn(|bit| output(sim, &a[bit], &format!("A{}", bit + 8)));
    let [ale, rd, wr] =
        [(ale, "ALE"), (rd, "RD"), (wr, "WR")].map(|(pin, name)| output(sim, pin, name));
    let mut ad_drivers = Vec::new();
    let mut ad_in = Vec::new();
    let mut keepers = Vec::new();
    for (bit, pin) in ad.iter().enumerate() {
        let (value, driver) = net(sim, &format!("AD{bit}"));
        let port = pins.get_mut(&pin.port).expect("a pin is on a port");
        port.take_over(pin.bit, Takeover::Bus { enabled: sre, value });
        ad_drivers.push(driver);
        ad_in.push(port.input(pin.bit));
        // The bus keeper is on the pin itself, as it keeps whatever drove
        // it last: section 9.4.2.
        keepers.push(sim.driver_add(port.net(pin.bit), ELECTRICAL));
    }
    let (settled, settle) = net(sim, "SETTLED");
    let eight = "AD0 to AD7";
    Some(xmem::Wires {
        settled,
        settle,
        enabled,
        ad: ad_drivers.try_into().expect(eight),
        ad_in: ad_in.try_into().expect(eight),
        keepers: keepers.try_into().expect(eight),
        a,
        ale,
        rd,
        wr,
    })
}

/// The bits of PORTCR that are a port's, each with the driver of its net, which
/// is high while it is set, if the chip has it.
fn portcr_nets(
    device: &Device,
    sim: &mut Builder,
    pins: &mut BTreeMap<char, Pins>,
) -> Vec<(u8, DriverId)> {
    let bits = device.models.iter().find_map(|planned| match &planned.model {
        Model::Portcr { bits } => Some(&bits[..]),
        _ => None,
    });
    const PLANNED: &str = "the port was planned";
    let mut wire = |&(bit, control): &(u8, PortControl)| {
        let net = match control {
            PortControl::PullUpDisable(letter) => {
                let net = sim.net_add(format!("PUD{letter}"));
                pins.get_mut(&letter).expect(PLANNED).pull_ups_disable_by(net);
                net
            }
            PortControl::BreakBeforeMake(letter) => {
                let net = sim.net_add(format!("BBM{letter}"));
                pins.get_mut(&letter).expect(PLANNED).break_before_make_by(net);
                net
            }
            // See `disabled_by_didr`.
            PortControl::InputDisable(_) => return None,
        };
        Some((bit, sim.driver_add(net, INTERNAL)))
    };
    bits.unwrap_or_default().iter().filter_map(&mut wire).collect()
}

/// What the models are wired to besides their registers, and the fuse that
/// one takes.
struct Wiring<'a> {
    /// The inputs of each port's pins, where the chip has them.
    pin_inputs: BTreeMap<char, [Option<InputId>; 8]>,
    /// The inputs of XTAL1 and XTAL2 as a pin change interrupt has them, where
    /// they are port pins that carry the clock the chip runs from.
    clock: [Option<InputId>; 2],
    /// See [`clocked_pins`].
    clocked: [Option<Clocked>; 2],
    /// See [`usart_pins`].
    usarts: BTreeMap<&'a str, (usart::Wires, Option<usart::Wires>)>,
    /// See [`lin_pins`].
    lin: Option<lin::Wires>,
    /// See [`timer_outputs`].
    timer_outputs: BTreeMap<&'a str, Vec<Option<DriverId>>>,
    /// The USB controller's pads, if the chip has one.
    usb: Option<(usb::Pads, usb::bus::Wires)>,
    /// The driver of the net that is high while PUD is set.
    pud: DriverId,
    /// See [`vlm_wires`].
    vlm: Option<vlm::Wires>,
    /// See [`portcr_nets`].
    portcr: Vec<(u8, DriverId)>,
    /// The driver of the net that is high while the brown-out detector is off
    /// in sleep, if the fuses enable the detector.
    bod_off: Option<DriverId>,
    /// Whether the fuses have it off in every sleep mode but idle.
    is_bod_off_in_sleep: bool,
    /// The calibration byte of the RC oscillator, that OSCCAL resets to.
    calibration: Option<u8>,
    /// The driver of JTAG_ENABLED, if the JTAG interface is enabled.
    jtag_enabled: Option<DriverId>,
    /// See [`xmem_pins`].
    xmem: Option<xmem::Wires>,
    /// See [`spi_pins`].
    /// Those of the output compare pin multiplexer.
    tocpm: Option<tocpm::Wires>,
    spi: Option<(spi::Wires, Option<spi::Wires>)>,
    /// See [`twi_pins`].
    twi: Option<TwiWires>,
    /// See [`usi_pins`].
    usi: Option<UsiPins>,
    /// Whether the WDTON fuse is programmed.
    wdton: bool,
    /// The frequency of the watchdog oscillator.
    watchdog_hz: u64,
    /// The delay of a reset, in cycles of the clock source and then of the
    /// watchdog oscillator.
    reset_delay: (u64, u64),
    /// The chip's supply.
    rails: Rails,
    /// tSPM, how long a page erase or write by SPM takes, where the chip
    /// has a model of self-programming.
    spm_time: Option<Time>,
    /// How long the EEPROM takes in each programming mode, where the chip has
    /// one.
    eeprom_times: Option<eeprom::Times>,
    /// See [`Config::eeprom_least_voltage`].
    eeprom_least_voltage: Option<f64>,
    /// The nets the ADC converts and its references, where the chip has a
    /// model of the ADC.
    adc: Option<(adc::Wires, adc::References)>,
    /// The inputs that DIDR1 disables.
    didr1: didr::Bits,
    /// The inputs that PORTCR's bits disable.
    portcr_disables: didr::Bits,
    /// See [`Triggers`], where the chip has a model of the ADC.
    triggers: Triggers,
    /// The comparator's nets and its inputs, if it is not part of
    /// the ADC, and its bandgap reference and propagation delay.
    comparator: Option<((comparator::Wires, Vec<NetId>), comparator::Parameters)>,
    /// See [`comparator_captures`].
    captures: [Option<Capture>; 2],
    /// See [`tosc_pins`].
    tosc: Option<Tosc>,
}

/// Timer/Counter2's oscillator pins, TOSC1 and TOSC2, before their inputs.
enum Tosc {
    /// The pins, and the drivers of the nets that detach them from the port.
    /// `clocked` is the net that is high while a source of the chip's clock has
    /// TOSC1, on a chip where it can.
    Free {
        pins: [Pin; 2],
        nets: oscillator::Pins,
        crystal: DriverId,
        external: DriverId,
        /// The nets that are high while the timer has the pins, as those that
        /// `crystal` and `external` drive.
        taken: [NetId; 2],
        clocked: Option<NetId>,
    },
    /// They are XTAL1 and XTAL2, which the chip's clock uses.
    Clock,
}

impl Wiring<'_> {
    /// The input of a port pin.
    fn input(&self, pin: &Pin) -> InputId {
        self.pin_inputs[&pin.port][usize::from(pin.bit)].expect("a model reads a pin the chip has")
    }

    /// What an edge detector of a timer looks at: `pin`, or the comparator.
    fn edge_source(&self, pin: &Pin) -> edge_detector::Source {
        let capture = self.captures[0].expect("a chip with such a timer has a comparator");
        edge_detector::Source { pin: self.input(pin), aco: capture.aco, acic: capture.acic }
    }
}

/// The inputs that the models read the port pins with. `clock_pins` and `reset`
/// are those that are not their port's, and RESET comes with its own input.
fn pin_inputs(
    device: &Device,
    ports: &BTreeMap<char, Pins>,
    names: &BTreeMap<String, NetId>,
    clock_pins: &[Pin],
    reset: Option<(Pin, InputId)>,
    sim: &mut Builder,
) -> BTreeMap<char, [Option<InputId>; 8]> {
    let input = |port: &Pins, bit: u8| port.has_pin(bit).then(|| port.input(bit));
    let mut inputs: BTreeMap<char, [Option<InputId>; 8]> = ports
        .iter()
        .map(|(&letter, port)| (letter, std::array::from_fn(|bit| input(port, bit as u8))))
        .collect();
    let mut set = |pin: &Pin, input| {
        let port = inputs.get_mut(&pin.port).expect("a pin is on a port");
        port[usize::from(pin.bit)] = Some(input);
    };
    // DS40002061B table 14-3 has PCINT6 and PCINT7 on the pins of XTAL1 and
    // XTAL2 whatever they are used as. No logic level is on those of a crystal,
    // so using one there is a fault.
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    for pin in clock_pins {
        let (net, now) = (names[&port_pin_name(pin)], sim.now());
        set(pin, sim.nets_mut().input_add(net, rails, device.thresholds.clone(), now));
    }
    // A port pin that is RESET is not the port's, but its other functions, such
    // as PCINT14 on the ATmega328P, read it as RESET.
    if let Some((pin, input)) = reset {
        set(&pin, input);
    }
    inputs
}

/// Give `id` the data-space addresses `addresses`.
/// The models that some instructions reach other than through their registers,
/// of those the device has.
#[derive(Default)]
struct Reached {
    /// The external memory interface.
    xmem: Option<PeripheralId>,
    watchdog: Option<PeripheralId>,
    /// Self-programming, with the words of the Read-While-Write section.
    spm: Option<(PeripheralId, u32)>,
    /// The RAM interface, with the address of RAMDR.
    ram: Option<(PeripheralId, u16)>,
}

/// Add the device's models and give them their addresses.
fn models_add(
    peripherals: &mut Peripherals,
    map: &mut AddressMap,
    device: &Device,
    wiring: &Wiring,
    clock: fuses::SystemClock,
    fused: Fused,
) -> Reached {
    let mut reached = Reached::default();
    let mut owners: BTreeMap<u16, Vec<PeripheralId>> = BTreeMap::new();
    for planned in &device.models {
        let id = model_add(peripherals, planned, device, wiring, clock, fused);
        for &address in &planned.addresses {
            owners.entry(address).or_default().push(id);
        }
        if let Model::Wdt { .. } = planned.model {
            reached.watchdog = Some(id);
        }
        if let Model::Xmem { external, .. } = planned.model {
            map.claim(external.into(), 0xFFFF, id);
            reached.xmem = Some(id);
        }
        if let Model::Spm { flash, .. } = planned.model {
            reached.spm = Some((id, flash.sections.rww_words()));
        }
        if let Model::RamInterface { ramdr, .. } = planned.model {
            reached.ram = Some((id, ramdr));
        }
    }
    for (address, owners) in owners {
        match owners[..] {
            [owner] => map.claim(address.into(), address.into(), owner),
            _ => map.claim_shared(address.into(), &owners),
        }
    }
    reached
}

/// The name of the USB controller's side of its bus.
const USB_BUS: &str = "USB BUS";

/// Whether the peripheral of `model` runs from clkI/O. DS40002061B section
/// 9.1.2: it "is used by the majority of the I/O modules, like
/// Timer/Counters, SPI, and USART". The others stay on the chip's clock: the
/// ports and the external interrupts see their pins in sleep, and the TWI,
/// which stops its clock itself, its address, and the watchdog counts on.
/// Self-programming is timed by the calibrated RC oscillator, and halts the
/// core. The ADC has clkADC, which runs in ADC noise reduction mode (section
/// 9.1.5).
fn on_io_clock(model: &Model) -> bool {
    match model {
        Model::Timer8 { .. }
        | Model::Timer8Or16 { .. }
        | Model::Timer16 { .. }
        | Model::Timer10 { .. }
        | Model::FastTimer { .. }
        | Model::Usart { .. }
        | Model::Lin { .. }
        | Model::Spi { .. } => true,
        Model::Usb { .. }
        | Model::Twi { .. }
        | Model::TwiSlave { .. }
        | Model::Usi { .. }
        | Model::Wdt { .. }
        | Model::Vlm { .. }
        | Model::Spm { .. }
        | Model::System { .. }
        | Model::Gpior { .. }
        | Model::Gtccr { .. }
        | Model::Portcr { .. }
        | Model::Ccp { .. }
        | Model::RamInterface { .. }
        | Model::Remap { .. }
        | Model::Tocpm { .. }
        | Model::Exint { .. }
        | Model::Eeprom { .. }
        | Model::Ac { .. }
        | Model::Adc { .. }
        | Model::Xmem { .. } => false,
    }
}

/// Has the chip run from the crystal or the external clock that is on its board
/// as it starts.
struct FromBoard {
    selected: Selected,
    xtal: oscillator::Pins,
    /// What reads XTAL1 as the input of a clock.
    xtal1: Option<InputId>,
    /// The system registers.
    system: PeripheralId,
    /// The reset logic.
    reset: PeripheralId,
    /// The prescaler's CLKPS bits after reset.
    clkps: u8,
}

impl FromBoard {
    /// Look for the clock, as the chip starts, and tell the peripherals.
    fn start(&self, cx: &mut StartCx) -> Result<BoardClock, ComponentFault> {
        let found = match self.selected {
            Selected::Crystal(oscillator) => {
                self.crystal(oscillator, cx).map(|(hz, start_up)| (hz, None, start_up))
            }
            Selected::External { max_hz } => {
                self.external(max_hz, cx).map(|(clock, hz)| (hz, Some(clock), Time::ZERO))
            }
            Selected::Internal(_) => unreachable!("an internal oscillator is not on the board"),
        };
        let (source_hz, external, start_up) = found.map_err(|fault| {
            let peripheral = cx.io.peripherals.name(self.system).to_owned();
            ComponentFault::Peripheral { peripheral, fault }
        })?;
        let peripherals = &mut cx.io.peripherals;
        let system = peripherals.typed_mut::<System>(self.system);
        system.run_from(source_hz, external, start_up);
        let reset = peripherals.typed_mut::<Async<reset::Logic>>(self.reset);
        let net = external.map(|_| self.xtal.input);
        reset.rebuild(|logic| logic.run_from(source_hz, net));
        let hz = fuses::SystemClock { source: source_hz.into(), clkps: self.clkps }.rate().hz;
        Ok(BoardClock { hz, phase: external.map(Square::from) })
    }

    /// The frequency of the crystal, and how long it takes to oscillate, if
    /// it gives that.
    fn crystal(
        &self,
        oscillator: fuses::CrystalOscillator,
        cx: &mut StartCx,
    ) -> Result<(u64, Time), PeripheralFault> {
        let circuit = oscillator.find(cx.nets, self.xtal)?;
        for finding in oscillator.check_load(&circuit, self.xtal, cx.time) {
            cx.report(finding);
        }
        let start_up = circuit.crystal.start_up.unwrap_or(Time::ZERO);
        Ok((circuit.crystal.frequency.as_hz(), start_up))
    }

    /// The clock on XTAL1 and its frequency. The chip waits for one.
    fn external(&self, max_hz: u64, cx: &mut StartCx) -> Result<(Square, u64), PeripheralFault> {
        let input = self.xtal1.expect("the fuses take XTAL1 from its port");
        cx.look_again(self.xtal.input);
        let Some(found) = xtal1::find(cx.nets, input, max_hz, cx.time)? else {
            cx.wait_for_clock(self.xtal.input, xtal1::XTAL1);
            return Err(PeripheralFault::Undefined {
                what: "running from an external clock (CKSEL) without one on XTAL1",
            });
        };
        found.finding.into_iter().for_each(|finding| cx.report(finding));
        Ok((found.clock, found.hz))
    }
}

/// The chip of `peripherals`, with those that run from clkI/O in a clock
/// domain for it, or in one under it that a power reduction register stops.
/// `chip` puts it on its clock, whose prescaler starts at `clkps`.
/// `ulp_erratum` is the pin with that erratum.
fn clocked(
    device: &Device,
    peripherals: Peripherals,
    map: AddressMap,
    clkps: u8,
    ulp_erratum: Option<ulp_erratum::Pin>,
    chip: impl FnOnce(Io) -> Chip,
) -> Chip {
    let mut chip = chip(Io::new(peripherals, map));
    let io_clock = chip.domain_add(DomainId::CHIP, true);
    let usb = chip.io.peripherals.find(USB_BUS).map(|bus| {
        let clock = chip.oscillator_add(usb::bus::CLOCK_HZ, false);
        chip.place(bus, clock);
        usb::bus::Link::new(clock)
    });
    let mut gates = Vec::new();
    let mut timer2_clock = None;
    let mut twi_clock = None;
    for Planned { name, addresses, model } in &device.models {
        let gated = device.power.gated.iter().find(|gated| gated.name == *name);
        let mut domain = None;
        if matches!(model, Model::Timer8 { kind, .. } if kind.is_asynchronous()) {
            // It gates its clock itself, for PRR too.
            let own = chip.domain_add(DomainId::CHIP, true);
            let id = chip.io.peripherals.find(name).expect("the models were added");
            chip.place(id, own);
            timer2_clock = Some(own);
        } else if let Model::Twi { .. } = model {
            // It stops its clock itself in sleep, as only a master's stops.
            let own = chip.domain_add(DomainId::CHIP, true);
            let id = chip.io.peripherals.find(name).expect("the models were added");
            chip.place(id, own);
            twi_clock = Some(own);
        } else if let Model::Usart { start: Some(_), .. } = model {
            // It gates its clock itself, as start frame detection has it run in
            // sleep.
            let own = chip.domain_add(DomainId::CHIP, true);
            let id = chip.io.peripherals.find(name).expect("the models were added");
            chip.place(id, own);
        } else if on_io_clock(model) {
            domain = gated.map(|_| chip.domain_add(io_clock, true));
            let id = chip.io.peripherals.find(name).expect("the models were added");
            chip.place(id, domain.unwrap_or(io_clock));
        }
        if let Some(&Gated { bit, .. }) = gated {
            gates.push(Gate { bit, register: addresses[0], domain });
        }
    }
    let system = chip.io.peripherals.find("SYSTEM").expect("the chip has its system registers");
    let power = Reduction::new(device.power.bits(), gates).with_boost(device.power.boost);
    chip.io.peripherals.typed_mut::<System>(system).power_reduce(power);
    let dpram = device.models.iter().find_map(|planned| match planned.model {
        Model::Usb { dpram, .. } => Some(dpram),
        _ => None,
    });
    let shared = Shared {
        clkps,
        io_clock: Some(io_clock),
        timer2_clock,
        twi_clock,
        usb: usb.unwrap_or_default(),
        usb_endpoints: dpram.map(usb::endpoints::Endpoints::new).unwrap_or_default(),
        ulp_erratum,
        ..Shared::default()
    };
    chip.with_shared(SharedState::new(shared))
}

/// Add the model `planned` of `device`, as `wiring` wires it.
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn model_add(
    peripherals: &mut Peripherals,
    planned: &Planned,
    device: &Device,
    wiring: &Wiring,
    clock: fuses::SystemClock,
    fused: Fused,
) -> PeripheralId {
    let name = &planned.name[..];
    match &planned.model {
        Model::Timer8 { layout, vectors, kind, t, sharing, .. } => {
            let tn = t.as_ref().map(|pin| wiring.input(pin));
            let outputs = <[_; 2]>::try_from(&wiring.timer_outputs[name][..]).expect("two outputs");
            let triggers = wiring.triggers.of_timer(name, false);
            let matches = wiring.usi.filter(|_| name == "TC0").map(|usi| usi.matches);
            let oscillator = match wiring.tosc {
                _ if !kind.is_asynchronous() => timer8::OscillatorPins::Absent,
                None => timer8::OscillatorPins::Absent,
                Some(Tosc::Clock) => timer8::OscillatorPins::Clock,
                Some(Tosc::Free { pins, nets, crystal, external, clocked, .. }) => {
                    let tosc1 = wiring.input(&pins[0]);
                    timer8::OscillatorPins::Free(timer8::Oscillator {
                        nets,
                        tosc1,
                        crystal,
                        external,
                        clocked,
                        inaccurate: device.errata.watch_crystal,
                    })
                }
            };
            let timer = timer8::placed(
                layout.clone(),
                *vectors,
                *kind,
                timer8::Wires { tn, outputs, triggers, matches, sharing: sharing.clone() },
                oscillator,
            );
            peripherals.push(name, timer)
        }
        Model::Timer16 { layout, vectors, channels, icp, t, alternative, .. } => {
            let outputs = &wiring.timer_outputs[name];
            let (first, others) = outputs.split_at(3);
            let pins = timer16::Pins {
                icp: wiring.input(icp),
                tn: t.as_ref().map(|pin| wiring.input(pin)),
                outputs: first.try_into().expect("three outputs"),
            };
            let sets = alternative.as_ref().map(|Timer16Pins { icp, t, .. }| {
                let (icp, tn) = (wiring.input(icp), Some(wiring.input(t)));
                [pins, timer16::Pins { icp, tn, outputs: [others[0], others[1], None] }]
            });
            let triggers = wiring.triggers.of_timer(name, false);
            let comparator = match name {
                "TC0" | "TC1" => wiring.captures[0],
                "TC2" => wiring.captures[1],
                _ => None,
            };
            let comparator = comparator.and_then(|Capture { acic, aco, .. }| {
                Some(timer16::Comparator { acic: acic?, aco })
            });
            let timer = timer16::Timer16::placed(layout.clone(), *vectors, *channels, pins)
                .with_sets(sets)
                .with_triggers(triggers)
                .with_comparator(comparator);
            peripherals.push(name, timer16::placed(timer))
        }
        Model::Timer8Or16 { kind, layout, vectors, icp, t } => {
            let wires = timer8_16::Wires {
                tn: t.as_ref().map(|pin| wiring.input(pin)),
                capture: wiring.edge_source(icp),
                triggers: wiring.triggers.of_timer(name, false),
                matches: wiring.usi.filter(|_| name == "TC0").map(|usi| usi.matches),
            };
            peripherals.push(name, timer8_16::placed(*kind, layout.clone(), *vectors, wires))
        }
        Model::Timer10 { layout, vectors, protection, .. } => {
            let outputs = <[_; 6]>::try_from(&wiring.timer_outputs[name][..]).expect("six outputs");
            let triggers = wiring.triggers.of_timer(name, true);
            let kind = match protection {
                Some((vector, pin)) => timer10::Kind::Attiny261(timer10::Protection {
                    vector: *vector,
                    source: wiring.edge_source(pin),
                }),
                None => timer10::Kind::Atmega16u4,
            };
            let timer = timer10::placed(kind, layout.clone(), *vectors, outputs, triggers);
            peripherals.push(name, timer)
        }
        Model::FastTimer { layout, vectors, .. } => {
            let outputs =
                <[_; 4]>::try_from(&wiring.timer_outputs[name][..]).expect("four outputs");
            peripherals.push(name, fast_timer::placed(layout.clone(), *vectors, outputs))
        }
        Model::Usb { kind, layout, vectors, .. } => {
            let (pads, _) = wiring.usb.expect("the USB controller is wired");
            let usb = usb::placed(*kind, layout.clone(), *vectors, pads);
            peripherals.push(name, usb)
        }
        Model::Spi { layout, vector, .. } => {
            let wires = wiring.spi.expect("the SPI is wired");
            peripherals.push(name, spi::placed(wires, layout.clone(), *vector))
        }
        Model::Twi { layout, vector, wake_aborts, high_speed, .. } => {
            let Some(TwiWires::Twi(wires)) = wiring.twi else { panic!("the TWI is wired") };
            let short_setup = device.errata.twi_setup;
            let (layout, vector) = (layout.clone(), *vector);
            let twi = twi::placed(wires, layout, vector, *wake_aborts, *high_speed, short_setup);
            peripherals.push(name, twi)
        }
        Model::TwiSlave { layout, vector, has_twhnm, .. } => {
            let Some(TwiWires::Slave(wires)) = wiring.twi else { panic!("the TWI is wired") };
            peripherals.push(name, twi_slave::placed(wires, layout.clone(), *vector, *has_twhnm))
        }
        Model::Usi { layout, vectors, .. } => {
            let [wires, others] = wiring.usi.expect("the USI is wired").sets;
            let wires = wires.expect("the USI has pins");
            peripherals.push(name, usi::placed(wires, others, layout.clone(), *vectors))
        }
        Model::Wdt { layout, kind, vector } => {
            let (hz, always_on) = (wiring.watchdog_hz, wiring.wdton);
            let trigger = wiring.triggers.of_flag("WDIF");
            let wdt = wdt::placed(layout.clone(), *kind, *vector, hz, always_on, trigger);
            peripherals.push(name, wdt)
        }
        Model::Vlm { vector } => {
            let wires = wiring.vlm.expect("the monitor is wired");
            peripherals.push(name, vlm::placed(*vector, wires))
        }
        Model::Usart { layout, vectors, start, bit_access, .. } => {
            let wires = wiring.usarts[name];
            let usart = usart::placed(wires, layout.clone(), *vectors, *start, *bit_access);
            peripherals.push(name, usart)
        }
        Model::Lin { layout, vectors, .. } => {
            let wires = wiring.lin.expect("made with the ports");
            peripherals.push(name, lin::placed(wires, layout.clone(), *vectors))
        }
        Model::System { layout, clock_switch, clkcr, clkcsr, pll, fast_pll, control, exint } => {
            let modes = device.sleep_modes.iter().map(|&(mode, _)| mode).collect();
            let start_up = fuses::start_up(&fused.clocks, fused.cksel, fused.sut);
            let system = System::placed(clock, layout.clone())
                .with_sleep(modes, start_up, wiring.watchdog_hz)
                .with_reset_delay(wiring.reset_delay)
                .with_control(*control, *exint)
                .with_bod_off(wiring.bod_off)
                .with_bod_off_in_sleep(wiring.is_bod_off_in_sleep)
                .with_pud(wiring.pud)
                .with_calibration(wiring.calibration)
                .with_rc(RcOscillator::new(&fused, device.osccal_bits));
            let clocked = wiring.clocked.map(|pin| pin.map(|pin| (pin.driver, pin.at_reset)));
            let system = system.with_clocked(clocked);
            let system = if *clock_switch { system.with_clock_switch(fused) } else { system };
            let system = match clkcr {
                Some(kind) => system.with_clkcr(*kind, fused),
                None => system,
            };
            let system =
                if *clkcsr { system.with_clkcsr(fused, wiring.watchdog_hz.into()) } else { system };
            let system = match pll {
                Some(kind) => system.with_pll(*kind),
                None => system,
            };
            let system = if *fast_pll {
                let source = match fused.clocks.sources[usize::from(fused.cksel)] {
                    fuses::Source::Pll => CpuSource::Pll,
                    fuses::Source::Rc => CpuSource::Rc,
                    _ => CpuSource::Other,
                };
                system.with_fast_pll(FastPll::new(fused.rc, source, clock.clkps), wiring.rails)
            } else {
                system
            };
            let enabled = wiring.jtag_enabled;
            let system = match device.jtag {
                Some(_) => system.with_jtd(Jtd { enabled }),
                None => system,
            };
            peripherals.push(name, system)
        }
        Model::Gpior { layout } => peripherals.push(name, Gpior::placed(layout.clone())),
        Model::Gtccr { bits, timers, has_remap } => {
            peripherals.push(name, Gtccr::new(*bits, timers.clone(), *has_remap))
        }
        Model::Ccp { has_spm } => peripherals.push(name, Ccp { has_spm: *has_spm }),
        Model::Remap { bits } => peripherals.push(name, Remap::new(bits.clone())),
        Model::Tocpm { layout, .. } => {
            let wires = wiring.tocpm.clone().expect("the multiplexer is wired");
            peripherals.push(name, tocpm::placed(layout.clone(), wires))
        }
        Model::Portcr { .. } => {
            peripherals.push(name, Portcr::new(wiring.portcr.clone(), wiring.portcr_disables))
        }
        Model::RamInterface { ramar, .. } => peripherals.push(name, RamInterface::new(*ramar)),
        Model::Spm { layout, flash } => {
            let duration = wiring.spm_time.expect("the chip has tSPM");
            peripherals.push(name, spm::placed(layout.clone(), *flash, duration))
        }
        Model::Xmem { layout, external, .. } => {
            let wires = wiring.xmem.expect("the interface is wired");
            peripherals.push(name, xmem::placed(wires, layout.clone(), *external))
        }
        Model::Eeprom { layout, vector, size, eear_bits } => {
            let times = wiring.eeprom_times.expect("the chip has the EEPROM's times");
            let eeprom = Eeprom::new(*size, layout.clone(), *vector, times);
            let eeprom = eeprom.with_eear_bits(*eear_bits);
            let eeprom = match wiring.eeprom_least_voltage {
                Some(volts) => eeprom.with_least_voltage(wiring.rails, volts),
                None => eeprom,
            };
            peripherals.push(name, eeprom::placed(eeprom))
        }
        Model::Ac { layout, vector, .. } => {
            let ((wires, inputs), parameters) =
                wiring.comparator.clone().expect("the comparator is wired");
            let capture = wiring.captures[0].map(|capture| capture.drivers);
            let ac = comparator::placed(
                layout.clone(),
                *vector,
                wires,
                &inputs,
                wiring.didr1,
                parameters,
                capture,
            );
            peripherals.push(name, ac)
        }
        Model::Adc { layout, vector, kind, comparator, second, .. } => {
            let (wires, references) = wiring.adc.clone().expect("the ADC is wired");
            let vectors = (*comparator, *second);
            let adc = adc::placed(
                *kind,
                layout.clone(),
                *vector,
                vectors,
                wires,
                references,
                device.errata.multiplexer,
            );
            peripherals.push(name, adc)
        }
        Model::Exint { layout, vectors, int, pcint, synchronous, bits, .. } => {
            let int = int.map(|pin| pin.as_ref().map(|pin| wiring.input(pin)));
            let clocked = wiring.clocked.map(|pin| pin.map(|pin| pin.net));
            let mut pins = exint::Pins {
                int,
                pcint: [[None; 8]; exint::GROUPS],
                clock: wiring.clock,
                clocked,
            };
            for (place, pin) in pcint {
                pins.pcint[*place as usize / 8][*place as usize % 8] = Some(wiring.input(pin));
            }
            let [intf0, pcif0] = ["INTF0", "PCIF"].map(|flag| wiring.triggers.of_flag(flag));
            let triggers = exint::Triggers { intf0, pcif0 };
            let exint =
                exint::placed(pins, layout.clone(), *vectors, *synchronous, *bits, triggers);
            peripherals.push(name, exint)
        }
    }
}

impl<S: InstructionSet> Core for AvrCpu<S> {
    type Memory = Memory;
    type Config = Config;

    fn supplies(config: &Config) -> Vec<chip::SupplyPin> {
        config.device.supplies.clone()
    }

    /// Every mode but idle and ADC noise reduction, which leaves the ADC its
    /// clock.
    fn stops_clock(mode: u32) -> bool {
        Mode::of(mode).is_some_and(Mode::stops_main_clock)
    }

    /// A chip as its device describes it, clocked as its fuses select. Each
    /// port pin is on the board's net that the wiring gives for it, or else
    /// on a net of its own, named like `PB5`. A port pin that carries RESET
    /// is the RESET pin unless RSTDISBL is programmed (DS40002061B section
    /// 14.3.2): not the port's, which reads 0 in its bits. A RESET pin of its
    /// own is named `RESET`, as on the ATmega32U4.
    ///
    /// The port pins that carry XTAL1 and XTAL2 are not the port's either
    /// while the fuses select the crystal oscillator. DS40002061B section
    /// 14.3.1: "If PB7 is used as a clock pin, DDB7, PORTB7 and PINB7 will all
    /// read 0." Atmel-7799E does not say what PC0, which is XTAL2 on the
    /// ATmega16U2, reads as. The model has it read 0 too. Pins of their own are
    /// named `XTAL1` and `XTAL2`.
    #[expect(clippy::too_many_lines, reason = "builds the chip in one pass, each step once")]
    fn build(
        sim: &mut Builder,
        config: Config,
        wiring: chip::Wiring,
    ) -> Result<Machine<Self>, BuildError> {
        let refused = |why| BuildError::Config { chip: config.device.part.clone(), why };
        let instructions = config.device.instructions();
        if !Self::runs(config.device) {
            let runs = S::NAMES.join(" and ");
            return Err(refused(format!("it runs {instructions}, and this core {runs}")));
        }
        let Clocking { rc, watchdog_hz, selected, clock, delay } =
            config.clocking(sim).map_err(refused)?;
        let (pad_drivers, reset_electrical) =
            config.pad_drivers(sim, sim.component()).map_err(refused)?;
        let power_on = !config.skip_start_up;
        let reset_vector = config.reset_vector();
        let spm_time = config.spm_time(sim).map_err(refused)?;
        let eeprom_times = config.eeprom_times(sim).map_err(refused)?;
        let eeprom_least_voltage = config.eeprom_least_voltage(sim).map_err(refused)?;
        let shortest_reset = config.time("tRST", sim).map_err(refused)?;
        let brown_out = config.brown_out(sim).map_err(refused)?;
        let vlm_levels = config.vlm_levels(sim).map_err(refused)?;
        let is_bod_off_in_sleep = config.bod_modes().map_err(refused)? == [true, false];
        let vpot = ["VPOT(falling)", "VPOT(rising)"].map(|symbol| config.reference(symbol, sim));
        let [vpot_falling, vpot_rising] = vpot.map(|volts| volts.map_err(refused));
        let adc_references = config.adc_references(sim).map_err(refused)?;
        let comparator = config.comparator_parameters(sim).map_err(refused)?;
        let rstdisbl = fuses::programmed(config.device, &config.fuses, "RSTDISBL");
        let reset_pin = config.device.reset_pin.filter(|_| !rstdisbl);
        let Config { device, fuses, calibration, unique_id, .. } = config;
        let mut peripherals = Peripherals::new();
        let mut map = AddressMap::new();

        // The port pins that carry a clock, and RESET.
        let xtal = [Some(device.xtal1), device.xtal2].into_iter();
        let cksel = fuses::cksel(device, &fuses);
        let used = device.clocks.sources[usize::from(cksel)].pins();
        let has_switch = device.changes_clock();
        // Where the source can change, the port has them in between.
        let clock_pins = xtal.zip(used).filter(|&(_, used)| used && !has_switch);
        let clock_pins = clock_pins.filter_map(|(pin, _)| pin?.on_port());
        let clock_pins: Vec<Pin> = clock_pins.collect();
        let taken = [clock_pins.clone(), Vec::from_iter(reset_pin.and_then(SignalPin::on_port))];
        let ChipPins { ports: mut pins, names, reset: reset_net, xtal, xtal1, usb: usb_pads } =
            chip_pins(
                device,
                reset_pin,
                &taken.concat(),
                has_switch,
                wiring.pads,
                &pad_drivers,
                sim,
            )?;
        let switched = clocked_pins(device, used, sim, &mut pins);
        let mut fused = Fused {
            cksel,
            sut: fuses::sut(device, &fuses),
            source: clock.source,
            rc,
            ulp: fuses::ulp(device, &fuses, watchdog_hz),
            watchdog: watchdog_hz.into(),
            clocks: device.clocks,
            external: None,
            xtal1,
            xtal,
            crystal_start: Time::ZERO,
            timer: [None; 2],
        };

        let mut output_nets = OutputNets::new();
        // Where the timers' outputs go through a multiplexer, they come before
        // the USART's, and those before the SPI's (doc8495H tables 10-4 and
        // 10-6). On the ATtiny828 the USART's come before the timers' (doc8371A
        // table 26). A USART comes before the USI, whose DO shares a pin with
        // TXD1 on the ATtiny1634 (doc8303H table 10-8). The last to take a pin
        // over has it. Where a chip has the USI and the SPI, the SPI comes
        // before it (DS40002167A tables 9-4 and 9-5).
        let after_usart = device.models.iter().find_map(|planned| match planned.model {
            Model::Tocpm { after_usart, .. } => Some(after_usart),
            _ => None,
        });
        let has_usi = device.models.iter().any(|p| matches!(p.model, Model::Usi { .. }));
        let mut spi = None;
        if after_usart.is_some() && !has_usi {
            spi = spi_pins(device, sim, &mut pins);
        }
        let mut timers = None;
        if after_usart == Some(true) {
            timers = Some(timer_outputs(device, sim, &mut pins, &mut output_nets));
        }
        let usarts = (!has_usi).then(|| usart_pins(device, sim, &mut pins, &mut output_nets));
        let (timer_outputs, tocpm) =
            timers.unwrap_or_else(|| timer_outputs(device, sim, &mut pins, &mut output_nets));
        let jtag = jtag_pins(device, &fuses, sim, &mut pins);
        let pull_ups_disabled = sim.net_add("PUD");
        pins.values_mut().for_each(|port| port.pull_ups_disable_by(pull_ups_disabled));
        let portcr = portcr_nets(device, sim, &mut pins);
        let brown_out = brown_out.map(|levels| (levels, sim.net_add("BOD OFF")));
        let xmem = xmem_pins(device, sim, &mut pins);
        let mut tosc = tosc_pins(device, &clock_pins, sim, &mut pins);
        if let (Some(Tosc::Free { pins: [tosc1, _], taken, clocked: by, .. }), true) =
            (&mut tosc, has_switch)
        {
            assert_eq!(device.xtal1.on_port(), Some(*tosc1), "the timer runs from XTAL1");
            *by = switched[0].map(|pin| pin.net);
            fused.timer = taken.map(Some);
        }
        if after_usart.is_none() && !has_usi {
            spi = spi_pins(device, sim, &mut pins);
        }
        let twi = twi_pins(device, sim, &mut pins);
        let usi = usi_pins(device, sim, &mut pins);
        if has_usi {
            spi = spi_pins(device, sim, &mut pins);
        }
        let usarts = usarts.unwrap_or_else(|| usart_pins(device, sim, &mut pins, &mut output_nets));
        let lin = lin_pins(device, sim, &mut pins);
        let captures = comparator_captures(device, sim);
        let taken = [aref_pin(device, sim, &mut pins), aco_pin(device, sim, &mut pins)];

        let reset_input = reset_net.map(|(_, input)| input);
        let reset_on_port = reset_pin.and_then(SignalPin::on_port).zip(reset_input);
        let pin_inputs = pin_inputs(device, &pins, &names, &clock_pins, reset_on_port, sim);
        for planned in &device.ports {
            let port = pins.remove(&planned.letter).expect("made above");
            let port = gpio::port(port, planned.pinx, planned.pue);
            let id = peripherals.push(&planned.name[..], port);
            map.claim(planned.pinx.into(), u32::from(planned.pinx) + 2, id);
            if let Some(pue) = planned.pue {
                map.claim(pue.into(), pue.into(), id);
            }
        }

        let from_xtal1 = matches!(selected, Selected::External { .. });
        let clock_inputs = [0, 1].map(|index| {
            let pin =
                clock_pins.get(index).copied().or(switched[index].map(|clocked| clocked.pin))?;
            pin_inputs[&pin.port][usize::from(pin.bit)]
        });
        let didr = disabled_by_didr(device).map(|pins| {
            pins.map(|pin| pin.and_then(|pin| pin_inputs[&pin.port][usize::from(pin.bit)]))
        });
        let [didr0, didr1, didr2, didr3, portcr_disables] = didr;
        let didrn = [didr0, didr1, didr2, didr3];
        let adc = adc_references.map(|references| {
            let aref = device.supplies.iter().find(|supply| supply.name == "AREF");
            let aref = aref.and_then(|supply| wiring.supplies.get(&supply.pin).copied());
            let (wires, triggers) = adc_wires(device, &names, didrn, captures, aref, taken, sim);
            ((wires, references), triggers)
        });
        let (adc, triggers) = adc.unzip();
        let triggers = triggers.unwrap_or_default();
        let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
        let (vlm, monitored) = vlm_levels.map(|levels| vlm_wires(levels, sim)).unzip();
        let wiring = Wiring {
            rails,
            pin_inputs,
            clock: clock_inputs,
            clocked: switched,
            usarts,
            lin,
            timer_outputs,
            tocpm,
            usb: usb_pads,
            jtag_enabled: jtag.map(|(_, driver, ..)| driver),
            pud: sim.driver_add(pull_ups_disabled, INTERNAL),
            vlm,
            portcr,
            bod_off: brown_out.map(|(_, off)| sim.driver_add(off, INTERNAL)),
            is_bod_off_in_sleep,
            calibration,
            xmem,
            spi,
            twi,
            usi,
            wdton: fuses::programmed(device, &fuses, "WDTON"),
            watchdog_hz,
            reset_delay: (delay.ck, delay.time_out),
            spm_time,
            eeprom_times,
            eeprom_least_voltage,
            adc,
            didr1,
            portcr_disables,
            triggers,
            comparator: comparator
                .map(|parameters| (comparator_wires(device, &names, sim), parameters)),
            captures,
            tosc,
        };
        let reached = models_add(&mut peripherals, &mut map, device, &wiring, clock, fused);

        // Atmel-7766J section 27.5.3: HWB chooses the boot loader only while
        // HWBE is programmed.
        let hwb = device.hwb.filter(|_| fuses::programmed(device, &fuses, "HWBE")).map(|pin| {
            reset::Hwb { input: wiring.input(&pin), boot: fuses::boot_reset(device, &fuses) }
        });
        let brown_out = brown_out.map(|(levels, off)| reset::Detector::new(sim, levels, off));
        let mut supply = reset::PowerOn::new(sim, vpot_falling?, vpot_rising?);
        if let Some(monitored) = monitored {
            supply = supply.with_monitor(sim, monitored);
        }
        let logic =
            reset::logic(reset_input, shortest_reset, delay, power_on, hwb, supply, brown_out);
        let reset = peripherals.push("RESET", logic);
        let pull_up = reset_net.map(|(net, _)| sim.driver_add(net, reset_electrical));
        if let Some(input) = xtal1.filter(|_| from_xtal1 || has_switch) {
            peripherals.push("XTAL1", xtal1::watch(input, device.clocks.external_max_hz));
        }
        if let Some((_, wires)) = wiring.usb {
            peripherals.push(USB_BUS, usb::bus::placed(wires));
        }
        if let Some((enabled, _, tck, tms)) = jtag {
            peripherals.push("JTAG", jtag::controller(enabled, tck, tms));
        }

        let system = peripherals.find("SYSTEM").expect("the chip has its system registers");
        let is_clock = device.clocks.sources[usize::from(fused.cksel)] == fuses::Source::Ulp;
        let ulp_erratum = device.needs_ulp.map(|(pin, by)| ulp_erratum::Pin {
            net: names[&port_pin_name(&pin)],
            by,
            is_clock,
            watchdog: false,
        });
        let chip =
            clocked(device, peripherals, map, clock.clkps, ulp_erratum, |io| match selected {
                Selected::Internal(_) => Chip::new(io, clock.rate()),
                _ => {
                    let board =
                        FromBoard { selected, xtal, xtal1, system, reset, clkps: clock.clkps };
                    Chip::clocked_by_board(io, move |cx| board.start(cx))
                }
            });
        let config = core_config(device, reset_vector);
        let mut memory = Memory::new(device, fuses);
        memory.calibration = calibration;
        memory.unique_id = unique_id;
        memory.xmem = reached.xmem;
        memory.watchdog = reached.watchdog;
        memory.system = Some(system);
        memory.ram_interface = reached.ram;
        memory.spm = reached.spm.map(|(id, rww_words)| SelfProgramming {
            id,
            boot: fuses::boot_reset(device, &memory.fuses),
            enabled: fuses::find(device, "SELFPRGEN").is_none()
                || fuses::value(device, &memory.fuses, "SELFPRGEN") == 0,
            rww_words,
            closed: false,
        });
        // Figure 11-1: the RESET pin's pull-up, which no reset changes.
        if let Some(driver) = pull_up {
            sim.drive(driver, Drive::PullUp);
        }
        if let Some((_, driver, ..)) = jtag {
            sim.drive(driver, Drive::High);
        }
        for pin in switched.into_iter().flatten() {
            sim.drive(pin.driver, if pin.at_reset { Drive::High } else { Drive::Low });
        }
        Ok(Machine::new(
            &device.part[..],
            AvrCpu::new(config),
            memory,
            chip,
            packaged(device, names),
        ))
    }

    fn now(&self) -> u64 {
        self.cycles
    }

    fn reset(&mut self, _: &mut Memory) {
        AvrCpu::reset(self);
    }

    fn power_on(&mut self, _: &mut Memory) {
        AvrCpu::power_on(self);
    }

    /// A word address, as the boot loader reset is.
    fn start_from(&mut self, address: u32) {
        AvrCpu::start_from(self, address);
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        // The AVR's vectors are below 64.
        let lines = lines.low();
        // Where the vectors are matters only to an interrupt.
        let (lines, vectors_in_boot) =
            if lines == 0 { (0, false) } else { self.not_held(lines, mem, chip)? };
        if let Some(asleep) = self.asleep
            && let Some(step) = self.sleep_on(asleep, lines, chip)?
        {
            return Ok(step);
        }
        let io = &chip.io;
        let entry = if lines != 0 && self.can_interrupt() {
            let vector = lines.trailing_zeros();
            Some(Entry { vector, address: mem.vector_address(vector, vectors_in_boot)? })
        } else if self.sleeping {
            return Ok(Step::Idle(1));
        } else {
            None
        };
        let before = self.snapshot();
        let (pc, sp, start) = (self.pc, self.sp, self.cycles);
        let mut bus = InstructionBus {
            mem,
            io,
            start,
            asked: &[],
            answers: &[],
            waited: &[],
            made: 0,
            external: External::default(),
            halted: 0,
            delays_fetch: false,
            slept: None,
        };
        let result = self.perform(entry, &mut bus);
        if result.is_err() {
            return self.performed(result, Replay::new(before, entry));
        }

        // An instruction that jumps to itself changes nothing, so its
        // repetitions can be skipped, as long as the skipping stops at a
        // point where the instruction would have ended anyway.
        if entry.is_none() && self.pc == pc && self.sp == sp && !self.sleeping {
            return Ok(Step::Idle(self.cycles - start));
        }
        Ok(Step::Running)
    }

    /// Do the instruction, or interrupt entry, that waits again, from the
    /// start. One that waited never jumps to itself unchanged, so it is
    /// never idle.
    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        if let Some(Asleep::Waking(_)) = self.asleep {
            answer?;
            self.asleep = Some(Asleep::Woken);
            return Ok(Step::Running);
        }
        let io = &chip.io;
        let mut replay = self.waiting.take().expect("the core waits for the chip");
        // The chip has moved the core on by as long as the answer took.
        let moved_on = self.cycles;
        self.restore(replay.before);
        let waited = moved_on - self.cycles;
        replay.answer(answer?, waited);
        let mut bus = InstructionBus {
            mem,
            io,
            start: self.cycles,
            asked: &replay.asked,
            answers: &replay.answers[..replay.answered],
            waited: &replay.waited[..replay.answered],
            made: 0,
            external: External::default(),
            halted: 0,
            delays_fetch: false,
            slept: None,
        };
        let result = self.perform(replay.entry, &mut bus);
        self.performed(result, replay)
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        self.woken_by(lines.low())
    }

    /// The end of the start-up time as the chip wakes.
    fn next_event(&self) -> Option<u64> {
        match self.asleep {
            Some(Asleep::Waking(at)) => Some(at),
            _ => None,
        }
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cycles = cycle;
    }
}
