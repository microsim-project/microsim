//! The RP2040, built from its description files in `chips/rp2040`.
//!
//! The files cite their source, the RP2040 datasheet. Most of them are a
//! draft from Raspberry Pi's SVD that nobody has compared with the
//! datasheet yet: [`Chip::unchecked`] lists what is.
//!
//! # The boot ROM
//!
//! The chip starts in its boot ROM, which finds the firmware in the flash
//! chip on the board. The ROM's image is not part of Microsim, as parts
//! of it may only be used on an RP2040. Whoever builds the chip supplies
//! it: 16 kB, as read from address 0 of a chip, or built from Raspberry
//! Pi's `pico-bootrom-rp2040`.
//!
//! # What is modelled
//!
//! Both cores, the memories, and of the peripherals what the boot ROM's
//! first instructions touch: the SIO, the cause of the last reset,
//! the reset controller, the pad controls, the watchdog's scratch
//! registers, the testbench manager's platform, the power-on state
//! machine's reset of the SIO and of core 1, the ring oscillator's range and
//! divider, the start of the crystal oscillator, the PLLs, the clock
//! generators, the watchdog's tick generator, the timer, and the clocks' wake
//! enables and the NMI masks, both only as they are after reset. The pins
//! of the user bank, [`GPIOS`], and of the QSPI bank, [`PINS`], have their
//! pulls, and the SIO drives and reads them. A low level on [`RUN`] resets
//! the chip and holds it in reset. TESTEN and the debug pins, SWCLK and SWD,
//! have their pulls, and another level there is a fault. The pins read by
//! their voltage, by the thresholds that VOLTAGE_SELECT of their bank selects.
//! Below an IOVDD of 2.5 V the default ones are not valid, and only a level at
//! a rail is known until firmware selects those for 1.8 V. The UARTs send
//! and receive characters of 8 bits on the pins of the user bank that have
//! them as their function. Of the other functions of those pins none has
//! a model. With the XIP function the pins of the QSPI bank are the
//! SSI's, which reads a flash chip on the board in standard SPI, as the
//! boot ROM does to load the second stage of the boot loader, and on four
//! data lines. Once the second stage has set the SSI up, the flash is
//! memory in the XIP address window, behind the XIP cache, and the chip
//! runs the code there. The USB controller is a full-speed device on the pins
//! of [`USB`]. The ADC converts the voltages of GPIO26 to GPIO29 and of the
//! temperature sensor.
//!
//! Core 1 runs from reset too. The boot ROM has it sleep until core 0 launches
//! it through the FIFOs of the SIO (section 2.8.2). [`Mcu::core`] gives it by
//! its number, and `cpu` is core 0.
//!
//! The cores and the DMA wait for each other at the ports of the bus fabric,
//! such as a bank of the SRAM, as an access "may have to wait longer due to
//! contention from other system bus masters" (section 2.3.1). Who is next is as
//! measured on an RP2040 B1: see [`microsim_core::chip::crossbar`]. What the
//! model leaves out: accesses of two masters in the same cycle read and write
//! in the order of the cores and not of the arbiter, and a core that waits for
//! the flash chip is in nobody's way.
//!
//! The other registers are on the bus without a model: touching one stops
//! the run with a fault that names the register, at its plain address or
//! at one of the aliases for atomic access of the datasheet's section
//! 2.1.2.
//!
//! Registers "ignore the width" of an access (section 2.1.4): a narrow
//! read picks its bytes out of the whole register, and a narrow write
//! writes all of it.
//!
//! SysTick has no reference clock here, so it counts the core clock
//! whatever its CLKSOURCE says. On the chip the reference is a 1 µs tick
//! from the watchdog (section 2.4.5.1.1).

use std::ops::RangeInclusive;
use std::sync::OnceLock;

use microsim_arm::mcu::{Builder, Describe};
pub use microsim_arm::mcu::{Mcu, Standalone};
use microsim_core::chip::crossbar::Ports;
use microsim_core::chip::{
    BuildError, DomainId, NoSuchPad, SecondCore, SupplyPin, Wiring, oscillator,
};
pub use microsim_core::param::Param;
use microsim_core::param::{Parameter, Params};
use microsim_core::part::SetupError;
use microsim_core::peripheral::PeripheralId;
use microsim_core::peripheral::task::Async;
pub use microsim_core::sim::Stop;
use microsim_core::sim::net::{Electrical, NetId};
use microsim_core::sim::{self, Measured};
use microsim_desc::{Chip, Core, Error, Revision, param_set};

use crate::adc::{self, Adc};
use crate::brown_out::{self, Detector};
use crate::bus::{Block, Bus, Modelled, Names, Unmodelled, check};
use crate::busctrl::{self, Busctrl};
use crate::chip_reset::{self, ChipReset};
use crate::clocks::gates::{self, Gated, To};
use crate::clocks::{self, Clocks};
use crate::dma::{self, Dma};
use crate::dreq::{Dreq, Source};
use crate::fixed::{self, FIXED};
use crate::i2c::{self, I2c};
use crate::io_bank::IoBank;
use crate::pads_bank0::{self, PadsBank0};
use crate::pads_qspi::{self, PadsQspi};
use crate::pio::{self, Pio};
use crate::pll::{self, Pll};
use crate::psm::{self, Psm};
use crate::pwm::{self, Pwm};
use crate::regulator::supply_net;
use crate::resets::{self, Resets};
use crate::rosc::{self, Rosc};
use crate::rtc::{self, Rtc};
use crate::sio::{self, Sio};
use crate::spi::{self, Spi};
use crate::ssi::{self, Ssi};
use crate::syscfg::{self, Syscfg};
use crate::sysinfo::{self, Sysinfo};
use crate::tbman::{self, Tbman};
use crate::timer::{self, Timer};
use crate::uart::{self, Uart};
use crate::usb::{self, Controller, Usb};
use crate::watchdog::{self, Watchdog};
use crate::xip::Xip;
use crate::xip_ctrl::{self, XipCtrl};
use crate::xosc::{self, Xosc};
use crate::{BLOCK, Common, Outputs, Shared, io_bank0, io_qspi, pad, reset, voltage_select};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The family file.
const FAMILY: &str = include_str!("../chips/rp2040/family.toml");

/// Every kind of peripheral on the chip, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/rp2040/adc.toml")),
    ("busctrl", include_str!("../chips/rp2040/busctrl.toml")),
    ("clocks", include_str!("../chips/rp2040/clocks.toml")),
    ("dma", include_str!("../chips/rp2040/dma.toml")),
    ("i2c", include_str!("../chips/rp2040/i2c.toml")),
    ("io_bank0", include_str!("../chips/rp2040/io_bank0.toml")),
    ("io_qspi", include_str!("../chips/rp2040/io_qspi.toml")),
    ("pads_bank0", include_str!("../chips/rp2040/pads_bank0.toml")),
    ("pads_qspi", include_str!("../chips/rp2040/pads_qspi.toml")),
    ("pio", include_str!("../chips/rp2040/pio.toml")),
    ("pll", include_str!("../chips/rp2040/pll.toml")),
    ("psm", include_str!("../chips/rp2040/psm.toml")),
    ("pwm", include_str!("../chips/rp2040/pwm.toml")),
    ("resets", include_str!("../chips/rp2040/resets.toml")),
    ("rosc", include_str!("../chips/rp2040/rosc.toml")),
    ("rtc", include_str!("../chips/rp2040/rtc.toml")),
    ("sio", include_str!("../chips/rp2040/sio.toml")),
    ("spi", include_str!("../chips/rp2040/spi.toml")),
    ("syscfg", include_str!("../chips/rp2040/syscfg.toml")),
    ("sysinfo", include_str!("../chips/rp2040/sysinfo.toml")),
    ("tbman", include_str!("../chips/rp2040/tbman.toml")),
    ("timer", include_str!("../chips/rp2040/timer.toml")),
    ("uart", include_str!("../chips/rp2040/uart.toml")),
    ("usbctrl_regs", include_str!("../chips/rp2040/usbctrl_regs.toml")),
    ("vreg_and_chip_reset", include_str!("../chips/rp2040/vreg_and_chip_reset.toml")),
    ("watchdog", include_str!("../chips/rp2040/watchdog.toml")),
    ("xip_ctrl", include_str!("../chips/rp2040/xip_ctrl.toml")),
    ("xip_ssi", include_str!("../chips/rp2040/xip_ssi.toml")),
    ("xosc", include_str!("../chips/rp2040/xosc.toml")),
];

const CHIP: &str = include_str!("../chips/rp2040/rp2040.toml");

/// The RP2040, as its description files give it.
pub(crate) fn description() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, CHIP)
}

/// Whether a kind of peripheral has the aliases for atomic access
/// (section 2.1.2): its block again at 0x1000, 0x2000 and 0x3000, where a
/// write is an XOR, a bitmask set and a bitmask clear. All have them but
/// the SIO, which "does not support atomic accesses at the bus level".
fn has_atomic_aliases(kind: &str) -> bool {
    kind != "sio"
}

/// The part that [`device`] is: the RP2040 has one, in one package.
pub const PART: &str = "RP2040";

/// A part of the RP2040, which is `"RP2040"`.
pub fn part(name: &str) -> Result<Chip, Error> {
    let chip = description()?;
    if chip.part(name).is_none() {
        let message = format!("{} has no part {name}", chip.name);
        return Err(Error { file: "the chip file".into(), message });
    }
    Ok(chip)
}

/// The RP2040 as [`PART`].
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

/// The pins of the QSPI bank, by the names of the datasheet's section
/// 2.19.1.
///
/// The model has a pin for each, for each of [`GPIOS`], for [`RUN`], for
/// TESTEN, SWCLK and SWD, which have to stay at the level of their pull, for
/// each of [`USB`] and for each of [`CRYSTAL`].
pub const PINS: [&str; 6] = pad::QSPI;

/// The pins of the user bank, GPIO0 to GPIO29.
pub const GPIOS: [&str; 30] = {
    let mut gpios = [""; 30];
    let mut gpio = 0;
    while gpio < gpios.len() {
        gpios[gpio] = pad::GPIOS[gpio];
        gpio += 1;
    }
    gpios
};

/// The external reset (datasheet section 2.12.5).
pub const RUN: &str = pad::RUN;

/// The USB pins, which the USB controller drives as a full-speed device.
pub const USB: [&str; 2] = ["USB_DP", "USB_DM"];

/// The pins of the crystal oscillator, its input and its output. Firmware that
/// uses it needs a crystal between them, or a clock on XIN and nothing on XOUT.
pub const CRYSTAL: [&str; 2] = ["XIN", "XOUT"];

/// Every pin of the model, by name.
fn pins() -> impl Iterator<Item = &'static str> {
    let fixed = FIXED.map(|pin| pin.name);
    PINS.into_iter().chain(GPIOS).chain([RUN]).chain(fixed).chain(USB).chain(CRYSTAL)
}

/// The crystals that the crystal oscillator takes: "1 MHz to 15 MHz
/// crystals" (datasheet section 2.16.1).
pub const CRYSTAL_HZ: RangeInclusive<u64> = xosc::RP2040_CRYSTAL_HZ;

/// What an RP2040 is built from: its description, the image of its boot ROM,
/// and the values of its parameters.
///
/// The chip comes out of reset as it is built, with [`Mcu::builder`] or
/// [`Standalone::new`]: its boot ROM is its first code.
#[derive(Clone)]
pub struct Config {
    pub device: &'static Chip,
    rom: Vec<u8>,
    params: Params,
    temperature: Option<Measured<f64>>,
    /// The silicon revision, if it is not that of the boot ROM.
    revision: Option<&'static Revision>,
    /// Core 1 stays in reset until the power-on state machine lets it out of
    /// one, for tests with a ROM of their own that is for core 0 only.
    core_1_held: bool,
}

/// Where the interrupt lines start that core 1 has for itself: IO_BANK0's, as
/// its interrupt has other pins for each core. They come after the chip's 26
/// interrupts and the 32 lines a core has at most.
pub(crate) const CORE_1_LINES: u32 = 40;

impl Config {
    /// The part `device` with `rom` as its boot ROM, and its parameters as the
    /// simulation chooses them.
    pub fn new(device: &'static Chip, rom: &[u8]) -> Config {
        Config {
            device,
            rom: rom.to_vec(),
            params: Params::default(),
            temperature: None,
            revision: None,
            core_1_held: false,
        }
    }

    /// The same chip with core 1 in reset.
    #[cfg(all(test, feature = "rp2040"))]
    pub(crate) fn core_1_held(self) -> Config {
        Config { core_1_held: true, ..self }
    }

    /// The same chip with `rom` as its boot ROM.
    pub(crate) fn with_rom(self, rom: &[u8]) -> Config {
        Config { rom: rom.to_vec(), ..self }
    }

    /// Build the chip as its silicon revision `name`: `"B0"`, `"B1"` or `"B2"`.
    /// SYSINFO's CHIP_ID and the errata are then that revision's.
    ///
    /// Without it, the chip is of the revision that its boot ROM is of, as each
    /// has another version of Raspberry Pi's. With a ROM of your own it is a
    /// B2. Building the chip with another revision's boot ROM fails.
    pub fn revision(mut self, name: &str) -> Result<Config, SetupError> {
        self.revision = Some(crate::revision(self.device, name)?);
        Ok(self)
    }

    /// REVISION of the chip's CHIP_ID, "1 for B0/B1, 2 for B2"
    /// (`rp2040_chip_version` of the Pico SDK 2.3.1), or why the boot ROM is
    /// not the chip's.
    fn chip_version(&self) -> Result<u32, String> {
        // Table 164: "'M', 'u', 0x01" at 0x10, and the version at 0x13.
        let revision = crate::revision_built(self.device, self.revision, &self.rom, 1)?;
        Ok(if revision.name == "B2" { 2 } else { 1 })
    }

    /// The temperature of the chip's die in °C, which its temperature sensor
    /// measures.
    ///
    /// It is one value for the whole run, or a [`Quantity`](sim::Quantity) that
    /// changes. Without it, converting the sensor is a fault.
    pub fn temperature(mut self, celsius: impl Into<Measured<f64>>) -> Config {
        self.temperature = Some(celsius.into());
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as `"RPU"`,
    /// or `"RPU(GPIO4)"` for one pin's, to one of the datasheet's values or to
    /// a value of its own within the datasheet's limits. See
    /// [`microsim_core::param`].
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`Config::param`] does, but to a value
    /// outside the datasheet's limits too, as of a chip out of its
    /// specification.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, true)
    }

    /// Choose which of its datasheet's values each parameter takes that is
    /// not set by itself, in place of the simulation's choice.
    pub fn params(mut self, param: Param) -> Config {
        self.params.all(param);
        self
    }

    fn param_set(
        mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<Config, SetupError> {
        let chip = self.device;
        let params = &mut self.params;
        param_set(&chip.name, &chip.parameters, &pulled(), params, symbol, value, force)?;
        Ok(self)
    }
}

/// The names of the pins that have pulls.
fn pulled() -> Vec<String> {
    let fixed = FIXED.map(|pin| pin.name);
    PINS.into_iter().chain(GPIOS).chain([RUN]).chain(fixed).map(Into::into).collect()
}

fn error<T>(why: impl Into<String>) -> Result<T, BuildError> {
    Err(BuildError::Config { chip: "RP2040".into(), why: why.into() })
}

/// The rules of the bus for one peripheral. See [`Bus`].
struct Rules {
    names: Names,
    reset: Option<u32>,
    gate: gates::Mask,
    /// The numbers of the peripheral's interrupts, in the order of its
    /// description.
    interrupts: Vec<u32>,
}

/// The model of a kind of peripheral.
struct Model {
    /// The registers the model implements, which the description has to
    /// have checked.
    registers: &'static [Modelled],
    /// Add a peripheral of the kind, called `name`, at the addresses
    /// `first..=last`.
    add: fn(&mut Context, &str, (u32, u32), Rules),
}

/// What the models are added to.
struct Context<'a, 'b> {
    builder: Builder,
    sim: &'a mut sim::Builder<'b>,
    /// The nets of the SSI's outputs for the pins of the QSPI bank, in
    /// the order of [`pad::QSPI`].
    xip: [NetId; 6],
    /// The transmit data and DREQs of UART0 and UART1.
    uart: [uart::Outputs; 2],
    /// The nets of their receive data.
    uart_rx: [NetId; 2],
    /// The outputs of PIO0 and PIO1 to the pads.
    pio: [pio::Outputs<{ GPIOS.len() }>; 2],
    /// The PWM's outputs to the pads.
    pwm: pwm::Outputs<{ pwm::RP2040_SLICES }>,
    /// The SPIs' outputs to the pads.
    spi: [spi::Outputs; 2],
    /// The I2Cs' SCL and SDA.
    i2c: [i2c::Outputs; 2],
    /// The clock outputs to the pads.
    clocks: [clocks::outputs::Wire; 4],
    /// The DREQs of PIO0 and PIO1, those of the TX FIFOs and then those of
    /// the RX FIFOs, which pace the DMA.
    dreqs: [[Dreq; 8]; 2],
    /// The start and size of the XIP address window, and of the XIP cache
    /// as SRAM.
    windows: [(u32, u32); 2],
    /// The voltage regulator's output.
    regulator: chip_reset::Output,
    /// The brown-out detector.
    detector: Detector,
    /// REVISION of CHIP_ID, by which the errata differ.
    chip_version: u32,
    /// The peripherals that `clk_peri` clocks, and which each is.
    on_clk_peri: Vec<(To, PeripheralId)>,
    /// The peripherals that stand still without `clk_sys`, with the gate
    /// and the address of each.
    on_clk_sys: Vec<(gates::Mask, PeripheralId, u32)>,
    /// The nets of [`USB`].
    usb: [NetId; 2],
    /// The start and the size of the USB controller's DPSRAM.
    dpsram: (u32, u32),
    /// The peripheral that `clk_usb` clocks, once it is added.
    on_clk_usb: Option<PeripheralId>,
    /// The ADC's supply, its DREQ and the temperature that its sensor measures.
    adc: (adc::Supply, Dreq, Option<Measured<f64>>),
    /// The peripheral that `clk_adc` clocks, once it is added.
    on_clk_adc: Option<PeripheralId>,
    /// The peripherals that RESETS can reset: the bit of each, as a mask, and
    /// its address.
    resettable: Vec<(u32, u32)>,
    /// The address of IO_BANK0.
    io_bank0: u32,
}

/// The registers `B` as they are after reset, on the bus.
fn bus<B: Block + Default>(rules: Rules) -> Bus<B> {
    Bus { block: B::default(), names: rules.names, reset: rules.reset, gate: rules.gate }
}

/// Add a peripheral with the registers `B`.
fn add<B: Block + Default>(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    cx.builder.peripheral(name, range.0, range.1, bus::<B>(rules));
}

/// Add the watchdog.
fn watchdog_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = Watchdog::new(&watchdog::RP2040);
    let watchdog = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, watchdog);
}

/// Add the power-on state machine.
fn psm_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = Bus {
        block: Psm::new(&psm::RP2040),
        names: rules.names,
        reset: rules.reset,
        gate: rules.gate,
    };
    cx.builder.peripheral(name, range.0, range.1, block);
}

/// Add the ring oscillator.
fn rosc_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = Bus {
        block: Rosc::new(&rosc::RP2040, 0),
        names: rules.names,
        reset: rules.reset,
        gate: rules.gate,
    };
    cx.builder.peripheral(name, range.0, range.1, block);
}

/// Add the crystal oscillator.
fn xosc_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = Bus {
        block: Xosc::new(&xosc::RP2040),
        names: rules.names,
        reset: rules.reset,
        gate: rules.gate,
    };
    cx.builder.peripheral(name, range.0, range.1, block);
}

/// Add the clock generators.
fn clocks_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let [interrupt] = rules.interrupts[..] else {
        panic!("the description of the clocks has one interrupt")
    };
    let block = Clocks::new(&clocks::variant::RP2040, interrupt, cx.clocks);
    let block = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, block);
}

/// Add the system information.
fn sysinfo_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = Sysinfo::new(cx.chip_version);
    let block = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, block);
}

/// Add the reset controller.
fn resets_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = Resets::new(std::mem::take(&mut cx.resettable), false);
    let block = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, block);
}

/// The parameters of the power-on reset and the brown-out detector of the chip
/// being built, which `chip` describes, with the chip's `params`.
fn brown_out_limits(
    chip: &Chip,
    params: &Params,
    sim: &sim::Builder,
) -> Result<brown_out::Limits, String> {
    let found = |symbol: &str| {
        let found = chip.parameters.iter().find(|parameter| parameter.symbol == symbol);
        found.ok_or_else(|| format!("its description needs a checked parameter {symbol}"))
    };
    let time = |symbol| found(symbol)?.time_in(params, sim, sim.component());
    Ok(brown_out::Limits {
        power_on: found("DVDDTH.POR")?.voltage_in(params, sim, sim.component())?,
        power_on_assert: time("tPOR.ASSERT")?,
        threshold: found("DVDDTH.BOD")?.ratio_in(params, sim, sim.component())?,
        active: time("tBOD.ACTIVE")?,
        assert: time("tBOD.ASSERT")?,
        enable: time("tBOD.ENABLE")?,
        program: time("tBOD.PROG")?,
    })
}

/// Add the voltage regulator and the chip-level reset.
fn chip_reset_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = ChipReset::new(cx.regulator, cx.detector.clone());
    let block = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, block);
}

/// Add the timer, with an interrupt for each of its four alarms.
fn timer_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let interrupts: [u32; 4] =
        rules.interrupts[..].try_into().expect("the timer's description has four interrupts");
    let (block, gate) = (Timer::new(&timer::RP2040, 0, interrupts), rules.gate);
    let timer = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let id = cx.builder.peripheral(name, range.0, range.1, Async::new(timer, timer::run));
    cx.on_clk_sys.push((gate, id, range.0));
}

/// Add a UART: UART0, or else UART1.
fn uart_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let index = usize::from(name != "UART0");
    let [interrupt] = rules.interrupts[..] else {
        panic!("the UART's description has one interrupt")
    };
    let block = Uart::new(index, interrupt, cx.uart[index], cx.uart_rx[index]);
    let uart = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let id = cx.builder.peripheral(name, range.0, range.1, Async::new(uart, uart::run));
    cx.on_clk_peri.push((To::Uart(index), id));
}

/// Add an SPI: SPI0, or else SPI1.
fn spi_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let index = usize::from(name != "SPI0");
    let [interrupt] = rules.interrupts[..] else {
        panic!("the SPI's description has one interrupt")
    };
    let block = Spi::new(index, interrupt, cx.spi[index]);
    let spi = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let id = cx.builder.peripheral(name, range.0, range.1, Async::new(spi, spi::run));
    cx.on_clk_peri.push((To::Spi(index), id));
}

/// Add the RTC.
fn rtc_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let [interrupt] = rules.interrupts[..] else {
        panic!("the RTC's description has one interrupt")
    };
    let rtc = Bus {
        block: Rtc::new(interrupt),
        names: rules.names,
        reset: rules.reset,
        gate: rules.gate,
    };
    cx.builder.peripheral(name, range.0, range.1, Async::new(rtc, rtc::run));
}

/// Add an I2C: I2C0, or else I2C1.
fn i2c_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let index = usize::from(name != "I2C0");
    let [interrupt] = rules.interrupts[..] else {
        panic!("the I2C's description has one interrupt")
    };
    let block = I2c::new(index, interrupt, cx.i2c[index]);
    let i2c = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let gate = i2c.gate;
    let id = cx.builder.peripheral(name, range.0, range.1, Async::new(i2c, i2c::run));
    cx.on_clk_sys.push((gate, id, range.0));
}

/// Add the function selects of the user bank, which pass the signals
/// between its pins and the UARTs, the PWM and the SPIs, and the pins'
/// interrupts.
fn io_bank0_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let mut drivers =
        |nets: &[NetId]| nets.iter().map(|&net| cx.sim.driver_add(net, INTERNAL)).collect();
    let (rx, b) = (drivers(&cx.uart_rx), drivers(&cx.pwm.inputs));
    let wires = io_bank0::Wires { tx: cx.uart.map(|outputs| outputs.txd.0).into(), rx, b };
    let [interrupt] = rules.interrupts[..] else {
        panic!("the description of IO_BANK0 has one interrupt")
    };
    let block = IoBank::new(&io_bank0::RP2040, [1 << interrupt, 1 << (CORE_1_LINES + interrupt)]);
    let bank = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let bank = Async::new(bank, move |cx| io_bank0::follow(cx, wires.clone())).between_edges();
    cx.builder.peripheral(name, range.0, range.1, bank);
}

/// Add IO_QSPI, whose interrupt has no model.
fn io_qspi_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = IoBank::new(&io_qspi::RP2040, [0; 2]);
    let bank = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, bank);
}

fn pads_bank0_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let pads = Bus {
        block: PadsBank0::rp2040(cx.io_bank0),
        names: rules.names,
        reset: rules.reset,
        gate: rules.gate,
    };
    cx.builder.peripheral(name, range.0, range.1, pads);
}

/// Add the SIO, with the interrupts of its FIFOs for each core.
fn sio_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let fifo = rules.interrupts[..].try_into().expect("the SIO's description has two interrupts");
    let sio = Bus {
        block: Sio::new(&sio::RP2040, sio::Lines { fifo, ..Default::default() }),
        names: rules.names,
        reset: rules.reset,
        gate: rules.gate,
    };
    cx.builder.peripheral(name, range.0, range.1, sio);
}

/// Add a PIO block, PIO0 or else PIO1, with its interrupts IRQ_0 and IRQ_1.
fn pio_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let index = usize::from(name != "PIO0");
    let interrupts =
        rules.interrupts[..].try_into().expect("a PIO block's description has two interrupts");
    let block = Pio::new(
        (["PIO0", "PIO1"][index], pio::Version::V0),
        cx.pio[index],
        cx.dreqs[index],
        interrupts,
    );
    let gate = rules.gate;
    let pio = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let id =
        cx.builder.peripheral(name, range.0, range.1, Async::new(pio::Blocks([pio]), pio::run));
    cx.on_clk_sys.push((gate, id, range.0));
}

/// Add the PWM, with its interrupt IRQ_WRAP.
fn pwm_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let interrupts =
        rules.interrupts[..].try_into().expect("the PWM's description has one interrupt");
    let (block, gate) = (Pwm::<_, 1>::new(interrupts, cx.pwm), rules.gate);
    let pwm = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let id = cx.builder.peripheral(name, range.0, range.1, Async::new(pwm, pwm::run));
    cx.on_clk_sys.push((gate, id, range.0));
}

/// Add the DMA, with its interrupts IRQ_0 and IRQ_1.
fn dma_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let wires = dma::Wires {
        interrupts: rules.interrupts.into(),
        dreqs: dreqs(cx).into(),
        refused: [].into(),
    };
    let block = Dma::new(&dma::RP2040, wires);
    let dma = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, Async::new(dma, dma::run));
}

/// The DREQs in the order of table 120.
fn dreqs(cx: &Context) -> Vec<Source> {
    let mut all = Vec::new();
    for [tx0, tx1, tx2, tx3, rx @ ..] in cx.dreqs {
        all.extend([tx0, tx1, tx2, tx3].map(Source::Tx));
        all.extend(rx.map(Source::Rx));
    }
    all.extend(cx.spi.iter().flat_map(|spi| Source::pair(spi.dreqs)));
    all.extend(cx.uart.iter().flat_map(|uart| Source::pair(uart.dreqs)));
    all.extend(cx.pwm.wraps.map(Source::Pulse));
    all.extend(cx.i2c.iter().flat_map(|i2c| Source::pair(i2c.dreqs)));
    all.push(Source::Rx(cx.adc.1));
    all.extend([
        Source::Unmodelled("a DMA channel paced by DREQ_XIP_STREAM"),
        Source::Unmodelled("a DMA channel paced by DREQ_XIP_SSITX"),
        Source::Unmodelled("a DMA channel paced by DREQ_XIP_SSIRX"),
    ]);
    all
}

/// Add the USB controller, with the window of its DPSRAM.
fn usb_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let [interrupt] = rules.interrupts[..] else {
        panic!("the USB controller's description has one interrupt")
    };
    let variant = if cx.chip_version == 1 { &usb::RP2040_B1 } else { &usb::RP2040_B2 };
    let block = Usb::new(cx.sim, cx.usb, interrupt, variant);
    let usb = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    let (start, size) = cx.dpsram;
    let usb = Async::new(Controller::new(usb, start), usb::run);
    let id = cx.builder.peripheral(name, range.0, range.1, usb);
    cx.builder.claim(id, start, start + (size - 1));
    cx.on_clk_usb = Some(id);
}

/// Add the ADC.
fn adc_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let [interrupt] = rules.interrupts[..] else {
        panic!("the ADC's description has one interrupt")
    };
    let (supply, dreq, temperature) = cx.adc.clone();
    let block = Adc::new(&adc::RP2040, interrupt, supply, temperature, dreq);
    let adc = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.on_clk_adc = Some(cx.builder.peripheral(name, range.0, range.1, Async::new(adc, adc::run)));
}

/// Add a PLL: the system PLL, or else the USB PLL.
fn pll_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let block = Pll::new(usize::from(name != "PLL_SYS"));
    let pll = Bus { block, names: rules.names, reset: rules.reset, gate: rules.gate };
    cx.builder.peripheral(name, range.0, range.1, pll);
}

/// Add the pads of the QSPI bank, which follow the SSI's outputs.
fn pads_qspi_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let xip = cx.xip;
    let pads = Async::new(bus::<PadsQspi>(rules), move |cx| pads_qspi::follow(cx, xip));
    cx.builder.peripheral(name, range.0, range.1, pads);
}

/// Add the SSI, with its outputs for the clock, the slave select and SD0
/// to SD3. The XIP address window and the cache as SRAM are its too.
fn ssi_add(cx: &mut Context, name: &str, range: (u32, u32), rules: Rules) {
    let outputs = cx.xip.map(|net| cx.sim.driver_add(net, INTERNAL));
    let xip = Async::new(Xip::new(bus::<Ssi>(rules)), move |cx| ssi::shift(cx, outputs));
    let id = cx.builder.peripheral(name, range.0, range.1, xip);
    for (start, size) in cx.windows {
        cx.builder.claim(id, start, start + (size - 1));
    }
}

/// The model for a kind of peripheral, if there is one.
fn model(kind: &str) -> Option<Model> {
    let model = |registers, add| Some(Model { registers, add });
    match kind {
        "adc" => model(adc::REGISTERS, adc_add),
        "busctrl" => model(busctrl::REGISTERS, add::<Busctrl>),
        "clocks" => model(clocks::variant::RP2040.registers, clocks_add),
        "dma" => model(dma::RP2040.registers, dma_add),
        "io_bank0" => model(io_bank0::RP2040_REGISTERS, io_bank0_add),
        "io_qspi" => model(io_qspi::RP2040_REGISTERS, io_qspi_add),
        "pads_bank0" => model(pads_bank0::RP2040_REGISTERS, pads_bank0_add),
        "pads_qspi" => model(pads_qspi::RP2040_REGISTERS, pads_qspi_add),
        "pio" => model(pio::REGISTERS, pio_add),
        "pll" => model(pll::REGISTERS, pll_add),
        "pwm" => model(pwm::RP2040_REGISTERS, pwm_add),
        "psm" => model(psm::REGISTERS, psm_add),
        "resets" => model(resets::REGISTERS, resets_add),
        "rosc" => model(rosc::RP2040.registers, rosc_add),
        "sio" => model(sio::RP2040_REGISTERS, sio_add),
        "spi" => model(spi::REGISTERS, spi_add),
        "i2c" => model(i2c::REGISTERS, i2c_add),
        "xosc" => model(xosc::RP2040_REGISTERS, xosc_add),
        "uart" => model(uart::REGISTERS, uart_add),
        "timer" => model(timer::RP2040.registers, timer_add),
        "rtc" => model(rtc::REGISTERS, rtc_add),
        "syscfg" => model(syscfg::REGISTERS, add::<Syscfg>),
        "sysinfo" => model(sysinfo::REGISTERS, sysinfo_add),
        "usbctrl_regs" => model(usb::RP2040_B2.registers, usb_add),
        "tbman" => model(tbman::REGISTERS, add::<Tbman>),
        "vreg_and_chip_reset" => model(chip_reset::REGISTERS, chip_reset_add),
        "watchdog" => model(watchdog::RP2040.registers, watchdog_add),
        "xip_ctrl" => model(xip_ctrl::REGISTERS, add::<XipCtrl>),
        "xip_ssi" => model(ssi::REGISTERS, ssi_add),
        _ => None,
    }
}

impl Describe for Config {
    /// The supply pins of the RP2040's package.
    fn supplies(&self) -> Vec<SupplyPin> {
        let chip = self.device;
        chip.part(PART).map_or_else(Vec::new, |part| chip.supply_pins_of(part))
    }

    #[expect(clippy::too_many_lines, reason = "builds the chip in one pass, each step once")]
    /// The chip, with the pins that `wiring` names, each one that [`PINS`]
    /// tells of, on the board's nets. Fails if it has no such pin.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError> {
        let chip = self.device;
        let Core::Arm(core) = &chip.core else {
            return error("its description does not have an Arm core");
        };
        let memory = |name: &str| -> Result<(u32, u32), BuildError> {
            match chip.memories.iter().find(|memory| memory.name == name) {
                Some(memory) => match memory.size {
                    Some(size) => Ok((memory.start, size)),
                    None => error(format!("its description gives no size for its {name}")),
                },
                None => error(format!("its description has no memory {name}")),
            }
        };
        let (rom_start, rom_size) = memory("rom")?;
        let (sram_start, sram_size) = memory("sram")?;
        if self.rom.len() != rom_size as usize {
            return error(format!(
                "the boot ROM's image has {} bytes, and the ROM {rom_size}",
                self.rom.len()
            ));
        }
        let chip_version = self.chip_version().or_else(error)?;
        let characteristics =
            crate::characteristics(chip, &self.params, &pulled(), sim).or_else(error)?;
        let config = microsim_arm::Config {
            multiply_cycles: core.multiply_cycles,
            io_port: core.io_port,
            wait_states: Some(crate::bus::wait_states),
            irq_count: core.interrupts,
            priority_bits: core.priority_bits,
            vtor: core.vtor,
            cpuid: core.cpuid,
            systick_divider: core.systick.map(|systick| systick.divider),
            systick_calib: core.systick.map_or(0, |systick| systick.calibration),
            stop_on_hard_fault: false,
            // What sleeps with the cores is what the clocks'
            // sleep enables say: see [`crate::clocks::gates`].
            deep_sleep: true,
            // As on an RP2040 B1, where SysTick counts on in both.
            sleeps_alike: true,
            // As on an RP2040 B1, for every source of an interrupt or an event.
            // TODO: "It can take a few cycles to wake from a DEEPSLEEP state"
            // (section 2.4.2.8.4). Check on hardware how many more.
            wake_cycles: 4,
        };
        let rosc_hz = crate::oscillator_hz(chip, &self.params, "fROSC", sim).or_else(error)?;
        let mut builder = Builder::new(&chip.name, config, rosc_hz);
        builder.rom("rom", rom_start, self.rom).memory("sram", sram_start, sram_size, true, 0);
        builder.crossbar(Ports { of: crate::bus::port, waits: crate::bus::wait_states });
        // The two have the same interrupts but IO_BANK0's (section 2.3.2).
        let bank = chip
            .peripheral("IO_BANK0")
            .and_then(|bank| Some((bank.interrupts.first()?, bank.base?)));
        let Some((io_bank0, io_bank0_base)) = bank else {
            return error("its description has no address and interrupt of IO_BANK0");
        };
        builder.second_core(SecondCore {
            own: 1 << io_bank0.number,
            own_from: CORE_1_LINES,
            held: self.core_1_held,
        });
        let xip = pad::QSPI.map(|name| sim.net_add(name.replace("QSPI", "XIP")));
        let windows = [memory("xip")?, memory("xip_cache")?];
        let uart = [0, 1].map(|index| uart::Outputs::new(sim, index));
        let uart_rx = ["UART0_RX", "UART1_RX"].map(|name| sim.net_add(name));
        let pio = [0, 1].map(|block| pio::Outputs::new(sim, block));
        let pwm = pwm::Outputs::new(sim);
        let spi = [0, 1].map(|index| spi::Outputs::new(sim, index, spi::TX_DRIVEN));
        let i2c = [0, 1].map(|index| i2c::Outputs::new(sim, index));
        let clocks = clocks::outputs::wires(sim);
        let dreqs = [0, 1].map(|block| pio::dreqs(sim, block, pio::Version::V0));
        let supplies = chip.part(PART).map_or_else(Vec::new, |part| chip.supply_pins_of(part));
        let regulator = chip_reset::Output::new(sim, &supplies, &wiring.supplies);
        let Some(rails) = wiring.rails else { return error("it is on no rails") };
        let dvdd = supply_net(&supplies, &wiring.supplies, "DVDD").unwrap_or(rails.vcc);
        let limits = brown_out_limits(chip, &self.params, sim).or_else(error)?;
        let detector = Detector::new(sim, dvdd, rails.gnd, limits);
        let power_on = detector.power_on;
        let adc_supply = adc::Supply::new(rails, &supplies, &wiring.supplies);
        let adc_dreq = adc::dreq(sim);
        // The USB controller drives its pins, so it needs their nets first.
        let mut pins = wiring.pads;
        let usb = USB.map(|name| pins.remove(name).unwrap_or_else(|| sim.net_add(name)));
        let dpsram = memory("usb_dpsram")?;
        let resettable = chip.peripherals.iter().filter(|other| model(&other.kind).is_some());
        let resettable = resettable
            .filter_map(|other| resets::RP2040.bit(&other.name).zip(other.base))
            .collect();
        let mut cx = Context {
            builder,
            sim,
            xip,
            uart,
            uart_rx,
            pio,
            pwm,
            spi,
            i2c,
            clocks,
            dreqs,
            windows,
            regulator,
            detector,
            usb,
            dpsram,
            chip_version,
            on_clk_peri: Vec::new(),
            on_clk_sys: Vec::new(),
            on_clk_usb: None,
            adc: (adc_supply, adc_dreq, self.temperature),
            on_clk_adc: None,
            resettable,
            io_bank0: io_bank0_base,
        };
        for peripheral in &chip.peripherals {
            let Some(base) = peripheral.base else {
                return error(format!("{} has no block of registers", peripheral.name));
            };
            let blocks = if has_atomic_aliases(&peripheral.kind) { 4 } else { 1 };
            let last = base + blocks * BLOCK - 1;
            let (name, names) = (&peripheral.name, Names::new(peripheral, base));
            let Some(model) = model(&peripheral.kind) else {
                cx.builder.peripheral(name, base, last, Unmodelled(names));
                continue;
            };
            check(&chip.name, peripheral, base, model.registers)?;
            let reset = resets::RP2040.bit(name);
            let interrupts =
                peripheral.interrupts.iter().map(|interrupt| interrupt.number).collect();
            let gate = gates::RP2040.of_registers(name);
            (model.add)(&mut cx, name, (base, last), Rules { names, reset, gate, interrupts });
        }
        let Context { mut builder, sim, on_clk_peri, on_clk_sys, on_clk_usb, on_clk_adc, .. } = cx;
        // A pin is on the board's net, if the board gives one.
        let mut net = |name| {
            let net = pins.remove(name).unwrap_or_else(|| sim.net_add(name));
            builder.pad(name, net);
            net
        };
        let (nets, gpios, run) = (PINS.map(&mut net), GPIOS.map(&mut net), net(RUN));
        let fixed = FIXED.map(|pin| (pin, net(pin.name)));
        let [input, output] = CRYSTAL.map(&mut net);
        for (name, net) in USB.into_iter().zip(usb) {
            builder.pad(name, net);
        }
        let crystal = oscillator::Pins { input, output, ground: rails.gnd };
        if let Some(pin) = pins.into_keys().next() {
            let pins = self::pins().map(Into::into).collect();
            return Err(BuildError::NoSuchPad(NoSuchPad {
                chip: chip.name.clone(),
                pad: pin,
                pads: pins,
            }));
        }
        let outputs = Outputs { xip, uart, pio, pwm, spi, i2c, clocks };
        reset::add(sim, &mut builder, run, &characteristics, Some(power_on));
        let [_, debug @ ..] =
            fixed.map(|(pin, net)| fixed::add(sim, &mut builder, pin, net, &characteristics));
        voltage_select::add(sim, &mut builder);
        let start = clocks::Start { rosc_hz, lposc_hz: None, sys_ctrl: 0 };
        // The watchdog's tick generator is enabled, with no cycles.
        let tree = clocks::Tree::new(&clocks::variant::RP2040, start);
        let clocks = tree.with_tick(clocks::WATCHDOG_TICK, true, 0);
        let xin = pad::input_add(sim, input, &characteristics.xin_thresholds);
        let voltage_select = voltage_select::Settings::new(sim, Some(debug));
        let crystal = (crystal, xin);
        let timers = timer::RP2040.counters();
        let resets = &resets::RP2040;
        let common = Common { resets, clocks, crystal, voltage_select, timers, run };
        let pads = (nets, gpios);
        let shared = Shared::rp2040(sim, pads, &characteristics, outputs, common);
        // clk_peri is off after reset, and its frequency is its source's.
        builder.shared_with(move |chip| {
            let clk_peri = gates::PERI.map(|_| chip.oscillator_add(rosc_hz, false));
            for (to, id) in on_clk_peri {
                chip.place(id, clk_peri[to.peri()]);
            }
            let gated = on_clk_sys.into_iter().map(|(gate, id, base)| {
                let domain = chip.domain_add(DomainId::CHIP, true);
                chip.place(id, domain);
                Gated { gate, domain, base }
            });
            let gated = gated.collect();
            // These are off until the clock generators run them.
            let clk_usb = chip.oscillator_add(clocks::USB_HZ, false);
            if let Some(id) = on_clk_usb {
                chip.place(id, clk_usb);
            }
            let clk_adc = chip.oscillator_add(clocks::USB_HZ, false);
            if let Some(id) = on_clk_adc {
                chip.place(id, clk_adc);
            }
            Shared { clk_peri, gated, clk_usb, clk_adc, ..shared }
        });
        builder.starts_as_built();
        Ok(builder)
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_core::peripheral::Size;
    use microsim_core::units::Voltage;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use super::*;
    use crate::tests::{config, in_u1, rom};

    /// The interrupts of a peripheral, by number.
    fn interrupts(chip: &Chip, name: &str) -> Vec<u32> {
        let peripheral = chip.peripheral(name).unwrap();
        peripheral.interrupts.iter().map(|interrupt| interrupt.number).collect()
    }

    /// RP2040-datasheet build 4c5ccacb2c2f section 5.1 has one package, a
    /// QFN-56, and appendix C.2 nothing to choose but the size of the reel.
    #[test]
    fn the_rp2040_has_one_part() {
        let names: Vec<&str> = device().parts.iter().map(|part| &part.name[..]).collect();
        assert_eq!(names, [PART]);
        assert!(part(PART).is_ok());
        let error = part("RP2350").unwrap_err();
        assert_eq!(error.message, "RP2040 has no part RP2350");
    }

    /// The ROM is 16 kB at address 0, and the SRAM 264 kB at 0x2000_0000.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f sections 2.6.1 and 2.6.2: "A 16 kB
    /// read-only memory (ROM) is at address 0x00000000" and "264 kB of on-chip
    /// SRAM", "mapped to system addresses starting at 0x20000000".
    #[test]
    fn the_rom_is_16_kb_at_zero_and_the_sram_264_kb_at_0x2000_0000() {
        let chip = device();
        let memory = |name: &str| {
            let memory = chip.memories.iter().find(|memory| memory.name == name).unwrap();
            (memory.start, memory.size, memory.checked)
        };
        assert_eq!(memory("rom"), (0, Some(16 * 1024), true));
        assert_eq!(memory("sram"), (0x2000_0000, Some(264 * 1024), true));
    }

    /// The core is a Cortex-M0+ with 32 interrupts, a single-cycle multiplier
    /// and VTOR.
    ///
    /// Table 105: CPUID has implementer 0x41, variant 0, architecture 0xC, part
    /// number 0xC60 and revision 1. Section 2.4.1.2: "Fast multiplier (MULS
    /// 32×32 single cycle)" and "Vector Table Offset Register (VTOR)". It also
    /// says "26 interrupts", which are those with a source: section 2.3.2 has
    /// an "NVIC" "which has 32 interrupt inputs".
    #[test]
    fn the_core_is_a_cortex_m0_plus_with_32_interrupts_and_a_fast_multiplier() {
        let Core::Arm(core) = &device().core else { panic!("not an ARM core") };
        assert_eq!(core.cpuid, 0x41 << 24 | 0xC << 16 | 0xC60 << 4 | 1);
        assert_eq!(core.interrupts, 32);
        assert_eq!(core.multiply_cycles, 1);
        assert!(core.vtor);
    }

    /// Software can raise the interrupts that have no source, which the Pico
    /// SDK does for its background tasks.
    ///
    /// Section 2.3.2: "IRQs 26 to 31 are tied to zero (never firing). The core
    /// can still be forced to enter the relevant interrupt handler by writing
    /// bits 26 to 31 in the NVIC ISPR register."
    #[test]
    fn software_can_raise_interrupts_26_to_31() {
        const NVIC_ISPR: u32 = 0x200;
        let mut chip = Standalone::new(config(&rom())).unwrap();
        let cycle = chip.cycles();
        chip.cpu.scs.write(NVIC_ISPR, 0xFC00_0000, cycle, 0).unwrap();
        assert!((26..32).all(|irq| chip.cpu.scs.is_pending(16 + irq)));
    }

    /// Each peripheral is at its base in the address map, and there are no
    /// others.
    ///
    /// Section 2.2.2 lists the base address of each peripheral.
    #[test]
    fn the_peripherals_are_at_the_bases_of_the_address_map() {
        let chip = device();
        let bases = [
            ("XIP_CTRL", 0x1400_0000),
            ("XIP_SSI", 0x1800_0000),
            ("SYSINFO", 0x4000_0000),
            ("SYSCFG", 0x4000_4000),
            ("CLOCKS", 0x4000_8000),
            ("RESETS", 0x4000_c000),
            ("PSM", 0x4001_0000),
            ("IO_BANK0", 0x4001_4000),
            ("IO_QSPI", 0x4001_8000),
            ("PADS_BANK0", 0x4001_c000),
            ("PADS_QSPI", 0x4002_0000),
            ("XOSC", 0x4002_4000),
            ("PLL_SYS", 0x4002_8000),
            ("PLL_USB", 0x4002_c000),
            ("BUSCTRL", 0x4003_0000),
            ("UART0", 0x4003_4000),
            ("UART1", 0x4003_8000),
            ("SPI0", 0x4003_c000),
            ("SPI1", 0x4004_0000),
            ("I2C0", 0x4004_4000),
            ("I2C1", 0x4004_8000),
            ("ADC", 0x4004_c000),
            ("PWM", 0x4005_0000),
            ("TIMER", 0x4005_4000),
            ("WATCHDOG", 0x4005_8000),
            ("RTC", 0x4005_c000),
            ("ROSC", 0x4006_0000),
            ("VREG_AND_CHIP_RESET", 0x4006_4000),
            ("TBMAN", 0x4006_c000),
            ("DMA", 0x5000_0000),
            ("USBCTRL_REGS", 0x5011_0000),
            ("PIO0", 0x5020_0000),
            ("PIO1", 0x5030_0000),
            ("SIO", 0xd000_0000),
        ];
        for (name, base) in bases {
            assert_eq!(chip.peripheral(name).unwrap().base, Some(base), "{name}");
        }
        assert_eq!(chip.peripherals.len(), bases.len());
    }

    /// Each of the 26 interrupts belongs to the peripheral of its source.
    ///
    /// Table 81 gives each of the 26 interrupts its source.
    #[test]
    fn each_interrupt_belongs_to_the_peripheral_of_the_interrupt_table() {
        let chip = device();
        let sources = [
            ("TIMER", vec![0, 1, 2, 3]),
            ("PWM", vec![4]),
            ("USBCTRL_REGS", vec![5]),
            ("XIP_CTRL", vec![6]),
            ("PIO0", vec![7, 8]),
            ("PIO1", vec![9, 10]),
            ("DMA", vec![11, 12]),
            ("IO_BANK0", vec![13]),
            ("IO_QSPI", vec![14]),
            ("SIO", vec![15, 16]),
            ("CLOCKS", vec![17]),
            ("SPI0", vec![18]),
            ("SPI1", vec![19]),
            ("UART0", vec![20]),
            ("UART1", vec![21]),
            ("ADC", vec![22]),
            ("I2C0", vec![23]),
            ("I2C1", vec![24]),
            ("RTC", vec![25]),
        ];
        for (name, numbers) in &sources {
            assert_eq!(&interrupts(chip, name), numbers, "{name}");
        }
        let connected: usize =
            chip.peripherals.iter().map(|peripheral| peripheral.interrupts.len()).sum();
        assert_eq!(connected, 26);
    }

    fn no_model(peripheral: &str, register: Option<&str>, offset: u32) -> Fault {
        let register = register.map(str::to_owned);
        in_u1(ComponentFault::Peripheral {
            peripheral: peripheral.to_owned(),
            fault: PeripheralFault::NoModel { register, offset },
        })
    }

    /// The core starts at the reset vector of the boot ROM.
    ///
    /// Section 2.8.1: on reset both processors "enter ROM at same location".
    /// The ROM is at address 0 (section 2.6.1), and DDI 0419E section B1.5.5
    /// has the core take the address of its reset routine from the vector table
    /// at VTOR, which is 0 after reset.
    #[test]
    fn the_core_starts_at_the_reset_vector_of_the_boot_rom() {
        let chip = Standalone::new(config(&rom())).unwrap();
        assert_eq!(chip.cpu.pc, 0x100);
    }

    /// Building the chip refuses a boot ROM image that is not 16 kB.
    ///
    /// The ROM is 16 kB (section 2.6.1), and so is its image.
    #[test]
    fn a_boot_rom_image_of_another_size_is_refused() {
        let Err(error) = Standalone::new(config(&[0; 0x3FFF])) else {
            panic!("the image is too short")
        };
        assert_eq!(
            error.to_string(),
            "cannot build the RP2040: the boot ROM's image has 16383 bytes, and the ROM 16384"
        );
    }

    /// A write to the ROM has no effect and no fault.
    ///
    /// Section 2.6.1: "Attempting to write to the ROM has no effect (no bus
    /// fault is generated)."
    #[test]
    fn a_write_to_the_rom_has_no_effect() {
        let mut chip = Standalone::new(config(&rom())).unwrap();
        assert_eq!(chip.write(0, Size::Word, 0), Ok(()));
        assert_eq!(chip.read(0, Size::Word), Ok(0x2004_2000));
    }

    /// The SRAM is one region of 264 kB.
    ///
    /// Section 2.6.2: 264 kB of SRAM that "software may treat" "as a single 264
    /// kB memory region", starting at 0x20000000. An access past its end faults
    /// as a bad address. What it does on the chip, the section does not say.
    #[test]
    fn the_sram_is_one_region_of_264_kb() {
        let mut chip = Standalone::new(config(&rom())).unwrap();
        for address in [0x2000_0000, 0x2004_0000, 0x2004_1FFC] {
            assert_eq!(chip.write(address, Size::Word, address), Ok(()));
            assert_eq!(chip.read(address, Size::Word), Ok(address));
        }
        assert_eq!(
            chip.read(0x2004_2000, Size::Word),
            Err(in_u1(ComponentFault::BadDataAddress { addr: 0x2004_2000 }))
        );
    }

    /// Touching a register without a model faults, and the fault names the
    /// peripheral and register.
    ///
    /// Hardware without a model never acts as a plain register file.
    #[test]
    fn touching_a_peripheral_stops_the_run_and_names_the_register() {
        let mut chip = Standalone::new(config(&rom())).unwrap();
        assert_eq!(
            chip.write(0x4001_8000, Size::Word, 0),
            Err(no_model("IO_QSPI", Some("GPIO_QSPI_SCLK_STATUS"), 0))
        );
        assert_eq!(
            chip.read(0x1800_000C, Size::Word).unwrap_err().to_string(),
            "U1 (RP2040): XIP_SSI: MWCR is not modelled yet"
        );
    }

    /// A peripheral's block is 4 kB, with three aliases for atomic access, the
    /// SSI's too.
    ///
    /// Section 2.1.2: "Each peripheral register block is allocated 4 kB of
    /// address space", and has aliases at 0x1000, 0x2000 and 0x3000 for an
    /// atomic XOR, bitmask set and bitmask clear on write. The SSI has them
    /// through "a bus interposer".
    #[test]
    fn a_peripherals_block_is_4_kb_with_three_aliases_for_atomic_access() {
        let mut chip = Standalone::new(config(&rom())).unwrap();
        assert_eq!(chip.read(0x4000_CFFC, Size::Word), Err(no_model("RESETS", None, 0xFFC)));
        for alias in [0x1000, 0x2000, 0x3000] {
            assert_eq!(
                chip.write(0x4001_8000 + alias, Size::Word, 1),
                Err(no_model("IO_QSPI", Some("GPIO_QSPI_SCLK_STATUS"), alias))
            );
            assert_eq!(
                chip.write(0x1800_000C + alias, Size::Word, 1),
                Err(no_model("XIP_SSI", Some("MWCR"), alias + 0xC))
            );
        }
    }

    /// The SIO has no aliases for atomic access.
    ///
    /// Section 2.1.2: the SIO "does not support atomic accesses at the bus
    /// level".
    #[test]
    fn the_sio_has_no_aliases_for_atomic_access() {
        let mut chip = Standalone::new(config(&rom())).unwrap();
        assert_eq!(chip.read(0xD000_0FFC, Size::Word), Err(no_model("SIO", None, 0xFFC)));
        assert_eq!(
            chip.write(0xD000_1000, Size::Word, 1),
            Err(in_u1(ComponentFault::BadDataAddress { addr: 0xD000_1000 }))
        );
    }

    /// The pins of the QFN-56 package and the pads on them.
    ///
    /// Tables 636 to 641 give each pad's pin. Table 637 calls QSPI_SS QSPI_CSn,
    /// and section 2.19.1 QSPI_SS.
    #[test]
    fn the_pads_are_on_the_pins_of_tables_636_to_641() {
        let chip = device();
        let package = chip.packages.iter().find(|package| package.name == "QFN56").unwrap();
        let gpios = (2..=9).chain(11..=18).chain(27..=32).chain(34..=41);
        let mut expected: Vec<(String, String)> =
            gpios.enumerate().map(|(gpio, pin)| (pin.to_string(), format!("GPIO{gpio}"))).collect();
        let others = [
            (19, "TESTEN"),
            (20, "XIN"),
            (21, "XOUT"),
            (24, "SWCLK"),
            (25, "SWD"),
            (26, "RUN"),
            (46, "USB_DM"),
            (47, "USB_DP"),
            (51, "QSPI_SD3"),
            (52, "QSPI_SCLK"),
            (53, "QSPI_SD0"),
            (54, "QSPI_SD2"),
            (55, "QSPI_SD1"),
            (56, "QSPI_SS"),
        ];
        expected.extend(others.map(|(pin, pad)| (pin.to_string(), pad.to_owned())));
        expected.sort_by_key(|(pin, _)| pin.parse::<u32>().unwrap());
        let pins: Vec<(String, String)> = package
            .pins
            .iter()
            .map(|(pin, pads)| {
                let [pad] = &pads[..] else { panic!("pin {pin} has one pad") };
                (pin.clone(), pad.clone())
            })
            .collect();
        assert_eq!(pins, expected);
        assert_eq!(package.count, 57);
    }

    /// The input thresholds are those of table 646 at an IOVDD of 2.5 V and of
    /// 3.3 V, and between the two they rise from one to the other. For less
    /// than 2.5 V only the rails are sure. Those of VOLTAGE_SELECT are the
    /// table's at 1.8 V.
    #[test]
    fn the_input_thresholds_are_those_of_table_646() {
        let chip = device();
        let near = |volts: f64, expected: f64| (volts - expected).abs() < 1e-9;
        for (vcc, vil, vih) in [(2.5, 0.7, 1.7), (2.9, 0.75, 1.85), (3.3, 0.8, 2.0)] {
            let given = chip.thresholds.iter().rfind(|given| given.vcc <= vcc).unwrap();
            assert!(near(given.low.at(vcc), vil) && near(given.high.at(vcc), vih), "{vcc} V");
            assert!(given.checked);
        }
        let given = chip.thresholds[0];
        assert_eq!((given.vcc, given.low.at(1.8), given.high.at(1.8)), (1.62, 0.0, 1.8));
        assert_eq!(chip.thresholds[1].vcc, 2.5);
        let [low] = &chip.alternative_thresholds["VOLTAGE_SELECT"][..] else {
            panic!("one range of supplies")
        };
        assert!(near(low.low.at(1.8), 0.63) && near(low.high.at(1.8), 1.17));
        assert_eq!((low.vcc, low.checked), (1.62, true));
    }

    /// Table 649: VIL and VIH of XIN are 0.35 and 0.65 of IOVDD, which table
    /// 655 has from 1.62 V on.
    #[test]
    fn the_thresholds_of_xin_are_those_of_table_649() {
        let chip = device();
        let xin = chip.pads.iter().find(|pad| pad.name == "XIN").unwrap();
        let [given] = &xin.thresholds[..] else { panic!("one range of supplies") };
        assert_eq!(given.vcc, 1.62);
        assert!((given.low.at(3.3) - 1.155).abs() < 1e-9);
        assert!((given.high.at(3.3) - 2.145).abs() < 1e-9);
    }

    /// RP2040-datasheet build 4c5ccacb2c2f table 655, without the two typical
    /// voltages of IOVDD and VREG_VIN.
    #[test]
    fn the_supplies_are_in_the_ranges_of_table_655() {
        let chip = device();
        let ranges: Vec<_> = chip
            .supplies
            .iter()
            .filter_map(|supply| {
                let mv = |volts: Option<Voltage>| volts.map(|volts| volts.as_uv() / 1000);
                let range = supply.range?;
                Some((&supply.name[..], mv(range.minimum), mv(range.typical), mv(range.maximum)))
            })
            .collect();
        let given = [
            ("ADC_AVDD", Some(1620), Some(3300), Some(3630)),
            ("DVDD", Some(1050), Some(1100), Some(1160)),
            ("IOVDD", Some(1620), None, Some(3630)),
            ("USB_VDD", Some(3135), Some(3300), Some(3630)),
            ("VREG_VIN", Some(1620), None, Some(3630)),
        ];
        assert_eq!(ranges, given);
    }

    /// The supply pins are those of table 642. GND is the central pad, pin 57.
    /// VREG_VOUT is the regulator's output, which may be left open (section
    /// 2.9.7.2), and ADC_AVDD the ADC's supply (section 2.9.5). All but IOVDD
    /// may be on nets of their own: "RP2040 requires five separate power
    /// supplies" (section 2.9).
    #[test]
    fn the_supply_pins_are_those_of_table_642() {
        use microsim_core::chip::Supply;

        let supplies = Describe::supplies(&config(&rom()));
        let pins: Vec<(&str, &str, Supply)> = supplies
            .iter()
            .map(|supply| (&supply.pin[..], &supply.name[..], supply.kind))
            .collect();
        let (positive, separate) = (Supply::Positive, Supply::Separate);
        let (optional, ground) = (Supply::Optional, Supply::Ground);
        assert_eq!(
            pins,
            [
                ("1", "IOVDD", positive),
                ("10", "IOVDD", positive),
                ("22", "IOVDD", positive),
                ("23", "DVDD", separate),
                ("33", "IOVDD", positive),
                ("42", "IOVDD", positive),
                ("43", "ADC_AVDD", separate),
                ("44", "VREG_VIN", separate),
                ("45", "VREG_VOUT", optional),
                ("48", "USB_VDD", separate),
                ("49", "IOVDD", positive),
                ("50", "DVDD", separate),
                ("57", "GND", ground),
            ]
        );
    }

    /// The model has a pin for each pad of the description.
    #[test]
    fn the_models_pins_are_pads_of_the_description() {
        let chip = device();
        let mut modelled: Vec<_> = pins().collect();
        let mut pads: Vec<_> = chip.pads.iter().map(|pad| &pad.name[..]).collect();
        modelled.sort_unstable();
        pads.sort_unstable();
        assert_eq!(modelled, pads);
    }

    /// A chip without power does nothing, so one with a supply pin on no net
    /// is not built. Table 642 has IOVDD on pin 1 and GND on pin 57.
    #[test]
    fn a_chip_with_a_supply_pin_on_no_net_is_not_built() {
        use microsim_arm::mcu::Mcu;
        use microsim_core::sim::Sim;

        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let chip = || Mcu::builder("U1", config(&rom()));
        let error = chip().supply("1", rails.vcc).build(&mut sim).err();
        let why = "its pin 10, IOVDD, is not connected".to_owned();
        assert_eq!(error, Some(BuildError::Power { reference: "U1".into(), why }));
        chip().rails(rails).build(&mut sim).expect("the rails power the chip");
    }

    /// The crystal oscillator uses the board's nets for XIN and XOUT, so it
    /// finds a crystal that is on them before the chip is.
    ///
    /// Section 1.4.2: "Connect a crystal to RP2040's crystal oscillator".
    #[test]
    fn a_crystal_can_be_on_the_board_before_the_chip() {
        use microsim_arm::mcu::Mcu;
        use microsim_core::chip::oscillator::{Pins, crystal_add};
        use microsim_core::sim::Sim;
        use microsim_core::sim::net::Crystal;
        use microsim_core::units::{Capacitance, Frequency};

        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let ends = CRYSTAL.map(|name| sim.net_add(name));
        let pins = Pins { input: ends[0], output: ends[1], ground: rails.gnd };
        let mut y1 = sim.component_build("Y1", None);
        let crystal = Crystal::new(Frequency::from_mhz(12));
        crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(15));
        let chip = Mcu::builder("U1", config(&rom())).rails(rails);
        let chip = chip.pad("XIN", ends[0]).pad("XOUT", ends[1]);
        let id = chip.build(&mut sim).unwrap();
        let mut chip = Standalone { sim, id, rails };
        // XOSC's STARTUP and CTRL, tables 260 and 263.
        chip.write(0x4002_400C, Size::Word, 1).unwrap();
        assert_eq!(chip.write(0x4002_4000, Size::Word, 0xFAB_AA0), Ok(()));
    }

    /// [`rom`] marked as version `version` of Raspberry Pi's.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 164: "'M', 'u', 0x01" at 0x10,
    /// and the "Bootrom version" at 0x13.
    fn marked_rom(version: u8) -> Vec<u8> {
        let mut rom = rom();
        rom[0x10..0x14].copy_from_slice(&[b'M', b'u', 1, version]);
        rom
    }

    /// Table 164: "versions 1, 2 and 3 of the bootrom, which correspond to
    /// the B0, B1 and B2 silicon revisions, respectively". The Pico SDK 2.3.1
    /// has REVISION of CHIP_ID as "1 for B0/B1, 2 for B2".
    #[test]
    fn a_chip_is_of_the_revision_of_its_boot_rom() {
        for (version, chip_version) in [(1, 1), (2, 1), (3, 2)] {
            assert_eq!(config(&marked_rom(version)).chip_version(), Ok(chip_version));
        }
        assert_eq!(config(&rom()).chip_version(), Ok(2));
        assert_eq!(config(&rom()).revision("B1").unwrap().chip_version(), Ok(1));
    }

    /// The versions of section 2.8, as above.
    #[test]
    fn a_boot_rom_of_another_revision_is_refused() {
        assert!(Standalone::new(config(&marked_rom(2)).revision("B1").unwrap()).is_ok());
        let error = Standalone::new(config(&marked_rom(3)).revision("B1").unwrap()).err().unwrap();
        assert!(error.to_string().contains("its boot ROM is a B2's, and the chip a B1"), "{error}");
        let error = Standalone::new(config(&marked_rom(4))).err().unwrap();
        assert!(error.to_string().contains("version 4, which no chip has"), "{error}");
    }

    /// Appendix B has the revisions "RP2040B0, RP2040B1, RP2040B2".
    #[test]
    fn a_revision_that_the_description_does_not_list_is_refused() {
        let error = config(&rom()).revision("B3").err().unwrap();
        assert_eq!(error.to_string(), "the RP2040 has no revision B3, only B0, B1, B2");
    }

    /// Only the registers that have a model are marked as checked against the
    /// datasheet.
    ///
    /// The registers are a draft from the SVD. A model may use one only once it
    /// is checked against the datasheet, so what is checked is what has a
    /// model.
    #[test]
    fn only_what_has_a_model_is_checked() {
        let chip = device();
        for peripheral in &chip.peripherals {
            let checked: Vec<_> = peripheral
                .registers
                .iter()
                .filter(|register| peripheral.checked && register.checked)
                .map(|register| register.name.as_str())
                .collect();
            let modelled: Vec<_> = model(&peripheral.kind)
                .map_or(&[][..], |model| model.registers)
                .iter()
                .map(|register| register.name)
                .collect();
            assert_eq!(checked, modelled, "{}", peripheral.name);
            assert_eq!(peripheral.checked, !modelled.is_empty(), "{}", peripheral.name);
        }
    }
}
