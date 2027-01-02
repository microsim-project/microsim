//! The nRF52840, built from its description files in `chips/nrf52`.
//!
//! The files cite their source, the product specification, 4413_417 v1.11. The
//! chip is revision 3, whose errata are in 4413_679 v1.4.
//!
//! # What is modelled
//!
//! The core, a Cortex-M4F at the 64 MHz that it starts with, the flash, and the
//! RAM, which the chip has at two addresses (section 4.2). The RAM reads as
//! zero after power-on.
//!
//! Of the peripherals, the CLOCK, the POWER, the NVMC, the UICR, the FICR,
//! the GPIO, the GPIOTE, the SAADC, the COMP, the LPCOMP, the QDEC, the
//! TIMERs, the RTCs, the WDT, the PWMs, the UART, the UARTEs, the SPIs, the
//! SPIMs, the SPISs, the TWIs, the TWIMs, the TWISs, the QSPI, the USBD,
//! the TEMP, the RNG, the RADIO, the ECB, the CCM, the AAR, the PPI, the
//! EGUs and the FPU's interrupt have a model, whose modules list what they
//! leave out. The others are on the bus without one: touching a register
//! stops the run with a fault that names it.
//!
//! Firmware can bring contents for the UICR. The FICR has what production
//! writes, some of which a test can choose with [`Config::ficr`].
//!
//! A board can wire the pins of the ports P0 and P1, and those of the 32 MHz
//! crystal, XC1 and XC2, and of the USB, VBUS, D+ and D-. The others, such as
//! those of the debug port, cannot be wired yet.
//!
//! The chip resets on power-on, on a brownout, by the reset pin, if the UICR
//! says that it has one, when firmware sets SYSRESETREQ, and as it wakes from
//! System OFF.
//!
//! # Timing
//!
//! The flash has the wait states and the instruction cache of the chip, with
//! the cache off after a reset (sections 4.1.3.1 and 4.3.8). Code in the RAM at
//! 0x2000_0000 runs slower than in the same RAM at 0x0080_0000, as it does on
//! the chip. Only the core waits, not EasyDMA.

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

use microsim_arm::mcu::{Builder, Describe};
use microsim_arm::v7m;
use microsim_core::chip::oscillator::Pins;
use microsim_core::chip::{BuildError, NoSuchPad, SupplyPin, Wiring};
pub use microsim_core::param::Param;
use microsim_core::param::{Parameter, Params, draw};
use microsim_core::part::SetupError;
use microsim_core::peripheral::PeripheralId;
use microsim_core::peripheral::task::{Async, Cx};
pub use microsim_core::sim::Stop;
use microsim_core::sim::net::{self, NetId, Rails};
use microsim_core::sim::{self, Measured, Sim};
use microsim_desc::{
    Armv7mCore, Chip, Core, Error, Package, PadDrivers, Part, Peripheral, Thresholds, param_set,
};

use crate::ccm_aar::{self, CcmAar};
use crate::clock::Clock;
use crate::clock_power::ClockPower;
use crate::comp::Comp;
use crate::ecb::{self, Ecb};
use crate::egu::Egu;
use crate::errata::Errata;
use crate::ficr::{self, Ficr};
use crate::fpu::Fpu;
use crate::gpio::Gpio;
use crate::gpiote::Gpiote;
use crate::interface::{self, Block, Model};
use crate::lfclk::Lfclk;
use crate::mwu::Mwu;
use crate::nvmc::{self, Area, Nvmc};
use crate::pads::{self, Pads};
use crate::power::{Comparator, Detector, Power};
use crate::ppi::{self, Ppi};
use crate::pwm::{self, Pwm};
use crate::qdec::Qdec;
use crate::qspi::{self, Qspi};
use crate::radio::{self, Radio};
use crate::rng::Rng;
use crate::rtc::Rtc;
use crate::saadc::{self, Saadc};
use crate::serial::{self, Serial};
use crate::temp::{COEFFICIENTS, Coefficients, Temp};
use crate::timer::Timer;
use crate::uarte::{self, Uarte};
use crate::unmodelled::{Group, Unmodelled, groups};
use crate::usbd::{Usbd, Wires};
use crate::wait_states::{Counters, Memories};
use crate::wdt::Wdt;
use crate::{Shared, Usb, aes, errata, reset, spim, usbd};

/// An nRF52840 in a simulation.
pub type Mcu = microsim_core::chip::Machine<v7m::Cpu>;

/// An nRF52840 in a simulation of its own.
pub type Standalone = microsim_core::chip::Standalone<v7m::Cpu>;

/// The family file.
const FAMILY: &str = include_str!("../chips/nrf52/family.toml");

/// Every kind of peripheral on the chip, by name.
const KINDS: &[(&str, &str)] = &[
    ("aar", include_str!("../chips/nrf52/aar.toml")),
    ("acl", include_str!("../chips/nrf52/acl.toml")),
    ("approtect", include_str!("../chips/nrf52/approtect.toml")),
    ("cc_aes", include_str!("../chips/nrf52/cc_aes.toml")),
    ("cc_chacha", include_str!("../chips/nrf52/cc_chacha.toml")),
    ("cc_ctl", include_str!("../chips/nrf52/cc_ctl.toml")),
    ("cc_din", include_str!("../chips/nrf52/cc_din.toml")),
    ("cc_dout", include_str!("../chips/nrf52/cc_dout.toml")),
    ("cc_hash", include_str!("../chips/nrf52/cc_hash.toml")),
    ("cc_host_rgf", include_str!("../chips/nrf52/cc_host_rgf.toml")),
    ("cc_misc", include_str!("../chips/nrf52/cc_misc.toml")),
    ("cc_pka", include_str!("../chips/nrf52/cc_pka.toml")),
    ("cc_rng", include_str!("../chips/nrf52/cc_rng.toml")),
    ("cc_rng_sram", include_str!("../chips/nrf52/cc_rng_sram.toml")),
    ("ccm", include_str!("../chips/nrf52/ccm.toml")),
    ("clock", include_str!("../chips/nrf52/clock.toml")),
    ("comp", include_str!("../chips/nrf52/comp.toml")),
    ("cryptocell", include_str!("../chips/nrf52/cryptocell.toml")),
    ("ecb", include_str!("../chips/nrf52/ecb.toml")),
    ("egu", include_str!("../chips/nrf52/egu.toml")),
    ("ficr", include_str!("../chips/nrf52/ficr.toml")),
    ("fpu", include_str!("../chips/nrf52/fpu.toml")),
    ("gpio", include_str!("../chips/nrf52/gpio.toml")),
    ("gpiote", include_str!("../chips/nrf52/gpiote.toml")),
    ("i2s", include_str!("../chips/nrf52/i2s.toml")),
    ("lpcomp", include_str!("../chips/nrf52/lpcomp.toml")),
    ("mwu", include_str!("../chips/nrf52/mwu.toml")),
    ("nfct", include_str!("../chips/nrf52/nfct.toml")),
    ("nvmc", include_str!("../chips/nrf52/nvmc.toml")),
    ("pdm", include_str!("../chips/nrf52/pdm.toml")),
    ("power", include_str!("../chips/nrf52/power.toml")),
    ("ppi", include_str!("../chips/nrf52/ppi.toml")),
    ("pwm", include_str!("../chips/nrf52/pwm.toml")),
    ("qdec", include_str!("../chips/nrf52/qdec.toml")),
    ("qspi", include_str!("../chips/nrf52/qspi.toml")),
    ("radio", include_str!("../chips/nrf52/radio.toml")),
    ("rng", include_str!("../chips/nrf52/rng.toml")),
    ("rtc", include_str!("../chips/nrf52/rtc.toml")),
    ("saadc", include_str!("../chips/nrf52/saadc.toml")),
    ("spi", include_str!("../chips/nrf52/spi.toml")),
    ("spim", include_str!("../chips/nrf52/spim.toml")),
    ("spis", include_str!("../chips/nrf52/spis.toml")),
    ("swi", include_str!("../chips/nrf52/swi.toml")),
    ("temp", include_str!("../chips/nrf52/temp.toml")),
    ("timer", include_str!("../chips/nrf52/timer.toml")),
    ("twi", include_str!("../chips/nrf52/twi.toml")),
    ("twim", include_str!("../chips/nrf52/twim.toml")),
    ("twis", include_str!("../chips/nrf52/twis.toml")),
    ("uart", include_str!("../chips/nrf52/uart.toml")),
    ("uarte", include_str!("../chips/nrf52/uarte.toml")),
    ("uicr", include_str!("../chips/nrf52/uicr.toml")),
    ("usbd", include_str!("../chips/nrf52/usbd.toml")),
    ("wdt", include_str!("../chips/nrf52/wdt.toml")),
];

const CHIP: &str = include_str!("../chips/nrf52/nrf52840.toml");

/// SYST_CALIB, as a core without a reference clock for SysTick has it: NOREF,
/// and SKEW with a TENMS of 0, as no 10 ms value is known (DDI 0403E.e
/// B3.3.6). No document of Nordic's gives the register.
const SYST_CALIB: u32 = 0xC000_0000;

/// The pads with a net besides those of the ports.
const OTHERS: [&str; 5] = ["XC1", "XC2", "VBUS", "D+", "D-"];

/// The size of the FICR, a peripheral's block of addresses.
const FICR_SIZE: u32 = 0x1000;

/// The nRF52840, as its description files give it.
pub(crate) fn description() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, CHIP)
}

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| description().unwrap_or_else(|error| panic!("{error}")))
}

/// What an nRF52840 is built from: its description and its part.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Chip,
    /// The part, which decides the package.
    part: Option<String>,
    /// Registers of the FICR and what they hold.
    ficr: Vec<(String, u32)>,
    /// Words of the FICR that no document has.
    ficr_words: ficr::Words,
    temperature: Option<Measured<f64>>,
    params: Params,
}

impl Config {
    /// The chip `device`. Building it fails until it is given its part.
    pub fn new(device: &'static Chip) -> Config {
        Config {
            device,
            part: None,
            ficr: Vec::new(),
            ficr_words: ficr::UNDOCUMENTED.into(),
            temperature: None,
            params: Params::default(),
        }
    }

    /// The part, such as `nRF52840-QIAA-F`, whose package decides which of the
    /// ports' pads have pins. Building the chip fails if the description has no
    /// such part.
    pub fn part(mut self, part: &str) -> Config {
        self.part = Some(part.to_owned());
        self
    }

    /// Have the register `register` of the FICR, such as `DEVICEID0`, hold
    /// `value`: what production writes there, which differs from chip to chip.
    /// Building the chip fails if the FICR has no such register.
    pub fn ficr(mut self, register: &str, value: u32) -> Config {
        self.ficr.push((register.to_owned(), value));
        self
    }

    /// Have the word at `offset` in the FICR, which the documents leave out,
    /// hold `value`. Building the chip fails if the FICR has a register there,
    /// or no such word.
    ///
    /// Without it, reading the word is a fault, but for those at 0x130 and
    /// 0x134. Nordic's start-up code and drivers read them to tell which errata
    /// apply. By the tables in `nrf52_erratas.h` of nrfx they are 8 on an
    /// nRF52840 and 3 on its revision 3, which this chip is, and so they are
    /// here. This is not confirmed on hardware.
    pub fn ficr_word(mut self, offset: u32, value: u32) -> Config {
        self.ficr_words.insert(offset, value);
        self
    }

    /// The temperature of the chip's die in °C, which its temperature sensor
    /// measures.
    ///
    /// It is one value for the whole run, or a [`Quantity`](sim::Quantity) that
    /// changes. Without it, measuring it is a fault.
    pub fn temperature(mut self, celsius: impl Into<Measured<f64>>) -> Config {
        self.temperature = Some(celsius.into());
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as `"RPU"`,
    /// or `"RPU(P0.04)"` for one pin's, to one of the datasheet's values or to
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
        param_set(&chip.name, &chip.parameters, &pads::names(), params, symbol, value, force)?;
        Ok(self)
    }

    /// How the pins read a voltage, by the supply, and what they drive and pull
    /// through.
    fn characteristics(
        &self,
        sim: &sim::Builder,
    ) -> Result<(Vec<(f64, net::Thresholds)>, PadDrivers), String> {
        let chip = self.device;
        if chip.thresholds.is_empty() || chip.thresholds.iter().any(|given| !given.checked) {
            return Err("its description needs checked input thresholds".into());
        }
        let drivers = PadDrivers::new(
            ["RPU", "RPD"],
            &pads::names(),
            &chip.checked_outputs()?,
            &chip.parameters,
            &self.params,
            sim,
            sim.component(),
        )?;
        Ok((chip.thresholds.iter().map(Thresholds::by_supply).collect(), drivers))
    }

    /// What the FICR holds.
    fn contents(&self, part: &Part, flash: u32, ram: u32) -> Result<ficr::Contents, String> {
        let chip = self.device;
        let contents = ficr::contents(chip, part, flash, ram);
        let mut contents =
            contents.ok_or_else(|| format!("its FICR has no code for {}", part.name))?;
        let registers = chip.peripherals.iter().filter(|peripheral| peripheral.kind == "ficr");
        let registers: Vec<_> = registers.flat_map(|ficr| &ficr.registers).collect();
        for (name, value) in &self.ficr {
            if !registers.iter().any(|register| register.name == *name) {
                return Err(format!("its FICR has no register {name}"));
            }
            contents.insert(name.clone(), *value);
        }
        for offset in self.ficr_words.keys() {
            if offset % 4 != 0 || *offset >= FICR_SIZE {
                return Err(format!("its FICR has no word at {offset:#x}"));
            }
            if let Some(register) =
                registers.iter().find(|register| register.address % FICR_SIZE == *offset)
            {
                return Err(format!("its FICR has {} at {offset:#x}", register.name));
            }
        }
        Ok(contents)
    }

    /// The part and its package.
    fn package(&self) -> Result<(&'static Part, &'static Package), String> {
        let device = self.device;
        let Some(name) = &self.part else {
            let parts: Vec<_> = device.parts.iter().map(|part| &part.name[..]).collect();
            return Err(format!(
                "its part decides its pins: give it with Config::part, one of {}",
                parts.join(", ")
            ));
        };
        let Some(part) = device.part(name) else { return Err(format!("it has no part {name}")) };
        let package = device.packages.iter().find(|package| package.name == part.package);
        let package = package.ok_or_else(|| format!("it has no package {}", part.package))?;
        Ok((part, package))
    }
}

/// The start and the size of the memory `name` of `chip`.
fn memory(chip: &Chip, name: &str) -> Result<(u32, u32), String> {
    let memory = chip.memories.iter().find(|memory| memory.name == name);
    let memory = memory.ok_or_else(|| format!("its description has no memory {name}"))?;
    let size = memory.size.ok_or_else(|| format!("its description gives no size of {name}"))?;
    Ok((memory.start, size))
}

/// How the CPU is configured.
fn core_config(core: &Armv7mCore) -> v7m::Config {
    v7m::Config {
        irq_count: core.interrupts,
        priority_bits: core.priority_bits,
        cpuid: core.cpuid,
        systick_divider: core.systick.map(|systick| systick.divider),
        systick_calib: core.systick.map_or(SYST_CALIB, |systick| systick.calibration),
        // "Data watchpoint and trace (DWT) unit with four comparators"
        // (4413_417 v1.11 section 4.8).
        dwt_ctrl: Some(0x4000_0000),
        dsp: core.dsp,
        fpu: core.fpu,
        mpu: core.mpu,
        bit_band: core.bit_band,
        stop_on_hard_fault: false,
        deep_sleep: false,
        hears_sleep: true,
    }
}

/// The nets of the pads that the package has, those of the board or new ones.
fn pads_wire(
    sim: &mut sim::Builder,
    part: &Part,
    package: &'static Package,
    wiring: Wiring,
) -> Result<BTreeMap<&'static str, NetId>, BuildError> {
    let mut board = wiring.pads;
    let has_net = |pad: &&String| {
        pad.starts_with("P0.") || pad.starts_with("P1.") || OTHERS.contains(&&pad[..])
    };
    let pads = package.pins.iter().flat_map(|(_, pads)| pads).filter(has_net);
    let pads: BTreeMap<&str, NetId> = pads
        .map(|pad| (&pad[..], board.remove(pad).unwrap_or_else(|| sim.net_add(&pad[..]))))
        .collect();
    match board.into_keys().next() {
        None => Ok(pads),
        Some(pad) => Err(BuildError::NoSuchPad(NoSuchPad {
            chip: part.name.clone(),
            pad,
            pads: pads.into_keys().map(str::to_owned).collect(),
        })),
    }
}

impl Config {
    /// The chip, with the pads that `wiring` names on the board's nets.
    fn layout(
        &self,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v7m::Config>, BuildError> {
        let chip = self.device;
        let refused = |why| BuildError::Config { chip: chip.name.clone(), why };
        let (part, package) = self.package().map_err(refused)?;
        let Core::Armv7m(core) = &chip.core else {
            return Err(refused("its description does not have an ARMv7-M core".into()));
        };
        let mut builder = Builder::new(&part.name, core_config(core), core.reset_hz);
        let (flash, flash_size) = memory(chip, "flash").map_err(refused)?;
        let (ram, ram_size) = memory(chip, "ram").map_err(refused)?;
        let (code_ram, _) = memory(chip, "code_ram").map_err(refused)?;
        builder
            .memory("flash", flash, flash_size, false, 0xFF)
            .memory("ram", ram, ram_size, true, 0)
            .alias(code_ram, "ram");
        let ficr = self.contents(part, flash_size, ram_size).map_err(refused)?;
        let ppi = chip.peripherals.iter().find(|peripheral| peripheral.kind == "ppi");
        let ppi = ppi.and_then(|ppi| ppi.base).ok_or_else(|| refused("it has no PPI".into()))?;
        let pads = pads_wire(sim, part, package, wiring)?;
        for (&pad, &net) in &pads {
            builder.pad(pad, net);
        }
        let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
        let (thresholds, drivers) = self.characteristics(sim).map_err(refused)?;
        let reset = reset::new(sim, rails, pads.get(pads::NRESET).copied(), &thresholds, &drivers);
        builder.unmapped("RESET", reset);
        let shared = Shared {
            events: ppi::Events::default(),
            lfclk: Lfclk::default(),
            pads: Pads::new(sim, rails, &pads, &thresholds, &drivers),
            kept: None,
            detect: 0,
            pofwarn: false,
            hfxo: false,
            usb: Usb::default(),
            aes: aes::Core::default(),
            compared: 0,
        };
        let (flash, ram) = ((flash, flash_size), (ram, ram_size));
        let temperature = self.temperature.clone();
        let reference = &Sim::component(sim, sim.component()).reference;
        let random = ["RNG", "RADIO"].map(|user| draw(sim.seed(), reference, user));
        let comparator = Comparator::new(sim, rails);
        let inputs = saadc::INPUTS.map(|pad| pads.get(pad).copied());
        let power = chip.peripherals.iter().find(|peripheral| peripheral.kind == "power");
        let power =
            power.and_then(|power| power.base).ok_or_else(|| refused("it has no POWER".into()))?;
        let comp = Comp::new(sim, rails, inputs, power);
        let detector = pads.get("VBUS").map(|vbus| Detector::new(sim, *vbus, rails));
        let usb = pads.get("D+").zip(pads.get("D-"));
        let usb = usb.map(|(dp, dm)| Wires::new(sim, *dp, *dm));
        let mut parts = Parts {
            comparator,
            comp,
            detector,
            usb,
            usbd: None,
            chip,
            ppi,
            pads,
            rails,
            flash,
            ram,
            ficr,
            ficr_words: self.ficr_words.clone(),
            temperature,
            random,
            shared,
        };
        for group in groups(&chip.peripherals) {
            parts.peripheral_add(&mut builder, &group).map_err(refused)?;
        }
        let (shared, usbd) = (parts.shared, parts.usbd);
        builder.shared_with(move |chip| {
            if let Some(usbd) = usbd {
                let clock = chip.oscillator_add(usbd::HZ, true);
                chip.place(usbd, clock);
            }
            shared
        });
        Ok(builder)
    }
}

/// What the peripherals are built with.
struct Parts<'a> {
    chip: &'a Chip,
    /// The address of the PPI.
    ppi: u32,
    /// The nets of the pads.
    pads: BTreeMap<&'a str, NetId>,
    rails: Rails,
    comparator: Comparator,
    comp: Comp,
    detector: Option<Detector>,
    usb: Option<Wires>,
    /// The USBD, once it is added.
    usbd: Option<PeripheralId>,
    flash: Area,
    ram: Area,
    /// What the FICR holds.
    ficr: ficr::Contents,
    ficr_words: ficr::Words,
    /// The temperature of the die, if anybody gives one.
    temperature: Option<Measured<f64>>,
    /// What the numbers of the RNG follow from, and the noise that the RADIO
    /// hears.
    random: [u64; 2],
    shared: Shared,
}

impl Parts<'_> {
    fn net(&self, pad: &str) -> Result<NetId, String> {
        self.pads.get(pad).copied().ok_or_else(|| format!("its package has no pad {pad}"))
    }

    fn crystal(&self, input: &str, output: &str) -> Result<Pins, String> {
        Ok(Pins { input: self.net(input)?, output: self.net(output)?, ground: self.rails.gnd })
    }

    /// The address of the peripheral of `kind`, of which there is one.
    fn base(&self, kind: &str) -> Result<u32, String> {
        let found = self.chip.peripherals.iter().find(|peripheral| peripheral.kind == kind);
        let base = found.and_then(|peripheral| peripheral.base);
        base.ok_or_else(|| format!("it has no {}", kind.to_uppercase()))
    }

    /// Where the UICR is, and its size: up to its last register.
    fn uicr(&self) -> Result<Area, String> {
        let uicr = self.chip.peripherals.iter().find(|peripheral| peripheral.kind == "uicr");
        let uicr = uicr.ok_or("it has no UICR")?;
        let base = uicr.base.ok_or("its UICR has no base")?;
        let last = uicr.registers.iter().map(|register| register.address).max();
        Ok((base, last.unwrap_or(base) + 4 - base))
    }

    /// The temperature sensor, whose description is `temp`.
    fn temp(&self, temp: &Peripheral) -> Result<Temp, String> {
        let (mut production, mut reset) = (Coefficients::default(), Coefficients::default());
        for (n, (_, name, _)) in COEFFICIENTS.into_iter().enumerate() {
            let register = temp.registers.iter().find(|register| register.name == name);
            reset[n] = register.ok_or_else(|| format!("its TEMP has no {name}"))?.reset.value;
            let value = self.ficr.get(&format!("TEMP_{name}"));
            production[n] = *value.ok_or_else(|| format!("its FICR has no TEMP_{name}"))?;
        }
        Ok(Temp::new(self.temperature.clone(), production, reset))
    }

    /// Put the serial interfaces of `group` on the bus.
    fn serial_add(&mut self, builder: &mut Builder<v7m::Config>, group: &Group) {
        let kinds = group.kinds();
        let mut block = Block::new(group, self.ppi, Serial::new(self.ram, &kinds));
        if kinds.len() == 1 {
            // Erratum 174 of SPIM3.
            block = block.with_swapped([spim::ENDRX, spim::ENDTX]);
        }
        let serial = Async::new(block, serial::run);
        builder.peripheral(&group.name(), group.first, group.last, serial);
    }

    /// Put the peripheral of `group` on the bus, which only does what `model`
    /// says.
    fn model_add(&self, builder: &mut Builder<v7m::Config>, group: &Group, model: impl Model) {
        self.task_add(builder, group, model, interface::run);
    }

    /// Put the peripheral of `group` on the bus, with `model` and the task
    /// `run`.
    fn task_add<M: Model, F: Future<Output = ()> + Send + 'static>(
        &self,
        builder: &mut Builder<v7m::Config>,
        group: &Group,
        model: M,
        run: fn(Cx<Block<M>>) -> F,
    ) {
        let block = Async::new(Block::new(group, self.ppi, model), run);
        builder.peripheral(&group.name(), group.first, group.last, block);
    }

    /// Put the CLOCK, the POWER and the access port protection on the bus. XL1
    /// and XL2 are on P0.00 and P0.01 (section 7.1).
    fn clock_power_add(
        &mut self,
        builder: &mut Builder<v7m::Config>,
        group: &Group,
    ) -> Result<(), String> {
        let hfxo = self.crystal("XC1", "XC2")?;
        let model = ClockPower::new(
            Clock::new(hfxo, self.crystal("P0.00", "P0.01")?),
            Power::new(
                self.ram.0,
                self.base("usbd")?,
                self.base("lpcomp")?,
                self.comparator.clone(),
                self.detector.clone(),
            ),
        );
        let block = Block::new(group, self.ppi, model);
        builder.peripheral(
            &group.name(),
            group.first,
            group.last,
            Async::new(block, interface::run),
        );
        Ok(())
    }

    /// Put the USBD on the bus, and the registers of the workarounds for its
    /// errata. It has no model in a package without D+ and D-.
    fn usbd_add(
        &mut self,
        builder: &mut Builder<v7m::Config>,
        group: &Group,
    ) -> Result<(), String> {
        let Some(wires) = self.usb else {
            let usbd = Unmodelled(group.registers());
            builder.peripheral(&group.name(), group.first, group.last, usbd);
            return Ok(());
        };
        builder.peripheral("ERRATA", errata::FIRST, errata::LAST, Errata::default());
        let usbd = Block::new(group, self.ppi, Usbd::new(self.ram, self.base("power")?, wires));
        let usbd = Async::new(usbd, usbd::run);
        self.usbd = Some(builder.peripheral(&group.name(), group.first, group.last, usbd));
        Ok(())
    }

    /// Put the QSPI on the bus, and the window through which it reads the
    /// external flash.
    fn qspi_add(&self, builder: &mut Builder<v7m::Config>, group: &Group) -> Result<(), String> {
        let (start, size) = memory(self.chip, "xip")?;
        let qspi = Block::new(group, self.ppi, Qspi::new(self.ram, start));
        let qspi = Async::new(qspi.with_window((start, size)), qspi::run);
        let id = builder.peripheral(&group.name(), group.first, group.last, qspi);
        builder.claim(id, start, start + (size - 1));
        Ok(())
    }

    /// Put the ECB of `group` on the bus, or the CCM and the AAR, which use the
    /// AES core too.
    fn aes_add(&self, builder: &mut Builder<v7m::Config>, group: &Group) -> Result<(), String> {
        let ecb = self.base("ecb")?;
        if group.base == ecb {
            self.task_add(builder, group, Ecb::new(self.ram), ecb::run);
        } else {
            self.task_add(builder, group, CcmAar::new(self.ram, ecb), ccm_aar::run);
        }
        Ok(())
    }

    /// Put the NVMC and the ACL on the bus, with the UICR, and have the flash
    /// and the RAM answer the core as the NVMC says.
    fn nvmc_add(&self, builder: &mut Builder<v7m::Config>, group: &Group) -> Result<(), String> {
        let uicr = self.uicr()?;
        builder.memory("uicr", uicr.0, uicr.1, false, 0xFF);
        let counters = Arc::new(Counters::default());
        builder.wait_states(&["flash", "ram"], Memories::new(Arc::clone(&counters)));
        let nvmc = Nvmc::new(group.registers(), self.flash, uicr, counters);
        let nvmc = Async::new(nvmc, nvmc::run);
        let id = builder.peripheral(&group.name(), group.first, group.last, nvmc);
        builder.programs(id, "flash").programs(id, "uicr");
        Ok(())
    }

    /// Put the peripherals of `group` on the bus, with their model if they have
    /// one.
    fn peripheral_add(
        &mut self,
        builder: &mut Builder<v7m::Config>,
        group: &Group,
    ) -> Result<(), String> {
        let (name, registers) = (group.name(), group.registers());
        let (first, last) = (group.first, group.last);
        match group.kinds()[..] {
            ["fpu"] => {
                let irq = group.irq().ok_or("its FPU has no interrupt")?;
                let id = builder.peripheral(&name, first, last, Fpu::new(registers, irq));
                builder.hears_core(id);
            }
            // The SWI that shares its ID is only the interrupt.
            ["egu"] | ["egu", "swi"] => {
                let egu = Async::new(Block::new(group, self.ppi, Egu), |_| async {});
                builder.peripheral(&name, first, last, egu);
            }
            ["approtect", "clock", "power"] => self.clock_power_add(builder, group)?,
            ["acl", "nvmc"] => self.nvmc_add(builder, group)?,
            ["gpio"] => {
                // P1's registers follow P0's.
                let port = usize::from(!name.starts_with("P0"));
                let gpio = Gpio::new(port, self.base("gpiote")?, self.base("power")?);
                self.model_add(builder, group, gpio);
            }
            ["comp", "lpcomp"] => self.model_add(builder, group, self.comp.clone()),
            ["mwu"] => self.model_add(builder, group, Mwu),
            ["gpiote"] => self.model_add(builder, group, Gpiote::new()),
            ["uarte"] | ["uart", "uarte"] => {
                let uarte = Uarte::new(self.ram, group.kinds().len() == 2);
                self.task_add(builder, group, uarte, uarte::run);
            }
            [.., "spim"] | [.., "spim", "spis"] | [.., "spim", "spis", "twi", "twim", "twis"] => {
                self.serial_add(builder, group);
            }
            ["timer"] => self.model_add(builder, group, Timer::new(group.compares())),
            ["rtc"] => {
                self.shared.lfclk.users.push(group.base);
                self.model_add(builder, group, Rtc::new(group.compares()));
            }
            ["radio"] => {
                let radio = Radio::new(self.ram, self.random[1]);
                self.task_add(builder, group, radio, radio::run);
            }
            ["rng"] => self.model_add(builder, group, Rng::new(self.random[0])),
            ["wdt"] => {
                self.shared.lfclk.users.push(group.base);
                self.model_add(builder, group, Wdt::new());
            }
            ["ficr"] => {
                let ficr = Ficr::new(registers, self.ficr.clone(), self.ficr_words.clone());
                builder.peripheral(&name, first, last, ficr);
            }
            ["temp"] => {
                let temp = self.chip.peripherals.iter().find(|temp| temp.kind == "temp");
                self.model_add(builder, group, self.temp(temp.ok_or("it has no TEMP")?)?);
            }
            ["qdec"] => self.model_add(builder, group, Qdec::new()),
            ["pwm"] => self.task_add(builder, group, Pwm::new(self.ram), pwm::run),
            ["ecb"] | ["aar", "ccm"] => self.aes_add(builder, group)?,
            ["qspi"] => self.qspi_add(builder, group)?,
            ["saadc"] => {
                let inputs = saadc::INPUTS.map(|pad| self.net(pad).ok());
                let saadc = Saadc::new(self.ram, self.rails, inputs);
                self.task_add(builder, group, saadc, saadc::run);
            }
            ["usbd"] => self.usbd_add(builder, group)?,
            // Its registers are the NVMC's memory.
            ["uicr"] => {
                let (first, size) = self.uicr()?;
                builder.peripheral(&name, first + size, last, Unmodelled(registers));
            }
            ["ppi"] => {
                let model = Ppi::new(group.base, &self.chip.peripherals);
                let model = model.map_err(|register| format!("it has no {register}"))?;
                self.model_add(builder, group, model);
            }
            _ => _ = builder.peripheral(&name, first, last, Unmodelled(registers)),
        }
        Ok(())
    }
}

impl Describe<v7m::Config> for Config {
    /// The supply pins of the part's package.
    fn supplies(&self) -> Vec<SupplyPin> {
        let part = self.package();
        part.map_or_else(|_| Vec::new(), |(part, _)| self.device.supply_pins_of(part))
    }

    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v7m::Config>, BuildError> {
        self.layout(sim, wiring)
    }
}
