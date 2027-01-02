//! The ESP32-C3, built from its description files in `chips/esp32c3`.
//!
//! The files cite their sources: the ESP32-C3 Technical Reference Manual 1.4,
//! whose sections are given here, the ESP32-C3 Series Datasheet v2.5 and the
//! ESP32-C3 Series SoC Errata v1.4.
//!
//! # What is modelled
//!
//! The ESP-RISC-V CPU, the ROMs, the SRAM and the RTC fast memory. The RAM
//! reads as zero after power-on.
//!
//! Of the peripherals, these have a model:
//!
//! - the GPIO with its matrix, the IO MUX and the interrupt matrix
//! - the system registers, with the clock of the CPU, the clocks and resets of
//!   the peripherals and the interrupts of software
//! - the RTC controller, with the resets, the clocks of the RTC, its timer and
//!   its watchdogs, and without sleep
//! - the system timer, and the timer groups with their watchdogs
//! - the UARTs, without their special modes and flow control by software
//! - the USB Serial/JTAG, with its serial port and without JTAG
//! - the eFuses, which cannot be programmed
//! - the internal I2C bus, by which the PLL is set up
//! - SPI0, SPI1, the cache and the MMU, which read the flash and run programs
//!   from it. Of the permission control, only which of the CPU and the cache
//!   has SRAM 0
//! - the SHA accelerator, without DMA
//! - the random number generator, and the SAR ADC as its source of noise
//! - of the debug assistant, the PC at the last reset of the CPU
//! - of the radio and of the sigma-delta modulators, the bits for the power and
//!   the clock that ESP-IDF and esp-hal write as they start, which do nothing
//!
//! The others are on the bus without one: touching a register stops the run
//! with a fault that names it.
//!
//! A board can wire the pins that are GPIOs, by the names GPIO0 to GPIO21, and
//! CHIP_EN, and not the others yet, such as the crystal's. GPIO11 is the pin
//! VDD_SPI here.
//!
//! The flash is a part of its own, wired to GPIO12 to GPIO17, also for the
//! parts that have one in the package: datasheet table 2-12 has its pins.
//!
//! # How it starts
//!
//! The chip runs its boot ROM first. Its contents are Espressif's and not part
//! of Microsim: [`Config::rom`] takes the ELF file that Espressif publishes in
//! [esp-rom-elfs](https://github.com/espressif/esp-rom-elfs/releases), such as
//! `esp32c3_rev3_rom.elf`. The ROM loads the second stage boot loader from the
//! start of the flash, or starts a program there by direct boot. A test of a
//! program that is loaded into the SRAM needs no ROM: [`Config::entry`] has the
//! chip start with it. The watchdogs of the flash boot protection and the super
//! watchdog run then, as after any reset, and the program has to feed them or
//! turn them off within a second.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use microsim_core::chip::{BuildError, NoSuchPad, SupplyPin, Wiring};
pub use microsim_core::param::Param;
use microsim_core::param::{Parameter, Params};
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::PeripheralId;
use microsim_core::peripheral::task::{Async, Cx};
use microsim_core::sim;
pub use microsim_core::sim::Stop;
use microsim_core::sim::net::{self, InputId, NetId};
use microsim_desc::{
    Chip, Core, Error, Package, PadDrivers, Part, Peripheral, Revision, Thresholds, param_set,
};
use microsim_riscv::esp_rv::{self, Builder, Describe, mcu};
pub use microsim_riscv::esp_rv::{Mcu, Standalone};

use crate::ana_i2c::AnaI2c;
use crate::apb_ctrl::ApbCtrl;
use crate::assist_debug::AssistDebug;
use crate::block::{Block, Model, Place, Unmodelled, places};
use crate::clocks::Clocks;
use crate::efuse::{Efuse, Efuses, RD_SYS_PART2_DATA7, RD_WR_DIS};
use crate::external::{self, External};
use crate::gpio::{self, Gpio};
use crate::io_mux::IoMux;
use crate::pads::{self, PINS, Pads, USB_PINS};
use crate::radio::Radio;
use crate::random::Random;
use crate::registers::Registers;
use crate::rtc_cntl::{self, CHIP_EN, RtcCntl};
use crate::saradc::SarAdc;
use crate::sensitive::{self, Memories, Sensitive};
use crate::sha::Sha;
use crate::sigma_delta::SigmaDelta;
use crate::system::{ENABLES, Gate, System};
use crate::systimer::{self, Systimer};
use crate::timg::{self, Timg};
use crate::uart::{self, Uart};
use crate::usb_device::{self, UsbDevice, Wires};
use crate::{Shared, rom};

/// The family file.
const FAMILY: &str = include_str!("../chips/esp32c3/family.toml");

/// Every kind of peripheral on the chip, by name.
const KINDS: &[(&str, &str)] = &[
    ("aes", include_str!("../chips/esp32c3/aes.toml")),
    ("ana_i2c", include_str!("../chips/esp32c3/ana_i2c.toml")),
    ("apb_ctrl", include_str!("../chips/esp32c3/apb_ctrl.toml")),
    ("apb_saradc", include_str!("../chips/esp32c3/apb_saradc.toml")),
    ("assist_debug", include_str!("../chips/esp32c3/assist_debug.toml")),
    ("bb", include_str!("../chips/esp32c3/bb.toml")),
    ("dma", include_str!("../chips/esp32c3/dma.toml")),
    ("ds", include_str!("../chips/esp32c3/ds.toml")),
    ("efuse", include_str!("../chips/esp32c3/efuse.toml")),
    ("extmem", include_str!("../chips/esp32c3/extmem.toml")),
    ("fe", include_str!("../chips/esp32c3/fe.toml")),
    ("fe2", include_str!("../chips/esp32c3/fe2.toml")),
    ("gpio", include_str!("../chips/esp32c3/gpio.toml")),
    ("gpiosd", include_str!("../chips/esp32c3/gpiosd.toml")),
    ("hmac", include_str!("../chips/esp32c3/hmac.toml")),
    ("i2c", include_str!("../chips/esp32c3/i2c.toml")),
    ("i2s", include_str!("../chips/esp32c3/i2s.toml")),
    ("interrupt_core0", include_str!("../chips/esp32c3/interrupt_core0.toml")),
    ("io_mux", include_str!("../chips/esp32c3/io_mux.toml")),
    ("ledc", include_str!("../chips/esp32c3/ledc.toml")),
    ("nrx", include_str!("../chips/esp32c3/nrx.toml")),
    ("rmt", include_str!("../chips/esp32c3/rmt.toml")),
    ("rng", include_str!("../chips/esp32c3/rng.toml")),
    ("rsa", include_str!("../chips/esp32c3/rsa.toml")),
    ("rtc_cntl", include_str!("../chips/esp32c3/rtc_cntl.toml")),
    ("sensitive", include_str!("../chips/esp32c3/sensitive.toml")),
    ("sha", include_str!("../chips/esp32c3/sha.toml")),
    ("spi0", include_str!("../chips/esp32c3/spi0.toml")),
    ("spi1", include_str!("../chips/esp32c3/spi1.toml")),
    ("spi2", include_str!("../chips/esp32c3/spi2.toml")),
    ("system", include_str!("../chips/esp32c3/system.toml")),
    ("systimer", include_str!("../chips/esp32c3/systimer.toml")),
    ("timg", include_str!("../chips/esp32c3/timg.toml")),
    ("twai", include_str!("../chips/esp32c3/twai.toml")),
    ("uart", include_str!("../chips/esp32c3/uart.toml")),
    ("uhci", include_str!("../chips/esp32c3/uhci.toml")),
    ("usb_device", include_str!("../chips/esp32c3/usb_device.toml")),
    ("xts_aes", include_str!("../chips/esp32c3/xts_aes.toml")),
];

const CHIP: &str = include_str!("../chips/esp32c3/esp32c3.toml");

/// The ESP32-C3, as its description files give it.
pub(crate) fn description() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, CHIP)
}

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| description().unwrap_or_else(|error| panic!("{error}")))
}

/// What an ESP32-C3 is built from: its description, its part and its boot ROM.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Chip,
    /// The part, which decides the package.
    part: Option<String>,
    /// The image of the boot ROM.
    rom: Option<Vec<u8>>,
    /// Where the chip starts in place of its reset vector.
    entry: Option<u32>,
    /// The silicon revision.
    revision: Option<&'static Revision>,
    /// The eFuses that were set, by the offsets of the registers that show
    /// them.
    efuses: BTreeMap<u32, u32>,
    params: Params,
}

impl Config {
    /// The chip `device`. Building it fails until it is given its part, and its
    /// boot ROM or another entry.
    pub fn new(device: &'static Chip) -> Config {
        Config {
            device,
            part: None,
            rom: None,
            entry: None,
            revision: None,
            efuses: BTreeMap::new(),
            params: Params::default(),
        }
    }

    /// The part, such as `ESP32-C3FH4`, whose package decides which of the
    /// GPIOs have pins. Building the chip fails if the description has no such
    /// part.
    pub fn part(mut self, part: &str) -> Config {
        self.part = Some(part.to_owned());
        self
    }

    /// The contents of the boot ROM: Espressif's ELF file of it, or the 384 kB
    /// from 0x4000_0000 on. Without them the ROM cannot be read, and the chip
    /// needs an [`entry`](Config::entry).
    pub fn rom(mut self, image: impl Into<Vec<u8>>) -> Config {
        self.rom = Some(image.into());
        self
    }

    /// Have the chip start at `address` after each reset, in place of its boot
    /// ROM, such as in a program that was loaded into the SRAM. The chip is
    /// then as its reset leaves it, and not as the ROM would.
    pub fn entry(mut self, address: u32) -> Config {
        self.entry = Some(address);
        self
    }

    /// Build the chip as its silicon revision `name`, such as `"v0.4"`, which
    /// firmware reads from the eFuses.
    ///
    /// Without it, the chip is of the last revision that its boot ROM is for,
    /// or of the last of all if the ROM does not say. Building the chip with
    /// another revision's boot ROM fails.
    pub fn revision(mut self, name: &str) -> Result<Config, SetupError> {
        let revisions = &self.device.revisions;
        let revision = revisions.iter().find(|revision| revision.name == name);
        self.revision = Some(revision.ok_or_else(|| {
            let known = revisions.iter().map(|revision| &revision.name[..]);
            SetupError::unknown(&self.device.name, Item::Revision, name, known)
        })?);
        Ok(self)
    }

    /// Set 32 of the chip's eFuses to `value`: those that the register `name`
    /// shows, without its prefix EFUSE_, such as `"RD_REPEAT_DATA1"`.
    ///
    /// Those that are not set are 0, as on a chip that is not calibrated. The
    /// MAC address is 02:00:00:00:00:01, and the bits of the revision follow
    /// [`Config::revision`] in any case. Building the chip fails with an eFuse
    /// whose effect has no model.
    pub fn efuse(mut self, name: &str, value: u32) -> Result<Config, SetupError> {
        let efuse = self.device.peripherals.iter().filter(|peripheral| peripheral.kind == "efuse");
        let registers = efuse.flat_map(|efuse| {
            let base = efuse.base.unwrap_or_default();
            let registers = efuse.registers.iter();
            registers.map(move |register| (register.address - base, &register.name[..]))
        });
        let fuses: Vec<_> = registers
            .filter(|(offset, _)| (RD_WR_DIS..=RD_SYS_PART2_DATA7).contains(offset))
            .collect();
        let Some(&(offset, _)) = fuses.iter().find(|(_, register)| *register == name) else {
            let known = fuses.iter().map(|&(_, register)| register);
            return Err(SetupError::unknown(&self.device.name, Item::Fuse, name, known));
        };
        self.efuses.insert(offset, value);
        Ok(self)
    }

    /// Set the parameter `symbol` of the chip's description, such as `"RPU"`,
    /// or `"RPU(GPIO9)"` for one pin's, to one of the datasheet's values or to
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

    /// The contents of the boot ROM, ROM 0 and then ROM 1.
    fn rom_contents(&self) -> Result<Option<Vec<u8>>, String> {
        let Some(image) = &self.rom else { return Ok(None) };
        let (start, size0) = memory(self.device, "rom0")?;
        let (rom1, size1) = memory(self.device, "rom1")?;
        let data = (memory(self.device, "rom1_data")?.0, rom1);
        rom::contents(image, rom::Place { start, size: (size0 + size1) as usize, data }).map(Some)
    }

    /// The silicon revision that the chip is built as.
    fn revision_built(&self) -> Result<&'static Revision, String> {
        let revisions = &self.device.revisions;
        let version = self.rom_contents()?.and_then(|rom| rom::version(&rom));
        let is_for = |revision: &&Revision| {
            version.is_none_or(|version| rom::is_for(version, revision.number))
        };
        match self.revision {
            Some(revision) if !is_for(&revision) => {
                Err(format!("its boot ROM is another revision's, and the chip a {}", revision.name))
            }
            Some(revision) => Ok(revision),
            None => revisions.iter().rfind(is_for).ok_or_else(|| {
                "its boot ROM is of a version that no revision of the chip has".into()
            }),
        }
    }

    /// The core, and the chip's memories around it.
    fn core_and_memories(&self, name: &str) -> Result<Builder, String> {
        let chip = self.device;
        let Core::EspRv(core) = &chip.core else {
            return Err("its description does not have an ESP-RISC-V CPU".into());
        };
        if self.rom.is_none() && self.entry.is_none() {
            let why = "its boot ROM's image is not given: give it with Config::rom, or start the \
                       chip elsewhere with Config::entry";
            return Err(why.into());
        }
        let mut config = esp_rv::Config::new(self.entry.unwrap_or(core.reset_vector));
        config.instruction_bus = Some(INSTRUCTION_BUS);
        let mut config = mcu::Config::new(config);
        let (first, last) = external::WINDOWS[1];
        config.code.push(first..=last);
        config.matrix = Some(modelled(chip, "interrupt_core0")?.1);
        config.waits = waits();
        config.bus_hz = APB_HZ;
        let (assist, base) = modelled(chip, "assist_debug")?;
        let source = assist.interrupts.first().ok_or("its ASSIST_DEBUG has no interrupt")?.number;
        // SYSTEM_CPU_PERI_CLK_EN_REG and SYSTEM_CPU_PERI_RST_EN_REG are the
        // first registers of SYSTEM.
        let gate = Some(modelled(chip, "system")?.1);
        config.assist = Some(mcu::AssistConfig { base, source, gate });
        let mut builder = Builder::new(name, config, core.reset_hz);
        for (name, ram) in [("sram0", "sram0"), ("sram1", "sram1"), ("rtc_fast", "rtc_fast")] {
            let (start, size) = memory(chip, name)?;
            builder.memory(ram, start, size, true, 0);
        }
        builder.alias(memory(chip, "iram")?.0, "sram1");
        if let Some(mut rom0) = self.rom_contents()? {
            let (start, size0) = memory(chip, "rom0")?;
            let rom1 = rom0.split_off(size0 as usize);
            builder.rom("rom0", start, rom0).rom("rom1", start + size0, rom1);
            builder.alias(memory(chip, "rom1_data")?.0, "rom1");
        }
        Ok(builder)
    }

    /// The chip, with the pads that `wiring` names on the board's nets.
    fn layout(&self, sim: &mut sim::Builder, wiring: Wiring) -> Result<Builder, BuildError> {
        let chip = self.device;
        let refused = |why| BuildError::Config { chip: chip.name.clone(), why };
        let (part, package) = self.package().map_err(refused)?;
        let mut builder = self.core_and_memories(&part.name).map_err(refused)?;
        let mut nets = pads_wire(sim, part, package, wiring)?;
        for (&pad, &net) in &nets {
            builder.pad(pad, net);
        }
        let enable = nets.remove(CHIP_EN);
        let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
        let (thresholds, drivers) = self.characteristics(sim).map_err(refused)?;
        let (gpio, gpio_base) = modelled(chip, "gpio").map_err(refused)?;
        let (io_mux, _) = modelled(chip, "io_mux").map_err(refused)?;
        let mux = resets(io_mux, |pin| format!("GPIO{pin}")).map_err(refused)?;
        let select = resets(gpio, |pin| format!("FUNC{pin}_OUT_SEL_CFG")).map_err(refused)?;
        let resets = [&mux, &select];
        let uarts = chip.peripherals.iter().filter(|peripheral| peripheral.kind == "uart");
        let listeners = uarts.filter_map(|uart| uart.base).collect();
        let pads = Pads::new(sim, rails, &nets, &thresholds, &drivers, resets, listeners);
        // Table 5-4 of the datasheet has the same shares of the supply for the
        // levels of CHIP_EN, VIH_nRST and VIL_nRST, as for the GPIOs'.
        let now = sim.now();
        let enable =
            enable.map(|net| (net, sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now)));
        let places = places(&chip.peripherals);
        let gates = places
            .iter()
            .filter_map(|place| Some((Gate::of(&place.name())?, place.first)))
            .collect();
        let place = |kind| place_of(&places, kind).map_err(refused);
        let flash = [place("spi0")?, place("spi1")?, place("extmem")?];
        let revision = self.revision_built().map_err(refused)?;
        let efuses = Efuses::new(revision.number, &self.efuses).map_err(refused)?;
        let (_, rtc_cntl) = modelled(chip, "rtc_cntl").map_err(refused)?;
        let (_, pms) = modelled(chip, "sensitive").map_err(refused)?;
        let memories = memories(chip).map_err(refused)?;
        let [dm, dp] = USB_PINS.map(|pin| nets.get(&pads::name(pin)[..]).copied());
        let usb = dp.zip(dm).map(|(dp, dm)| Wires::new(sim, dp, dm));
        let reference = &sim::Sim::component(sim, sim.component()).reference;
        let random = Random::new(sim.seed(), reference);
        let mut add = Add {
            builder: &mut builder,
            gpio: gpio_base,
            rtc_cntl,
            efuses,
            random,
            memories,
            pms,
            enable,
            usb,
            usb_device: None,
            flash,
            external: None,
            gates,
        };
        for place in &places {
            add.peripheral(place).map_err(refused)?;
        }
        let (usb_device, external) = (add.usb_device, add.external);
        let mut shared = Shared {
            pads,
            clocks: Clocks::new(ENABLES),
            boots_from_flash: false,
            cache_has_sram0: false,
        };
        builder.shared_with(move |chip| {
            if let Some(usb_device) = usb_device {
                let clock = chip.oscillator_add(usb_device::HZ, true);
                chip.place(usb_device, clock);
            }
            if let Some(external) = external {
                let clock = chip.oscillator_add(external::HZ, true);
                chip.place(external, clock);
                shared.clocks.flash = Some(clock);
            }
            shared
        });
        if self.entry.is_none() {
            builder.starts_as_built();
        }
        Ok(builder)
    }
}

/// The addresses of the instruction bus. Section 3.3.1.
const INSTRUCTION_BUS: (u32, u32) = (0x4000_0000, 0x4FFF_FFFF);

/// The highest frequency of APB_CLK. TRM 1.4, table 6.2-4.
const APB_HZ: u64 = 80_000_000;

/// How long the CPU's accesses to what is not SRAM, ROM or flash take.
///
/// No document has it. Measured with mpccr on an ESP32-C3 of revision 0.4, as
/// zero to eight accesses in a row with the CPU at 160 MHz and at 80 MHz, of
/// GPIO, IO_MUX, UART0, SYSTIMER, TIMG0 and SHA, of RTC_CNTL and the eFuses, of
/// SYSTEM, the interrupt matrix, EXTMEM, ASSIST_DEBUG and SENSITIVE, which was
/// only read, and of the RTC memory. The others are taken to be like their
/// neighbours. Stores to RTC_CNTL took 40 cycles each at 160 MHz and not 48, if
/// more than two came in a row.
fn waits() -> Vec<mcu::Waits> {
    let waits = |addresses, load, store| {
        let [load, store] = [load, store].map(|(core, bus)| mcu::Wait { core, bus });
        mcu::Waits { addresses, load, store }
    };
    vec![
        waits(0x5000_0000..=0x5000_1FFF, (2, 0), (3, 0)),
        waits(0x6000_8000..=0x6000_8FFF, (0, 24), (0, 24)),
        waits(0x600C_0000..=0x600C_FFFF, (2, 0), (3, 0)),
        waits(0x6000_0000..=0x600B_FFFF, (2, 2), (2, 3)),
    ]
}

/// The start and the size of the memory `name` of `chip`.
fn memory(chip: &Chip, name: &str) -> Result<(u32, u32), String> {
    let memory = chip.memories.iter().find(|memory| memory.name == name);
    let memory = memory.ok_or_else(|| format!("its description has no memory {name}"))?;
    let size = memory.size.ok_or_else(|| format!("its description gives no size of {name}"))?;
    Ok((memory.start, size))
}

/// Where the memories start that the permissions of the CPU are for.
fn memories(chip: &Chip) -> Result<Memories, String> {
    let start = |name| memory(chip, name).map(|(start, _)| start);
    Ok(Memories {
        sram0: start("sram0")?,
        iram: start("iram")?,
        dram: start("sram1")?,
        rtc_fast: start("rtc_fast")?,
    })
}

/// Where the peripheral of `kind` is among `places`.
fn place_of<'a>(places: &'a [Place<'a>], kind: &str) -> Result<&'a Place<'a>, String> {
    let place = places.iter().find(|place| place.peripherals[0].kind == kind);
    place.ok_or_else(|| format!("its description has no {kind}"))
}

/// The peripheral of `kind`, of which there is one and whose description the
/// models use, and its address.
fn modelled<'a>(chip: &'a Chip, kind: &str) -> Result<(&'a Peripheral, u32), String> {
    let found = chip.peripherals.iter().find(|peripheral| peripheral.kind == kind);
    let found = found.filter(|peripheral| peripheral.checked);
    let base = found.and_then(|peripheral| Some((peripheral, peripheral.base?)));
    base.ok_or_else(|| format!("its description has no checked peripheral of the kind {kind}"))
}

/// The reset values of the registers of `peripheral` that `name` names, one for
/// each pin.
fn resets(peripheral: &Peripheral, name: impl Fn(usize) -> String) -> Result<[u32; PINS], String> {
    let mut resets = [0; PINS];
    for (pin, reset) in resets.iter_mut().enumerate() {
        let name = name(pin);
        let register = peripheral.registers.iter().find(|register| register.name == name);
        let register = register.ok_or_else(|| format!("its {} has no {name}", peripheral.name))?;
        *reset = register.reset.value;
    }
    Ok(resets)
}

/// The nets of the pads that the package has, those of the board or new ones.
fn pads_wire(
    sim: &mut sim::Builder,
    part: &Part,
    package: &'static Package,
    wiring: Wiring,
) -> Result<BTreeMap<&'static str, NetId>, BuildError> {
    let mut board = wiring.pads;
    let pads = package
        .pins
        .iter()
        .flat_map(|(_, pads)| pads)
        .filter(|pad| pad.starts_with("GPIO") || *pad == CHIP_EN);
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

/// What puts the peripherals on the bus.
struct Add<'a> {
    builder: &'a mut Builder,
    /// The address of the GPIO.
    gpio: u32,
    /// The address of the RTC controller.
    rtc_cntl: u32,
    efuses: Efuses,
    random: Random,
    memories: Memories,
    /// The address of the permission control.
    pms: u32,
    /// CHIP_EN.
    enable: Option<(NetId, InputId)>,
    /// D+ and D-, if the package has them.
    usb: Option<Wires>,
    /// The USB Serial/JTAG, which has a clock of its own.
    usb_device: Option<PeripheralId>,
    /// SPI0, SPI1 and EXTMEM, and the peripheral that they are, which has a
    /// clock of its own too.
    flash: [&'a Place<'a>; 3],
    external: Option<PeripheralId>,
    /// The peripherals whose clocks and resets the system registers have, and
    /// their addresses.
    gates: Vec<(Gate, u32)>,
}

impl Add<'_> {
    /// Put the peripheral at `place` on the bus, with its model if it has one.
    fn peripheral(&mut self, place: &Place) -> Result<(), String> {
        let interrupts = place.peripherals.iter().flat_map(|peripheral| &peripheral.interrupts);
        let mut sources = interrupts.map(|interrupt| interrupt.number);
        let mut source =
            || sources.next().ok_or_else(|| format!("its {} has no interrupt", place.name()));
        let kinds = place.peripherals.iter().map(|peripheral| &peripheral.kind[..]);
        match kinds.collect::<Vec<_>>()[..] {
            // The core has the registers of the first, and the others are with
            // SPI0.
            ["interrupt_core0" | "spi1" | "extmem"] => {}
            ["gpio"] => self.model(place, Gpio::new(source()?), gpio::run),
            ["io_mux"] => self.model(place, IoMux::new(self.gpio), |_| async {}),
            ["system"] => {
                let system = System::new(self.gates.clone(), self.flash[0].first);
                self.model(place, system, |_| async {});
            }
            ["spi0"] => {
                let interrupts = self.flash[1].peripherals[0].interrupts.iter();
                let source = interrupts.map(|interrupt| interrupt.number).next();
                let source = source.ok_or("its SPI1 has no interrupt")?;
                const NAME: &str = "SPI0/SPI1/EXTMEM";
                let external = Async::new(External::new(self.flash, source), external::run);
                let id = self.builder.peripheral(NAME, place.first, place.last, external);
                let others = self.flash[1..].iter().map(|place| (place.first, place.last));
                for (first, last) in others.chain([external::MMU]).chain(external::WINDOWS) {
                    self.builder.claim(id, first, last);
                }
                self.external = Some(id);
            }
            ["sensitive"] => {
                let registers = Registers::new(place.peripherals[0]);
                self.model(place, Sensitive::new(registers, self.memories), sensitive::run);
            }
            ["assist_debug"] => self.model(place, AssistDebug, |_| async {}),
            ["apb_saradc"] => {
                let registers = Registers::new(place.peripherals[0]);
                self.model(place, SarAdc::new(registers), |_| async {});
            }
            ["apb_ctrl", "rng"] => {
                let registers = Registers::new(place.peripherals[0]);
                let model = ApbCtrl::new(registers, self.random.clone());
                self.model(place, model, |_| async {});
            }
            ["gpiosd"] => self.model(place, SigmaDelta::new(), |_| async {}),
            ["bb" | "nrx" | "fe" | "fe2"] if let Some(radio) = Radio::new(&place.name()) => {
                self.model(place, radio, |_| async {});
            }
            ["sha"] => self.model(place, Sha::new(), |_| async {}),
            ["ana_i2c"] => self.model(place, AnaI2c::new(), |_| async {}),
            ["systimer"] => self.model(place, Systimer::new(source()?), systimer::run),
            ["efuse"] => {
                self.model(place, Efuse::new(source()?, self.efuses.clone()), |_| async {});
            }
            ["timg"] => {
                let group = usize::from(place.name() == "TIMG1");
                let timg = Timg::new(group, [source()?, source()?], self.rtc_cntl);
                self.model(place, timg, timg::run);
            }
            ["uart"] => {
                let index = usize::from(place.name() == "UART1");
                self.model(place, Uart::new(index, source()?), uart::run);
            }
            ["usb_device"] if let Some(wires) = self.usb => {
                let device = UsbDevice::new(source()?, self.rtc_cntl, self.efuses.mac(), wires);
                let peripheral = Async::new(Block::new(place, device), usb_device::run);
                let (first, last) = (place.first, place.last);
                let id = self.builder.peripheral(&place.name(), first, last, peripheral);
                self.usb_device = Some(id);
            }
            ["rtc_cntl"] => {
                self.model(
                    place,
                    RtcCntl::new(source()?, self.enable, self.efuses.wdt_delay_sel(), self.pms),
                    rtc_cntl::run,
                );
            }
            _ => {
                let (first, last) = (place.first, place.last);
                self.builder.peripheral(&place.name(), first, last, Unmodelled(place.names()));
            }
        }
        Ok(())
    }

    /// Put `model` at `place`, which does `run` of its own.
    fn model<M: Model, F: Future<Output = ()> + Send + 'static>(
        &mut self,
        place: &Place,
        model: M,
        run: impl Fn(Cx<Block<M>>) -> F + Send + 'static,
    ) {
        let peripheral = Async::new(Block::new(place, model), run);
        self.builder.peripheral(&place.name(), place.first, place.last, peripheral);
    }
}

impl Describe for Config {
    /// The supply pins of the part's package.
    fn supplies(&self) -> Vec<SupplyPin> {
        let part = self.package();
        part.map_or_else(|_| Vec::new(), |(part, _)| self.device.supply_pins_of(part))
    }

    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError> {
        self.layout(sim, wiring)
    }
}
