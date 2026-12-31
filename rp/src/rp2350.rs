//! The RP2350 with one of its Hazard3 cores, built from its description files
//! in `chips/rp2350`.
//!
//! The files cite their source, the RP2350 datasheet, build f6dffdf503a8, whose
//! sections are given here.
//!
//! # The boot ROM
//!
//! The core starts in the boot ROM, at its "RISC-V Entry Point". Its image is
//! not part of Microsim. Whoever builds the chip supplies it: 32 kB, as read
//! from address 0 of a chip, or a program of their own.
//!
//! # What is modelled
//!
//! Core 0 as a Hazard3, the boot ROM, the SRAM, and BOOTRAM with its RAM,
//! write-once bits and locks. No other peripheral has a model yet: touching one
//! stops the run with a fault that names the register. So does the use of the
//! external memory, of the USB controller's RAM, of the OTP and of the debug
//! components. The Cortex-M33s are not there, and neither is core 1. A pad
//! cannot be wired.
//!
//! The core voltage regulator holds its output, VREG_LX, at 1.1 V, which is its
//! average: the switching is not modelled. DVDD is on it unless the board
//! supplies it with something else.
//!
//! An address that the datasheet does not list is a bus error, which the core
//! takes as an exception (section 2.2). Between the peripherals from
//! 0x5000_0000 on and in the SIO the datasheet does not say how far each
//! reaches, and there an access stops the run.
//!
//! ACCESSCTRL, which filters accesses, is as after reset: a program in U-mode
//! reaches the memories. Its access to a peripheral stops the run.
//!
//! The SRAM reads as zero after power-on, where the chip's holds anything.
//!
//! # Timing
//!
//! The core runs at the frequency of the ring oscillator after reset, the
//! parameter `fROSC`. An access of BOOTRAM takes one cycle, where the chip has
//! three for a read and four for a write (section 4.3).

use std::ops::RangeInclusive;
use std::sync::OnceLock;

use microsim_core::chip::{BuildError, NoSuchPad, SupplyPin, Wiring};
pub use microsim_core::param::Param;
use microsim_core::param::{Parameter, Params};
use microsim_core::part::SetupError;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
pub use microsim_core::sim::Stop;
use microsim_core::{PeripheralFault, sim};
use microsim_desc::{Chip, Core, Error, Hazard3Core, Part, param_set};
use microsim_riscv::hazard3;
use microsim_riscv::hazard3::mcu::{Builder, Config as CoreConfig, Describe};
pub use microsim_riscv::hazard3::mcu::{Mcu, Standalone};

use crate::BLOCK;
use crate::bootram::{self, BootRam};
use crate::bus::{Names, Unmodelled, check};
use crate::regulator::{output_add, supply_net};

/// The family file.
const FAMILY: &str = include_str!("../chips/rp2350/family.toml");

/// Every kind of peripheral on the chip, by name.
const KINDS: &[(&str, &str)] = &[
    ("accessctrl", include_str!("../chips/rp2350/accessctrl.toml")),
    ("adc", include_str!("../chips/rp2350/adc.toml")),
    ("bootram", include_str!("../chips/rp2350/bootram.toml")),
    ("busctrl", include_str!("../chips/rp2350/busctrl.toml")),
    ("clocks", include_str!("../chips/rp2350/clocks.toml")),
    ("coresight_trace", include_str!("../chips/rp2350/coresight_trace.toml")),
    ("dma", include_str!("../chips/rp2350/dma.toml")),
    ("eppb", include_str!("../chips/rp2350/eppb.toml")),
    ("glitch_detector", include_str!("../chips/rp2350/glitch_detector.toml")),
    ("hstx_ctrl", include_str!("../chips/rp2350/hstx_ctrl.toml")),
    ("hstx_fifo", include_str!("../chips/rp2350/hstx_fifo.toml")),
    ("i2c", include_str!("../chips/rp2350/i2c.toml")),
    ("io_bank0", include_str!("../chips/rp2350/io_bank0.toml")),
    ("io_qspi", include_str!("../chips/rp2350/io_qspi.toml")),
    ("otp", include_str!("../chips/rp2350/otp.toml")),
    ("pads_bank0", include_str!("../chips/rp2350/pads_bank0.toml")),
    ("pads_qspi", include_str!("../chips/rp2350/pads_qspi.toml")),
    ("pio", include_str!("../chips/rp2350/pio.toml")),
    ("pll", include_str!("../chips/rp2350/pll.toml")),
    ("powman", include_str!("../chips/rp2350/powman.toml")),
    ("psm", include_str!("../chips/rp2350/psm.toml")),
    ("pwm", include_str!("../chips/rp2350/pwm.toml")),
    ("qmi", include_str!("../chips/rp2350/qmi.toml")),
    ("resets", include_str!("../chips/rp2350/resets.toml")),
    ("rosc", include_str!("../chips/rp2350/rosc.toml")),
    ("sha256", include_str!("../chips/rp2350/sha256.toml")),
    ("sio", include_str!("../chips/rp2350/sio.toml")),
    ("spi", include_str!("../chips/rp2350/spi.toml")),
    ("syscfg", include_str!("../chips/rp2350/syscfg.toml")),
    ("sysinfo", include_str!("../chips/rp2350/sysinfo.toml")),
    ("tbman", include_str!("../chips/rp2350/tbman.toml")),
    ("ticks", include_str!("../chips/rp2350/ticks.toml")),
    ("timer", include_str!("../chips/rp2350/timer.toml")),
    ("trng", include_str!("../chips/rp2350/trng.toml")),
    ("uart", include_str!("../chips/rp2350/uart.toml")),
    ("usbctrl_regs", include_str!("../chips/rp2350/usbctrl_regs.toml")),
    ("watchdog", include_str!("../chips/rp2350/watchdog.toml")),
    ("xip_aux", include_str!("../chips/rp2350/xip_aux.toml")),
    ("xip_ctrl", include_str!("../chips/rp2350/xip_ctrl.toml")),
    ("xosc", include_str!("../chips/rp2350/xosc.toml")),
];

const CHIP: &str = include_str!("../chips/rp2350/rp2350.toml");

/// The addresses that each peripheral on the APB has: table 13 has one every 32
/// kB. The registers are there four times, for atomic access (section 2.1.3),
/// and again from 0x4000 on, where a narrow write is not replicated (section
/// 2.1.5).
const APB_SLOT: u32 = 0x8000;

/// Where the datasheet does not say how far each peripheral reaches: those on
/// the AHB, from the first to the last of table 14, and the SIO with its
/// Non-secure alias (table 15).
const UNSIZED: [RangeInclusive<u32>; 2] = [0x5000_0000..=0x507F_FFFF, 0xD000_0000..=0xD003_FFFF];

/// The external memory's windows, by their names in the description.
const XIP: [&str; 4] =
    ["xip", "xip_nocache_noalloc", "xip_maintenance", "xip_nocache_noalloc_notranslate"];

/// What the use of the external memory stops the run with.
const EXTERNAL: &str = "the external memory";

/// What else has no model and is no peripheral with registers in the
/// description: its name on the bus, its addresses, and what a fault says of
/// it. Tables 13 to 15 have where each starts.
const AREAS: [(&str, RangeInclusive<u32>, &str); 4] = [
    ("OTP_DATA", 0x4013_0000..=0x4013_FFFF, "the contents of the OTP"),
    ("CORESIGHT_PERIPH", 0x4014_0000..=0x4014_FFFF, "a debug component of CoreSight"),
    ("USBCTRL_DPRAM", 0x5010_0000..=0x5010_0FFF, "the USB controller's RAM"),
    ("SIO_NONSEC", 0xD002_0000..=0xD002_0FFF, "the Non-secure SIO"),
];

/// The RP2350, as its description files give it, with the parts RP2350A and
/// RP2350B.
///
/// Its core is the Cortex-M33, which the chip starts with by default, and the
/// alternative is the Hazard3.
pub fn description() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, CHIP)
}

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| description().unwrap_or_else(|error| panic!("{error}")))
}

/// What an RP2350 is built from: its description, its part, its boot ROM and
/// its parameters.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Chip,
    /// The part, which decides the package.
    part: Option<String>,
    rom: Vec<u8>,
    params: Params,
}

impl Config {
    /// The chip `device` with `rom` as its boot ROM, and its parameters as the
    /// simulation chooses them. Building it fails until it is given its part.
    pub fn new(device: &'static Chip, rom: &[u8]) -> Config {
        Config { device, part: None, rom: rom.to_vec(), params: Params::default() }
    }

    /// The part, `RP2350A` or `RP2350B`. Building the chip fails if the
    /// description has no such part.
    pub fn part(mut self, part: &str) -> Config {
        self.part = Some(part.to_owned());
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as `"fROSC"`,
    /// to one of the datasheet's values or to a value of its own within the
    /// datasheet's limits. See [`microsim_core::param`].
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
        let Chip { name, parameters, .. } = self.device;
        param_set(name, parameters, &[], &mut self.params, symbol, value, force)?;
        Ok(self)
    }

    fn part_find(&self) -> Result<&'static Part, String> {
        let Some(name) = &self.part else {
            let parts: Vec<_> = self.device.parts.iter().map(|part| &part.name[..]).collect();
            return Err(format!("give its part with Config::part, one of {}", parts.join(", ")));
        };
        self.device.part(name).ok_or_else(|| format!("it has no part {name}"))
    }

    /// The core and what of the bus belongs to it.
    fn core_config(&self, core: &Hazard3Core) -> Result<CoreConfig, String> {
        let mut config = CoreConfig::new(hazard3::Config {
            reset_vector: core.reset_vector,
            mtvec_reset: core.mtvec,
            hart_id: 0,
            irqs: core.interrupts,
        });
        // Section 2.1.6: the monitor "observes all transfers on SRAM".
        config.exclusive = Some(memory(self.device, "sram")?);
        for name in XIP {
            config.code_unmodelled.push((memory(self.device, name)?, EXTERNAL));
        }
        // Section 10.6: ACCESSCTRL decides, and after reset it lets U-mode
        // reach the memories.
        config.user_unmodelled = Some("an access to a peripheral in U-mode");
        Ok(config)
    }

    /// The chip. No pad of it can be wired.
    fn layout(self, sim: &mut sim::Builder, wiring: &Wiring) -> Result<Builder, BuildError> {
        let chip = self.device;
        let refused = |why| BuildError::Config { chip: chip.name.clone(), why };
        let part = self.part_find().map_err(refused)?;
        if let Some(pad) = wiring.pads.keys().next().cloned() {
            let pads = Vec::new();
            return Err(BuildError::NoSuchPad(NoSuchPad { chip: part.name.clone(), pad, pads }));
        }
        let Some(Core::Hazard3(core)) = &chip.alternative_core else {
            return Err(refused("its description does not have a Hazard3".into()));
        };
        let config = self.core_config(core).map_err(refused)?;
        let rosc_hz = crate::rosc_hz(chip, &self.params, sim).map_err(refused)?;
        let mut builder = Builder::new(&part.name, config, rosc_hz);

        // Section 6.3: the regulator "will power up as soon as its supplies are
        // available", with 1.1 V.
        let supplies = chip.supply_pins_of(part);
        if let Some(out) = supply_net(&supplies, &wiring.supplies, "VREG_LX") {
            output_add(sim, out);
        }

        let rom = memory(chip, "rom").map_err(refused)?;
        if self.rom.len() != size(&rom) as usize {
            let (given, size) = (self.rom.len(), size(&rom));
            let why = format!("the boot ROM's image has {given} bytes, and the ROM {size}");
            return Err(refused(why));
        }
        let sram = memory(chip, "sram").map_err(refused)?;
        builder.rom("rom", *rom.start(), self.rom);
        builder.memory("sram", *sram.start(), size(&sram), true, 0);

        // The addresses that something has, to find those that nothing has.
        let mut claimed = Vec::new();
        for name in XIP {
            let window = memory(chip, name).map_err(refused)?;
            builder.peripheral(name, *window.start(), *window.end(), Area(EXTERNAL));
        }
        for (name, area, what) in AREAS {
            builder.peripheral(name, *area.start(), *area.end(), Area(what));
            claimed.push(area);
        }
        for peripheral in &chip.peripherals {
            // Section 2.2.7: "These addresses are only accessible to Arm
            // processors: RISC-V processors will return a bus fault."
            if peripheral.kind == "eppb" {
                continue;
            }
            let name = &peripheral.name;
            let base = peripheral.base.ok_or_else(|| refused(format!("its {name} has no base")))?;
            // Section 2.1.3: the SIO does not support atomic access.
            let last = base + (if peripheral.kind == "sio" { BLOCK } else { APB_SLOT } - 1);
            let names = Names::new(peripheral, base);
            if peripheral.kind == "bootram" {
                check(&chip.name, peripheral, base, bootram::REGISTERS)?;
                let ram = memory(chip, "boot_ram").map_err(refused)?;
                builder.peripheral(name, base, last, BootRam::new(names, size(&ram)));
            } else {
                builder.peripheral(name, base, last, Unmodelled(names));
            }
            claimed.push(base..=last);
        }
        let what = "an address that the datasheet does not describe";
        let undescribed = builder.unmapped("UNDESCRIBED", Area(what));
        for gap in UNSIZED.iter().flat_map(|window| gaps(window, &claimed)) {
            builder.claim(undescribed, *gap.start(), *gap.end());
        }
        builder.starts_as_built();
        Ok(builder)
    }
}

impl Describe for Config {
    /// The supply pins of the part's package.
    fn supplies(&self) -> Vec<SupplyPin> {
        self.part_find().map_or_else(|_| Vec::new(), |part| self.device.supply_pins_of(part))
    }

    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError> {
        self.layout(sim, &wiring)
    }
}

/// The addresses of the memory `name` of `chip`.
fn memory(chip: &Chip, name: &str) -> Result<RangeInclusive<u32>, String> {
    let memory = chip.memories.iter().find(|memory| memory.name == name);
    let memory = memory.ok_or_else(|| format!("its description has no memory {name}"))?;
    let size = memory.size.ok_or_else(|| format!("its description gives no size of {name}"))?;
    Ok(memory.start..=memory.start + (size - 1))
}

fn size(range: &RangeInclusive<u32>) -> u32 {
    range.end() - range.start() + 1
}

/// The parts of `window` that none of `claimed` has.
fn gaps(window: &RangeInclusive<u32>, claimed: &[RangeInclusive<u32>]) -> Vec<RangeInclusive<u32>> {
    let mut inside: Vec<_> =
        claimed.iter().filter(|range| window.contains(range.start())).collect();
    inside.sort_by_key(|range| *range.start());
    let (mut gaps, mut next) = (Vec::new(), *window.start());
    for range in inside {
        if next < *range.start() {
            gaps.push(next..=range.start() - 1);
        }
        next = range.end() + 1;
    }
    if next <= *window.end() {
        gaps.push(next..=*window.end());
    }
    gaps
}

/// Addresses that stop the run when they are touched, with what is there.
struct Area(&'static str);

impl MemoryMapped for Area {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: self.0 })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: self.0 })
    }
}

impl Peripheral for Area {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
