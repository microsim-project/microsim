//! The RP2350 with its two cores, each a Cortex-M33 or a Hazard3, built from
//! its description files in `chips/rp2350`.
//!
//! The files cite their source, the RP2350 datasheet, build f6dffdf503a8, whose
//! sections are given here.
//!
//! # The boot ROM
//!
//! Both cores start in the boot ROM: a Cortex-M33 with the vector table at its
//! start, and a Hazard3 at its "RISC-V Entry Point". Its image is not part of
//! Microsim. Whoever builds the chip supplies it: 32 kB, as read from address 0
//! of a chip, or a program of their own. Raspberry Pi publishes the images of
//! the revisions A2, A3 and A4 as `bootrom-combined.bin` in the releases of
//! <https://github.com/raspberrypi/pico-bootrom-rp2350>.
//!
//! It starts a program for either architecture from the flash. Its USB and UART
//! boot loaders are not tested, and stop the run at the first register without
//! a model. Core 1
//! sleeps in it until core 0 launches it. In a ROM of your own both cores run
//! the same code, which the SIO's CPUID tells apart.
//!
//! # The architecture
//!
//! The chip starts with the Cortex-M33, as it is sold, or with the Hazard3 if
//! [`Config::boot_arch`] says so. ARCHSEL of the OTP chooses the one that the
//! next reset of the core starts. The boot ROM does so for a program for the
//! other one, which takes it a reset by the watchdog. [`Processor`] tells which
//! of the two it is.
//!
//! The Cortex-M33 is an r1p0, with its Security Extension, MPU, FPU and DSP
//! instructions, and with what the chip adds: the coprocessors GPIOC, DCP and
//! RCP, the attribution of addresses, the masks that make an interrupt an NMI,
//! and a global exclusive monitor for the SRAM. An RCP fault is a finding. TT
//! does not give the region of the external memory or the SRAM, as the
//! datasheet has no numbers for them. SysTick counts the core's clock: its
//! reference, a tick generator, has no model, and choosing it stops the run.
//! The cycles of the core are provisional.
//!
//! # What is modelled
//!
//! The boot ROM, the SRAM, and BOOTRAM with its RAM, write-once bits and locks.
//!
//! The two cores, [`Mcu::cpu`] and, with [`Mcu::core`], core 1. They do not
//! slow each other down at the memories, as they do on the chip when both
//! access the same bank. Each has its own interrupts of the pins' banks and the
//! FIFOs, its own NMI mask, and its own bit of ARCHSEL. The FIFOs between them
//! pass four words each way, and the doorbells eight flags. An event of one
//! wakes the other, an RCP fault of one is an NMI of both, and the power-on
//! state machine resets core 1 alone.
//!
//! What gets the chip to its full speed: RESETS, the power-on state machine,
//! the clock generators, the crystal and ring oscillators, both PLLs and the
//! tick generators. Each has its limits in the documentation of its model. The
//! crystal goes between the pads XIN and XOUT. The low-power oscillator
//! can clock `clk_ref`, at the frequency that the parameter `fLPOSC` gives.
//!
//! The clock gates: an access to a peripheral without its clock is a fault, and
//! one that works by itself stands still. While both cores sleep the chip is in
//! the SLEEP state, with the gates of SLEEP_EN0 and SLEEP_EN1. A Hazard3 has to
//! sleep with msleep.POWERDOWN for that.
//! The DORMANT state stops the crystal or the ring oscillator until a pin or
//! the always-on timer wakes the chip.
//!
//! From revision A3 on the boot ROM leaves the ring oscillator at four times
//! its frequency after reset. As the chip leaves DORMANT, the Pico SDK 2.3.1
//! runs `clk_ref` from it undivided, at some 44 MHz, where 25 MHz is the limit
//! (section 8.2.2). That is a fault. Firmware that sets DIV of ROSC to 8 before
//! has none.
//!
//! The GPIOs of the part's package, [`GPIOS`], and the pins of the QSPI bank,
//! [`QSPI`], with the SIO as their function, or for a GPIO an SPI, a UART, an
//! I2C, the PWM or a PIO block: the function select, the overrides of the
//! output and the interrupts of IO_BANK0 and IO_QSPI, the pads with their
//! isolation latches, and the SIO's registers for the pins. Every pad is
//! isolated after reset, with the input of a GPIO's disabled, so the firmware
//! sets both first (section 9.3). On revision A2 the inputs of the GPIOs leak
//! (erratum RP2350-E9): a pin that only its pad's pull-down is to bring back to
//! low is a finding when it is read. Other functions, the override of an input
//! and that of an interrupt, bus keeper mode, the status registers, the USB
//! controller's pins as GPIOs have no model. VOLTAGE_SELECT selects
//! a bank's input thresholds for 1.8 V, and doing so at a higher IOVDD is a
//! finding.
//!
//! The pin RUN, the chip's external reset, and the watchdog with the resets
//! that WDSEL of the power-on state machine selects, from the clock generators
//! and RESETS on.
//!
//! Of the SIO beside that the spinlocks, which a write to a register above them
//! releases too (erratum RP2350-E2), the interpolators, and the platform timer
//! and software interrupts of RISC-V. The TMDS encoders and the Non-secure SIO
//! have no model.
//!
//! The timers TIMER0 and TIMER1, each on its own tick generator or on
//! `clk_sys`. The PWM with its twelve slices, on the pins that have it as their
//! function, and both of its interrupts.
//!
//! The three PIO blocks, of version 1, with all that it adds: the IRQ flags and
//! the operations of CTRL between neighbouring blocks, GPIOBASE, which the
//! RP2350B has pins for, and the random access to the RX FIFOs. All three are
//! Secure, as after reset.
//!
//! The UARTs, clocked by `clk_peri`, on all their pins. Hardware flow control
//! has no model.
//!
//! The SPIs, clocked by `clk_peri` too, as masters in the Motorola frame
//! format. TX is released between the frames.
//!
//! The I2Cs, as masters with 7-bit addresses in standard and fast mode.
//!
//! The ADC, which converts the voltages of the part's pins and of its
//! temperature sensor.
//!
//! The DMA with its sixteen channels, paced by the DREQs of the peripherals
//! above or its timers, its four interrupts and the sniffer. Its security
//! levels and its memory protection unit are as after reset, and their
//! registers have no model. ACCESSCTRL keeps it from the clocks, the power
//! manager and what else section 10.6.2.1 lists: an access there is a bus
//! error, which halts the channel.
//!
//! The random number generator TRNG with raw samples, which follow from the
//! simulation's seed, and the SHA-256 accelerator.
//!
//! The OTP, as it is on a blank device but for the default architecture. It can
//! be read and not programmed.
//!
//! The QMI, with a flash on the QSPI bank's pins for its first chip select, and
//! the XIP cache in front of it: every format of a read but those at a double
//! transfer rate, the address translation, the direct mode, the maintenance of
//! the cache and its lines as an SRAM. The board has the flash, such as the
//! W25Q16JV of `microsim-parts`. Writes to the external memory, the second chip
//! select, the streaming of data, the performance counters and settings of
//! XIP_CTRL for Non-secure accesses alone have no model. The time between the
//! last sample of the data and the core's use of it, and which line the cache
//! evicts, are the model's own, as the datasheet does not give them.
//!
//! The USB controller, as a full-speed device or a host, on the pins [`USB`].
//! Its PHY is isolated after reset, and no host sees the device before firmware
//! clears PHY_ISO of MAIN_CTRL. Devices behind a hub, VBUS on a GPIO, the
//! watchdog of the device's state machine and the pins as GPIOs have no model.
//!
//! What else the boot ROM uses: the cause of the last reset, the scratch
//! registers and the boot vector of POWMAN, and of ACCESSCTRL and SYSCFG a
//! register each.
//!
//! The power states, which power the cores, the XIP memories and the SRAM down,
//! and what wakes the chip from one: a pin or the always-on timer.
//!
//! The always-on timer, which counts milliseconds of the low-power oscillator
//! or the crystal's, over a reset by the watchdog too, and raises its alarm. A
//! pin as its tick has no model.
//!
//! No other peripheral has a model yet, such as the HSTX: touching one stops
//! the run with a fault that names the register. So does the use of the debug
//! components.
//!
//! The core voltage regulator holds its output, VREG_LX, at 1.1 V, which is its
//! average: the switching is not modelled, and neither is another voltage. DVDD
//! is on it unless the board supplies it with something else. The power-on
//! reset and the brown-out detector watch DVDD.
//!
//! An address that the datasheet does not list is a bus error, which the
//! Hazard3 takes as an exception (section 2.2). With the Cortex-M33 it stops
//! the run. Between the peripherals from
//! 0x5000_0000 on and in the SIO the datasheet does not say how far each
//! reaches, and there an access stops the run.
//!
//! ACCESSCTRL, which filters accesses, is as after reset. Code of the
//! Cortex-M33 that is not Secure or not privileged gets a BusFault where that
//! refuses it. The Non-secure view of the SIO has no model. On the Hazard3 a
//! program in U-mode reaches the memories, the external one too. Its access to
//! a peripheral stops the run.
//!
//! The chip is of the silicon revision that its boot ROM is of. See
//! [`Config::revision`].
//!
//! The SRAM reads as zero after power-on, where the chip's holds anything.
//!
//! # Timing
//!
//! The core runs at the frequency of the ring oscillator after reset, the
//! parameter `fROSC`, until the firmware chooses another clock. An access of
//! BOOTRAM takes one cycle, where the chip has three for a read and four for a
//! write (section 4.3).

use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::sync::{Arc, OnceLock};

use microsim_core::chip::{
    self, BuildError, DomainId, NoSuchPad, SecondCore, SupplyPin, Wiring, layout, oscillator,
};
pub use microsim_core::param::Param;
use microsim_core::param::{Parameter, Params};
use microsim_core::part::SetupError;
use microsim_core::peripheral::task::Async;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, PeripheralId, Reset, Size};
pub use microsim_core::sim::Stop;
use microsim_core::sim::net::{Electrical, NetId, Rails};
use microsim_core::sim::{Measured, Sim};
use microsim_core::{PeripheralFault, sim};
use microsim_desc::{
    Chip, Core, Error, Hazard3Core, Part, Peripheral as Described, Revision, param_set,
};
use microsim_riscv::hazard3;

use crate::accessctrl::{self, Accessctrl, Filter};
use crate::adc::{self, Adc};
use crate::bootram::{self, BootRam};
use crate::brown_out::{self, Detector, Limits};
use crate::bus::{Block, Bus, Modelled, Names, Unmodelled, check};
use crate::clocks::gates::{self, Gated, To};
use crate::clocks::{self, Clocks};
use crate::dma::{self, Dma};
use crate::dreq::{Dreq, Source};
use crate::eppb::{self, Eppb};
use crate::i2c::{self, I2c};
use crate::io_bank::{self, IoBank};
use crate::otp::{self, Otp};
use crate::pads_bank0::{self, PadsBank0};
use crate::pads_qspi::{self, PadsQspi};
use crate::pio::{self, Pio};
use crate::pll::{self, Pll};
use crate::powman::{self, Powman};
pub use crate::processor::{Architecture, Processor};
use crate::processor::{Setup, Socket, arm_config, core_line, software_line};
use crate::psm::{self, Psm};
use crate::pwm::{self, Pwm};
use crate::qmi::ctrl::XipCtrl;
use crate::qmi::window::External;
use crate::qmi::{self, Qmi};
use crate::regulator::{Output, supply_net};
use crate::resets::{self, Resets};
use crate::rosc::{self, Rosc};
use crate::sha256::{self, Sha256};
use crate::sio::{self, Sio};
use crate::spi::{self, Spi};
use crate::syscfg::{self, Rp2350Syscfg};
use crate::sysinfo::{self, Rp2350Sysinfo};
use crate::ticks::{self, Ticks};
use crate::timer::{self, Timer};
use crate::trng::{self, Trng};
use crate::uart::{self, Uart};
use crate::usb::{self, Controller, Usb};
use crate::watchdog::{self, Watchdog};
use crate::xosc::{self, Xosc};
use crate::{BLOCK, Common, Shared, io_bank0, io_qspi, pad, reset, voltage_select};

/// An RP2350: a device in a [`Sim`].
pub type Mcu = chip::Machine<Processor>;

/// A simulation with a single RP2350 in it.
pub type Standalone = chip::Standalone<Processor>;

/// The chip as it is put together around its processor.
type Builder = layout::Builder<Setup>;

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

/// Those that U-mode, whose accesses are Non-secure, does not reach.
const SECURE_XIP: [&str; 2] = ["xip_maintenance", "xip_nocache_noalloc_notranslate"];

/// The electrical characteristics of the model's drivers on nets inside the
/// chip, which nothing outside it loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// What else has no model and is no peripheral with registers in the
/// description: its name on the bus, its addresses, and what a fault says of
/// it. Tables 13 to 15 have where each starts.
const AREAS: [(&str, RangeInclusive<u32>, &str); 2] = [
    ("CORESIGHT_PERIPH", 0x4014_0000..=0x4014_FFFF, "a debug component of CoreSight"),
    ("SIO_NONSEC", 0xD002_0000..=0xD002_0FFF, "the Non-secure SIO"),
];

/// The pins of the user bank, GPIO0 to GPIO47. The RP2350A has those up to
/// GPIO29.
pub const GPIOS: [&str; 48] = pad::GPIOS;

/// The pins of the QSPI bank.
pub const QSPI: [&str; 6] = pad::QSPI;

/// The pins of the USB, D+ and D−.
pub const USB: [&str; 2] = ["USB_DP", "USB_DM"];

/// The chip's external reset, which holds it in reset while low. It has a
/// pull-up.
pub const RUN: &str = pad::RUN;

/// The pads of the crystal oscillator.
const CRYSTAL: [&str; 2] = ["XIN", "XOUT"];

/// CLK_SYS_CTRL after reset from revision A3 on: `clk_sys` runs from its
/// auxiliary source, the ring oscillator (table 591). On A2 it is 0, and
/// `clk_sys` runs from `clk_ref` (section 8.1.1).
const SYS_CTRL_FROM_A3: u32 = 0x41;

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
    revision: Option<&'static Revision>,
    params: Params,
    temperature: Option<Measured<f64>>,
    boot_arch: Architecture,
}

impl Config {
    /// The chip `device` with `rom` as its boot ROM, and its parameters as the
    /// simulation chooses them. Building it fails until it is given its part.
    pub fn new(device: &'static Chip, rom: &[u8]) -> Config {
        Config {
            device,
            part: None,
            rom: rom.to_vec(),
            revision: None,
            params: Params::default(),
            temperature: None,
            boot_arch: Architecture::default(),
        }
    }

    /// The part, `RP2350A` or `RP2350B`. Building the chip fails if the
    /// description has no such part.
    pub fn part(mut self, part: &str) -> Config {
        self.part = Some(part.to_owned());
        self
    }

    /// The same chip with `rom` as its boot ROM.
    pub(crate) fn with_rom(self, rom: &[u8]) -> Config {
        Config { rom: rom.to_vec(), ..self }
    }

    /// Build the chip as its silicon revision `name`: `"A2"`, `"A3"` or `"A4"`.
    /// What the clocks are after reset is then that revision's.
    ///
    /// Without it, the chip is of the revision that its boot ROM is of, as each
    /// has another version of Raspberry Pi's. With a ROM of your own it is an
    /// A4. Building the chip with another revision's boot ROM fails.
    pub fn revision(mut self, name: &str) -> Result<Config, SetupError> {
        self.revision = Some(crate::revision(self.device, name)?);
        Ok(self)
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

    /// The architecture that the chip starts with: the OTP's flag BOOT_ARCH,
    /// which is clear on a chip as it is sold, for the Cortex-M33.
    ///
    /// The boot ROM changes to the other for a program of that.
    pub fn boot_arch(self, architecture: Architecture) -> Config {
        Config { boot_arch: architecture, ..self }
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
        param_set(name, parameters, &pulled(), &mut self.params, symbol, value, force)?;
        Ok(self)
    }

    fn part_find(&self) -> Result<&'static Part, String> {
        let Some(name) = &self.part else {
            let parts: Vec<_> = self.device.parts.iter().map(|part| &part.name[..]).collect();
            return Err(format!("give its part with Config::part, one of {}", parts.join(", ")));
        };
        self.device.part(name).ok_or_else(|| format!("it has no part {name}"))
    }

    /// The supply pins of the part's package.
    pub(crate) fn supplies(&self) -> Vec<SupplyPin> {
        self.part_find().map_or_else(|_| Vec::new(), |part| self.device.supply_pins_of(part))
    }

    /// What the processors are made from.
    fn setup(&self, revision: &str) -> Result<Setup, String> {
        let chip = self.device;
        let Core::Armv8m(arm) = &chip.core else {
            return Err("its description does not have a Cortex-M33".into());
        };
        let Some(Core::Hazard3(hazard3)) = &chip.alternative_core else {
            return Err("its description does not have a Hazard3".into());
        };
        let ram = ("USBCTRL_DPRAM", memory(chip, "usb_dpsram")?);
        let otp = chip.peripheral("OTP").and_then(|otp| otp.base).ok_or("it has no OTP")?;
        let rows = ("OTP", otp + otp::DATA..=otp + otp::DATA + (otp::DATA_SIZE - 1));
        let [(debug, area, _), _] = AREAS;
        Ok(Setup {
            arm: arm_config(arm, revision, &memory(chip, "sram")?),
            hazard3: self.hazard3_config(hazard3)?,
            socket: Arc::new(Socket::new(self.boot_arch)),
            filter: Filter::new(chip, APB_SLOT, &[ram, rows, (debug, area)]),
        })
    }

    /// The Hazard3 and what of the bus belongs to it.
    fn hazard3_config(&self, core: &Hazard3Core) -> Result<hazard3::mcu::Config, String> {
        let mut config = hazard3::mcu::Config::new(hazard3::Config {
            reset_vector: core.reset_vector,
            mtvec_reset: core.mtvec,
            hart_id: 0,
            irqs: core.interrupts,
            // Section 6.5.2: "A system-level clock request handshake holds the
            // processors off the bus until the clocks are re-enabled." It does
            // not say for how long.
            // TODO: measure it on hardware.
            power_up: Some(0),
        });
        // Section 2.1.6: the monitor "observes all transfers on SRAM".
        config.exclusive = Some(memory(self.device, "sram")?);
        for name in XIP {
            config.code.push(memory(self.device, name)?);
        }
        // Section 10.6: ACCESSCTRL decides, and after reset it lets U-mode
        // reach the memories.
        config.user_unmodelled = Some("an access to a peripheral in U-mode");
        // Table 450: MAINT_NONSEC and NO_UNTRANSLATED_NONSEC, whose other
        // settings have no model.
        for name in SECURE_XIP {
            config.user_refused.push(memory(self.device, name)?);
        }
        Ok(config)
    }

    /// The chip, with the pads that `wiring` names on the board's nets. Fails
    /// if its part has no such pad.
    pub(crate) fn layout(
        self,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError> {
        let chip = self.device;
        let refused = |why| BuildError::Config { chip: chip.name.clone(), why };
        let part = self.part_find().map_err(refused)?;
        let named = wire(sim, wiring.pads, chip, part)?;
        let Some(rails) = wiring.rails else { return Err(refused("it is on no rails".into())) };
        // Table 464: "'M', 'u', 0x02" at 0x10, and the version at 0x13.
        let revision = crate::revision_built(chip, self.revision, &self.rom, 2).map_err(refused)?;
        let from_a3 = revision.name != "A2";
        let setup = self.setup(&revision.name).map_err(refused)?;
        let (socket, filter) = (setup.socket.clone(), setup.filter.clone());
        let hz = |symbol| crate::oscillator_hz(chip, &self.params, symbol, sim).map_err(refused);
        let (rosc_hz, lposc_hz) = (hz("fROSC")?, hz("fLPOSC")?);
        let characteristics =
            crate::characteristics(chip, &self.params, &pulled(), sim).map_err(refused)?;
        let mut builder = Builder::new(&part.name, setup, rosc_hz);
        for &(name, net) in &named {
            builder.pad(name, net);
        }

        let supplies = chip.supply_pins_of(part);
        let (regulator, detector) =
            core_supply_add(chip, &self.params, &supplies, &wiring.supplies, rails, sim)
                .map_err(refused)?;

        memories_add(chip, self.rom, &mut builder).map_err(refused)?;
        // Both run from reset. What interrupts each has for itself is for the
        // processors to tell.
        builder.second_core(SecondCore::default());

        let adc = (adc::Supply::new(rails, &supplies, &wiring.supplies), self.temperature);

        // The addresses that something has, to find those that nothing has.
        let (outputs, mut domains) = (Outputs::new(sim), Domains::default());
        let (on_usb, in_banks) = named[CRYSTAL.len() + 1..].split_at(USB.len());
        let dpsram = memory(chip, "usb_dpsram").map_err(refused)?;
        let mut claimed = areas_add(&mut builder, &dpsram);
        for peripheral in in_order(chip) {
            let base = peripheral
                .base
                .ok_or_else(|| refused(format!("its {} has no base", peripheral.name)))?;
            let size = match &peripheral.kind[..] {
                // Section 2.1.3: the SIO does not support atomic access.
                "sio" => BLOCK,
                "eppb" => eppb::SIZE,
                _ => APB_SLOT,
            };
            let last = base + (size - 1);
            let model = Model {
                chip,
                peripheral,
                range: (base, last),
                from_a3,
                oscillators: [rosc_hz, lposc_hz],
                gpios: gpios(chip, part).len(),
                outputs,
                usb: ([on_usb[0].1, on_usb[1].1], *dpsram.start()),
                adc: &adc,
                supply: (regulator, &detector),
                socket: &socket,
                boot_arch: self.boot_arch,
                filter: &filter,
            };
            model.add(sim, &mut builder, &mut domains)?;
            claimed.push(base..=last);
        }
        let what = "an address that the datasheet does not describe";
        let undescribed = builder.unmapped("UNDESCRIBED", Area(what));
        for gap in UNSIZED.iter().flat_map(|window| gaps(window, &claimed)) {
            builder.claim(undescribed, *gap.start(), *gap.end());
        }
        let sys_ctrl = if from_a3 { SYS_CTRL_FROM_A3 } else { 0 };
        let start = clocks::Start { rosc_hz, lposc_hz: Some(lposc_hz), sys_ctrl };
        let [input, output] = [named[0].1, named[1].1];
        let pins = oscillator::Pins { input, output, ground: rails.gnd };
        let (_, run) = named[CRYSTAL.len()];
        let common = Common {
            resets: &resets::RP2350,
            clocks: clocks::Tree::new(&clocks::variant::RP2350, start),
            crystal: (pins, pad::input_add(sim, input, &characteristics.xin_thresholds)),
            voltage_select: voltage_select::Settings::new(sim, None),
            timers: timer::RP2350.counters(chip),
            run,
        };
        reset::add(sim, &mut builder, run, &characteristics, detector.holds);
        voltage_select::add(sim, &mut builder);
        // Erratum RP2350-E9 is fixed from revision A3 on.
        let [on_qspi, on_bank0] = banks_add(sim, in_banks, outputs, &characteristics, !from_a3);
        shared_add(Shared::new(common, on_qspi, on_bank0), domains, &mut builder);
        builder.starts_as_built();
        Ok(builder)
    }
}

/// Add the core voltage regulator's output, which is there as section 6.3 has
/// it "as soon as its supplies are available", and the detector that watches
/// DVDD.
fn core_supply_add(
    chip: &Chip,
    params: &Params,
    supplies: &[SupplyPin],
    wired: &BTreeMap<String, NetId>,
    rails: Rails,
    sim: &mut sim::Builder,
) -> Result<(Output, Detector), String> {
    let regulator = Output::new(sim, supplies, wired, "VREG_LX");
    let dvdd = supply_net(supplies, wired, "DVDD").unwrap_or(rails.vcc);
    let limits = Limits::new(&brown_out::RP2350, chip, params, sim)?;
    Ok((regulator, Detector::new(&brown_out::RP2350, sim, dvdd, rails.gnd, limits)))
}

/// Add the boot ROM of `chip`, with the image `image`, and its SRAM.
fn memories_add(chip: &Chip, image: Vec<u8>, builder: &mut Builder) -> Result<(), String> {
    let (rom, sram) = (memory(chip, "rom")?, memory(chip, "sram")?);
    if image.len() != size(&rom) as usize {
        let (given, size) = (image.len(), size(&rom));
        return Err(format!("the boot ROM's image has {given} bytes, and the ROM {size}"));
    }
    builder.rom("rom", *rom.start(), image);
    builder.memory("sram", *sram.start(), size(&sram), true, 0);
    Ok(())
}

/// Add [`AREAS`] to the bus. Gives their addresses, and those of the USB
/// controller's RAM `dpsram`, which are not a peripheral's of the description.
fn areas_add(builder: &mut Builder, dpsram: &RangeInclusive<u32>) -> Vec<RangeInclusive<u32>> {
    let mut claimed = vec![dpsram.clone()];
    for (name, area, what) in AREAS {
        builder.peripheral(name, *area.start(), *area.end(), Area(what));
        claimed.push(area);
    }
    claimed
}

/// The registers that the model of a kind of peripheral implements, if it has
/// one.
fn registers(kind: &str) -> Option<&'static [Modelled]> {
    Some(match kind {
        "accessctrl" => accessctrl::REGISTERS,
        "adc" => adc::REGISTERS,
        "bootram" => bootram::REGISTERS,
        "clocks" => clocks::variant::RP2350.registers,
        "dma" => dma::RP2350.registers,
        "eppb" => eppb::REGISTERS,
        "i2c" => i2c::REGISTERS,
        "io_bank0" => io_bank0::RP2350_REGISTERS,
        "io_qspi" => io_qspi::RP2350_REGISTERS,
        "otp" => otp::REGISTERS,
        "pads_bank0" => pads_bank0::RP2350_REGISTERS,
        "pads_qspi" => pads_qspi::RP2350_REGISTERS,
        "pio" => pio::RP2350_REGISTERS,
        "pll" => pll::REGISTERS,
        "powman" => powman::REGISTERS,
        "psm" => psm::REGISTERS,
        "pwm" => pwm::RP2350_REGISTERS,
        "qmi" => qmi::REGISTERS,
        "resets" => resets::REGISTERS,
        "rosc" => rosc::RP2350.registers,
        "sha256" => sha256::REGISTERS,
        "sio" => sio::RP2350_REGISTERS,
        "spi" => spi::REGISTERS,
        "syscfg" => syscfg::RP2350_REGISTERS,
        "sysinfo" => sysinfo::RP2350_REGISTERS,
        "ticks" => ticks::REGISTERS,
        "timer" => timer::RP2350.registers,
        "trng" => trng::REGISTERS,
        "watchdog" => watchdog::RP2350.registers,
        "uart" => uart::REGISTERS,
        "usbctrl_regs" => usb::RP2350.registers,
        "xip_ctrl" => qmi::ctrl::REGISTERS,
        "xosc" => xosc::RP2350_REGISTERS,
        _ => return None,
    })
}

/// The peripherals of `chip` with a model that RESETS can reset: the bit of
/// each, as a mask, and its address.
fn resettable(chip: &Chip) -> Vec<(u32, u32)> {
    let modelled = chip.peripherals.iter().filter(|other| registers(&other.kind).is_some());
    modelled.filter_map(|other| resets::RP2350.bit(&other.name).zip(other.base)).collect()
}

/// What the model of a peripheral of the description is made with.
struct Model<'a> {
    chip: &'a Chip,
    peripheral: &'a Described,
    /// The first and the last of its addresses.
    range: (u32, u32),
    /// The chip is of revision A3 or a later one.
    from_a3: bool,
    /// The frequencies of the ring and the low-power oscillator, in hertz.
    oscillators: [u64; 2],
    /// How many pins of the user bank its package has.
    gpios: usize,
    outputs: Outputs,
    /// The nets of [`USB`], and the address of the controller's DPSRAM.
    usb: ([NetId; 2], u32),
    /// The ADC's supply, and the temperature that its sensor measures.
    adc: &'a (adc::Supply, Option<Measured<f64>>),
    /// The regulator's output, and the brown-out detector.
    supply: (Output, &'a Detector),
    /// What the processors share with the registers, and the architecture that
    /// the chip starts with.
    socket: &'a Arc<Socket>,
    boot_arch: Architecture,
    /// What ACCESSCTRL lets through.
    filter: &'a Filter,
}

/// The outputs of peripherals that the pads follow, nets inside the chip.
#[derive(Clone, Copy)]
struct Outputs {
    /// The QMI's for the QSPI bank's pads, in the order of [`QSPI`].
    xip: [NetId; 6],
    /// The PWM's.
    pwm: pwm::Outputs<{ pwm::RP2350_SLICES }>,
    /// The PIO blocks' for the GPIOs, and the DREQs of each.
    pio: [pio::Outputs<{ GPIOS.len() }>; 3],
    pio_dreqs: [[Dreq; 8]; 3],
    /// The UARTs' transmit data and DREQs, and the nets of their receive data.
    uart: [uart::Outputs; 2],
    uart_rx: [NetId; 2],
    /// The SPIs' SCK, CSn and TX, and their DREQs.
    spi: [spi::Outputs; 2],
    /// The I2Cs' SCL and SDA, and their DREQs.
    i2c: [i2c::Outputs; 2],
    /// The DREQs of the ADC and the SHA-256.
    adc: Dreq,
    sha256: Dreq,
}

/// The peripherals of the clock domains that are not the chip's own, and what
/// is put together from several of the description.
#[derive(Default)]
struct Domains {
    /// Those on `clk_peri`, and which each is.
    peri: Vec<(To, PeripheralId)>,
    /// Those that stand still without `clk_sys`, with the gates and the address
    /// of each.
    sys: Vec<(gates::Mask, PeripheralId, u32)>,
    /// The ADC, on `clk_adc`.
    adc: Option<PeripheralId>,
    /// The USB controller, on `clk_usb`.
    usb: Option<PeripheralId>,
    /// The PIO blocks until all are there, each with its name and its
    /// addresses.
    pio: Vec<(String, (u32, u32), PioBus)>,
}

/// The chip's peripherals in the order in which they are polled at an edge.
fn in_order(chip: &Chip) -> Vec<&Described> {
    let mut peripherals: Vec<_> = chip.peripherals.iter().collect();
    peripherals.sort_by_key(|peripheral| match &peripheral.kind[..] {
        // A reset asks each in turn, and what the others keep over the
        // watchdog's is in the WDSEL of the power-on state machine.
        "psm" => 0,
        // The DMA sees their DREQs at the same edge.
        "pio" => 1,
        _ => 2,
    });
    peripherals
}

/// The number of PIO blocks (RP2350 datasheet, section 11.1.1).
const PIOS: usize = 3;

/// A PIO block on the bus.
type PioBus = Bus<Pio<{ GPIOS.len() }>>;

/// Add the PIO blocks `blocks` as one peripheral, as they see each other's IRQ
/// flags. Each of them keeps its name.
fn pio_add(blocks: Vec<(String, (u32, u32), PioBus)>, builder: &mut Builder) -> PeripheralId {
    let (mut parts, mut buses) = (Vec::new(), Vec::new());
    for (name, range, bus) in blocks {
        parts.push((name, range));
        buses.push(bus);
    }
    let blocks: [PioBus; PIOS] =
        buses.try_into().unwrap_or_else(|_| panic!("the description has three PIO blocks"));
    let (name, (base, last)) = &parts[0];
    let id = builder.peripheral(name, *base, *last, Async::new(pio::Blocks(blocks), pio::run));
    for (name, (base, last)) in &parts[1..] {
        builder.claim_part(id, name, *base, *last);
    }
    id
}

impl Domains {
    /// Have the peripheral of `model`, which is `id`, stand still without
    /// `clk_sys`.
    fn gated_add(&mut self, model: &Model, id: PeripheralId) {
        let gate = gates::RP2350.of_registers(&model.peripheral.name);
        self.sys.push((gate, id, model.range.0));
    }
}

impl Outputs {
    fn new(sim: &mut sim::Builder) -> Outputs {
        let xip = pad::QSPI.map(|name| sim.net_add(name.replace("QSPI", "XIP")));
        let uart = [0, 1].map(|index| uart::Outputs::new(sim, index));
        let uart_rx = ["UART0_RX", "UART1_RX"].map(|name| sim.net_add(name));
        let spi = [0, 1].map(|index| spi::Outputs::new(sim, index, spi::TX_RELEASED));
        let i2c = [0, 1].map(|index| i2c::Outputs::new(sim, index));
        let (pwm, adc, sha256) = (pwm::Outputs::new(sim), adc::dreq(sim), sha256::dreq(sim));
        let pio = [0, 1, 2].map(|block| pio::Outputs::new(sim, block));
        let pio_dreqs = [0, 1, 2].map(|block| pio::dreqs(sim, block, pio::Version::V1));
        Outputs { xip, pwm, pio, pio_dreqs, uart, uart_rx, spi, i2c, adc, sha256 }
    }

    /// The DREQs in the order of table 1254.
    fn dreqs(&self) -> Vec<Source> {
        let mut all = Vec::new();
        for [tx @ .., rx0, rx1, rx2, rx3] in self.pio_dreqs {
            all.extend(tx.map(Source::Tx));
            all.extend([rx0, rx1, rx2, rx3].map(Source::Rx));
        }
        all.extend(self.spi.iter().flat_map(|spi| Source::pair(spi.dreqs)));
        all.extend(self.uart.iter().flat_map(|uart| Source::pair(uart.dreqs)));
        all.extend(self.pwm.wraps.map(Source::Pulse));
        all.extend(self.i2c.iter().flat_map(|i2c| Source::pair(i2c.dreqs)));
        all.push(Source::Rx(self.adc));
        all.extend([
            Source::Unmodelled("a DMA channel paced by DREQ_XIP_STREAM"),
            Source::Unmodelled("a DMA channel paced by DREQ_XIP_QMITX"),
            Source::Unmodelled("a DMA channel paced by DREQ_XIP_QMIRX"),
            Source::Unmodelled("a DMA channel paced by DREQ_HSTX"),
            Source::Unmodelled("a DMA channel paced by DREQ_CORESIGHT"),
            Source::Tx(self.sha256),
        ]);
        all
    }
}

impl Model<'_> {
    /// Add the peripheral's model to the chip, or the faults of one without.
    fn add(
        &self,
        sim: &mut sim::Builder,
        builder: &mut Builder,
        domains: &mut Domains,
    ) -> Result<(), BuildError> {
        let Model { chip, peripheral, range: (base, last), from_a3, .. } = *self;
        let [rosc_hz, lposc_hz] = self.oscillators;
        let name = &peripheral.name;
        let names = Names::new(peripheral, base);
        if let Some(registers) = registers(&peripheral.kind) {
            check(&chip.name, peripheral, base, registers)?;
        }
        match &peripheral.kind[..] {
            "accessctrl" => self.on_bus(names, Accessctrl, builder),
            "adc" => {
                let [interrupt] = self.interrupts();
                let variant = if self.gpios == 48 { &adc::RP2350B } else { &adc::RP2350A };
                let (supply, temperature) = self.adc.clone();
                let adc = Adc::new(variant, interrupt, supply, temperature, self.outputs.adc);
                let adc = Async::new(self.bus(names, adc), adc::run);
                domains.adc = Some(builder.peripheral(name, base, last, adc));
            }
            "bootram" => {
                let ram = memory(chip, "boot_ram")
                    .map_err(|why| BuildError::Config { chip: chip.name.clone(), why })?;
                builder.peripheral(name, base, last, BootRam::new(names, size(&ram)));
            }
            "clocks" => {
                let wires = clocks::outputs::wires(sim);
                let [interrupt] = self.interrupts();
                let clocks = Clocks::new(&clocks::variant::RP2350, interrupt, wires);
                self.on_bus(names, clocks, builder);
            }
            "dma" => self.dma(names, builder),
            "eppb" => self.on_bus(names, Eppb(self.socket.clone()), builder),
            "io_bank0" | "io_qspi" | "pads_bank0" | "pads_qspi" => self.pins(names, sim, builder),
            "otp" => {
                let reference = &Sim::component(sim, sim.component()).reference;
                let (seed, gpios, boot_arch) = (sim.seed(), self.gpios, self.boot_arch);
                let device = otp::Device { seed, reference, rosc_hz, lposc_hz, gpios, boot_arch };
                let otp = Otp::new(names, &device, self.socket.clone());
                let otp = builder.peripheral(name, base, last, otp);
                let data = base + otp::DATA;
                builder.claim(otp, data, data + (otp::DATA_SIZE - 1));
            }
            "pio" => self.pio(names, builder, domains),
            "pll" => self.on_bus(names, Pll::new(usize::from(name != "PLL_SYS")), builder),
            "powman" => self.on_bus(names, self.powman(), builder),
            "psm" => self.on_bus(names, Psm::new(&psm::RP2350), builder),
            "pwm" => {
                let pwm = Pwm::<_, 2>::new(self.interrupts(), self.outputs.pwm);
                let pwm = Async::new(self.bus(names, pwm), pwm::run);
                domains.gated_add(self, builder.peripheral(name, base, last, pwm));
            }
            "qmi" => self.qmi(names, sim, builder)?,
            "resets" => self.on_bus(names, Resets::new(resettable(chip), true), builder),
            "rosc" => {
                let freqa = if from_a3 { rosc::RANDOM } else { 0 };
                self.on_bus(names, Rosc::new(&rosc::RP2350, freqa), builder);
            }
            "sha256" | "trng" => self.random(names, sim, builder, domains),
            "i2c" | "spi" | "uart" => self.serial(names, builder, domains),
            "sio" => {
                self.on_bus(names, Sio::new(&sio::RP2350, self.sio_lines()), builder);
            }
            "syscfg" => self.on_bus(names, Rp2350Syscfg::default(), builder),
            "sysinfo" => self.on_bus(names, Rp2350Sysinfo::new(from_a3, self.gpios), builder),
            "usbctrl_regs" => self.usb(names, sim, builder, domains),
            "ticks" => self.on_bus(names, Ticks, builder),
            "timer" => {
                let index = usize::from(name != "TIMER0");
                let timer = Timer::new(&timer::RP2350, index, self.interrupts());
                let timer = Async::new(self.bus(names, timer), timer::run);
                domains.gated_add(self, builder.peripheral(name, base, last, timer));
            }
            "watchdog" => self.on_bus(names, Watchdog::new(&watchdog::RP2350), builder),
            "xip_ctrl" => self.on_bus(names, XipCtrl, builder),
            "xosc" => self.on_bus(names, Xosc::new(&xosc::RP2350), builder),
            _ => {
                builder.peripheral(name, base, last, Unmodelled(names));
            }
        }
        Ok(())
    }

    /// Add the TRNG, or the SHA-256 that conditions its numbers.
    fn random(
        &self,
        names: Names,
        sim: &sim::Builder,
        builder: &mut Builder,
        domains: &mut Domains,
    ) {
        let (name, (base, last)) = (&self.peripheral.name, self.range);
        let id = if self.peripheral.kind == "trng" {
            let reference = &Sim::component(sim, sim.component()).reference;
            builder.peripheral(name, base, last, self.bus(names, Trng::new(sim.seed(), reference)))
        } else {
            let sha256 = self.bus(names, Sha256::new(self.outputs.sha256));
            builder.peripheral(name, base, last, Async::new(sha256, sha256::run))
        };
        domains.gated_add(self, id);
    }

    /// Keep a PIO block in `domains` until all are there, and add them then.
    fn pio(&self, names: Names, builder: &mut Builder, domains: &mut Domains) {
        let blocks = ["PIO0", "PIO1", "PIO2"];
        let index = blocks.iter().position(|block| self.peripheral.name == *block);
        let index = index.expect("the PIO blocks are PIO0 to PIO2");
        let Outputs { pio, pio_dreqs, .. } = self.outputs;
        let kind = (blocks[index], pio::Version::V1);
        let pio = Pio::new(kind, pio[index], pio_dreqs[index], self.interrupts());
        domains.pio.push((blocks[index].into(), self.range, self.bus(names, pio)));
        if domains.pio.len() == PIOS {
            let id = pio_add(std::mem::take(&mut domains.pio), builder);
            domains.sys.push((gates::PIOS, id, self.range.0));
        }
    }

    /// Add the DMA, with the DREQs of the peripherals.
    fn dma(&self, names: Names, builder: &mut Builder) {
        let wires = dma::Wires {
            interrupts: self.interrupts::<4>().into(),
            dreqs: self.outputs.dreqs().into(),
            refused: self.filter.dma_refused().into(),
        };
        let dma = Async::new(self.bus(names, Dma::new(&dma::RP2350, wires)), dma::run);
        let (base, last) = self.range;
        builder.peripheral(&self.peripheral.name, base, last, dma);
    }

    /// Add the USB controller, which the window of its DPSRAM is of too.
    fn usb(
        &self,
        names: Names,
        sim: &mut sim::Builder,
        builder: &mut Builder,
        domains: &mut Domains,
    ) {
        let ([interrupt], (pins, dpsram)) = (self.interrupts(), self.usb);
        let usb = self.bus(names, Usb::new(sim, pins, interrupt, &usb::RP2350));
        let usb = Async::new(Controller::new(usb, dpsram), usb::run);
        let (base, last) = self.range;
        let id = builder.peripheral(&self.peripheral.name, base, last, usb);
        builder.claim(id, dpsram, dpsram + (usb::DPSRAM_SIZE - 1));
        domains.usb = Some(id);
    }

    /// Add a UART, an SPI or an I2C, of which there are two each.
    fn serial(&self, names: Names, builder: &mut Builder, domains: &mut Domains) {
        let (name, (base, last)) = (&self.peripheral.name, self.range);
        let (index, [interrupt]) = (usize::from(name.ends_with('1')), self.interrupts());
        let Outputs { uart, uart_rx, spi, i2c, .. } = self.outputs;
        match &self.peripheral.kind[..] {
            "uart" => {
                let uart = Uart::new(index, interrupt, uart[index], uart_rx[index]);
                let uart = Async::new(self.bus(names, uart), uart::run);
                domains.peri.push((To::Uart(index), builder.peripheral(name, base, last, uart)));
            }
            "spi" => {
                let spi = Spi::new(index, interrupt, spi[index]);
                let spi = Async::new(self.bus(names, spi), spi::run);
                domains.peri.push((To::Spi(index), builder.peripheral(name, base, last, spi)));
            }
            _ => {
                let i2c = I2c::new(index, interrupt, i2c[index]);
                let i2c = Async::new(self.bus(names, i2c), i2c::run);
                domains.gated_add(self, builder.peripheral(name, base, last, i2c));
            }
        }
    }

    /// Add the function select or the pads of a bank of pins.
    fn pins(&self, names: Names, sim: &mut sim::Builder, builder: &mut Builder) {
        let (name, (base, last)) = (&self.peripheral.name, self.range);
        match &self.peripheral.kind[..] {
            "io_bank0" => {
                let Outputs { uart, uart_rx, pwm, .. } = self.outputs;
                let mut drivers = |nets: &[NetId]| {
                    nets.iter().map(|&net| sim.driver_add(net, INTERNAL)).collect()
                };
                let (rx, b) = (drivers(&uart_rx), drivers(&pwm.inputs));
                let wires = io_bank0::Wires { tx: uart.map(|outputs| outputs.txd.0).into(), rx, b };
                let bank = self.io_bank(names, &io_bank0::RP2350);
                let bank = Async::new(bank, move |cx| io_bank0::follow(cx, wires.clone()));
                builder.peripheral(name, base, last, bank.between_edges());
            }
            "io_qspi" => {
                let bank = Async::new(self.io_bank(names, &io_qspi::RP2350), io_bank::watch);
                builder.peripheral(name, base, last, bank.between_edges());
            }
            "pads_bank0" => {
                let bank = self.chip.peripheral("IO_BANK0").and_then(|bank| bank.base);
                let bank = bank.expect("the description has an address of IO_BANK0");
                self.on_bus(names, PadsBank0::rp2350(bank), builder);
            }
            _ => {
                let (bus, xip) = (self.bus(names, PadsQspi), self.outputs.xip);
                let pads = Async::new(bus, move |cx| pads_qspi::follow(cx, xip));
                builder.peripheral(name, base, last, pads);
            }
        }
    }

    /// The numbers of the peripheral's interrupts, of which its model has `N`.
    fn interrupts<const N: usize>(&self) -> [u32; N] {
        let numbers: Vec<u32> = self.peripheral.interrupts.iter().map(|one| one.number).collect();
        numbers.try_into().unwrap_or_else(|numbers: Vec<_>| {
            panic!("the description of {} has {} interrupts", self.peripheral.name, numbers.len())
        })
    }

    /// The chip's line of the peripheral's interrupt `name` for `core`, of
    /// those that each core has for itself.
    fn core_line(&self, name: &str, core: usize) -> u32 {
        let found = self.peripheral.interrupts.iter().find(|interrupt| interrupt.name == name);
        let found = found.unwrap_or_else(|| panic!("the description has no interrupt {name}"));
        core_line(core, found.number)
    }

    /// The chip's lines of the SIO's interrupts.
    fn sio_lines(&self) -> sio::Lines {
        let lines = |name| [0, 1].map(|core| self.core_line(name, core));
        sio::Lines {
            fifo: lines("IRQ_FIFO"),
            bell: lines("IRQ_BELL"),
            timer: lines("IRQ_MTIMECMP"),
            software: [0, 1].map(software_line),
        }
    }

    /// A bank of pins, which has its Secure interrupt before the Non-secure
    /// one. Each core has its own two.
    fn io_bank(&self, names: Names, variant: &'static io_bank::Variant) -> Bus<IoBank> {
        let secure = &self.peripheral.interrupts.first().expect("a bank has interrupts").name;
        let lines = [0, 1].map(|core| 1 << self.core_line(secure, core));
        self.bus(names, IoBank::new(variant, lines))
    }

    /// Add the QMI, which the external memory's windows are of too.
    fn qmi(
        &self,
        names: Names,
        sim: &mut sim::Builder,
        builder: &mut Builder,
    ) -> Result<(), BuildError> {
        let (name, (base, last)) = (&self.peripheral.name, self.range);
        let outputs = self.outputs.xip.map(|net| sim.driver_add(net, INTERNAL));
        let external = External::new(self.bus(names, Qmi::default()));
        let external = Async::new(external, move |cx| qmi::run::run(cx, outputs));
        let id = builder.peripheral(name, base, last, external);
        for window in XIP {
            let window = memory(self.chip, window)
                .map_err(|why| BuildError::Config { chip: self.chip.name.clone(), why })?;
            builder.claim(id, *window.start(), *window.end());
        }
        Ok(())
    }

    /// The registers `block` of the peripheral, called `names`, on the bus.
    fn bus<B: Block>(&self, names: Names, block: B) -> Bus<B> {
        let name = &self.peripheral.name;
        let (reset, gate) = (resets::RP2350.bit(name), gates::RP2350.of_registers(name));
        Bus { block, names, reset, gate }
    }

    fn powman(&self) -> Powman {
        let (regulator, detector) = self.supply;
        Powman::new(self.interrupts(), regulator, detector.clone())
    }

    /// Add the peripheral with the registers `block`, called `names`.
    fn on_bus<B: Block>(&self, names: Names, block: B, builder: &mut Builder) {
        let (name, (base, last)) = (&self.peripheral.name, self.range);
        builder.peripheral(name, base, last, self.bus(names, block));
    }
}

/// The pins of the user bank that the package of `part` has.
fn gpios(chip: &Chip, part: &Part) -> Vec<&'static str> {
    let package = chip.packages.iter().find(|package| package.name == part.package);
    let pads = package.iter().flat_map(|package| &package.pins).flat_map(|(_, pads)| pads);
    let pads: Vec<&str> = pads.map(|pad| &pad[..]).collect();
    GPIOS.into_iter().filter(|name| pads.contains(name)).collect()
}

/// The names of the pins that have pulls.
fn pulled() -> Vec<String> {
    GPIOS.into_iter().chain(QSPI).chain([RUN]).map(Into::into).collect()
}

/// The pins of `part` with a model and their nets: those that `pads` gives, and
/// nets of their own for the others. First XIN and XOUT, then RUN, the
/// USB's, the QSPI bank's and the user bank's. Fails if `pads` has another.
fn wire(
    sim: &mut sim::Builder,
    mut pads: BTreeMap<String, NetId>,
    chip: &Chip,
    part: &Part,
) -> Result<Vec<(&'static str, NetId)>, BuildError> {
    let first = CRYSTAL.into_iter().chain([RUN]).chain(USB);
    let names = first.chain(QSPI).chain(gpios(chip, part));
    let net = |name| (name, pads.remove(name).unwrap_or_else(|| sim.net_add(name)));
    let named: Vec<_> = names.map(net).collect();
    match pads.into_keys().next() {
        None => Ok(named),
        Some(pad) => {
            let pads = named.iter().map(|&(name, _)| name.into()).collect();
            Err(BuildError::NoSuchPad(NoSuchPad { chip: part.name.clone(), pad, pads }))
        }
    }
}

/// Add the pads of `named`, each a pin's name and its net: those of the QSPI
/// bank and those of the user bank, which follow the peripherals' `outputs`.
/// The inputs of the latter leak if `leaks`. That "doesn't affect the QSPI
/// pads" (section D.5.1).
fn banks_add(
    sim: &mut sim::Builder,
    named: &[(&str, NetId)],
    outputs: Outputs,
    characteristics: &pad::Characteristics,
    leaks: bool,
) -> [Box<[pad::Pad]>; 2] {
    let (mut on_qspi, mut on_bank0) = (Vec::new(), Vec::new());
    for &named in named {
        let of_qspi = QSPI.iter().position(|&name| name == named.0);
        let reset = of_qspi.map_or(pad::RP2350.gpio_reset, |pin| pad::RP2350.qspi_reset[pin]);
        let of_gpio = GPIOS.iter().position(|&name| name == named.0);
        let tx = outputs.uart.map(|outputs| outputs.txd.0);
        let signal = match (of_qspi, of_gpio) {
            (Some(pin), _) => pad::Signal::Xip(outputs.xip[pin]),
            (_, Some(pin)) => pad::Signal::of_gpio(pin, tx),
            _ => unreachable!("a pin of neither bank"),
        };
        let kind = (&pad::RP2350, reset);
        let mut pad = pad::Pad::new(sim, named, characteristics, kind, signal);
        if let Some(pin) = of_gpio {
            pad.leaks = leaks;
            pad.pwm = Some(outputs.pwm.of_gpio(pin));
            pad.pio = outputs.pio.map(|pio| Some(pio.nets(pin)));
            pad.uart_aux = pad::Signal::of_gpio_aux(pin, tx);
            pad.spi = Some(pad::SpiSignal::of_gpio(pin, outputs.spi));
            pad.i2c = Some(i2c::of_gpio(pin, outputs.i2c));
        }
        if of_qspi.is_some() { &mut on_qspi } else { &mut on_bank0 }.push(pad);
    }
    [on_qspi.into(), on_bank0.into()]
}

/// Have the peripherals of `builder` share `shared`, with the clock domains
/// added and the peripherals of `domains` in them.
fn shared_add(shared: Shared, domains: Domains, builder: &mut Builder) {
    let rosc_hz = shared.clocks.start.rosc_hz;
    builder.shared_with(move |chip| {
        // These are off until the clock generators run them.
        let clk_peri = gates::PERI.map(|_| chip.oscillator_add(rosc_hz, false));
        for (to, id) in domains.peri {
            chip.place(id, clk_peri[to.peri()]);
        }
        let gated = domains.sys.into_iter().map(|(gate, id, base)| {
            let domain = chip.domain_add(DomainId::CHIP, true);
            chip.place(id, domain);
            Gated { gate, domain, base }
        });
        let gated = gated.collect();
        let [clk_usb, clk_adc] = [(); 2].map(|()| chip.oscillator_add(clocks::USB_HZ, false));
        if let Some(id) = domains.adc {
            chip.place(id, clk_adc);
        }
        if let Some(id) = domains.usb {
            chip.place(id, clk_usb);
        }
        Shared { clk_peri, gated, clk_usb, clk_adc, ..shared }
    });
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
