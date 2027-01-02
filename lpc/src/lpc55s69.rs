//! The LPC55S69, built from its description files in `chips/lpc55`.
//!
//! The files cite their sources: the user manual, UM11126 rev 2.8, the data
//! sheet, LPC55S6x rev 2.5, and the errata sheet, ES_LPC55S6x rev 2.9.
//!
//! # What is modelled
//!
//! CPU0, a Cortex-M33 with TrustZone, the flash and the RAM. Memories and
//! peripherals are at a Non-secure address and at the Secure one 0x1000_0000
//! above (UM11126 section 2.1.3).
//!
//! The silicon revision is 1B, or 0A by [`Config::revision`], which SYSCON
//! shows and which decides the fastest system clock.
//!
//! SYSCON has its clock enables and its peripheral resets. A peripheral or a
//! RAM is a fault to use while its clock is off or it is held in reset. A
//! program starts with the clocks of SRAM 0, SRAM 3 and SRAM X among the RAMs.
//! That of SRAM 3 is not in the manual, but NXP's start-up code relies on it.
//!
//! The flash controller erases, programs and checks the pages of the flash. A
//! page is erased until firmware is loaded or programmed into it, and a read of
//! an erased one is a fault (UM11126 section 5.3).
//!
//! PowerQuad, CASPER, SDIF, the debug mailbox, the I2S function of the Flexcomm
//! interfaces and the USB hosts have no model. They are on the bus, and
//! touching a register stops the run with a fault that names it. So does the
//! use of NXP's part of the protected flash region, but for the UUID.
//!
//! The customer's part of that region, with the CFPA, the CMPA and the key
//! store, can be erased and programmed as the flash can. It holds zeros at
//! first, and what a test loads there. The boot takes the settings in it that
//! change how the program starts for a fault.
//!
//! Of NXP's part, the trims that its `POWER_SetVoltageForFreq` reads are those
//! of a chip without any, for which it takes the voltages of an average one.
//!
//! CPU1, a Cortex-M33 without TrustZone, the MPU, the FPU and the DSP
//! extension, is held in reset until firmware starts it with CPUCTRL, CPBOOT
//! and CPUCFG of SYSCON, whose bits are as NXP's code has them where the manual
//! disagrees. It has every interrupt that CPU0 has, and the mailbox between
//! them interrupts each of them alone. Turning its clock off while it runs is a
//! fault.
//!
//! The clocks are the internal oscillators, FRO 96 MHz, 12 MHz, 1 MHz and 32
//! kHz, the two crystal oscillators, the two PLLs, the selection of the main
//! clock and its divider. The frequencies of the first are parameters,
//! `fFRO_HF`, `fFRO_1M` and `fFRO_32K`, for [`Config::param`]. A system clock
//! too fast for the flash's access time, for the voltage of the DC-DC converter
//! or for the silicon revision is a finding.
//!
//! SysTick of each CPU counts the CPU's clock or the one that SYSTICKCLKSELn of
//! SYSCON selects. Enabling it while that is stopped is a finding.
//!
//! The PMC powers the oscillators and the PLLs up, sets the voltage of the
//! DC-DC converter and has the cause of the last reset.
//!
//! CPU0 goes into deep-sleep mode by the boot ROM, as NXP's
//! `POWER_EnterDeepSleep` does it, on revision 1B. The clocks stop but for the
//! oscillators that the firmware keeps on. In deep power-down mode, which
//! `POWER_EnterDeepPowerDown` enters, only the RTC, the OS event timer and the
//! RAMs that the firmware retains have a supply, and the chip wakes by a reset.
//! Power-down mode is a fault, and so is SLEEPDEEP without the ROM.
//!
//! The boot ROM has the functions that erase, program, read and verify the
//! flash, which NXP's `fsl_iap.c` calls, for a program in Secure state on
//! revision 1B, and most of those for the protected flash region. They are not
//! NXP's code, but do what UM11126 chapter 9 says. A
//! call of another function is a fault that names it.
//!
//! Of the ROM's work before the program starts there is only its choice of how
//! to start the image. A plain image or one with a CRC, which is checked,
//! starts in Secure state or, if its type says that it is a TrustZone disabled
//! one, in Non-secure state (UM11126 section 7.5.3.1). [`Config::trust_zone`]
//! has to say which. A chip that the registry builds takes it from the image.
//! On revision 1B, one with a CRC can have a preset for TrustZone at its end,
//! which the chip applies before the program starts. A plain image with one and
//! a signed image are faults.
//!
//! The secure AHB controller checks the accesses of the CPUs, the DMAs, USB0
//! and the hash engine by its rules once firmware turns that on, and hides
//! interrupts from CPU1 and pins from the GPIO.
//!
//! The RAM reads as zero after power-on, where the chip's holds what the boot
//! ROM left there.
//!
//! The pins of the ports are configured by IOCON and used by the GPIO, the
//! Flexcomm interfaces, the CTIMERs, the SCTimer, UTICK, the comparator, the
//! PLU and, for the supply of its host, USB0, the only functions with a model.
//! Of what a Flexcomm interface can be, that is the USART in asynchronous
//! mode, the SPI and the I2C. PINT, with the pins that INPUTMUX selects, and
//! the GINTs have their interrupts. A board can wire them, RESETN, the pads of
//! the crystals and those of the USB ports, as nothing drives or reads the
//! others.
//!
//! A low level on RESETN resets the chip and holds it in reset. Erratum GPIO.1,
//! a low pulse on four pins of revision 0A while VDD rises, has no model, as
//! VDD is there at once.
//!
//! USB0 and USB1 are devices. USB1, with its PHY, works at full speed, as on a
//! full-speed host, as no high-speed one can be simulated. Of the host
//! controllers there is only PORTMODE, which the devices need.
//!
//! The timers are the CTIMERs, the SCTimer, the MRT, UTICK, the RTC, the OS
//! event timer and the watchdog.
//!
//! The ADC converts the pins that have an analog input, VDDA and the 1 V
//! reference, triggered by software, a pin interrupt, a CTIMER, the SCTimer or
//! the comparator.
//!
//! The comparator compares pins with each other and with its voltage ladder.
//!
//! The PLU has the logic that its LUTs and flip-flops are programmed with.
//!
//! The CRC engine calculates the sums of its three polynomials.
//!
//! The hash and AES engine has SHA-1, SHA-256 and AES, without ICB-AES.
//!
//! The PUF wraps keys into key codes and unwraps them, for the program or as
//! hidden keys for AES. Its secret follows from the simulation's seed, and the
//! codes have a format of this model. A key store in the protected flash region
//! has the boot start the PUF.
//!
//! PRINCE encrypts pages of the flash as they are written, and decrypts them as
//! they are read. The cipher text has no model. A page that is read without the
//! key and the IV that it was encrypted with is a fault.
//!
//! The RNG gives numbers that follow from the simulation's seed.
//!
//! The DMAs copy memory and serve the USARTs, SPIs and I2Cs, triggered by
//! software, a pin interrupt, a CTIMER, the SCTimer, the comparator or each
//! other.
//!
//! # Timing
//!
//! The core runs at the 12 MHz that UM11126 section 4.5 gives as the clock when
//! the program starts. By section 6.4.1 the boot ROM sets it to 48 or 96 MHz.
//! This is not confirmed on hardware. The flash has no wait states here,
//! whatever FLASHTIM of FMCCR is.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use microsim_arm::mcu::{Builder, Describe};
use microsim_arm::v8m::{self, Attribute, Idau, Purpose};
use microsim_core::chip::oscillator::Pins;
use microsim_core::chip::{BuildError, NoSuchPad, SecondCore, SupplyPin, Wiring};
pub use microsim_core::param::Param;
use microsim_core::param::{Parameter, Params};
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::task::Async;
use microsim_core::peripheral::{Peripheral, PeripheralId};
pub use microsim_core::sim::Stop;
use microsim_core::sim::net::{self, NetId, Rails};
use microsim_core::sim::{self, Rate, Time};
use microsim_desc::{Armv8mCore, Chip, Core, Error, PadDrivers, Part, Thresholds, param_set};

use crate::adc::{self, Adc};
use crate::anactrl::{self, Anactrl};
use crate::boot::{self, Boot};
use crate::bus::{self, Block, Bus, Modelled, Names, Unmodelled};
use crate::clocks::{self, Fros, Function, PERIPHERALS, Tree};
use crate::comparator::{self, Comparator};
use crate::crc::{self, Crc};
use crate::ctimer::{self, Ctimer};
use crate::dma::{self, Dma};
use crate::flash::{self, Controller, Flash};
use crate::flexcomm::{self, Flexcomm};
use crate::gint::{self, Gint};
use crate::gpio::{self, Gpio};
use crate::groups::{Area, Group, groups};
use crate::hashcrypt::{self, Hashcrypt};
use crate::inputmux::{self, Inputmux};
use crate::iocon::{self, Iocon};
use crate::mailbox::{self, Mailbox};
use crate::mrt::{self, Mrt};
use crate::ostimer::{self, Ostimer};
use crate::pads::{self, INTERFACES, LineId, Lines, Pads};
use crate::pfr::{self, Nmpa};
use crate::pint::{self, Pint};
use crate::plu::{self, Plu};
use crate::pmc::{self, Pmc};
use crate::prince::{self, Prince};
use crate::puf::{self, Puf};
use crate::reset_pin::{self, ResetPin};
use crate::rng::{self, Noise, Rng};
use crate::rom::{self, Rom};
use crate::rtc::{self, Rtc};
use crate::sct::{self, Sct};
use crate::security::{self, Security};
use crate::signals::Signals;
use crate::syscon::{self, Gates, Silicon, Syscon};
use crate::usb::{self, Usb};
use crate::usbhost::{self, Host};
use crate::usbphy::{self, Usbphy};
use crate::utick::{self, Utick};
use crate::wwdt::{self, Wwdt};
use crate::{SECURE, Shared, cpu1};

/// An LPC55S69 in a simulation.
pub type Mcu = microsim_core::chip::Machine<v8m::Cpu>;

/// An LPC55S69 in a simulation of its own.
pub type Standalone = microsim_core::chip::Standalone<v8m::Cpu>;

/// The family file.
const FAMILY: &str = include_str!("../chips/lpc55/family.toml");

/// Every kind of peripheral on the chip, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/lpc55/adc.toml")),
    ("ahb_secure_ctrl", include_str!("../chips/lpc55/ahb_secure_ctrl.toml")),
    ("anactrl", include_str!("../chips/lpc55/anactrl.toml")),
    ("casper", include_str!("../chips/lpc55/casper.toml")),
    ("crc", include_str!("../chips/lpc55/crc.toml")),
    ("ctimer", include_str!("../chips/lpc55/ctimer.toml")),
    ("dbgmailbox", include_str!("../chips/lpc55/dbgmailbox.toml")),
    ("dma", include_str!("../chips/lpc55/dma.toml")),
    ("flash", include_str!("../chips/lpc55/flash.toml")),
    ("flexcomm", include_str!("../chips/lpc55/flexcomm.toml")),
    ("gint", include_str!("../chips/lpc55/gint.toml")),
    ("gpio", include_str!("../chips/lpc55/gpio.toml")),
    ("hashcrypt", include_str!("../chips/lpc55/hashcrypt.toml")),
    ("i2c", include_str!("../chips/lpc55/i2c.toml")),
    ("i2s", include_str!("../chips/lpc55/i2s.toml")),
    ("inputmux", include_str!("../chips/lpc55/inputmux.toml")),
    ("iocon", include_str!("../chips/lpc55/iocon.toml")),
    ("mailbox", include_str!("../chips/lpc55/mailbox.toml")),
    ("mrt", include_str!("../chips/lpc55/mrt.toml")),
    ("ostimer", include_str!("../chips/lpc55/ostimer.toml")),
    ("pint", include_str!("../chips/lpc55/pint.toml")),
    ("plu", include_str!("../chips/lpc55/plu.toml")),
    ("pmc", include_str!("../chips/lpc55/pmc.toml")),
    ("powerquad", include_str!("../chips/lpc55/powerquad.toml")),
    ("prince", include_str!("../chips/lpc55/prince.toml")),
    ("puf", include_str!("../chips/lpc55/puf.toml")),
    ("rng", include_str!("../chips/lpc55/rng.toml")),
    ("rtc", include_str!("../chips/lpc55/rtc.toml")),
    ("sct", include_str!("../chips/lpc55/sct.toml")),
    ("sdif", include_str!("../chips/lpc55/sdif.toml")),
    ("secgpio", include_str!("../chips/lpc55/secgpio.toml")),
    ("secpint", include_str!("../chips/lpc55/secpint.toml")),
    ("spi", include_str!("../chips/lpc55/spi.toml")),
    ("syscon", include_str!("../chips/lpc55/syscon.toml")),
    ("sysctl", include_str!("../chips/lpc55/sysctl.toml")),
    ("usart", include_str!("../chips/lpc55/usart.toml")),
    ("usb", include_str!("../chips/lpc55/usb.toml")),
    ("usbfsh", include_str!("../chips/lpc55/usbfsh.toml")),
    ("usbhsd", include_str!("../chips/lpc55/usbhsd.toml")),
    ("usbhsh", include_str!("../chips/lpc55/usbhsh.toml")),
    ("usbphy", include_str!("../chips/lpc55/usbphy.toml")),
    ("utick", include_str!("../chips/lpc55/utick.toml")),
    ("wwdt", include_str!("../chips/lpc55/wwdt.toml")),
];

const CHIP: &str = include_str!("../chips/lpc55/lpc55s69.toml");

/// SYST_CALIB, as CPU0STCKCAL and CPU0NSTCKCAL of SYSCON have it after reset
/// (UM11126 sections 4.5.3 and 4.5.4).
const SYST_CALIB: u32 = 0;

/// How the names of the peripherals with a function clock start.
const FUNCTION_KINDS: [&str; 9] =
    ["FLEXCOMM", "CTIMER", "UTICK", "RTC", "OSTIMER", "WWDT", "ADC", "USB0", "USBHSD"];

/// What is between the flash for programs and the protected flash region.
const RESERVED: &str = "the end of the flash, before the protected flash region,";

/// The package of revision 0A (errata sheet section 1).
const PACKAGE_0A: &str = "HLQFP100";

/// The RAMs, by their names in the description.
const RAMS: [&str; 7] = ["sramx", "sram0", "sram1", "sram2", "sram3", "sram4", "usb_sram"];

/// The LPC55S69, as its description files give it.
pub(crate) fn description() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, CHIP)
}

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| description().unwrap_or_else(|error| panic!("{error}")))
}

/// What an LPC55S69 is built from: its description and its part.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Chip,
    /// The part, which decides the package.
    part: Option<String>,
    /// The number of the silicon revision.
    revision: u32,
    trust_zone: bool,
    pll_lock_fails: bool,
    uuid: [u8; 16],
    params: Params,
}

impl Config {
    /// The chip `device`, for a TrustZone enabled image. Building it fails
    /// until it is given its part.
    pub fn new(device: &'static Chip) -> Config {
        let params = Params::default();
        let revision = syscon::REVISION_1B.number;
        Config {
            device,
            part: None,
            revision,
            trust_zone: true,
            pll_lock_fails: false,
            uuid: pfr::UUID,
            params,
        }
    }

    /// The part, such as `LPC55S69JBD100`. Building the chip fails if the
    /// description has no such part.
    pub fn part(mut self, part: &str) -> Config {
        self.part = Some(part.to_owned());
        self
    }

    /// The silicon revision `name`, as the chip is marked: `"0A"` or `"1B"`,
    /// which it is without this. Revision 0A runs at up to 100 MHz. Building it
    /// fails for a part that never came as one, which is all but the
    /// LPC55S69JBD100.
    pub fn revision(mut self, name: &str) -> Result<Config, SetupError> {
        let Chip { name: chip, revisions, .. } = self.device;
        let revision = revisions.iter().find(|revision| revision.name == name);
        let known = revisions.iter().map(|revision| &revision.name[..]);
        let revision =
            revision.ok_or_else(|| SetupError::unknown(chip, Item::Revision, name, known))?;
        self.revision = revision.number;
        Ok(self)
    }

    /// The chip's UUID, its bytes in the order of their addresses from
    /// 0x9FC70 on. Without this it is the same in every chip.
    pub fn uuid(mut self, uuid: [u8; 16]) -> Config {
        self.uuid = uuid;
        self
    }

    /// Whether the chip starts a TrustZone enabled image, in Secure state, or a
    /// disabled one, in Non-secure state. An image is a disabled one if bit 14
    /// of the word at its offset 0x24 is set. One of the other type stops the
    /// run.
    pub fn trust_zone(mut self, enabled: bool) -> Config {
        self.trust_zone = enabled;
        self
    }

    /// Whether the LOCK bits of PLL0 and PLL1 stay 0 although the PLL is
    /// stable, as erratum PLL.1 has them do at times. Firmware then has to stop
    /// waiting for it after 500 µs and 400 periods of the PLL's reference.
    pub fn pll_lock_fails(mut self, fails: bool) -> Config {
        self.pll_lock_fails = fails;
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as
    /// `"fFRO_HF"`, to one of the data sheet's values or to a value of its own
    /// within the data sheet's limits. See [`microsim_core::param`].
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`Config::param`] does, but to a value
    /// outside the data sheet's limits too, as of a chip out of its
    /// specification.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, true)
    }

    /// Choose which of its data sheet's values each parameter takes that is
    /// not set by itself, in place of the simulation's choice.
    pub fn params(mut self, param: Param) -> Config {
        self.params.all(param);
        self
    }

    pub(crate) fn param_set(
        mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<Config, SetupError> {
        let (chip, params) = (self.device, &mut self.params);
        let pads = pads::NAMES.map(str::to_owned);
        param_set(&chip.name, &chip.parameters, &pads, params, symbol, value, force)?;
        Ok(self)
    }

    fn part_find(&self) -> Result<&'static Part, String> {
        let Some(name) = &self.part else {
            let parts: Vec<_> = self.device.parts.iter().map(|part| &part.name[..]).collect();
            return Err(format!("give its part with Config::part, one of {}", parts.join(", ")));
        };
        self.device.part(name).ok_or_else(|| format!("it has no part {name}"))
    }

    /// What the silicon revision decides, for `part`.
    fn silicon(&self, part: &Part) -> Result<Silicon, String> {
        let revisions = [syscon::REVISION_0A, syscon::REVISION_1B];
        let silicon = revisions.into_iter().find(|silicon| silicon.number == self.revision);
        let silicon = silicon.ok_or("its description has a revision without a model")?;
        if silicon.number == syscon::REVISION_0A.number && part.package != PACKAGE_0A {
            return Err(format!("there is no {} of revision 0A", part.name));
        }
        Ok(silicon)
    }

    /// How CPU0 is configured, with its vector table at `flash`.
    fn core_config(&self, core: &Armv8mCore, flash: u32) -> Result<v8m::Config, String> {
        let security = core.security.ok_or("its core has no Security Extension")?;
        let (security, mpu_regions) = match self.trust_zone {
            true => {
                let sau_regions = security.sau_regions;
                (v8m::Security::Secure { sau_regions, idau }, security.mpu_regions)
            }
            false => (v8m::Security::NonSecure, core.mpu_regions),
        };
        Ok(v8m::Config {
            irq_count: core.interrupts,
            cpuid: core.cpuid,
            priority_bits: core.priority_bits,
            init_vtor: flash,
            systick_divider: core.systick.map(|systick| systick.divider),
            systick_calib: core.systick.map_or(SYST_CALIB, |systick| systick.calibration),
            // Both CPUs have "four data watch-points that can also be used as
            // triggers", and trace (UM11126 section 50.2).
            dwt_ctrl: Some(0x4000_0000),
            dsp: core.dsp,
            fpu: core.fpu,
            mpu_regions,
            security,
            coprocessors: Vec::new,
            global_monitor: None,
            stop_on_hard_fault: false,
            deep_sleep: true,
            hears_sleep: false,
        })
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
            ["Rpu", "Rpd"],
            &pads::NAMES.map(str::to_owned),
            &chip.checked_outputs()?,
            &chip.parameters,
            &self.params,
            sim,
            sim.component(),
        )?;
        Ok((chip.thresholds.iter().map(Thresholds::by_supply).collect(), drivers))
    }

    /// How fast the internal oscillators run.
    fn fros(&self, sim: &sim::Builder) -> Result<Fros, String> {
        let chip = self.device;
        let rate = |symbol: &str, nominal_hz| {
            let parameter = chip.parameters.iter().find(|parameter| parameter.symbol == symbol);
            let parameter = parameter.filter(|parameter| parameter.checked);
            let parameter =
                parameter.ok_or_else(|| format!("its description has no checked {symbol}"))?;
            let hz = parameter.frequency_in(&self.params, sim, sim.component())?.as_hz();
            Ok::<_, String>(Rate { hz, nominal_hz })
        };
        Ok(Fros {
            hf: rate("fFRO_HF", clocks::FRO_HF_HZ)?,
            slow: rate("fFRO_1M", clocks::FRO_1M_HZ)?,
            fro_32k: rate("fFRO_32K", clocks::FRO_32K_HZ)?,
        })
    }

    /// The chip, with the pads that `wiring` names on the board's nets.
    fn layout(
        &self,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v8m::Config>, BuildError> {
        let chip = self.device;
        let refused = |why| BuildError::Config { chip: chip.name.clone(), why };
        let part = self.part_find().map_err(refused)?;
        let silicon = self.silicon(part).map_err(refused)?;
        let pads = pads_wire(sim, chip, part, wiring)?;
        let Core::Armv8m(core) = &chip.core else {
            return Err(refused("its description does not have an ARMv8-M core".into()));
        };
        let (flash, _) = memory(chip, "flash").map_err(refused)?;
        let config = self.core_config(core, flash).map_err(refused)?;
        let mut tree = Tree::new(self.fros(sim).map_err(refused)?);
        tree.pll0.lock_fails = self.pll_lock_fails;
        tree.pll1.lock_fails = self.pll_lock_fails;
        let system = tree.system(Time::ZERO).map_err(|why| refused(why.into()))?;
        if system.nominal_hz != core.reset_hz {
            return Err(refused("its core does not start from the 12 MHz FRO".into()));
        }
        let mut builder = Builder::new(&part.name, config, system);
        builder.second_config(second_config(config));
        for (&pad, &net) in &pads {
            builder.pad(pad, net);
        }
        let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
        self.memories_add(&mut builder).map_err(refused)?;
        let rom = self.areas_add(&mut builder).map_err(refused)?;
        self.security_add(&mut builder, rom).map_err(refused)?;
        let security = Security::new(chip).map_err(refused)?;
        let lines = Lines::new(sim);
        let signals = Signals::new(sim, chip).map_err(refused)?;
        let comparator = self.comparator(sim, &silicon, rails, &lines, &signals);
        let comparator =
            Bus::new(comparator.map_err(refused)?, Names::new(0, BTreeMap::new()), None);
        builder.unmapped("CMP0", comparator);
        let usb = usb_wires(sim, &pads, rails.gnd);
        let noise = Noise::of(sim);
        let wiring = Internal { pads: &pads, rails, lines, signals, usb, noise };
        let added = self.peripherals_add(&mut builder, silicon, &wiring);
        let functions = added.map_err(refused)?;
        match self.trust_zone {
            true => {
                for name in RAMS {
                    let (start, _) = memory(chip, name).map_err(refused)?;
                    builder.alias(start | SECURE, name);
                }
            }
            false => secure_refuse(&mut builder),
        }
        let (thresholds, drivers) = self.characteristics(sim).map_err(refused)?;
        let levels = (rails, &thresholds[..]);
        let &net = pads.get(reset_pin::NAME).ok_or_else(|| refused("it has no RESETN".into()))?;
        let reset_pin = ResetPin::new(sim, net, levels, &drivers);
        let pads = Pads::new(sim, chip, lines, &pads, levels, &drivers);
        let mut pads = pads.map_err(refused)?;
        pads.inverted_switches = silicon.inverted_switches;
        shared_add(&mut builder, silicon, tree, functions, (pads, security));
        builder.unmapped("BOOT", self.boot(reset_pin).map_err(refused)?);
        // After the boot, so that the pin has the last word.
        builder.unmapped("RESETN", reset_pin.watch());
        Ok(builder)
    }

    /// The address of the peripheral `name`.
    fn base(&self, name: &str) -> Result<u32, String> {
        let base = self.device.peripheral(name).and_then(|peripheral| peripheral.base);
        base.ok_or_else(|| format!("it has no {name}"))
    }

    /// What the boot ROM does before the program.
    fn boot(&self, reset_pin: ResetPin) -> Result<Async<Boot>, String> {
        let (flash, _) = memory(self.device, "flash")?;
        let (pfr, _) = memory(self.device, "pfr")?;
        let blocks = [flash, pfr, self.base("PUF")?, self.base("FLASH")?];
        Ok(boot::new(blocks, self.trust_zone, self.preset_table(), reset_pin))
    }

    /// The comparator, whose interrupt the PMC has.
    fn comparator(
        &self,
        sim: &mut sim::Builder,
        silicon: &Silicon,
        rails: Rails,
        lines: &Lines,
        signals: &Signals,
    ) -> Result<Comparator, String> {
        let irq = self.device.peripheral("PMC").and_then(|pmc| pmc.interrupts.first());
        let irq = irq.ok_or("its PMC has no interrupt")?.number;
        Ok(Comparator::new(sim, irq, rails, silicon.has_hysteresis, lines, signals))
    }

    /// Whether the boot ROM's functions are on the bus. They are at the Secure
    /// addresses, and those of revision 0A elsewhere.
    fn has_rom_functions(&self) -> bool {
        self.revision == syscon::REVISION_1B.number && self.trust_zone
    }

    /// The vector table of the code that applies the preset of an image.
    fn preset_table(&self) -> Option<u32> {
        self.has_rom_functions().then_some(rom::PRESET)
    }

    /// Add the flash, its protected region and the RAMs.
    fn memories_add(&self, builder: &mut Builder<v8m::Config>) -> Result<(), String> {
        for name in ["flash", "pfr"] {
            let (start, size) = memory(self.device, name)?;
            builder.memory(name, start, size, false, 0xFF);
            if self.trust_zone {
                builder.alias(start | SECURE, name);
            }
        }
        for name in RAMS {
            let (start, size) = memory(self.device, name)?;
            builder.memory(name, start, size, true, 0);
        }
        Ok(())
    }

    /// Put the end of the flash, but for the pages that the flash controller
    /// programs, and the boot ROM on the bus. Returns the memories of the ROM's
    /// functions.
    fn areas_add(&self, builder: &mut Builder<v8m::Config>) -> Result<Vec<(u32, u32)>, String> {
        for name in ["reserved", "nmpa", "rom"] {
            let (start, size) = memory(self.device, name)?;
            let last = start + (size - 1);
            let id = match name {
                "rom" => builder.peripheral("ROM", start, last, Rom::default()),
                "nmpa" => builder.peripheral("NMPA", start, last, Nmpa { uuid: self.uuid }),
                _ => builder.peripheral("the end of the flash", start, last, Area(RESERVED)),
            };
            if self.trust_zone {
                builder.claim(id, start | SECURE, (start | SECURE) + (size - 1));
            }
        }
        if self.has_rom_functions() {
            return rom::add(builder);
        }
        Ok(Vec::new())
    }

    /// Put the secure AHB controller on the bus, with the RAMs, so that it
    /// answers the accesses to them that its rules do not admit. It has the
    /// rules for the memories `rom` too.
    fn security_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        rom: Vec<(u32, u32)>,
    ) -> Result<(), String> {
        let groups = groups(&self.device.peripherals)?;
        let group = groups.iter().find(|group| group.name() == security::NAME);
        let group = group.ok_or_else(|| format!("it has no {}", security::NAME))?;
        bus::check(self.device, security::NAME, security::REGISTERS)?;
        let irqs = group.interrupts().try_into();
        let irqs =
            irqs.map_err(|_| format!("its {} does not have two interrupts", group.name()))?;
        let mut memories = rom;
        for name in ["flash", "pfr"].iter().chain(&RAMS) {
            memories.push(memory(self.device, name)?);
        }
        self.group_add(builder, group, security::Controller::new(irqs, memories))?;
        let mut ram = None;
        for name in RAMS {
            let (start, size) = memory(self.device, name)?;
            let last = start + (size - 1);
            match ram {
                None => ram = Some(builder.peripheral("RAM", start, last, security::Ram)),
                Some(id) => _ = builder.claim(id, start, last),
            }
            if let (Some(id), true) = (ram, self.trust_zone) {
                builder.claim(id, start | SECURE, last | SECURE);
            }
        }
        Ok(())
    }

    /// Put the peripherals of the revision `silicon` on the bus and on the nets
    /// of `wiring`, and return those with a function clock, by
    /// [`Function::index`].
    fn peripherals_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        silicon: Silicon,
        wiring: &Internal,
    ) -> Result<[PeripheralId; PERIPHERALS], String> {
        let chip = self.device;
        let mut functions = Vec::new();
        for group in groups(&chip.peripherals)? {
            match &group.name()[..] {
                // It is on the bus already.
                security::NAME => continue,
                "SYSCON" => {
                    let registers = [syscon::REGISTERS, clocks::SYSCON_REGISTERS, cpu1::REGISTERS];
                    bus::check_all(chip, "SYSCON", &registers)?;
                    let syscon = Syscon::new(chip, silicon)?;
                    self.group_add(builder, &group, syscon)
                }
                "ANACTRL" => {
                    bus::check(chip, "ANACTRL", anactrl::REGISTERS)?;
                    self.group_add(builder, &group, Anactrl)
                }
                "PMC" => {
                    bus::check(chip, "PMC", pmc::REGISTERS)?;
                    let pins = |input, output| {
                        let (&input, &output) =
                            wiring.pads.get(input).zip(wiring.pads.get(output))?;
                        Some(Pins { input, output, ground: wiring.rails.gnd })
                    };
                    let main = pins("XTAL32M_P", "XTAL32M_N");
                    let slow = pins("XTAL32K_P", "XTAL32K_N");
                    self.group_add(builder, &group, Pmc::new(main, slow))
                }
                "FLASH" => self.flash_add(builder, &group),
                "IOCON" => {
                    bus::check(chip, "IOCON", iocon::REGISTERS)?;
                    self.group_add(builder, &group, Iocon)
                }
                "GPIO" => self.gpio_add(builder, &group, gpio::REGISTERS, Gpio::GPIO),
                "SECGPIO" => self.gpio_add(builder, &group, gpio::SECURE_REGISTERS, Gpio::SECURE),
                "INPUTMUX" => {
                    bus::check_all(chip, "INPUTMUX", &inputmux::REGISTERS)?;
                    self.group_add(builder, &group, Inputmux(wiring.signals.dmas))
                }
                "PINT" => self.pint_add(builder, &group, pint::PINT, &wiring.signals),
                "SECPINT" => self.pint_add(builder, &group, pint::SECPINT, &wiring.signals),
                "DMA0" => self.dma_add(builder, &group, 0, wiring.signals),
                "DMA1" => self.dma_add(builder, &group, 1, wiring.signals),
                "CRC_ENGINE" => self.crc_add(builder, &group),
                "HASHCRYPT" => self.hashcrypt_add(builder, &group, &silicon, &wiring.signals),
                "MAILBOX" => self.mailbox_add(builder, &group),
                "PLU" => {
                    bus::check_all(chip, "PLU", &plu::REGISTERS)?;
                    self.group_add(builder, &group, Plu::new(group.interrupt()?, &wiring.lines))
                }
                name @ ("GINT0" | "GINT1") => {
                    bus::check(chip, name, gint::REGISTERS)?;
                    self.group_add(builder, &group, Gint::new(group.interrupt()?))
                }
                name @ ("USBFSH" | "USBHSH" | "USBPHY") => self.usb_part_add(builder, &group, name),
                "MRT0" => {
                    bus::check(chip, "MRT0", mrt::REGISTERS)?;
                    self.group_add(builder, &group, Mrt::new(group.interrupt()?))
                }
                "SCT0" => self.sct_add(builder, &group, wiring),
                "PRINCE" => self.prince_add(builder, &group),
                "PUF" => self.puf_add(builder, &group, wiring.noise.clone()),
                "RNG" => {
                    bus::check(chip, "RNG", rng::REGISTERS)?;
                    self.group_add(builder, &group, Rng::new(wiring.noise.clone()))
                }
                name if FUNCTION_KINDS.iter().any(|kind| name.starts_with(kind)) => {
                    let (function, id) = self.function_add(builder, &group, silicon, wiring)?;
                    functions.push((function, id));
                    Ok(id)
                }
                _ => self.group_add(builder, &group, Unmodelled),
            }?;
        }
        functions.sort_by_key(|(function, _)| function.index());
        if !functions.iter().map(|&(function, _)| function).eq(Function::all().take(PERIPHERALS)) {
            return Err("it does not have each peripheral with a function clock once".into());
        }
        let ids: Vec<_> = functions.into_iter().map(|(_, id)| id).collect();
        ids.try_into().map_err(|_| "it has too few peripherals with a function clock".into())
    }

    /// Put the flash controller, which `group` is, on the bus, and have it
    /// program the flash.
    fn flash_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, "FLASH", flash::REGISTERS)?;
        let memories = [memory(self.device, "flash")?, memory(self.device, "pfr")?];
        let names = Names::new(group.first, group.registers());
        let bus = Bus::new(Flash::new(group.interrupt()?, memories), names, group.gate()?);
        let id = self.peripheral_add(builder, group, Async::new(Controller(bus), flash::run))?;
        for name in ["flash", "pfr"] {
            builder.programs(id, name).pages(name, flash::PAGE as usize);
        }
        let [_, (start, size)] = memories;
        builder.contents(start, pfr::shipped(size));
        Ok(id)
    }

    /// Put the CRC engine, which `group` is, on the bus.
    fn crc_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, "CRC_ENGINE", crc::REGISTERS)?;
        let names = Names::new(group.first, group.registers());
        let bus = Bus::new(Crc::new(), names, group.gate()?);
        self.peripheral_add(builder, group, Async::new(bus, crc::run))
    }

    /// Put the hash and AES engine, which `group` is, on the bus.
    fn hashcrypt_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        silicon: &Silicon,
        signals: &Signals,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, "HASHCRYPT", hashcrypt::REGISTERS)?;
        let block = Hashcrypt::new(group.interrupt()?, silicon.has_aes1, signals);
        let bus = Bus::new(block, Names::new(group.first, group.registers()), group.gate()?);
        self.peripheral_add(builder, group, Async::new(bus, hashcrypt::run))
    }

    /// Put PRINCE, which `group` is, on the bus.
    fn prince_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, "PRINCE", prince::REGISTERS)?;
        let (start, size) = memory(self.device, "pfr")?;
        self.group_add(builder, group, Prince::new(self.base("FLASH")?, start + size))
    }

    /// Put the PUF controller, which `group` is, on the bus.
    fn puf_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        noise: Noise,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, "PUF", puf::REGISTERS)?;
        let block = Puf::new(group.interrupt()?, self.base("FLASH")?, noise);
        let bus = Bus::new(block, Names::new(group.first, group.registers()), group.gate()?);
        self.peripheral_add(builder, group, Async::new(bus, puf::run))
    }

    fn sct_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        wiring: &Internal,
    ) -> Result<PeripheralId, String> {
        bus::check_all(self.device, "SCT0", &sct::REGISTERS)?;
        let sct = Sct::new(group.interrupt()?, &wiring.lines, &wiring.signals);
        self.group_add(builder, group, sct)
    }

    /// Put the mailbox, which `group` is, on the bus, with the second core that
    /// it is there for. Each core has an interrupt line of its own from it.
    fn mailbox_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, "MAILBOX", mailbox::REGISTERS)?;
        let Core::Armv8m(core) = &self.device.core else {
            return Err("its description does not have an ARMv8-M core".into());
        };
        let (irq, own_from) = (group.interrupt()?, core.interrupts);
        let id = self.group_add(builder, group, Mailbox::new(own_from))?;
        builder.lines_place(id, irq);
        builder.second_core(SecondCore { own: 1 << irq, own_from, held: true });
        Ok(id)
    }

    /// Put the DMA `number` on the bus, as the registers of `group`, with
    /// `signals`.
    fn dma_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        number: usize,
        signals: Signals,
    ) -> Result<PeripheralId, String> {
        let name = group.name();
        bus::check(self.device, &name, dma::REGISTERS)?;
        for registers in &dma::CHANNEL_REGISTERS[..dma::COUNTS[number]] {
            bus::check(self.device, &name, registers)?;
        }
        let block = Dma::new(number, group.interrupt()?, signals);
        let bus = Bus::new(block, Names::new(group.first, group.registers()), group.gate()?);
        self.peripheral_add(builder, group, Async::new(bus, dma::run))
    }

    /// Put the peripheral with the registers of `group` on the bus, which has a
    /// function clock and some of the nets of `wiring`.
    fn function_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        silicon: Silicon,
        wiring: &Internal,
    ) -> Result<(Function, PeripheralId), String> {
        let name = group.names().next().map_or("", |name| name);
        let number = |prefix, count| {
            let number = name.strip_prefix(prefix)?.parse().ok();
            number.filter(|&number: &usize| number < count)
        };
        if let Some(number) = number("CTIMER", clocks::TIMERS) {
            bus::check(self.device, name, ctimer::REGISTERS)?;
            let timer = Ctimer::new(number, group.interrupt()?, &wiring.lines, &wiring.signals);
            return Ok((Function::Ctimer(number), self.group_add(builder, group, timer)?));
        }
        if name == "ADC0" {
            for registers in adc::REGISTERS {
                bus::check(self.device, name, registers)?;
            }
            let (lines, signals) = (&wiring.lines, &wiring.signals);
            let irq = group.interrupt()?;
            let block = Adc::new(irq, wiring.rails, silicon.has_adc2, lines, signals);
            let bus = Bus::new(block, Names::new(group.first, group.registers()), group.gate()?);
            let id = self.peripheral_add(builder, group, Async::new(bus, adc::run))?;
            return Ok((Function::Adc, id));
        }
        if name == "USB0" || name == "USBHSD" {
            return self.usb_add(builder, group, wiring);
        }
        let known = match name {
            "UTICK0" => Some((Function::Utick, utick::REGISTERS)),
            "RTC" => Some((Function::Rtc, rtc::REGISTERS)),
            "OSTIMER" => Some((Function::Ostimer, ostimer::REGISTERS)),
            "WWDT" => Some((Function::Wwdt, wwdt::REGISTERS)),
            _ => None,
        };
        if let Some((function, registers)) = known {
            bus::check(self.device, name, registers)?;
            let irq = group.interrupt()?;
            let id = match function {
                Function::Utick => self.group_add(builder, group, Utick::new(irq, 0)),
                Function::Rtc => self.group_add(builder, group, Rtc::new(irq)),
                Function::Ostimer => self.group_add(builder, group, Ostimer::new(irq, 0)),
                _ => self.group_add(builder, group, Wwdt::new(irq)),
            }?;
            return Ok((function, id));
        }
        let number = number("FLEXCOMM", INTERFACES);
        let number = number.ok_or_else(|| format!("its {name} is one too many"))?;
        let id = self.flexcomm_add(builder, group, number, wiring)?;
        Ok((Function::Flexcomm(number), id))
    }

    /// Put the USB host or the PHY `name`, which `group` is, on the bus.
    fn usb_part_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        name: &str,
    ) -> Result<PeripheralId, String> {
        let registers = match name {
            "USBFSH" => usbhost::FULL_SPEED_REGISTERS,
            "USBHSH" => usbhost::HIGH_SPEED_REGISTERS,
            _ => usbphy::REGISTERS,
        };
        bus::check(self.device, name, registers)?;
        match name {
            "USBPHY" => self.group_add(builder, group, Usbphy::new()),
            _ => self.group_add(builder, group, Host { is_high_speed: name == "USBHSH" }),
        }
    }

    /// Put the USB device controller, which `group` is, on the bus.
    fn usb_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        wiring: &Internal,
    ) -> Result<(Function, PeripheralId), String> {
        let is_first = group.name() == "USB0";
        let kind = if is_first { &usb::USB0 } else { &usb::USB1 };
        let name = if is_first { "USB0" } else { "USBHSD" };
        bus::check(self.device, name, &kind.registers)?;
        if is_first {
            bus::check(self.device, name, usb::BUFFERS)?;
        }
        let &[irq, _] = &group.interrupts()[..] else {
            return Err(format!("its {name} does not have two interrupts"));
        };
        let analog = self.device.peripheral("ANACTRL").and_then(|analog| analog.base);
        let analog = analog.ok_or("its ANACTRL has no base")?;
        let gate = group.gate()?.ok_or_else(|| format!("its {name} has no clock enable"))?;
        let line = wiring.lines.line(LineId::USB0_VBUS).input.0;
        // A package without the pad has no USB1 to attach, by its wires.
        let pad = wiring.pads.get("USB1_VBUS").copied().unwrap_or(wiring.rails.gnd);
        let vbus = if is_first { line } else { pad };
        let wires = wiring.usb[usize::from(!is_first)];
        let block = Usb::new(kind, irq, analog, gate, vbus, wires);
        let bus = Bus::new(block, Names::new(group.first, group.registers()), Some(gate));
        let id = self.peripheral_add(builder, group, Async::new(bus, usb::run))?;
        Ok((kind.function, id))
    }

    /// Put the Flexcomm interface `number` on the bus, as the registers of
    /// `group`, on the nets of `wiring`.
    fn flexcomm_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        number: usize,
        wiring: &Internal,
    ) -> Result<PeripheralId, String> {
        let chip = self.device;
        let name = format!("FLEXCOMM{number}");
        let first = group.names().next();
        if first != Some(&name) {
            return Err(format!("its {first:?} is where its {name} should be"));
        }
        bus::check(chip, &name, flexcomm::REGISTERS)?;
        let mut functions = Vec::new();
        for (kind, function) in flexcomm::FUNCTIONS {
            let described = format!("{kind}{number}");
            if group.names().any(|name| *name == described) {
                functions.push(function);
            }
        }
        for (kind, function, registers) in flexcomm::REGISTERS_OF {
            if functions.contains(&function) {
                for registers in registers {
                    bus::check(chip, &format!("{kind}{number}"), registers)?;
                }
            }
        }
        // Its functions share the one interrupt.
        let Some(&irq) = group.interrupts().first() else {
            return Err(format!("its {name} has no interrupt"));
        };
        let lines = wiring.lines.of_flexcomm(number);
        let block = Flexcomm::new(number, irq, &functions, lines, &wiring.signals);
        let bus = Bus::new(block, Names::new(group.first, group.registers()), group.gate()?);
        self.peripheral_add(builder, group, Async::new(bus, flexcomm::run))
    }

    /// Put `gpio`, which has `registers`, on the bus.
    fn gpio_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        registers: &[Modelled],
        gpio: Gpio,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, &group.name(), registers)?;
        self.group_add(builder, group, gpio)
    }

    /// Put the PINT of `kind` on the bus.
    fn pint_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        kind: pint::Kind,
        signals: &Signals,
    ) -> Result<PeripheralId, String> {
        bus::check(self.device, &group.name(), pint::REGISTERS)?;
        self.group_add(builder, group, Pint::new(kind, &group.interrupts(), signals)?)
    }

    /// Put `block` on the bus, as the registers of `group`.
    fn group_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        block: impl Block,
    ) -> Result<PeripheralId, String> {
        let (names, gate) = (Names::new(group.first, group.registers()), group.gate()?);
        self.peripheral_add(builder, group, Bus::new(block, names, gate))
    }

    /// Put `peripheral` on the bus, at the addresses of `group`.
    fn peripheral_add(
        &self,
        builder: &mut Builder<v8m::Config>,
        group: &Group,
        peripheral: impl Peripheral,
    ) -> Result<PeripheralId, String> {
        let id = builder.peripheral(&group.name(), group.first, group.last, peripheral);
        if self.trust_zone {
            builder.claim(id, group.first | SECURE, group.last | SECURE);
        }
        Ok(id)
    }
}

/// Add what the peripherals share, with the clocks as `tree` has them and the
/// `functions` that have a clock of their own.
fn shared_add(
    builder: &mut Builder<v8m::Config>,
    silicon: Silicon,
    tree: Tree,
    functions: [PeripheralId; PERIPHERALS],
    (pads, security): (Pads, Security),
) {
    let max_hz = silicon.max_hz;
    builder.shared_with(move |chip| {
        // They are off after reset, and get their frequency as they start.
        let function_clocks = Function::all().map(|function| {
            let domain = chip.oscillator_add(clocks::FRO_1M_HZ, false);
            match function {
                Function::Systick(cpu) => chip.core_count(cpu, domain),
                _ => chip.place(functions[function.index()], domain),
            }
            domain
        });
        let function_clocks: Vec<_> = function_clocks.collect();
        let function_clocks = function_clocks.try_into().expect("there are as many");
        Shared {
            gates: Gates::BOOTED,
            clocks: tree,
            function_clocks,
            always_on_edges: [None; clocks::ALWAYS_ON.len()],
            doubled: [false; INTERFACES],
            pads,
            aux_bias: anactrl::AUX_BIAS_RESET,
            ports: usbhost::Ports::RESET,
            comparator: comparator::Registers::RESET,
            pin_inputs: inputmux::RESET,
            captures: inputmux::CAPTURES_RESET,
            sct_inputs: inputmux::SCT_RESET,
            dma_inputs: inputmux::DMA_RESET,
            software_reset: false,
            security,
            keys: Default::default(),
            prince: prince::Registers::BOOTED,
            activation_code: None,
            low_power: None,
            power_down: None,
            woken_by: 0,
            is_cold: false,
            max_hz,
        }
    });
}

/// How CPU1 is configured next to CPU0, which is as `first`: without the MPU,
/// the FPU, the DSP extension and the Security Extension (UM11126 section 1.7).
/// "CPU1 can not trigger deep-sleep" (section 13.2).
/// SYST_CALIB is CPU1TCKCAL (section 4.5.5), which is 0 after reset too.
fn second_config(first: v8m::Config) -> v8m::Config {
    v8m::Config {
        systick_calib: SYST_CALIB,
        dsp: false,
        fpu: false,
        mpu_regions: 0,
        security: v8m::Security::Absent,
        deep_sleep: false,
        ..first
    }
}

/// The nets that the peripherals are on.
struct Internal<'a> {
    /// Those of the board.
    pads: &'a BTreeMap<&'static str, NetId>,
    rails: Rails,
    lines: Lines,
    signals: Signals,
    /// Where USB0 and USB1 are on their buses, if the package has the pins.
    usb: [Option<usb::Wires>; 2],
    noise: Noise,
}

/// Where USB0 and USB1 are on their buses, if `pads` has theirs.
fn usb_wires(
    sim: &mut sim::Builder,
    pads: &BTreeMap<&'static str, NetId>,
    gnd: NetId,
) -> [Option<usb::Wires>; 2] {
    let mut wires = |dp, dm, name| {
        let (&dp, &dm) = pads.get(dp).zip(pads.get(dm))?;
        Some(usb::Wires::new(sim, dp, dm, name))
    };
    let usb0 = wires("USB0_DP", "USB0_DM", "USB0");
    let usb1 = wires("USB1_DP", "USB1_DM", "USB1").zip(pads.get("USB1_VBUS"));
    [usb0, usb1.map(|(wires, &vbus)| wires.supplied(sim, vbus, gnd))]
}

/// Have an access to a Secure address stop the run: on the chip it is a
/// SecureFault, which a core in Non-secure state cannot take here.
fn secure_refuse(builder: &mut Builder<v8m::Config>) {
    let area = Area("a Non-secure access to a Secure address");
    let id = builder.peripheral("SECURE", 0x1000_0000, 0x1FFF_FFFF, area);
    builder.claim(id, 0x3000_0000, 0x3FFF_FFFF).claim(id, 0x5000_0000, 0x5FFF_FFFF);
}

/// The nets of the pads that can be wired, those of the board or new ones.
fn pads_wire(
    sim: &mut sim::Builder,
    chip: &'static Chip,
    part: &Part,
    wiring: Wiring,
) -> Result<BTreeMap<&'static str, NetId>, BuildError> {
    let mut board = wiring.pads;
    let package = chip.packages.iter().find(|package| package.name == part.package);
    let pads = package.into_iter().flat_map(|package| package.pins.iter());
    let pads = pads.flat_map(|(_, pads)| pads).filter(|pad| {
        ["PIO", "RESETN", "XTAL", "USB0_D", "USB1_D", "USB1_VBUS"]
            .iter()
            .any(|kind| pad.starts_with(kind))
    });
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

/// The start and the size of the memory `name` of `chip`.
fn memory(chip: &Chip, name: &str) -> Result<(u32, u32), String> {
    let memory = chip.memories.iter().find(|memory| memory.name == name);
    let memory = memory.ok_or_else(|| format!("its description has no memory {name}"))?;
    let size = memory.size.ok_or_else(|| format!("its description gives no size of {name}"))?;
    Ok((memory.start, size))
}

/// What the chip's IDAU says of `address`: bit 28 makes it Secure, but for the
/// program memory, which it leaves to the SAU (UM11126 section 46.3.2.1). Its
/// region is its 256 MB (section 46.3.2.3).
fn idau(address: u32, _: Purpose) -> Idau {
    let region = (address >> 28) as u8;
    let attribute = match region {
        0 | 1 => Attribute::NonSecure,
        _ if region & 1 != 0 => Attribute::Secure,
        _ => Attribute::NonSecure,
    };
    Idau { attribute, region: Some(region) }
}

impl Describe<v8m::Config> for Config {
    /// The supply pins of the part's package.
    fn supplies(&self) -> Vec<SupplyPin> {
        self.part_find().map_or_else(|_| Vec::new(), |part| self.device.supply_pins_of(part))
    }

    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v8m::Config>, BuildError> {
        self.layout(sim, wiring)
    }
}
