//! STM32 microcontrollers for Microsim.
//!
//! A chip is built from the [`Description`] of one of its parts: its memories,
//! its core's configuration, and its peripherals. A peripheral without a model
//! is still on the bus, and touching it stops the run with a fault naming the
//! register.
//!
//! The STM32F3 and STM32F4 have an ARMv7-M core, so their chips are built as a
//! [`v7m::Mcu`], those of the STM32U5 with their ARMv8-M core as a
//! [`v8m::Mcu`], and those of the STM32C0 and STM32G0 as an [`Mcu`].
//!
//! Each series needs its feature: `stm32c0`, `stm32f3`, `stm32f4`, `stm32g0` or
//! `stm32u5`. None is on by default, and `full` turns on all of them.
//!
//! Sources: the reference manuals RM0490 (STM32C0 series, revision 6),
//! RM0444 (STM32G0x1, revision 6), RM0316 (STM32F303 and others, revision
//! 10), RM0383 (STM32F411, revision 4) and RM0456 (STM32U5 series, revision
//! 7), and the datasheets DS13867 (STM32C031, revision 4), DS12232 (STM32G071,
//! revision 5), DocID026415 (STM32F303xD/E, revision 5), DS10314
//! (STM32F411xC/E, revision 8), DS14217 (STM32U535xx, revision 5), DS14216
//! (STM32U545xx, revision 5), DS13737 (STM32U575xx, revision 10), DS13086
//! (STM32U585xx, revision 10), DS13633 (STM32U59xxx, revision 3) and DS13543
//! (STM32U5Axxx, revision 3).
//!
//! Each chip has a module, such as [`stm32c031`], with its parts and what
//! it takes to use one:
#![cfg_attr(feature = "stm32c0", doc = "```")]
#![cfg_attr(not(feature = "stm32c0"), doc = "```ignore")]
//! use microsim_stm32::stm32c031::*;
//!
//! let mcu = Standalone::new(Config::new(device())).unwrap();
//! assert!(mcu.pad("PA5").is_ok());
//! ```

#![cfg_attr(
    not(all(
        feature = "stm32c0",
        feature = "stm32f3",
        feature = "stm32f4",
        feature = "stm32g0",
        feature = "stm32u5"
    )),
    allow(dead_code, reason = "the shared modules have what only some of the series use")
)]

use std::collections::BTreeMap;
use std::fmt;

#[cfg(any(feature = "armv6m", feature = "armv7m", feature = "armv8m"))]
use microsim_arm::mcu::Describe;
use microsim_arm::mcu::{Builder, Layout};
#[cfg(feature = "armv8m")]
use microsim_arm::nvic::MAX_IRQS;
#[cfg(feature = "armv7m")]
use microsim_arm::v7m;
#[cfg(feature = "armv8m")]
use microsim_arm::v8m;
use microsim_core::chip::oscillator::Pins;
use microsim_core::chip::{BuildError, DomainId, NoSuchPad, Supply, SupplyPin, Wiring};
use microsim_core::param::{self, Params};
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, PeripheralId, Reset, Size};
use microsim_core::sim::net::{
    Drive, DriverId, Electrical, Electricals, InputId, NetId, Rails, Thresholds,
};
use microsim_core::sim::{self, Measured, Rate, Time};
use microsim_core::units::{Frequency, Ratio, Voltage};
use microsim_core::{ComponentId, PeripheralFault};
use microsim_desc::{
    Chip, Core, Field, Fuse, Limits, Outputs, PadDrivers, Parameter, Register, Revision, param_set,
};

// The API.
pub mod blueprint;
#[cfg(feature = "stm32c0")]
pub mod stm32c031;
#[cfg(feature = "stm32f3")]
pub mod stm32f303;
#[cfg(feature = "stm32f4")]
pub mod stm32f411;
#[cfg(feature = "stm32g0")]
pub mod stm32g071;
#[cfg(feature = "stm32u5")]
pub mod stm32u535;
#[cfg(feature = "stm32u5")]
pub mod stm32u545;
#[cfg(feature = "stm32u5")]
pub mod stm32u575;
#[cfg(feature = "stm32u5")]
pub mod stm32u585;
#[cfg(feature = "stm32u5")]
pub mod stm32u595;
#[cfg(feature = "stm32u5")]
pub mod stm32u599;
#[cfg(feature = "stm32u5")]
pub mod stm32u5a5;
#[cfg(feature = "stm32u5")]
pub mod stm32u5a9;

#[cfg(feature = "stm32u5")]
mod backup_sram;
mod boot;
mod factory;
mod flash;
#[doc(hidden)]
pub mod front;
#[cfg(feature = "stm32u5")]
pub mod gtzc;
#[cfg(feature = "stm32u5")]
mod icache;
#[cfg(feature = "stm32u5")]
mod late;
#[cfg(feature = "stm32u5")]
mod lpgpio;
#[doc(hidden)]
pub mod lptim;
#[cfg(feature = "stm32u5")]
mod master;
#[cfg(feature = "stm32u5")]
pub mod pka;
mod pwr;
#[cfg(feature = "stm32u5")]
mod ramcfg;
mod signal_interrupt;
mod supply;
mod trigger;
#[cfg(feature = "stm32u5")]
pub mod trustzone;

// These are public for `microsim-py32`, whose chips share models with these,
// and for tests. They are no part of the API, and may change in any release.
#[doc(hidden)]
pub use self::pwr::{RTC_WAKES, TAMP_WAKES, pulls, wake_up};
#[doc(hidden)]
pub mod adc;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod aes;
#[doc(hidden)]
pub mod amplifier;
#[doc(hidden)]
pub mod apb;
#[doc(hidden)]
pub mod bypass;
#[doc(hidden)]
#[cfg(feature = "stm32c0")]
pub mod c0;
#[doc(hidden)]
pub mod clocks;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod comp;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod cordic;
#[doc(hidden)]
pub mod crc;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod crs;
#[doc(hidden)]
pub mod crystal;
#[doc(hidden)]
pub mod dac;
#[doc(hidden)]
pub mod dbg;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod dcache;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod dcmi;
#[cfg(feature = "stm32u5")]
pub mod dlyb;
#[doc(hidden)]
pub mod dma;
#[cfg(feature = "stm32u5")]
pub mod dma2d;
#[doc(hidden)]
pub mod dmamux;
#[doc(hidden)]
pub mod exti;
#[doc(hidden)]
#[cfg(feature = "stm32f3")]
pub mod f3;
#[doc(hidden)]
#[cfg(feature = "stm32f4")]
pub mod f4;
#[cfg(feature = "stm32u5")]
pub mod fdcan;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod fmac;
#[cfg(feature = "stm32u5")]
pub mod fsmc;
#[cfg(feature = "stm32u5")]
mod full_speed;
#[doc(hidden)]
#[cfg(feature = "stm32g0")]
pub mod g0;
#[doc(hidden)]
pub mod gate;
#[cfg(feature = "stm32u5")]
pub mod gfxmmu;
#[doc(hidden)]
pub mod gpio;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod hash;
#[doc(hidden)]
pub mod hsi;
#[doc(hidden)]
pub mod i2c;
#[doc(hidden)]
pub mod iwdg;
#[doc(hidden)]
pub mod lacking;
#[doc(hidden)]
pub mod limits;
#[doc(hidden)]
pub mod lsi;
#[cfg(feature = "stm32u5")]
pub mod ltdc;
#[doc(hidden)]
pub mod mco;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod mdf;
#[doc(hidden)]
pub mod memory_map;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod octospi;
#[cfg(feature = "stm32u5")]
pub mod octospim;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod opamp;
#[doc(hidden)]
pub mod oscillator;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod otfdec;
#[cfg(feature = "stm32u5")]
pub mod otg;
#[doc(hidden)]
pub mod peripheral_reset;
#[doc(hidden)]
pub mod rcc;
#[doc(hidden)]
pub mod reset;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod rng;
#[doc(hidden)]
pub mod rtc;
#[cfg(feature = "stm32u5")]
pub mod saes;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod sai;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod sdmmc;
#[doc(hidden)]
pub mod signature;
#[doc(hidden)]
pub mod spi;
#[doc(hidden)]
pub mod strength;
#[doc(hidden)]
pub mod syscfg;
#[doc(hidden)]
pub mod tamp;
#[doc(hidden)]
pub mod timer;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod u5;
#[doc(hidden)]
pub mod usart;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod usb;
#[doc(hidden)]
#[cfg(feature = "stm32u5")]
pub mod vrefbuf;
#[doc(hidden)]
pub mod wwdg;

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod input_voltage_tests;
#[cfg(all(
    test,
    feature = "stm32c0",
    feature = "stm32f3",
    feature = "stm32g0",
    feature = "stm32u5"
))]
mod output_tests;
#[cfg(all(
    test,
    feature = "stm32c0",
    feature = "stm32f3",
    feature = "stm32g0",
    feature = "stm32u5"
))]
mod pull_tests;
#[cfg(test)]
mod testing;

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[
    #[cfg(feature = "stm32c0")]
    c0::stm32c031,
    #[cfg(feature = "stm32f3")]
    f3::stm32f303xe,
    #[cfg(feature = "stm32f4")]
    f4::stm32f411xe,
    #[cfg(feature = "stm32g0")]
    g0::stm32g071,
    #[cfg(feature = "stm32u5")]
    u5::stm32u535,
    #[cfg(feature = "stm32u5")]
    u5::stm32u545,
    #[cfg(feature = "stm32u5")]
    u5::stm32u575,
    #[cfg(feature = "stm32u5")]
    u5::stm32u585,
    #[cfg(feature = "stm32u5")]
    u5::stm32u595,
    #[cfg(feature = "stm32u5")]
    u5::stm32u599,
    #[cfg(feature = "stm32u5")]
    u5::stm32u5a5,
    #[cfg(feature = "stm32u5")]
    u5::stm32u5a9,
];

use bypass::ClockPin;
use clocks::{Clocks, FlashLimits};
use crystal::CrystalPins;
use gate::{Gate, Gates};
use hsi::Hsi;
use lsi::Lsi;
use memory_map::MemoryMap;
#[cfg(feature = "armv6m")]
pub use microsim_arm::mcu::{Mcu, Standalone};
pub use microsim_core::param::Param;
pub use microsim_core::sim::Stop;
use signature::UniqueId;

/// What an STM32's peripherals share, owned by the chip and reached
/// through [`BusCx::shared`].
///
/// That is the clock tree, the clock gates that RCC opens and closes, the
/// GPIO inputs that EXTI watches, the LSI and the LSE, the pins of the crystal
/// oscillators, the DMA requests' routes, and the RTC domain.
#[doc(hidden)]
#[derive(Clone, Debug)]
pub struct Shared {
    pub clocks: Clocks,
    pub gates: Gates,
    /// The gates of the timers that SYSCLK clocks, by an erratum: see
    /// [`timer`]. Each has an oscillator domain at SYSCLK.
    pub on_sysclk: Vec<Gate>,
    /// The gates of the timers whose clock RCC_CCIPR selects. Each has an
    /// oscillator domain, which RCC runs from that clock.
    pub selected: Vec<Gate>,
    /// The AHB prescaler's division of SYSCLK into HCLK, as RCC sets it.
    pub hpre: u64,
    /// SYSCLK, as the source of an oscillator domain: see [`gate::sysclk`].
    pub sysclk: microsim_core::chip::OscillatorSource,
    /// Stop mode has stopped the clocks, and with them the oscillators of
    /// [`Shared::on_sysclk`] and [`Shared::selected`]: see
    /// [`gate::oscillators_stop`].
    pub oscillators_stopped: bool,
    /// The inputs of each GPIO port, by its letter.
    pub inputs: BTreeMap<char, PortInputs>,
    pub lsi: oscillator::Oscillator,
    /// The LSE, once LSEON was first set, with the crystal found then.
    pub lse: Option<oscillator::Oscillator>,
    /// The LSE's pins, if the part's package has both.
    pub lse_pins: Option<CrystalPins>,
    /// The pin of the LSE that takes a clock, on a chip whose model has the
    /// LSE's bypass.
    pub lse_input: Option<ClockPin>,
    /// The HSE, while it clocks the RTC. A chip whose RTC is [`rtc`]'s has its
    /// divider set to what RTCCLK is of it.
    pub hse: Option<oscillator::Oscillator>,
    /// The HSE's pins, if the part's package has both.
    pub hse_pins: Option<CrystalPins>,
    /// The pin of the HSE that takes a clock, if the part's package has it.
    pub hse_input: Option<ClockPin>,
    /// The pin of the clock output LSCO, if the part's package has it.
    pub lsco: Option<LscoPin>,
    pub dma: dmamux::Routes,
    /// The port of each of EXTI's lines on a pin, if there is one for the value
    /// in EXTI_EXTICRx.
    pub exti_ports: [Option<char>; 16],
    /// The lines of EXTI whose edges trigger a peripheral of the U5 or the F4's
    /// ADC, one bit each, by the peripheral's base address.
    pub exti_triggers: BTreeMap<u32, u16>,
    /// The channels of timers that trigger the F4's ADC, by the timer's base
    /// address and the channel's number.
    pub adc_channels: [Option<(u32, usize)>; 2],
    /// The last result that ADC1 of the U5, and ADC2, gave its MDF.
    pub adc_data: [i16; 2],
    pub rtc: rcc::RtcDomain,
    /// Whether the RTC needs RTCCLK's edges, while its calendar counts:
    /// RCC refuses to change RTCCLK then (see [`rtc`]).
    pub rtc_needs_clock: bool,
    /// What of the RTC is secure and privileged, which it keeps over a reset.
    pub rtc_protected: rtc::Protected,
    /// Whether TAMP samples a tamper input on RTCCLK: RCC refuses to change
    /// RTCCLK then too (see [`tamp`]).
    pub tamp_needs_clock: bool,
    /// The nets of the pins that the RTC drives as RTC_OUT1 and RTC_OUT2, or
    /// takes at CALIB's next rising edge: the RTC tells TAMP, which refuses
    /// a tamper input on them.
    pub rtc_outputs: [Option<NetId>; 2],
    /// The RTC's asynchronous prescaler, which ticks ck_apre, while the RTC
    /// has a calendar: the RTC tells TAMP.
    pub rtc_prescaler: Option<rtc::Prescaler>,
    /// RTC_CR's TAMPTS: the RTC tells TAMP that a tamper event takes a
    /// timestamp.
    pub tampts: bool,
    /// The RTCCLK edges of the tamper events that take a timestamp, which TAMP
    /// tells the RTC of: see [`rtc::TAMPER_EVENT`].
    pub tamper_events: Vec<u64>,
    /// How often the flash has erased the backup registers with itself, as its
    /// read protection was taken back: it tells TAMP.
    pub backup_erases: u32,
    /// When the RTC's calendar reached its largest value, at which it stands:
    /// the RTC tells TAMP.
    pub calendar_overflowed: Option<Time>,
    /// PWR_CR1's DBP on the G0: RCC_BDCR takes writes (RM0444 rev 6 section
    /// 5.4.23). Clear after reset.
    pub dbp: bool,
    /// RCC_CCIPR's selections of the peripherals' kernel clocks, on a chip
    /// whose models read them.
    pub ccipr: u32,
    /// RCC_BDCR's LSCOSEL: the low-speed clock LSC is the LSE and not the LSI,
    /// on a chip with peripherals that run from it.
    pub lsc_is_lse: bool,
    /// RCC_BDCR's LSCOEN: the LSC is on for the peripherals that need this, on
    /// a chip with such.
    pub lsc_is_on: bool,
    /// The LSE was switched on while the HSE was off, on a chip where that may
    /// upset the peripherals that run from it.
    pub lse_without_hse: bool,
    /// PWR_CR1's LPR: the low-power regulator supplies the chip in Stop mode,
    /// on a chip with peripherals that it matters to.
    pub low_power_regulator: bool,
    /// SYSCLK is one that low-power run mode takes, on a chip whose model has
    /// that mode: RCC tells PWR.
    pub low_power_sysclk: bool,
    /// The chip is in low-power run mode, or on its way out of it, on a chip
    /// whose model has that mode: PWR tells RCC and the flash.
    pub low_power_run: bool,
    /// PWR_CR1's LPR selects a deeper Stop mode, in which the peripherals that
    /// run from the LSI or watch the supply are not known to work, on a chip
    /// with one.
    pub deep_stop: bool,
    /// The filter of the voltage detector is at work, on the clock that
    /// RCC_CCIPR selects for it, on a chip whose detector has a filter.
    pub detector_filters: bool,
    /// SYSCFG_CFGR2's PVD_LOCK: PWR keeps the voltage detector as it is, on or
    /// off, on a chip whose models know the bit.
    pub detector_locked: bool,
    /// The clock domain of what Stop mode stops, on a chip whose PWR has a
    /// model: see [`pwr`].
    pub stopped: Option<DomainId>,
    /// The domains of the clocks that [`Context::own_clock`] gave out, by its
    /// numbers.
    pub own_clocks: Vec<DomainId>,
    /// RCC_SRDAMR, on a chip that has it: which peripherals of the SmartRun
    /// domain wake the chip from Stop mode.
    pub srdamr: u32,
    /// PWR_CR1's LPMS, on a chip whose peripherals ask which Stop mode it
    /// selects.
    pub lpms: u32,
    /// PWR_CR1's LPMS selects Stop 3 mode for deep sleep, which only PWR's
    /// wake-up events end: whether the RTC and TAMP are the sources of ones
    /// that are enabled.
    pub stop_3_with: Option<InternalWakeUps>,
    /// The mode that PWR_CR1's LPMS selects for deep sleep if it is Standby or
    /// Shutdown.
    ///
    /// Either resets the chip with this cause, so a peripheral that Stop mode
    /// would leave in a state without a model does not mind.
    pub standby: Option<Reset>,
    /// The flash loads the option bytes as the chip wakes from Standby: PWR
    /// tells the flash, on a chip where firmware selects that.
    pub standby_loads_options: bool,
    /// The regulator's voltage scale that PWR_CR's VOS selects, on a chip with
    /// scales, which it is in while the PLL is on. 2 after reset: see
    /// [`pwr::f4`].
    pub voltage_scale: u32,
    /// When the PLL was switched on, while it is, on a chip whose regulator
    /// changes its scale with it.
    pub pll_since: Option<Time>,
    /// The chip's supply and ground, if it has them: see [`supply`].
    pub rails: Option<Rails>,
    /// When the chip is let go, once something has woken it from Standby or
    /// Shutdown: PWR tells the reset logic.
    pub woken_until: Option<Time>,
    /// EXTI_IMR1: the lines that wake the chip from Stop mode.
    pub exti_lines: u32,
    /// EXTI_EMR1: the lines that send the core an event.
    pub exti_events: u32,
    /// SYSCFG_EXTICR1 to SYSCFG_EXTICR4, on a chip whose EXTI lines take their
    /// ports from SYSCFG, such as the STM32F3: see [`syscfg::f3`].
    pub exticr: [u32; 4],
    /// The GPIO lines whose pins EXTI watches, one bit each, on such a chip:
    /// SYSCFG refuses to move them.
    pub exti_watched: u32,
    /// Which of its frequencies the HSI runs at, for a flash whose timing
    /// follows it, as the index that RCC selects it by. `None` while it is off,
    /// or if the chip's RCC does not say.
    pub hsi: Option<usize>,
    /// The GPIO on the pad that carries NRST, by its port's letter and its
    /// number, if the part has the pad.
    pub nrst: Option<(char, usize)>,
    /// The options in force. Change them with [`Shared::options_load`].
    pub loaded: LoadedOptions,
    /// The memory that the chip booted from, and the one that address 0 shows
    /// now.
    pub booted_from: BootMemory,
    pub at_zero: BootMemory,
    /// What only the models of the STM32U5 share.
    #[cfg(feature = "stm32u5")]
    pub u5: u5::State,
}

/// The peripherals whose interrupts are sources of PWR's wake-up events.
#[derive(Clone, Copy, Debug)]
pub struct InternalWakeUps {
    pub rtc: bool,
    pub tamp: bool,
}

/// What the option bytes in force say to peripherals other than the flash.
///
/// They are as the chip was built, unless its flash loads others at a reset.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoadedOptions {
    /// What the pad that carries NRST is.
    pub nrst_mode: reset::NrstMode,
    /// The independent watchdog runs from reset.
    pub hardware_watchdog: bool,
    /// The independent watchdog does not count in Stop mode.
    pub watchdog_freezes: bool,
    /// The thresholds of the brown-out reset, if it is on.
    pub brown_out: Option<reset::Thresholds>,
    /// The option nBOOT1, for a chip whose boot pin selects between other
    /// memories than main flash by it.
    pub nboot1: bool,
    /// The memory that the chip boots from, if only the option bytes say so.
    pub boot: BootMemory,
    /// The chip boots from main flash, whatever its boot pin and nBOOT1 say.
    pub boot_is_locked: bool,
    /// The flash is under read protection.
    pub read_protected: bool,
    /// The chip is reset instead of going into Standby mode, on a CH32V003.
    pub standby_resets: bool,
}

/// A memory that address 0 can show.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootMemory {
    Flash,
    /// The end of the main flash, from this address on.
    FlashFrom(u32),
    Sram,
}

impl LoadedOptions {
    /// What holds before the flash has loaded the option bytes.
    const UNLOADED: LoadedOptions = LoadedOptions {
        nrst_mode: reset::NrstMode::Bidirectional,
        hardware_watchdog: false,
        watchdog_freezes: false,
        brown_out: None,
        nboot1: true,
        boot: BootMemory::Flash,
        boot_is_locked: false,
        read_protected: false,
        standby_resets: false,
    };
}

impl Shared {
    /// The clock tree as after reset, with HCLK at `hclk` and the flash
    /// limits of `family`, no gates, no ports, the LSI `lsi`, off, and no
    /// pins for the LSE and the HSE.
    pub fn new(hclk: impl Into<Rate>, family: Family, lsi: Lsi) -> Shared {
        Shared {
            clocks: Clocks::new(hclk, family.flash_limits),
            gates: Gates::default(),
            on_sysclk: Vec::new(),
            selected: Vec::new(),
            hpre: 1,
            sysclk: microsim_core::chip::OscillatorSource::Chip,
            oscillators_stopped: false,
            srdamr: 0,
            lpms: 0,
            inputs: BTreeMap::new(),
            lsi: lsi.oscillator(),
            lse: None,
            lse_pins: None,
            lse_input: None,
            hse: None,
            hse_pins: None,
            hse_input: None,
            lsco: None,
            dma: dmamux::Routes::default(),
            exti_ports: [Some('A'); 16],
            exti_triggers: BTreeMap::new(),
            adc_data: [0; 2],
            adc_channels: [None; 2],
            rtc: rcc::RtcDomain::default(),
            rtc_needs_clock: false,
            tamp_needs_clock: false,
            rtc_outputs: [None; 2],
            rtc_prescaler: None,
            rtc_protected: rtc::Protected::default(),
            tampts: false,
            tamper_events: Vec::new(),
            backup_erases: 0,
            calendar_overflowed: None,
            dbp: false,
            ccipr: 0,
            lsc_is_lse: false,
            lsc_is_on: false,
            lse_without_hse: false,
            low_power_regulator: false,
            low_power_sysclk: false,
            low_power_run: false,
            deep_stop: false,
            detector_filters: false,
            detector_locked: false,
            stopped: None,
            own_clocks: Vec::new(),
            stop_3_with: None,
            standby: None,
            standby_loads_options: false,
            voltage_scale: 2,
            pll_since: None,
            rails: None,
            woken_until: None,
            exti_lines: 0,
            exti_events: 0,
            exticr: [0; 4],
            exti_watched: 0,
            hsi: None,
            nrst: None,
            booted_from: BootMemory::Flash,
            at_zero: BootMemory::Flash,
            loaded: LoadedOptions::UNLOADED,
            #[cfg(feature = "stm32u5")]
            u5: u5::State::new(),
        }
    }

    /// Put `options` in force, for the flash as a reset loads them.
    ///
    /// The pad that carries NRST is a GPIO pin only if they say so. The reset
    /// logic and the watchdog go by them as they start after the reset.
    pub fn options_load(&mut self, options: LoadedOptions) {
        self.loaded = options;
        let Some((letter, pin)) = self.nrst else { return };
        let Some(port) = self.inputs.get_mut(&letter) else { return };
        let reserved = &mut port.reserved[pin];
        if options.nrst_mode != reset::NrstMode::Gpio {
            *reserved = Some(Taken::Nrst);
        } else if *reserved == Some(Taken::Nrst) {
            *reserved = None;
        }
    }

    /// Give the LSE its pins as it starts, or give them back to the ports as it
    /// stops.
    pub fn lse_pins_give(&mut self, to_oscillator: bool) {
        if let Some(pins) = &self.lse_pins {
            pins.give(&mut self.inputs, Taken::Lse, to_oscillator);
        }
    }

    /// Give the LSE the one pin it has while it is bypassed as it starts, or
    /// give it back to the port as it stops.
    pub fn lse_input_give(&mut self, to_oscillator: bool) {
        if let Some(pin) = &self.lse_input {
            pin.give(&mut self.inputs, Taken::Lse, to_oscillator);
        }
    }

    /// Give the HSE its pins as it starts from its crystal, or give them back
    /// to the ports as it stops.
    pub fn hse_pins_give(&mut self, to_oscillator: bool) {
        if let Some(pins) = &self.hse_pins {
            pins.give(&mut self.inputs, Taken::Hse, to_oscillator);
        }
    }

    /// Give the HSE the one pin it has while it is bypassed as it starts, or
    /// give it back to the port as it stops.
    pub fn hse_input_give(&mut self, to_oscillator: bool) {
        if let Some(pin) = &self.hse_input {
            pin.give(&mut self.inputs, Taken::Hse, to_oscillator);
        }
    }

    /// Give LSCO its pin as it is switched on, or give it back to the port as
    /// it is switched off.
    pub fn lsco_pin_give(&mut self, to_output: bool) {
        if let Some(lsco) = &self.lsco {
            lsco.pin.give(&mut self.inputs, Taken::Lsco, to_output);
        }
    }
}

/// A pin of the chip: its net, and the input that reads it by the pad's
/// thresholds.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub net: NetId,
    pub input: InputId,
}

/// The pins of a GPIO port as the port's inputs see them.
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct PortInputs {
    /// The pin each GPIO is on: its pad's, unless SYSCFG remaps it (see
    /// [`syscfg`]).
    pub pins: [Pin; 16],
    /// The pin of each GPIO's own pad.
    pub pads: [Pin; 16],
    /// For a GPIO that a remap can leave without a pin, the net inside the
    /// chip that it is on then.
    pub loose: [Option<Pin>; 16],
    /// The pins in analog mode, one bit each, whose input buffer is off:
    /// they read as 0 (RM0490 rev 6 section 8.3.12).
    pub analog: u16,
    /// What takes each pin that is not a GPIO pin now.
    pub reserved: [Option<Taken>; 16],
    /// The pads, one bit each, that TAMP has as tamper inputs, which the port
    /// does not drive: see [`tamp`]. The port still reads them.
    pub tamper: u16,
    /// The pad, as a bit, that the RTC has as its timestamp input RTC_TS, as
    /// [`PortInputs::tamper`]: see [`rtc`].
    pub timestamp: u16,
    /// The pads, one bit each, that the RTC drives as RTC_OUT1 or RTC_OUT2.
    /// The port does not drive them, and their input buffer is off: see
    /// [`rtc::output`].
    pub rtc_output: u16,
    /// Those of them that have to stay in input mode, as the STM32F3's
    /// RTC_ALARM output in open-drain mode asks for.
    pub rtc_needs_input: u16,
    /// The pins in input mode, one bit each.
    pub input_mode: u16,
    /// The pins in alternate function mode, one bit each, and AFRL and AFRH.
    pub alternate: u16,
    pub afr: [u32; 2],
}

impl PortInputs {
    /// Whether GPIO `gpio` is connected to its alternate function `af`.
    pub fn has_function(&self, gpio: usize, af: u8) -> bool {
        let selected = self.afr[gpio / 8] >> (4 * (gpio % 8)) & 0xF;
        self.alternate >> gpio & 1 != 0 && selected == u32::from(af)
    }

    /// Whether GPIO `gpio` reads nothing from its pin, as its input buffer is
    /// off: in analog mode, or on a pad that the RTC drives.
    pub fn reads_nothing(&self, gpio: usize) -> bool {
        let driven =
            |pad: usize| self.rtc_output >> pad & 1 != 0 && self.pads[pad] == self.pins[gpio];
        self.analog >> gpio & 1 != 0 || (0..16).any(driven)
    }
}

/// The pin of the clock output LSCO.
#[doc(hidden)]
#[derive(Clone, Debug)]
pub struct LscoPin {
    pub pin: ClockPin,
    /// The driver that puts LSCO out.
    pub driver: DriverId,
    /// The driver of [`mco::LSCO_PIN`].
    pub taken: DriverId,
    /// LSCO has the pin whatever its port's setup, as
    /// [`Family::lsco_over_port`] has it.
    pub over_port: bool,
}

/// What makes a pad something other than a GPIO pin.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Taken {
    /// The option bytes make it the reset pin NRST.
    Nrst,
    /// The LSE runs, and has it.
    Lse,
    /// The HSE runs, and has it.
    Hse,
    /// The clock output LSCO is on, and has it.
    Lsco,
    /// The debug interface has it, on a chip whose AFIO can take it away.
    Debug,
}

impl Taken {
    /// The fault of a GPIO port that sets the pin up.
    pub fn gpio(self) -> &'static str {
        match self {
            Taken::Nrst => {
                "a GPIO pin that the option bytes make the NRST pin (FLASH_OPTR NRST_MODE)"
            }
            Taken::Lse => "a change of a GPIO pin that the LSE has while it runs",
            Taken::Hse => "a change of a GPIO pin that the HSE has while it runs",
            Taken::Lsco => "a change of a GPIO pin that LSCO has while it is on",
            Taken::Debug => "a change of a GPIO pin that the debug interface has",
        }
    }

    /// The fault of an EXTI line on the pin.
    pub fn exti(self) -> &'static str {
        match self {
            Taken::Nrst => "an EXTI line on a pin that the option bytes make the NRST pin",
            Taken::Lse => "an EXTI line on a pin that the LSE has while it runs",
            Taken::Hse => "an EXTI line on a pin that the HSE has while it runs",
            Taken::Lsco => "an EXTI line on a pin that LSCO has while it is on",
            Taken::Debug => "an EXTI line on a pin that the debug interface has",
        }
    }
}

/// The thresholds of a digital input, by the lowest supply each applies at, as
/// [`Nets::input_add`](microsim_core::sim::net::Nets::input_add) takes them.
#[doc(hidden)]
pub type InputThresholds = Vec<(f64, Thresholds)>;

/// The thresholds of the inputs of a chip's pins. They are empty where the
/// chip's description gives none.
#[doc(hidden)]
#[derive(Clone, Debug)]
pub struct Inputs {
    /// Those of the pads.
    pads: InputThresholds,
    /// Those of the pads that have their own.
    own: BTreeMap<String, InputThresholds>,
    /// Those of the reset pin NRST.
    pub nrst: InputThresholds,
    /// Those of the boot pin BOOT0, if they are its own.
    pub boot0: InputThresholds,
}

impl Inputs {
    fn new(chip: &Chip) -> Result<Inputs, Error> {
        let checked = |what: &str, given: &[microsim_desc::Thresholds]| {
            if let Some(unchecked) = given.iter().find(|thresholds| !thresholds.checked) {
                return error(format!("{what} from {} V are not checked", unchecked.vcc));
            }
            Ok(given.iter().map(microsim_desc::Thresholds::by_supply).collect())
        };
        let mut own = BTreeMap::new();
        for pad in chip.pads.iter().filter(|pad| !pad.thresholds.is_empty()) {
            let what = format!("the thresholds of pad {}", pad.name);
            own.insert(pad.name.clone(), checked(&what, &pad.thresholds)?);
        }
        let of_signal = |signal| chip.signal_thresholds.get(signal).map_or(&[][..], Vec::as_slice);
        Ok(Inputs {
            pads: checked("the thresholds", &chip.thresholds)?,
            own,
            nrst: checked("the thresholds of NRST", of_signal("NRST"))?,
            boot0: checked("the thresholds of BOOT0", of_signal("BOOT0"))?,
        })
    }

    /// The thresholds of `pad`, such as `"PA5"`.
    pub fn of_pad(&self, pad: &str) -> &InputThresholds {
        self.own.get(pad).unwrap_or(&self.pads)
    }
}

/// A chip: what a model of it is built from.
#[derive(Clone, Debug)]
pub struct Description {
    /// The part, such as `"STM32C031C6T"`.
    pub name: String,
    #[doc(hidden)]
    pub family: Family,
    #[doc(hidden)]
    pub core: CoreConfig,
    /// The core clock after reset.
    #[doc(hidden)]
    pub reset_hz: u64,
    #[doc(hidden)]
    pub flash: (u32, u32),
    #[doc(hidden)]
    pub ram: (u32, u32),
    /// The CCM SRAM, its address and size, on a chip that has it: RAM that
    /// only the core reaches.
    #[doc(hidden)]
    pub ccm: Option<(u32, u32)>,
    /// SRAM2, the memory right after [`Description::ram`], on a chip whose
    /// Standby mode can keep its pages.
    #[doc(hidden)]
    pub sram2: Option<(u32, u32)>,
    /// SRAM3, the memory right after [`Description::sram2`], on a chip that has
    /// it.
    #[doc(hidden)]
    pub sram3: Option<(u32, u32)>,
    /// SRAM4, a memory apart from the others, on a chip that has it.
    #[doc(hidden)]
    pub sram4: Option<(u32, u32)>,
    /// SRAM5, the memory right after [`Description::sram3`], on a chip that has
    /// it.
    #[doc(hidden)]
    pub sram5: Option<(u32, u32)>,
    /// The backup SRAM, on a chip whose model has it.
    #[doc(hidden)]
    pub backup_sram: Option<(u32, u32)>,
    #[doc(hidden)]
    pub peripherals: Vec<PeripheralDescription>,
    /// Every clock enable bit in RCC, whether or not its peripheral has a
    /// model.
    #[doc(hidden)]
    pub gates: Vec<GateDescription>,
    /// Which pins can carry which peripheral signals. Only signals that a
    /// model uses are listed.
    #[doc(hidden)]
    pub routes: Vec<Route>,
    /// The part's package, such as `"LQFP48"`.
    #[doc(hidden)]
    pub package: String,
    /// The pads on the pins of the part's package, such as `"PA5"`. Ports
    /// connect only these to the chip's pins.
    #[doc(hidden)]
    pub pins: Vec<String>,
    /// The pads that share a pin, a group for each pin that has several.
    /// The pads of a group are on one net.
    #[doc(hidden)]
    pub bonds: Vec<Vec<String>>,
    /// The pad that can be the reset pin NRST, such as `"PF2"`, or that is
    /// nothing else, if a pin of the part's package carries it and the models
    /// have it.
    #[doc(hidden)]
    pub nrst: Option<String>,
    /// The pad of the boot pin BOOT0, if the part's package has a pin for it.
    #[doc(hidden)]
    pub boot0: Option<String>,
    /// The thresholds of the pins' inputs.
    #[doc(hidden)]
    pub inputs: Inputs,
    /// The pads of the pins that an LSE crystal goes on, such as `["PC14",
    /// "PC15"]`, if pins of the part's package carry them: see
    /// [`Family::lse_signals`].
    #[doc(hidden)]
    pub lse_pins: Option<[String; 2]>,
    /// The pads of the pins that an HSE crystal goes on, as [`Self::lse_pins`]:
    /// see [`Family::hse_signals`].
    #[doc(hidden)]
    pub hse_pins: Option<[String; 2]>,
    /// The pad of the pin that takes a clock for the HSE, if a pin of the
    /// part's package carries it: the input of the first of
    /// [`Family::hse_signals`] that is there.
    #[doc(hidden)]
    pub hse_input: Option<String>,
    /// The pad of the clock output LSCO, if the part's package has it.
    #[doc(hidden)]
    pub lsco: Option<String>,
    /// The pads of TAMP's inputs TAMP_IN1 to TAMP_IN8, or of the RTC's
    /// RTC_TAMP1 to RTC_TAMP3, each if the part's package has a pin for it.
    #[doc(hidden)]
    pub tamper_inputs: [Option<String>; tamp::MOST],
    /// The pad of the RTC's timestamp input RTC_TS, if the part's package has
    /// a pin for it.
    #[doc(hidden)]
    pub timestamp_input: Option<String>,
    /// The pads of the RTC's outputs RTC_OUT1, or its one RTC_OUT, and
    /// RTC_OUT2, each if the part's package has a pin for it.
    #[doc(hidden)]
    pub rtc_outputs: [Option<String>; 2],
    /// The option bytes as the chip is shipped, each a word of fields.
    #[doc(hidden)]
    pub options: Vec<Fuse>,
    /// tRSTTEMPO, the chip's parameter of that name.
    #[doc(hidden)]
    pub temporization: Limits<Time>,
    /// The shortest pulse on NRST that is not filtered, the chip's parameter
    /// that [`Family::nrst_pulse`] names, if its datasheet gives one.
    #[doc(hidden)]
    pub nrst_pulse: Option<Limits<Time>>,
    /// The HSI's frequency, the chip's parameter that [`Family::hsi`] names.
    #[doc(hidden)]
    pub hsi_frequency: Limits<Frequency>,
    /// The HSI's start-up time, the chip's parameter that [`Family::hsi`]
    /// names.
    #[doc(hidden)]
    pub hsi_start_up: Limits<Time>,
    /// The MSI's frequency after reset, the chip's parameter that
    /// [`Family::msi`] names, on a chip that starts from the MSI.
    #[doc(hidden)]
    pub msi_frequency: Option<Limits<Frequency>>,
    /// fLSI, the chip's parameter of that name.
    #[doc(hidden)]
    pub lsi_frequency: Limits<Frequency>,
    /// The LSI's start-up time, the chip's parameter that
    /// [`Family::lsi_start_up`] names.
    #[doc(hidden)]
    pub lsi_start_up: Limits<Time>,
    /// The chip's name, such as `"STM32C031"`.
    pub chip: String,
    /// The silicon revisions that the chip can be built as.
    #[doc(hidden)]
    pub revisions: Vec<Revision>,
    /// The one of them that the chip is unless [`Config::revision`] chooses
    /// another: the one that DBG_IDCODE's reset value names, or the oldest if
    /// that value is not known. None for a chip whose description lists none.
    #[doc(hidden)]
    pub revision: Option<Revision>,
    /// The parameters of the chip's datasheet that are checked.
    #[doc(hidden)]
    pub parameters: Vec<Parameter>,
    /// What the pads drive through.
    #[doc(hidden)]
    pub outputs: Outputs,
    /// The supply pins of the part's package.
    #[doc(hidden)]
    pub supplies: Vec<SupplyPin>,
    /// The GPIOs of the chip by port letter, a bit each, whether or not the
    /// part's package has pins for them.
    #[doc(hidden)]
    pub ports: BTreeMap<char, u32>,
    /// The chip's wake-up pins by number, 1 for WKUP1, each with the pad that
    /// carries it on the part's package, if one does.
    #[doc(hidden)]
    pub wake_up_pins: BTreeMap<u32, Option<String>>,
    /// The pads that a wake-up event can come from, by its number, 1 for WKUP1,
    /// and that of the source, on a chip that selects between several. A pad
    /// that the part's package lacks is `None`.
    #[doc(hidden)]
    pub wake_up_sources: BTreeMap<(u32, u32), Option<String>>,
    /// The additional functions of the pads on the part's package, such as
    /// `"COMP1_INP1"`, each with its pad.
    #[doc(hidden)]
    pub additional_functions: Vec<(String, String)>,
}

impl Description {
    /// The pad with the additional function `signal`, if the part's package has
    /// it.
    ///
    /// # Panics
    ///
    /// If several pads have it.
    #[doc(hidden)]
    pub fn pad_of(&self, signal: &str) -> Option<&str> {
        let mut pads = self.additional_functions.iter().filter(|(name, _)| name == signal);
        let pad = pads.next().map(|(_, pad)| pad.as_str());
        assert!(pads.next().is_none(), "several pads carry {signal}");
        pad
    }

    /// The pads on the pin that carries `pad`, `pad` among them.
    #[doc(hidden)]
    pub fn bonded<'a>(&'a self, pad: &'a str) -> impl Iterator<Item = &'a str> {
        let group = self.bonds.iter().find(|group| group.iter().any(|other| other == pad));
        let others = group.into_iter().flatten().map(String::as_str);
        std::iter::once(pad).chain(others.filter(move |&other| other != pad))
    }

    /// Whether `pad` is in the RTC domain, as [`Family::rtc_domain_output`]
    /// gives it.
    #[doc(hidden)]
    pub fn in_rtc_domain(&self, pad: &str) -> bool {
        let kind = self.outputs.pads.get(pad).map(String::as_str);
        kind.is_some_and(|kind| self.family.rtc_domain_output == Some(kind))
    }
}

/// A chip's core, which decides the type of the chip that is built: an
/// [`Mcu`] around the ARMv6-M core, a [`v7m::Mcu`] around the ARMv7-M one or a
/// [`v8m::Mcu`] around the ARMv8-M one. A crate with a family that has another
/// core builds its chips itself, with [`Config::with_core`].
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub enum CoreConfig {
    #[cfg(feature = "armv6m")]
    Armv6m(microsim_arm::Config),
    #[cfg(feature = "armv7m")]
    Armv7m(v7m::Config),
    #[cfg(feature = "armv8m")]
    Armv8m(v8m::Config),
    /// WCH's, for `microsim-ch32`.
    QingkeV2a,
}

impl CoreConfig {
    /// Why a chip with this core is not built around another.
    fn other(self) -> &'static str {
        match self {
            #[cfg(feature = "armv6m")]
            CoreConfig::Armv6m(_) => "its core is ARMv6-M: build it as an Mcu",
            #[cfg(feature = "armv7m")]
            CoreConfig::Armv7m(_) => "its core is ARMv7-M: build it as a v7m::Mcu",
            #[cfg(feature = "armv8m")]
            CoreConfig::Armv8m(_) => "its core is ARMv8-M: build it as a v8m::Mcu",
            CoreConfig::QingkeV2a => "its core is a QingKe V2A: build it with microsim-ch32",
        }
    }
}

/// An RCC clock enable bit.
#[doc(hidden)]
#[derive(Clone, Debug)]
pub struct GateDescription {
    /// The offset of the enable register in RCC.
    pub register: u32,
    pub bit: u8,
    /// The peripheral it clocks.
    pub peripheral: String,
    /// Whether the clock is on after reset.
    pub reset: bool,
}

/// A peripheral signal that a pin can carry, from the datasheet's
/// alternate-function tables.
#[doc(hidden)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Route {
    /// Such as `"PA2"`.
    pub pin: String,
    /// The alternate function number that selects it, 0 to 15.
    pub af: u8,
    /// Such as `"USART2_TX"`.
    pub signal: String,
    pub direction: Direction,
}

#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// From the peripheral to the pin.
    Out,
    /// From the pin to the peripheral.
    In,
    /// Both ways at once, as an open-drain bus line such as I²C's SDA: the
    /// peripheral drives its signal, and reads the pin back through a
    /// signal of its own, named by [`input_signal`].
    Both,
    /// From something on the chip without a model, such as the core's
    /// EVENTOUT, to the pin: the port drives the pin to a level nobody knows.
    Unmodelled,
}

/// The signals of no peripheral with registers that drive a pin, each with
/// the kind of peripheral whose model drives it.
///
/// The IRTIM's IR_OUT is SYSCFG's, which holds its settings (see
/// [`syscfg`]).
const MODELLED_OUTPUTS: &[(&str, &str)] = &[("IR_OUT", "syscfg")];

/// The signals of no peripheral with registers that drive a pin, but have
/// no model: the core's EVENTOUT and the LSE's OSC32_EN, and the IRTIM's IR_OUT
/// on a chip without the model that drives it. CSLEEP, CDSTOP and SRDSTOP tell
/// of the U5's low-power modes.
///
/// A pin that selects one is driven to an unknown level, so that what
/// reads it learns as much, rather than a fault: firmware that sets MODER
/// before AFRL/AFRH selects such a function on its way to another, as AF0
/// is OSC32_EN on PC15 and EVENTOUT on PD0.
const UNMODELLED_OUTPUTS: &[&str] =
    &["CDSTOP", "CSLEEP", "EVENTOUT", "IR_OUT", "OSC32_EN", "SRDSTOP"];

/// The name of the signal through which a peripheral reads back a pin it
/// drives through `signal`, a signal that goes [`Direction::Both`] ways.
#[doc(hidden)]
pub fn input_signal(signal: &str) -> String {
    format!("{signal}_IN")
}

/// The place of the peripheral `name` among those of its kind, from 0: the
/// number at its end less one.
///
/// # Panics
///
/// If it has none.
#[cfg(feature = "stm32u5")]
pub(crate) fn instance_index(name: &str) -> usize {
    let number = name.chars().next_back().and_then(|last| last.to_digit(10));
    number.and_then(|number| number.checked_sub(1)).expect("a name with a number") as usize
}

/// One peripheral of a chip.
#[doc(hidden)]
#[derive(Clone, Debug)]
pub struct PeripheralDescription {
    pub name: String,
    /// The name of its kind in the family's description, such as `"usart"`.
    pub kind: String,
    /// Which of its kind's variants it is, such as `"basic"`.
    pub variant: Option<String>,
    pub base: u32,
    /// The bytes from `base` that its block spans, or for a peripheral whose
    /// description gives no block, its registers.
    pub size: u32,
    /// The addresses it answers at, first and last: its block, or for a
    /// peripheral whose description gives none, each run of its registers.
    pub blocks: Vec<(u32, u32)>,
    /// Its interrupt numbers in the NVIC, in the order its kind names them.
    ///
    /// A model is given them from the first of the chip's lines that its
    /// peripheral requests, which is 0 unless it requests one past IRQ63.
    pub interrupts: Vec<u32>,
    /// The names of its interrupts, in the same order.
    pub interrupt_names: Vec<String>,
    /// The bit of its first source of each interrupt in SYSCFG_ITLINEx, in
    /// the same order: 0 but on a line that several peripherals share.
    pub interrupt_sources: Vec<u32>,
    /// In the order of their addresses.
    pub registers: Vec<Register>,
}

impl PeripheralDescription {
    /// The register named `name`, such as `"MODER"`.
    pub fn register(&self, name: &str) -> Option<&Register> {
        self.registers.iter().find(|register| register.name == name)
    }
}

/// A family of chips, whose kinds of peripheral share their models.
///
/// It says what the crate's shared code has to know of a series. The
/// STM32's are here. Another crate, for chips that share some of the
/// STM32's peripherals, defines its own, with models of its own beside
/// those of this crate that fit.
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct Family {
    /// Its name, such as `"STM32C0"`. Families of one name are equal.
    pub name: &'static str,
    /// The model for a kind of peripheral, if there is one.
    pub model: fn(&str) -> Option<Model>,
    /// The HCLK frequencies that the flash's wait states allow.
    pub flash_limits: FlashLimits,
    /// The signals of the pins that an LSE crystal goes on, in and out.
    pub lse_signals: [&'static str; 2],
    /// The signals of the pins that an HSE crystal goes on, in and out: the
    /// first pair that the part's package has.
    pub hse_signals: &'static [[&'static str; 2]],
    /// The option that selects the independent watchdog's mode, 0 for the
    /// hardware watchdog, which runs from reset.
    pub watchdog_option: &'static str,
    /// The other options whose effect only this family's models have.
    pub modelled_options: &'static [&'static str],
    /// The HSI: see [`hsi`].
    pub hsi: hsi::Symbols,
    /// The symbol of the frequency that the MSI has after reset, for a family
    /// whose chips start from the MSI. The others start from the HSI.
    pub msi: Option<&'static str>,
    /// The symbol of the LSI's start-up time, as the datasheets write it.
    pub lsi_start_up: &'static str,
    /// The option that says what the pad which carries NRST is.
    pub nrst_option: &'static str,
    /// What a value of [`Family::nrst_option`] makes of the pin that carries
    /// NRST, or why the value is refused.
    pub nrst_mode: fn(u32) -> Result<reset::NrstMode, String>,
    /// The symbol of the shortest pulse on NRST that is not filtered, as the
    /// datasheets write it, if they give one. Without it, no pulse is too
    /// short.
    pub nrst_pulse: Option<&'static str>,
    /// What the reset logic has of its own.
    pub reset: reset::Traits,
    /// The bits of SYSCFG that put a GPIO on the pin of another.
    pub remaps: &'static [syscfg::Remap],
    /// The signals that make the outputs of some pads stronger.
    pub strengths: &'static [strength::Strength],
    /// Whether Stop mode stops the clock of a kind of peripheral, for a
    /// family whose models see to deep sleep: see [`pwr`]. Without it, deep
    /// sleep is a fault.
    pub stops: Option<fn(&str) -> bool>,
    /// Whether the model of a kind of peripheral stands still without its
    /// clock, so that its gate is a clock domain: see [`gate`].
    pub freezes: fn(&str) -> bool,
    /// LSCO has its pin whatever the port's setup of it, and the port's input
    /// data register reads the pin. Without it, a setup that drives or pulls
    /// the pin is refused, and the pin reads as 0.
    pub lsco_over_port: bool,
    /// The kind of output, in the chip's description, of the pads in the RTC
    /// domain, which the power switch supplies, if the family's models tell
    /// them from the others: see [`Description::in_rtc_domain`].
    pub rtc_domain_output: Option<&'static str>,
    /// The words that production programs into each chip, by address, as on a
    /// typical chip: see [`factory`].
    pub factory: &'static [(u32, u32)],
    /// The words that follow from the part or from the chip's own parameters,
    /// given its voltages by their symbols: see [`Context::voltages`]. They go
    /// before those of [`Family::factory`].
    pub calibration: Calibration,
    /// The unique ID of each chip, if the family has one: see [`signature`].
    pub unique_id: Option<UniqueId>,
    /// The other memories of its chips: see [`memory_map`].
    pub memory_map: MemoryMap,
    /// Adds what the chips have between the core and some of their memories,
    /// such as an ECC, and memories that need a model.
    pub memories_add: fn(&Description, &mut Context),
    /// Why option bytes of a chip are refused, besides those whose effect has
    /// no model.
    pub options_check: fn(&Description, &[u32]) -> Result<(), String>,
    /// Whether its models have the chip's temperature sensor, which measures
    /// [`Context::temperature`].
    pub temperature_sensor: bool,
}

/// A chip's checked parameters that are voltages, by their symbols.
#[doc(hidden)]
pub type Voltages = BTreeMap<String, Voltage>;

/// A chip's checked parameters that are times, by their symbols.
#[doc(hidden)]
pub type Times = BTreeMap<String, Time>;

/// A chip's checked parameters that are frequencies, by their symbols.
#[doc(hidden)]
pub type Frequencies = BTreeMap<String, Frequency>;

/// A chip's checked parameters that are ratios, by their symbols.
#[doc(hidden)]
pub type Ratios = BTreeMap<String, Ratio>;

/// Gives factory words of a chip, by address, from its parameters.
#[doc(hidden)]
pub type Calibration = fn(&Description, &Voltages) -> Vec<(u32, u32)>;

impl PartialEq for Family {
    fn eq(&self, other: &Family) -> bool {
        self.name == other.name
    }
}

impl Eq for Family {}

/// Why a description cannot be built into a chip.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

impl From<microsim_desc::Error> for Error {
    fn from(error: microsim_desc::Error) -> Error {
        Error { message: error.to_string() }
    }
}

fn error<T>(message: impl Into<String>) -> Result<T, Error> {
    Err(Error { message: message.into() })
}

/// The parameter `symbol` as `chip`'s description gives it, which has to be
/// checked, and a time.
fn time(chip: &Chip, symbol: &str) -> Result<Limits<Time>, Error> {
    let parameter = chip.parameter(symbol).filter(|parameter| parameter.checked);
    match parameter.and_then(Parameter::time) {
        Some(limits) => Ok(limits),
        None => error(format!("{} needs a checked parameter {symbol}, a time", chip.name)),
    }
}

/// The parameter `symbol` as `chip`'s description gives it, which has to be
/// checked, and a frequency.
fn frequency(chip: &Chip, symbol: &str) -> Result<Limits<Frequency>, Error> {
    let parameter = chip.parameter(symbol).filter(|parameter| parameter.checked);
    match parameter.and_then(Parameter::frequency) {
        Some(limits) => Ok(limits),
        None => error(format!("{} needs a checked parameter {symbol}, a frequency", chip.name)),
    }
}

/// The revision of `chip` that its description is of, or the first if the
/// description does not have DBG_IDCODE's value: see [`Description::revision`].
fn described_revision(chip: &Chip) -> Result<Option<Revision>, Error> {
    if chip.revisions.is_empty() {
        return Ok(None);
    }
    let dbg = chip.peripherals.iter().find(|peripheral| peripheral.kind.starts_with("dbg"));
    let idcode =
        dbg.and_then(|dbg| dbg.registers.iter().find(|register| register.name == "IDCODE"));
    if idcode.is_some_and(|register| register.reset.defined == 0) {
        return Ok(chip.revisions.first().cloned());
    }
    let number = idcode.map(|register| register.reset.value >> dbg::REV_ID);
    match chip.revisions.iter().find(|revision| Some(revision.number) == number) {
        Some(revision) => Ok(Some(revision.clone())),
        None => {
            error(format!("{}'s DBG_IDCODE has the REV_ID of none of its revisions", chip.name))
        }
    }
}

/// The GPIOs of `chip`, by port letter: see [`Description::ports`].
fn ports(chip: &Chip) -> BTreeMap<char, u32> {
    let mut ports = BTreeMap::new();
    for bit in chip.pads.iter().filter_map(|pad| pad.port.as_ref()) {
        if let Some(letter) = bit.peripheral.chars().last() {
            *ports.entry(letter).or_default() |= 1 << bit.bit;
        }
    }
    ports
}

/// The interrupts of `description` that `model` requests.
fn raised(description: &PeripheralDescription, model: &Model) -> impl Iterator<Item = u32> {
    let interrupts = description.interrupts.iter().zip(&description.interrupt_names);
    let unraised = model.unraised;
    interrupts.filter(move |(_, name)| !unraised.contains(&&***name)).map(|(&irq, _)| irq)
}

/// The chip's line from which the model of `description` numbers its
/// interrupts: 0 if those it requests are below IRQ64, and otherwise the
/// lowest of all its interrupts, as a peripheral requests 64 lines at most.
fn first_line(description: &PeripheralDescription, model: &Model) -> u32 {
    match raised(description, model).any(|irq| irq >= 64) {
        true => description.interrupts.iter().copied().min().unwrap_or(0),
        false => 0,
    }
}

/// Refuse a modelled peripheral whose interrupts that the model requests span
/// more than the 64 lines that a peripheral requests.
fn interrupts_check(description: &PeripheralDescription, model: &Model) -> Result<(), Error> {
    let first = first_line(description, model);
    match raised(description, model).find(|irq| irq - first >= 64) {
        Some(irq) => error(format!(
            "{}'s interrupts span IRQ{first} to IRQ{irq}, more than the 64 lines that a \
             peripheral requests",
            description.name
        )),
        None => Ok(()),
    }
}

/// The wake-up pins of `chip`, on a package with the pads `pins`: see
/// [`Description::wake_up_pins`].
///
/// A package with a pin for PC13 has WKUP2 there, even if it has one for PA4
/// too: DS13867 rev 4 table 12 and DS12232 rev 5 table 12 give PA4 a row of
/// its own, with WKUP2, for the packages without a pin for PC13 alone. Where
/// PC13 and PA4 share a pin, either is right.
fn wake_up_pins(chip: &Chip, pins: &[String]) -> Result<BTreeMap<u32, Option<String>>, Error> {
    let mut wake_up_pins: BTreeMap<u32, Option<String>> = BTreeMap::new();
    for pad in &chip.pads {
        for function in pad.functions.iter().filter(|function| function.peripheral.is_none()) {
            let Some(number) = function.signal.strip_prefix("WKUP") else { continue };
            // One of the sources of an event: see [`wake_up_sources`].
            if number.contains('_') {
                continue;
            }
            let Ok(number @ 0..=7) = number.parse() else {
                return error(format!("{} is not a wake-up pin", function.signal));
            };
            if !pad.checked {
                return error(format!("pad {} is not checked", pad.name));
            }
            let carrier = wake_up_pins.entry(number).or_default();
            if !pins.contains(&pad.name) {
                continue;
            }
            let Some(other) = carrier else {
                *carrier = Some(pad.name.clone());
                continue;
            };
            match (other.as_str(), pad.name.as_str()) {
                ("PC13", _) => {}
                (_, "PC13") => *carrier = Some(pad.name.clone()),
                _ => return error(format!("several pins carry {}", function.signal)),
            }
        }
    }
    Ok(wake_up_pins)
}

/// The sources of the wake-up events of `chip`, on a package with the pads
/// `pins`, from the functions with names such as `WKUP2_1`: see
/// [`Description::wake_up_sources`].
fn wake_up_sources(
    chip: &Chip,
    pins: &[String],
) -> Result<BTreeMap<(u32, u32), Option<String>>, Error> {
    let mut sources = BTreeMap::new();
    for pad in &chip.pads {
        for function in pad.functions.iter().filter(|function| function.peripheral.is_none()) {
            let name = function.signal.strip_prefix("WKUP").and_then(|name| name.split_once('_'));
            let Some((number, source)) = name else { continue };
            let (Ok(number @ 1..=8), Ok(source @ 0..=2)) = (number.parse(), source.parse()) else {
                return error(format!("{} is not a wake-up source", function.signal));
            };
            if !pad.checked {
                return error(format!("pad {} is not checked", pad.name));
            }
            let carrier = pins.contains(&pad.name).then(|| pad.name.clone());
            if sources.insert((number, source), carrier).is_some() {
                return error(format!("several pads carry {}", function.signal));
            }
        }
    }
    Ok(sources)
}

/// The additional functions of the checked pads of `chip` among `pins`: see
/// [`Description::additional_functions`].
fn additional_functions(chip: &Chip, pins: &[String]) -> Vec<(String, String)> {
    let pads = chip.pads.iter().filter(|pad| pad.checked && pins.contains(&pad.name));
    let functions = pads.flat_map(|pad| pad.functions.iter().map(move |function| (function, pad)));
    let additional =
        functions.filter(|(function, _)| function.af.is_none() && function.peripheral.is_none());
    additional.map(|(function, pad)| (function.signal.clone(), pad.name.clone())).collect()
}

/// The blocks of registers of `peripheral` at `base`, each with its first and
/// last address.
///
/// A peripheral that shares a block with others answers at each run of its
/// registers, which its model has to take: see [`Context::add`].
fn blocks(peripheral: &microsim_desc::Peripheral, base: u32) -> Vec<(u32, u32)> {
    match peripheral.size {
        Some(size) => vec![(base, base + (size - 1))],
        None => register_runs(&peripheral.registers),
    }
}

impl Description {
    /// The description of `part`, one of `chip`'s, in `family`.
    #[doc(hidden)]
    pub fn new(family: Family, chip: &Chip, part: &str) -> Result<Description, Error> {
        let pwr = chip.peripherals.iter().find(|peripheral| peripheral.name == "PWR");
        let stops = stops(family, pwr.map(|pwr| pwr.kind.as_str()));
        let Some(part) = chip.parts.iter().find(|candidate| candidate.name == part) else {
            return error(format!("{} has no part {part}", chip.name));
        };
        let memory = |name: &str| -> Result<(u32, u32), Error> {
            let Some(memory) = chip.memories.iter().find(|memory| memory.name == name) else {
                return error(format!("{} has no memory {name}", chip.name));
            };
            match part.memory.get(name).copied().or(memory.size) {
                Some(size) => Ok((memory.start, size)),
                None => error(format!("{} gives no size for its {name}", part.name)),
            }
        };
        let flash = memory("flash")?;
        let has = |name: &str| chip.memories.iter().any(|memory| memory.name == name);
        let (config, reset_hz) = core_config(chip, stops.is_some(), flash.0)?;
        let peripherals = peripherals(family, chip)?;
        let (pins, bonds) = pins(chip, &part.package)?;
        Ok(Description {
            name: part.name.clone(),
            family,
            core: config,
            reset_hz,
            flash,
            ram: memory("sram")?,
            ccm: has("ccm").then(|| memory("ccm")).transpose()?,
            sram2: has("sram2").then(|| memory("sram2")).transpose()?,
            sram3: has("sram3").then(|| memory("sram3")).transpose()?,
            sram4: has("sram4").then(|| memory("sram4")).transpose()?,
            sram5: has("sram5").then(|| memory("sram5")).transpose()?,
            backup_sram: has("bkpsram").then(|| memory("bkpsram")).transpose()?,
            gates: gates(family, chip, &peripherals)?,
            routes: routes(family, chip)?,
            nrst: nrst(family, chip, &pins)?,
            boot0: pad_with("BOOT0", chip, &pins)?,
            inputs: Inputs::new(chip)?,
            lse_pins: crystal_pins(&[family.lse_signals], chip, &pins)?,
            hse_pins: crystal_pins(family.hse_signals, chip, &pins)?,
            hse_input: clock_pin(family.hse_signals, chip, &pins)?,
            lsco: pad_with("LSCO", chip, &pins)?,
            tamper_inputs: tamper_inputs(chip, &pins)?,
            timestamp_input: pad_with("RTC_TS", chip, &pins)?,
            rtc_outputs: [
                match pad_with("RTC_OUT1", chip, &pins)? {
                    Some(pad) => Some(pad),
                    None => pad_with("RTC_OUT", chip, &pins)?,
                },
                pad_with("RTC_OUT2", chip, &pins)?,
            ],
            options: chip.fuses.iter().filter(|fuse| fuse.checked).cloned().collect(),
            temporization: time(chip, "tRSTTEMPO")?,
            nrst_pulse: family.nrst_pulse.map(|symbol| time(chip, symbol)).transpose()?,
            hsi_frequency: frequency(chip, family.hsi.frequency)?,
            hsi_start_up: time(chip, family.hsi.start_up)?,
            msi_frequency: family.msi.map(|symbol| frequency(chip, symbol)).transpose()?,
            lsi_frequency: frequency(chip, "fLSI")?,
            lsi_start_up: time(chip, family.lsi_start_up)?,
            chip: chip.name.clone(),
            revisions: chip.revisions.clone(),
            revision: described_revision(chip)?,
            parameters: chip.checked_parameters(),
            outputs: chip.checked_outputs().map_err(|message| Error { message })?,
            supplies: chip.supply_pins_of(part),
            ports: ports(chip),
            wake_up_pins: wake_up_pins(chip, &pins)?,
            wake_up_sources: wake_up_sources(chip, &pins)?,
            additional_functions: additional_functions(chip, &pins),
            package: part.package.clone(),
            pins,
            bonds,
            peripherals,
        })
    }

    /// Whether the chip has the option `name`, such as `"IRHEN"`.
    #[doc(hidden)]
    pub fn has_option(&self, name: &str) -> bool {
        self.options.iter().flat_map(|word| &word.fields).any(|field| field.name == name)
    }

    /// The value of the option `name` in `words`, each a word of the option
    /// bytes, if the chip has the option.
    pub(crate) fn option_in(&self, words: &[u32], name: &str) -> Option<u32> {
        self.options.iter().zip(words).find_map(|(word, value)| {
            let field = word.fields.iter().find(|field| field.name == name)?;
            Some((value & field.mask()) >> field.bit)
        })
    }

    /// The peripheral named `name`.
    #[doc(hidden)]
    pub fn peripheral(&self, name: &str) -> Option<&PeripheralDescription> {
        self.peripherals.iter().find(|peripheral| peripheral.name == name)
    }
}

/// The family's [`Family::stops`], if a chip has a PWR and `pwr`, its kind, has
/// a model, which says what deep sleep does.
fn stops(family: Family, pwr: Option<&str>) -> Option<fn(&str) -> bool> {
    family.stops.filter(|_| pwr.is_some_and(|kind| model(family, kind).is_some()))
}

/// The config of `chip`'s core, and the core's clock after reset.
///
/// With `deep_sleep` the core leaves deep sleep to the chip's peripherals. An
/// ARMv8-M core has its vector table at the start of the flash, `flash`, after
/// reset: the U5's is at the address in the option NSBOOTADD0, which is that as
/// shipped (RM0456 rev 7 table 25), and a config refuses another.
#[cfg_attr(
    not(feature = "armv8m"),
    expect(unused_variables, reason = "only an ARMv8-M core has its vector table there")
)]
fn core_config(chip: &Chip, deep_sleep: bool, flash: u32) -> Result<(CoreConfig, u64), Error> {
    let config = match &chip.core {
        #[cfg(feature = "armv6m")]
        Core::Arm(core) => (
            CoreConfig::Armv6m(microsim_arm::Config {
                multiply_cycles: core.multiply_cycles,
                io_port: core.io_port,
                wait_states: None,
                wake_cycles: 0,
                irq_count: core.interrupts,
                priority_bits: core.priority_bits,
                vtor: core.vtor,
                cpuid: core.cpuid,
                systick_divider: core.systick.map(|systick| systick.divider),
                systick_calib: core.systick.map_or(0, |systick| systick.calibration),
                stop_on_hard_fault: false,
                deep_sleep,
                sleeps_alike: false,
            }),
            core.reset_hz,
        ),
        #[cfg(feature = "armv7m")]
        Core::Armv7m(core) => (
            CoreConfig::Armv7m(v7m::Config {
                irq_count: core.interrupts,
                priority_bits: core.priority_bits,
                cpuid: core.cpuid,
                systick_divider: core.systick.map(|systick| systick.divider),
                systick_calib: core.systick.map_or(0, |systick| systick.calibration),
                // "The DWT unit consists of four comparators", with trace
                // (RM0316 rev 10 section 33.13 and RM0383 rev 4 section 23.13).
                dwt_ctrl: Some(0x4000_0000),
                dsp: core.dsp,
                fpu: core.fpu,
                mpu: core.mpu,
                bit_band: core.bit_band,
                stop_on_hard_fault: false,
                deep_sleep,
                hears_sleep: false,
            }),
            core.reset_hz,
        ),
        #[cfg(feature = "armv8m")]
        Core::Armv8m(core) if core.interrupts > MAX_IRQS => {
            return error(format!(
                "{}'s core has {} interrupts, but its model takes up to {MAX_IRQS}",
                chip.name, core.interrupts
            ));
        }
        #[cfg(feature = "armv8m")]
        Core::Armv8m(core) => (
            CoreConfig::Armv8m(v8m::Config {
                irq_count: core.interrupts,
                cpuid: core.cpuid,
                priority_bits: core.priority_bits,
                init_vtor: flash,
                systick_divider: core.systick.map(|systick| systick.divider),
                systick_calib: core.systick.map_or(0, |systick| systick.calibration),
                // Four comparators, with trace (RM0456 rev 7 section 75.6).
                dwt_ctrl: Some(0x4000_0000),
                dsp: core.dsp,
                fpu: core.fpu,
                mpu_regions: core.mpu_regions,
                security: v8m::Security::Absent,
                coprocessors: Vec::new,
                global_monitor: None,
                stop_on_hard_fault: false,
                deep_sleep,
                hears_sleep: false,
            }),
            core.reset_hz,
        ),
        Core::QingkeV2a(core) => (CoreConfig::QingkeV2a, core.reset_hz),
        _ => return error(format!("{}'s core is not one that these models work with", chip.name)),
    };
    Ok(config)
}

/// Check that `description` gives each of a model's `registers` at the same
/// offset, and with a reset value that agrees with the model's. An `optional`
/// register that the description does not give is left out.
fn check(
    description: &PeripheralDescription,
    registers: &[ModelledRegister],
    optional: bool,
) -> Result<(), Error> {
    let peripheral = &description.name;
    for modelled in registers {
        let name = modelled.name;
        let Some(register) = description.register(name) else {
            if optional {
                continue;
            }
            return error(format!("{peripheral} has no {name}, which its model implements"));
        };
        let offset = register.address - description.base;
        if offset != modelled.offset {
            return error(format!(
                "{peripheral}.{name} is at offset {offset:#x}, but its model has it at {:#x}",
                modelled.offset
            ));
        }
        let reset = register.reset;
        if let Some(value) = modelled.reset
            && (value ^ reset.value) & reset.defined != 0
        {
            return error(format!(
                "{peripheral}.{name} resets to {:#010x}, but its model to {value:#010x}",
                reset.value
            ));
        }
    }
    Ok(())
}

/// The clock enable bits of `chip`'s peripherals, which are all in RCC.
fn gates(
    family: Family,
    chip: &Chip,
    peripherals: &[PeripheralDescription],
) -> Result<Vec<GateDescription>, Error> {
    let mut gates = Vec::new();
    for peripheral in &chip.peripherals {
        let Some(gate) = &peripheral.gate else { continue };
        let rcc = peripherals.iter().find(|rcc| rcc.name == gate.peripheral);
        let register = rcc.and_then(|rcc| Some((rcc, rcc.register(&gate.register)?)));
        let (Some((rcc, register)), "RCC", true) =
            (register, gate.peripheral.as_str(), gate.on_when_set)
        else {
            return error(format!(
                "{}'s clock is gated other than by a bit of RCC that enables it",
                peripheral.name
            ));
        };
        gates.push(GateDescription {
            register: register.address - rcc.base,
            bit: gate.bit.try_into().expect("the format checks that a bit is in its register"),
            peripheral: peripheral.name.clone(),
            reset: gate.on_at_reset,
        });
    }
    // A model's enable registers have only the gates' bits, so the
    // description's reset values have to be those of the gates. Without a
    // model, only the gates' bits have to be: others may be set, as the F3's
    // SRAMEN is. So it is for a register that the model lists, as the PY32's
    // does AHBENR, whose reset value `check` compares.
    if let Some(rcc) = peripherals.iter().find(|rcc| rcc.name == "RCC") {
        let model = model(family, &rcc.kind);
        for register in &rcc.registers {
            let offset = register.address - rcc.base;
            let ours: Vec<_> = gates.iter().filter(|gate| gate.register == offset).collect();
            if ours.is_empty() {
                continue;
            }
            let bits = |gates: &mut dyn Iterator<Item = &&GateDescription>| {
                gates.fold(0u32, |bits, gate| bits | 1 << gate.bit)
            };
            let value = bits(&mut ours.iter().filter(|gate| gate.reset));
            let all = bits(&mut ours.iter());
            let reset = register.reset;
            let gates_only = model.is_some_and(|model| {
                model.registers.iter().all(|modelled| modelled.name != register.name)
            });
            let compared = if gates_only { reset.defined } else { reset.defined & all };
            if (value ^ reset.value) & compared != 0 {
                return error(format!(
                    "RCC.{} resets to {:#010x}, but its gates to {value:#010x}",
                    register.name, reset.value
                ));
            }
        }
    }
    Ok(gates)
}

/// The pads on the pins of `chip`'s package `name`, and the groups of them
/// that share a pin.
fn pins(chip: &Chip, name: &str) -> Result<(Vec<String>, Vec<Vec<String>>), Error> {
    let Some(package) = chip.packages.iter().find(|package| package.name == name) else {
        return error(format!("{} has no package {name}", chip.name));
    };
    let pins = package.pins.iter().flat_map(|(_, pads)| pads.iter().cloned()).collect();
    let bonds = package.pins.iter().filter(|(_, pads)| pads.len() > 1);
    Ok((pins, bonds.map(|(_, pads)| pads.clone()).collect()))
}

/// The pad among `pins` that carries NRST, if any.
///
/// The option bytes have to say what the pad of a port is, with
/// [`Family::nrst_option`]. A pad of its own is always the reset pin.
fn nrst(family: Family, chip: &Chip, pins: &[String]) -> Result<Option<String>, Error> {
    let option = family.nrst_option;
    let carries = |pad: &&microsim_desc::Pad| {
        let nrst = |function: &microsim_desc::Function| {
            function.peripheral.is_none() && function.signal == "NRST"
        };
        pins.contains(&pad.name) && pad.functions.iter().any(nrst)
    };
    let pads: Vec<_> = chip.pads.iter().filter(carries).collect();
    match pads[..] {
        [] => Ok(None),
        [pad] if !pad.checked => error(format!("pad {} is not checked", pad.name)),
        [pad] if pad.port.is_none() => Ok(Some(pad.name.clone())),
        [pad] => {
            let checked = chip.fuses.iter().filter(|fuse| fuse.checked);
            if !checked.flat_map(|fuse| &fuse.fields).any(|field| field.name == option) {
                return error(format!("NRST is on {}, but no checked option {option}", pad.name));
            }
            Ok(Some(pad.name.clone()))
        }
        _ => error("several pins carry NRST"),
    }
}

/// The pads among `pins` that carry a crystal's signals, in and out: those of
/// the first pair of `signals` for which both are.
///
/// A part with only one of them can have no crystal. The G071's 28-pin and
/// 32-pin parts have OSC_IN but no OSC_OUT (DS12232 rev 5 table 12), and one of
/// the PY32F030's 20-pin packages has OSC32_OUT but no OSC32_IN (PY32F030
/// Datasheet V1.8 table 3-4).
fn crystal_pins(
    signals: &[[&str; 2]],
    chip: &Chip,
    pins: &[String],
) -> Result<Option<[String; 2]>, Error> {
    for [input, output] in signals {
        let pads = [pad_with(input, chip, pins)?, pad_with(output, chip, pins)?];
        if let [Some(input), Some(output)] = pads {
            return Ok(Some([input, output]));
        }
    }
    Ok(None)
}

/// The pad among `pins`, those of the part, that takes the clock of a bypassed
/// oscillator: the first of the inputs of `signals` that one carries.
fn clock_pin(signals: &[[&str; 2]], chip: &Chip, pins: &[String]) -> Result<Option<String>, Error> {
    for [input, _] in signals {
        if let Some(pad) = pad_with(input, chip, pins)? {
            return Ok(Some(pad));
        }
    }
    Ok(None)
}

/// The pad among `pins`, those of the part, that carries `signal`.
fn pad_with(signal: &str, chip: &Chip, pins: &[String]) -> Result<Option<String>, Error> {
    let carries = |pad: &&microsim_desc::Pad| {
        let function = |function: &microsim_desc::Function| {
            function.peripheral.is_none() && function.signal == signal
        };
        pins.contains(&pad.name) && pad.functions.iter().any(function)
    };
    let pads: Vec<_> = chip.pads.iter().filter(carries).collect();
    match pads[..] {
        [] => Ok(None),
        [pad] if !pad.checked => error(format!("pad {} is not checked", pad.name)),
        [pad] => Ok(Some(pad.name.clone())),
        _ => error(format!("several pins carry {signal}")),
    }
}

/// The descriptions of `chip`'s peripherals, checked against their models.
fn peripherals(family: Family, chip: &Chip) -> Result<Vec<PeripheralDescription>, Error> {
    let mut peripherals = Vec::new();
    for peripheral in &chip.peripherals {
        let modelled = model(family, &peripheral.kind);
        let Some(base) = peripheral.base else {
            return error(format!("{} has no block of registers", peripheral.name));
        };
        let blocks = blocks(peripheral, base);
        let Some(&(_, last)) = blocks.last() else {
            return error(format!("{} has no registers", peripheral.name));
        };
        let description = PeripheralDescription {
            name: peripheral.name.clone(),
            kind: peripheral.kind.clone(),
            variant: peripheral.variant.clone(),
            base,
            size: last - base + 1,
            blocks,
            interrupts: peripheral.interrupts.iter().map(|irq| irq.number).collect(),
            interrupt_names: peripheral.interrupts.iter().map(|irq| irq.name.clone()).collect(),
            interrupt_sources: peripheral.interrupts.iter().map(|irq| irq.source).collect(),
            registers: peripheral.registers.clone(),
        };
        if let Some(model) = modelled {
            check(&description, model.registers, false)?;
            check(&description, model.optional, true)?;
            interrupts_check(&description, &model)?;
        }
        peripherals.push(description);
    }
    Ok(peripherals)
}

/// The pads of TAMP_IN1 to TAMP_IN8, or of the only one, TAMP_IN, or of an RTC
/// with the tamper inputs, RTC_TAMP1 to RTC_TAMP3: see
/// [`Description::tamper_inputs`].
fn tamper_inputs(chip: &Chip, pins: &[String]) -> Result<[Option<String>; tamp::MOST], Error> {
    let mut inputs = [const { None }; tamp::MOST];
    for (number, input) in (1..).zip(&mut inputs) {
        *input = match pad_with(&format!("TAMP_IN{number}"), chip, pins)? {
            Some(pad) => Some(pad),
            None => pad_with(&format!("RTC_TAMP{number}"), chip, pins)?,
        };
    }
    if inputs[0].is_none() {
        inputs[0] = pad_with("TAMP_IN", chip, pins)?;
    }
    Ok(inputs)
}

/// The signals `chip`'s pads can carry that a model uses.
fn routes(family: Family, chip: &Chip) -> Result<Vec<Route>, Error> {
    let mut routes = Vec::new();
    for pad in &chip.pads {
        for function in &pad.functions {
            if let (Some(af), None) = (function.af, &function.peripheral) {
                if let Some(direction) = chip_output(family, chip, &function.signal) {
                    let signal = function.signal.clone();
                    routes.push(Route { pin: pad.name.clone(), af, signal, direction });
                }
                continue;
            }
            let (Some(af), Some(name)) = (function.af, &function.peripheral) else { continue };
            let peripheral = chip.peripherals.iter().find(|peripheral| &peripheral.name == name);
            let model = peripheral.and_then(|peripheral| model(family, &peripheral.kind));
            let used = model.and_then(|model| {
                model.signals.iter().find(|(signal, _)| *signal == function.signal)
            });
            let Some(&(_, direction)) = used else { continue };
            let described = match function.direction {
                Some(microsim_desc::Direction::In) => Some(Direction::In),
                Some(microsim_desc::Direction::Out) => Some(Direction::Out),
                // A signal that goes both ways is routed the way the model
                // uses it.
                _ => None,
            };
            if let Some(described) = described.filter(|&described| described != direction) {
                let what = |direction| match direction {
                    Direction::In => "an input",
                    Direction::Out => "an output",
                    Direction::Both => "both ways",
                    Direction::Unmodelled => "an output without a model",
                };
                return error(format!(
                    "{name}.{} is {} in the description and {} in its model",
                    function.signal,
                    what(described),
                    what(direction)
                ));
            }
            let signal = format!("{name}_{}", function.signal);
            routes.push(Route { pin: pad.name.clone(), af, signal, direction });
        }
    }
    Ok(routes)
}

/// How a pin carries `signal`, of no peripheral with registers, if it does:
/// out, if a model of `chip` drives it, else as an output without a model.
fn chip_output(family: Family, chip: &Chip, signal: &str) -> Option<Direction> {
    let modelled = |kind: &str| {
        let present = chip.peripherals.iter().any(|peripheral| peripheral.kind == kind);
        present && model(family, kind).is_some()
    };
    if MODELLED_OUTPUTS.iter().any(|&(output, kind)| output == signal && modelled(kind)) {
        Some(Direction::Out)
    } else if UNMODELLED_OUTPUTS.contains(&signal) {
        Some(Direction::Unmodelled)
    } else {
        None
    }
}

/// What a model's constructor gets: the simulation, for nets, the chip
/// being built, what its peripherals will share, and the nets of
/// peripheral signals.
#[doc(hidden)]
pub struct Context<'a, 'b> {
    pub sim: &'a mut sim::Builder<'b>,
    pub builder: &'a mut Layout,
    /// What the chip's peripherals will share, as after reset.
    pub shared: Shared,
    /// The chip's HSI.
    pub hsi: Hsi,
    gates: BTreeMap<String, Gate>,
    signals: BTreeMap<String, NetId>,
    /// The nets of the board that pins are on, by pin name, until a port
    /// takes them.
    board: BTreeMap<String, NetId>,
    /// The nets of the pins that ports have taken, by pin name.
    pins: BTreeMap<String, NetId>,
    /// The pads that share a pin: see [`Description::bonds`].
    bonds: Vec<Vec<String>>,
    /// The factory words, by address: see [`factory`].
    pub factory: Vec<(u32, u32)>,
    /// This chip's value of each checked parameter that is a voltage, by its
    /// symbol, such as `"VREFINT"`.
    pub voltages: Voltages,
    /// This chip's value of each checked parameter that is a time, by its
    /// symbol: see [`Context::time`].
    pub times: Times,
    /// This chip's value of each checked parameter that is a frequency, by its
    /// symbol: see [`Context::frequency`].
    pub frequencies: Frequencies,
    /// This chip's value of each checked parameter that is a ratio, by its
    /// symbol: see [`Context::ratio`].
    pub ratios: Ratios,
    /// What this chip's pads pull through.
    pub pad_drivers: PadDrivers,
    /// The temperature of the chip's die in °C, if it is given: see
    /// [`Config::temperature`].
    pub temperature: Option<Measured<f64>>,
    /// The net of VBAT, on a chip with a pin for it.
    pub vbat: Option<NetId>,
    /// The net of VDDA, on a chip whose description has a pin for it, if the
    /// board has rails.
    pub vdda: Option<NetId>,
    /// The board's net on the pin VREF+: see [`Context::reference`].
    vref: Option<NetId>,
    /// Each word of the option bytes, in the order of
    /// [`Description::options`].
    pub options: Vec<u32>,
    /// What the system memory holds, if the chip is given it.
    pub system_memory: Option<Vec<u8>>,
    /// The chip's silicon revision, if its description lists any.
    pub revision: Option<Revision>,
    /// The peripherals with a clock of their own, and its frequency: see
    /// [`Context::own_clock`].
    own_clocks: Vec<(String, u64)>,
    /// TrustZone is on: see [`trustzone`].
    #[cfg(feature = "stm32u5")]
    pub trustzone: bool,
    /// The signals that only other chips of the series have, such as COMP2's
    /// output: see [`Context::signal_of_chip`].
    pub absent: Vec<&'static str>,
}

impl<'a, 'b> Context<'a, 'b> {
    /// A context with the gates of `gates`, each in its reset state, and
    /// the clock tree of `family` as after reset, with HCLK at the
    /// builder's frequency, and the oscillators `hsi` and `lsi`.
    pub fn new(
        sim: &'a mut sim::Builder<'b>,
        builder: &'a mut Layout,
        family: Family,
        gates: &[GateDescription],
        (hsi, lsi): (Hsi, Lsi),
    ) -> Self {
        let mut shared = Shared::new(builder.rate(), family, lsi);
        let gates = gates
            .iter()
            .map(|gate| (gate.peripheral.clone(), shared.gates.add(gate.reset)))
            .collect();
        let (signals, board, pins) = (BTreeMap::new(), BTreeMap::new(), BTreeMap::new());
        Context {
            sim,
            builder,
            shared,
            hsi,
            gates,
            signals,
            board,
            pins,
            bonds: Vec::new(),
            factory: family.factory.to_vec(),
            voltages: BTreeMap::new(),
            times: BTreeMap::new(),
            frequencies: BTreeMap::new(),
            ratios: BTreeMap::new(),
            pad_drivers: PadDrivers::default(),
            temperature: None,
            vbat: None,
            vdda: None,
            vref: None,
            options: Vec::new(),
            system_memory: None,
            revision: None,
            own_clocks: Vec::new(),
            #[cfg(feature = "stm32u5")]
            trustzone: false,
            absent: Vec::new(),
        }
    }

    /// This chip's value of its checked parameter `symbol`, a time.
    ///
    /// # Panics
    ///
    /// If the chip's description lacks it.
    pub fn time(&self, symbol: &str) -> Time {
        match self.times.get(symbol) {
            Some(&time) => time,
            None => panic!("the description needs a checked parameter {symbol}, a time"),
        }
    }

    /// This chip's value of its checked parameter `symbol`, a frequency.
    ///
    /// # Panics
    ///
    /// If the chip's description lacks it.
    pub fn frequency(&self, symbol: &str) -> Frequency {
        match self.frequencies.get(symbol) {
            Some(&frequency) => frequency,
            None => panic!("the description needs a checked parameter {symbol}, a frequency"),
        }
    }

    /// This chip's value of its checked parameter `symbol`, a ratio.
    ///
    /// # Panics
    ///
    /// If the chip's description lacks it.
    pub fn ratio(&self, symbol: &str) -> Ratio {
        match self.ratios.get(symbol) {
            Some(&ratio) => ratio,
            None => panic!("the description needs a checked parameter {symbol}, a ratio"),
        }
    }

    /// Whether the chip is of one of the silicon revisions `names`, such as
    /// `["B", "Y"]`.
    pub fn is_revision(&self, names: &[&str]) -> bool {
        self.revision.as_ref().is_some_and(|revision| names.contains(&&revision.name[..]))
    }

    /// Add `peripheral`, the model of `description`, at each of its blocks.
    pub fn add(
        &mut self,
        description: &PeripheralDescription,
        peripheral: impl Peripheral,
    ) -> PeripheralId {
        let [(first, last), others @ ..] = &description.blocks[..] else {
            unreachable!("a description has a block");
        };
        let id = self.builder.peripheral(&description.name, *first, *last, peripheral);
        for &(first, last) in others {
            self.builder.claim(id, first, last);
        }
        id
    }

    /// Show the memory `name`, which starts at `base`, at its secure alias too
    /// while TrustZone is on.
    #[cfg(feature = "stm32u5")]
    pub fn secure_alias(&mut self, name: &str, base: u32) {
        if let Some(alias) = trustzone::alias(base).filter(|_| self.trustzone) {
            self.builder.alias(alias, name);
        }
    }

    /// Give the peripheral `id` the addresses `first..=last` too, and those of
    /// their secure alias while TrustZone is on.
    #[cfg(feature = "stm32u5")]
    pub fn claim(&mut self, id: PeripheralId, first: u32, last: u32) {
        self.builder.claim(id, first, last);
        if let Some(alias) = trustzone::alias(first).filter(|_| self.trustzone) {
            self.builder.claim(id, alias, alias + (last - first));
        }
    }

    /// Have the peripheral `name`, which its model adds, count an oscillator of
    /// `hz` instead of the chip's clock. It is stopped until the peripheral
    /// starts it. Returns the place of its domain in [`Shared::own_clocks`].
    ///
    /// Neither the peripheral's gate nor Stop mode stops it.
    pub fn own_clock(&mut self, name: &str, hz: u64) -> usize {
        self.own_clocks.push((name.into(), hz));
        self.own_clocks.len() - 1
    }

    /// The clock gate of a peripheral. A peripheral without one is always
    /// clocked.
    pub fn gate(&self, name: &str) -> Gate {
        self.gates.get(name).copied().unwrap_or(Gate::ALWAYS_ON)
    }

    /// The net of a pin, such as `"PA5"`: the board's, if the wiring puts
    /// the pin on one, else a net of its own, made on first use. Pads that
    /// share a pin share its net.
    pub fn pin(&mut self, name: &str) -> NetId {
        if let Some(&net) = self.pins.get(name) {
            return net;
        }
        let group = self.bonds.iter().find(|group| group.iter().any(|pad| pad == name));
        let bonded = group.into_iter().flatten().find_map(|pad| self.pins.get(pad)).copied();
        let board = self.board.remove(name);
        let net = bonded.or(board).unwrap_or_else(|| self.sim.net_add(name));
        self.pins.insert(name.into(), net);
        net
    }

    /// The net of VREF+: that of VDDA on a package that has both on one pin,
    /// and otherwise the board's, or one of its own if the board has none.
    pub fn reference(&mut self, chip: &Description) -> Option<NetId> {
        let pin = chip.supplies.iter().find(|pin| REFERENCES.contains(&pin.name.as_str()));
        match pin {
            Some(pin) => Some(self.vref.unwrap_or_else(|| self.signal(&pin.name))),
            None => self.vdda,
        }
    }

    /// The reset pin, on `pad`, on whose net the pad's port may be already.
    fn nrst(&mut self, pad: &str, thresholds: &InputThresholds) -> Pin {
        let net = self.pin_of_part(pad);
        self.input(net, thresholds)
    }

    /// The net of `pad`, which the part has whether a port does or not.
    pub fn pin_of_part(&mut self, pad: &str) -> NetId {
        self.pins.get(pad).copied().unwrap_or_else(|| {
            let net = self.pin(pad);
            self.builder.pad(pad, net);
            net
        })
    }

    /// The pin on `net`, which the chip reads by `thresholds` against its own
    /// rails.
    pub fn input(&mut self, net: NetId, thresholds: &InputThresholds) -> Pin {
        assert!(!thresholds.is_empty(), "the description gives no input thresholds for a pin");
        let rails = self.sim.rails(self.sim.component()).expect("a chip is built on its rails");
        let now = self.sim.now();
        let input = self.sim.nets_mut().input_add(net, rails, thresholds.clone(), now);
        Pin { net, input }
    }

    /// The net of a peripheral signal, such as `"USART2_TX"`, between the
    /// peripheral and the GPIO ports that route it to pins. Made on first
    /// use, by whichever side comes first.
    pub fn signal(&mut self, name: &str) -> NetId {
        if let Some(&net) = self.signals.get(name) {
            return net;
        }
        let net = self.sim.net_add(name);
        self.signals.insert(name.into(), net);
        net
    }

    /// The same, if the chip has what drives the signal. Tables of sources are
    /// those of a whole series.
    pub fn signal_of_chip(&mut self, name: &str) -> Option<NetId> {
        (!self.absent.contains(&name)).then(|| self.signal(name))
    }

    /// The pins of a crystal oscillator of `chip` on the pads `pads`, if the
    /// part has them and a model of their ports has taken them.
    pub fn crystal_pins(
        &self,
        chip: &Description,
        pads: &Option<[String; 2]>,
        ground: Option<NetId>,
    ) -> Option<CrystalPins> {
        let [input, output] = pads.as_ref()?;
        let net = |pad: &String| self.pins.get(pad).copied();
        let nets = Pins { input: net(input)?, output: net(output)?, ground: ground? };
        let others = |pad| chip.bonded(pad).skip(1).filter_map(gpio);
        let bonded = others(input).chain(others(output)).collect();
        let pads = [gpio(input)?, gpio(output)?];
        Some(CrystalPins { nets, pads, bonded, chip: self.sim.component() })
    }

    /// The pin of `chip`'s clock output LSCO, if the part has it and a model of
    /// its port has taken it, with the signal [`mco::LSCO_PIN`] low.
    fn lsco_pin(&mut self, chip: &Description) -> Option<LscoPin> {
        let pad = chip.lsco.as_ref()?;
        let pin = self.clock_pin(chip, Some(pad))?;
        let driver = self.sim.driver_add(pin.net, self.pad_drivers.of(pad));
        let net = self.signal(mco::LSCO_PIN);
        let taken = self.sim.driver_add(net, Electrical::PLACEHOLDER);
        let now = self.sim.now();
        self.sim.nets_mut().drive(taken, Drive::Low, now);
        Some(LscoPin { pin, driver, taken, over_port: chip.family.lsco_over_port })
    }

    /// The pin of a bypassed oscillator of `chip` on `pad`, if the part has it
    /// and a model of its port has taken it.
    pub fn clock_pin(&self, chip: &Description, pad: Option<&String>) -> Option<ClockPin> {
        let pad = pad?;
        let bonded = chip.bonded(pad).skip(1).filter_map(gpio).collect();
        let net = self.pins.get(pad).copied()?;
        Some(ClockPin { net, pad: gpio(pad)?, bonded, chip: self.sim.component() })
    }
}

/// The GPIO on `pad`, such as `"PF2"`: its port's letter and its number.
fn gpio(pad: &str) -> Option<(char, usize)> {
    let mut name = pad.strip_prefix('P')?.chars();
    Some((name.next()?, name.as_str().parse().ok()?))
}

/// Adds one peripheral to the chip being built.
#[doc(hidden)]
pub type Constructor = fn(&PeripheralDescription, &Description, &mut Context);

/// The model of a kind of peripheral.
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct Model {
    pub add: Constructor,
    /// The registers the model implements. Accesses to others are faults.
    pub registers: &'static [ModelledRegister],
    /// The registers the model implements where a peripheral's description
    /// has them, as a variant of the kind may lack them. The model asks its
    /// description which it has.
    pub optional: &'static [ModelledRegister],
    /// The signals of the kind that the model drives or reads, each the way
    /// the model uses it. Ports route only these to pins.
    pub signals: &'static [(&'static str, Direction)],
    /// The interrupts of the kind, by name, that the model never requests. They
    /// are left out of the 64 lines that its peripheral requests.
    pub unraised: &'static [&'static str],
}

/// A register that a model implements, which a peripheral's description has
/// to give at the same offset.
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct ModelledRegister {
    pub name: &'static str,
    pub offset: u32,
    /// Its value after reset, which has to agree with the bits the
    /// description defines. None where the model takes it from the
    /// description, or from the pins.
    pub reset: Option<u32>,
}

/// The model for a kind of peripheral of `family`, if there is one.
#[doc(hidden)]
pub fn model(family: Family, kind: &str) -> Option<Model> {
    (family.model)(kind)
}

/// The model for a kind of peripheral that is the same on the C0 and the
/// G0, if there is one.
fn common_model(kind: &str) -> Option<Model> {
    use Direction::{Both, In, Out};
    let (add, registers, signals): (Constructor, _, &[_]) = match kind {
        "crc" => (crc::add, crc::REGISTERS, &[]),
        "dbg" => (dbg::add, dbg::REGISTERS, &[]),
        "flash" => (flash::add, flash::REGISTERS, &[]),
        "gpio" => (gpio::add, gpio::REGISTERS, &[]),
        // SMBA is SMBus's, which the model refuses.
        "i2c" => (i2c::add, i2c::REGISTERS, &[("SCL", Both), ("SDA", Both)]),
        "iwdg" => (iwdg::add, iwdg::REGISTERS, &[]),
        "spi" => return Some(spi::MODEL),
        "usart" => (
            usart::add,
            usart::REGISTERS,
            &[("TX", Out), ("RX", In), ("CTS", In), ("RTS_DE_CK", Out)],
        ),
        "wwdg" => (wwdg::add, wwdg::REGISTERS, &[]),
        _ => return None,
    };
    Some(Model { add, registers, signals, optional: &[], unraised: &[] })
}

/// What an STM32 chip is built from: the part, as its description gives
/// it.
///
/// [`Standalone::new`] and [`Mcu::builder`] take one, or the part's
/// description itself.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Description,
    revision: Option<Revision>,
    params: Params,
    skip_start_up: bool,
    /// Each word of the option bytes, in the order of the description's.
    options: Vec<u32>,
    /// The factory words that the test chose, by address: see [`factory`].
    factory: Vec<(u32, u32)>,
    /// The temperature of the chip's die, in °C.
    temperature: Option<Measured<f64>>,
    /// See [`Config::system_memory`].
    system_memory: Option<Vec<u8>>,
}

/// What the chips call the pin of the reference voltage: the PY32L090 has
/// VREFP.
const REFERENCES: [&str; 2] = ["VREF+", "VREFP"];

/// The options whose effect is modelled, besides the family's
/// [`Family::nrst_option`], [`Family::watchdog_option`] and
/// [`Family::modelled_options`].
///
/// The others have to be as shipped. NBOOT1 chooses between the boot areas
/// other than main flash (RM0490 rev 6 table 9), which are not modelled.
const MODELLED_OPTIONS: [&str; 2] = ["IRHEN", "NBOOT1"];

impl Config {
    /// The part `device`, as it comes out of reset, with its pins on nets
    /// of their own and its option bytes as shipped. Its parameters, such
    /// as tRSTTEMPO, are as the simulation chooses them.
    pub fn new(device: &'static Description) -> Self {
        let options = device.options.iter().map(|word| word.shipped).collect();
        let params = Params::default();
        let (factory, temperature) = (Vec::new(), None);
        let revision = device.revision.clone();
        Config {
            device,
            revision,
            params,
            skip_start_up: false,
            options,
            factory,
            temperature,
            system_memory: None,
        }
    }

    /// Build the chip as its silicon revision `name`, as the chip is marked,
    /// such as `"Y"`. DBG_IDCODE reads as that revision's, and the errata that
    /// not every revision has are those of that one. Refused if the
    /// description does not list it.
    ///
    /// Without it, the chip is of [`Description::revision`].
    pub fn revision(mut self, name: &str) -> Result<Self, SetupError> {
        let Description { chip, revisions, .. } = self.device;
        if revisions.is_empty() {
            let why = format!("the description of the {chip} lists no silicon revisions");
            return Err(SetupError::unsupported(Item::Revision, why));
        }
        let Some(revision) = revisions.iter().find(|revision| revision.name == name) else {
            let known = revisions.iter().map(|revision| &revision.name[..]);
            return Err(SetupError::unknown(chip, Item::Revision, name, known));
        };
        self.revision = Some(revision.clone());
        Ok(self)
    }

    /// Set the word that production programmed at `address`, such as an
    /// oscillator's calibration, which differs from chip to chip. Refused if
    /// the family has no such word.
    pub fn factory_word(mut self, address: u32, value: u32) -> Result<Self, SetupError> {
        let words = self.device.family.factory;
        if !words.iter().any(|&(at, _)| at == address) {
            let known = words.iter().map(|(at, _)| format!("{at:#x}"));
            let (item, name) = (Item::FactoryWord, format!("{address:#x}"));
            return Err(SetupError::unknown(&self.device.name, item, name, known));
        }
        self.factory.push((address, value));
        Ok(self)
    }

    /// Set the chip's unique ID to `id`, its bytes in the order of their
    /// addresses.
    ///
    /// Without it the chip has one that is the same in every run, but also in
    /// every chip of its family. Refused if the family has no unique ID, or one
    /// of another length.
    pub fn unique_id(mut self, id: &[u8]) -> Result<Self, SetupError> {
        let name = &self.device.name;
        let Some(place) = self.device.family.unique_id else {
            let why = format!("the {name} has no unique ID");
            return Err(SetupError::unsupported(Item::UniqueId, why));
        };
        let (bytes, given) = (place.default.len(), id.len());
        if given != bytes {
            let part = Some(name.clone());
            return Err(SetupError::Bytes { part, item: Item::UniqueId, bytes, given });
        }
        self.factory.extend(place.words(id));
        Ok(self)
    }

    /// What the system memory holds, for a family whose model takes it: see
    /// [`Context::system_memory`].
    #[doc(hidden)]
    pub fn system_memory(mut self, contents: Vec<u8>) -> Self {
        self.system_memory = Some(contents);
        self
    }

    /// The temperature of the chip's die in °C, which its temperature sensor
    /// measures.
    ///
    /// It is one value for the whole run, or a [`Quantity`](sim::Quantity) that
    /// changes. Without it, converting the sensor is a fault.
    pub fn temperature(mut self, celsius: impl Into<Measured<f64>>) -> Self {
        self.temperature = Some(celsius.into());
        self
    }

    /// Set the option `name`, such as `"NRST_MODE"`, to `value`, as a
    /// programmer sets the option bytes.
    ///
    /// The value is in the bits as the reference manual writes them.
    /// Building the chip refuses an option whose effect is not modelled
    /// unless it is as shipped.
    ///
    /// # Panics
    ///
    /// If the chip has no such option, or the value does not fit in it.
    /// [`Config::option_set`] returns an error instead.
    #[track_caller]
    pub fn option(mut self, name: &str, value: u32) -> Self {
        if let Err(why) = self.option_set(name, value) {
            panic!("{why}");
        }
        self
    }

    /// Set the option `name` to `value`, as [`Config::option`] does, or
    /// say why not: the chip has no such option, or the value does not fit
    /// in it.
    pub fn option_set(&mut self, name: &str, value: u32) -> Result<(), SetupError> {
        let device = self.device;
        let found = device.options.iter().enumerate().find_map(|(index, word)| {
            Some((index, word.fields.iter().find(|field| field.name == name)?))
        });
        let Some((index, field)) = found else {
            let fields = device.options.iter().flat_map(|word| &word.fields);
            let known = fields.map(|field| &field.name[..]);
            return Err(SetupError::unknown(&device.name, Item::Option, name, known));
        };
        let bits = field.width;
        if u64::from(value) >> bits != 0 {
            return Err(SetupError::Bits {
                item: Item::Option,
                name: name.to_owned(),
                bits,
                value,
            });
        }
        self.options[index] = self.options[index] & !field.mask() | value << field.bit;
        Ok(())
    }

    /// The value of the option `name`, such as `"NRST_MODE"`.
    #[track_caller]
    pub fn option_value(&self, name: &str) -> u32 {
        let (index, field) = self.field(name);
        (self.options[index] & field.mask()) >> field.bit
    }

    /// The word of the option bytes that has the option `name`, and the
    /// option.
    #[track_caller]
    fn field(&self, name: &str) -> (usize, &'static Field) {
        let device = self.device;
        let found = device.options.iter().enumerate().find_map(|(index, word)| {
            Some((index, word.fields.iter().find(|field| field.name == name)?))
        });
        found.unwrap_or_else(|| panic!("the {} has no option {name}", device.name))
    }

    /// What [`Family::nrst_option`] makes of the pin that carries NRST, or why
    /// the chip would not run as the options ask.
    fn nrst_mode(&self) -> Result<reset::NrstMode, String> {
        let device = self.device;
        let option = device.family.nrst_option;
        for (word, &value) in device.options.iter().zip(&self.options) {
            for field in &word.fields {
                let mask = field.mask();
                if MODELLED_OPTIONS.contains(&field.name.as_str())
                    || field.name == option
                    || field.name == device.family.watchdog_option
                    || device.family.modelled_options.contains(&field.name.as_str())
                    || (value ^ word.shipped) & mask == 0
                {
                    continue;
                }
                return Err(format!(
                    "option {} is {:#b}, not {:#b} as shipped, and what it does is not modelled",
                    field.name,
                    (value & mask) >> field.bit,
                    (word.shipped & mask) >> field.bit
                ));
            }
        }
        match device.nrst {
            Some(_) if device.has_option(option) => {
                (device.family.nrst_mode)(self.option_value(option))
            }
            // No pin, or one that is always the reset pin.
            _ => Ok(reset::NrstMode::Bidirectional),
        }
    }

    /// Run the first instruction at power-on, without the wait of tRSTTEMPO, as
    /// hardware never does: for tests that count cycles from power-on, and for
    /// comparisons with simulators that start at once.
    pub fn skip_start_up(mut self) -> Self {
        self.skip_start_up = true;
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as
    /// `"tRSTTEMPO"`, to one of the datasheet's values or to a value of its
    /// own within the datasheet's limits. See [`microsim_core::param`].
    pub fn param(self, symbol: &str, value: impl param::Parameter) -> Result<Self, SetupError> {
        self.param_set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`Config::param`] does, but to a value
    /// outside the datasheet's limits too, as of a chip out of its
    /// specification.
    pub fn param_force(
        self,
        symbol: &str,
        value: impl param::Parameter,
    ) -> Result<Self, SetupError> {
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
        value: &dyn param::Parameter,
        force: bool,
    ) -> Result<Self, SetupError> {
        let device = self.device;
        let Description { chip, parameters, pins, .. } = device;
        param_set(chip, parameters, pins, &mut self.params, symbol, value, force)?;
        Ok(self)
    }
}

impl From<&'static Description> for Config {
    fn from(device: &'static Description) -> Self {
        Config::new(device)
    }
}

#[cfg(feature = "armv6m")]
impl Describe for Config {
    fn supplies(&self) -> Vec<SupplyPin> {
        self.device.supplies.clone()
    }

    /// The chip, with the pins that `wiring` names, such as `PA5`, on the
    /// board's nets. Fails if the part's package has no such pin, or if its
    /// core is not ARMv6-M.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError> {
        let CoreConfig::Armv6m(core) = self.device.core else {
            return Err(self.other_core());
        };
        (*self).with_core(sim, wiring, core)
    }
}

#[cfg(feature = "armv7m")]
impl Describe<v7m::Config> for Config {
    fn supplies(&self) -> Vec<SupplyPin> {
        self.device.supplies.clone()
    }

    /// The chip, with the pins that `wiring` names, such as `PA5`, on the
    /// board's nets. Fails if the part's package has no such pin, or if its
    /// core is not ARMv7-M.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v7m::Config>, BuildError> {
        let CoreConfig::Armv7m(core) = self.device.core else {
            return Err(self.other_core());
        };
        (*self).with_core(sim, wiring, core)
    }
}

#[cfg(feature = "armv8m")]
impl Describe<v8m::Config> for Config {
    fn supplies(&self) -> Vec<SupplyPin> {
        self.device.supplies.clone()
    }

    /// The chip, with the pins that `wiring` names, such as `PA5`, on the
    /// board's nets. Fails if the part's package has no such pin, or if its
    /// core is not ARMv8-M.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v8m::Config>, BuildError> {
        let CoreConfig::Armv8m(core) = self.device.core else {
            return Err(self.other_core());
        };
        #[cfg(feature = "stm32u5")]
        let core = match trustzone::is_on(self.device, &self.options) {
            true => trustzone::core(core, self.options[flash::u5::SECBOOTADD0R]),
            false => core,
        };
        (*self).with_core(sim, wiring, core)
    }
}

impl Config {
    /// The error of building the chip around a core that is not its own.
    #[doc(hidden)]
    pub fn other_core(&self) -> BuildError {
        let why = self.device.core.other().into();
        BuildError::Config { chip: self.device.name.clone(), why }
    }

    /// Whether the option bytes have the watchdog run from reset, or why that
    /// is refused.
    ///
    /// RM0490 rev 6 section 4.7.6, IWDG_SW: "0: Hardware independent watchdog".
    fn hardware_watchdog(&self) -> Result<bool, String> {
        let Description { family, ref peripherals, .. } = *self.device;
        let option = family.watchdog_option;
        let is_selected = self.option_value(option) == 0;
        let is_modelled = peripherals.iter().any(|peripheral| {
            peripheral.kind.starts_with("iwdg") && model(family, &peripheral.kind).is_some()
        });
        if is_selected && !is_modelled {
            return Err(format!(
                "option {option} selects the hardware watchdog, which runs from reset, but the \
                 IWDG has no model"
            ));
        }
        Ok(is_selected)
    }

    /// The chip around a core configured as `core`, whichever core that is: for
    /// a crate whose family has a core that this one does not build.
    #[doc(hidden)]
    pub fn with_core<K>(
        self,
        sim: &mut sim::Builder,
        wiring: Wiring,
        core: K,
    ) -> Result<Builder<K>, BuildError> {
        let refused = |why| BuildError::Config { chip: self.device.name.clone(), why };
        let nrst_mode = self.nrst_mode().map_err(refused)?;
        (self.device.family.options_check)(self.device, &self.options).map_err(refused)?;
        let irhen = self.device.nrst.is_some()
            && self.device.has_option("IRHEN")
            && self.option_value("IRHEN") == 1;
        let hardware_watchdog = self.hardware_watchdog().map_err(refused)?;
        let Config {
            device,
            revision,
            params,
            skip_start_up,
            factory: chosen,
            temperature,
            options: words,
            system_memory,
        } = self;
        let component = sim.component();
        let time = |symbol: &str, limits: &Limits<Time>| {
            params
                .value(symbol, limits, sim, component)
                .map_err(|error| refused(format!("parameter {symbol}: {error}")))
        };
        let temporization = match skip_start_up {
            true => None,
            false => Some(time("tRSTTEMPO", &device.temporization)?),
        };
        let pulse = device.family.nrst_pulse.zip(device.nrst_pulse.as_ref());
        let shortest_pulse =
            pulse.map_or(Ok(Time::ZERO), |(symbol, limits)| time(symbol, limits))?;
        let values = Values::of(device, &params, sim, component).map_err(refused)?;
        let family = device.family;
        let other = values.other_resets(family.reset).map_err(refused)?;
        let reset_times = reset::Times { temporization, shortest_pulse, other };
        let calibration = (family.calibration)(device, &values.voltages);
        let unique_id = family.unique_id.map_or(Vec::new(), |id| id.words(id.default));
        let factory = factory::words(&[family.factory, &calibration, &unique_id, &chosen]);
        let hsi = Hsi::of(device, &params, sim, component).map_err(refused)?;
        let msi = msi(device, &params, sim, component).map_err(refused)?;
        let lsi = Lsi::of(device, &params, sim, component).map_err(refused)?;
        let pad_drivers = pad_drivers(device, &params, sim, component).map_err(refused)?;
        // A backup supply that the board gives no net is on the rails.
        let backup = device.supplies.iter().find(|pin| pin.kind == Supply::Backup);
        let vbat = backup.and_then(|supply| {
            let net = wiring.supplies.get(&supply.pin).copied();
            net.or(wiring.rails.map(|rails| rails.vcc))
        });
        let named = |name: &str| device.supplies.iter().find(|pin| pin.name == name);
        let on_board = |pin: &SupplyPin| wiring.supplies.get(&pin.pin).copied();
        // So is VDDA.
        let vdda =
            named("VDDA").and_then(|pin| on_board(pin).or(wiring.rails.map(|rails| rails.vcc)));
        let vref = REFERENCES.into_iter().find_map(named).and_then(on_board);
        let options = Options {
            nrst_mode,
            irhen,
            hardware_watchdog,
            hsi,
            msi,
            lsi,
            rails: wiring.rails,
            factory,
            values,
            pad_drivers,
            temperature,
            vbat,
            vdda,
            vref,
            words,
            revision,
            system_memory,
        };
        describe(sim, device, core, wiring.pads, reset_times, options)
    }
}

/// The MSI of `component`, a `device` with `params`, as it is after reset, if
/// the chip starts from it.
fn msi(
    device: &Description,
    params: &Params,
    sim: &sim::Sim,
    component: ComponentId,
) -> Result<Option<Rate>, String> {
    let Some((symbol, limits)) = device.family.msi.zip(device.msi_frequency.as_ref()) else {
        return Ok(None);
    };
    let frequency = params
        .value(symbol, limits, sim, component)
        .map_err(|error| format!("parameter {symbol}: {error}"))?;
    Ok(Some(Rate { hz: frequency.as_hz(), nominal_hz: device.reset_hz }))
}

/// What the pads of `component`, a `device` with `params`, pull and drive
/// through, and what the driver of NRST is like, whose pull-up is a parameter
/// of its own.
fn pad_drivers(
    device: &Description,
    params: &Params,
    sim: &sim::Sim,
    component: ComponentId,
) -> Result<(PadDrivers, Electricals), String> {
    let Description { parameters, outputs, pins, .. } = device;
    let pads: Vec<_> = pins.iter().cloned().chain(["NRST".to_owned()]).collect();
    let pad_drivers =
        PadDrivers::new(["RPU", "RPD"], &pads, outputs, parameters, params, sim, component)?;
    let nrst = pad_drivers.of("NRST");
    Ok((pad_drivers, nrst))
}

#[cfg(feature = "armv6m")]
impl Describe for &'static Description {
    fn supplies(&self) -> Vec<SupplyPin> {
        self.supplies.clone()
    }

    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError> {
        Box::new(Config::new(*self)).describe(sim, wiring)
    }
}

#[cfg(feature = "armv7m")]
impl Describe<v7m::Config> for &'static Description {
    fn supplies(&self) -> Vec<SupplyPin> {
        self.supplies.clone()
    }

    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v7m::Config>, BuildError> {
        Describe::<v7m::Config>::describe(Box::new(Config::new(*self)), sim, wiring)
    }
}

#[cfg(feature = "armv8m")]
impl Describe<v8m::Config> for &'static Description {
    fn supplies(&self) -> Vec<SupplyPin> {
        self.supplies.clone()
    }

    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<v8m::Config>, BuildError> {
        Describe::<v8m::Config>::describe(Box::new(Config::new(*self)), sim, wiring)
    }
}

/// The board's nets with each also under the other pads of its pin. Refused
/// if the board puts a pin's pads on different nets.
fn bond(
    chip: &Description,
    mut board: BTreeMap<String, NetId>,
) -> Result<BTreeMap<String, NetId>, BuildError> {
    for group in &chip.bonds {
        let named: Vec<_> = group.iter().filter_map(|pad| Some((pad, *board.get(pad)?))).collect();
        match named[..] {
            [] => {}
            [(_, net), ..] if named.iter().all(|&(_, other)| other == net) => {
                for pad in group {
                    board.insert(pad.clone(), net);
                }
            }
            [(first, _), (second, _), ..] => {
                return Err(BuildError::Config {
                    chip: chip.name.clone(),
                    why: format!("board nets on {first} and {second}, which share a pin"),
                });
            }
            [_] => unreachable!("one net is the same as itself"),
        }
    }
    Ok(board)
}

/// What a config chooses beyond the pins and the start-up time.
#[derive(Clone)]
struct Options {
    nrst_mode: reset::NrstMode,
    irhen: bool,
    /// IWDG_SW is 0: the watchdog runs from reset.
    hardware_watchdog: bool,
    hsi: Hsi,
    /// The MSI as it is after reset, on a chip that starts from it.
    msi: Option<Rate>,
    lsi: Lsi,
    /// The nets of the board's supply and ground.
    rails: Option<Rails>,
    factory: Vec<(u32, u32)>,
    values: Values,
    /// See [`Context::pad_drivers`], and what the driver of NRST is like.
    pad_drivers: (PadDrivers, Electricals),
    /// See [`Context::temperature`].
    temperature: Option<Measured<f64>>,
    /// See [`Context::vbat`].
    vbat: Option<NetId>,
    /// See [`Context::vdda`].
    vdda: Option<NetId>,
    /// The board's net on the pin VREF+.
    vref: Option<NetId>,
    /// See [`Context::options`].
    words: Vec<u32>,
    /// See [`Context::revision`].
    revision: Option<Revision>,
    /// See [`Context::system_memory`].
    system_memory: Option<Vec<u8>>,
}

/// A chip's value of each of its checked parameters, by its symbol: see
/// [`Context::voltages`], [`Context::times`], [`Context::frequencies`] and
/// [`Context::ratios`].
#[derive(Clone)]
struct Values {
    voltages: Voltages,
    times: Times,
    frequencies: Frequencies,
    ratios: Ratios,
}

impl Values {
    /// Those of `device`, the component `component` of `sim`, as `params`
    /// choose them, or why one is refused.
    fn of(
        device: &Description,
        params: &Params,
        sim: &sim::Sim,
        component: ComponentId,
    ) -> Result<Values, String> {
        let (mut voltages, mut times) = (Voltages::new(), Times::new());
        let (mut frequencies, mut ratios) = (Frequencies::new(), Ratios::new());
        for parameter in &device.parameters {
            let symbol = parameter.symbol.clone();
            if parameter.voltage().is_some() {
                voltages.insert(symbol, parameter.voltage_in(params, sim, component)?);
            } else if parameter.time().is_some() {
                times.insert(symbol, parameter.time_in(params, sim, component)?);
            } else if parameter.frequency().is_some() {
                frequencies.insert(symbol, parameter.frequency_in(params, sim, component)?);
            } else if parameter.ratio().is_some() {
                ratios.insert(symbol, parameter.ratio_in(params, sim, component)?);
            }
        }
        Ok(Values { voltages, times, frequencies, ratios })
    }

    /// [`reset::Times::other`] of a chip whose reset logic has `traits`.
    fn other_resets(&self, traits: reset::Traits) -> Result<Time, String> {
        let Some(symbol) = traits.other else { return Ok(Time::ZERO) };
        let time = self.times.get(symbol).copied();
        time.ok_or_else(|| format!("the description needs a checked parameter {symbol}, a time"))
    }
}

fn describe<K>(
    sim: &mut sim::Builder,
    chip: &Description,
    core: K,
    board: BTreeMap<String, NetId>,
    reset_times: reset::Times,
    options: Options,
) -> Result<Builder<K>, BuildError> {
    let Options {
        nrst_mode,
        irhen,
        hardware_watchdog,
        hsi,
        msi,
        lsi,
        rails,
        factory,
        values,
        pad_drivers: (pad_drivers, nrst_electricals),
        temperature,
        vbat,
        vdda,
        vref,
        words,
        revision,
        system_memory,
    } = options;
    let mut builder =
        Builder::new(&chip.name, core, msi.unwrap_or(hsi.rate).derived(chip.reset_hz));
    memories(chip, &mut builder);
    let board = bond(chip, board)?;
    let mut cx = Context::new(sim, &mut builder, chip.family, &chip.gates, (hsi, lsi));
    #[cfg(feature = "stm32u5")]
    if trustzone::is_on(chip, &words) {
        cx.trustzone = true;
        trustzone::memories_alias(chip, &mut cx);
    }
    cx.board = board;
    cx.bonds = chip.bonds.clone();
    factory::add(&factory, &mut cx);
    memory_map::add(&chip.family.memory_map, &mut cx);
    cx.factory = factory;
    (cx.voltages, cx.times) = (values.voltages, values.times);
    (cx.frequencies, cx.ratios) = (values.frequencies, values.ratios);
    cx.pad_drivers = pad_drivers;
    (cx.temperature, cx.vbat, cx.vdda, cx.vref) = (temperature, vbat, vdda, vref);
    (cx.options, cx.system_memory) = (words, system_memory);
    (chip.family.memories_add)(chip, &mut cx);
    cx.revision = revision;
    peripherals_add(chip, &mut cx);
    cx.shared.nrst = chip.nrst.as_deref().and_then(gpio);
    // A flash that knows of the others has set them already.
    let loaded = cx.shared.loaded;
    cx.shared.options_load(LoadedOptions { nrst_mode, hardware_watchdog, ..loaded });
    cx.shared.rails = rails;
    let ground = rails.map(|rails| rails.gnd);
    cx.shared.lse_pins = cx.crystal_pins(chip, &chip.lse_pins, ground);
    cx.shared.hse_pins = cx.crystal_pins(chip, &chip.hse_pins, ground);
    cx.shared.hse_input = cx.clock_pin(chip, chip.hse_input.as_ref());
    cx.shared.lsco = cx.lsco_pin(chip);
    let pwr = chip.peripheral("PWR").map(|pwr| pwr.kind.as_str());
    let clocked = Clocked::new(chip, stops(chip.family, pwr), &cx);
    // NRST is a pin whether or not a model of its port takes it.
    let nrst = chip.nrst.as_ref().map(|pad| (cx.nrst(pad, &chip.inputs.nrst), nrst_electricals));
    if let Some(pin) = cx.board.keys().next() {
        return Err(BuildError::NoSuchPad(NoSuchPad {
            chip: chip.name.clone(),
            pad: pin.clone(),
            pads: chip.pins.clone(),
        }));
    }
    let woken = cx.signal(reset::WOKEN);
    let mut shared = cx.shared;
    builder.shared_with(move |chip| {
        clocked.place(chip, &mut shared);
        shared
    });
    let traits = chip.family.reset;
    let from = reset::Sources { nrst, woken };
    reset::add(sim, &mut builder, traits, &from, nrst_mode, irhen, reset_times);
    Ok(builder)
}

/// Add the peripherals of `chip`, with their secure aliases while TrustZone is
/// on.
fn peripherals_add(chip: &Description, cx: &mut Context) {
    // Only a U5 has a backup SRAM, and a GTZC.
    #[cfg(feature = "stm32u5")]
    if chip.backup_sram.is_some() {
        if !comp::is_second_on(chip) {
            cx.absent.push(comp::COMP2);
        }
        if chip.peripheral("LTDC").is_none() {
            cx.absent.push(ltdc::LINE_TRIGGER);
        }
        cx.shared.u5.gtzc = gtzc::State::new(chip, cx.trustzone);
        cx.shared.u5.aware = trustzone::aware::State::new(chip, cx.trustzone);
    }
    for peripheral in &chip.peripherals {
        match model(chip.family, &peripheral.kind) {
            Some(model) => add(peripheral, &model, chip, cx),
            None => Unmodelled::add(peripheral, cx),
        }
        sources_place(peripheral, cx.builder);
        #[cfg(feature = "stm32u5")]
        if chip.backup_sram.is_some() {
            trustzone::firewall_add(peripheral, cx);
        }
    }
    #[cfg(feature = "stm32u5")]
    if chip.backup_sram.is_some() {
        trustzone::srams_add(chip, cx);
    }
}

/// Add the flash and the RAMs of `chip`, and their aliases.
fn memories<K>(chip: &Description, builder: &mut Builder<K>) {
    let (flash, flash_size) = chip.flash;
    let (ram, ram_size) = chip.ram;
    // Booting from main flash shows it at address 0 too, but on a chip whose
    // core has its vector table in the flash itself. On the U5, address 0 is
    // for external memories (RM0456 rev 7 table 3).
    //
    // The option bytes as shipped, nBOOT_SEL and nBOOT0 at 1, boot from
    // main flash whatever BOOT0 is (RM0490 rev 6 table 9). The config
    // refuses other values.
    // The boot pins of an F3 or an F4 can have the SRAM there instead: see
    // `boot`.
    // TODO: the other boot modes of the others (system memory, SRAM).
    builder.memory("flash", flash, flash_size, false, 0xFF);
    // A region for each page of the SRAM1 and SRAM2 of a U5, as each has a
    // supply of its own.
    let page = if chip.sram2.is_some() { memory_map::SRAM1_PAGE } else { ram_size };
    let names = memory_map::SRAM1_PAGES;
    assert!(ram_size.div_ceil(page) as usize <= names.len(), "each page of SRAM1 has a name");
    for (name, base) in names.into_iter().zip((ram..ram + ram_size).step_by(page as usize)) {
        let size = page.min(ram + ram_size - base);
        builder.memory(name, base, size, true, 0);
        if let Some(alias) = chip.family.memory_map.sram_alias {
            builder.alias(alias + (base - ram), name);
        }
    }
    if let Some((ccm, ccm_size)) = chip.ccm {
        builder.core_ram("ccm", ccm, ccm_size, 0);
    }
    match chip.core {
        #[cfg(feature = "armv8m")]
        CoreConfig::Armv8m(_) => {}
        _ => {
            builder.alias(0, "flash");
        }
    }
    if let Some((base, size)) = chip.sram2 {
        let page_1 = memory_map::SRAM2_PAGE_1;
        let pages =
            [("sram2 page 1", base, page_1), ("sram2 page 2", base + page_1, size - page_1)];
        for (name, base, size) in pages {
            builder.memory(name, base, size, true, 0);
            if let Some(alias) = chip.family.memory_map.sram_alias {
                builder.alias(alias + (base - ram), name);
            }
        }
    }
    #[cfg(feature = "stm32u5")]
    for (name, base) in memory_map::sram3_pages(chip).chain(memory_map::sram5_pages(chip)) {
        builder.memory(name, base, memory_map::SRAM3_PAGE, true, 0);
        if let Some(alias) = chip.family.memory_map.sram_alias {
            builder.alias(alias + (base - ram), name);
        }
    }
    if let Some((base, size)) = chip.sram4 {
        builder.memory("sram4", base, size, true, 0);
    }
}

/// The peripherals of a chip whose clock stops while the chip's runs on.
struct Clocked {
    /// Those that Stop mode stops, on a chip whose PWR has a model.
    stopped: Option<Vec<PeripheralId>>,
    /// Those with a clock domain behind their gate, and whether that is open at
    /// reset.
    gated: Vec<(PeripheralId, Gate, bool)>,
    /// Those in an oscillator, and its frequency.
    own: Vec<(PeripheralId, u64)>,
    /// Those in an oscillator that their gate starts and stops, and whether
    /// that runs at SYSCLK.
    oscillators: Vec<(PeripheralId, Gate, bool)>,
}

impl Clocked {
    /// Those of `chip`, whose peripherals `cx` has, with `stops` telling which
    /// kinds Stop mode stops.
    fn new(chip: &Description, stops: Option<fn(&str) -> bool>, cx: &Context) -> Self {
        let id = |name: &str| cx.builder.find(name).expect("every peripheral was added");
        let stopped = stops.map(|stops| {
            let stopped = chip.peripherals.iter().filter(|peripheral| stops(&peripheral.kind));
            stopped.map(|peripheral| id(&peripheral.name)).collect()
        });
        // ADC2 of the STM32U595 is in the peripheral of ADC1.
        let gates = chip.gates.iter().filter(|gate| gate.peripheral != "ADC2");
        let gated = gates.filter_map(|gate| {
            let name = &gate.peripheral;
            let freezes = (chip.family.freezes)(&chip.peripheral(name)?.kind);
            freezes.then(|| (id(name), cx.gate(name), gate.reset))
        });
        let in_oscillator =
            |gate: &Gate| cx.shared.on_sysclk.contains(gate) || cx.shared.selected.contains(gate);
        let (oscillators, gated): (Vec<_>, Vec<_>) =
            gated.partition(|(_, gate, _)| in_oscillator(gate));
        let oscillators = oscillators.into_iter();
        let oscillators =
            oscillators.map(|(id, gate, _)| (id, gate, cx.shared.on_sysclk.contains(&gate)));
        let own = cx.own_clocks.iter().map(|(name, hz)| (id(name), *hz)).collect();
        Clocked { stopped, gated, own, oscillators: oscillators.collect() }
    }

    /// Give `chip` the domains, and put the peripherals in them. A gate's is
    /// under Stop mode's if that stops the peripheral too.
    fn place(self, chip: &mut microsim_core::chip::Chip, shared: &mut Shared) {
        let stopped = self.stopped.map(|peripherals| {
            let domain = chip.domain_add(DomainId::CHIP, true);
            for &id in &peripherals {
                chip.place(id, domain);
            }
            (domain, peripherals)
        });
        for (id, gate, open) in self.gated {
            let stops = stopped.as_ref().filter(|(_, peripherals)| peripherals.contains(&id));
            let parent = stops.map_or(DomainId::CHIP, |&(domain, _)| domain);
            let domain = chip.domain_add(parent, open);
            chip.place(id, domain);
            shared.gates.domain_set(gate, domain);
        }
        shared.stopped = stopped.map(|(domain, _)| domain);
        for (id, hz) in self.own {
            let domain = chip.oscillator_add(hz, false);
            chip.place(id, domain);
            shared.own_clocks.push(domain);
        }
        // RCC stops them while their gates are closed, as after a reset.
        for (id, gate, sysclk) in self.oscillators {
            let domain = chip.oscillator_add_following();
            chip.place(id, domain);
            let kernel = if sysclk { gate::Kernel::Sysclk } else { gate::Kernel::Pclk };
            shared.gates.oscillator_set(gate, domain, kernel);
        }
    }
}

/// The addresses of `registers`, sorted by address, as runs without gaps:
/// first and last address.
fn register_runs(registers: &[Register]) -> Vec<(u32, u32)> {
    let mut runs: Vec<(u32, u32)> = Vec::new();
    for register in registers {
        let last = register.address + (register.size / 8 - 1);
        match runs.last_mut() {
            Some(run) if run.1 + 1 == register.address => run.1 = last,
            _ => runs.push((register.address, last)),
        }
    }
    runs
}

/// The names of a peripheral's registers, for the faults it raises.
#[doc(hidden)]
#[derive(Clone, Debug, Default)]
pub struct Names {
    /// The offset, size in bytes and name of each register.
    registers: Vec<(u32, u32, String)>,
}

impl Names {
    /// The names of the registers of `description`.
    pub fn new(description: &PeripheralDescription) -> Self {
        let registers = description
            .registers
            .iter()
            .map(|register| {
                (register.address - description.base, register.size / 8, register.name.clone())
            })
            .collect();
        Names { registers }
    }

    /// The name of the register that has `offset`, if one does.
    pub fn at(&self, offset: u32) -> Option<&str> {
        let mut registers = self.registers.iter();
        let found = registers.find(|(start, size, _)| (*start..start + size).contains(&offset));
        found.map(|(_, _, name)| &name[..])
    }

    /// The fault for an access at `offset` that the model does not
    /// implement, naming the register the description has there.
    pub fn no_model(&self, offset: u32) -> PeripheralFault {
        PeripheralFault::NoModel { register: self.at(offset).map(Into::into), offset }
    }
}

/// Add `peripheral` with its model, which numbers its interrupts from the first
/// of its lines: see [`PeripheralDescription::interrupts`].
fn add(peripheral: &PeripheralDescription, model: &Model, chip: &Description, cx: &mut Context) {
    let first = first_line(peripheral, model);
    if first == 0 {
        return (model.add)(peripheral, chip, cx);
    }
    let mut own = peripheral.clone();
    own.interrupts.iter_mut().for_each(|irq| *irq -= first);
    (model.add)(&own, chip, cx);
    let id = cx.builder.find(&peripheral.name);
    let id = id.expect("a model adds its peripheral by the name of its description");
    cx.builder.lines_place(id, first);
}

/// Have the sources of `peripheral` start at the bits of SYSCFG_ITLINEx that
/// its description gives.
fn sources_place(peripheral: &PeripheralDescription, builder: &mut Layout) {
    let lines = peripheral.interrupts.iter().zip(&peripheral.interrupt_sources);
    for (&line, &bit) in lines.filter(|&(_, &bit)| bit != 0) {
        let id = builder.find(&peripheral.name);
        let id = id.expect("a model adds its peripheral by the name of its description");
        builder.sources_place(id, line, bit);
    }
}

/// A peripheral without a model: touching it stops the run, naming the
/// register.
struct Unmodelled {
    base: u32,
    names: Names,
}

impl Unmodelled {
    fn new(description: &PeripheralDescription) -> Self {
        Unmodelled { base: description.base, names: Names::new(description) }
    }

    /// Add the peripheral `description`, at each of its blocks.
    fn add(description: &PeripheralDescription, cx: &mut Context) {
        cx.add(description, Unmodelled::new(description));
    }

    fn fault(&self, address: u32) -> PeripheralFault {
        self.names.no_model(address - self.base)
    }
}

impl MemoryMapped for Unmodelled {
    fn read(&mut self, address: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(self.fault(address))
    }

    fn write(
        &mut self,
        address: u32,
        _: Size,
        _: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Err(self.fault(address))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests {
    use microsim_asm::thumb_asm;
    use microsim_core::sim::net::Electrical;
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{ComponentFault, Fault};
    use microsim_loader::{EM_ARM, elf_parse};

    use super::*;
    use crate::testing::in_u1;

    /// `device`, running its first instruction at power-on, for tests that
    /// step instruction by instruction.
    fn skip(device: &'static Description) -> Config {
        Config::new(device).skip_start_up()
    }

    /// Load a program from `thumb_asm!` and reset the core.
    fn load(mcu: &mut Standalone, elf: &[u8]) {
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    }

    /// Run a program that loads a word from `addr`.
    fn load_from(mcu: &mut Standalone, addr: u32) -> Result<(), Fault> {
        load(
            mcu,
            thumb_asm!(
                "
                    .word 0x20001000, main
                    .thumb_func
                main:
                    ldr r1, [r0]
                    b .
                "
            ),
        );
        mcu.cpu.r[0] = addr;
        mcu.step()
    }

    const FAMILY: &str = r#"
spaces = ["main"]
registers_in = "main"
register_size = 32
widths = [32]
interrupt_base = 0
port = "GPIO{port}"

[symbols]
tRSTTEMPO = "Reset temporization after the power-on reset"
"VNF(NRST)" = "Shortest pulse on NRST that is not filtered"
fHSI48 = "Frequency of the HSI48 oscillator"
"tsu(HSI48)" = "Start-up time of the HSI48 oscillator"
fLSI = "Frequency of the LSI oscillator"
"tSU(LSI)" = "Start-up time of the LSI oscillator"

[document.DS1]
revision = "1"
title = "SAMPLE32 datasheet"
url = "https://example.com/ds1.pdf"
"#;

    const RCC: &str = r#"
[register]
APBENR2 = { offset = 0x40, reset = 0 }
"#;

    const GPIO: &str = r#"
[register]
MODER = { offset = 0x00, reset = 0xFFFF_FFFF }
"#;

    /// A USART kind with the registers the model implements.
    fn usart() -> String {
        let mut text = String::from(
            r#"
variants = ["full", "basic"]
interrupts = ["global"]
signals = { TX = "out", RX = "in", CK = "inout" }

[register]
"#,
        );
        for register in usart::REGISTERS {
            let (name, offset) = (register.name, register.offset);
            let reset = register.reset.unwrap();
            text += &format!("{name} = {{ offset = {offset:#x}, reset = {reset:#x} }}\n");
        }
        text
    }

    const CHIP: &str = r#"
name = "SAMPLE32"
documents = ["DS1"]
signals = ["EVENTOUT"]

[core.arm]
cpuid = 0x410C_C601
priority_bits = 2
interrupts = 32
vtor = true
multiply_cycles = 1
systick = { divider = 8, calibration = 1000 }
reset_hz = 12_000_000

[memory]
flash = { start = 0x0800_0000 }
sram = { start = 0x2000_0000, size = 0x3000 }

[part]
SAMPLE32F6 = { package = "TSSOP20", memory = { flash = 0x8000 } }

[peripheral.RCC]
kind = "clocks"
base = 0x4002_1000
size = 0x400

[peripheral.GPIOA]
kind = "port"
base = 0x5000_0000
size = 0x400

[peripheral.USART1]
kind = "usart"
variant = "full"
base = 0x4001_3800
size = 0x400
interrupts = { global = 27 }
gate = { register = "RCC.APBENR2", bit = 14 }

[pad]
PA2 = { af = { 1 = "USART1.TX", 2 = "USART1.CK", 7 = "EVENTOUT" } }

[package]
TSSOP20 = { count = 0, pins = {} }

[parameter]
tRSTTEMPO = { type = "time", typical = "1 us", maximum = "2 us", checked = true }
"VNF(NRST)" = { type = "time", minimum = "350 ns", checked = true }
fHSI48 = { type = "frequency", typical = "48 MHz", checked = true }
"tsu(HSI48)" = { type = "time", typical = "1.4 us", checked = true }
fLSI = { type = "frequency", typical = "32 kHz", checked = true }
"tSU(LSI)" = { type = "time", typical = "80 us", checked = true }
"#;

    /// The sample chip, with `edit` applied to its files.
    fn sample(edit: impl Fn(&str) -> String) -> Result<Description, Error> {
        let kinds = [("clocks", &edit(RCC)[..]), ("port", &edit(GPIO)), ("usart", &edit(&usart()))];
        let chip = microsim_desc::load(&edit(FAMILY), &kinds, &edit(CHIP))?;
        Description::new(Family::C0, &chip, "SAMPLE32F6")
    }

    fn unchanged(text: &str) -> String {
        text.into()
    }

    #[test]
    fn a_description_takes_the_core_and_memories_from_the_chip_and_part() {
        let chip = sample(unchanged).unwrap();
        assert_eq!(chip.name, "SAMPLE32F6");
        assert_eq!((chip.flash, chip.ram), ((0x0800_0000, 0x8000), (0x2000_0000, 0x3000)));
        let CoreConfig::Armv6m(core) = chip.core else { panic!("not an ARMv6-M core") };
        assert_eq!(core.cpuid, 0x410C_C601);
        assert_eq!(core.systick_divider, Some(8));
        assert_eq!(core.systick_calib, 1000);
        assert_eq!(chip.reset_hz, 12_000_000);
        let usart = chip.peripheral("USART1").unwrap();
        assert_eq!(
            (usart.base, usart.size, &usart.interrupts[..]),
            (0x4001_3800, 0x400, &[27][..])
        );
    }

    #[test]
    fn the_temporization_is_the_chips_checked_parameter_trsttempo() {
        let chip = sample(unchanged).unwrap();
        let (typical, maximum) = (Some(Time::from_us(1)), Some(Time::from_us(2)));
        assert_eq!(chip.temporization, Limits { minimum: None, typical, maximum });
        let needs = "SAMPLE32 needs a checked parameter tRSTTEMPO, a time";
        let unchecked =
            |text: &str| text.replace("maximum = \"2 us\", checked = true", "maximum = \"2 us\"");
        assert_eq!(sample(unchecked).unwrap_err().message, needs);
        let voltage = |text: &str| {
            text.replace(
                "type = \"time\", typical = \"1 us\", maximum = \"2 us\"",
                "type = \"voltage\", typical = \"1 V\", maximum = \"2 V\"",
            )
        };
        assert_eq!(sample(voltage).unwrap_err().message, needs);
        let none = |text: &str| text.replace("tRSTTEMPO =", "tRSTTEMP =");
        assert_eq!(sample(none).unwrap_err().message, needs);
        let no_maximum = |text: &str| text.replace(", maximum = \"2 us\"", "");
        let maximum = sample(no_maximum).unwrap().temporization.maximum;
        assert_eq!(maximum, None, "the model takes the nearest value there is");
    }

    #[test]
    fn a_wake_up_pin_is_a_checked_pad_with_a_signal_wkup0_to_wkup7() {
        let with = |signal: &'static str, checked: &'static str| {
            sample(move |text: &str| {
                let signals = format!("signals = [\"EVENTOUT\", \"{signal}\"]");
                let pad = format!("[pad]\nPA0 = {{ functions = [\"{signal}\"]{checked} }}\n");
                text.replace("signals = [\"EVENTOUT\"]", &signals).replace("[pad]\n", &pad)
            })
        };
        assert_eq!(sample(unchanged).unwrap().wake_up_pins, BTreeMap::new());
        let pins = with("WKUP6", ", checked = true").unwrap().wake_up_pins;
        assert_eq!(pins, BTreeMap::from([(6, None)]), "the package has no pin for PA0");
        let error = with("WKUP8", ", checked = true").unwrap_err();
        assert_eq!(error.message, "WKUP8 is not a wake-up pin");
        assert_eq!(with("WKUP1", "").unwrap_err().message, "pad PA0 is not checked");
    }

    #[test]
    fn the_hsi_has_the_chips_checked_parameters() {
        let chip = sample(unchanged).unwrap();
        assert_eq!(chip.hsi_frequency.typical, Some(Frequency::from_mhz(48)));
        assert_eq!(chip.hsi_start_up.typical, Some(Time::from_ns(1_400)));
        let error = |from: &str, to: &str| sample(|text| text.replace(from, to)).unwrap_err();
        assert_eq!(
            error("\"48 MHz\", checked = true", "\"48 MHz\"").message,
            "SAMPLE32 needs a checked parameter fHSI48, a frequency"
        );
        assert_eq!(
            error("tsu(HSI48)", "tsu(HSI16)").message,
            "SAMPLE32 needs a checked parameter tsu(HSI48), a time"
        );
    }

    #[test]
    fn the_lsi_has_the_chips_checked_parameters() {
        let chip = sample(unchanged).unwrap();
        assert_eq!(chip.lsi_frequency.typical, Some(Frequency::from_khz(32)));
        assert_eq!(chip.lsi_start_up.typical, Some(Time::from_us(80)));
        let error = |from: &str, to: &str| sample(|text| text.replace(from, to)).unwrap_err();
        assert_eq!(
            error("\"32 kHz\", checked = true", "\"32 kHz\"").message,
            "SAMPLE32 needs a checked parameter fLSI, a frequency"
        );
        assert_eq!(
            error("tSU(LSI)", "tsu(LSI)").message,
            "SAMPLE32 needs a checked parameter tSU(LSI), a time"
        );
    }

    #[test]
    fn a_gate_is_an_offset_and_bit_in_rcc() {
        let chip = sample(unchanged).unwrap();
        let [gate] = &chip.gates[..] else { panic!("{:?}", chip.gates) };
        assert_eq!((gate.register, gate.bit, &gate.peripheral[..]), (0x40, 14, "USART1"));
        assert!(!gate.reset);
    }

    #[test]
    fn a_chip_with_a_core_of_another_kind_is_refused() {
        let chip = sample(|text| match (text.find("[core.arm]"), text.find("[memory]")) {
            (Some(arm), Some(end)) => {
                format!(
                    "{}[core.avr]\ninstruction_set = \"AVRe+\"\n\n{}",
                    &text[..arm],
                    &text[end..]
                )
            }
            _ => text.into(),
        });
        assert_eq!(
            chip.unwrap_err().message,
            "SAMPLE32's core is not one that these models work with"
        );
    }

    #[test]
    fn a_part_the_chip_does_not_have_is_refused() {
        let chip = sample(|text| text.replace("SAMPLE32F6", "SAMPLE32F4"));
        assert_eq!(chip.unwrap_err().message, "SAMPLE32 has no part SAMPLE32F6");
    }

    #[test]
    fn a_gate_that_stops_the_clock_when_set_is_refused() {
        let chip = sample(|text| text.replace("bit = 14 }", "bit = 14, off_when = 1 }"));
        assert!(chip.unwrap_err().message.starts_with("USART1's clock is gated other than"));
    }

    #[test]
    fn a_part_has_the_pads_on_its_packages_pins() {
        let chip = sample(|text| {
            text.replace("count = 0, pins = {}", r#"count = 1, pins = { 1 = "PA2" }"#)
        })
        .unwrap();
        assert_eq!(chip.pins, ["PA2"]);
    }

    #[test]
    fn a_pin_with_several_pads_bonds_them() {
        let pins = r#"count = 2, pins = { 1 = ["PA2", "PA3"], 2 = "PA4" }"#;
        let chip = sample(|text| text.replace("count = 0, pins = {}", pins)).unwrap();
        assert_eq!(chip.pins, ["PA2", "PA3", "PA4"]);
        assert_eq!(chip.bonds, [["PA2", "PA3"]]);
        assert_eq!(chip.bonded("PA3").collect::<Vec<_>>(), ["PA3", "PA2"]);
        assert_eq!(chip.bonded("PA4").collect::<Vec<_>>(), ["PA4"]);
    }

    /// The sample's core as an ARMv7-M one with 85 interrupts.
    fn armv7m(text: &str) -> String {
        let core = "[core.arm]\ncpuid = 0x410C_C601\npriority_bits = 2\ninterrupts = 32\n\
                    vtor = true\nmultiply_cycles = 1\n";
        text.replace(
            core,
            "[core.armv7m]\ncpuid = 0x410F_C241\npriority_bits = 4\ninterrupts = 85\n\
             dsp = true\nfpu = true\nmpu = true\nbit_band = true\n",
        )
    }

    /// A model's peripheral requests 64 lines from its first, so one whose
    /// interrupts span more is refused rather than left silent.
    #[test]
    fn a_modelled_peripheral_whose_interrupts_span_more_than_64_lines_is_refused() {
        let wide = |last: &'static str| {
            move |text: &str| {
                armv7m(text)
                    .replace("interrupts = [\"global\"]", "interrupts = [\"global\", \"wake\"]")
                    .replace("global = 27", &format!("global = 20, wake = {last}"))
            }
        };
        assert_eq!(
            sample(wide("84")).unwrap_err().message,
            "USART1's interrupts span IRQ20 to IRQ84, more than the 64 lines that a peripheral \
             requests"
        );
        assert!(sample(wide("83")).is_ok());
        assert!(sample(|text| armv7m(text).replace("global = 27", "global = 84")).is_ok());
    }

    /// A chip with an ARMv6-M core is not built around the ARMv7-M one.
    #[cfg(feature = "armv7m")]
    #[test]
    fn a_chip_with_an_armv6m_core_is_not_built_around_an_armv7m_core() {
        let device: &'static Description = Box::leak(Box::new(sample(unchanged).unwrap()));
        assert_eq!(
            v7m::Standalone::new(device).err(),
            Some(BuildError::Config {
                chip: "SAMPLE32F6".into(),
                why: "its core is ARMv6-M: build it as an Mcu".into(),
            })
        );
    }

    #[test]
    fn a_register_a_model_implements_has_to_be_described() {
        let chip = sample(|text| text.replace("RTOR = ", "RTOX = "));
        assert_eq!(chip.unwrap_err().message, "USART1 has no RTOR, which its model implements");
    }

    /// An optional register that a peripheral's description lacks is left
    /// out, but one it has is checked like the others.
    #[test]
    fn an_optional_register_is_checked_where_it_is_described() {
        let chip = sample(unchanged).unwrap();
        let usart1 = chip.peripherals.iter().find(|p| p.name == "USART1").unwrap();
        let absent = [ModelledRegister { name: "I2SPR", offset: 0x20, reset: None }];
        assert!(check(usart1, &absent, true).is_ok());
        let message = check(usart1, &absent, false).unwrap_err().message;
        assert_eq!(message, "USART1 has no I2SPR, which its model implements");
        let moved = [ModelledRegister { name: "RTOR", offset: 0x30, reset: None }];
        let message = check(usart1, &moved, true).unwrap_err().message;
        assert_eq!(message, "USART1.RTOR is at offset 0x14, but its model has it at 0x30");
    }

    #[test]
    fn a_register_a_model_implements_has_to_be_at_its_offset() {
        let chip = sample(|text| text.replace("RTOR = { offset = 0x14", "RTOR = { offset = 0x30"));
        let message = chip.unwrap_err().message;
        assert_eq!(message, "USART1.RTOR is at offset 0x30, but its model has it at 0x14");
    }

    #[test]
    fn a_register_has_to_reset_as_its_model_does_in_the_bits_described() {
        let chip = sample(|text| {
            text.replace(
                "ISR = { offset = 0x1c, reset = 0xc0",
                "ISR = { offset = 0x1c, reset = 0x80",
            )
        });
        let message = chip.unwrap_err().message;
        assert_eq!(message, "USART1.ISR resets to 0x00000080, but its model to 0x000000c0");
        let chip = sample(|text| {
            text.replace(
                "ISR = { offset = 0x1c, reset = 0xc0",
                r#"ISR = { offset = 0x1c, reset = "0x0000_00X0""#,
            )
        });
        assert!(chip.is_ok(), "{chip:?}");
    }

    #[test]
    fn an_enable_register_has_to_reset_as_its_gates_do() {
        let chip = sample(|text| {
            text.replace(
                "APBENR2 = { offset = 0x40, reset = 0 }",
                "APBENR2 = { offset = 0x40, reset = 0x4000 }",
            )
        });
        let message = chip.unwrap_err().message;
        assert_eq!(message, "RCC.APBENR2 resets to 0x00004000, but its gates to 0x00000000");
        let chip = sample(|text| {
            text.replace(
                "APBENR2 = { offset = 0x40, reset = 0 }",
                "APBENR2 = { offset = 0x40, reset = 0x4000 }",
            )
            .replace("bit = 14 }", "bit = 14, reset = true }")
        });
        assert!(chip.is_ok(), "{chip:?}");
    }

    /// Without a model of RCC, an enable bit that gates no peripheral may be
    /// set at reset, as the STM32F303's SRAMEN is (RM0316 rev 10 section
    /// 9.4.6).
    #[test]
    fn an_enable_bit_that_gates_nothing_may_be_set_at_reset_without_a_model_of_rcc() {
        let chip = sample(|text| {
            text.replace(
                "APBENR2 = { offset = 0x40, reset = 0 }",
                "APBENR2 = { offset = 0x40, reset = 0x0004 }",
            )
        });
        assert!(chip.is_ok(), "{chip:?}");
    }

    /// Only the signals that models use are routed, and the outputs of no
    /// peripheral that have no model.
    #[test]
    fn only_the_signals_that_models_use_are_routed() {
        let chip = sample(unchanged).unwrap();
        let route = |af, signal: &str, direction| Route {
            pin: "PA2".into(),
            af,
            signal: signal.into(),
            direction,
        };
        let routes =
            [route(1, "USART1_TX", Direction::Out), route(7, "EVENTOUT", Direction::Unmodelled)];
        assert_eq!(chip.routes, routes);
    }

    /// IR_OUT is routed as an output without a model on a chip without
    /// SYSCFG, whose model drives it.
    #[test]
    fn ir_out_without_syscfg_is_an_output_without_a_model() {
        let chip = sample(|text| {
            text.replace(r#"signals = ["EVENTOUT"]"#, r#"signals = ["EVENTOUT", "IR_OUT"]"#)
                .replace(r#"7 = "EVENTOUT" }"#, r#"7 = "EVENTOUT", 8 = "IR_OUT" }"#)
        })
        .unwrap();
        let routes: Vec<_> = chip.routes.iter().map(|route| (route.af, route.direction)).collect();
        assert_eq!(
            routes,
            [(1, Direction::Out), (7, Direction::Unmodelled), (8, Direction::Unmodelled)]
        );
    }

    /// A signal that the description gives both ways is routed the way its
    /// model uses it, as a timer's channel is an output for compare and an
    /// input for capture.
    #[test]
    fn a_signal_that_goes_both_ways_is_routed_as_its_model_uses_it() {
        let chip = sample(|text| text.replace(r#"TX = "out""#, r#"TX = "inout""#)).unwrap();
        assert_eq!(chip.routes[0].direction, Direction::Out);
    }

    #[test]
    fn a_signal_its_model_uses_the_other_way_is_refused() {
        let chip = sample(|text| text.replace(r#"TX = "out""#, r#"TX = "in""#));
        let message = chip.unwrap_err().message;
        assert_eq!(message, "USART1.TX is an input in the description and an output in its model");
    }

    /// A chip can move to another thread. This test fails to compile if
    /// not.
    #[test]
    fn the_chip_is_send() {
        fn send<T: Send>() {}
        send::<Mcu>();
    }

    /// A chip on a board shares the board's net with the other parts on
    /// it: the net carries what the chip drives, and the chip reads what
    /// the others drive. RM0490 rev 6 section 6.4.12 for IOPENR, and
    /// sections 8.5.1, 8.5.5 and 8.5.6 for MODER, IDR and ODR.
    #[test]
    fn a_pin_on_a_board_net_shares_it_with_the_other_parts() {
        const IOPENR: u32 = 0x4002_1034;
        const GPIOA: u32 = 0x5000_0000;
        let (moder, idr, odr) = (GPIOA, GPIOA + 0x10, GPIOA + 0x14);
        use microsim_core::sim::net::{Drive, Level};

        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("WIRE");
        let other =
            sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
        let id = Mcu::builder("U1", Config::new(stm32c031::device()))
            .pad("PA0", wire)
            .rails(rails)
            .build(&mut sim)
            .unwrap();
        let mut mcu = Standalone { sim, id, rails };
        assert_eq!(mcu.pad("PA0"), Ok(wire));
        mcu.write(IOPENR, Size::Word, 1).unwrap();

        // PA0 as an output, driving 1.
        mcu.write(odr, Size::Word, 1).unwrap();
        mcu.write(moder, Size::Word, 0xEBFF_FFFD).unwrap();
        assert_eq!(mcu.nets().level(wire), Level::High);

        // PA0 as an input, and the other part driving.
        mcu.write(moder, Size::Word, 0xEBFF_FFFC).unwrap();
        for (drive, bit) in [(Drive::Low, 0), (Drive::High, 1)] {
            mcu.drive(other, drive);
            assert_eq!(mcu.read(idr, Size::Word).unwrap() & 1, bit, "{drive:?}");
        }
    }

    /// A chip added to a board that has already run puts its reset pulls
    /// on the board's nets then, not at the start of the run. On the C0,
    /// PA14 is pulled down from reset: GPIOA_PUPDR resets to 0x2400_0000,
    /// RM0490 rev 6 section 8.5.4.
    #[test]
    fn a_chip_added_later_pulls_its_pins_from_then_on() {
        use microsim_core::sim::Time;
        use microsim_core::sim::net::{Drive, Level};

        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("WIRE");
        let other =
            sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
        sim.driver_schedule(other, Drive::High, Time::from_us(1));
        sim.driver_schedule(other, Drive::HighZ, Time::from_us(2));
        sim.advance_to(Time::from_us(3)).unwrap();

        let config = Config::new(stm32c031::device());
        Mcu::builder("U1", config).pad("PA14", wire).rails(rails).build(&mut sim).unwrap();
        assert_eq!(
            sim.nets().history(wire),
            [
                (Time::ZERO, Level::Floating),
                (Time::from_us(1), Level::High),
                (Time::from_us(2), Level::Floating),
                (Time::from_us(3), Level::Low),
            ]
        );
    }

    /// DS13867 rev 4 table 12: the LQFP48 has VREF+ on pin 5, VDD/VDDA on
    /// pin 6 and VSS/VSSA on pin 7. A chip without power does nothing, so it
    /// is not built. VREF+ may stay open.
    #[test]
    fn a_chip_with_a_supply_pin_on_no_net_is_not_built() {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let chip = || Mcu::builder("U1", Config::new(stm32c031::device()));
        let error = chip().supply("6", rails.vcc).build(&mut sim).err();
        let why = "its pin 7, VSS/VSSA, is not connected".to_owned();
        assert_eq!(error, Some(BuildError::Power { reference: "U1".into(), why }));

        let powered = chip().supply("6", rails.vcc).supply("7", rails.gnd);
        let id = powered.build(&mut sim).expect("the chip has power");
        assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
        chip().rails(rails).build(&mut sim).expect("the rails power the chip");
    }

    /// The STM32C031F6P with PB8 bonded to pin 1 as well as PB7, and PB10 to
    /// pin 2 as well as PC14.
    fn bonded() -> &'static Description {
        static DEVICE: std::sync::OnceLock<Description> = std::sync::OnceLock::new();
        DEVICE.get_or_init(|| {
            let edit = |text: &str| {
                let text = text.replace(r#"1 = "PB7""#, r#"1 = ["PB7", "PB8"]"#);
                text.replacen(r#"2 = "PC14""#, r#"2 = ["PC14", "PB10"]"#, 1)
            };
            let chip = c0::stm32c031_edited(edit).unwrap();
            Description::new(Family::C0, &chip, "STM32C031F6P").unwrap()
        })
    }

    /// Pads bonded to one pin are on its net: what one drives, the pin
    /// carries. RM0490 rev 6 section 6.4.12 for IOPENR, and sections 8.5.1
    /// and 8.5.6 for MODER and ODR.
    #[test]
    fn pads_bonded_to_one_pin_share_its_net() {
        use microsim_core::sim::net::Level;
        let mut mcu = Standalone::new(skip(bonded())).unwrap();
        let pin = mcu.pad("PB7").unwrap();
        assert_eq!(mcu.pad("PB8"), Ok(pin));
        mcu.write(0x4002_1034, Size::Word, 0b10).unwrap();
        mcu.write(0x5000_0414, Size::Word, 1 << 8).unwrap();
        mcu.write(0x5000_0400, Size::Word, 0xFFFD_FFFF).unwrap();
        assert_eq!(mcu.nets().level(pin), Level::High);
    }

    #[test]
    fn a_board_net_on_one_bonded_pad_is_on_the_others() {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("WIRE");
        let chip = Mcu::builder("U1", Config::new(bonded())).pad("PB8", wire);
        let id = chip.rails(rails).build(&mut sim).unwrap();
        let mcu = Standalone { sim, id, rails };
        assert_eq!((mcu.pad("PB7"), mcu.pad("PB8")), (Ok(wire), Ok(wire)));
    }

    #[test]
    fn bonded_pads_on_different_board_nets_are_refused() {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let (one, other) = (sim.net_add("ONE"), sim.net_add("OTHER"));
        let chip = Mcu::builder("U1", Config::new(bonded())).pad("PB8", one);
        let Err(BuildError::Config { why, .. }) =
            chip.pad("PB7", other).rails(rails).build(&mut sim)
        else {
            panic!("the chip was built");
        };
        assert_eq!(why, "board nets on PB7 and PB8, which share a pin");
    }

    /// DS13867 rev 4 table 12: no package has PC0, so no board can wire it.
    #[test]
    fn a_board_cannot_wire_a_pin_the_package_lacks() {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("WIRE");
        let chip = Mcu::builder("U1", Config::new(stm32c031::device())).pad("PC0", wire);
        let Err(BuildError::NoSuchPad(error)) = chip.rails(rails).build(&mut sim) else {
            panic!("the chip was built");
        };
        assert_eq!((&error.chip[..], &error.pad[..]), ("STM32C031C6T", "PC0"));
        assert!(error.pads.iter().any(|pin| pin == "PA0"));
    }

    #[test]
    fn a_peripheral_without_a_model_names_the_register() {
        let mut mcu = Standalone::new(skip(stm32c031::device())).unwrap();
        let fault = load_from(&mut mcu, 0x4001_2404).unwrap_err();
        let register = Some("IER".into());
        let no_model = PeripheralFault::NoModel { register, offset: 4 };
        let in_adc = ComponentFault::Peripheral { peripheral: "ADC".into(), fault: no_model };
        assert_eq!(fault, in_u1(in_adc));
        assert_eq!(fault.to_string(), "U1 (STM32C031C6T): ADC: IER is not modelled yet");
    }

    #[test]
    fn a_peripheral_without_a_model_names_an_offset_without_a_register() {
        let mut mcu = Standalone::new(skip(stm32c031::device())).unwrap();
        let fault = load_from(&mut mcu, 0x4001_27FC).unwrap_err();
        let no_model = PeripheralFault::NoModel { register: None, offset: 0x3FC };
        let in_adc = ComponentFault::Peripheral { peripheral: "ADC".into(), fault: no_model };
        assert_eq!(fault, in_u1(in_adc));
    }

    /// RCC_IOPENR switches the clock of each GPIO port, and no port is clocked
    /// after reset.
    ///
    /// RM0490 rev 6 section 6.4.12: GPIOAEN is bit 0 and GPIOBEN bit 1, and the
    /// register resets to 0.
    #[test]
    fn rcc_iopenr_switches_the_gpio_clocks() {
        let unclocked = |port: &str| {
            in_u1(ComponentFault::Peripheral {
                peripheral: port.into(),
                fault: PeripheralFault::Unmodelled {
                    what: "a GPIO port with its clock disabled in RCC",
                },
            })
        };
        let mut mcu = Standalone::new(skip(stm32c031::device())).unwrap();
        let refusal = Err(unclocked("GPIOB"));
        assert_eq!(load_from(&mut mcu, 0x5000_0400), refusal, "GPIOB is not clocked after reset");
        let mut mcu = Standalone::new(skip(stm32c031::device())).unwrap();
        // Set RCC_IOPENR, then read GPIOB and GPIOA.
        let elf = thumb_asm!(
            "
                .word 0x20001000, main
                .thumb_func
            main:
                str r2, [r3]
                ldr r1, [r0]
                ldr r4, [r5]
                b .
            "
        );
        load(&mut mcu, elf);
        (mcu.cpu.r[0], mcu.cpu.r[2], mcu.cpu.r[3], mcu.cpu.r[5]) =
            (0x5000_0400, 0b10, 0x4002_1034, 0x5000_0000);
        mcu.step().unwrap();
        mcu.step().unwrap();
        assert_eq!(mcu.cpu.r[1], 0xFFFF_FFFF, "GPIOB_MODER after reset");
        assert_eq!(mcu.step(), Err(unclocked("GPIOA")), "GPIOA's bit was left clear");
    }
}
