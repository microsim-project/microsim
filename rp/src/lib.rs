//! Raspberry Pi's microcontrollers for Microsim.
//!
//! These are the RP2040, in [`rp2040`], and the RP2350 in [`rp2350`], of which
//! both cores, each a Cortex-M33 or a Hazard3, and some of the peripherals have
//! a model.
//!
//! Each chip needs its feature, `rp2040` or `rp2350`. None is on by default.

#![cfg_attr(
    not(all(feature = "rp2040", feature = "rp2350")),
    allow(
        dead_code,
        unused_macros,
        reason = "the shared modules have what only one of the chips uses"
    )
)]

#[cfg(feature = "rp2350")]
mod accessctrl;
mod adc;
pub mod blueprint;
#[cfg(feature = "rp2350")]
mod bootram;
#[cfg(all(test, any(feature = "rp2040", feature = "rp2350")))]
mod both;
mod brown_out;
mod bus;
mod busctrl;
#[cfg(feature = "rp2040")]
mod chip_reset;
mod clocks;
#[cfg(feature = "rp2350")]
mod coprocessors;
mod dma;
mod dreq;
#[cfg(feature = "rp2350")]
mod eppb;
#[cfg(all(test, feature = "rp2040"))]
mod fabric_tests;
#[cfg(feature = "rp2040")]
mod fixed;
mod i2c;
mod io_bank;
mod io_bank0;
mod io_qspi;
mod line;
#[cfg(feature = "rp2350")]
mod otp;
#[cfg(all(test, feature = "rp2040"))]
mod output_tests;
mod pad;
mod pads_bank0;
mod pads_qspi;
mod pio;
mod pll;
#[cfg(feature = "rp2350")]
mod powman;
#[cfg(feature = "rp2350")]
mod processor;
mod psm;
#[cfg(all(test, feature = "rp2040"))]
mod pull_tests;
mod pwm;
#[cfg(feature = "rp2350")]
mod qmi;
mod regulator;
mod reset;
mod resets;
mod rosc;
#[cfg(feature = "rp2040")]
pub mod rp2040;
#[cfg(feature = "rp2350")]
pub mod rp2350;
mod rtc;
#[cfg(feature = "rp2350")]
mod sha256;
mod sio;
mod spi;
#[cfg(feature = "rp2040")]
mod ssi;
mod syscfg;
mod sysinfo;
#[cfg(feature = "rp2040")]
mod tbman;
mod ticks;
mod timer;
#[cfg(feature = "rp2350")]
mod trng;
mod uart;
mod usb;
mod voltage_select;
mod wake;
mod watchdog;
#[cfg(feature = "rp2040")]
mod xip;
mod xip_ctrl;
mod xosc;

use microsim_core::chip::{DomainId, oscillator};
use microsim_core::param::Params;
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{InputId, NetId, Thresholds};
use microsim_core::sim::{self, Time};
use microsim_desc::{Chip, Error, Revision};

/// The descriptions of the chips this crate models, as the registry of
/// parts by name lists them.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[
    #[cfg(feature = "rp2040")]
    rp2040::description,
    #[cfg(feature = "rp2350")]
    rp2350::description,
];

/// The address space each peripheral's registers have (RP2040 datasheet
/// section 2.1.2): "Each peripheral register block is allocated 4 kB of
/// address space".
const BLOCK: u32 = 0x1000;

/// What a chip's peripherals share, owned by the chip.
///
/// The RP2350 has only some of the peripherals, and leaves the rest as after
/// reset.
#[derive(Clone)]
struct Shared {
    /// How many accesses the ports of the bus have had.
    accesses: busctrl::Accesses,
    /// The peripherals that RESETS holds in reset, by their bits in its
    /// RESET register.
    held: u32,
    /// The bits of the chip's RESETS.
    resets: &'static resets::Bits,
    /// The pads of the QSPI bank, in the order of [`pad::QSPI`].
    qspi: Box<[pad::Pad]>,
    /// The pads of the user bank, from GPIO0 on.
    bank0: Box<[pad::Pad]>,
    /// The VOLTAGE_SELECT of each bank.
    voltage_select: voltage_select::Settings,
    /// The oscillators and the clock generators.
    clocks: clocks::Tree,
    /// The nets of XIN and XOUT.
    crystal: oscillator::Pins,
    /// What XIN reads, for a clock that is driven into it.
    xin: InputId,
    /// The clock domains of `clk_peri`, one each for the UARTs and the SPIs, in
    /// the order of [`clocks::gates::PERI`]. The clock generators run them.
    clk_peri: [DomainId; 4],
    /// The clock domains of the peripherals that stand still without `clk_sys`.
    gated: Box<[clocks::gates::Gated]>,
    /// What each timer counts.
    timers: Box<[timer::Counter]>,
    /// When the RTC stops needing `clk_rtc`, or None while it is enabled:
    /// it needs it while it runs or a write is on its way to it.
    rtc_free_from: Option<Time>,
    /// When the RTC next requests its interrupt while the chip stands still, or
    /// the RP2350's always-on timer has its alarm, as worked out when that
    /// began.
    timer_wakes_at: Option<Time>,
    /// The banks with a pin that requests the wake from the DORMANT state, one
    /// bit each.
    pins_wake: u32,
    /// The net of the RUN pin.
    run: NetId,
    /// What the brown-out detector watches, while it is enabled.
    brown_out: Option<brown_out::Watch>,
    /// When RESETS last took IO_BANK0 and IO_QSPI out of reset.
    bank0_released: Time,
    qspi_released: Time,
    /// The UARTs that were enabled when their registers were last
    /// written, one bit each.
    uarts_enabled: u32,
    /// The SPIs that were enabled when their registers were last
    /// written, one bit each.
    spis_enabled: u32,
    /// The power-on state machine holds the SIO in reset.
    sio_held: bool,
    /// What WDSEL of the power-on state machine has the watchdog reset.
    watchdog_resets: psm::WatchdogResets,
    /// WDSEL of RESETS.
    resets_wdsel: u32,
    /// It is known from a chip what an access does that the datasheet says
    /// nothing of. It is for an RP2040.
    accesses_measured: bool,
    /// How often the power-on state machine has put the SIO into reset.
    sio_resets: u32,
    /// It holds processor 1 in reset, and how often it has put it there.
    core_1_held: bool,
    core_1_resets: u32,
    /// A channel of the DMA is busy.
    dma_busy: bool,
    /// The words that the FIFOs of each of the RP2350's PIO blocks have room
    /// for or hold, in the order of its DREQs: see [`dreq::Dreq::at_once`].
    pio_words: [[usize; 8]; 3],
    /// The clock domain of the USB controller, which the clock generators run
    /// while `clk_usb` is at 48 MHz.
    clk_usb: DomainId,
    /// The USB device was attached to the bus when its registers were last
    /// written.
    usb_attached: bool,
    /// The clock domain of the ADC, which the clock generators run while
    /// `clk_adc` is at 48 MHz.
    clk_adc: DomainId,
    /// The ADC was enabled when its registers were last written.
    adc_enabled: bool,
    /// What XIP_CTRL has for the XIP cache.
    cache: xip_ctrl::Cache,
    /// CTRL of the RP2350's XIP_CTRL.
    #[cfg(feature = "rp2350")]
    xip_ctrl: u32,
}

/// What is shared after reset between the peripherals that every chip has.
#[derive(Clone)]
struct Common {
    resets: &'static resets::Bits,
    clocks: clocks::Tree,
    /// The nets of XIN and XOUT, and what XIN reads.
    crystal: (oscillator::Pins, InputId),
    voltage_select: voltage_select::Settings,
    timers: Box<[timer::Counter]>,
    run: NetId,
}

/// The outputs of peripherals that the pads follow, nets inside the chip.
#[cfg(feature = "rp2040")]
#[derive(Clone, Copy)]
struct Outputs {
    /// The SSI's outputs for the QSPI bank's pads, in the order of
    /// [`pad::QSPI`].
    xip: [NetId; 6],
    /// The UARTs' transmit data and DREQs.
    uart: [uart::Outputs; 2],
    /// The PIO blocks' output levels and output enables.
    pio: [pio::Outputs<{ rp2040::GPIOS.len() }>; 2],
    /// The PWM's outputs.
    pwm: pwm::Outputs<{ pwm::RP2040_SLICES }>,
    /// The SPIs' outputs.
    spi: [spi::Outputs; 2],
    /// The I2Cs' SCL and SDA.
    i2c: [i2c::Outputs; 2],
    /// The clock outputs.
    clocks: [clocks::outputs::Wire; 4],
}

impl Shared {
    /// The state after reset with the pads `qspi` and `bank0`. The clock
    /// domains are for the chip to add.
    fn new(common: Common, qspi: Box<[pad::Pad]>, bank0: Box<[pad::Pad]>) -> Shared {
        let Common { resets, clocks, crystal: (crystal, xin), voltage_select, timers, run } =
            common;
        Shared {
            held: resets.all(),
            resets,
            qspi,
            bank0,
            voltage_select,
            clocks,
            crystal,
            xin,
            clk_peri: [DomainId::CHIP; 4],
            gated: [].into(),
            timers,
            rtc_free_from: Some(Time::ZERO),
            timer_wakes_at: None,
            pins_wake: 0,
            run,
            brown_out: None,
            bank0_released: Time::ZERO,
            qspi_released: Time::ZERO,
            uarts_enabled: 0,
            spis_enabled: 0,
            accesses: busctrl::Accesses::default(),
            sio_held: false,
            watchdog_resets: psm::WatchdogResets::default(),
            resets_wdsel: 0,
            accesses_measured: false,
            sio_resets: 0,
            core_1_held: false,
            core_1_resets: 0,
            dma_busy: false,
            pio_words: [pio::RESET_WORDS; 3],
            clk_usb: DomainId::CHIP,
            usb_attached: false,
            clk_adc: DomainId::CHIP,
            adc_enabled: false,
            cache: xip_ctrl::Cache::default(),
            #[cfg(feature = "rp2350")]
            xip_ctrl: qmi::ctrl::RESET,
        }
    }

    /// The state of an RP2040 after reset, with the QSPI bank's pads on `nets`
    /// and the user bank's on `gpios`, pulling as after reset, with the pins'
    /// `characteristics` and following `outputs`.
    #[cfg(feature = "rp2040")]
    fn rp2040(
        sim: &mut sim::Builder,
        (nets, gpios): ([NetId; 6], [NetId; 30]),
        characteristics: &pad::Characteristics,
        outputs: Outputs,
        common: Common,
    ) -> Shared {
        let Outputs { xip, uart, pio, pwm, spi, i2c, clocks } = outputs;
        let qspi: [pad::Pad; 6] = std::array::from_fn(|pin| {
            let signal = pad::Signal::Xip(xip[pin]);
            let named = (pad::QSPI[pin], nets[pin]);
            let kind = (&pad::RP2040, pad::RP2040.qspi_reset[pin]);
            pad::Pad::new(sim, named, characteristics, kind, signal)
        });
        let bank0: [pad::Pad; 30] = std::array::from_fn(|pin| {
            let signal = pad::Signal::of_gpio(pin, uart.map(|outputs| outputs.txd.0));
            let named = (pad::GPIOS[pin], gpios[pin]);
            let kind = (&pad::RP2040, pad::RP2040.gpio_reset);
            let mut pad = pad::Pad::new(sim, named, characteristics, kind, signal);
            let [pio0, pio1] = pio.map(|outputs| Some(outputs.nets(pin)));
            let (pwm, spi) = (Some(pwm.of_gpio(pin)), Some(pad::SpiSignal::of_gpio(pin, spi)));
            let i2c = Some(i2c::of_gpio(pin, i2c));
            let output = clocks::outputs::of_gpio(pin)
                .map(|index| pad::ClockSignal::Out(index, clocks[index].net));
            let clock = output.or_else(|| clocks::inputs::of_gpio(pin).map(pad::ClockSignal::In));
            (pad.pio, pad.pwm, pad.spi) = ([pio0, pio1, None], pwm, spi);
            (pad.i2c, pad.clock) = (i2c, clock);
            pad
        });
        let shared = Shared::new(common, Box::new(qspi), Box::new(bank0));
        Shared { accesses_measured: true, ..shared }
    }

    /// Have RESETS hold the peripherals `held` in reset, and no others.
    /// Pads have their control registers, their bank's VOLTAGE_SELECT and their
    /// registers in IO_BANK0 and IO_QSPI as after reset while those are held in
    /// reset.
    fn hold(&mut self, held: u32) {
        let resets = self.resets;
        let holds = |name| resets.has(held, name);
        self.held = held;
        self.voltage_select.bank0 &= !holds("PADS_BANK0");
        self.voltage_select.qspi &= !holds("PADS_QSPI");
        for (pads, pads_held, io_held) in [
            (&mut self.qspi, holds("PADS_QSPI"), holds("IO_QSPI")),
            (&mut self.bank0, holds("PADS_BANK0"), holds("IO_BANK0")),
        ] {
            for pad in pads {
                if pads_held {
                    pad.control_reset();
                }
                if io_held {
                    pad.io = pad::IO_RESET;
                }
            }
        }
    }

    /// Have every pin driven as its pad says.
    fn settle(cx: &mut BusCx) {
        for pin in 0..cx.shared::<Shared>().qspi.len() {
            let pad = cx.shared::<Shared>().qspi[pin];
            pad.settle(cx);
        }
        for pin in 0..cx.shared::<Shared>().bank0.len() {
            let pad = cx.shared::<Shared>().bank0[pin];
            pad.settle(cx);
        }
    }

    /// Have every pin driven as its pad says, those too that are already.
    ///
    /// A chip whose supply returns has the drivers that its reset says nothing
    /// of drive what they did before.
    fn settle_all(cx: &mut BusCx) {
        let Shared { qspi, bank0, .. } = cx.shared::<Shared>();
        let drives = qspi.iter().chain(bank0).flat_map(|pad| pad.drives(cx.nets));
        for (driver, drive) in drives.collect::<Vec<_>>() {
            cx.pass_on(driver, drive);
        }
    }
}

/// The frequency in Hz of an oscillator after reset, for the chip being built,
/// which `chip` describes, with the chip's `params`: the parameter `symbol`.
fn oscillator_hz(
    chip: &Chip,
    params: &Params,
    symbol: &str,
    sim: &sim::Builder,
) -> Result<u64, String> {
    let found = chip.parameters.iter().find(|parameter| parameter.symbol == symbol);
    let Some(found) = found.filter(|parameter| parameter.frequency().is_some()) else {
        return Err(format!("its description needs a checked parameter {symbol}, a frequency"));
    };
    match found.frequency_in(params, sim, sim.component())?.as_hz() {
        0 => Err(format!("parameter {symbol}: an oscillator does not run at 0 Hz")),
        hz => Ok(hz),
    }
}

/// The characteristics of the digital pins of the chip being built, which
/// `chip` describes, with the chip's `params`. The pins `pulled` have pulls.
fn characteristics(
    chip: &Chip,
    params: &Params,
    pulled: &[String],
    sim: &sim::Builder,
) -> Result<pad::Characteristics, String> {
    if chip.thresholds.is_empty() {
        return Err("its description gives no input thresholds".into());
    }
    if let Some(given) = chip.thresholds.iter().find(|given| !given.checked) {
        return Err(format!("its thresholds from {} V are not checked", given.vcc));
    }
    let component = sim.component();
    let outputs = chip.checked_outputs()?;
    let pad_drivers = microsim_desc::PadDrivers::new(
        ["RPU", "RPD"],
        pulled,
        &outputs,
        &chip.parameters,
        params,
        sim,
        component,
    )?;
    let xin_thresholds = xin_thresholds(chip)?;
    let low = chip.alternative_thresholds.get("VOLTAGE_SELECT").map_or(&[][..], |low| &low[..]);
    if low.is_empty() || low.iter().any(|given| !given.checked) {
        return Err("its description needs checked thresholds of VOLTAGE_SELECT".into());
    }
    let low_thresholds = low.iter().map(microsim_desc::Thresholds::by_supply).collect();
    let thresholds = chip.thresholds.iter().map(microsim_desc::Thresholds::by_supply).collect();
    Ok(pad::Characteristics { thresholds, low_thresholds, xin_thresholds, pad_drivers })
}

/// The thresholds of XIN, by the supply voltage, for a clock on it.
fn xin_thresholds(chip: &Chip) -> Result<Vec<(f64, Thresholds)>, String> {
    let xin = chip.pads.iter().find(|pad| pad.name == "XIN");
    let xin = xin.map_or(&[][..], |pad| &pad.thresholds);
    if xin.is_empty() || xin.iter().any(|given| !given.checked) {
        return Err("its description needs checked thresholds of XIN".into());
    }
    Ok(xin.iter().map(microsim_desc::Thresholds::by_supply).collect())
}

/// The silicon revision `name` of `chip`.
fn revision(chip: &'static Chip, name: &str) -> Result<&'static Revision, SetupError> {
    let Chip { name: chip, revisions, .. } = chip;
    revisions.iter().find(|revision| revision.name == name).ok_or_else(|| {
        let known = revisions.iter().map(|revision| &revision.name[..]);
        SetupError::unknown(chip, Item::Revision, name, known)
    })
}

/// The silicon revision that `chip` is built as: `asked`, or the one that `rom`
/// is of, or else the last. Why the boot ROM is not the chip's, if it is not.
///
/// Raspberry Pi's has 'M', 'u' and `magic` at 0x10, and its version at 0x13,
/// which is the revision's number.
fn revision_built(
    chip: &'static Chip,
    asked: Option<&'static Revision>,
    rom: &[u8],
    magic: u8,
) -> Result<&'static Revision, String> {
    let revisions = &chip.revisions;
    let of_rom = match rom.get(0x10..0x14) {
        Some(&[b'M', b'u', given, version]) if given == magic => {
            let of = revisions.iter().find(|revision| revision.number == version.into());
            Some(of.ok_or(format!("its boot ROM is of version {version}, which no chip has"))?)
        }
        _ => None,
    };
    if let (Some(rom), Some(chip)) = (of_rom, asked)
        && rom != chip
    {
        return Err(format!("its boot ROM is a {}'s, and the chip a {}", rom.name, chip.name));
    }
    let built = asked.or(of_rom).or(revisions.last());
    built.ok_or("its description lists no silicon revisions".into())
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_arm::scs::exception::IRQ0;
    use microsim_core::chip::oscillator::{self, Pins};
    use microsim_core::param::Param;
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::Crystal;
    use microsim_core::units::{Capacitance, Frequency};
    use microsim_core::{Component, ComponentFault, Fault};

    use crate::rp2040::{Config, device};

    /// The fault `fault` in U1, the RP2040 under test.
    pub(crate) fn in_u1(fault: ComponentFault) -> Fault {
        let component = Component { reference: "U1".into(), value: Some("RP2040".into()) };
        Fault::Component { component, fault }
    }

    /// What an RP2040 with `rom` as its boot ROM is built from, with its ring
    /// oscillator at the nominal 6.5 MHz, so that tests know its times.
    ///
    /// Core 1 stays in reset, as the tests' ROMs are for core 0.
    pub(crate) fn config(rom: &[u8]) -> Config {
        Config::new(device(), rom).param("fROSC", Param::Typical).unwrap().core_1_held()
    }

    /// An RP2040 with [`rom`] as its boot ROM.
    pub(crate) fn chip() -> Standalone {
        Standalone::new(config(&rom())).unwrap()
    }

    /// An RP2040 on a board with a 12 MHz crystal, as "the Hardware
    /// design with RP2040 uses" (datasheet section 2.16.1). Its ROM runs
    /// a loop of two instructions, so that time passes.
    pub(crate) fn chip_with_crystal() -> Standalone {
        chip_with(Crystal::new(Frequency::from_mhz(12)))
    }

    /// [`chip_with_crystal`] with another `crystal`.
    pub(crate) fn chip_with(crystal: Crystal) -> Standalone {
        // nop, and a branch back to it.
        let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
        let mut chip = Standalone::new(config(&rom)).unwrap();
        crystal_add(&mut chip, crystal);
        chip
    }

    /// Put `crystal` on the board as Y1, between XIN and XOUT, with load
    /// capacitors of 15 pF.
    pub(crate) fn crystal_add(chip: &mut Standalone, crystal: Crystal) {
        let [input, output] = crate::rp2040::CRYSTAL.map(|pin| chip.pad(pin).unwrap());
        let pins = Pins { input, output, ground: chip.rails.gnd };
        let mut y1 = chip.sim.component_build("Y1", None);
        oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(15));
    }

    /// [`chip_with_crystal`] with its crystal oscillator stable, after a
    /// start-up delay of 256 periods, and the PLLs out of reset.
    pub(crate) fn chip_with_xosc() -> Standalone {
        let mut chip = chip_with_crystal();
        chip.write(0x4002_400C, Size::Word, 1).unwrap();
        chip.write(0x4002_4000, Size::Word, 0xFAB_AA0).unwrap();
        let start = chip.now();
        chip.advance_to(start + microsim_core::sim::Time::from_us(22)).unwrap();
        release(&mut chip, "PLL_SYS");
        release(&mut chip, "PLL_USB");
        chip
    }

    /// Wait until a PLL that has just been powered up is locked.
    pub(crate) fn pll_lock(chip: &mut Standalone) {
        let locked = chip.now() + crate::pll::LOCK_TIME;
        chip.advance_to(locked + microsim_core::sim::Time::from_us(1)).unwrap();
    }

    /// An RP2040 with [`rom`] as its boot ROM, on a board with a W25Q16JV
    /// that holds `image`, wired as on a Raspberry Pi Pico.
    ///
    /// The flash's DO, on SD1, floats while the flash is not selected or
    /// takes in an instruction, and the SSI samples it all the same. The
    /// board allows that.
    pub(crate) fn chip_with_flash(image: &[u8]) -> Standalone {
        chip_with_flash_running(image, &[])
    }

    /// As [`chip_with_flash`], with `program` at the reset vector of the
    /// boot ROM.
    pub(crate) fn chip_with_flash_running(image: &[u8], program: &[u8]) -> Standalone {
        chip_with_flash_of(image, config(&rom_with(program)))
    }

    /// As [`chip_with_flash`], with the chip that `config` has.
    pub(crate) fn chip_with_flash_of(image: &[u8], config: Config) -> Standalone {
        use microsim_arm::mcu::Mcu;
        use microsim_core::FindingKind;
        use microsim_core::sim::Sim;
        use microsim_parts::memory::w25q16jv::{self, Part, Pins, Timing};

        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let nets = crate::rp2040::PINS.map(|name| sim.net_add(name));
        let [clk, cs, di, r#do, wp, hold] = nets;
        let pins = Pins { cs, clk, di, r#do, wp, hold };
        let u2 = sim.component_add("U2", Some("W25Q16JV"));
        sim.rails_set(u2, rails);
        w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, Timing::MAX_3V0, image);
        sim.allow_on(FindingKind::FloatingInput, r#do);
        let mut chip = Mcu::builder("U1", config);
        for (name, net) in crate::rp2040::PINS.into_iter().zip(nets) {
            chip = chip.pad(name, net);
        }
        let id = chip.rails(rails).build(&mut sim).unwrap();
        Standalone { sim, id, rails }
    }

    /// Deassert the reset of the peripheral called `name`.
    pub(crate) fn release(chip: &mut Standalone, name: &str) {
        let bit = crate::resets::RP2040.bit(name).expect("the reset controller has the peripheral");
        chip.write(0x4000_C000 + 0x3000, Size::Word, bit).unwrap();
    }

    /// Assert that the peripheral called `name` requests the interrupt
    /// `number`, and no longer does once RESETS has put it into reset.
    pub(crate) fn assert_drops_its_interrupt(chip: &mut Standalone, name: &str, number: u32) {
        let run = |chip: &mut Standalone, cycles| {
            let to = chip.time_of_cycle(chip.cycles() + cycles);
            chip.advance_to(to).unwrap();
        };
        run(chip, 4);
        assert!(chip.cpu.scs.is_pending(IRQ0 + number), "{name}");
        let bit = crate::resets::RP2040.bit(name).expect("the reset controller has the peripheral");
        chip.write(0x4000_C000 + 0x2000, Size::Word, bit).unwrap();
        run(chip, 1);
        // NVIC_ICPR. The interrupt would be pending again if it were still
        // requested.
        let cycle = chip.cycles();
        chip.cpu.scs.write(0x280, 1 << number, cycle, 0).unwrap();
        run(chip, 4);
        assert!(!chip.cpu.scs.is_pending(IRQ0 + number), "{name}");
    }

    /// A boot ROM image with a vector table and nothing else: the stack at
    /// the top of the SRAM and the reset vector at 0x100.
    pub(crate) fn rom() -> Vec<u8> {
        let mut rom = vec![0; 0x4000];
        rom[..4].copy_from_slice(&0x2004_2000u32.to_le_bytes());
        rom[4..8].copy_from_slice(&0x0000_0101u32.to_le_bytes());
        rom
    }

    /// [`rom`] with `program` at the reset vector.
    pub(crate) fn rom_with(program: &[u8]) -> Vec<u8> {
        let mut rom = rom();
        rom[0x100..0x100 + program.len()].copy_from_slice(program);
        rom
    }

    /// An RP2040 whose boot ROM is [`rom`] with `program` at the reset
    /// vector.
    pub(crate) fn chip_running(program: &[u8]) -> Standalone {
        Standalone::new(config(&rom_with(program))).unwrap()
    }

    /// As [`chip_running`], but with both cores running the program.
    pub(crate) fn both_running(program: &[u8]) -> Standalone {
        let config = Config::new(device(), &rom_with(program));
        Standalone::new(config.param("fROSC", Param::Typical).unwrap()).unwrap()
    }

    pub(crate) use crate::both::code;
}
