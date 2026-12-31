//! What the test modules share: chips with a program in their flash, and
//! runs to a point in the program.

use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::chip::{self, BuildError, Machine};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::SetupError;
use microsim_core::sim::net::{
    Crystal, Drive, DriverId, Electrical, Element, NetId, Rails, SourceId,
};
use microsim_core::sim::{Id, Measured, Sim};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_AVR, elf_parse, elf_symbol};
use microsim_parts::clock::oscillator;

use crate::asm::Asm;
#[cfg(feature = "rc")]
use crate::chip::reduced;
use crate::chip::{Config, Mcu, Standalone, Stop};
#[cfg(feature = "rc")]
use crate::cpu::Reduced;
use crate::cpu::{AvrCpu, Classic, InstructionSet};
use crate::device::{Device, Pin, SignalPin};
use crate::{atmega48, atmega328p};

/// fWDT, the frequency of the watchdog oscillator, typical in every AVR's
/// description.
pub const WATCHDOG_HZ: u64 = 128_000;

/// The fault a run stops with where U1, the chip under test named `chip`,
/// faults with `fault`.
pub fn in_u1(chip: &str, fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some(chip.into()) };
    Fault::Component { component, fault }
}

/// The fault a run stops with where U1, the ATmega328P that most tests
/// build, faults with `fault`.
pub fn in_atmega328p(fault: ComponentFault) -> Fault {
    in_u1("ATmega328P-AU", fault)
}

/// The fault a chip stops with where its peripheral `peripheral` raises
/// `fault`.
pub fn in_peripheral(peripheral: &str, fault: PeripheralFault) -> ComponentFault {
    ComponentFault::Peripheral { peripheral: peripheral.into(), fault }
}

/// A chip of `config` and the crystal that its board has, for a test to build.
/// Its methods set up the chip, as those of [`Config`] do.
#[derive(Clone, Debug)]
pub struct Board {
    pub config: Config,
    pub crystal: Option<Crystal>,
    /// The crystal has no load capacitors.
    pub without_load: bool,
    /// The frequency of an oscillator on XTAL1.
    pub external: Option<u64>,
    /// AREF is on a net of the board's, named AREF, rather than left open.
    pub aref: bool,
}

impl From<Config> for Board {
    fn from(config: Config) -> Board {
        Board { config, crystal: None, without_load: false, external: None, aref: false }
    }
}

impl Board {
    /// A board with a `device` as it is shipped, whose RC oscillator runs at
    /// its nominal frequency, so that tests know its times.
    pub fn new(device: &'static Device) -> Board {
        Config::new(device).param("fRC", Param::Typical).unwrap().into()
    }

    fn with(self, set: impl FnOnce(Config) -> Config) -> Board {
        Board { config: set(self.config), ..self }
    }

    /// Put a crystal of `hz` between XTAL1 and XTAL2, with its load capacitors.
    pub fn crystal(self, hz: u64) -> Board {
        Board { crystal: Some(Crystal::new(Frequency::from_hz(hz))), ..self }
    }

    /// Put `crystal` between XTAL1 and XTAL2, without load capacitors.
    pub fn crystal_alone(self, crystal: Crystal) -> Board {
        Board { crystal: Some(crystal), without_load: true, ..self }
    }

    #[track_caller]
    pub fn fuse(self, name: &str, value: u8) -> Board {
        self.with(|config| config.fuse(name, value))
    }

    #[track_caller]
    pub fn program(self, name: &str) -> Board {
        self.with(|config| config.program(name))
    }

    #[track_caller]
    pub fn unprogram(self, name: &str) -> Board {
        self.with(|config| config.unprogram(name))
    }

    #[track_caller]
    pub fn fuses(self, bytes: &[u8]) -> Board {
        self.with(|config| config.fuses(bytes))
    }

    /// Drive XTAL1 with an oscillator of `hz` on the chip's supply, in place of
    /// any crystal.
    pub fn external_clock(self, hz: u64) -> Board {
        Board { external: Some(hz), crystal: None, ..self }
    }

    /// Put AREF on a net of the board's, named AREF, that [`aref`] finds.
    pub fn aref(self) -> Board {
        Board { aref: true, ..self }
    }

    pub fn skip_start_up(self) -> Board {
        self.with(Config::skip_start_up)
    }

    pub fn calibration(self, byte: u8) -> Board {
        self.with(|config| config.calibration(byte))
    }

    pub fn temperature(self, celsius: impl Into<Measured<f64>>) -> Board {
        self.with(|config| config.temperature(celsius))
    }

    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Board, SetupError> {
        Ok(Board { config: self.config.param(symbol, value)?, ..self })
    }

    pub fn params(self, param: Param) -> Board {
        self.with(|config| config.params(param))
    }

    /// The chip, with the crystal or the oscillator placed after it.
    pub fn build(self) -> Result<Standalone, BuildError> {
        self.build_in(Sim::new())
    }

    /// The chip as [`Board::build`] has it, in the simulation `sim`.
    pub fn build_in(self, sim: Sim) -> Result<Standalone, BuildError> {
        self.core_build::<Classic>(sim)
    }

    /// The same with the core that runs the instruction set `S`.
    pub fn core_build<S: InstructionSet>(
        self,
        sim: Sim,
    ) -> Result<chip::Standalone<AvrCpu<S>>, BuildError> {
        let device = self.config.device;
        let aref = device.supplies.iter().find(|supply| supply.name == "AREF");
        let aref = aref.filter(|_| self.aref).map(|supply| supply.pin.clone());
        let mut mcu = chip::Standalone::within(sim, self.config, |sim, _, chip| match aref {
            Some(pin) => chip.supply(pin, sim.nets_mut().add("AREF")),
            None => chip,
        })?;
        if let Some(crystal) = self.crystal {
            let pins = crystal_pins(&mcu.sim, mcu.id, device);
            let mut y1 = mcu.sim.component_build("Y1", None);
            if self.without_load {
                y1.element_add(Element::Crystal { ends: [pins.input, pins.output], crystal });
            } else {
                crystal_add(&mut y1, pins, crystal, LOAD);
            }
        }
        if let Some(hz) = self.external {
            let xtal1 = pin_net(&mcu.sim, mcu.id, device.xtal1, "XTAL1");
            let mut x1 = mcu.sim.component_build("X1", None).on(mcu.rails);
            oscillator::add(&mut x1, xtal1, Frequency::from_hz(hz));
        }
        Ok(mcu)
    }

    /// The frequency the chip starts at, or why it is not built or does not
    /// start.
    pub fn starts_at(self) -> Result<u64, String> {
        let mut mcu = self.build().map_err(|error| match error {
            BuildError::Config { why, .. } => why,
            error => error.to_string(),
        })?;
        mcu.start().map_err(|fault| fault.to_string())?;
        Ok(mcu.chip.clock().hz())
    }
}

/// The net of AREF of `mcu`, a `device`, which a board puts the pin on with
/// [`Board::aref`].
pub fn aref(mcu: &Standalone, device: &Device) -> NetId {
    let aref = device.supplies.iter().find(|supply| supply.name == "AREF");
    let pin = &aref.expect("the chip has AREF").pin;
    mcu.sim.get(mcu.id).supply(pin).expect("AREF is on a net")
}

/// A board without a chip, with a crystal of `hz` between the pins of an
/// oscillator.
pub fn crystal_board(hz: u64) -> (Sim, Pins) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let [input, output] = ["XTAL1", "XTAL2"].map(|name| sim.net_add(name));
    let pins = Pins { input, output, ground: rails.gnd };
    let mut y1 = sim.component_build("Y1", None);
    crystal_add(&mut y1, pins, Crystal::new(Frequency::from_hz(hz)), LOAD);
    (sim, pins)
}

/// The load capacitors of the tests' crystals. DS40002061B table 9-3 recommends
/// 12 to 22 pF.
const LOAD: Capacitance = Capacitance::from_pf(22);

/// The net of `pin` of the chip `id`, which carries `signal`.
fn pin_net<S: InstructionSet>(
    sim: &Sim,
    id: Id<Machine<AvrCpu<S>>>,
    pin: SignalPin,
    signal: &str,
) -> NetId {
    let on_port = pin.on_port().map(|Pin { port, bit }| format!("P{port}{bit}"));
    sim.get(id).pad(on_port.as_deref().unwrap_or(signal)).unwrap()
}

/// XTAL1 and XTAL2 of the chip `id`.
fn crystal_pins<S: InstructionSet>(sim: &Sim, id: Id<Machine<AvrCpu<S>>>, device: &Device) -> Pins {
    let xtal2 = device.xtal2.expect("the chip has a crystal oscillator");
    let input = pin_net(sim, id, device.xtal1, "XTAL1");
    let output = pin_net(sim, id, xtal2, "XTAL2");
    let ground = sim.rails(sim.component_of(id.device())).unwrap().gnd;
    Pins { input, output, ground }
}

/// Put a crystal of `hz` between XTAL1 and XTAL2 of the chip `id`, with its
/// load capacitors, as the component Y1.
pub fn crystal_place(sim: &mut Sim, id: Id<Mcu>, device: &Device, hz: u64) {
    let pins = crystal_pins(sim, id, device);
    let mut y1 = sim.component_build("Y1", None);
    crystal_add(&mut y1, pins, Crystal::new(Frequency::from_hz(hz)), LOAD);
}

/// A `device` on a crystal of `hz`, with the fuses set to run from it
/// undivided: the full swing crystal oscillator (DS40002061B table 9-5)
/// and CKDIV8 unprogrammed. It runs its first instruction at power-on, so
/// that tests count cycles from there.
pub fn crystal_for(device: &'static Device, hz: u64) -> Board {
    Board::new(device).crystal(hz).fuse("CKSEL", 0b0111).unprogram("CKDIV8").skip_start_up()
}

/// An ATmega328P whose description has no watchdog.
pub fn without_watchdog() -> &'static Device {
    let mut chip = atmega48::atmega328p().unwrap();
    chip.peripherals.retain(|peripheral| peripheral.name != "WDT");
    Box::leak(Box::new(Device::new(&chip, atmega328p::PART).unwrap()))
}

/// An ATmega328P whose description has no pages of the flash, and which so has
/// no self-programming.
pub fn without_self_programming() -> &'static Device {
    let pages = "page_words = 64\nnrww_words = 2048\nspm_lock_bits = 0x3F\n";
    assert_eq!(atmega48::ATMEGA328P.matches(pages).count(), 1);
    let chip = atmega48::chip(&atmega48::ATMEGA328P.replace(pages, "")).unwrap();
    Box::leak(Box::new(Device::new(&chip, atmega328p::PART).unwrap()))
}

/// What a chip of `config` on a supply of `supply` volts reads PD2 as in
/// PIND, where a part on a supply of `pin` volts drives it high: the bit,
/// and the findings on the pin. The supplies share their GND, and the chip's
/// may be outside its operating range, or too low for its clock. Its brown-out
/// detector is off.
pub fn pd2_read(config: impl Into<Board>, supply: f64, pin: f64) -> (bool, Vec<FindingKind>) {
    // PIND is at I/O address 0x09 on every chip here: DS40002061B section
    // 14.4.10, Atmel-7766J section 10.4.12.
    let mut mcu = build_for(config.into().fuse("BODLEVEL", 0b111), |a| {
        a.input(20, 0x09).halt();
    });
    let pd2 = mcu.pad("PD2").unwrap();
    let (output, _) = part_on(&mut mcu, supply, pin, "PD2");
    mcu.drive(output, Drive::High);
    mcu.sim.allow(FindingKind::UnknownInput);
    mcu.sim.allow(FindingKind::FloatingInput);
    mcu.sim.allow(FindingKind::SupplyRange);
    mcu.sim.allow(FindingKind::SpeedGrade);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let on_pin = mcu.sim.findings().iter().filter(|finding| finding.net == Some(pd2));
    let findings = on_pin.map(|finding| finding.kind).collect();
    (mcu.cpu.r[20] & 1 << 2 != 0, findings)
}

/// Put `mcu` on a supply of `supply` volts, and a part on a supply of
/// `part` volts, which shares its GND, with a driver on the chip's pin
/// `pin` that drives it low: the driver, and the source of the part's
/// supply.
pub fn part_on(mcu: &mut Standalone, supply: f64, part: f64, pin: &str) -> (DriverId, SourceId) {
    let rails = mcu.rails;
    mcu.volts_set(supply);
    let on = Rails { vcc: mcu.sim.net_add("PART VCC"), gnd: rails.gnd };
    let source = mcu.sim.source_add(on.vcc, on.gnd, part);
    let net = mcu.pad(pin).unwrap();
    let output =
        mcu.sim.component_build("U2", None).on(on).driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(output, Drive::Low);
    (output, source)
}

/// Put `mcu` on a supply of `supply` volts, and a part on rails `low` and
/// `high` volts above the chip's GND, with a driver on the chip's pin `pin`
/// that drives it high: the driver.
pub fn part_between(mcu: &mut Standalone, supply: f64, low: f64, high: f64, pin: &str) -> DriverId {
    let rails = mcu.rails;
    mcu.volts_set(supply);
    let on = Rails { vcc: mcu.sim.net_add("PART VCC"), gnd: mcu.sim.net_add("PART GND") };
    mcu.sim.source_add(on.gnd, rails.gnd, low);
    mcu.sim.source_add(on.vcc, rails.gnd, high);
    let net = mcu.pad(pin).unwrap();
    let output =
        mcu.sim.component_build("U2", None).on(on).driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(output, Drive::High);
    output
}

/// An ATmega328P on a crystal of `hz`, as [`crystal_for`] sets it up.
pub fn crystal(hz: u64) -> Board {
    crystal_for(atmega328p::device(), hz)
}

/// The bytes of flash that hold what `program` writes with the builder.
pub fn flash(program: impl FnOnce(&mut Asm)) -> Vec<u8> {
    let mut asm = Asm::new();
    program(&mut asm);
    bytes(&asm.words)
}

fn bytes(words: &[u16]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

/// A chip of `config` with `bytes` at the start of its flash.
fn with_flash(config: impl Into<Board>, bytes: &[u8]) -> Standalone {
    let mut mcu = config.into().build().unwrap();
    mcu.mem.flash_load(0, bytes).unwrap();
    mcu
}

/// An ATmega328P at 16 MHz with `words` at the start of its flash.
pub fn mcu_with(words: &[u16]) -> Standalone {
    with_flash(crystal(16_000_000), &bytes(words))
}

/// An ATmega328P at 16 MHz with what `program` writes with the builder.
pub fn build(program: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(crystal(16_000_000), program)
}

/// A chip of `config` with what `program` writes with the builder.
pub fn build_for(config: impl Into<Board>, program: impl FnOnce(&mut Asm)) -> Standalone {
    with_flash(config, &flash(program))
}

/// The same with the reduced core.
#[cfg(feature = "rc")]
pub fn reduced_build_for(
    config: impl Into<Board>,
    program: impl FnOnce(&mut Asm),
) -> reduced::Standalone {
    let mut mcu = config.into().core_build::<Reduced>(Sim::new()).unwrap();
    mcu.mem.flash_load(0, &flash(program)).unwrap();
    mcu
}

/// An ATmega328P at 16 MHz with the program of an ELF file.
pub fn elf_load(elf: &[u8]) -> Standalone {
    elf_load_for(crystal(16_000_000), elf)
}

/// A chip of `config` with the program of an ELF file.
pub fn elf_load_for(config: impl Into<Board>, elf: &[u8]) -> Standalone {
    let mut mcu = config.into().build().unwrap();
    mcu.load(&elf_parse(elf, EM_AVR).unwrap()).unwrap();
    mcu
}

/// Pull D- of a USB device down, as the host on its bus does.
pub fn dm_pull_down(mcu: &mut Standalone) {
    let dm = mcu.pad("DM").unwrap();
    let mut part = mcu.sim.component_build("J1", None).on(mcu.rails);
    let driver = part.driver_add(dm, Electrical::PLACEHOLDER);
    part.drive(driver, Drive::PullDown);
}

/// The bytes at the start of flash that the program of an ELF file holds.
pub fn elf_flash(elf: &[u8]) -> Vec<u8> {
    let segments = elf_parse(elf, EM_AVR).unwrap();
    segments.into_iter().find(|segment| segment.addr == 0).unwrap().data
}

/// The word address of the label `name` in the program of an ELF file.
pub fn label(elf: &[u8], name: &str) -> u16 {
    // Where avr-gcc links data memory. Flash is below it.
    const DATA_IN_ELF: u32 = 0x80_0000;
    let address = elf_symbol(elf, EM_AVR, name).unwrap();
    // Symbols in flash have byte addresses, and the program counter counts
    // words.
    assert!(address < DATA_IN_ELF && address.is_multiple_of(2), "`{name}` is not in flash");
    (address / 2) as u16
}

/// Run to the halt instruction and return the cycles used, including the
/// two cycles of the halting jump itself.
pub fn run_to_halt<S: InstructionSet>(mcu: &mut chip::Standalone<AvrCpu<S>>) -> u64 {
    assert_eq!(mcu.run(100_000_000), Ok(Stop::Halted));
    mcu.cycles()
}

/// Step until the program counter is next at `pc`, a word address, and
/// return the cycles then. At least one instruction runs, so a chip that is
/// at `pc` already runs until it comes back.
pub fn step_to<S: InstructionSet>(mcu: &mut chip::Standalone<AvrCpu<S>>, pc: u16) -> u64 {
    for _ in 0..100_000 {
        mcu.step().unwrap();
        if mcu.cpu.pc == u32::from(pc) {
            return mcu.cycles();
        }
    }
    panic!("never reached {pc:#x}");
}
