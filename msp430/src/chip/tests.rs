//! The MSP430G2553 through its bus: its memories, its peripherals without
//! models, its SFRs, its clock and its resets.
//!
//! Programs are written with `msp430_asm!`, which puts them at 0C000h, the
//! start of the G2553's flash, and points the reset vector there.

use std::sync::OnceLock;

use microsim_asm::msp430_asm;
use microsim_core::chip::BuildError;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Crystal;
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_desc::{Chip, Limits};
use microsim_loader::{EM_MSP430, LoadError, Segment, elf_parse};
use microsim_parts::passive::crystal;

use super::{Config, Mcu, Standalone};
use crate::msp430g2553::device;
use crate::sfr::{IE1, IE2, IFG1, IFG2, Sfr, Shared, ifg1};

/// The most cycles a test program runs.
pub(crate) const MAX_CYCLES: u64 = 10_000;

/// The part that the tests build, in the LaunchPad's package.
pub(crate) const PART: &str = "MSP430G2553IN20";

/// The DCO's frequency after reset that the tests build the chip with.
const HZ: u64 = 1_000_000;

/// The symbol of the DCO's frequency after reset.
const FDCO: &str = "fDCO(7,3)";

/// The G2553, running its first instruction at power-on.
pub(crate) fn config() -> Config {
    let config = Config::new(device()).part(PART).params(Param::Typical).skip_start_up();
    config.param(FDCO, Frequency::from_hz(HZ)).unwrap()
}

/// The chip `config` builds, on its own, with RST/NMI on VCC, as a board
/// with the pull-up that SLAU144K table 2-3 asks for has it.
pub(crate) fn standalone(config: Config) -> Result<Standalone, BuildError> {
    standalone_in(Sim::new(), config)
}

/// The same in `sim`, for a config with something of it.
pub(crate) fn standalone_in(sim: Sim, config: Config) -> Result<Standalone, BuildError> {
    Standalone::within(sim, config, |_, rails, chip| chip.pad("RST", rails.vcc))
}

/// The G2553 with `elf` loaded, running its first instruction at power-on.
pub(crate) fn chip(elf: &[u8]) -> Standalone {
    let mut mcu = standalone(config()).unwrap();
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    mcu
}

/// A 32768 Hz watch crystal that starts up in `start_up`. SLAS735J "Crystal
/// Oscillator, XT1, Low-Frequency Mode".
pub(crate) fn crystal_watch(start_up: Time) -> Crystal {
    Crystal { start_up: Some(start_up), ..Crystal::new(Frequency::from_hz(32_768)) }
}

/// Put `crystal` on the board as Y1, between XIN and XOUT, P2.6 and P2.7.
/// SLAS735J table 2.
pub(crate) fn crystal_place(mcu: &mut Standalone, crystal: Crystal) {
    let ends = ["P2.6", "P2.7"].map(|pin| mcu.pad(pin).unwrap());
    crystal::add(&mut mcu.sim.component_build("Y1", None), ends, crystal);
}

/// The fault of U1, the chip under test.
pub(crate) fn of_u1(fault: Fault) -> ComponentFault {
    let Fault::Component { component, fault } = fault else { panic!("not U1's: {fault}") };
    assert_eq!(component.reference, "U1");
    fault
}

/// The fault that the program `elf` stops with.
pub(crate) fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(chip(elf).run(MAX_CYCLES).unwrap_err())
}

/// `fault` in `peripheral`, as the chip names it.
pub(crate) fn named(peripheral: &str, fault: PeripheralFault) -> ComponentFault {
    ComponentFault::Peripheral { peripheral: peripheral.into(), fault }
}

/// Run the program to its end, the `jmp .` it loops on, for
/// [`MAX_CYCLES`], which the watchdog takes longer than to reset the chip.
/// With the watchdog stopped, nothing more happens then.
pub(crate) fn finish(mcu: &mut Standalone) {
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    let pc = mcu.cpu.cpu.registers().pc();
    assert_eq!(mcu.mem.peek(pc.into()), Some(0xFF), "a JMP . at {pc:#06x}");
    assert_eq!(mcu.mem.peek(u32::from(pc) + 1), Some(0x3F), "a JMP . at {pc:#06x}");
}

/// The chip after it ran `elf` to its end.
pub(crate) fn run(elf: &[u8]) -> Standalone {
    let mut mcu = chip(elf);
    finish(&mut mcu);
    mcu
}

/// Register `n` of the core.
pub(crate) fn r(mcu: &Standalone, n: usize) -> u16 {
    mcu.cpu.cpu.registers().r[n]
}

// ---- memories ----

/// 512 bytes of RAM from 0200h to 03FFh. SLAS735J table 8.
#[test]
fn firmware_runs_from_flash_and_keeps_its_data_in_ram() {
    let mcu = run(msp430_asm!(
        "mov #0x0400, sp
         mov #0x1234, &0x0200
         mov #0x5678, &0x03fe
         jmp ."
    ));
    let bytes = [0x0200, 0x0201, 0x03FE, 0x03FF].map(|addr| mcu.mem.peek(addr));
    assert_eq!(bytes, [Some(0x34), Some(0x12), Some(0x78), Some(0x56)]);
    assert_eq!(mcu.mem.peek(0x0400), None);
}

/// Neither memory nor a register is at 0400h, nor at 0004h among the
/// peripherals' addresses. SLAS735J tables 8 and 15.
#[test]
fn a_data_access_where_nothing_is_faults_with_the_address() {
    let at = |addr| ComponentFault::BadDataAddress { addr };
    assert_eq!(fault(msp430_asm!("mov &0x0400, r5\n jmp .")), at(0x0400));
    assert_eq!(fault(msp430_asm!("mov r5, &0x0400\n jmp .")), at(0x0400));
    assert_eq!(fault(msp430_asm!("mov.b &0x0004, r5\n jmp .")), at(0x0004));
    assert_eq!(fault(msp430_asm!("mov &0x8000, r5\n jmp .")), at(0x8000));
}

/// SRAM powers up holding no known value.
#[test]
fn a_read_of_ram_that_nothing_has_written_is_a_finding() {
    let ComponentFault::Finding { kind, by, .. } = fault(msp430_asm!("mov &0x0200, r5\n jmp ."))
    else {
        panic!("not a finding");
    };
    assert_eq!((kind, by), (FindingKind::UnwrittenMemory, "the MSP430 core"));
}

/// A byte written is known, and the other byte of its word is not.
#[test]
fn a_word_of_ram_with_one_byte_written_is_a_finding() {
    let ComponentFault::Finding { kind, .. } =
        fault(msp430_asm!("mov.b #1, &0x0200\n mov &0x0200, r5\n jmp ."))
    else {
        panic!("not a finding");
    };
    assert_eq!(kind, FindingKind::UnwrittenMemory);
}

#[test]
fn a_fetch_from_ram_that_nothing_has_written_faults() {
    let ComponentFault::Undefined { what } = fault(msp430_asm!("br #0x0200")) else {
        panic!("not undefined");
    };
    assert_eq!(what, "an instruction fetched from RAM that nothing has written");
}

/// JMP . is 3FFFh.
#[test]
fn firmware_runs_from_ram_it_wrote() {
    let mcu = run(msp430_asm!("mov #0x3fff, &0x0300\n br #0x0300"));
    assert_eq!(mcu.cpu.cpu.registers().pc(), 0x0300);
}

/// Erased flash reads as 1s. SLAU144K section 7.3.2.
#[test]
fn flash_that_firmware_does_not_fill_is_erased() {
    let mcu = run(msp430_asm!("mov &0xc100, r5\n mov.b &0xfffd, r6\n jmp ."));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0xFFFF, 0x00FF));
}

/// 256 bytes of information memory from 1000h, SLAS735J table 8. Segment
/// A holds each chip's calibration data, SLAS735J "Flash Memory".
#[test]
fn the_information_memory_faults_until_firmware_is_loaded_there() {
    let program = msp430_asm!("mov &0x10fe, r5\n jmp .");
    let ComponentFault::Undefined { what } = fault(program) else { panic!("not undefined") };
    assert!(what.starts_with("a read of information memory that nothing has written"));

    let mut mcu = chip(program);
    mcu.load(&[Segment { addr: 0x10FE, data: vec![0x34, 0x12] }]).unwrap();
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0x1234);
}

#[test]
fn firmware_goes_only_into_flash_and_information_memory() {
    let mut mcu = standalone(config()).unwrap();
    for addr in [0x0200, 0x0400, 0x10FF, 0xBFFF] {
        let segment = Segment { addr, data: vec![0, 0] };
        assert_eq!(mcu.load(&[segment]), Err(LoadError::OutOfRange { addr, len: 2 }), "{addr:#x}");
    }
    let at = |addr| Segment { addr, data: vec![0, 0] };
    assert_eq!(mcu.load(&[at(0x1000), at(0x10FE), at(0xC000), at(0xFFFE)]), Ok(()));
}

/// A debugger reads what firmware may, and faults where firmware would.
#[test]
fn a_debugger_reads_known_memory_and_faults_on_the_rest() {
    let mut mcu = run(msp430_asm!("mov #0x1234, &0x0200\n jmp ."));
    assert_eq!(mcu.read(0x0200, Size::Half), Ok(0x1234));
    assert_eq!(mcu.read(0xC000, Size::Half), Ok(0x40B2));
    // The flash controller has the information memory's addresses, as it
    // writes it, so a debugger's read that memory does not answer goes to
    // it.
    let mut undefined = |addr, size| {
        let fault = of_u1(mcu.read(addr, size).unwrap_err());
        let undefined = match &fault {
            ComponentFault::Undefined { .. } => true,
            ComponentFault::Peripheral { peripheral, fault } => {
                peripheral == "FLASH" && matches!(fault, PeripheralFault::Undefined { .. })
            }
            _ => false,
        };
        assert!(undefined, "{addr:#x}: {fault}");
    };
    undefined(0x0202, Size::Byte);
    undefined(0x1000, Size::Half);
}

// ---- resets ----

/// "A reset is generated if the CPU tries to fetch instructions from within
/// the module register memory address range (0h to 01FFh) or from within
/// unused address ranges". SLAS735J table 5, note 1. RAM keeps what it
/// holds, and the core starts again from the reset vector.
#[test]
fn a_fetch_from_the_peripherals_or_an_unused_address_resets_the_chip() {
    let puc = |program: &[u8]| {
        let mut mcu = chip(program);
        mcu.write(0x0200, Size::Half, 0).unwrap();
        finish(&mut mcu);
        assert_eq!((r(&mcu, 15), mcu.mem.peek(0x0200)), (0x00AA, Some(1)));
    };
    puc(msp430_asm!(
        "cmp #1, &0x0200
         jeq done
         mov #1, &0x0200
         br #0x01fe
         done: mov #0xaa, r15
         jmp ."
    ));
    puc(msp430_asm!(
        "cmp #1, &0x0200
         jeq done
         mov #1, &0x0200
         br #0x0400
         done: mov #0xaa, r15
         jmp ."
    ));
    puc(msp430_asm!(
        "cmp #1, &0x0200
         jeq done
         mov #1, &0x0200
         br #0x8000
         done: mov #0xaa, r15
         jmp ."
    ));
}

/// "During power up, the CPU begins code execution following a period of
/// td(BOR)", 2000 µs typically. SLAS735J "POR, BOR", note 2.
#[test]
fn the_chip_starts_td_bor_after_power_on() {
    let config = Config::new(device()).part(PART).param(FDCO, Frequency::from_hz(HZ)).unwrap();
    let mut mcu = standalone(config).unwrap();
    mcu.load(&elf_parse(msp430_asm!("mov #0x1234, r5\n jmp ."), EM_MSP430).unwrap()).unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(1999)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.cpu.registers().pc(), 0);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0x1234);
    assert!(mcu.now() >= Time::from_us(2000));
}

/// SLAS735J gives td(BOR) no maximum, so it cannot be set to one.
#[test]
fn td_bor_is_not_set_to_a_maximum() {
    let error = Config::new(device()).param("td(BOR)", Param::Maximum).unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter td(BOR): the datasheet gives no maximum, only a typical"
    );
}

/// A chip whose every parameter takes its maximum takes the typical
/// td(BOR), the only value SLAS735J gives.
#[test]
fn td_bor_is_typical_whatever_the_part_chooses_for_all() {
    let config = Config::new(device())
        .part(PART)
        .param(FDCO, Frequency::from_hz(HZ))
        .unwrap()
        .params(Param::Maximum);
    starts_after(config, Time::from_us(2000));
}

/// A td(BOR) measured on hardware takes the place of the datasheet's, and
/// a value without a unit of time is refused.
#[test]
fn td_bor_can_be_given_a_value_of_its_own() {
    let config = Config::new(device()).part(PART).param(FDCO, Frequency::from_hz(HZ)).unwrap();
    starts_after(config.clone().param("td(BOR)", "1.5 ms").unwrap(), Time::from_us(1500));
    let error = config.param("td(BOR)", "1.5 V").unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter td(BOR): \"V\" is not a unit of time: use ps, ns, us, ms or s"
    );
}

/// Assert that a chip built from `config` stays in reset until `delay`
/// after power-on, and runs soon after.
fn starts_after(config: Config, delay: Time) {
    let mut mcu = standalone(config).unwrap();
    mcu.load(&elf_parse(msp430_asm!("mov #0x1234, r5\n jmp ."), EM_MSP430).unwrap()).unwrap();
    assert_eq!(mcu.advance_to(delay - Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.cpu.registers().pc(), 0);
    assert_eq!(mcu.advance_to(delay + Time::from_us(20)), Ok(Stop::Deadline));
    assert_eq!(r(&mcu, 5), 0x1234);
}

/// SLAS735J, "POR, BOR": td(BOR) is 2000 µs typically, with no minimum and
/// no maximum.
#[test]
fn td_bor_is_2000_us_typically() {
    let limits = device().parameter("td(BOR)").unwrap().time().unwrap();
    let typical = Some(Time::from_us(2000));
    assert_eq!(limits, Limits { minimum: None, typical, maximum: None });
}

/// The chip built with its parameter `symbol` unchecked, and why it is not.
fn unchecked(symbol: &str) -> String {
    let mut chip = device().clone();
    let parameter = chip.parameters.iter_mut().find(|parameter| parameter.symbol == symbol);
    parameter.unwrap().checked = false;
    let config = Config::new(Box::leak(Box::new(chip))).part(PART);
    let Err(BuildError::Config { why, .. }) = standalone(config) else {
        panic!("built");
    };
    why
}

#[test]
fn a_chip_needs_its_parameters_checked() {
    assert_eq!(unchecked("td(BOR)"), "its description needs a checked parameter td(BOR), a time");
    assert_eq!(unchecked(FDCO), "its description needs a checked parameter fDCO(7,3), a frequency");
    assert_eq!(unchecked("fVLO"), "its description needs a checked parameter fVLO, a frequency");
}

/// "If the reset vector (located at address 0FFFEh) contains 0FFFFh (for
/// example, flash is not programmed), the CPU goes into LPM4 immediately
/// after power-up." SLAS735J "Interrupt Vector Addresses". The watchdog
/// keeps its clock running, SLAU144K section 10.2.5, and resets the chip
/// after 32768 cycles of it, section 10.2.2, again and again.
#[test]
fn a_chip_with_erased_flash_sleeps_in_lpm4_until_the_watchdog_resets_it() {
    let mut mcu = standalone(config()).unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(32767)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.cpu.registers(), Default::default());
    assert_eq!(mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG, 0);
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(32769)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG, ifg1::WDTIFG);
}

// ---- clock ----

/// fVLO is 4 to 20 kHz, and 12 kHz typical. SLAS735J "Internal
/// Very-Low-Power Low-Frequency Oscillator (VLO)".
#[test]
fn the_vlo_is_within_the_datasheet_s_range() {
    let khz = |khz| Some(Frequency::from_khz(khz));
    let limits = device().parameter("fVLO").unwrap().frequency().unwrap();
    assert_eq!(limits, Limits { minimum: khz(4), typical: khz(12), maximum: khz(20) });
    let error = Config::new(device()).param("fVLO", "25 kHz").unwrap_err();
    assert!(
        error.to_string().contains("outside the datasheet's limits, 4 kHz to 20 kHz"),
        "{error}"
    );
}

/// fDCO(7,3) is 0.80 to 1.50 MHz, with no typical value. SLAS735J "DCO
/// Frequency".
#[test]
fn the_dco_after_reset_is_within_the_datasheet_s_range() {
    let limits = device().parameter(FDCO).unwrap().frequency().unwrap();
    let (minimum, maximum) = (Some(Frequency::from_khz(800)), Some(Frequency::from_khz(1_500)));
    assert_eq!(limits, Limits { minimum, typical: None, maximum });
    let config = || Config::new(device()).part(PART);
    for text in ["799.999 kHz", "1.500001 MHz"] {
        let error = config().param(FDCO, text).unwrap_err();
        assert!(
            error.to_string().contains("outside the datasheet's limits, 800 kHz to 1.5 MHz"),
            "{error}"
        );
    }
    for (text, cycles) in [("800 kHz", 800), ("1.5 MHz", 1500)] {
        let mut mcu = standalone(config().param(FDCO, text).unwrap().skip_start_up()).unwrap();
        mcu.load(&elf_parse(msp430_asm!("jmp ."), EM_MSP430).unwrap()).unwrap();
        assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
        assert_eq!(mcu.cycles(), cycles, "{text}");
    }
}

/// Unless set, the DCO runs anywhere in fDCO(7,3), as the simulation's seed
/// chooses, and its typical value, which SLAS735J does not give, is the
/// middle of the range.
#[test]
fn the_dco_after_reset_is_as_the_simulation_chooses() {
    let mcu = standalone(Config::new(device()).part(PART).skip_start_up()).unwrap();
    let limits = device().parameter(FDCO).unwrap().frequency().unwrap();
    let draw = microsim_core::param::draw(mcu.sim.seed(), "U1", FDCO);
    let hz = limits.nearest(Param::Random, draw).unwrap().as_hz();
    assert_eq!(mcu.time_of_cycle(hz), Time::from_ms(1000), "the core runs at {hz} Hz");
    let typical = Config::new(device()).part(PART).params(Param::Typical).skip_start_up();
    let mcu = standalone(typical).unwrap();
    assert_eq!(mcu.time_of_cycle(1_150), Time::from_ms(1));
    let error = Config::new(device()).param(FDCO, Param::Typical).unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter fDCO(7,3): the datasheet gives no typical, only a minimum and a maximum"
    );
}

/// MCLK runs from the DCO after reset. SLAU144K section 5.2.
#[test]
fn the_core_runs_at_the_dco_s_frequency() {
    let mut mcu = standalone(config().param(FDCO, "1.5 MHz").unwrap()).unwrap();
    assert_eq!(mcu.time_of_cycle(3), Time::from_us(2));
    mcu.load(&elf_parse(msp430_asm!("jmp ."), EM_MSP430).unwrap()).unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 1500);
}

// ---- peripherals ----

/// The G2553 as a description would have it with a kind of peripheral
/// that no model has: Comparator_A+ as `comparator_a`.
fn without_a_model() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| {
        let mut device = device().clone();
        let comp_a = device.peripherals.iter_mut().find(|p| p.name == "COMP_A").unwrap();
        comp_a.kind = "comparator_a".into();
        device
    })
}

/// The chip of [`without_a_model`].
fn chip_without_a_model() -> Standalone {
    let config = Config::new(without_a_model()).part(PART).params(Param::Typical);
    standalone(config.skip_start_up().param(FDCO, Frequency::from_hz(HZ)).unwrap()).unwrap()
}

/// Every register of a peripheral without a model faults, naming it.
#[test]
fn touching_a_peripheral_without_a_model_faults_naming_its_register() {
    let mut mcu = chip_without_a_model();
    let peripheral = without_a_model().peripherals.iter().find(|p| p.name == "COMP_A").unwrap();
    for register in &peripheral.registers {
        let fault = of_u1(mcu.read(register.address, Size::Byte).unwrap_err());
        let ComponentFault::Peripheral {
            peripheral: by,
            fault: PeripheralFault::NoModel { register: Some(name), .. },
        } = fault
        else {
            panic!("{}: {fault}", register.name);
        };
        assert_eq!((&by[..], &name[..]), ("COMP_A", &register.name[..]));
    }
}

/// CACTL1 is at 59h, and CACTL2 at 5Ah. SLAS735J table 15.
#[test]
fn firmware_that_touches_a_peripheral_without_a_model_faults() {
    let no_model = |register: &str, offset| PeripheralFault::NoModel {
        register: Some(register.into()),
        offset,
    };
    for (elf, register, offset) in [
        (msp430_asm!("mov.b #0x08, &0x0059\n jmp ."), "CACTL1", 0),
        (msp430_asm!("bis.b #1, &0x005a\n jmp ."), "CACTL2", 1),
    ] {
        let mut mcu = chip_without_a_model();
        mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
        let fault = of_u1(mcu.run(MAX_CYCLES).unwrap_err());
        assert_eq!(fault, named("COMP_A", no_model(register, offset)));
    }
}

// ---- SFRs ----

/// A change of an enable of an owner without a model would enable what is
/// not modelled. Every owner of the G2553's SFR bits has a model.
#[test]
fn an_sfr_faults_on_a_change_of_a_bit_of_a_peripheral_without_a_model() {
    let what = "IE1.ACCVIE, the flash controller's access violation interrupt enable";
    assert_eq!(Sfr::unmodelled(IE1, 0x20), Err(PeripheralFault::Unmodelled { what }));
    assert_eq!(Sfr::unmodelled(IE1, 0x40), Ok(()));
}

/// An enable holds what was written. WDTIE and NMIIE are the WDT+'s, which
/// has a model.
#[test]
fn an_sfr_s_enables_read_as_written_and_take_writes_that_change_nothing_else() {
    let mcu = run(msp430_asm!(
        "mov.b &0x0001, r5
         mov.b #0, &0x0001
         bis.b #0x11, &0x0000
         mov.b &0x0000, r6
         bic.b #0x01, &0x0000
         mov.b &0x0000, r7
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x00, 0x11, 0x10));
}

/// "SFRs must be accessed using byte instructions only". SLAU144K section
/// 1.4.4.
#[test]
fn a_word_access_to_the_sfrs_faults() {
    let ComponentFault::Peripheral { peripheral, fault: PeripheralFault::Undefined { .. } } =
        fault(msp430_asm!("mov &0x0002, r5\n jmp ."))
    else {
        panic!("not undefined");
    };
    assert_eq!(peripheral, "SFR");
}

/// After power-on PORIFG and OFIFG are set, and so are UCA0TXIFG and
/// UCB0TXIFG, and a PUC leaves them so. SLAS735J tables 6 and 7.
#[test]
fn the_sfrs_are_as_the_datasheet_gives_them_after_power_on_and_a_puc() {
    let mut expected = [0; 4];
    expected[IFG1] = ifg1::PORIFG | ifg1::OFIFG;
    expected[IFG2] = 0x0A;
    assert_eq!((expected[IE1], expected[IE2]), (0, 0));
    let mcu = standalone(config()).unwrap();
    assert_eq!(mcu.chip.shared::<Shared>().sfr, expected);
    let mut mcu = chip(msp430_asm!(
        "cmp #1, &0x0300
         jeq done
         mov #1, &0x0300
         br #0x0400
         done: jmp ."
    ));
    mcu.write(0x0300, Size::Half, 0).unwrap();
    finish(&mut mcu);
    assert_eq!(mcu.mem.peek(0x0300), Some(1), "the PUC");
    assert_eq!(mcu.chip.shared::<Shared>().sfr, expected);
}

// ---- low-power modes ----

/// With CPUOFF set and nothing to wake it, the CPU sleeps. SLAU144K
/// section 2.3.
#[test]
fn the_cpu_sleeps_with_cpuoff_set() {
    let mut mcu = chip(msp430_asm!("bis #0x0018, sr\n jmp ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Deadline));
    assert!(mcu.cpu.cpu.sleeping());
    assert_eq!(mcu.cpu.cpu.registers().pc(), 0xC004);
}

// ---- pins ----

/// A pin that the wiring names is on the board's net, and the others on
/// nets of their own. SLAS735J table 2: the N20 package has P1.0 and P2.6,
/// and no P3.0.
#[test]
fn a_chip_takes_its_pins_from_the_boards_wiring() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let (led, xin) = (sim.net_add("LED"), sim.net_add("XIN"));
    let chip = || Mcu::builder("U1", config()).rails(rails);
    let id = chip().pad("P1.0", led).pad("P2.6", xin).build(&mut sim).unwrap();
    let mcu = sim.get(id);
    assert_eq!((mcu.pad("P1.0"), mcu.pad("P2.6")), (Ok(led), Ok(xin)));
    assert!(mcu.pad("P1.1").is_ok_and(|net| net != led && net != xin));

    let Err(BuildError::NoSuchPad(error)) = chip().pad("P3.0", led).build(&mut sim) else {
        panic!("the chip was built");
    };
    assert_eq!((&error.chip[..], &error.pad[..]), ("MSP430G2553IN20", "P3.0"));
    assert!(error.pads.contains(&"P1.0".to_owned()) && error.pads.contains(&"P2.7".to_owned()));
}

/// SLAS735J table 2: the N20 package has DVCC on pin 1 and DVSS on pin 20.
/// A chip without power does nothing, so it is not built.
#[test]
fn a_chip_with_a_supply_pin_on_no_net_is_not_built() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let error = Mcu::builder("U1", config()).supply("1", rails.vcc).build(&mut sim).err();
    let why = "its pin 20, DVSS, is not connected".to_owned();
    assert_eq!(error, Some(BuildError::Power { reference: "U1".into(), why }));

    let chip = Mcu::builder("U1", config()).supply("1", rails.vcc).supply("20", rails.gnd);
    let id = chip.build(&mut sim).expect("the chip has power");
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    assert_eq!(sim.get(id).supply("20"), Some(rails.gnd));
}
