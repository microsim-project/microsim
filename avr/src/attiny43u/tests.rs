//! The ATtiny43U at its pins, from doc8048C. The ADC and the comparator are in
//! `adc/tests/attiny43u.rs`.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::device::{Model, Pin, SignalPin};
use crate::spm::Sections;
use crate::testing::{Board, build_for, in_peripheral, in_u1, step_to};
use crate::{adc, exint, timer8, usi, wdt};

// The registers' addresses in data memory, chapter 22.
const PRR: u16 = 0x20;
const TIFR1: u16 = 0x2B;
const TIMSK1: u16 = 0x2C;
const USICR: u16 = 0x2D;
const USISR: u16 = 0x2E;
const USIDR: u16 = 0x2F;
const PCMSK0: u16 = 0x32;
const PINB: u16 = 0x36;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const DDRA: u16 = 0x3A;
const PORTA: u16 = 0x3B;
const EECR: u16 = 0x3C;
const EEDR: u16 = 0x3D;
const EEAR: u16 = 0x3E;
const PCMSK1: u16 = 0x40;
const WDTCSR: u16 = 0x41;
const GTCCR: u16 = 0x43;
const CLKPR: u16 = 0x46;
const OCR1B: u16 = 0x4B;
const OCR1A: u16 = 0x4C;
const TCNT1: u16 = 0x4D;
const TCCR1B: u16 = 0x4E;
const TCCR1A: u16 = 0x4F;
const TCCR0A: u16 = 0x50;
const OSCCAL: u16 = 0x51;
const TCNT0: u16 = 0x52;
const TCCR0B: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const OCR0A: u16 = 0x56;
const SPMCSR: u16 = 0x57;
const TIFR0: u16 = 0x58;
const TIMSK0: u16 = 0x59;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;
const OCR0B: u16 = 0x5C;
const SPL: u16 = 0x5D;
const SPH: u16 = 0x5E;

// MCUCR's bits, section 7.5.1.
const BODS: u8 = 1 << 7;
const PUD: u8 = 1 << 6;
const SE: u8 = 1 << 5;
const BODSE: u8 = 1 << 2;
/// SM1:0 of each mode, table 7-2.
const ADC_NOISE_REDUCTION: u8 = 0b01 << 3;
const POWER_DOWN: u8 = 0b10 << 3;
const RESERVED_MODE: u8 = 0b11 << 3;

/// INT0's and the pin change interrupts' bits of GIMSK and GIFR, sections
/// 10.3.2 and 10.3.3.
const INT0: u8 = 1 << 6;
const PCIE1: u8 = 1 << 5;
const PCIE0: u8 = 1 << 4;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// The watchdog's oscillator, section 6.2.3.
const WATCHDOG_HZ: u64 = 128_000;

/// An ATtiny43U as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator, with the watchdog's at its nominal frequency.
fn board() -> Board {
    started().skip_start_up()
}

/// The same with the start-up time of its fuses.
fn started() -> Board {
    Board::new(device()).unprogram("CKDIV8").param("fWDT", Param::Typical).unwrap()
}

/// The fault a run stops with where U1, the ATtiny43U under test, faults with
/// `fault`.
fn in_attiny43u(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

fn nops(a: &mut Asm, count: usize) {
    (0..count).for_each(|_| _ = a.nop());
}

/// A chip on `board` that runs NOPs.
fn idle(board: Board) -> Standalone {
    build_for(board, |a| {
        a.nop().rjmp(0);
    })
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value)).unwrap();
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

/// A chip on `board` with a vector table, table 10-1: a word for each of the 16
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 16 {
            a.rjmp(HANDLER);
        }
        while a.here() < HANDLER {
            a.nop();
        }
        a.subi(20, 0xFF).reti();
        main(a);
    })
}

/// A driver on `pin`, at `drive`.
fn driver(mcu: &mut Standalone, pin: &str, drive: Drive) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let mut part = mcu.sim.component_build("SW1", None).on(mcu.rails);
    let driver = part.driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(driver, drive);
    driver
}

fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

fn pa(bit: u8) -> Pin {
    Pin { port: 'A', bit }
}

fn pb(bit: u8) -> Pin {
    Pin { port: 'B', bit }
}

/// Section 24.1 has the parts, and sections 5.1 to 5.3 and figure 5-2 the
/// memories.
#[test]
fn every_part_of_the_attiny43u_is_built_from_its_description() {
    let chip = description().unwrap();
    assert_eq!(chip.parts.len(), 2);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 23, the instruction set summary, has RJMP and RCALL, but no multiply
/// instructions, JMP or CALL.
#[test]
fn the_attiny43u_has_no_multiply_instructions_jmp_or_call() {
    assert!(!device().multiply());
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny43u(fault)));
    }
}

/// Section 5.1: the program counter "is 11 bits wide", so that RJMP before the
/// start of the flash is one to its end.
#[test]
fn the_program_counter_wraps_at_the_end_of_the_flash() {
    let mut mcu = build_for(board(), |a| {
        // rjmp .-4
        a.word(0xCFFE);
    });
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.pc, 0x7FF);
}

/// Table 10-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 11-3 and 11-8 the pins.
#[test]
fn the_models_have_the_attiny43us_vectors_and_pins() {
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(2), Some(3), None, None] };
                expected.int[0] = Some(1);
                assert_eq!(*vectors, expected);
                assert_eq!(int[..2], [Some(pb(7)), None]);
                let port_a = (0..8).map(|bit| (bit, pa(bit as u8)));
                let port_b = (0..8).map(|bit| (bit + 8, pb(bit as u8)));
                assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b)));
                // Note 1 of table 7-1.
                assert_eq!((synchronous & 1, *general), (1, true));
            }
            Model::Timer8 { vectors, t, outputs, tosc, .. } => {
                let (first, clock, compare) = match &planned.name[..] {
                    "TC1" => (5, pb(3), [pb(4), pb(5)]),
                    "TC0" => (8, pb(0), [pb(1), pb(2)]),
                    other => panic!("{other}"),
                };
                let expected =
                    timer8::Vectors { compa: first, compb: Some(first + 1), ovf: first + 2 };
                assert_eq!(*vectors, expected);
                assert_eq!((*t, *outputs), (Some(clock), compare.map(Some)));
                assert_eq!(*tosc, None);
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (13, 64, 0x3F));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (4, wdt::Kind::Single));
            }
            Model::System { .. } | Model::Gpior { .. } | Model::Gtccr { bits: 0x81, .. } => {}
            Model::Adc { vector, kind, inputs, comparator, ain, aref, .. } => {
                assert_eq!((*vector, *comparator), (12, 11));
                assert_eq!(*kind, adc::Kind::Attiny43);
                assert_eq!(*inputs, [0, 1, 2, 3].map(|bit| Some(SignalPin::Port(pa(bit)))));
                assert_eq!((ain, *aref), (&vec![pa(4), pa(5)], None));
            }
            Model::Usi { vectors, pins, .. } => {
                assert_eq!((vectors.start, vectors.overflow), (14, 15));
                assert_eq!(*pins, [usi::Pins { data_in: pb(4), data_out: pb(5), usck: pb(6) }]);
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (32, 0x0800));
                // Section 18.9.1 has no RSIG in SPMCSR.
                assert_eq!(flash.sections, Sections::One { has_rsig: false });
                assert!(flash.ignores_other_commands);
            }
            other => panic!("{other:?}"),
        }
    }
    let mut expected =
        ["EXINT", "EEPROM", "ADC", "TC0", "TC1", "USI", "WDT", "SYSTEM", "GPIOR", "SPM", "GTCCR"];
    names.sort_unstable();
    expected.sort_unstable();
    assert_eq!(names, expected);
}

/// Table 11-3: RESET is PA7, and CLKI is PA6. There is no crystal oscillator.
#[test]
fn reset_and_the_external_clock_are_on_port_a() {
    assert_eq!(device().reset_pin, Some(SignalPin::Port(pa(7))));
    assert_eq!((device().xtal1, device().xtal2), (SignalPin::Port(pa(6)), None));
}

// ---- the clocks ----

/// Section 6.2.4: "The device is shipped with CKSEL = \"0010\", SUT = \"10\",
/// and CKDIV8 programmed. [...] resulting in a 1 MHz system clock."
#[test]
fn a_shipped_attiny43u_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6-1. Table 6-2 and figure 20-1: an external clock of up to 8 MHz.
#[test]
fn cksel_selects_the_clocks_of_table_6_1() {
    let clock = |cksel, hz| board().fuse("CKSEL", cksel).external_clock(hz).starts_at();
    assert_eq!(clock(0b0000, 8_000_000), Ok(8_000_000));
    assert!(clock(0b0000, 8_000_001).unwrap_err().contains("highest frequency"));
    assert_eq!(clock(0b0010, 1), Ok(8_000_000));
    assert_eq!(clock(0b0011, 1), Ok(128_000));
    for cksel in [0b0001].into_iter().chain(0b0100..=0b1111) {
        let why = format!("CKSEL = {cksel:04b} is reserved");
        assert_eq!(clock(cksel, 1), Err(why));
    }
}

/// Tables 6-3, 6-5 and 6-7: 14 CK from reset, with 512 or 8192 cycles of the
/// watchdog's oscillator more, by table 6-8. SUT 11 is reserved. Note 1 of
/// tables 6-5 and 6-7: with RSTDISBL programmed it is 14 CK and 4 ms at least.
#[test]
fn sut_selects_the_start_up_time_of_every_clock_source() {
    for cksel in [0b0000, 0b0010, 0b0011] {
        let start_up = |board: Board, sut| {
            let board = board.external_clock(8_000_000).fuse("CKSEL", cksel).fuse("SUT", sut);
            board.config.delay(0, WATCHDOG_HZ).map(|delay| (delay.ck, delay.time_out))
        };
        let expected = [Ok((14, 0)), Ok((14, 512)), Ok((14, 8_192))];
        assert_eq!([0, 1, 2].map(|sut| start_up(board(), sut)), expected, "{cksel:04b}");
        let why = format!("SUT = 11 is reserved for CKSEL = {cksel:04b}");
        assert_eq!(start_up(board(), 3), Err(why));
        let shortest = if cksel == 0b0000 { 0 } else { 512 };
        assert_eq!(start_up(board().program("RSTDISBL"), 0), Ok((14, shortest)));
    }
}

/// Section 6.5.2: CLKPS changes the system clock at run time, after CLKPCE.
#[test]
fn clkpr_divides_the_clock() {
    let mut mcu = build_for(board(), |a| {
        store(a, CLKPR, 0x80);
        store(a, CLKPR, 0b0010);
        a.lds(20, CLKPR).nop().nop().nop().halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.chip.clock().nominal_hz()), (0b0010, 2_000_000));
}

/// Section 6.5.1: OSCCAL has eight bits, into which a reset loads the
/// calibration byte of table 19-6.
#[test]
fn osccal_starts_as_the_calibration_byte() {
    let mut mcu = build_for(board().calibration(0xA5), |a| {
        a.lds(20, OSCCAL).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0xA5);
}

// ---- resets, sleep and power ----

/// Table 20-5: the brown-out detector resets the chip below the level that
/// BODLEVEL2:0 selects, is off with 111, and has the others reserved. Section
/// 9.5.1: BORF tells.
#[test]
fn bodlevel_selects_the_brown_out_level() {
    let resets = |level: u8, volts: f64| {
        let board = board().params(Param::Typical).fuse("BODLEVEL", level);
        let mut mcu = build_for(board, |a| {
            a.lds(20, MCUSR).halt();
        });
        mcu.sim.allow(FindingKind::SpeedGrade);
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.volts_set(volts);
        let later = mcu.now() + Time::from_ms(1);
        mcu.advance_to(later).unwrap();
        mcu.volts_set(5.0);
        let later = later + Time::from_ms(100);
        mcu.advance_to(later).unwrap();
        mcu.cpu.r[20] & 1 << 2 != 0
    };
    assert_eq!([resets(0b100, 4.4), resets(0b100, 4.2)], [false, true]);
    assert_eq!([resets(0b101, 2.8), resets(0b101, 2.6)], [false, true]);
    assert_eq!([resets(0b110, 1.9), resets(0b111, 1.9)], [false, false]);
    for level in 0b000..=0b011 {
        assert!(board().fuse("BODLEVEL", level).starts_at().is_err(), "{level:03b}");
    }
}

/// Section 9.2.2: a low level on RESET, PA7, resets the chip, longer than tRST
/// of table 20-4.
#[test]
fn a_low_level_on_pa7_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PA7", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 9.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Section 4.6.1: SP starts at RAMEND.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let mut mcu = build_for(board(), |a| {
        a.lds(16, SPL).lds(17, SPH).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(u16::from_le_bytes([mcu.cpu.r[16], mcu.cpu.r[17]]), RAM_END);
}

/// Section 7.5.1: "both BODS and BODSE must first be set to one. Then, to set
/// the BODS bit, BODS must be set to one and BODSE must be set to zero within
/// four clock cycles", and BODS "is automatically cleared after three clock
/// cycles".
#[test]
fn bods_takes_its_sequence_in_bits_7_and_2_of_mcucr() {
    let after = |count: usize| {
        let mut mcu = build_for(board(), |a| {
            a.ldi(16, BODS | BODSE).ldi(17, BODS);
            // `out` takes a cycle: MCUCR is I/O address 0x35.
            a.out(0x35, 16).out(0x35, 17);
            nops(a, count);
            a.input(20, 0x35).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.cpu.r[20]
    };
    assert_eq!([after(0), after(2), after(3)], [BODS, BODS, 0]);
}

/// How long a chip on `board` takes from a pin change in power-down mode to the
/// pin change's vector, with the brown-out detector turned off in sleep or not.
fn wake_up(board: Board, bods: bool) -> Time {
    let mut mcu = interrupted(board, |a| {
        store(a, PCMSK1, 1);
        store(a, GIMSK, PCIE1);
        let sleep = SE | POWER_DOWN;
        a.ldi(16, sleep | BODS | BODSE).ldi(17, sleep | BODS).ldi(18, sleep).sei();
        if bods {
            a.out(0x35, 16).out(0x35, 17);
        } else {
            a.out(0x35, 18);
        }
        a.sleep().halt();
    });
    let pin = driver(&mut mcu, "PB0", Drive::High);
    mcu.advance_to(Time::from_ms(100)).unwrap();
    assert!(mcu.cpu.sleeping);
    let at = mcu.now();
    mcu.drive(pin, Drive::Low);
    step_to(&mut mcu, 3);
    mcu.now() - at
}

/// Section 7.2: "When the BOD has been disabled the wake-up time from sleep
/// mode will be the same as the wake-up time from RESET." Table 6-5: that is
/// the 6 cycles from power-down and, from a reset, 14 more, with 64 ms for SUT
/// 10.
#[test]
fn with_bods_waking_takes_as_long_as_a_reset() {
    let bod = |sut| started().fuse("BODLEVEL", 0b101).fuse("SUT", sut);
    // 14 cycles of 125 ns, and 8192 of 128 kHz.
    for (sut, delay) in [(0b00, Time::ZERO), (0b10, Time::from_ms(64))] {
        assert!(wake_up(bod(sut), false) < Time::from_us(3), "{sut:02b}");
        let more = wake_up(bod(sut), true) - wake_up(bod(sut), false);
        assert_eq!(more, delay + Time::from_ns(14 * 125), "{sut:02b}");
    }
    // Without the detector there is nothing to turn off.
    assert_eq!(wake_up(started(), true), wake_up(started(), false));
}

/// Whether a chip that sleeps with `mcucr` in MCUCR takes an interrupt in the
/// 100 ms after the pin `wake` falls. `setup` enables the interrupt.
fn woken(mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let mut mcu = interrupted(board(), |a| {
        setup(a);
        store(a, MCUCR, mcucr);
        a.sei().sleep().halt();
    });
    let pin = driver(&mut mcu, wake, Drive::High);
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late).unwrap();
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    !mcu.cpu.sleeping
}

/// Table 7-1: a low level on INT0 and a pin change wake the chip from every
/// sleep mode, and an edge on INT0 only from idle mode, by its note 1, "For
/// INT0, only level interrupt". Section 10.2 disagrees: "Low level and edge
/// interrupts on INT0 are detected asynchronously", and so wake it from the
/// others too.
#[test]
fn int0_and_the_pin_changes_wake_the_chip_as_in_table_7_1() {
    let int0 = |a: &mut Asm| store(a, GIMSK, INT0);
    let pcint8 = |a: &mut Asm| {
        store(a, PCMSK1, 1);
        store(a, GIMSK, PCIE1);
    };
    let (level, falling) = (0b00, 0b10);
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN] {
        assert!(woken(SE | mode | falling, "PB0", pcint8), "a pin change, {mode:#x}");
        assert_eq!(woken(SE | mode | falling, "PB7", int0), mode == 0, "an edge, {mode:#x}");
        // A level has to be held until the chip is awake, and then interrupts
        // again and again: section 10.2.
        let mut mcu = interrupted(board(), |a| {
            int0(a);
            store(a, MCUCR, SE | mode | level);
            a.sei().sleep().halt();
        });
        let pin = driver(&mut mcu, "PB7", Drive::High);
        mcu.start().unwrap();
        assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
        assert!(mcu.cpu.sleeping);
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
    }
}

/// Section 14.3.5: the USI's start condition detector wakes the chip from every
/// sleep mode.
#[test]
fn a_start_condition_wakes_the_chip_from_power_down() {
    let setup = |a: &mut Asm| store(a, USICR, 1 << 7 | 0b10 << 4 | 0b10 << 2);
    let mut mcu = interrupted(board(), |a| {
        setup(a);
        store(a, MCUCR, SE | POWER_DOWN);
        a.sei().sleep().halt();
    });
    driver(&mut mcu, "PB6", Drive::High);
    let sda = driver(&mut mcu, "PB4", Drive::High);
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    mcu.drive(sda, Drive::Low);
    // Vector 15 of table 10-1, USI_START.
    step_to(&mut mcu, 14);
}

/// Table 7-2: SM1:0 11 is reserved.
#[test]
fn the_reserved_sleep_mode_faults() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, SE | RESERVED_MODE);
        a.sleep().halt();
    });
    let what = "SLEEP with a reserved sleep mode (MCUCR SM1:0)";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_attiny43u(fault)));
}

/// Section 7.5.2: PRTIM1 and PRTIM0, bits 3 and 2 of PRR, stop the clocks of
/// Timer/Counter1 and 0.
#[test]
fn prr_stops_the_timers() {
    for (prr, tccrb, tcnt) in [(1 << 3, TCCR1B, TCNT1), (1 << 2, TCCR0B, TCNT0)] {
        let count = |prr: u8| {
            let mut mcu = build_for(board(), |a| {
                store(a, tccrb, 1);
                store(a, PRR, prr);
                nops(a, 20);
                store(a, PRR, 0);
                a.lds(20, tcnt).halt();
            });
            assert_eq!(mcu.run(100), Ok(Stop::Halted));
            mcu.cpu.r[20]
        };
        assert!(count(prr) < 10 && count(!prr & 0x0F) > 20, "{prr:#x}");
    }
}

/// What PRR reads as after the writes of `values`, each with so many NOPs
/// before it, or the fault.
fn prr(values: &[(usize, u8)]) -> Result<u8, Fault> {
    let mut mcu = build_for(board(), |a| {
        for (register, &(_, value)) in (16..).zip(values) {
            a.ldi(register, value);
        }
        for (register, &(before, _)) in (16..).zip(values) {
            nops(a, before);
            // `out` takes a cycle: PRR is I/O address 0x00.
            a.out(0x00, register);
        }
        a.input(24, 0x00).halt();
    });
    mcu.run(100).map(|_| mcu.cpu.r[24])
}

/// Section 7.5.2: PRE2:0 "are used for prepared read operations" and are
/// read-only, and bit 4 "will always read zero". Section 8.5.3: 111x_xxxx
/// returns the boost converter to its normal mode, which it is in. Table 20-1,
/// note 9, has a PRR of 0xFF for the lowest current.
#[test]
fn pre_in_prr_reads_as_zero() {
    for value in [0xFF, 0b1110_0000, 0b1100_0101, 0b1000_1010, 0b0100_0000] {
        assert_eq!(prr(&[(0, value)]), Ok(value & 0x0F), "{value:#010b}");
    }
}

/// Sections 8.5.1, 8.5.2 and 8.11.1: a command to the boost converter is 110x
/// or 11xx, and 10xx "within 3 clock cycles of the above". The converter has no
/// model.
#[test]
fn a_command_to_the_boost_converter_faults() {
    let what = "a command to the boost converter (PRR PRE)";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what });
    let fault = Err(in_attiny43u(fault));
    let (stop, status, second) = (0b1100_0000, 0b1110_0000, 0b1000_0000);
    for before in 0..3 {
        assert_eq!(prr(&[(0, stop), (before, second)]), fault, "{before}");
    }
    assert_eq!(prr(&[(0, status), (0, second)]), fault);
    // Too late, without the first, and with another write between them.
    assert_eq!(prr(&[(0, stop), (3, second)]), Ok(0));
    assert_eq!(prr(&[(0, second), (0, second)]), Ok(0));
    assert_eq!(prr(&[(0, stop), (0, 0), (0, second)]), Ok(0));
}

// ---- the ports and external interrupts ----

/// Section 11.2: PORTA and PORTB drive their pins where DDRA and DDRB have them
/// be outputs. PA7 is RESET.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = build_for(board(), |a| {
        for (ddr, port) in [(DDRA, PORTA), (DDRB, PORTB)] {
            store(a, ddr, 0xFF);
            store(a, port, 0xA5);
        }
        a.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    for (port, bits) in [('A', 7), ('B', 8)] {
        for bit in 0..bits {
            let expected = if 0xA5 & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
}

/// Section 11.4.1: with PUD, bit 6 of MCUCR, "the pull-ups in the I/O ports are
/// disabled even if the DDxn and PORTxn Registers are configured to enable the
/// pull-ups".
#[test]
fn pud_in_bit_6_of_mcucr_disables_the_pull_ups() {
    let mut mcu = build_for(board(), |a| {
        store(a, PORTA, 1);
        a.nop();
        store(a, MCUCR, PUD);
        a.lds(20, MCUCR).halt();
    });
    let pa0 = mcu.pad("PA0").unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], PUD);
    let levels: Vec<_> = mcu.nets().history(pa0).iter().map(|&(_, level)| level).collect();
    assert_eq!(levels, [Level::Floating, Level::High, Level::Floating]);
}

/// Table 20-1: 0.8 V at 10 mA for a pin, or 80 Ω, and at 20 mA for PB1, PB2,
/// PB4 and PB5, or 40 Ω. PA7, an output with RSTDISBL programmed, "has a weak
/// drive strength" (note 8), 0.6 V at 4 mA in figure 21-31, or 150 Ω.
#[test]
fn the_pins_sink_as_strongly_as_table_20_1_has_them() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRA, 0xFF);
        store(a, DDRB, 0xFF);
        a.halt();
    });
    let rails = mcu.rails;
    let strong = ["PB1", "PB2", "PB4", "PB5"].map(|pin| (pin, 40.0));
    let normal = ["PA0", "PA6", "PB0", "PB3", "PB6", "PB7"].map(|pin| (pin, 80.0));
    for (pin, ohms) in strong.into_iter().chain(normal).chain([("PA7", 150.0)]) {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        assert!((low - vcc * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
}

/// Table 10-2: ISC01 and ISC00 in MCUCR select the low level, any change, the
/// falling or the rising edge of PB7. Section 10.3.3: INTF0 "is always cleared
/// when INT0 is configured as a level interrupt".
#[test]
fn isc0_in_mcucr_selects_what_sets_intf0() {
    // After PB7 falls, and after it rises again.
    let intf0 = |isc: u8| {
        let mut mcu = idle(board());
        let pb7 = driver(&mut mcu, "PB7", Drive::High);
        set(&mut mcu, MCUCR, isc);
        mcu.run(8).unwrap();
        set(&mut mcu, GIFR, INT0);
        [Drive::Low, Drive::High].map(|drive| {
            mcu.drive(pb7, drive);
            mcu.run(8).unwrap();
            let flags = get(&mut mcu, GIFR);
            set(&mut mcu, GIFR, INT0);
            flags & INT0 != 0
        })
    };
    let expected = [[false, false], [true, true], [true, false], [false, true]];
    assert_eq!([0b00, 0b01, 0b10, 0b11].map(intf0), expected);
}

/// Sections 10.3.2 to 10.3.5: INT0, PCIE1 and PCIE0 are bits 6 to 4 of GIMSK.
/// PCMSK0 has PCINT7 to 0, on port A, whose flag is bit 4 of GIFR, and PCMSK1
/// PCINT15 to 8, on port B, whose is bit 5.
#[test]
fn a_pin_change_sets_its_groups_flag_in_gifr() {
    let mut mcu = idle(board());
    let pins = [("PA0", PCMSK0, 0), ("PA6", PCMSK0, 6), ("PB0", PCMSK1, 0), ("PB7", PCMSK1, 7)];
    let drivers = pins.map(|(pin, ..)| driver(&mut mcu, pin, Drive::High));
    set(&mut mcu, GIMSK, 0xFF);
    assert_eq!(get(&mut mcu, GIMSK), INT0 | PCIE1 | PCIE0);
    mcu.run(8).unwrap();
    for ((pin, pcmsk, bit), driver) in pins.into_iter().zip(drivers) {
        set(&mut mcu, PCMSK0, 0);
        set(&mut mcu, PCMSK1, 0);
        set(&mut mcu, pcmsk, 1 << bit);
        mcu.run(8).unwrap();
        set(&mut mcu, GIFR, 0xFF);
        mcu.drive(driver, Drive::Low);
        mcu.run(8).unwrap();
        let expected = if pcmsk == PCMSK0 { PCIE0 } else { PCIE1 };
        assert_eq!(get(&mut mcu, GIFR) & (PCIE1 | PCIE0), expected, "{pin}");
    }
}

// ---- the timers ----

/// The two timers: TCCRnA, TCCRnB, OCRnA, OCRnB, TIMSKn, TIFRn and TCNTn.
const TIMERS: [[u16; 7]; 2] = [
    [TCCR0A, TCCR0B, OCR0A, OCR0B, TIMSK0, TIFR0, TCNT0],
    [TCCR1A, TCCR1B, OCR1A, OCR1B, TIMSK1, TIFR1, TCNT1],
];

/// Section 12.7.2 and table 11-8: each timer toggles OCnA and OCnB on compare
/// match in CTC mode, Timer/Counter0 on PB1 and PB2, and Timer/Counter1 on PB4
/// and PB5.
#[test]
fn the_timers_toggle_their_compare_outputs() {
    let pins = [["PB1", "PB2"], ["PB4", "PB5"]];
    for ([tccra, tccrb, ocra, ocrb, ..], pins) in TIMERS.into_iter().zip(pins) {
        let mut mcu = build_for(board(), |a| {
            store(a, DDRB, 0xFF);
            store(a, ocra, 99);
            store(a, ocrb, 49);
            store(a, tccra, 0b0101_0010);
            store(a, tccrb, 1);
            let here = a.here();
            a.nop().rjmp(here);
        });
        assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
        let edges = |pin: &str| -> Vec<Time> {
            let history = mcu.nets().history(mcu.pad(pin).unwrap());
            history.iter().map(|&(at, _)| at).collect()
        };
        let [first, second] = pins.map(edges);
        let [.., a, b] = first[..] else { panic!("{first:?}") };
        // 100 cycles of 125 ns, and half of them between the two matches.
        assert_eq!(b - a, Time::from_ns(12_500), "{pins:?}");
        let before = second.iter().rev().find(|&&at| at < b).unwrap();
        assert_eq!(b - *before, Time::from_ns(6_250), "{pins:?}");
        for pin in ["PB1", "PB2", "PB4", "PB5"].iter().filter(|pin| !pins.contains(pin)) {
            assert!(edges(pin).len() <= 2, "{pin}");
        }
    }
}

/// Sections 12.9.11 to 12.9.14: OCIEnB, OCIEnA and TOIEn are bits 2 to 0 of
/// TIMSKn, and their flags are in the same places of TIFRn. Table 10-1 has the
/// vectors, from 0 here.
#[test]
fn each_timers_interrupts_have_their_vectors() {
    for ([_, tccrb, ocra, ocrb, timsk, tifr, tcnt], first) in TIMERS.into_iter().zip([8, 5]) {
        for (bit, vector) in [(1, first), (2, first + 1), (0, first + 2)] {
            let mut mcu = interrupted(board(), |a| {
                store(a, ocra, 0x20);
                store(a, ocrb, 0x20);
                store(a, timsk, 1 << bit);
                store(a, tccrb, 1);
                a.sei().halt();
            });
            step_to(&mut mcu, vector);
            assert_eq!(get(&mut mcu, timsk), 1 << bit);
            // The others' flags stay, and the interrupt's is clear.
            let count = get(&mut mcu, tcnt);
            let flags = get(&mut mcu, tifr);
            assert_eq!(flags & 1 << bit, 0, "{vector}: {flags:#05b} at {count}");
        }
    }
}

/// Table 11-8 and table 12-9: T0 is PB0 and T1 is PB3, which clock their timers
/// with CSn2:0 of 111, on the rising edge.
#[test]
fn t0_and_t1_clock_the_timers() {
    let mut mcu = idle(board());
    let pins = ["PB0", "PB3"].map(|pin| driver(&mut mcu, pin, Drive::Low));
    set(&mut mcu, TCCR0B, 0b111);
    set(&mut mcu, TCCR1B, 0b111);
    mcu.run(8).unwrap();
    for (pin, pulses) in pins.into_iter().zip([2, 5]) {
        for _ in 0..pulses {
            for drive in [Drive::High, Drive::Low] {
                mcu.drive(pin, drive);
                mcu.run(8).unwrap();
            }
        }
    }
    assert_eq!([get(&mut mcu, TCNT0), get(&mut mcu, TCNT1)], [2, 5]);
}

/// Section 13.3.1: TSM, bit 7 of GTCCR, keeps PSR10 set, "hence keeping the
/// Prescaler Reset signal asserted". Chapter 13: the two timers "share the same
/// prescaler module".
#[test]
fn tsm_in_gtccr_halts_both_timers() {
    let mut mcu = idle(board());
    set(&mut mcu, GTCCR, 0b1000_0001);
    for tccrb in [TCCR0B, TCCR1B] {
        set(&mut mcu, tccrb, 0b010);
    }
    mcu.run(100).unwrap();
    let counts = |mcu: &mut Standalone| [get(mcu, TCNT0), get(mcu, TCNT1)];
    assert_eq!((counts(&mut mcu), get(&mut mcu, GTCCR)), ([0, 0], 0b1000_0001));
    set(&mut mcu, GTCCR, 0);
    mcu.run(100).unwrap();
    let [first, second] = counts(&mut mcu);
    assert!(first == second && first >= 10, "{first}, {second}");
}

// ---- the USI ----

/// Section 14.3.1 and table 11-8: in three-wire mode DO, PB5, has bit 7 of
/// USIDR, a write of USICLK shifts DI, PB4, into it, and USITC toggles USCK,
/// PB6.
#[test]
fn the_usi_shifts_on_pb4_to_pb6() {
    let mut mcu = idle(board());
    driver(&mut mcu, "PB4", Drive::High);
    set(&mut mcu, DDRB, 1 << 5 | 1 << 6);
    set(&mut mcu, USIDR, 0b0110_0000);
    // USIWM 01, USICS 10 and USICLK: the shift register clocks on USCK's rising
    // edge, which USITC makes.
    let mode = 0b01 << 4 | 0b10 << 2 | 1 << 1;
    set(&mut mcu, USICR, mode);
    set(&mut mcu, USISR, 1 << 6);
    mcu.run(4).unwrap();
    let mut out = Vec::new();
    for _ in 0..4 {
        out.push(level(&mcu, "PB5"));
        set(&mut mcu, USICR, mode | 1);
        mcu.run(4).unwrap();
        assert_eq!(level(&mcu, "PB6"), Level::High);
        set(&mut mcu, USICR, mode | 1);
        mcu.run(4).unwrap();
        assert_eq!(level(&mcu, "PB6"), Level::Low);
    }
    assert_eq!(out, [Level::Low, Level::High, Level::High, Level::Low]);
    assert_eq!(get(&mut mcu, USIDR), 0b0000_1111);
    assert_eq!(get(&mut mcu, USISR) & 0x0F, 8);
}

/// Table 11-10: DO has PB5 before OC1B.
#[test]
fn do_has_pb5_before_oc1b() {
    let mut mcu = idle(board());
    set(&mut mcu, DDRB, 1 << 5);
    // Set OC1B on a compare match, which is forced.
    set(&mut mcu, TCCR1A, 0b11 << 4);
    set(&mut mcu, TCCR1B, 1 << 6);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB5"), Level::High, "OC1B");
    set(&mut mcu, USIDR, 0);
    set(&mut mcu, USICR, 0b01 << 4);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB5"), Level::Low, "DO");
}

// ---- the memories ----

/// Section 5.3: the EEPROM has 64 bytes, which the six bits of EEAR address
/// (section 5.5.1). Table 5-1: erase and write take 3.4 ms.
#[test]
fn the_eeprom_keeps_a_byte_at_its_last_address() {
    let mut mcu = build_for(board(), |a| {
        store(a, EEAR, 0xFF);
        a.lds(21, EEAR);
        store(a, EEDR, 0x5A);
        store(a, EECR, 0);
        // EEMPE, and EEPE within four cycles: EECR is I/O address 0x1C.
        a.sbi(0x1C, 2).sbi(0x1C, 1);
        let wait = a.here();
        // sbic EECR, EEPE
        a.word(0x9900 | 0x1C << 3 | 1).rjmp(wait).halt();
    });
    let started = mcu.now();
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 0x3F);
    let contents = mcu.eeprom().contents();
    assert_eq!((contents.len(), contents[63]), (64, 0x5A));
    let took = mcu.now() - started;
    assert!(took > Time::from_us(3_000) && took < Time::from_us(4_000), "{took:?}");
}

/// Table 19-8: a page has 32 words, which PCWORD counts in Z5:1. So the words 0
/// and 31 of the page at 0x0440 are Z = 0x0440 and 0x047E, and the pages beside
/// it stay as they are.
#[test]
fn spm_writes_a_page_of_32_words() {
    let mut mcu = build_for(board().program("SELFPRGEN"), |a| {
        let mut spm = |z: u16, word: u8, bits: u8| {
            a.ldi(30, z as u8).ldi(31, (z >> 8) as u8).ldi(24, word).ldi(25, 0).movw(0, 24);
            // SPMCSR is I/O address 0x37.
            a.ldi(16, bits).out(0x37, 16).word(0x95E8);
        };
        spm(0x0440, 0x11, 1);
        spm(0x047E, 0x22, 1);
        spm(0x0440, 0, 1 << 1 | 1);
        spm(0x0440, 0, 1 << 2 | 1);
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    let words: Vec<_> = (0x0210..0x0250).map(|at| mcu.mem.flash_word(at).unwrap()).collect();
    let mut expected = vec![0xFFFF; 0x40];
    (expected[0x10], expected[0x2F]) = (0x0011, 0x0022);
    assert_eq!(words, expected);
}

/// Section 18.6.3 reads the signature with an RSIG of SPMCSR, which section
/// 18.9.1 does not have: its bits 7 to 5 "are reserved and will always read
/// zero". Bit 5 is RSIG on other chips, and a one written there faults.
#[test]
fn rsig_faults_as_spmcsr_does_not_have_it() {
    let mut mcu = idle(board().program("SELFPRGEN"));
    let what = "a write of a reserved bit of SPMCSR";
    let fault = in_attiny43u(in_peripheral("SPM", PeripheralFault::Undefined { what }));
    assert_eq!(mcu.write(u32::from(SPMCSR), Size::Byte, 1 << 5 | 1), Err(fault));
}

/// Table 9-3: with WDP 0 the watchdog times out after 2K cycles of its 128 kHz
/// oscillator, 16 ms, and with WDIE takes vector 5 of table 10-1.
#[test]
fn the_watchdog_interrupts_after_16_ms() {
    let mut mcu = interrupted(board(), |a| {
        store(a, WDTCSR, 1 << 6);
        a.sei().halt();
    });
    let started = mcu.now();
    step_to(&mut mcu, 4);
    let took = mcu.now() - started;
    assert!((Time::from_us(15_990)..Time::from_us(16_030)).contains(&took), "{took:?}");
}

/// What has no model faults, naming the register: debugWIRE.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, what) in [
        (0x47, "DWDR"),
        // Chapter 22 has these reserved.
        (0x22, "a reserved I/O register"),
        (0x29, "a reserved I/O register"),
        (0x31, "a reserved I/O register"),
        (0x3F, "a reserved I/O register"),
    ] {
        let fault = in_attiny43u(ComponentFault::Unmodelled { what });
        assert_eq!(mcu.read(address, Size::Byte), Err(fault), "{address:#x}");
    }
    assert_eq!(get(&mut mcu, PINB), 0);
}
