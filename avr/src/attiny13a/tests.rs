//! The ATtiny13A at its pins, from DS40002307A.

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
use crate::testing::{Board, WATCHDOG_HZ, build_for, in_peripheral, in_u1, step_to};
use crate::{adc, exint, wdt};

// The registers' addresses in data memory, chapter 20.
const PCMSK: u16 = 0x35;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const EECR: u16 = 0x3C;
const EEDR: u16 = 0x3D;
const EEARL: u16 = 0x3E;
const WDTCR: u16 = 0x41;
const PRR: u16 = 0x45;
const CLKPR: u16 = 0x46;
const GTCCR: u16 = 0x48;
const TCCR0A: u16 = 0x4F;
const OSCCAL: u16 = 0x51;
const TCNT0: u16 = 0x52;
const TCCR0B: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const OCR0A: u16 = 0x56;
const TIFR0: u16 = 0x58;
const TIMSK0: u16 = 0x59;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;
const SPL: u16 = 0x5D;

// MCUCR's bits, section 7.5.2, and those of BODCR, 0x50, section 7.5.1.
const PUD: u8 = 1 << 6;
const SE: u8 = 1 << 5;
const BODS: u8 = 1 << 1;
const BODSE: u8 = 1 << 0;
/// SM1:0 of each mode, table 7-2.
const ADC_NOISE_REDUCTION: u8 = 0b01 << 3;
const POWER_DOWN: u8 = 0b10 << 3;
const RESERVED_MODE: u8 = 0b11 << 3;

/// INT0's and the pin changes' bits in GIMSK and GIFR, sections 9.3.2 and
/// 9.3.3.
const INT0: u8 = 1 << 6;
const PCIE: u8 = 1 << 5;

/// The flags of Timer/Counter0 in TIFR0 and their masks in TIMSK0, sections
/// 11.9.6 and 11.9.7.
const OCF0B: u8 = 1 << 3;
const OCF0A: u8 = 1 << 2;
const TOV0: u8 = 1 << 1;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny13A as it is shipped, but undivided: at 9.6 MHz from its RC
/// oscillator.
fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

/// The fault a run stops with where U1, the ATtiny13A under test, faults with
/// `fault`.
fn in_attiny13a(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

/// A chip on `board` with a vector table, table 9-1: a word for each of the 10
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 10 {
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

fn pin(bit: u8) -> Pin {
    Pin { port: 'B', bit }
}

/// Chapter 22 has the parts, and sections 5.1 to 5.3 and figure 5-2 the
/// memories.
#[test]
fn every_part_of_the_attiny13a_is_built_from_its_description() {
    let chip = description().unwrap();
    assert_eq!(chip.parts.len(), 11);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 21, the instruction set summary, has RJMP and RCALL, but no
/// multiply instructions, JMP or CALL.
#[test]
fn the_attiny13a_has_no_multiply_instructions_jmp_or_call() {
    assert!(!device().multiply);
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny13a(fault)));
    }
}

/// Section 5.1: "The ATtiny13A Program Counter (PC) is nine bits wide", so that
/// RJMP before the start of the flash is one to its end.
#[test]
fn the_program_counter_wraps_at_the_end_of_the_flash() {
    let mut mcu = build_for(board(), |a| {
        // rjmp .-4
        a.word(0xCFFE);
    });
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.pc, 0x1FF);
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// table 10-3 the pins.
#[test]
fn the_models_have_the_attiny13as_vectors_and_pins() {
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(2), None, None, None] };
                expected.int[0] = Some(1);
                assert_eq!(*vectors, expected);
                assert_eq!(int[0], Some(pin(1)));
                assert_eq!(*pcint, Vec::from_iter((0..6).map(|bit| (bit, pin(bit as u8)))));
                // Note 1 of table 7-1.
                assert_eq!((synchronous & 1, *general), (1, true));
            }
            Model::Timer8 { vectors, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (6, 7, 3));
                assert_eq!(*t, Some(pin(2)));
                assert_eq!(*outputs, [Some(pin(0)), Some(pin(1))]);
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (4, 64, 0x3F));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (8, wdt::Kind::Single));
            }
            Model::System { .. } | Model::Gtccr { bits: 0x81, .. } => {}
            Model::Adc { vector, kind, inputs, comparator, ain0, ain1, aref, .. } => {
                assert_eq!((*vector, *comparator), (9, 5));
                assert_eq!(*kind, adc::Kind::Attiny13);
                assert_eq!(*inputs, [5, 2, 4, 3].map(|bit| Some(SignalPin::Port(pin(bit)))));
                assert_eq!((*ain0, *ain1, *aref), (pin(0), Some(pin(1)), None));
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (16, 0x0200));
                assert_eq!(flash.sections, Sections::One { has_rsig: false });
            }
            other => panic!("{other:?}"),
        }
    }
    let expected = ["EXINT", "EEPROM", "ADC", "TC0", "WDT", "SYSTEM", "SPM", "GTCCR"];
    assert_eq!(names, expected);
}

/// Table 10-3: RESET is PB5, and CLKI is PB3. There is no crystal oscillator.
#[test]
fn reset_and_the_external_clock_are_on_port_b() {
    assert_eq!(device().reset_pin, Some(SignalPin::Port(pin(5))));
    assert_eq!((device().xtal1, device().xtal2), (SignalPin::Port(pin(3)), None));
}

/// Section 6.2.4: "The device is shipped with CKSEL = “10”, SUT = “10”, and
/// CKDIV8 programmed. The default clock source setting is therefore the
/// Internal RC Oscillator running at 9.6 MHz with longest start-up time and an
/// initial system clock prescaling of 8."
#[test]
fn a_shipped_attiny13a_runs_from_its_rc_oscillator_at_1_2_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_200_000));
}

/// Table 6-1: 00 is the external clock and 11 the 128 kHz oscillator. Table
/// 6-4: 10 is the RC oscillator at 9.6 MHz, and 01 at 4.8 MHz.
#[test]
fn cksel_selects_the_clock_source() {
    let clock = |cksel| board().fuse("CKSEL", cksel).external_clock(12_000_000).starts_at();
    assert_eq!(clock(0b00), Ok(12_000_000));
    assert_eq!(clock(0b01), Ok(4_800_000));
    assert_eq!(clock(0b10), Ok(9_600_000));
    assert_eq!(clock(0b11), Ok(128_000));
}

/// Table 18-2: 10 % off at most with the factory's calibration, at 4.8 MHz as
/// at 9.6 MHz. Section 6.2.2: "the only difference between 4.8 MHz and 9.6 MHz
/// mode is an internal clock divider".
#[test]
fn both_frequencies_of_the_rc_oscillator_are_off_by_as_much() {
    for (cksel, low, high) in [(0b10, 8_640_000, 10_560_000), (0b01, 4_320_000, 5_280_000)] {
        let clock = |param| {
            let board = board().fuse("CKSEL", cksel).param("fRC", param).unwrap();
            board.starts_at()
        };
        assert_eq!(clock(Param::Minimum), Ok(low));
        assert_eq!(clock(Param::Maximum), Ok(high));
    }
}

/// Table 18-3: an external clock of up to 20 MHz, on CLKI, PB3.
#[test]
fn an_external_clock_goes_up_to_20_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b00).external_clock(hz);
    assert_eq!(config(20_000_000).starts_at(), Ok(20_000_000));
    assert!(config(20_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Tables 6-3, 6-5 and 6-6: 14 CK from reset, with 512 or 8192 cycles of the
/// watchdog oscillator more, by table 6-2. SUT 11 is reserved. Note 2 of table
/// 6-5 and note 1 of table 6-6: with RSTDISBL programmed it is 14 CK and 4 ms
/// at least.
#[test]
fn sut_selects_the_start_up_time_of_every_clock_source() {
    for cksel in 0..4 {
        let start_up = |board: Board, sut| {
            let board = board.external_clock(8_000_000).fuse("CKSEL", cksel).fuse("SUT", sut);
            board.config.delay(0, WATCHDOG_HZ).map(|delay| (delay.ck, delay.time_out))
        };
        let expected = [Ok((14, 0)), Ok((14, 512)), Ok((14, 8_192))];
        assert_eq!([0, 1, 2].map(|sut| start_up(board(), sut)), expected, "{cksel:02b}");
        let why = format!("SUT = 11 is reserved for CKSEL = {cksel:02b}");
        assert_eq!(start_up(board(), 3), Err(why));
        let shortest = if cksel == 0b00 { 0 } else { 512 };
        assert_eq!(start_up(board().program("RSTDISBL"), 0), Ok((14, shortest)));
    }
}

/// Table 17-4: the low fuse byte has SPIEN, EESAVE, WDTON and CKDIV8 in bits 7
/// to 4, and table 17-3 the high one RSTDISBL in bit 0.
#[test]
fn the_fuse_bytes_have_the_bits_of_tables_17_3_and_17_4() {
    let board = Board::new(device()).fuses(&[0b0111_1001, 0b1111_1111]);
    assert_eq!(board.starts_at(), Ok(4_800_000));
    let board = Board::new(device()).fuses(&[0b0110_1001, 0b1111_1111]);
    assert_eq!(board.starts_at(), Ok(600_000));
}

/// Section 6.4.1: OSCCAL has seven bits, of which the highest "is reserved" and
/// "will always read as zero".
#[test]
fn osccal_has_seven_bits() {
    let mut mcu = build_for(board().calibration(0x55), |a| {
        a.lds(20, OSCCAL).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0x55);
    let why = board().calibration(0x80).starts_at().unwrap_err();
    assert!(why.contains("OSCCAL has too few bits"), "{why}");
}

/// Section 6.4.2: CLKPS changes the system clock at run time, after CLKPCE.
#[test]
fn clkpr_divides_the_clock() {
    let mut mcu = build_for(board(), |a| {
        store(a, CLKPR, 0x80);
        store(a, CLKPR, 0b0010);
        a.lds(20, CLKPR).nop().nop().nop().halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.chip.clock().nominal_hz()), (0b0010, 2_400_000));
}

/// Table 18-6: the brown-out detector resets the chip below the level that
/// BODLEVEL1:0 selects, and is off with 11. Section 8.5.1: BORF tells.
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
    assert_eq!([resets(0b00, 4.4), resets(0b00, 4.2)], [false, true]);
    assert_eq!([resets(0b01, 2.8), resets(0b01, 2.6)], [false, true]);
    assert_eq!([resets(0b10, 1.9), resets(0b11, 1.9)], [false, false]);
}

/// Section 4.6.1: SPL starts at RAMEND, 0x9F. Figure 5-2 has the SRAM from
/// 0x60, and there is no SPH.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, SPL).ldi(16, 0xA5).push(16).lds(21, SPL).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..22], [0x9F, 0x9E]);
    assert_eq!(mcu.mem.peek(RAM_END), Some(0xA5));
}

/// Section 10.2: PORTB drives its pins where DDRB has them be outputs. Figure
/// 1-1: port B has PB0 to PB5 only, and PB5 is RESET.
#[test]
fn the_port_drives_its_pins() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRB, 0x1F);
        store(a, PORTB, 0b1_0110);
        a.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    for bit in 0..5 {
        let expected = if 0b1_0110 & 1 << bit != 0 { Level::High } else { Level::Low };
        let level = mcu.nets().level(mcu.pad(&format!("PB{bit}")).unwrap());
        assert_eq!(level, expected, "PB{bit}");
    }
    assert!(mcu.pad("PB6").is_err());
}

/// Section 10.2.1: with PUD, bit 6 of MCUCR, the pull-ups are disabled "even if
/// the DDxn and PORTxn Registers are configured to enable the pull-ups".
#[test]
fn pud_in_bit_6_of_mcucr_disables_the_pull_ups() {
    let mut mcu = build_for(board(), |a| {
        store(a, PORTB, 1);
        a.nop();
        store(a, MCUCR, PUD);
        a.lds(20, MCUCR).halt();
    });
    let pb0 = mcu.pad("PB0").unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], PUD);
    let levels: Vec<_> = mcu.nets().history(pb0).iter().map(|&(_, level)| level).collect();
    assert_eq!(levels, [Level::Floating, Level::High, Level::Floating]);
}

/// Section 7.5.2: bits 7 and 2 of MCUCR, which other chips have BODS and BODSE
/// in, are reserved and read as zero. The others keep what is written.
#[test]
fn mcucr_has_two_reserved_bits() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, 0xFF);
        a.lds(20, MCUCR);
        store(a, MCUCR, 0);
        a.lds(21, MCUCR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0b0111_1011, 0));
}

/// What BODCR reads as after both its bits, `before` NOPs, `second`, and
/// `after` NOPs, or the fault.
fn bodcr(before: usize, second: u8, after: usize) -> Result<u8, Fault> {
    let mut mcu = build_for(board(), |a| {
        a.ldi(16, BODS | BODSE).ldi(17, second);
        // `out` takes a cycle: BODCR is I/O address 0x30.
        a.out(0x30, 16);
        (0..before).for_each(|_| _ = a.nop());
        a.out(0x30, 17);
        (0..after).for_each(|_| _ = a.nop());
        a.input(20, 0x30).halt();
    });
    mcu.run(100).map(|_| mcu.cpu.r[20])
}

/// Section 7.5.1: "First, both BODS and BODSE must be set to one. Second,
/// within four clock cycles, BODS must be set to one and BODSE must be set to
/// zero." BODS "is automatically cleared after three clock cycles".
#[test]
fn bods_takes_its_sequence_in_bodcr() {
    assert_eq!([0, 2, 3].map(|after| bodcr(0, BODS, after)), [Ok(BODS), Ok(BODS), Ok(0)]);
    assert_eq!(bodcr(3, BODS, 0), Ok(BODS));
    assert_eq!(bodcr(4, BODS, 0), Ok(0), "too late");
}

/// The datasheet does not say what these do.
#[test]
fn writes_that_the_sequence_does_not_have_fault() {
    let undefined = |what| {
        let fault = in_peripheral("SYSTEM", PeripheralFault::Undefined { what });
        Err(in_attiny13a(fault))
    };
    let again = "a write of BODSE while it is set (BODCR)";
    assert_eq!(bodcr(0, BODS | BODSE, 0), undefined(again));
    assert_eq!(bodcr(4, BODSE, 0), undefined("a write of BODSE without BODS (BODCR)"));
}

/// How long a chip on `board` takes from a pin change in power-down mode to the
/// pin change's vector, with the brown-out detector turned off in sleep or not.
fn wake_up(board: Board, bods: bool) -> Time {
    let mut mcu = interrupted(board, |a| {
        store(a, PCMSK, 1 << 2);
        store(a, GIMSK, PCIE);
        store(a, MCUCR, SE | POWER_DOWN);
        a.ldi(16, BODS | BODSE).ldi(17, BODS).sei();
        if bods {
            a.out(0x30, 16).out(0x30, 17);
        }
        a.sleep().halt();
    });
    let pin = driver(&mut mcu, "PB2", Drive::High);
    mcu.start().unwrap();
    mcu.advance_to(Time::from_ms(1)).unwrap();
    assert!(mcu.cpu.sleeping);
    let at = mcu.now();
    mcu.drive(pin, Drive::Low);
    step_to(&mut mcu, 2);
    mcu.now() - at
}

/// Section 7.2: "When the BOD has been disabled, the wake-up time from sleep
/// mode will be approximately 60µs to ensure that the BOD is working correctly
/// before the MCU continues executing code."
#[test]
fn with_bods_waking_takes_60_us() {
    let bod = || board().fuse("BODLEVEL", 0b01);
    let took = wake_up(bod(), true);
    // And some cycles of 104 ns to the interrupt's vector.
    assert!((Time::from_us(60)..Time::from_us(62)).contains(&took), "{took:?}");
    assert!(wake_up(bod(), false) < Time::from_us(3));
    // Without the detector there is nothing to turn off.
    assert_eq!(wake_up(board(), true), wake_up(board(), false));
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
/// sleep mode, and an edge on INT0 only from idle mode.
#[test]
fn int0_and_the_pin_changes_wake_the_chip_as_in_table_7_1() {
    let int0 = |a: &mut Asm| store(a, GIMSK, INT0);
    let pcint2 = |a: &mut Asm| {
        store(a, PCMSK, 1 << 2);
        store(a, GIMSK, PCIE);
    };
    let (level, falling) = (0b00, 0b10);
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN] {
        assert!(woken(SE | mode | falling, "PB2", pcint2), "a pin change, {mode:#x}");
        assert_eq!(woken(SE | mode | falling, "PB1", int0), mode == 0, "an edge, {mode:#x}");
        // A level has to be held until the chip is awake, and then interrupts
        // again and again: section 9.2.1.
        let mut mcu = interrupted(board(), |a| {
            int0(a);
            store(a, MCUCR, SE | mode | level);
            a.sei().sleep().halt();
        });
        let pin = driver(&mut mcu, "PB1", Drive::High);
        mcu.start().unwrap();
        assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
        assert!(mcu.cpu.sleeping);
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
    }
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
    assert_eq!(mcu.run(100), Err(in_attiny13a(fault)));
}

/// Sections 9.3.2 to 9.3.4: INT0 and PCIE are bits 6 and 5 of GIMSK, PCMSK has
/// six bits, and the others read as zero.
#[test]
fn gimsk_and_pcmsk_have_the_bits_of_their_sections() {
    let mut mcu = build_for(board(), |a| {
        store(a, PORTB, 0x1F);
        store(a, PCMSK, 0xFF);
        store(a, GIMSK, 0xFF);
        a.lds(20, GIMSK).lds(21, PCMSK).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (INT0 | PCIE, 0x3F));
}

/// Table 9-2: ISC01 and ISC00 in MCUCR at 10 have a falling edge of INT0, PB1,
/// set INTF0, bit 6 of GIFR. Section 9.3.3: a change of a pin that PCMSK
/// selects sets PCIF, bit 5.
#[test]
fn a_falling_edge_on_pb1_sets_intf0_and_pcif() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, 0b10);
        store(a, PCMSK, 1 << 1);
        a.nop().nop().nop();
        store(a, GIFR, 0xFF);
        a.lds(19, GIFR);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(20, GIFR).halt();
    });
    let pb1 = driver(&mut mcu, "PB1", Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(pb1, Drive::Low, mcu.time_of_cycle(30));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[19..21], [0, INT0 | PCIE]);
}

/// Section 11.9: Timer/Counter0 toggles OC0A, PB0, on compare match in CTC
/// mode. Table 9-1 has it request vector 7, TIM0_COMPA, with OCIE0A, bit 2 of
/// TIMSK0.
#[test]
fn timer_0_toggles_pb0_and_interrupts() {
    let mut mcu = interrupted(board(), |a| {
        store(a, DDRB, 1);
        store(a, OCR0A, 95);
        store(a, TCCR0A, 0b0100_0010);
        store(a, TIMSK0, OCF0A);
        store(a, TCCR0B, 1);
        a.sei().halt();
    });
    let pb0 = mcu.pad("PB0").unwrap();
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 10);
    let edges: Vec<_> = mcu.nets().history(pb0).iter().map(|&(at, _)| at).collect();
    // 96 cycles of 9.6 MHz.
    let [.., a, b, c] = edges[..] else { panic!("{edges:?}") };
    assert_eq!([b - a, c - b], [Time::from_us(10); 2]);
}

/// Sections 11.9.6 and 11.9.7: OCF0B, OCF0A and TOV0 are bits 3 to 1 of TIFR0,
/// as their masks of TIMSK0, and the other bits read as zero. A one written to
/// a flag clears it alone.
#[test]
fn timer_0s_flags_are_bits_3_to_1() {
    let mut mcu = build_for(board(), |a| {
        store(a, TIMSK0, 0xFF);
        a.lds(20, TIMSK0);
        store(a, TIMSK0, 0);
        store(a, OCR0A, 0x20);
        store(a, TCNT0, 0xF0);
        store(a, TCCR0B, 1);
        (0..20).for_each(|_| _ = a.nop());
        // OCR0B is 0.
        a.lds(21, TIFR0);
        store(a, TIFR0, TOV0);
        a.lds(22, TIFR0);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(23, TIFR0).halt();
    });
    assert_eq!(mcu.run(300), Ok(Stop::Halted));
    let expected = [OCF0B | OCF0A | TOV0, OCF0B | TOV0, OCF0B, OCF0B | OCF0A];
    assert_eq!(mcu.cpu.r[20..24], expected);
}

/// Section 12.4.1: TSM, bit 7 of GTCCR, holds PSR10, bit 0, set, so that
/// Timer/Counter0 halts. The other bits read as zero.
#[test]
fn tsm_in_gtccr_halts_timer_0() {
    let mut mcu = build_for(board(), |a| {
        store(a, GTCCR, 0xFF);
        store(a, TCCR0B, 0b010);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(20, TCNT0).lds(21, GTCCR);
        store(a, GTCCR, 0);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(22, TCNT0).halt();
    });
    assert_eq!(mcu.run(500), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 0b1000_0001));
    assert!(mcu.cpu.r[22] >= 5, "{}", mcu.cpu.r[22]);
}

/// Section 7.5.3: PRTIM0, bit 1 of PRR, stops Timer/Counter0's clock. Bits 7 to
/// 2 read as zero.
#[test]
fn prtim0_stops_timer_0() {
    let mut mcu = build_for(board(), |a| {
        store(a, TCCR0B, 1);
        store(a, PRR, 0b10);
        a.lds(21, PRR);
        (0..20).for_each(|_| _ = a.nop());
        store(a, PRR, 0);
        a.lds(20, TCNT0).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert!(mcu.cpu.r[20] < 10, "{}", mcu.cpu.r[20]);
    assert_eq!(mcu.cpu.r[21], 0b10);
}

/// Write 0x5A to the last byte of the EEPROM, wait for EEPE to clear and read
/// it back into r21, with EEARL as it reads in r20.
fn eeprom_write(a: &mut Asm) {
    store(a, EEARL, 0xFF);
    a.lds(20, EEARL);
    store(a, EEDR, 0x5A);
    store(a, EECR, 0);
    // EEMPE and EEPE: EECR is I/O address 0x1C.
    a.sbi(0x1C, 2).sbi(0x1C, 1);
    // SBIC EECR, EEPE.
    let wait = a.here();
    a.word(0x9900 | 0x1C << 3 | 1).rjmp(wait);
    store(a, EEDR, 0);
    a.sbi(0x1C, 0).lds(21, EEDR).halt();
}

/// Section 5.3: the EEPROM has 64 bytes. Section 5.5.1: bits 7 and 6 of EEARL
/// "will always read as zero", and there is no EEARH. Table 5-1: a write takes
/// 3.4 ms.
#[test]
fn eearl_alone_addresses_the_64_bytes_of_the_eeprom() {
    let mut mcu = build_for(board(), eeprom_write);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..22], [0x3F, 0x5A]);
    let contents = mcu.eeprom().contents();
    assert_eq!((contents.len(), contents[0x3F]), (64, 0x5A));
    assert!(mcu.now() > Time::from_us(3_400), "{:?}", mcu.now());
}

/// DS80000857A section 2.2.1, of every revision: "Writing the EEPROM at VCC
/// below 1.9V might fail." Reading it does not.
#[test]
fn an_eeprom_write_below_1_9_v_is_a_finding() {
    let kinds = |volts: f64, program: fn(&mut Asm)| {
        // 1.2 MHz, which figure 18-1 allows at 1.8 V.
        let mut mcu = build_for(board().program("CKDIV8"), program);
        mcu.volts_set(volts);
        mcu.sim.allow(FindingKind::SupplyRange);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        mcu.sim.findings().iter().map(|finding| finding.kind).collect::<Vec<_>>()
    };
    let read = |a: &mut Asm| {
        store(a, EEARL, 0);
        a.sbi(0x1C, 0).halt();
    };
    assert_eq!(kinds(1.85, eeprom_write), [FindingKind::SupplyRange]);
    assert_eq!(kinds(1.95, eeprom_write), []);
    assert_eq!(kinds(1.85, read), []);
}

/// Table 8-2: with WDP 0 the watchdog times out after 2K cycles of its 128 kHz
/// oscillator, 16 ms, and with WDTIE takes vector 9 of table 9-1.
#[test]
fn the_watchdog_interrupts_after_16_ms() {
    let mut mcu = interrupted(board(), |a| {
        store(a, WDTCR, 1 << 6);
        a.sei().halt();
    });
    let started = mcu.now();
    step_to(&mut mcu, HANDLER);
    let took = mcu.now() - started;
    assert!((Time::from_us(15_990)..Time::from_us(16_030)).contains(&took), "{took:?}");
}

/// Table 8-1: a time-out starts the chip again if WDE is set, and section 8.5.1
/// has WDRF, bit 3 of MCUSR, tell.
#[test]
fn the_watchdog_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(18, MCUSR);
        store(a, WDTCR, 1 << 3);
        let wait = a.here();
        a.nop().rjmp(wait);
    });
    // It times out again and again, as WDRF sets WDE.
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[18], 0b1001);
}

/// What has no model faults, naming the register: debugWIRE. Chapter 20 has the
/// others reserved, among them those that the ATtiny85 has GPIOR0, USICR and
/// SPH at.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, what) in [
        (0x4E, "DWDR"),
        (0x2D, "a reserved I/O register"),
        (0x31, "a reserved I/O register"),
        (0x3F, "a reserved I/O register"),
        (0x5E, "a reserved I/O register"),
    ] {
        let fault = in_attiny13a(ComponentFault::Unmodelled { what });
        assert_eq!(mcu.read(address, Size::Byte), Err(fault), "{address:#x}");
    }
}

/// Section 8.2.2: a low level on RESET, PB5, resets the chip, longer than tRST
/// of table 18-4.
#[test]
fn a_low_level_on_pb5_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PB5", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 8.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Table 18-1: PB0 and PB1 sink 20 mA at 0.8 V, or through 40 Ω, and PB2 to PB4
/// 10 mA, or through 80 Ω. Figure 19-44: PB5, with RSTDISBL programmed, sinks 3
/// mA at 0.54 V, or through 180 Ω.
#[test]
fn the_pins_have_three_drive_strengths() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRB, 0x3F);
        a.halt();
    });
    let rails = mcu.rails;
    for (pin, ohms) in [("PB0", 40.0), ("PB1", 40.0), ("PB2", 80.0), ("PB4", 80.0), ("PB5", 180.0)]
    {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        assert!((low - vcc * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
}
