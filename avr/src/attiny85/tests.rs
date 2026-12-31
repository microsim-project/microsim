//! The ATtiny85 at its pins, from doc2586Q.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::device::{Model, Pin, SignalPin};
use crate::spm::Sections;
use crate::testing::{Board, build_for, in_peripheral, in_u1, step_to};
use crate::{adc, exint, usi, wdt};

// The registers' addresses in data memory, chapter 23.
const PCMSK: u16 = 0x35;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const EECR: u16 = 0x3C;
const EEDR: u16 = 0x3D;
const EEARL: u16 = 0x3E;
const EEARH: u16 = 0x3F;
const PRR: u16 = 0x40;
const WDTCR: u16 = 0x41;
const PLLCSR: u16 = 0x47;
const OCR0A: u16 = 0x49;
const TCCR0A: u16 = 0x4A;
const GTCCR: u16 = 0x4C;
const OCR1C: u16 = 0x4D;
const OCR1A: u16 = 0x4E;
const TCNT1: u16 = 0x4F;
const TCCR1: u16 = 0x50;
const TCNT0: u16 = 0x52;
const TCCR0B: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const TIFR: u16 = 0x58;
const TIMSK: u16 = 0x59;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;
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

/// INT0's and the pin changes' bits in GIMSK and GIFR, sections 9.3.2 and
/// 9.3.3.
const INT0: u8 = 1 << 6;
const PCIE: u8 = 1 << 5;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny85 as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator.
fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

/// The fault a run stops with where U1, the ATtiny85 under test, faults with
/// `fault`.
fn in_attiny85(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

/// A chip on `board` with a vector table, table 9-1: a word for each of the 15
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 15 {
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

fn pin(port: char, bit: u8) -> Pin {
    Pin { port, bit }
}

/// Section 25.3 has the parts, and sections 5.1 to 5.3 and figure 5-2 the
/// memories.
#[test]
fn every_part_of_the_attiny85_is_built_from_its_description() {
    let chip = crate::attiny25_family::attiny85().unwrap();
    assert_eq!(chip.parts.len(), 8);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 24, the instruction set summary, has no multiply instructions.
#[test]
fn the_attiny85_has_no_multiply_instructions() {
    assert!(!device().multiply());
}

/// Chapter 24 has RJMP and RCALL, but neither JMP nor CALL.
#[test]
fn the_attiny85_has_neither_jmp_nor_call() {
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny85(fault)));
    }
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// table 10-3 the pins.
#[test]
fn the_models_have_the_attiny85s_vectors_and_pins() {
    let pb = |bit| pin('B', bit);
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(2), None, None, None] };
                expected.int[0] = Some(1);
                assert_eq!(*vectors, expected);
                assert_eq!(int[0], Some(pb(2)));
                assert_eq!(*pcint, Vec::from_iter((0..6).map(|bit| (bit, pb(bit as u8)))));
                // Note 1 of table 7-1.
                assert_eq!((synchronous & 1, *general), (1, true));
            }
            Model::Timer8 { vectors, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (10, Some(11), 5));
                assert_eq!(*t, Some(pb(2)));
                assert_eq!(*outputs, [Some(pb(0)), Some(pb(1))]);
            }
            Model::FastTimer { vectors, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (3, 9, 4));
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (6, 512, 0x01FF));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (12, wdt::Kind::Single));
            }
            Model::System { .. } | Model::Gpior { .. } | Model::Gtccr { .. } => {}
            Model::Adc { vector, kind, inputs, comparator, ain, aref, .. } => {
                assert_eq!((*vector, *comparator), (8, 7));
                assert_eq!(*kind, adc::Kind::Attiny25);
                assert_eq!(*inputs, [5, 2, 4, 3].map(|bit| Some(SignalPin::Port(pb(bit)))));
                assert_eq!((ain, *aref), (&vec![pb(0), pb(1)], Some(pb(0))));
            }
            Model::Usi { vectors, pins, .. } => {
                assert_eq!((vectors.start, vectors.overflow), (13, 14));
                let [data_in, data_out, usck] = [0, 1, 2].map(pb);
                assert_eq!(*pins, [usi::Pins { data_in, data_out, usck }]);
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (32, 0x1000));
                assert_eq!(flash.sections, Sections::One { has_rsig: true });
            }
            other => panic!("{other:?}"),
        }
    }
    let expected =
        ["EXINT", "EEPROM", "ADC", "TC0", "TC1", "USI", "WDT", "SYSTEM", "GPIOR", "SPM", "GTCCR"];
    assert_eq!(names, expected);
}

/// Table 10-3: RESET is PB5, and XTAL1 and XTAL2 are PB3 and PB4.
#[test]
fn reset_and_the_crystal_are_on_port_b() {
    let pb = |bit| SignalPin::Port(pin('B', bit));
    assert_eq!(device().reset_pin, Some(pb(5)));
    assert_eq!((device().xtal1, device().xtal2), (pb(3), Some(pb(4))));
}

/// Section 6.2.7: "The device is shipped with CKSEL = \"0010\", SUT = \"10\",
/// and CKDIV8 programmed. The default clock source setting is therefore the
/// Internal RC Oscillator running at 8 MHz with longest start-up time and an
/// initial system clock prescaling of 8, resulting in 1.0 MHz system clock."
#[test]
fn a_shipped_attiny85_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6-1. Section 6.2.3: the ATtiny15's mode, 0011, runs at 1.6 MHz, and is
/// not modelled.
#[test]
fn the_other_clock_options_are_refused() {
    for cksel in [0b0101, 0b0111] {
        let why = format!("CKSEL = {cksel:04b} is reserved");
        assert_eq!(board().fuse("CKSEL", cksel).starts_at(), Err(why));
    }
    let why = board().fuse("CKSEL", 0b0011).starts_at().unwrap_err();
    assert!(why.contains("ATtiny15"), "{why}");
}

/// Table 21-3: an external clock of up to 20 MHz, on CLKI, PB3.
#[test]
fn an_external_clock_goes_up_to_20_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(config(20_000_000).starts_at(), Ok(20_000_000));
    assert!(config(20_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Table 6-4: with CKSEL 0001 the chip runs from the PLL, at 16 MHz. Section
/// 6.2.2: "the PLL output is divided by four", and "the PLL is always enabled"
/// so that PLLE, bit 1 of PLLCSR, reads as set, with PLOCK, bit 0.
#[test]
fn the_pll_as_the_clock_source_gives_16_mhz() {
    let config = || board().fuse("CKSEL", 0b0001);
    assert_eq!(config().starts_at(), Ok(16_000_000));
    let mut mcu = build_for(config(), |a| {
        a.lds(20, PLLCSR).halt();
    });
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20] & 0b11, 0b11);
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

/// Section 7.5.1 has the bits of MCUCR, which all keep what is written to them
/// but for the two of the BOD, written one at a time here as 0.
#[test]
fn mcucr_keeps_the_sleep_mode_and_the_sense_control() {
    let bits = PUD | SE | RESERVED_MODE | 0b11;
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, bits);
        a.lds(20, MCUCR);
        store(a, MCUCR, 0);
        a.lds(21, MCUCR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (bits, 0));
}

/// Section 7.5.1: "To disable BOD in relevant sleep modes, both BODS and BODSE
/// must first be set to one. Then [...] BODS must be set to one and BODSE must
/// be set to zero within four clock cycles", and BODS "is automatically cleared
/// after three clock cycles".
#[test]
fn bods_takes_its_sequence_in_bits_7_and_2() {
    let after = |nops: usize| {
        let mut mcu = build_for(board(), |a| {
            a.ldi(16, BODS | BODSE).ldi(17, BODS);
            // `out` takes a cycle: MCUCR is I/O address 0x35.
            a.out(0x35, 16).out(0x35, 17);
            (0..nops).for_each(|_| _ = a.nop());
            a.input(20, 0x35).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.cpu.r[20]
    };
    assert_eq!([after(0), after(2), after(3)], [BODS, BODS, 0]);
}

/// Whether a chip that sleeps with `mcucr` in MCUCR takes an interrupt in the
/// 100 ms after the pin `wake` falls. `setup` enables the interrupt.
fn woken(board: Board, mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> Result<bool, Fault> {
    let mut mcu = interrupted(board, |a| {
        setup(a);
        store(a, MCUCR, mcucr);
        a.sei().sleep().halt();
    });
    let pin = driver(&mut mcu, wake, Drive::High);
    mcu.start()?;
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000))?, Stop::Deadline);
    assert!(mcu.cpu.sleeping);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late)?;
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    Ok(!mcu.cpu.sleeping)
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
        let wakes = |sense: u8, setup: fn(&mut Asm)| {
            woken(board(), SE | mode | sense, "PB2", setup).unwrap()
        };
        assert!(wakes(falling, pcint2), "a pin change, {mode:#x}");
        assert_eq!(wakes(falling, int0), mode == 0, "an edge, {mode:#x}");
        // A level has to be held until the chip is awake, and then interrupts
        // again and again: section 9.2.1.
        let mut mcu = interrupted(board(), |a| {
            int0(a);
            store(a, MCUCR, SE | mode | level);
            a.sei().sleep().halt();
        });
        let pin = driver(&mut mcu, "PB2", Drive::High);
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
    assert_eq!(mcu.run(100), Err(in_attiny85(fault)));
}

/// How long a chip on `board` takes from a pin change in power-down mode to the
/// pin change's vector, with the brown-out detector turned off in sleep or not.
fn wake_up(board: Board, bods: bool) -> Time {
    let mut mcu = interrupted(board, |a| {
        store(a, PCMSK, 1 << 2);
        store(a, GIMSK, PCIE);
        a.ldi(16, BODS | BODSE).ldi(17, BODS | SE | POWER_DOWN).ldi(18, SE | POWER_DOWN);
        // MCUCR is I/O address 0x35.
        a.sei().out(0x35, 18);
        if bods {
            a.out(0x35, 16).out(0x35, 17);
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
/// mode will be the same as that for wakeing up from RESET." Table 6-7: the RC
/// oscillator takes 6 CK from power-down, and from a reset 14 CK more, with 4
/// ms or 64 ms as SUT selects.
#[test]
fn with_bods_waking_takes_as_long_as_from_a_reset() {
    let bod = |sut| board().fuse("BODLEVEL", 0b101).fuse("SUT", sut);
    for (sut, cycles, ms) in [(0b00, 14, 0), (0b01, 14, 4), (0b10, 14, 64)] {
        let longer = wake_up(bod(sut), true) - wake_up(bod(sut), false);
        assert_eq!(longer, Time::from_ns(125 * cycles) + Time::from_ms(ms), "SUT = {sut:02b}");
    }
    // Without the detector there is nothing to turn off.
    let without = || board().fuse("SUT", 0b01);
    assert_eq!(wake_up(without(), true), wake_up(without(), false));
}

/// Section 7.5.1: "The SE bit must be written to logic one to make the MCU
/// enter the sleep mode when the SLEEP instruction is executed."
#[test]
fn sleep_does_nothing_with_se_clear() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, POWER_DOWN);
        a.sleep().ldi(20, 1).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// INTF0 after PB2 falls, stays low and rises again, with `isc` in ISC01:0. The
/// program clears it in between by writing a one, section 9.3.3.
fn intf0(isc: u8) -> [u8; 3] {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, isc);
        a.ldi(17, INT0).sts(GIFR, 17);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(20, GIFR).sts(GIFR, 17);
        a.lds(21, GIFR);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(22, GIFR).halt();
    });
    let pb2 = driver(&mut mcu, "PB2", Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(pb2, Drive::Low, mcu.time_of_cycle(20));
    mcu.driver_schedule(pb2, Drive::High, mcu.time_of_cycle(65));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    [20, 21, 22].map(|r| mcu.cpu.r[r])
}

/// Table 9-2: ISC01 and ISC00 in MCUCR select the low level, any change, the
/// falling or the rising edge. Section 9.3.3: INTF0 "is always cleared when
/// INT0 is configured as a level interrupt".
#[test]
fn isc0_in_mcucr_selects_what_sets_intf0() {
    assert_eq!(intf0(0b00), [0, 0, 0], "low level");
    assert_eq!(intf0(0b01), [INT0, 0, INT0], "any change");
    assert_eq!(intf0(0b10), [INT0, 0, 0], "falling edge");
    assert_eq!(intf0(0b11), [0, 0, INT0], "rising edge");
}

/// Sections 9.3.2 and 9.3.3: INT0 and PCIE are bits 6 and 5 of GIMSK, and the
/// other bits read as zero.
#[test]
fn gimsk_has_the_masks_of_the_two_interrupts() {
    let mut mcu = build_for(board(), |a| {
        store(a, GIMSK, 0xFF);
        a.lds(20, GIMSK).lds(21, GIFR).halt();
    });
    driver(&mut mcu, "PB2", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (INT0 | PCIE, 0));
}

/// Section 9.3.4: each bit of PCMSK, 5 to 0, selects whether a change of its
/// pin counts, and the others read as zero. Section 9.3.3: the change sets
/// PCIF, bit 5 of GIFR, which a one written to it clears.
#[test]
fn a_change_of_a_selected_pin_sets_pcif() {
    for (mask, changes) in [(1 << 1, false), (1 << 4, true), (0xFF, true)] {
        let mut mcu = build_for(board(), |a| {
            // PB5 is RESET, which its pull-up holds.
            store(a, PORTB, 0b0_1111);
            store(a, PCMSK, mask);
            a.nop().nop().nop();
            store(a, GIFR, PCIE);
            a.lds(19, PCMSK);
            (0..40).for_each(|_| _ = a.nop());
            a.lds(20, GIFR);
            store(a, GIFR, PCIE);
            a.lds(21, GIFR).halt();
        });
        let pb4 = driver(&mut mcu, "PB4", Drive::Low);
        mcu.start().unwrap();
        mcu.driver_schedule(pb4, Drive::High, mcu.time_of_cycle(30));
        assert_eq!(mcu.run(200), Ok(Stop::Halted));
        let expected = if changes { PCIE } else { 0 };
        assert_eq!(mcu.cpu.r[19..22], [mask & 0x3F, expected, 0], "{mask:#x}");
    }
}

/// Section 11.9: Timer/Counter0 toggles OC0A, PB0, on compare match in CTC
/// mode. Table 9-1 has it request vector 11, TIMER0_COMPA, with OCIE0A, bit 4
/// of TIMSK.
#[test]
fn timer_0_toggles_pb0_and_interrupts() {
    let mut mcu = interrupted(board(), |a| {
        store(a, DDRB, 1);
        store(a, OCR0A, 99);
        store(a, TCCR0A, 0b0100_0010);
        store(a, TIMSK, 1 << 4);
        store(a, TCCR0B, 1);
        a.sei().halt();
    });
    let pb0 = mcu.pad("PB0").unwrap();
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 9);
    let edges: Vec<_> = mcu.nets().history(pb0).iter().map(|&(at, _)| at).collect();
    // 100 cycles of 125 ns.
    let [.., a, b, c] = edges[..] else { panic!("{edges:?}") };
    assert_eq!([b - a, c - b], [Time::from_ns(12_500); 2]);
}

/// Table 12-1: with COM1A 01 Timer/Counter1's OC1A, PB1, and its complement,
/// PB0, change on each compare match and as TCNT1 clears. Section 12.2.2: from
/// the PLL's 64 MHz a period of OCR1C + 1 = 64 steps takes 1 µs. Section
/// 12.3.9: PLLE, PLOCK and PCKE are bits 1, 0 and 2 of PLLCSR.
#[test]
fn timer_1_makes_a_complementary_pwm_of_1_mhz_from_the_pll() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRB, 0b11);
        store(a, PLLCSR, 1 << 1);
        // Section 12.2.1: "wait 100 µs for PLL to stabilize. Next, poll the
        // PLOCK bit until it is set".
        a.ldi(24, 250).ldi(25, 0);
        let waiting = a.here();
        a.sbiw(24, 1).brne(waiting);
        let wait = a.here();
        a.lds(17, PLLCSR).cpi(17, 0b11).brbc(1, wait);
        store(a, PLLCSR, 1 << 2 | 1 << 1);
        store(a, OCR1C, 63);
        store(a, OCR1A, 16);
        store(a, TCCR1, 1 << 6 | 0b01 << 4 | 1);
        let done = a.here();
        a.nop().rjmp(done);
    });
    let [pb1, pb0] = ["PB1", "PB0"].map(|pin| mcu.pad(pin).unwrap());
    assert_eq!(mcu.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    let edges = |net| mcu.nets().history(net).to_vec();
    let [.., (first, a), (_, b), (third, _)] = edges(pb1)[..] else { panic!() };
    assert_eq!((third - first, a != b), (Time::from_us(1), true));
    let [.., (at, level)] = edges(pb0)[..] else { panic!() };
    let [.., (other_at, other)] = edges(pb1)[..] else { panic!() };
    assert_eq!((at, level != other), (other_at, true));
}

/// Sections 11.9.7, 11.9.8, 12.3.7 and 12.3.8: TIMSK and TIFR have the bits of
/// both timers, and bits 7 and 0 read as zero. Each vector clears its own flag
/// alone.
#[test]
fn the_timers_share_timsk_and_tifr() {
    let mut mcu = build_for(board(), |a| {
        a.rjmp(HANDLER);
        // Vector 4, TIMER1_OVF of table 9-1 as counted from 0.
        while a.here() < 4 {
            a.nop();
        }
        a.lds(21, TIFR).ldi(16, 0).sts(TIMSK, 16).reti();
        while a.here() < HANDLER {
            a.nop();
        }
        store(a, TIMSK, 0xFF);
        a.lds(19, TIMSK);
        store(a, TIMSK, 1 << 2);
        store(a, TCNT0, 0xFD);
        store(a, TCNT1, 0xF0);
        store(a, TCCR0B, 1);
        store(a, TCCR1, 1);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(20, TIFR).sei().nop().nop().halt();
    });
    assert_eq!(mcu.run(300), Ok(Stop::Halted));
    let (tov1, tov0) = (1 << 2, 1 << 1);
    assert_eq!(mcu.cpu.r[19], 0x7E);
    assert_eq!(mcu.cpu.r[20] & (tov1 | tov0), tov1 | tov0);
    assert_eq!(mcu.cpu.r[21] & (tov1 | tov0), tov0);
}

/// Section 11.9.1: TSM, bit 7 of GTCCR, holds PSR0, bit 0, set, so that
/// Timer/Counter0 halts.
#[test]
fn tsm_in_gtccr_halts_timer_0() {
    let mut mcu = build_for(board(), |a| {
        store(a, GTCCR, 0b1000_0001);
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

/// Section 5.3: a byte written to the last address of the EEPROM's 512 reads
/// back. Table 5-1: erase and write take 3.4 ms. EE_RDY is vector 7.
#[test]
fn the_eeprom_keeps_a_byte_at_its_last_address() {
    let mut mcu = interrupted(board(), |a| {
        store(a, EEARH, 1);
        store(a, EEARL, 0xFF);
        store(a, EEDR, 0x5A);
        store(a, EECR, 0);
        // EERIE along with EEMPE, and then EEPE: EECR is I/O address 0x1C.
        a.ldi(17, 1 << 3 | 1 << 2).out(0x1C, 17).sbi(0x1C, 1).sei();
        let wait = a.here();
        a.cpi(20, 0).brbc(1, wait + 3).rjmp(wait).cbi(0x1C, 3);
        a.sbi(0x1C, 0).lds(21, EEDR).halt();
    });
    // The interrupt comes again and again until the program disables it.
    let started = mcu.now();
    while mcu.cpu.r[21] == 0 {
        mcu.step().unwrap();
        assert!(mcu.now() - started < Time::from_ms(5));
    }
    assert_eq!(mcu.cpu.r[21], 0x5A);
    assert!(mcu.now() - started > Time::from_us(3_400));
}

/// Table 8-3: with WDP 0 the watchdog times out after 2K cycles of its 128 kHz
/// oscillator, 16 ms, and with WDIE takes vector 13 of table 9-1.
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

/// Table 8-3's time-outs start the chip again if WDE is set, and section 8.5.1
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

/// Section 7.5.2: PRTIM0, bit 2 of PRR, stops Timer/Counter0's clock.
#[test]
fn prtim0_stops_timer_0() {
    let mut mcu = build_for(board(), |a| {
        store(a, TCCR0B, 1);
        store(a, PRR, 0b0100);
        (0..20).for_each(|_| _ = a.nop());
        store(a, PRR, 0);
        a.lds(20, TCNT0).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert!(mcu.cpu.r[20] < 10, "{}", mcu.cpu.r[20]);
}

/// What has no model faults, naming the register: debugWIRE.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, what) in [
        (0x42, "DWDR"),
        // Chapter 23 has these reserved.
        (0x21, "a reserved I/O register"),
        (0x29, "a reserved I/O register"),
        (0x3B, "a reserved I/O register"),
    ] {
        let fault = in_attiny85(ComponentFault::Unmodelled { what });
        assert_eq!(mcu.read(address, Size::Byte), Err(fault), "{address:#x}");
    }
}

/// Section 8.2.2: a low level on RESET, PB5, resets the chip, longer than tRST
/// of table 21-4.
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

/// Note 6 of table 21-1: PB5 "has a weak drive strength as compared to regular
/// I/O pins". With RSTDISBL programmed it is an output, which sinks 3 mA at
/// 0.54 V in figure 22-24, or through 180 Ω. PB2 has 0.6 V at 10 mA, or 60 Ω.
#[test]
fn pb5_as_an_output_drives_weakly() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRB, 0b10_0100);
        a.halt();
    });
    let rails = mcu.rails;
    for (pin, ohms) in [("PB5", 180.0), ("PB2", 60.0)] {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        assert!((low - vcc * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
}
