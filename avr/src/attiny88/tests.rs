//! The ATtiny88 at its pins, from doc8008H.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::device::{Model, Pin, PortControl, SignalPin};
use crate::spm::Sections;
use crate::testing::{Board, build_for, in_u1, step_to};
use crate::{adc, exint, timer8, wdt};

// The registers' addresses in data memory, chapter 24.
const PINA: u16 = 0x2C;
const DDRA: u16 = 0x2D;
const PORTA: u16 = 0x2E;
const DDRB: u16 = 0x24;
const PORTB: u16 = 0x25;
const PINC: u16 = 0x26;
const DDRC: u16 = 0x27;
const PORTC: u16 = 0x28;
const DDRD: u16 = 0x2A;
const PORTD: u16 = 0x2B;
const PORTCR: u16 = 0x32;
const PCIFR: u16 = 0x3B;
const EIMSK: u16 = 0x3D;
const EECR: u16 = 0x3F;
const EEDR: u16 = 0x40;
const EEARL: u16 = 0x41;
const GTCCR: u16 = 0x43;
const TCCR0A: u16 = 0x45;
const TCNT0: u16 = 0x46;
const OCR0A: u16 = 0x47;
const OCR0B: u16 = 0x48;
const SPCR: u16 = 0x4C;
const SPDR: u16 = 0x4E;
const SMCR: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const SPL: u16 = 0x5D;
const SPH: u16 = 0x5E;
const WDTCSR: u16 = 0x60;
const PRR: u16 = 0x64;
const PCICR: u16 = 0x68;
const EICRA: u16 = 0x69;
const PCMSK3: u16 = 0x6A;
const TIMSK0: u16 = 0x6E;
const TCCR1A: u16 = 0x80;
const TCCR1B: u16 = 0x81;
const OCR1AL: u16 = 0x88;

// MCUCR's bits, sections 7.4.2 and 10.4.1.
const BODS: u8 = 1 << 6;
const BODSE: u8 = 1 << 5;
const PUD: u8 = 1 << 4;
/// SMCR for each mode, section 7.4.1 and table 7-2.
const IDLE: u8 = 1;
const ADC_NOISE_REDUCTION: u8 = 0b01 << 1 | 1;
const POWER_DOWN: u8 = 0b10 << 1 | 1;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny88 as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator.
fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

/// The fault a run stops with where the peripheral `peripheral` of U1, the
/// ATtiny88 under test, faults with `fault`.
fn in_attiny88(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

fn nops(a: &mut Asm, n: usize) {
    (0..n).for_each(|_| _ = a.nop());
}

/// A chip on `board` with a vector table, table 9-1: a word for each of the 20
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 20 {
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

/// The level of `name` now.
fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

/// Every level `name` has had, and the cycle from which.
fn levels(mcu: &Standalone, name: &str) -> Vec<Level> {
    mcu.nets().history(mcu.pad(name).unwrap()).iter().map(|&(_, level)| level).collect()
}

/// Chapter 25, the instruction set summary, has no multiply instructions, and
/// RJMP and RCALL but neither JMP nor CALL.
#[test]
fn the_attiny88_has_no_multiply_instructions_and_neither_jmp_nor_call() {
    assert!(!device().multiply());
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny88(fault)));
    }
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 10-3, 10-5, 10-8 and 10-11 the pins.
#[test]
fn the_models_have_the_attiny88s_vectors_and_pins() {
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected = exint::Vectors { int: [None; 8], pcint: [3, 4, 5, 6].map(Some) };
                (expected.int[0], expected.int[1]) = (Some(1), Some(2));
                assert_eq!(*vectors, expected);
                assert_eq!(int[..2], [Some(pin('D', 2)), Some(pin('D', 3))]);
                let group = |port, first, count: u8| {
                    (0..count).map(move |bit| (first + u32::from(bit), pin(port, bit)))
                };
                let mut expected: Vec<_> = group('B', 0, 8)
                    .chain(group('C', 8, 8))
                    .chain(group('D', 16, 8))
                    .chain(group('A', 24, 4))
                    .collect();
                let mut pcint = pcint.clone();
                expected.sort_by_key(|&(n, _)| n);
                pcint.sort_by_key(|&(n, _)| n);
                assert_eq!(pcint, expected);
                // Note 1 of table 7-1.
                assert_eq!((synchronous & 0b11, *general), (0b11, false));
            }
            // Table 10-11: T0 is PD4. There are no compare outputs.
            Model::Timer8 { vectors, kind, t, outputs, tosc, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (12, Some(13), 14));
                assert_eq!((*kind, *t), (timer8::Kind::CompareOnly, Some(pin('D', 4))));
                assert_eq!((*outputs, *tosc), ([None; 2], None));
            }
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                assert_eq!((vectors.capt, vectors.compa, vectors.compb), (8, 9, 10));
                assert_eq!((vectors.compc, vectors.ovf), (None, 11));
                assert_eq!((*channels, *icp, *t), (2, pin('B', 0), Some(pin('D', 5))));
                assert_eq!(*outputs, [Some(pin('B', 1)), Some(pin('B', 2)), None]);
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (17, 64, 0x3F));
            }
            Model::Wdt { vector, .. } => assert_eq!(*vector, 7),
            // Tables 10-3 and 10-8: ADC0 to ADC5 are PC0 to PC5, and ADC6 and
            // ADC7 PA0 and PA1. Table 10-11: AIN0 and AIN1 are PD6 and PD7.
            Model::Adc { vector, kind, inputs, comparator, ain, aref, .. } => {
                assert_eq!((*vector, *comparator), (16, 18));
                assert_eq!((*kind, *aref), (adc::Kind::Attiny48, None));
                let pc = (0..6).map(|bit| pin('C', bit));
                let expected = pc.chain([pin('A', 0), pin('A', 1)]);
                assert_eq!(*inputs, Vec::from_iter(expected.map(|p| Some(SignalPin::Port(p)))));
                assert_eq!(*ain, [pin('D', 6), pin('D', 7)]);
            }
            Model::Twi { vector, high_speed, .. } => assert_eq!((*vector, *high_speed), (19, true)),
            Model::Spi { vector, .. } => assert_eq!(*vector, 15),
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (32, 0x1000));
                assert!(matches!(flash.sections, Sections::One { has_rsig: false }));
            }
            // Section 10.4.2.
            Model::Portcr { bits } => {
                let expected = [
                    (1 << 7, PortControl::BreakBeforeMake('D')),
                    (1 << 6, PortControl::BreakBeforeMake('C')),
                    (1 << 5, PortControl::BreakBeforeMake('B')),
                    (1 << 4, PortControl::BreakBeforeMake('A')),
                    (1 << 3, PortControl::PullUpDisable('D')),
                    (1 << 2, PortControl::PullUpDisable('C')),
                    (1 << 1, PortControl::PullUpDisable('B')),
                    (1 << 0, PortControl::PullUpDisable('A')),
                ];
                let mut bits = bits.clone();
                bits.sort_by_key(|&(mask, _)| std::cmp::Reverse(mask));
                assert_eq!(bits, expected);
            }
            Model::System { .. } | Model::Gpior { .. } | Model::Gtccr { .. } => {}
            other => panic!("{other:?}"),
        }
    }
    names.sort_unstable();
    let expected = [
        "ADC", "EEPROM", "EXINT", "GPIOR", "GTCCR", "PORTCR", "SPI", "SPM", "SYSTEM", "TC0", "TC1",
        "TWI", "WDT",
    ];
    assert_eq!(names, expected);
}

/// Table 10-8: RESET is PC6. Table 10-5: CLKI is PB6. There is no crystal
/// oscillator, and so no XTAL2.
#[test]
fn reset_is_pc6_and_the_clock_input_pb6() {
    assert_eq!(device().reset_pin, Some(SignalPin::Port(pin('C', 6))));
    assert_eq!((device().xtal1, device().xtal2), (SignalPin::Port(pin('B', 6)), None));
}

/// Section 6.2.4: "The device is shipped with CKSEL = '10', SUT = '10', and
/// CKDIV8 programmed", so that it runs at 1.0 MHz.
#[test]
fn a_shipped_attiny88_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6-1: CKSEL 01 is reserved, and 11 the internal 128 kHz oscillator.
#[test]
fn cksel_selects_the_clocks_of_table_6_1() {
    let reserved = Err("CKSEL = 01 is reserved".to_owned());
    assert_eq!(board().fuse("CKSEL", 0b01).starts_at(), reserved);
    assert_eq!(board().fuse("CKSEL", 0b11).starts_at(), Ok(128_000));
}

/// Table 22-2: an external clock of up to 12 MHz, on CLKI, PB6.
#[test]
fn an_external_clock_goes_up_to_12_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b00).external_clock(hz);
    assert_eq!(config(12_000_000).starts_at(), Ok(12_000_000));
    assert!(config(12_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Section 10.3: each port drives its pins where DDRx has them be outputs.
/// Figure 1-1: port A has PA0 to PA3 only, and section 10.4.5 has PINA's other
/// bits read as zero.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        for (ddr, port, value) in
            [(DDRA, PORTA, 0x05), (DDRB, PORTB, 0xA5), (DDRC, PORTC, 0x5A), (DDRD, PORTD, 0xC3)]
        {
            store(a, ddr, 0xFF);
            store(a, port, value);
        }
        a.nop().lds(20, PINA).lds(21, DDRA).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x05, 0x0F));
    for (port, value, pins) in [('A', 0x05, 4), ('B', 0xA5, 8), ('C', 0x5A, 8), ('D', 0xC3, 8)] {
        for bit in 0..pins {
            let expected = if value & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
    assert!(mcu.pad("PA4").is_err());
}

/// Figure 1-1: the packages of 28 pins have no port A. The datasheet does not
/// say what its registers do there. The model has the chip be the same in every
/// package, so that they work, on pads that lead nowhere.
#[test]
fn port_a_has_no_pins_on_the_packages_of_28() {
    for (part, has_port_a) in [
        ("ATtiny88-MMU", false),
        ("ATtiny88-MMH", false),
        ("ATtiny88-PU", false),
        ("ATtiny88-AU", true),
        ("ATtiny88-CCU", true),
        ("ATtiny88-MU", true),
    ] {
        let device: &'static Device = Box::leak(Box::new(super::part(part).unwrap()));
        let board = Board::new(device).unprogram("CKDIV8").skip_start_up();
        let mut mcu = build_for(board, |a| {
            store(a, PORTA, 0xF5);
            store(a, DDRA, 0xFF);
            a.nop().lds(20, PINA).lds(21, DDRA).halt();
        });
        let pads = mcu.pads().filter(|(name, _)| name.starts_with("PA")).count();
        assert_eq!(pads, if has_port_a { 4 } else { 0 }, "{part}");
        assert_eq!(mcu.pad("PA0").is_ok(), has_port_a, "{part}");
        assert!(mcu.pad("PC7").is_ok(), "{part}");
        assert_eq!(mcu.run(100), Ok(Stop::Halted), "{part}");
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x05, 0x0F), "{part}");
    }
}

/// Section 10.4.2: PUDx disables the pull-ups of port x "even if the DDxn and
/// PORTxn Registers are configured to enable the pull-ups", and of no other.
#[test]
fn a_bit_of_portcr_disables_the_pull_ups_of_its_port() {
    let ports = [("PA0", PORTA), ("PB0", PORTB), ("PC0", PORTC), ("PD0", PORTD)];
    for off in 0..4 {
        let mut mcu = build_for(board(), |a| {
            for (_, port) in ports {
                store(a, port, 1);
            }
            a.nop();
            store(a, PORTCR, 1 << off);
            a.lds(20, PORTCR).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], 1 << off);
        for (n, (name, _)) in ports.into_iter().enumerate() {
            let expected = if n == off { Level::Floating } else { Level::High };
            assert_eq!(level(&mcu, name), expected, "PORTCR {:#x}, {name}", 1 << off);
        }
    }
}

/// Section 10.4.2: "The Port-Wise Pull-up Disable bits are ORed with the global
/// Pull-up Disable bit (PUD) from the MCUCR register."
#[test]
fn either_of_pud_and_pudb_disables_the_pull_ups() {
    for (mcucr, portcr, expected) in [
        (0, 0, Level::High),
        (PUD, 0, Level::Floating),
        (0, 0b0010, Level::Floating),
        (PUD, 0b0010, Level::Floating),
    ] {
        let mut mcu = build_for(board(), |a| {
            store(a, PORTB, 1);
            // Both on, and then off as the case has it.
            store(a, MCUCR, PUD);
            store(a, PORTCR, 0b0010);
            store(a, MCUCR, mcucr);
            store(a, PORTCR, portcr);
            a.nop().halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(level(&mcu, "PB0"), expected, "PUD {mcucr:#x}, PORTCR {portcr:#x}");
    }
}

/// How long `name` floats as the program writes `ddr` to its DDRB, with
/// `portcr` in PORTCR and `port` in PORTB.
fn floats_for(portcr: u8, port: u8, name: &str, write: impl FnOnce(&mut Asm)) -> Vec<Time> {
    let mut mcu = build_for(board(), |a| {
        store(a, PORTCR, portcr);
        store(a, PORTB, port);
        nops(a, 5);
        write(a);
        nops(a, 5);
        a.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    // The first level is the one before the program.
    let pairs = history[1..].windows(2);
    pairs.filter(|w| w[0].1 == Level::Floating).map(|w| w[1].0 - w[0].0).collect()
}

/// Section 10.2.3: "when switching the DDRxn bit from input to output an
/// immediate tri-state period lasting one system clock cycle is introduced", if
/// the port's BBMx is set. Figure 10-3 has the pin tri-stated from the write
/// for a cycle, here of 125 ns. A pull-up shows it.
#[test]
fn break_before_make_floats_a_pin_for_a_cycle_before_it_drives() {
    let cycle = Time::from_ns(125);
    let output = |a: &mut Asm| store(a, DDRB, 0b11);
    assert_eq!(floats_for(1 << 5, 0b11, "PB0", output), [cycle]);
    // Without the bit, and with that of another port, it drives at once.
    assert_eq!(floats_for(0, 0b11, "PB0", output), []);
    assert_eq!(floats_for(1 << 6, 0b11, "PB0", output), []);
    // A write by SBI is one too. DDRB is I/O address 0x04.
    let sbi = |a: &mut Asm| _ = a.sbi(0x04, 0);
    assert_eq!(floats_for(1 << 5, 0b11, "PB0", sbi), [cycle]);
}

/// Section 10.2.3 has the period "when switching the DDRxn bit from input to
/// output", so that a pin which is an output already goes on driving.
#[test]
fn break_before_make_leaves_outputs_alone() {
    let mut mcu = build_for(board(), |a| {
        store(a, PORTB, 0b11);
        store(a, DDRB, 0b01);
        store(a, PORTCR, 1 << 5);
        store(a, DDRB, 0b11);
        nops(a, 5);
        a.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(levels(&mcu, "PB0"), [Level::Floating, Level::High]);
    let pb1 = levels(&mcu, "PB1");
    assert_eq!(pb1, [Level::Floating, Level::High, Level::Floating, Level::High]);
}

/// Section 10.2.3: "The intermediate tri-state cycle is then inserted when
/// writing DDRxn to make an output", and so with the BBMx of that moment.
#[test]
fn clearing_bbmb_does_not_shorten_a_break() {
    let mut mcu = build_for(board(), |a| {
        store(a, PORTB, 1);
        store(a, PORTCR, 1 << 5);
        // `out` takes a cycle: DDRB is I/O address 0x04, and PORTCR 0x12.
        a.ldi(17, 1).ldi(18, 0).out(0x04, 17).out(0x12, 18);
        nops(a, 5);
        a.halt();
    });
    let pb0 = mcu.pad("PB0").unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let history = mcu.nets().history(pb0);
    let [.., (from, Level::Floating), (to, Level::High)] = history[..] else {
        panic!("{history:?}")
    };
    assert_eq!(to - from, Time::from_ns(125));
}

/// Sections 7.4.2 and 10.4.1: MCUCR has BODS, BODSE and PUD. There is no boot
/// loader section, and no IVSEL and IVCE: the rest reads as zero.
#[test]
fn mcucr_has_no_ivsel() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, PUD | 0b11);
        a.lds(20, MCUCR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], PUD);
}

/// Section 7.4.2: BODS "must be written to logic one [...] within four clock
/// cycles" of BODS and BODSE, and is "automatically cleared after three clock
/// cycles".
#[test]
fn bods_takes_its_sequence_in_bits_6_and_5() {
    let after = |n: usize| {
        let mut mcu = build_for(board(), |a| {
            a.ldi(16, BODS | BODSE).ldi(17, BODS);
            // `out` takes a cycle: MCUCR is I/O address 0x35.
            a.out(0x35, 16).out(0x35, 17);
            nops(a, n);
            a.input(20, 0x35).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.cpu.r[20]
    };
    assert_eq!([after(0), after(2), after(3)], [BODS, BODS, 0]);
}

/// Section 7.4.1: SMCR has SM1:0 and SE, and its other bits "will always read
/// zero".
#[test]
fn smcr_has_no_sm2() {
    let mut mcu = build_for(board(), |a| {
        store(a, SMCR, 0xFF);
        a.lds(20, SMCR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0b0111);
}

/// Table 7-2: SM 11 is reserved.
#[test]
fn the_reserved_sleep_mode_faults() {
    let mut mcu = build_for(board(), |a| {
        store(a, SMCR, 0b11 << 1 | 1);
        a.sleep().halt();
    });
    let Err(Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. }) =
        mcu.run(100)
    else {
        panic!("sleeps");
    };
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault}");
}

/// Whether a chip that sleeps with `smcr` in SMCR takes an interrupt in the
/// 100 ms after the pin `wake` falls. `setup` enables the interrupt.
fn woken(smcr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let mut mcu = interrupted(board(), |a| {
        setup(a);
        store(a, SMCR, smcr);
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

/// Table 7-1: a pin change wakes the chip from every sleep mode, and an edge on
/// INT0 or INT1 only from idle mode: "For INT1 and INT0, only level interrupt".
#[test]
fn edges_and_pin_changes_wake_the_chip_as_in_table_7_1() {
    let falling = |n: u8| {
        move |a: &mut Asm| {
            store(a, EICRA, 0b10 << (2 * n));
            store(a, EIMSK, 1 << n);
        }
    };
    let pcint27 = |a: &mut Asm| {
        store(a, PCMSK3, 1 << 3);
        store(a, PCICR, 1 << 3);
    };
    for mode in [IDLE, ADC_NOISE_REDUCTION, POWER_DOWN] {
        assert!(woken(mode, "PA3", pcint27), "a pin change, {mode:#x}");
        assert_eq!(woken(mode, "PD2", falling(0)), mode == IDLE, "INT0, {mode:#x}");
        assert_eq!(woken(mode, "PD3", falling(1)), mode == IDLE, "INT1, {mode:#x}");
    }
}

/// Table 7-1 and section 9.2.1: a low level on INT0 wakes the chip from every
/// sleep mode, if it is held until the chip is awake.
#[test]
fn a_low_level_on_int0_wakes_the_chip_from_every_mode() {
    for mode in [IDLE, ADC_NOISE_REDUCTION, POWER_DOWN] {
        let mut mcu = interrupted(board(), |a| {
            store(a, EIMSK, 1);
            store(a, SMCR, mode);
            a.sei().sleep().halt();
        });
        let pin = driver(&mut mcu, "PD2", Drive::High);
        mcu.start().unwrap();
        assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
        assert!(mcu.cpu.sleeping);
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
    }
}

/// Sections 9.3.4 to 9.3.6: PCIE3 and PCIF3 are bit 3 of PCICR and PCIFR for
/// PCINT27 to 24, on port A, which PCMSK3 enables one by one.
#[test]
fn port_a_has_the_fourth_group_of_pin_change_interrupts() {
    let mut mcu = build_for(board(), |a| {
        store(a, PCMSK3, 0xFF);
        store(a, PCICR, 0xFF);
        a.lds(20, PCMSK3).lds(21, PCICR);
        store(a, PCICR, 0);
        store(a, PCMSK3, 1 << 2);
        nops(a, 60);
        a.lds(22, PCIFR);
        store(a, PCIFR, 1 << 3);
        a.lds(23, PCIFR).halt();
    });
    let pins = ["PA1", "PA2"].map(|name| driver(&mut mcu, name, Drive::Low));
    mcu.start().unwrap();
    // PA1 is masked out. It changes first, and the flag follows PA2.
    mcu.driver_schedule(pins[0], Drive::High, mcu.time_of_cycle(35));
    mcu.driver_schedule(pins[1], Drive::High, mcu.time_of_cycle(45));
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(43)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(PCIFR.into(), Size::Byte), Ok(0));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    // The bits of PCMSK3 without a pin read as zero, section 9.3.6.
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x0F, 0x0F));
    assert_eq!((mcu.cpu.r[22], mcu.cpu.r[23]), (1 << 3, 0));
}

/// Table 9-1: PCINT3 is vector 7, at word 6.
#[test]
fn a_change_on_port_a_takes_vector_7() {
    let mut mcu = interrupted(board(), |a| {
        store(a, PCMSK3, 1);
        store(a, PCICR, 1 << 3);
        a.sei().sleep().halt();
    });
    let pa0 = driver(&mut mcu, "PA0", Drive::Low);
    mcu.start().unwrap();
    mcu.driver_schedule(pa0, Drive::High, mcu.time_of_cycle(60));
    step_to(&mut mcu, 6);
}

/// Section 11.8.1: TCCR0A has CTC0 and CS02:0, and its bits 7 to 4 read as
/// zero. Chapter 24 has 0x44, the ATmega328P's TCCR0A, reserved.
#[test]
fn tccr0a_has_ctc0_and_the_clock_select() {
    let mut mcu = build_for(board(), |a| {
        store(a, TCCR0A, 0xF8);
        a.lds(20, TCCR0A).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0x08);
    let what = "a reserved I/O register";
    let fault = in_attiny88(ComponentFault::Unmodelled { what });
    assert_eq!(mcu.read(0x44, Size::Byte), Err(fault));
}

/// Section 11.7.2: in CTC mode the counter "is cleared to zero when the counter
/// value (TCNT0) matches the OCR0A", so that its period is OCR0A + 1. Table
/// 11-2: in normal mode it overflows at 0xFF, here into TOV0.
#[test]
fn timer_0_counts_to_ocr0a_or_to_0xff() {
    // The timer interrupts by `mask`, and the handler counts in r20.
    let interrupts = |tccr0a: u8, mask: u8| {
        let mut mcu = interrupted(board(), |a| {
            store(a, OCR0A, 99);
            store(a, OCR0B, 49);
            store(a, TIMSK0, mask);
            store(a, TCCR0A, tccr0a);
            a.sei().halt();
        });
        let started = mcu.now();
        assert_eq!(mcu.advance_to(started + mcu.time_of_cycle(2600)), Ok(Stop::Deadline));
        mcu.cpu.r[20]
    };
    let (ctc, normal) = (0b1001, 0b0001);
    let (ocie0a, ocie0b, toie0) = (0b010, 0b100, 0b001);
    assert_eq!([interrupts(ctc, ocie0a), interrupts(ctc, ocie0b)], [25, 26]);
    assert_eq!(interrupts(ctc, toie0), 0);
    assert_eq!([interrupts(normal, ocie0a), interrupts(normal, toie0)], [10, 10]);
}

/// Table 9-1: TIMER0_COMPA, TIMER0_COMPB and TIMER0_OVF are vectors 13 to 15,
/// at words 12 to 14.
#[test]
fn timer_0_takes_vectors_13_to_15() {
    for (mask, vector) in [(0b010, 12), (0b100, 13), (0b001, 14)] {
        let mut mcu = interrupted(board(), |a| {
            store(a, TIMSK0, mask);
            store(a, TCCR0A, 1);
            a.sei().halt();
        });
        step_to(&mut mcu, vector);
    }
}

/// Table 11-3: CS0 110 and 111 count the falling and the rising edges on T0,
/// PD4.
#[test]
fn timer_0_counts_the_edges_on_pd4() {
    for (cs, expected) in [(0b110, 2), (0b111, 3)] {
        let mut mcu = build_for(board(), |a| {
            store(a, TCCR0A, cs);
            nops(a, 100);
            a.lds(20, TCNT0).halt();
        });
        let pd4 = driver(&mut mcu, "PD4", Drive::Low);
        mcu.start().unwrap();
        for (n, drive) in
            [Drive::High, Drive::Low, Drive::High, Drive::Low, Drive::High].into_iter().enumerate()
        {
            mcu.driver_schedule(pd4, drive, mcu.time_of_cycle(20 + 10 * n as u64));
        }
        assert_eq!(mcu.run(200), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], expected, "CS0 {cs:03b}");
    }
}

/// Section 12.11: Timer/Counter1 toggles OC1A, PB1, on compare match in CTC
/// mode.
#[test]
fn timer_1_toggles_pb1() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRB, 1 << 1);
        store(a, OCR1AL + 1, 1);
        store(a, OCR1AL, 0x8F);
        store(a, TCCR1A, 0b0100_0000);
        store(a, TCCR1B, 0b0000_1001);
        let done = a.here();
        a.nop().rjmp(done);
    });
    let pb1 = mcu.pad("PB1").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(300)), Ok(Stop::Deadline));
    let edges: Vec<_> = mcu.nets().history(pb1).iter().map(|&(at, _)| at).collect();
    let [.., a, b] = edges[..] else { panic!("{edges:?}") };
    // 400 cycles of 125 ns.
    assert_eq!(b - a, Time::from_us(50));
}

/// Section 13.4.1: TSM, bit 7 of GTCCR, holds PSRSYNC, bit 0, set, which halts
/// both timers. The other bits read as zero.
#[test]
fn tsm_in_gtccr_halts_the_timers() {
    let mut mcu = build_for(board(), |a| {
        store(a, GTCCR, 0xFF);
        store(a, TCCR0A, 0b010);
        nops(a, 40);
        a.lds(20, TCNT0).lds(21, GTCCR);
        store(a, GTCCR, 0);
        nops(a, 40);
        a.lds(22, TCNT0).halt();
    });
    assert_eq!(mcu.run(500), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 0b1000_0001));
    assert!(mcu.cpu.r[22] >= 5, "{}", mcu.cpu.r[22]);
}

/// Table 14-1 and section 14.5: the SPI as master sends a byte on MOSI, PB3,
/// with SCK on PB5, and its interrupt is vector 16, SPI_STC.
#[test]
fn the_spi_sends_a_byte_on_port_b() {
    let mut mcu = interrupted(board(), |a| {
        store(a, PORTB, 1 << 2);
        store(a, DDRB, 1 << 5 | 1 << 3 | 1 << 2);
        // SPIE, SPE, MSTR and a clock of clkIO/4.
        store(a, SPCR, 1 << 7 | 1 << 6 | 1 << 4);
        store(a, SPDR, 0xA5);
        a.sei().halt();
    });
    driver(&mut mcu, "PB4", Drive::Low);
    step_to(&mut mcu, 15);
    let nets = mcu.nets();
    let (sck, mosi) = (mcu.pad("PB5").unwrap(), mcu.pad("PB3").unwrap());
    let rises: Vec<_> =
        nets.history(sck).iter().filter(|&&(_, l)| l == Level::High).map(|&(at, _)| at).collect();
    let at = |time| nets.history(mosi).iter().rfind(|&&(at, _)| at <= time).unwrap().1;
    let byte = rises.iter().fold(0_u8, |byte, &rise| byte << 1 | u8::from(at(rise) == Level::High));
    assert_eq!((rises.len(), byte), (8, 0xA5));
}

/// Section 5.4.1: the 6 bits of EEAR address 64 bytes, and the last one keeps
/// its value. Table 5-4: erase and write take 3.4 ms. EE_RDY is vector 18.
#[test]
fn the_eeprom_keeps_a_byte_at_its_last_address() {
    let mut mcu = interrupted(board(), |a| {
        store(a, EEARL, 0xFF);
        a.lds(22, EEARL);
        store(a, EEDR, 0x5A);
        store(a, EECR, 0);
        // EERIE along with EEMPE, and then EEPE: EECR is I/O address 0x1F.
        a.ldi(17, 1 << 3 | 1 << 2).out(0x1F, 17).sbi(0x1F, 1).sei();
        a.halt();
    });
    let started = mcu.now();
    step_to(&mut mcu, 17);
    assert!(mcu.now() - started > Time::from_us(3_400));
    assert_eq!(mcu.cpu.r[22], 0x3F);
    let contents = mcu.eeprom().contents();
    assert_eq!((contents.len(), contents[63]), (64, 0x5A));
}

/// Section 8.4: the watchdog times out after 2K cycles of its 128 kHz
/// oscillator, 16 ms, with WDP 0, and with WDIE takes vector 8 of table 9-1.
#[test]
fn the_watchdog_interrupts_after_16_ms() {
    assert!(device().models.iter().any(|planned| matches!(
        planned.model,
        Model::Wdt { vector: 7, kind: wdt::Kind::Single, .. }
    )));
    let mut mcu = interrupted(board(), |a| {
        store(a, WDTCSR, 1 << 6);
        a.sei().halt();
    });
    let started = mcu.now();
    step_to(&mut mcu, 7);
    let took = mcu.now() - started;
    assert!((Time::from_us(15_990)..Time::from_us(16_030)).contains(&took), "{took:?}");
}

/// Section 7.4.3: PRTIM0, bit 5 of PRR, stops Timer/Counter0's clock. Bits 6, 4
/// and 1 are reserved and read as zero.
#[test]
fn prtim0_stops_timer_0() {
    let mut mcu = build_for(board(), |a| {
        store(a, TCCR0A, 1);
        store(a, PRR, 1 << 5);
        nops(a, 20);
        store(a, PRR, 0);
        a.lds(20, TCNT0);
        store(a, PRR, 0xFF);
        a.lds(21, PRR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert!(mcu.cpu.r[20] < 10, "{}", mcu.cpu.r[20]);
    assert_eq!(mcu.cpu.r[21], 0b1010_1101);
}

/// Section 4.9.1: SP starts at RAMEND.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let mut mcu = build_for(board(), |a| {
        a.lds(16, SPL).lds(17, SPH).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(u16::from_le_bytes([mcu.cpu.r[16], mcu.cpu.r[17]]), RAM_END);
}

/// What has no model faults, naming the register: debugWIRE. Chapter 24 has the
/// others reserved.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    let reserved = "a reserved I/O register";
    for (address, what) in [
        (0x51, "DWDR"),
        (0x37, reserved),
        (0x42, reserved),
        (0x49, reserved),
        (0x73, reserved),
        (0xBF, reserved),
    ] {
        let fault = in_attiny88(ComponentFault::Unmodelled { what });
        assert_eq!(mcu.read(address, Size::Byte), Err(fault), "{address:#x}");
    }
}

/// Section 8.2.2: a low level on RESET, PC6, longer than tRST of table 22-3
/// resets the chip.
#[test]
fn a_low_level_on_pc6_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PC6", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 8.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Section 22.2, at 5 V: PD0 to PD3 have VOL of 0.7 V at 20 mA, or 35 Ω, the
/// other I/O pins at 10 mA, or 70 Ω, and PC6, the RESET pin, at 2 mA, or 350 Ω.
#[test]
fn the_pins_sink_as_strongly_as_section_22_2_has_them() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRC, 1 << 6);
        store(a, DDRD, 1 << 3 | 1 << 4);
        a.halt();
    });
    let rails = mcu.rails;
    mcu.volts_set(5.0);
    for (pin, ohms) in [("PD3", 35.0), ("PD4", 70.0), ("PC6", 350.0)] {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let low = mcu.sim.voltage(net, rails.gnd).unwrap();
        assert!((low - 5.0 * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
}

/// Section 17.13.5: DIDR0 has a bit for each of ADC0 to ADC7, on PC0 to PC5,
/// PA0 and PA1, and a pin whose bit is set reads as zero.
#[test]
fn didr0_disables_the_inputs_of_port_a_too() {
    let mut mcu = build_for(board(), |a| {
        store(a, 0x7E, 1 << 7 | 1 << 4);
        a.nop().nop().lds(20, 0x7E).lds(21, PINA).lds(22, PINC).halt();
    });
    for name in ["PA0", "PA1", "PA2", "PA3", "PC0", "PC1", "PC2", "PC3", "PC4", "PC5", "PC7"] {
        driver(&mut mcu, name, Drive::High);
    }
    driver(&mut mcu, "PC6", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1 << 7 | 1 << 4);
    assert_eq!(mcu.cpu.r[21], 0b1101);
    assert_eq!(mcu.cpu.r[22] & 0b1011_1111, 0b1010_1111);
}
