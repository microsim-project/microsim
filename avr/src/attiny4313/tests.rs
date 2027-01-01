//! The ATtiny4313 at its pins, from doc8246B. The ATtiny2313A has the same
//! peripherals.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level, SourceId};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::device::{Model, Pin, SignalPin};
use crate::spm::Sections;
use crate::testing::{Board, WATCHDOG_HZ, build_for, in_peripheral, in_u1, step_to};
use crate::{exint, usi, wdt};

// The registers' addresses in data memory, chapter 24.
const DIDR: u16 = 0x21;
const UBRRH: u16 = 0x22;
const UCSRC: u16 = 0x23;
const PCMSK1: u16 = 0x24;
const PCMSK2: u16 = 0x25;
const PRR: u16 = 0x26;
const ACSR: u16 = 0x28;
const UBRRL: u16 = 0x29;
const UCSRB: u16 = 0x2A;
const UCSRA: u16 = 0x2B;
const UDR: u16 = 0x2C;
const PORTD: u16 = 0x32;
const PINB: u16 = 0x36;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const PCMSK0: u16 = 0x40;
const WDTCSR: u16 = 0x41;
const ICR1L: u16 = 0x44;
const OCR1AL: u16 = 0x4A;
const TCNT1L: u16 = 0x4C;
const TCCR1B: u16 = 0x4E;
const TCCR1A: u16 = 0x4F;
const TCCR0A: u16 = 0x50;
const OSCCAL: u16 = 0x51;
const TCNT0: u16 = 0x52;
const TCCR0B: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const OCR0A: u16 = 0x56;
const TIFR: u16 = 0x58;
const TIMSK: u16 = 0x59;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;
const SPL: u16 = 0x5D;
const SPH: u16 = 0x5E;

// MCUCR's bits, section 7.5.1, and those of BODCR, 0x27, section 7.5.3.
const PUD: u8 = 1 << 7;
const SE: u8 = 1 << 5;
const BODS: u8 = 1 << 1;
const BODSE: u8 = 1 << 0;
/// SM1, bit 6, and SM0, bit 4, of each mode but idle, table 7-2.
const POWER_DOWN: u8 = 1 << 4;
const STANDBY: u8 = 1 << 6;
const POWER_DOWN_TOO: u8 = 1 << 6 | 1 << 4;

// The bits of GIMSK and GIFR, sections 9.3.2 and 9.3.3.
const INT1: u8 = 1 << 7;
const INT0: u8 = 1 << 6;
const PCIE0: u8 = 1 << 5;
const PCIE2: u8 = 1 << 4;
const PCIE1: u8 = 1 << 3;

// The flags of TIFR and their masks in TIMSK, sections 12.11.8 and 12.11.9.
const TOV1: u8 = 1 << 7;
const OCF1A: u8 = 1 << 6;
const OCF1B: u8 = 1 << 5;
const ICF1: u8 = 1 << 3;
const OCF0B: u8 = 1 << 2;
const TOV0: u8 = 1 << 1;
const OCF0A: u8 = 1 << 0;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny4313 as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator.
fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

/// The fault a run stops with where U1, the ATtiny4313 under test, faults with
/// `fault`.
fn in_attiny4313(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

fn undefined_in(peripheral: &str, what: &'static str) -> Fault {
    in_attiny4313(in_peripheral(peripheral, PeripheralFault::Undefined { what }))
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

fn nops(a: &mut Asm, count: usize) {
    (0..count).for_each(|_| _ = a.nop());
}

/// A chip on `board` with a vector table, table 9-1: a word for each of the 21
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 21 {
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

/// Chapter 25, the instruction set summary, has RJMP and RCALL, but no multiply
/// instructions, JMP or CALL.
#[test]
fn the_attiny4313_has_no_multiply_instructions_jmp_or_call() {
    assert!(!device().multiply());
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny4313(fault)));
    }
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 10-3, 10-5 and 10-8 the pins.
#[test]
fn the_models_have_the_attiny4313s_vectors_and_pins() {
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(11), Some(19), Some(20), None] };
                (expected.int[0], expected.int[1]) = (Some(1), Some(2));
                assert_eq!(*vectors, expected);
                assert_eq!(int[..2], [Some(pin('D', 2)), Some(pin('D', 3))]);
                // PCMSK0 has PCINT0 to 7, PCMSK1 PCINT8 to 10 and PCMSK2
                // PCINT11 to 17, each from bit 0 on (sections 9.3.4 to 9.3.6).
                let port_b = (0..8).map(|bit| (bit, pin('B', bit as u8)));
                let port_a = (0..3).map(|bit| (8 + bit, pin('A', bit as u8)));
                let port_d = (0..7).map(|bit| (16 + bit, pin('D', bit as u8)));
                assert_eq!(*pcint, Vec::from_iter(port_b.chain(port_a).chain(port_d)));
                // Note 1 of table 7-1.
                assert_eq!((synchronous & 0b11, *general), (0b11, true));
            }
            Model::Timer8 { vectors, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (13, Some(14), 6));
                assert_eq!(*t, Some(pin('D', 4)));
                assert_eq!(*outputs, [Some(pin('B', 2)), Some(pin('D', 5))]);
            }
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                assert_eq!((vectors.capt, vectors.compa, vectors.compb), (3, 4, 12));
                assert_eq!((vectors.compc, vectors.ovf), (None, 5));
                assert_eq!((*channels, *icp, *t), (2, pin('D', 6), Some(pin('D', 5))));
                assert_eq!(*outputs, [Some(pin('B', 3)), Some(pin('B', 4)), None]);
            }
            Model::Usart { vectors, txd, rxd, xck, flow, .. } => {
                assert_eq!((vectors.rx, vectors.udre, vectors.tx), (7, 8, 9));
                let pins = [txd, rxd, xck].map(|pin| *pin);
                assert_eq!(pins, [1, 0, 2].map(|bit| pin('D', bit)));
                assert_eq!(*flow, None);
            }
            Model::Ac { vector, ain0, negatives, .. } => {
                assert_eq!((*vector, *ain0), (10, pin('B', 0)));
                assert_eq!(*negatives, [pin('B', 1)]);
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (17, 256, 0x00FF));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (18, wdt::Kind::Single));
            }
            Model::System { .. } | Model::Gpior { .. } => {}
            Model::Gtccr { bits, timers, has_remap } => {
                assert!(!has_remap);
                assert_eq!((*bits, timers.synchronous.len()), (1, 2));
            }
            Model::Usi { vectors, pins, .. } => {
                assert_eq!((vectors.start, vectors.overflow), (15, 16));
                let [data_in, data_out, usck] = [5, 6, 7].map(|bit| pin('B', bit));
                assert_eq!(*pins, [usi::Pins { data_in, data_out, usck }]);
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (32, 0x0800));
                assert_eq!(flash.sections, Sections::One { has_rsig: true });
                assert!(flash.ignores_other_commands);
            }
            other => panic!("{other:?}"),
        }
    }
    let expected = [
        "EXINT", "EEPROM", "AC", "TC0", "TC1", "USART", "USI", "WDT", "SYSTEM", "GPIOR", "SPM",
        "GTCCR",
    ];
    assert_eq!(names, expected);
}

/// Table 10-3: RESET is PA2, and XTAL1 and XTAL2 are PA0 and PA1.
#[test]
fn reset_and_the_crystal_are_on_port_a() {
    let pa = |bit| SignalPin::Port(pin('A', bit));
    assert_eq!(device().reset_pin, Some(pa(2)));
    assert_eq!((device().xtal1, device().xtal2), (pa(0), Some(pa(1))));
}

/// Section 6.2.1: "The device is shipped with CKSEL = “0100”, SUT = “10”, and
/// CKDIV8 programmed. The default clock source setting is the Internal RC
/// Oscillator with longest start-up time and an initial system clock prescaling
/// of 8, resulting in 1.0 MHz system clock." Table 6-3 marks 0100 too. But
/// table 20-5 has CKSEL shipped as 0010, 4 MHz, as Microchip's ATDF has it.
// TODO: read the low fuse byte of a new chip.
#[test]
fn a_shipped_attiny4313_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6-1. Table 6-3: 0010 is the RC oscillator at 4.0 MHz, and 0100 at 8.0
/// MHz.
#[test]
fn cksel_selects_the_clock_source() {
    let clock = |cksel| board().fuse("CKSEL", cksel).external_clock(12_000_000).starts_at();
    assert_eq!(clock(0b0000), Ok(12_000_000));
    assert_eq!(clock(0b0010), Ok(4_000_000));
    assert_eq!(clock(0b0100), Ok(8_000_000));
    assert_eq!(clock(0b0110), Ok(128_000));
    for cksel in [0b0001, 0b0011, 0b0101, 0b0111] {
        assert_eq!(clock(cksel), Err(format!("CKSEL = {cksel:04b} is reserved")));
    }
}

/// Table 6-6: a crystal's range by CKSEL3..1, the highest from 8 MHz on, up to
/// the 20 MHz of table 22-2.
#[test]
fn a_crystal_has_to_be_in_the_range_of_cksel() {
    let starts = |cksel, hz| {
        let start = board().fuse("CKSEL", cksel).fuse("SUT", 0b11).crystal(hz).starts_at();
        start.is_ok()
    };
    for (cksel, low, high) in [
        (0b1001, 400_000, 900_000),
        (0b1011, 900_000, 3_000_000),
        (0b1101, 3_000_000, 8_000_000),
        (0b1111, 8_000_000, 20_000_000),
    ] {
        let expected = [false, true, true, false];
        assert_eq!([low - 1, low, high, high + 1].map(|hz| starts(cksel, hz)), expected);
    }
}

/// Table 22-1: 10 % off at most with the factory's calibration, at 4 MHz as at
/// 8 MHz. Section 20.3.1: the hardware loads the calibration for 8 MHz whatever
/// the mode, so that the 4 MHz may be off by more. The datasheet does not say
/// by how much.
// TODO: measure on hardware what the oscillator runs at in 4 MHz mode with the
// calibration for 8 MHz.
#[test]
fn both_frequencies_of_the_rc_oscillator_are_off_by_as_much() {
    for (cksel, low, high) in [(0b0100, 7_200_000, 8_800_000), (0b0010, 3_600_000, 4_400_000)] {
        let clock = |param| {
            let board = board().fuse("CKSEL", cksel).param("fRC", param).unwrap();
            board.starts_at()
        };
        assert_eq!(clock(Param::Minimum), Ok(low));
        assert_eq!(clock(Param::Maximum), Ok(high));
    }
}

/// Tables 6-2, 6-4 and 6-5: 14 CK from reset, with 512 or 8192 cycles of the
/// watchdog oscillator more. SUT 11 is reserved. The notes of tables 6-4 and
/// 6-5: with RSTDISBL programmed it is 14 CK and 4 ms at least.
#[test]
fn sut_selects_the_start_up_time_of_every_clock_source() {
    for cksel in [0b0000, 0b0010, 0b0100, 0b0110] {
        let start_up = |board: Board, sut| {
            let board = board.external_clock(8_000_000).fuse("CKSEL", cksel).fuse("SUT", sut);
            board.config.delay(0, WATCHDOG_HZ).map(|delay| (delay.ck, delay.time_out))
        };
        let expected = [Ok((14, 0)), Ok((14, 512)), Ok((14, 8_192))];
        assert_eq!([0, 1, 2].map(|sut| start_up(board(), sut)), expected, "{cksel:04b}");
        let why = format!("SUT = 11 is reserved for CKSEL = {cksel:04b}");
        assert_eq!(start_up(board(), 3), Err(why));
        let shortest = if cksel == 0 { 0 } else { 512 };
        assert_eq!(start_up(board().program("RSTDISBL"), 0), Ok((14, shortest)));
    }
}

/// Table 20-4: the high fuse byte has WDTON in bit 4, BODLEVEL in bits 3 to 1
/// and RSTDISBL in bit 0. Table 22-5: the level that BODLEVEL selects. Section
/// 8.5.1: BORF tells.
#[test]
fn bodlevel_selects_the_brown_out_level() {
    let resets = |level: u8, volts: f64| {
        let high = 0b1101_0001 | level << 1;
        let board = Board::new(device()).fuses(&[0xE2, high, 0xFF]).skip_start_up();
        let mut mcu = build_for(board.params(Param::Typical), |a| {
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
}

/// Section 6.5.1: OSCCAL has seven bits, and bit 7 "will always read as zero".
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

/// Section 4.5: "The Stack Pointer is implemented as one 8-bit register", which
/// starts at RAMEND, and chapter 24 has 0x5E reserved. But RAMEND of the
/// ATtiny4313 is 0x015F by table 5-2, which takes nine bits. Microchip's ATDF
/// gives the chip a 16-bit SP, and avr-gcc an SPH. The model follows those.
// TODO: read SPH on hardware.
#[test]
fn the_attiny4313_has_sph() {
    let mut mcu = build_for(board(), |a| {
        a.lds(16, SPL).lds(17, SPH).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(u16::from_le_bytes([mcu.cpu.r[16], mcu.cpu.r[17]]), RAM_END);
}

/// Figure 1-1: port A has PA0 to PA2, port B PB0 to PB7 and port D PD0 to PD6.
/// Section 10.3 has their registers, and the bits without a pin read as zero.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        for (ddr, port) in [(0x3A, 0x3B), (DDRB, PORTB), (0x31, PORTD)] {
            store(a, ddr, 0xFF);
            store(a, port, 0xA5);
        }
        a.nop().nop().lds(20, 0x39).lds(21, PINB).lds(22, 0x30).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..23], [0x05, 0xA5, 0x25]);
    let level = |name: &str| mcu.nets().level(mcu.pad(name).unwrap());
    for (port, pins) in [('A', 3), ('B', 8), ('D', 7)] {
        for bit in 0..pins {
            let expected = if 0xA5 & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
    assert!(mcu.pad("PA3").is_err() && mcu.pad("PD7").is_err());
}

/// Section 10.3.1: with PUD, bit 7 of MCUCR, the pull-ups are disabled "even if
/// the DDxn and PORTxn Registers are configured to enable the pull-ups".
#[test]
fn pud_in_bit_7_of_mcucr_disables_the_pull_ups() {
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

/// Sections 7.5.1, 9.3.1 and 10.3.1: all bits of MCUCR are R/W.
#[test]
fn mcucr_keeps_every_bit() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, 0xFF);
        a.lds(20, MCUCR);
        store(a, MCUCR, 0);
        a.lds(21, MCUCR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0xFF, 0));
}

/// What BODCR reads as after both its bits, `before` NOPs, `second`, and
/// `after` NOPs, or the fault.
fn bodcr(before: usize, second: u8, after: usize) -> Result<u8, Fault> {
    let mut mcu = build_for(board(), |a| {
        a.ldi(16, BODS | BODSE).ldi(17, second);
        // `out` takes a cycle: BODCR is I/O address 0x07.
        a.out(0x07, 16);
        nops(a, before);
        a.out(0x07, 17);
        nops(a, after);
        a.input(20, 0x07).halt();
    });
    mcu.run(100).map(|_| mcu.cpu.r[20])
}

/// Section 7.5.3: "BODS and BODSE must first be set to one. Second, within four
/// clock cycles, BODS must be set to one and BODSE must be set to zero", and
/// BODS "is automatically cleared after three clock cycles".
#[test]
fn bods_takes_its_sequence_in_bodcr() {
    assert_eq!([0, 2, 3].map(|after| bodcr(0, BODS, after)), [Ok(BODS), Ok(BODS), Ok(0)]);
    assert_eq!(bodcr(3, BODS, 0), Ok(BODS));
    assert_eq!(bodcr(4, BODS, 0), Ok(0), "too late");
}

/// The datasheet does not say what these do.
#[test]
fn writes_that_the_sequence_does_not_have_fault() {
    let again = "a write of BODSE while it is set (BODCR)";
    assert_eq!(bodcr(0, BODS | BODSE, 0), Err(undefined_in("SYSTEM", again)));
    let alone = "a write of BODSE without BODS (BODCR)";
    assert_eq!(bodcr(4, BODSE, 0), Err(undefined_in("SYSTEM", alone)));
}

/// How long a chip on `board` takes from a pin change in power-down mode to the
/// pin change's vector, with the brown-out detector turned off in sleep or not.
fn wake_up(board: Board, bods: bool) -> Time {
    let mut mcu = interrupted(board, |a| {
        store(a, PCMSK0, 1 << 2);
        store(a, GIMSK, PCIE0);
        store(a, MCUCR, SE | POWER_DOWN);
        a.ldi(16, BODS | BODSE).ldi(17, BODS).sei();
        if bods {
            a.out(0x07, 16).out(0x07, 17);
        }
        a.sleep().halt();
    });
    let pin = driver(&mut mcu, "PB2", Drive::High);
    mcu.start().unwrap();
    mcu.advance_to(Time::from_ms(1)).unwrap();
    assert!(mcu.cpu.sleeping);
    let at = mcu.now();
    mcu.drive(pin, Drive::Low);
    step_to(&mut mcu, 11);
    mcu.now() - at
}

/// Section 7.2: "When the BOD has been disabled, the wake-up time from sleep
/// mode will be approximately 60µs to ensure that the BOD is working correctly
/// before the MCU continues executing code."
#[test]
fn with_bods_waking_takes_60_us() {
    let bod = || board().fuse("BODLEVEL", 0b101);
    let took = wake_up(bod(), true);
    // And some cycles of 125 ns to the interrupt's vector.
    assert!((Time::from_us(60)..Time::from_us(62)).contains(&took), "{took:?}");
    assert!(wake_up(bod(), false) < Time::from_us(3));
}

/// Whether a chip with a crystal that sleeps with `mcucr` in MCUCR takes an
/// interrupt in the 100 ms after the pin `wake` falls. `setup` enables the
/// interrupt.
fn woken(mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let mut mcu = interrupted(crystal(), |a| {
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

fn crystal() -> Board {
    board().crystal(8_000_000).fuse("CKSEL", 0b1101)
}

/// Table 7-1: a low level on INT0 or INT1 and a pin change wake the chip from
/// every sleep mode, and an edge on INT0 or INT1 only from idle mode.
#[test]
fn the_external_interrupts_wake_the_chip_as_in_table_7_1() {
    let pcint13 = |a: &mut Asm| {
        store(a, PCMSK2, 1 << 2);
        store(a, GIMSK, PCIE2);
    };
    let falling = 0b1010;
    for mode in [0, POWER_DOWN, STANDBY, POWER_DOWN_TOO] {
        assert!(woken(SE | mode | falling, "PD2", pcint13), "a pin change, {mode:#x}");
        for (int, name) in [(INT0, "PD2"), (INT1, "PD3")] {
            let enable = |a: &mut Asm| store(a, GIMSK, int);
            assert_eq!(woken(SE | mode | falling, name, enable), mode == 0, "{name}, {mode:#x}");
            // A level has to be held until the chip is awake, and then
            // interrupts again and again: section 9.2.1.
            let mut mcu = interrupted(crystal(), |a| {
                enable(a);
                store(a, MCUCR, SE | mode);
                a.sei().sleep().halt();
            });
            let pin = driver(&mut mcu, name, Drive::High);
            mcu.start().unwrap();
            assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
            assert!(mcu.cpu.sleeping);
            mcu.drive(pin, Drive::Low);
            step_to(&mut mcu, HANDLER);
        }
    }
}

/// Table 7-2: SM1:0 01 and 11 are both power-down mode, and 10 is standby mode,
/// which is "recommended only with external crystals or resonators" and which
/// the RC oscillator leaves undefined.
#[test]
fn sm1_and_sm0_select_the_modes_of_table_7_2() {
    let slept = |mode: u8| {
        let mut mcu = build_for(board(), |a| {
            store(a, WDTCSR, 1 << 6);
            store(a, MCUCR, SE | mode);
            a.sleep().halt();
        });
        mcu.run(100)
    };
    for mode in [0, POWER_DOWN, POWER_DOWN_TOO] {
        assert!(slept(mode).is_ok(), "{mode:#x}");
    }
    let what = "a standby mode without a crystal or resonator as the clock source";
    assert_eq!(slept(STANDBY), Err(undefined_in("SYSTEM", what)));
}

/// How long the crystal's chip takes from a pin change in the sleep mode `mode`
/// to the pin change's vector.
fn wake_up_from(mode: u8) -> Time {
    let mut mcu = interrupted(crystal(), |a| {
        store(a, PCMSK0, 1 << 2);
        store(a, GIMSK, PCIE0);
        store(a, MCUCR, SE | mode);
        a.sei().sleep().halt();
    });
    let pin = driver(&mut mcu, "PB2", Drive::High);
    mcu.start().unwrap();
    mcu.advance_to(Time::from_ms(5)).unwrap();
    assert!(mcu.cpu.sleeping);
    let at = mcu.now();
    mcu.drive(pin, Drive::Low);
    step_to(&mut mcu, 11);
    mcu.now() - at
}

/// Section 7.1.3: "This mode is identical to Power-down with the exception that
/// the Oscillator is kept running. From Standby mode, the device wakes up in
/// six clock cycles." Table 6-7 has 16K cycles from power-down mode for CKSEL0
/// 1 and SUT 10, which is 2 ms at 8 MHz.
#[test]
fn standby_mode_wakes_without_the_start_up_time() {
    assert!(wake_up_from(STANDBY) < Time::from_us(3));
    for mode in [POWER_DOWN, POWER_DOWN_TOO] {
        assert!(wake_up_from(mode) > Time::from_us(2_048), "{mode:#x}");
    }
}

/// Sections 9.3.2, 9.3.4 and 9.3.5: GIMSK has INT1, INT0, PCIE0, PCIE2 and
/// PCIE1 in bits 7 to 3, PCMSK1 three bits and PCMSK2 seven. The others read as
/// zero.
#[test]
fn gimsk_and_the_pin_change_masks_have_the_bits_of_their_sections() {
    let mut mcu = build_for(board(), |a| {
        for (register, address) in (20..).zip([PCMSK0, PCMSK1, PCMSK2, GIMSK]) {
            store(a, address, 0xFF);
            a.lds(register, address);
        }
        a.halt();
    });
    // The levels that INT0 and INT1 ask for.
    for pin in ["PD2", "PD3"] {
        driver(&mut mcu, pin, Drive::High);
    }
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..24], [0xFF, 0b111, 0x7F, INT1 | INT0 | PCIE0 | PCIE2 | PCIE1]);
}

/// Tables 10-3, 10-5 and 10-8 have the pins of PCINT0 to PCINT17, sections
/// 9.3.4 to 9.3.6 their bits, and section 9.3.3 the flags of their groups:
/// PCIF0, PCIF2 and PCIF1 are bits 5, 4 and 3 of GIFR.
#[test]
fn each_pin_change_sets_its_groups_flag() {
    let port_b = (0..8).map(|bit| ('B', bit, PCMSK0, PCIE0));
    let port_a = (0..3).map(|bit| ('A', bit, PCMSK1, PCIE1));
    let port_d = (0..7).map(|bit| ('D', bit, PCMSK2, PCIE2));
    for (port, bit, mask, flag) in port_b.chain(port_a).chain(port_d) {
        // GIFR after the pin at `bit` changes, with `mask` of the group at
        // `masked`, and after a one is written to the flag alone.
        let gifr = |masked: u8| {
            let mut mcu = build_for(board().program("RSTDISBL"), |a| {
                store(a, mask, masked);
                nops(a, 40);
                a.lds(20, GIFR);
                store(a, GIFR, flag);
                a.lds(21, GIFR).halt();
            });
            let pin = driver(&mut mcu, &format!("P{port}{bit}"), Drive::Low);
            mcu.start().unwrap();
            mcu.driver_schedule(pin, Drive::High, mcu.time_of_cycle(20));
            assert_eq!(mcu.run(200), Ok(Stop::Halted));
            let external = !(INT0 | INT1);
            [mcu.cpu.r[20] & external, mcu.cpu.r[21] & external]
        };
        assert_eq!(gifr(1 << bit), [flag, 0], "P{port}{bit}");
        assert_eq!(gifr(!(1 << bit)), [0, 0], "P{port}{bit}");
    }
}

/// The flags of INT0 and INT1 in GIFR after both pins fall, and after they rise
/// again, with `isc` in MCUCR. The program clears both in between.
fn intf(isc: u8) -> [u8; 2] {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, isc);
        store(a, GIFR, INT0 | INT1);
        nops(a, 40);
        a.lds(20, GIFR);
        store(a, GIFR, INT0 | INT1);
        nops(a, 40);
        a.lds(21, GIFR).halt();
    });
    let pins = ["PD2", "PD3"].map(|name| driver(&mut mcu, name, Drive::High));
    mcu.start().unwrap();
    for pin in pins {
        mcu.driver_schedule(pin, Drive::Low, mcu.time_of_cycle(20));
        mcu.driver_schedule(pin, Drive::High, mcu.time_of_cycle(70));
    }
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    [mcu.cpu.r[20], mcu.cpu.r[21]]
}

/// Tables 9-2 and 9-3: ISC11 and ISC10 of MCUCR select INT1's sense, and ISC01
/// and ISC00 INT0's: the low level, any change, the falling or the rising edge.
/// Section 9.3.3: a flag is always clear for a level.
#[test]
fn isc1_and_isc0_select_the_sense_of_their_interrupts() {
    for (sense, [fell, rose]) in [(0, [0, 0]), (1, [1, 1]), (2, [1, 0]), (3, [0, 1])] {
        assert_eq!(intf(sense << 2), [fell * INT1, rose * INT1], "ISC1 {sense}");
        assert_eq!(intf(sense), [fell * INT0, rose * INT0], "ISC0 {sense}");
    }
}

/// Table 9-1: INT0 has vector 2 and INT1 vector 3.
#[test]
fn int0_and_int1_have_their_vectors() {
    for (enable, name, vector) in [(INT0, "PD2", 1), (INT1, "PD3", 2)] {
        let mut mcu = interrupted(board(), |a| {
            store(a, GIMSK, enable);
            a.sei();
            nops(a, 20);
            a.halt();
        });
        driver(&mut mcu, name, Drive::Low);
        step_to(&mut mcu, vector);
    }
}

/// Sections 12.11.8 and 12.11.9: TIFR has TOV1, OCF1A, OCF1B, ICF1, OCF0B, TOV0
/// and OCF0A in bits 7 to 5 and 3 to 0, and TIMSK their masks. Bit 4 reads as
/// zero. A one written to a flag clears it alone, whichever timer's it is.
#[test]
fn the_timers_share_tifr_and_timsk() {
    let mut mcu = build_for(board(), |a| {
        store(a, TIMSK, 0xFF);
        a.lds(18, TIMSK);
        store(a, TIMSK, OCF1B | OCF0A);
        a.lds(19, TIMSK);
        store(a, TIMSK, 0);
        // Both overflow, and match at 0. Timer/Counter1 captures the falling
        // edge of ICP1.
        store(a, TCNT0, 0xF0);
        store(a, TCNT1L + 1, 0xFF);
        store(a, TCNT1L, 0xF0);
        store(a, TCCR0B, 1);
        store(a, TCCR1B, 1);
        nops(a, 40);
        a.lds(20, TIFR);
        for (register, flag) in (21..).zip([TOV1, TOV0, ICF1, OCF1A | OCF0B]) {
            store(a, TIFR, flag);
            a.lds(register, TIFR);
        }
        a.halt();
    });
    let icp1 = driver(&mut mcu, "PD6", Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(icp1, Drive::Low, mcu.time_of_cycle(45));
    assert_eq!(mcu.run(300), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[18..20], [0b1110_1111, OCF1B | OCF0A]);
    let left = [
        TOV1 | OCF1A | OCF1B | ICF1 | OCF0B | TOV0 | OCF0A,
        OCF1A | OCF1B | ICF1 | OCF0B | TOV0 | OCF0A,
        OCF1A | OCF1B | ICF1 | OCF0B | OCF0A,
        OCF1A | OCF1B | OCF0B | OCF0A,
        OCF1B | OCF0A,
    ];
    assert_eq!(mcu.cpu.r[20..25], left);
}

/// Table 9-1: each flag of TIFR with its mask in TIMSK requests its timer's
/// vector, here counted from 0.
#[test]
fn each_flag_of_the_timers_has_its_vector() {
    let vectors = [(TOV1, 5), (OCF1A, 4), (OCF1B, 12), (OCF0B, 14), (TOV0, 6), (OCF0A, 13)];
    for (mask, vector) in vectors {
        let mut mcu = interrupted(board(), |a| {
            store(a, TIMSK, mask);
            store(a, TCNT0, 0xF0);
            store(a, TCNT1L + 1, 0xFF);
            store(a, TCNT1L, 0xF0);
            store(a, TCCR0B, 1);
            store(a, TCCR1B, 1);
            a.sei();
            nops(a, 40);
            a.halt();
        });
        step_to(&mut mcu, vector);
    }
}

/// Section 7.5.2: with PRTIM1, bit 3 of PRR, Timer/Counter1's clock is stopped,
/// and it leaves TIFR and TIMSK to Timer/Counter0. What Timer/Counter1's own
/// bits of them then do, the datasheet does not say.
#[test]
fn a_stopped_timer_1_leaves_tifr_and_timsk_to_timer_0() {
    let run = |enabled: u8, write: (u16, u8)| {
        let mut mcu = build_for(board(), |a| {
            store(a, TIMSK, enabled);
            store(a, PRR, 1 << 3);
            store(a, write.0, write.1);
            a.lds(20, TIMSK).lds(21, TIFR).halt();
        });
        mcu.run(100).map(|_| mcu.cpu.r[20])
    };
    assert_eq!(run(0, (TIMSK, TOV0)), Ok(TOV0));
    assert_eq!(run(0, (TIFR, 0xFF)), Ok(0), "no flag of Timer/Counter1 is set");
    let fault = Err(undefined_in("TC1", crate::power::STOPPED_ACCESS));
    assert_eq!(run(0, (TIMSK, TOV1)), fault);
    assert_eq!(run(OCF1A, (TIFR, 0)), fault);
}

/// Section 11.9: Timer/Counter0 toggles OC0A, PB2, on compare match in CTC
/// mode.
#[test]
fn timer_0_toggles_pb2() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRB, 1 << 2);
        store(a, OCR0A, 99);
        store(a, TCCR0A, 0b0100_0010);
        store(a, TCCR0B, 1);
        a.halt();
    });
    let pb2 = mcu.pad("PB2").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(100)), Ok(Stop::Deadline));
    let edges: Vec<_> = mcu.nets().history(pb2).iter().map(|&(at, _)| at).collect();
    // 100 cycles of 125 ns.
    let [.., a, b, c] = edges[..] else { panic!("{edges:?}") };
    assert_eq!([b - a, c - b], [Time::from_ns(12_500); 2]);
}

/// Section 12.11: Timer/Counter1 toggles OC1A, PB3, on compare match in CTC
/// mode.
#[test]
fn timer_1_toggles_pb3() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRB, 1 << 3);
        store(a, OCR1AL + 1, 1);
        store(a, OCR1AL, 0x8F);
        store(a, TCCR1A, 0b0100_0000);
        store(a, TCCR1B, 0b0000_1001);
        a.halt();
    });
    let pb3 = mcu.pad("PB3").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(300)), Ok(Stop::Deadline));
    let edges: Vec<_> = mcu.nets().history(pb3).iter().map(|&(at, _)| at).collect();
    let [.., a, b] = edges[..] else { panic!("{edges:?}") };
    // 400 cycles of 125 ns.
    assert_eq!(b - a, Time::from_us(50));
}

/// Section 13.4.1: PSR10, bit 0 of GTCCR, resets the prescaler that both timers
/// share, and "is normally cleared immediately by hardware". There is no TSM:
/// "Bits 7..1" always read as zero.
#[test]
fn psr10_resets_the_prescaler_and_there_is_no_tsm() {
    // TCNT0 and TCNT1 after 8 cycles of the prescaler that a reset of it cuts
    // short, or not.
    let counted = |gtccr: u8| {
        let mut mcu = build_for(board(), |a| {
            // In I/O space, as `out` takes a cycle.
            a.ldi(16, 1).ldi(17, gtccr).ldi(18, 0b010);
            a.out(0x23, 16).out(0x33, 18).out(0x2E, 18);
            nops(a, 2);
            // 6 cycles after the first reset of the prescaler.
            a.out(0x23, 17).input(22, 0x23).nop().nop();
            a.lds(20, TCNT0).lds(21, TCNT1L).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[22], 0);
        (mcu.cpu.r[20], mcu.cpu.r[21])
    };
    assert_eq!(counted(0b1000_0000), (1, 1));
    assert_eq!(counted(0b1000_0001), (0, 0));
}

/// Section 12.5: Timer/Counter1 captures TCNT1 at an edge of ICP1, PD6.
#[test]
fn timer_1_captures_an_edge_of_pd6() {
    let mut mcu = build_for(board(), |a| {
        store(a, TCCR1B, 1);
        nops(a, 60);
        a.lds(20, ICR1L).lds(21, TIFR).halt();
    });
    let icp1 = driver(&mut mcu, "PD6", Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(icp1, Drive::Low, mcu.time_of_cycle(30));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    assert_ne!(mcu.cpu.r[21] & ICF1, 0);
    assert!((25..35).contains(&mcu.cpu.r[20]), "{}", mcu.cpu.r[20]);
}

/// Hold PB0, AIN0, and PB1, AIN1, at `volts`.
fn inputs(mcu: &mut Standalone, volts: [f64; 2]) -> [SourceId; 2] {
    let gnd = mcu.rails.gnd;
    let nets = ["PB0", "PB1"].map(|name| mcu.pad(name).unwrap());
    std::array::from_fn(|input| mcu.sim.source_add(nets[input], gnd, volts[input]))
}

/// ACSR some cycles after it is written `acsr`, with AIN0 and AIN1 at `volts`.
fn acsr(acsr: u8, volts: [f64; 2]) -> u8 {
    let mut mcu = build_for(board().params(Param::Typical), |a| {
        store(a, ACSR, acsr);
        // tBG, 40 us, is 320 cycles.
        a.ldi(17, 0);
        let wait = a.here();
        a.subi(17, 1).brne(wait).lds(20, ACSR).halt();
    });
    inputs(&mut mcu, volts);
    assert_eq!(mcu.run(2_000), Ok(Stop::Halted));
    mcu.cpu.r[20]
}

/// Chapter 17: "When the voltage on the positive pin AIN0 is higher than the
/// voltage on the negative pin AIN1, the Analog Comparator output, ACO, is
/// set." Section 17.1.1: with ACBG, bit 6, the bandgap reference of 1.1 V
/// replaces AIN0, and with ACD, bit 7, the comparator is off. There is no
/// multiplexer.
#[test]
fn the_comparator_compares_pb0_or_the_bandgap_with_pb1() {
    let aco = |bits, volts| acsr(bits, volts) & 1 << 5 != 0;
    assert!(aco(0, [2.0, 1.9]));
    assert!(!aco(0, [1.9, 2.0]));
    assert!(aco(1 << 6, [0.0, 1.0]));
    assert!(!aco(1 << 6, [5.0, 1.2]));
    assert!(!aco(1 << 7, [2.0, 1.9]));
}

/// Table 9-1: ANALOG COMP is vector 11. Table 17-1: ACIS 00 is any change of
/// ACO.
#[test]
fn the_comparator_interrupts() {
    let mut mcu = interrupted(board(), |a| {
        store(a, ACSR, 1 << 3);
        a.sei();
        let wait = a.here();
        a.nop().rjmp(wait);
    });
    let [ain0, _] = inputs(&mut mcu, [1.0, 2.0]);
    mcu.start().unwrap();
    mcu.advance_to(Time::from_us(20)).unwrap();
    assert_eq!(mcu.cpu.r[20], 0);
    mcu.sim.source_set(ain0, 3.0);
    step_to(&mut mcu, 10);
}

/// Section 17.1.1: with ACIC, bit 2, the comparator triggers Timer/Counter1's
/// input capture in place of ICP1.
#[test]
fn timer_1_captures_the_comparator_with_acic() {
    let captured = |acic: u8| {
        let mut mcu = build_for(board(), |a| {
            store(a, ACSR, acic);
            // The rising edge.
            store(a, TCCR1B, 1 << 6 | 1);
            let wait = a.here();
            a.lds(20, TIFR).cpi(21, 1).brbc(1, wait).halt();
        });
        driver(&mut mcu, "PD6", Drive::Low);
        let [ain0, _] = inputs(&mut mcu, [1.0, 2.0]);
        mcu.start().unwrap();
        mcu.advance_to(Time::from_us(20)).unwrap();
        assert_eq!(mcu.cpu.r[20] & ICF1, 0);
        mcu.sim.source_set(ain0, 3.0);
        mcu.advance_to(Time::from_us(40)).unwrap();
        mcu.cpu.r[20] & ICF1 != 0
    };
    assert_eq!([captured(0), captured(1 << 2)], [false, true]);
}

/// Section 17.1.2: AIN1D and AIN0D, bits 1 and 0 of DIDR, disable the digital
/// inputs of AIN1, PB1, and AIN0, PB0, whose bits of PINB "will always read as
/// zero". The other bits of DIDR read as zero.
#[test]
fn didr_disables_the_digital_inputs_of_pb0_and_pb1() {
    let pinb = |didr: u8| {
        let mut mcu = build_for(board(), |a| {
            store(a, PORTB, 0b111);
            store(a, DIDR, didr);
            a.nop().nop().nop().lds(20, PINB).lds(21, DIDR).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        [mcu.cpu.r[20] & 0b111, mcu.cpu.r[21]]
    };
    assert_eq!([pinb(0), pinb(1)], [[0b111, 0], [0b110, 1]]);
    assert_eq!([pinb(2), pinb(0xFF)], [[0b101, 2], [0b100, 3]]);
}

/// Section 17.1.2 has a disabled input "always read as zero", but table 10-7
/// has an enabled pin change interrupt keep that of PB0 and PB1 on: DIEOE is
/// PCINTn • PCIE and DIEOV 1, without DIDR.
// TODO: measure on hardware what the input reads with both.
#[test]
fn a_pin_change_interrupt_on_a_disabled_input_faults() {
    let mut mcu = build_for(board(), |a| {
        store(a, PORTB, 1);
        store(a, DIDR, 1);
        store(a, PCMSK0, 1);
        store(a, GIMSK, PCIE0);
        a.halt();
    });
    let what = "a pin change or start condition interrupt on a pin whose digital input is \
                disabled (DIDRn)";
    assert_eq!(mcu.run(100), Err(undefined_in("EXINT", what)));
}

/// Section 14.10: the USART's registers. At 8 MHz UBRR 1 makes a bit 32 cycles,
/// 4 us: a start bit, 0x35 from its lowest bit on, and a stop bit, on TXD, PD1.
#[test]
fn the_usart_sends_on_pd1() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, UCSRA).lds(21, UCSRC);
        store(a, UBRRL, 1);
        store(a, UCSRB, 1 << 3);
        store(a, UDR, 0x35);
        a.halt();
    });
    let txd = mcu.pad("PD1").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(100)), Ok(Stop::Deadline));
    // Sections 14.10.2 and 14.10.4: UDRE is set after a reset, and 8 data bits
    // selected.
    assert_eq!(mcu.cpu.r[20..22], [1 << 5, 0b110]);
    let nets = mcu.nets();
    let mut edges = nets.history(txd).iter().filter(|&&(_, level)| level == Level::Low);
    let start = edges.next().expect("a start bit").0;
    let middle = |bit: u64| nets.level_at(txd, start + Time::from_us(4 * bit + 2));
    let sent: u16 = (0..10).map(|bit| u16::from(middle(bit) == Level::High) << bit).sum();
    assert_eq!(sent, 1 << 9 | 0x35 << 1);
}

/// Table 14-4 and chapter 15: UMSEL1:0 of 11 is the master SPI mode, with its
/// clock on XCK, PD2, and its data on TXD. A bit lasts 2 (UBRR + 1) cycles.
#[test]
fn the_usart_is_an_spi_master_on_pd2_and_pd1() {
    let mut mcu = build_for(board(), |a| {
        store(a, 0x31, 1 << 2);
        store(a, UCSRC, 0b1100_0000);
        store(a, UCSRB, 1 << 3);
        store(a, UBRRL, 3);
        store(a, UDR, 0x35);
        a.halt();
    });
    let [xck, txd] = ["PD2", "PD1"].map(|name| mcu.pad(name).unwrap());
    assert_eq!(mcu.advance_to(Time::from_us(50)), Ok(Stop::Deadline));
    let nets = mcu.nets();
    let rises: Vec<_> =
        nets.history(xck).iter().filter(|&&(_, level)| level == Level::High).collect();
    assert_eq!(rises.len(), 8);
    assert!(rises.windows(2).all(|pair| pair[1].0 - pair[0].0 == Time::from_us(1)));
    // The most significant bit first.
    let sent = rises.iter().map(|&&(at, _)| nets.level_at(txd, at) == Level::High);
    assert_eq!(sent.fold(0, |byte, bit| byte << 1 | u8::from(bit)), 0x35);
}

/// Section 14.10.5: UBRRH and UBRRL are two registers, of which UBRRH has four
/// bits.
#[test]
fn ubrrh_has_the_four_highest_bits_of_the_baud_rate() {
    let mut mcu = build_for(board(), |a| {
        store(a, UBRRH, 0xF1);
        store(a, UBRRL, 0x23);
        a.lds(20, UBRRH).lds(21, UBRRL).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..22], [0x01, 0x23]);
}

/// Table 9-1: USART0 RX is vector 8, and RXD is PD0.
#[test]
fn the_usart_receives_on_pd0() {
    let mut mcu = interrupted(board(), |a| {
        store(a, UBRRL, 1);
        store(a, UCSRB, 1 << 7 | 1 << 4);
        a.sei();
        let wait = a.here();
        a.nop().rjmp(wait);
    });
    let rxd = driver(&mut mcu, "PD0", Drive::High);
    mcu.start().unwrap();
    let start = Time::from_us(20);
    for bit in 0..10u64 {
        let high = (1 << 9 | 0x35u16 << 1) >> bit & 1 != 0;
        let drive = if high { Drive::High } else { Drive::Low };
        mcu.driver_schedule(rxd, drive, start + Time::from_us(4 * bit));
    }
    step_to(&mut mcu, 7);
    assert_eq!(mcu.read(u32::from(UDR), Size::Byte), Ok(0x35));
    // The middle of the stop bit.
    let took = mcu.now() - start;
    assert!((Time::from_us(37)..Time::from_us(41)).contains(&took), "{took:?}");
}

/// Section 7.5.2: PRTIM1, PRTIM0, PRUSI and PRUSART, bits 3 to 0 of PRR, stop
/// their peripherals, whose registers then cannot be accessed. Bits 7 to 4 read
/// as zero.
#[test]
fn prr_stops_the_four_peripherals() {
    let stopped = [(3, TCCR1A, "TC1"), (2, TCNT0, "TC0"), (1, 0x2F, "USI"), (0, UCSRC, "USART")];
    for (bit, register, name) in stopped {
        let run = |prr: u8| {
            let mut mcu = build_for(board(), |a| {
                store(a, PRR, prr);
                a.lds(20, PRR).lds(21, register).halt();
            });
            mcu.run(100).map(|_| mcu.cpu.r[20])
        };
        assert_eq!(run(0xF0 | (0x0F & !(1 << bit))), Ok(0x0F & !(1 << bit)), "{name}");
        let fault = undefined_in(name, crate::power::STOPPED_ACCESS);
        assert_eq!(run(1 << bit), Err(fault));
    }
}

/// Table 8-3: with WDP 0 the watchdog times out after 2K cycles of its 128 kHz
/// oscillator, 16 ms, and with WDIE takes vector 19 of table 9-1.
#[test]
fn the_watchdog_interrupts_after_16_ms() {
    let mut mcu = interrupted(board(), |a| {
        store(a, WDTCSR, 1 << 6);
        a.sei().halt();
    });
    let started = mcu.now();
    step_to(&mut mcu, 18);
    let took = mcu.now() - started;
    assert!((Time::from_us(15_990)..Time::from_us(16_030)).contains(&took), "{took:?}");
}

/// Section 8.5.1 has WDRF, bit 3 of MCUSR, tell of a reset by the watchdog.
#[test]
fn the_watchdog_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(18, MCUSR);
        store(a, WDTCSR, 1 << 3);
        let wait = a.here();
        a.nop().rjmp(wait);
    });
    // It times out again and again, as WDRF sets WDE.
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[18], 0b1001);
}

/// Chapter 24 has 0x47 reserved, between CLKPR and OCR1BL.
#[test]
fn a_reserved_register_faults() {
    let mut mcu = board().build().unwrap();
    let fault = ComponentFault::Unmodelled { what: "a reserved I/O register" };
    assert_eq!(mcu.read(0x47, Size::Byte), Err(in_attiny4313(fault)));
}

/// Section 8.2.2: a low level on RESET, PA2, resets the chip, longer than tRST
/// of table 22-3.
#[test]
fn a_low_level_on_pa2_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PA2", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 8.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Note 5 of section 22.2: PA2 "has a weak drive strength as compared to
/// regular I/O pins". With RSTDISBL programmed it is an output, which sinks 4
/// mA at 0.6 V in figure 23-77, or through 150 Ω. PA0 has 0.8 V at 20 mA, or 40
/// Ω.
#[test]
fn pa2_as_an_output_drives_weakly() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, 0x3A, 0b101);
        a.halt();
    });
    let rails = mcu.rails;
    for (pin, ohms) in [("PA2", 150.0), ("PA0", 40.0)] {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        assert!((low - vcc * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
}

// Self-programming, chapter 19. What it shares with the ATtiny84A's is tested
// with the model.

/// SPMCSR in the I/O space, and its bits, section 19.7.1.
const SPMCSR: u16 = 0x37;
const RSIG: u8 = 1 << 5;
const CTPB: u8 = 1 << 4;
const PGWRT: u8 = 1 << 2;
const PGERS: u8 = 1 << 1;
const SPMEN: u8 = 1 << 0;

/// Run `program` on a chip that may program itself.
fn programmed(program: impl FnOnce(&mut Asm)) -> Result<Standalone, Fault> {
    let mut mcu = build_for(board().program("SELFPRGEN").calibration(0x55), |a| {
        program(a);
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000)?, Stop::Halted);
    Ok(mcu)
}

/// An SPM for the byte address `addr` with `word`, after a write of `bits`.
fn spm(a: &mut Asm, addr: u16, word: u8, bits: u8) {
    a.ldi(30, addr as u8).ldi(31, (addr >> 8) as u8).ldi(24, word).ldi(25, 0).movw(0, 24);
    a.ldi(16, bits).out(SPMCSR, 16).word(0x95E8);
}

/// Table 21-1: a page has 32 words, which PCWORD counts in Z5:1. Sections
/// 19.4.2 to 19.4.4: SPM loads the buffer and erases and writes the page.
#[test]
fn a_page_of_32_words_is_written() {
    let mcu = programmed(|a| {
        spm(a, 0x0F80, 0x11, SPMEN);
        spm(a, 0x0FBE, 0x22, SPMEN);
        spm(a, 0x0F80, 0, PGERS | SPMEN);
        spm(a, 0x0F80, 0, PGWRT | SPMEN);
    });
    let mcu = mcu.unwrap();
    let words: Vec<_> = (0x07C0..0x0800).map(|at| mcu.mem.flash_word(at).unwrap()).collect();
    let mut expected = vec![0xFFFF; 0x40];
    (expected[0], expected[31]) = (0x0011, 0x0022);
    assert_eq!(words, expected);
}

/// Section 19.7.1: "Writing any other combination than “100001”, “010001”,
/// “001001”, “000101”, “000011” or “000001” in the lower six bits will have no
/// effect." So the SPM does nothing.
#[test]
fn a_combination_that_is_no_command_has_no_effect() {
    let mcu = programmed(|a| {
        spm(a, 0x0040, 0, PGERS | PGWRT | SPMEN);
        spm(a, 0x0040, 0, PGERS);
    });
    // The erase would take 3.7 ms.
    assert!(mcu.unwrap().now() < Time::from_us(100));
}

/// Section 19.7.1 has CTPB clear the buffer as it "is written", without a
/// condition, and "any other combination" have no effect.
// TODO: measure on hardware what CTPB does with SPMEN clear.
#[test]
fn ctpb_with_anything_but_spmen_alone_faults() {
    let fault = undefined_in("SPM", "a write of SPMCSR with CTPB and not SPMEN alone");
    for bits in [CTPB, CTPB | PGWRT | SPMEN] {
        let ran = programmed(|a| _ = a.ldi(16, bits).out(SPMCSR, 16)).map(|_| ());
        assert_eq!(ran, Err(fault.clone()), "{bits:#b}");
    }
    assert!(programmed(|a| _ = a.ldi(16, CTPB | SPMEN).out(SPMCSR, 16)).is_ok());
}

/// Table 20-6: the device signature imprint table, which LPM reads after RSIG,
/// has the calibration for 8 MHz at 1 and that for 4 MHz at 3. The model has no
/// value for the second. From 5 on it is reserved.
#[test]
fn the_imprint_table_has_the_calibration_for_8_mhz() {
    let read = |at: u8| {
        let mcu = programmed(|a| {
            a.ldi(30, at).ldi(31, 0).ldi(16, RSIG | SPMEN).out(SPMCSR, 16).word(0x9004);
        });
        mcu.map(|mcu| mcu.cpu.r[0])
    };
    assert_eq!([0, 1, 2, 4].map(read), [Ok(0x1E), Ok(0x55), Ok(0x92), Ok(0x0D)]);
    let what = "a read of the RC oscillator's calibration byte at 4 MHz";
    assert_eq!(read(3), Err(in_attiny4313(ComponentFault::Unmodelled { what })));
    assert!(read(5).is_err());
}
