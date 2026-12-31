//! The ATtiny167 at its pins, from DS40002167A. The ADC and the comparator are
//! in `adc/tests/attiny167.rs`.

use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical, Element, Level};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_parts::clock::oscillator;

use super::*;
use crate::asm::Asm;
use crate::device::{Model, Pin, SignalPin};
use crate::spm::Sections;
use crate::testing::{Board, build_for, in_peripheral, in_u1, step_to};
use crate::{adc, exint, timer8, timer16, tocpm, usi, wdt};

// The registers' addresses in data memory, chapter 24.
const DDRA: u16 = 0x21;
const PORTA: u16 = 0x22;
const PINB: u16 = 0x23;
const DDRB: u16 = 0x24;
const PORTB: u16 = 0x25;
const PORTCR: u16 = 0x32;
const TIFR0: u16 = 0x35;
const TIFR1: u16 = 0x36;
const PCIFR: u16 = 0x3B;
const EIFR: u16 = 0x3C;
const EIMSK: u16 = 0x3D;
const EECR: u16 = 0x3F;
const EEDR: u16 = 0x40;
const EEARL: u16 = 0x41;
const EEARH: u16 = 0x42;
const GTCCR: u16 = 0x43;
const TCCR0A: u16 = 0x45;
const TCCR0B: u16 = 0x46;
const TCNT0: u16 = 0x47;
const OCR0A: u16 = 0x48;
const SPCR: u16 = 0x4C;
const SPDR: u16 = 0x4E;
const SMCR: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const SPMCSR: u16 = 0x57;
const WDTCR: u16 = 0x60;
const PRR: u16 = 0x64;
const LINCR: u16 = 0xC8;
const OSCCAL: u16 = 0x66;
const PCICR: u16 = 0x68;
const EICRA: u16 = 0x69;
const PCMSK0: u16 = 0x6B;
const PCMSK1: u16 = 0x6C;
const TIMSK0: u16 = 0x6E;
const TIMSK1: u16 = 0x6F;
const ADCSRA: u16 = 0x7A;
const TCCR1A: u16 = 0x80;
const TCCR1B: u16 = 0x81;
const TCCR1C: u16 = 0x82;
const TCCR1D: u16 = 0x83;
const TCNT1L: u16 = 0x84;
const ICR1L: u16 = 0x86;
const ASSR: u16 = 0xB6;
const USICR: u16 = 0xB8;
const USISR: u16 = 0xB9;
const USIDR: u16 = 0xBA;
const USIPP: u16 = 0xBC;

/// SE of SMCR, and SM1:0 of each mode, section 5.9.1 and table 5-2.
const SE: u8 = 1;
const ADC_NOISE_REDUCTION: u8 = 0b01 << 1;
const POWER_DOWN: u8 = 0b10 << 1;
const POWER_SAVE: u8 = 0b11 << 1;

// MCUCR's, section 5.9.2.
const BODS: u8 = 1 << 6;
const BODSE: u8 = 1 << 5;
const PUD: u8 = 1 << 4;

// WDTCR's, section 6.3.3.
const WDIE: u8 = 1 << 6;
const WDCE: u8 = 1 << 4;
const WDE: u8 = 1 << 3;

// ASSR's, section 10.11.5.
const EXCLK: u8 = 1 << 6;
const AS0: u8 = 1 << 5;

/// CKSEL of the clock sources, table 4-1.
const EXTERNAL: u8 = 0b0000;
const RC: u8 = 0b0010;
const RC_128K: u8 = 0b0011;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 60;

/// An ATtiny167 as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator. That and the watchdog's run at their nominal frequencies.
fn board() -> Board {
    shipped().unprogram("CKDIV8").skip_start_up()
}

/// One as it is shipped, with the same oscillators.
fn shipped() -> Board {
    Board::new(device()).param("fWDT", Param::Typical).unwrap()
}

/// One that runs from a crystal of 8 MHz.
fn crystal() -> Board {
    board().crystal(8_000_000).fuse("CKSEL", 0b1111)
}

/// The fault a run stops with where U1, the ATtiny167 under test, faults with
/// `fault`.
fn in_attiny167(fault: ComponentFault) -> Fault {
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

fn write(mcu: &mut Standalone, addr: u16, value: u8) -> Result<(), Fault> {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value))
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    write(mcu, addr, value).unwrap();
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

/// A chip on `board` with a vector table, table 7-1: two words for each of the
/// 20 vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2).nop();
        while a.here() < 40 {
            a.rjmp(HANDLER).nop();
        }
        while a.here() < HANDLER {
            a.nop();
        }
        a.subi(20, 0xFF).reti();
        main(a);
    })
}

/// Run on without end.
fn forever(a: &mut Asm) {
    let here = a.here();
    a.nop().rjmp(here);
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

fn pin(port: char, bit: u8) -> Pin {
    Pin { port, bit }
}

/// Chapter 25 has JMP and CALL, but no multiply instructions.
#[test]
fn the_attiny167_has_jmp_and_call_but_no_multiply_instructions() {
    let mut mcu = build_for(board(), |a| {
        // JMP 0x1000, over the reach of RJMP, and CALL 0x1800.
        a.word(0x940C).word(0x1000);
        while a.here() < 0x1000 {
            a.nop();
        }
        a.word(0x940E).word(0x1800).halt();
        while a.here() < 0x1800 {
            a.nop();
        }
        a.ldi(20, 7).ret();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 7);
    let mut mcu = build_for(board(), |a| {
        // MUL r0, r0.
        a.word(0x9C00);
    });
    let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: 0x9C00 };
    assert_eq!(mcu.run(10), Err(in_attiny167(fault)));
}

/// Table 7-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 9-3 and 9-6 the pins.
#[test]
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn the_models_have_the_attiny167s_vectors_and_pins() {
    let pa = |bit| pin('A', bit);
    let pb = |bit| pin('B', bit);
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(3), Some(4), None, None] };
                expected.int[0] = Some(1);
                expected.int[1] = Some(2);
                assert_eq!(*vectors, expected);
                assert_eq!(int[..3], [Some(pb(6)), Some(pa(3)), None]);
                let port_a = (0..8).map(|bit| (bit, pa(bit as u8)));
                let port_b = (0..8).map(|bit| (8 + bit, pb(bit as u8)));
                assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b)));
                // Note 1 of table 5-1.
                assert_eq!(synchronous & 0b11, 0b11);
            }
            Model::Timer8 { vectors, kind, t, outputs, tosc, .. } => {
                assert_eq!(*vectors, timer8::Vectors { compa: 10, compb: None, ovf: 11 });
                assert_eq!(*kind, timer8::Kind::AsynchronousOneUnit);
                assert_eq!((*t, *outputs), (None, [Some(pa(2)), None]));
                assert_eq!(*tosc, Some([pb(4), pb(5)]));
            }
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                let expected =
                    timer16::Vectors { capt: 6, compa: 7, compb: 8, compc: None, ovf: 9 };
                assert_eq!(*vectors, expected);
                assert_eq!((*channels, *icp, *t), (2, pa(4), Some(pa(5))));
                assert_eq!(*outputs, [None; 3]);
            }
            // Bit 0 of TCCR1D is OC1AU, on PB0, and bit 4 is OC1BU, on PB1.
            Model::Tocpm { timers, pins, .. } => {
                let expected = [0, 2, 4, 6, 1, 3, 5, 7].map(pb);
                assert_eq!((*timers, *pins), (&["TC1"][..], expected));
                assert_eq!(pins.len(), tocpm::CHANNELS);
            }
            Model::Spi { vector, ss, sck, mosi, miso, alternative, .. } => {
                assert_eq!(*vector, 14);
                assert_eq!([*ss, *sck, *mosi, *miso], [6, 5, 4, 2].map(pa));
                assert_eq!(*alternative, None);
            }
            // USIPP moves DI, DO and USCK from port B to PA4, PA2 and PA5.
            Model::Usi { vectors, pins, .. } => {
                assert_eq!((vectors.start, vectors.overflow), (18, 19));
                let port_b = usi::Pins { data_in: pb(0), data_out: pb(1), usck: pb(2) };
                let port_a = usi::Pins { data_in: pa(4), data_out: pa(2), usck: pa(5) };
                assert_eq!(*pins, [port_b, port_a]);
            }
            Model::Lin { vectors, txd, rxd, .. } => {
                assert_eq!((vectors.complete, vectors.error), (12, 13));
                assert_eq!([*txd, *rxd], [pa(1), pa(0)]);
            }
            Model::Eeprom { vector, size, .. } => assert_eq!((*vector, *size), (16, 512)),
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (5, wdt::Kind::Single));
            }
            Model::Adc { vector, kind, inputs, comparator, second, ain, aref, .. } => {
                assert_eq!((*vector, *comparator, *second), (15, 17, None));
                assert_eq!(*kind, adc::Kind::Attiny167);
                let channels = (0..8).map(pa).chain((5..8).map(pb));
                let channels = channels.map(|pin| Some(SignalPin::Port(pin)));
                assert_eq!(*inputs, Vec::from_iter(channels));
                assert_eq!((ain, *aref), (&vec![pa(6), pa(7)], Some(pa(7))));
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (64, 0x2000));
                assert_eq!(flash.sections, Sections::One { has_rsig: true });
                assert!(flash.ignores_other_commands);
            }
            Model::System { clkcr, clock_switch, .. } => {
                assert_eq!((*clkcr, *clock_switch), (None, false));
            }
            Model::Gpior { .. } | Model::Portcr { .. } | Model::Gtccr { .. } => {}
            other => panic!("{other:?}"),
        }
    }
    let mut expected = Vec::from([
        "EXINT",
        "EEPROM",
        "ADC",
        "TC0",
        "TC1",
        "TC1 outputs",
        "SPI",
        "USI",
        "WDT",
        "SYSTEM",
        "GPIOR",
        "PORTCR",
        "SPM",
        "GTCCR",
        "LIN",
    ]);
    names.sort_unstable();
    expected.sort_unstable();
    assert_eq!(names, expected);
}

/// Table 9-6: RESET is PB7, and XTAL1 and XTAL2 are PB4 and PB5.
#[test]
fn reset_and_the_crystal_are_on_port_b() {
    let pb = |bit| SignalPin::Port(pin('B', bit));
    assert_eq!(device().reset_pin, Some(pb(7)));
    assert_eq!((device().xtal1, device().xtal2), (pb(4), Some(pb(5))));
}

/// Section 4.2.1: "the Internal RC Oscillator running at 8 MHz with the longest
/// start-up time and an initial system clock divided by 8".
#[test]
fn a_shipped_attiny167_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 4-1: CKSEL selects the clock source. 0001 has none.
#[test]
fn cksel_selects_the_clocks_of_table_4_1() {
    let clock = |cksel| board().fuse("CKSEL", cksel).external_clock(12_000_000).starts_at();
    assert_eq!(clock(EXTERNAL), Ok(12_000_000));
    assert_eq!(clock(RC), Ok(8_000_000));
    assert_eq!(clock(RC_128K), Ok(128_000));
    let error = clock(0b0001).unwrap_err();
    assert!(error.contains("reserved"), "{error}");
}

/// Tables 4-4, 4-5 and 4-7 to 4-9: from a reset, 14 CK and 0, 4.1 or 65 ms as
/// SUT selects. Table 4-2: they are 512 and 8K cycles of the watchdog
/// oscillator. A crystal's own cycles come on top.
#[test]
fn the_clocks_start_after_the_times_of_their_tables() {
    let start_up = |cksel, sut| {
        let config = board().fuse("CKSEL", cksel).fuse("SUT", sut).config;
        config.delay(0, 128_000).map(|delay| (delay.ck, delay.time_out)).ok()
    };
    for cksel in [EXTERNAL, RC, RC_128K] {
        let given = [0b00, 0b01, 0b10, 0b11].map(|sut| start_up(cksel, sut));
        let expected = [Some((14, 0)), Some((14, 512)), Some((14, 8192)), None];
        assert_eq!(given, expected, "{cksel:04b}");
    }
    for cksel in [0b1000, 0b1010, 0b1100, 0b1110] {
        let given = [0b00, 0b01, 0b10, 0b11].map(|sut| start_up(cksel, sut));
        let expected = [(14, 512), (14, 8192), (14, 0), (14, 512)];
        assert_eq!(given, expected.map(Some), "{cksel:04b}");
        let given = [0b00, 0b01, 0b10, 0b11].map(|sut| start_up(cksel | 1, sut));
        let expected = [(14, 8192), (14, 0), (14, 512), (14, 8192)];
        assert_eq!(given, expected.map(Some), "{cksel:04b}");
    }
}

/// Note 3 of table 4-9: with RSTDISBL programmed an external clock that has no
/// delay gets 4.1 ms. Notes 3 and 5 of tables 4-4, 4-5 and 4-7 have such a
/// setting of the other clocks "only available if RSTDISBL fuse is not set".
#[test]
fn rstdisbl_leaves_no_clock_without_a_delay() {
    let start_up = |cksel, sut| {
        let config = board().program("RSTDISBL").fuse("CKSEL", cksel).fuse("SUT", sut).config;
        config.delay(0, 128_000).map(|delay| (delay.ck, delay.time_out))
    };
    assert_eq!(start_up(EXTERNAL, 0b00), Ok((14, 512)));
    assert_eq!(start_up(RC, 0b01), Ok((14, 512)));
    for (cksel, sut) in [(RC, 0b00), (RC_128K, 0b00), (0b1110, 0b10), (0b1111, 0b01)] {
        let error = start_up(cksel, sut).unwrap_err();
        assert!(error.contains("RSTDISBL"), "{cksel:04b}, {sut:02b}: {error}");
    }
}

/// Table 4-4, on the chip: 14 cycles of the RC oscillator and 65 ms after VCC
/// has risen, which table 4-2 has as 8K cycles of the watchdog's 128 kHz.
#[test]
fn a_shipped_chip_starts_64_ms_after_the_supply() {
    let mut mcu = build_for(shipped(), |a| {
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    let took = mcu.now();
    assert!((Time::from_ms(64)..Time::from_us(64_100)).contains(&took), "{took:?}");
}

/// Table 4-6: a crystal's range by CKSEL3:1.
#[test]
fn a_crystal_has_to_be_in_the_range_of_cksel() {
    let starts = |cksel, hz| board().fuse("CKSEL", cksel).crystal(hz).starts_at().is_ok();
    for (cksel, low, high) in [
        (0b1001, 400_000, 900_000),
        (0b1011, 900_000, 3_000_000),
        (0b1101, 3_000_000, 8_000_000),
        (0b1111, 8_000_000, 16_000_000),
    ] {
        let expected = [false, true, true, false];
        assert_eq!([low - 1, low, high, high + 1].map(|hz| starts(cksel, hz)), expected);
    }
}

/// Table 22-2: an external clock of up to 16 MHz at 4.5 V.
#[test]
fn an_external_clock_goes_up_to_16_mhz() {
    let config = |hz| board().fuse("CKSEL", EXTERNAL).external_clock(hz);
    assert_eq!(config(16_000_000).starts_at(), Ok(16_000_000));
    assert!(config(16_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Tables 4-4 and 4-7: from power-down the RC oscillator starts in 6 CK, and a
/// crystal in 258, 1K or 16K CK as CKSEL0 and SUT select.
#[test]
fn a_clock_wakes_after_the_cycles_of_its_table() {
    let cycles = |time: Time| time.as_ps() / 125_000;
    // The interrupt takes some more: section 2.7.2.
    let rc = cycles(wake_up(board(), POWER_DOWN));
    assert!((6..24).contains(&rc), "{rc}");
    for (cksel, sut, ck) in
        [(0b1100, 0b00, 258), (0b1100, 0b10, 1024), (0b1101, 0b00, 1024), (0b1101, 0b01, 16384)]
    {
        let crystal = crystal().fuse("CKSEL", cksel).fuse("SUT", sut);
        let took = cycles(wake_up(crystal, POWER_DOWN));
        assert!((ck..ck + 24).contains(&took), "{took} for {ck}");
    }
}

/// Section 4.5.1: OSCCAL has a range that CAL7 selects and a frequency in it
/// that CAL6:0 do. The datasheet has no curve of them, and so a change faults.
#[test]
fn a_change_of_osccal_faults() {
    let mut mcu = idle(board().calibration(0x55));
    assert_eq!(get(&mut mcu, OSCCAL), 0x55);
    set(&mut mcu, OSCCAL, 0x55);
    let fault = write(&mut mcu, OSCCAL, 0x56).and_then(|()| mcu.run(10).map(drop));
    assert!(fault.is_err());
}

// ---- the ports ----

/// Section 1.6: port A has eight pins, and port B has PB7 with RSTDISBL
/// programmed, note 1 of table 21-4.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = idle(board().program("RSTDISBL"));
    for (addr, value) in [(DDRA, 0xFF), (PORTA, 0b1010_0110), (DDRB, 0xFF), (PORTB, 0b1100_0101)] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    for (port, value) in [('A', 0b1010_0110), ('B', 0b1100_0101)] {
        for bit in 0..8 {
            let expected = if value & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
}

/// Section 9.3.4: "If PB7 is used as a reset pin, DDB7, PORTB7 and PINB7 will
/// all read 0", and PB4 and PB5 as clock pins do too.
#[test]
fn the_bits_of_reset_and_of_the_crystal_read_as_0() {
    let read = |board: Board| {
        let mut mcu = idle(board);
        for addr in [DDRB, PORTB] {
            set(&mut mcu, addr, 0xFF);
        }
        mcu.run(4).unwrap();
        [DDRB, PORTB, PINB].map(|addr| get(&mut mcu, addr))
    };
    assert_eq!(read(board()), [0x7F; 3]);
    assert_eq!(read(crystal()), [0x4F; 3]);
}

/// Section 9.3.2: PUDA and PUDB disable the pull-ups of their port, and are
/// "ORed with the global Pull-up Disable bit (PUD)".
#[test]
fn portcr_and_pud_disable_the_pull_ups() {
    use Level::{Floating, High};
    for (mcucr, portcr, expected) in [
        (0, 0, [High, High]),
        (0, 0b01, [Floating, High]),
        (0, 0b10, [High, Floating]),
        (PUD, 0, [Floating, Floating]),
        (PUD, 0b11, [Floating, Floating]),
    ] {
        let mut mcu = idle(board());
        for (addr, value) in [(PORTA, 1), (PORTB, 1), (MCUCR, mcucr), (PORTCR, portcr)] {
            set(&mut mcu, addr, value);
        }
        mcu.run(4).unwrap();
        assert_eq!(["PA0", "PB0"].map(|name| level(&mcu, name)), expected, "{portcr:#b}");
    }
}

/// Section 9.3.2: BBMA and BBMB are bits 4 and 5 of PORTCR. Section 9.2.3: "an
/// immediate tri-state period lasting one system clock cycle" comes before a
/// pin of the port drives.
#[test]
fn break_before_make_floats_the_pins_of_each_port_for_a_cycle() {
    let floats_for = |portcr: u8| {
        let mut mcu = build_for(board(), |a| {
            store(a, PORTCR, portcr);
            for addr in [PORTA, PORTB] {
                store(a, addr, 1);
            }
            nops(a, 5);
            for addr in [DDRA, DDRB] {
                store(a, addr, 1);
            }
            nops(a, 5);
            a.lds(20, PORTCR).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], portcr);
        ["PA0", "PB0"].map(|name| {
            let history = mcu.nets().history(mcu.pad(name).unwrap());
            // The first level is the one before the program.
            let pairs = history[1..].windows(2);
            let floating = pairs.filter(|w| w[0].1 == Level::Floating);
            floating.map(|w| w[1].0 - w[0].0).collect::<Vec<_>>()
        })
    };
    let cycle = || vec![Time::from_ns(125)];
    assert_eq!(floats_for(0b01_0000), [cycle(), vec![]]);
    assert_eq!(floats_for(0b10_0000), [vec![], cycle()]);
}

/// Section 5.9.2 has MCUCR's bits, section 5.9.3 PRR's, section 5.9.1 SMCR's
/// and section 9.3.2 PORTCR's. The others are reserved and read as zero.
#[test]
fn mcucr_prr_smcr_and_portcr_have_the_bits_of_their_sections() {
    let mut mcu = idle(board());
    for (addr, bits) in [(MCUCR, 0b0001_0000), (PRR, 0b11_1111), (SMCR, 0b111), (PORTCR, 0b11_0011)]
    {
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
        // BODS and BODSE need their sequence.
        let written = if addr == MCUCR { !(BODS | BODSE) } else { 0xFF };
        set(&mut mcu, addr, written);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
        set(&mut mcu, addr, 0);
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
    }
}

/// Section 22.2: 0.6 V at 10 mA, or 60 Ω, for the pins of ports A and B.
#[test]
fn the_pins_sink_as_strongly_as_section_22_2_has_them() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRA, 0xFF);
        store(a, DDRB, 0x7F);
        a.halt();
    });
    let rails = mcu.rails;
    for pin in ["PA4", "PB2", "PB6"] {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        assert!((low - vcc * 60.0 / 1_060.0).abs() < 1e-6, "{pin}: {low} V");
    }
}

// ---- sleep ----

/// A chip on `board` that sleeps with `smcr` in SMCR, and the pin `wake`, which
/// is high. `setup` enables an interrupt.
fn asleep(
    board: Board,
    smcr: u8,
    wake: &str,
    setup: impl FnOnce(&mut Asm),
) -> (Standalone, DriverId) {
    let mut mcu = interrupted(board, |a| {
        setup(a);
        store(a, SMCR, smcr);
        a.sei().sleep().halt();
    });
    let pin = driver(&mut mcu, wake, Drive::High);
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    (mcu, pin)
}

/// Whether such a chip takes the interrupt in the 100 ms after the pin falls.
fn woken(board: Board, smcr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let (mut mcu, pin) = asleep(board, smcr, wake, setup);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late).unwrap();
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    !mcu.cpu.sleeping
}

/// How long a chip on `board` takes from a pin change in the sleep mode `mode`
/// to the pin change's vector.
fn wake_up(board: Board, mode: u8) -> Time {
    let (mut mcu, pin) = asleep(board, SE | mode, "PA7", |a| {
        store(a, PCMSK0, 1 << 7);
        store(a, PCICR, 1);
    });
    // Until any oscillator that takes time to stop has done so.
    mcu.advance_to(Time::from_ms(5)).unwrap();
    let at = mcu.now();
    mcu.drive(pin, Drive::Low);
    step_to(&mut mcu, 6);
    mcu.now() - at
}

/// Table 5-1: a pin change and a low level on INT0 or INT1 wake the chip from
/// every sleep mode, and their edges from idle mode only (note 1).
#[test]
fn the_external_interrupts_wake_the_chip_as_in_table_5_1() {
    // ISCn1:0 of 10 is the falling edge.
    let int = |n: u8, isc: u8| {
        move |a: &mut Asm| {
            store(a, EICRA, isc << (2 * n));
            store(a, EIMSK, 1 << n);
        }
    };
    let pcint = |mask: u16, bit: u8, group: u8| {
        move |a: &mut Asm| {
            store(a, mask, 1 << bit);
            store(a, PCICR, 1 << group);
        }
    };
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN] {
        let smcr = SE | mode;
        assert!(woken(board(), smcr, "PA7", pcint(PCMSK0, 7, 0)), "PCINT7, {mode:#x}");
        assert!(woken(board(), smcr, "PB2", pcint(PCMSK1, 2, 1)), "PCINT10, {mode:#x}");
        for (n, name) in [(0, "PB6"), (1, "PA3")] {
            assert_eq!(woken(board(), smcr, name, int(n, 0b10)), mode == 0, "{name}, {mode:#x}");
            // The level has to be held until the chip is awake, and then
            // interrupts again and again: section 8.1.
            let (mut mcu, pin) = asleep(board(), smcr, name, int(n, 0));
            mcu.drive(pin, Drive::Low);
            step_to(&mut mcu, HANDLER);
        }
    }
}

/// Table 5-1: the watchdog wakes the chip from every mode, and Timer/Counter0
/// that runs from the I/O clock from idle mode alone.
#[test]
fn the_watchdog_and_timer_0_wake_the_chip_as_in_table_5_1() {
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN] {
        let wakes = |setup: fn(&mut Asm)| {
            let mut mcu = interrupted(board(), |a| {
                setup(a);
                store(a, SMCR, SE | mode);
                a.sei().sleep().cli().halt();
            });
            mcu.advance_to(Time::from_ms(40)).unwrap();
            mcu.cpu.r[20] != 0
        };
        assert!(wakes(|a| store(a, WDTCR, WDIE)), "{mode:#x}");
        let timer = wakes(|a| {
            store(a, TIMSK0, 1);
            store(a, TCCR0B, 0b111);
        });
        assert_eq!(timer, mode == 0, "{mode:#x}");
    }
}

/// Section 5.2: "When the BOD has been disabled, the wake-up time from sleep
/// mode will be approximately 60 µs". Section 5.9.2 has the sequence of BODSE
/// and BODS.
#[test]
fn waking_with_the_detector_off_in_sleep_takes_60_us() {
    let took = |bods: bool| {
        let bod = board().fuse("BODLEVEL", 0b100);
        let mut mcu = interrupted(bod, |a| {
            store(a, PCMSK0, 1 << 7);
            store(a, PCICR, 1);
            store(a, SMCR, SE | POWER_DOWN);
            a.ldi(16, BODS | BODSE).ldi(17, BODS).sei();
            if bods {
                // MCUCR is I/O address 0x35.
                a.out(0x35, 16).out(0x35, 17);
            }
            a.sleep().halt();
        });
        let pin = driver(&mut mcu, "PA7", Drive::High);
        mcu.advance_to(Time::from_ms(5)).unwrap();
        assert!(mcu.cpu.sleeping);
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 6);
        mcu.now() - at
    };
    let off = took(true);
    assert!((Time::from_us(60)..Time::from_us(63)).contains(&off), "{off:?}");
    assert!(took(false) < Time::from_us(3));
}

/// Section 5.6: Timer/Counter0 "will run during sleep" in power-save mode if it
/// is clocked asynchronously, and its overflow wakes the chip. Otherwise "the
/// contents of the registers in the asynchronous timer should be considered
/// undefined after wake-up".
#[test]
fn timer_0_wakes_the_chip_from_power_save_mode_with_a_clock_on_xtal1() {
    let sleeper = |assr: u8| {
        let mut mcu = interrupted(board(), |a| {
            if assr != 0 {
                store(a, ASSR, EXCLK);
                store(a, ASSR, assr);
            }
            for (addr, value) in [(TCNT0, 0xF0), (TCCR0A, 0), (OCR0A, 0), (TCCR0B, 1)] {
                store(a, addr, value);
            }
            // Until no write is pending.
            let wait = a.here();
            a.lds(17, ASSR).cpi(17, assr).brne(wait);
            store(a, TIFR0, 0xFF);
            store(a, TIMSK0, 1);
            store(a, SMCR, SE | POWER_SAVE);
            a.sei().sleep().cli().halt();
        });
        clock_on_xtal1(&mut mcu, 32_768);
        mcu.advance_to(Time::from_ms(10)).map(|_| mcu.cpu.r[20])
    };
    assert_eq!(sleeper(EXCLK | AS0), Ok(1));
    assert!(sleeper(0).is_err());
}

// ---- external interrupts ----

/// Section 8.3: the four senses of table 8-1, by ISC01:0 for INT0 and ISC11:0
/// for INT1. The flags are EIFR's.
#[test]
fn eicra_selects_what_sets_the_flags_in_eifr() {
    for (n, name) in [(0, "PB6"), (1, "PA3")] {
        let flags = |isc: u8| {
            let mut mcu = idle(board());
            let pin = driver(&mut mcu, name, Drive::High);
            set(&mut mcu, EICRA, isc << (2 * n));
            mcu.run(10).unwrap();
            [Drive::Low, Drive::High].map(|drive| {
                set(&mut mcu, EIFR, 0xFF);
                mcu.drive(pin, drive);
                mcu.run(10).unwrap();
                get(&mut mcu, EIFR) == 1 << n
            })
        };
        assert_eq!(flags(0b01), [true, true], "{name}");
        assert_eq!(flags(0b10), [true, false], "{name}");
        assert_eq!(flags(0b11), [false, true], "{name}");
    }
}

/// Sections 8.3.5 to 8.3.7: a change of a pin that PCMSK0 or 1 has sets PCIF0
/// or 1.
#[test]
fn a_pin_change_sets_its_groups_flag_in_pcifr() {
    for (name, mask, bit, flag) in [
        ("PA0", PCMSK0, 0, 0b01),
        ("PA7", PCMSK0, 7, 0b01),
        ("PB0", PCMSK1, 0, 0b10),
        ("PB6", PCMSK1, 6, 0b10),
    ] {
        let mut mcu = idle(board());
        let pin = driver(&mut mcu, name, Drive::High);
        set(&mut mcu, mask, 1 << bit);
        mcu.run(10).unwrap();
        set(&mut mcu, PCIFR, 0xFF);
        mcu.drive(pin, Drive::Low);
        mcu.run(10).unwrap();
        assert_eq!(get(&mut mcu, PCIFR), flag, "{name}");
    }
}

// ---- Timer/Counter0 ----

/// Put a clock of `hz` on XTAL1, PB4.
fn clock_on_xtal1(mcu: &mut Standalone, hz: u64) {
    let pb4 = mcu.pad("PB4").unwrap();
    let mut x1 = mcu.sim.component_build("X1", None).on(mcu.rails);
    oscillator::add(&mut x1, pb4, Frequency::from_hz(hz));
}

/// Table 10-5: CS02:0 divide clkT0S by 1, 8, 32, 64, 128, 256 and 1024.
#[test]
fn timer_0_divides_its_clock_as_in_table_10_5() {
    for (cs, by) in [(1, 1), (2, 8), (3, 32), (4, 64), (5, 128), (6, 256), (7, 1024)] {
        let mut mcu = interrupted(board(), |a| {
            store(a, TIMSK0, 1);
            store(a, TCNT0, 0xF0);
            store(a, TCCR0B, cs);
            a.sei();
            forever(a);
        });
        // TIMER0_OVF is vector 12.
        let cycles = step_to(&mut mcu, 22);
        assert!((16 * by - by..16 * by + 40).contains(&cycles), "CS {cs}: {cycles}");
    }
}

/// Table 10-4: the modes that WGM01:0 select. Fast PWM and phase correct PWM
/// have 0xFF as TOP, and CTC mode OCR0A. Table 10-2: with COM0A1:0 of 10 OC0A,
/// on PA2, is high for OCR0A + 1 of the 256 counts of fast PWM, section 10.7.3,
/// and for 2 OCR0A of the 510 of phase correct PWM, section 10.7.4.
#[test]
fn timer_0_makes_its_waveforms_on_pa2() {
    // The time from rise to rise, and that the pin is high, in cycles.
    let wave = |tccr0a: u8| {
        let mut mcu = idle(board());
        set(&mut mcu, DDRA, 1 << 2);
        set(&mut mcu, OCR0A, 99);
        set(&mut mcu, TCCR0A, tccr0a);
        set(&mut mcu, TCCR0B, 1);
        mcu.run(3000).unwrap();
        let history = mcu.nets().history(mcu.pad("PA2").unwrap());
        let last = history.len() - 1;
        let from = if history[last].1 == Level::High { last - 2 } else { last - 3 };
        let [rise, fall, next] = [0, 1, 2].map(|n| history[from + n].0);
        [next - rise, fall - rise].map(|time| time.as_ps() / 125_000)
    };
    assert_eq!(wave(0b1000_0011), [256, 100]);
    assert_eq!(wave(0b1000_0001), [510, 198]);
    // CTC with a toggle at each match.
    assert_eq!(wave(0b0100_0010), [200, 100]);
}

/// Sections 10.11.1, 10.11.2, 10.11.6 and 10.11.7: there is no OCR0B, and no
/// COM0B, WGM02, FOC0B, OCIE0B and OCF0B, whose bits read as zero.
#[test]
fn timer_0_has_one_compare_unit() {
    let mut mcu = idle(board());
    for (addr, bits) in [(TCCR0A, 0b1100_0011), (TCCR0B, 0b111), (TIMSK0, 0b11)] {
        set(&mut mcu, addr, 0xFF);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
    }
    let mut mcu = idle(board());
    set(&mut mcu, TCCR0B, 1);
    mcu.run(600).unwrap();
    assert_eq!(get(&mut mcu, TIFR0), 0b11);
    assert!(mcu.read(0x49, Size::Byte).is_err());
}

/// Table 7-1: TIMER0_COMPA is vector 11.
#[test]
fn a_match_of_ocr0a_takes_vector_11() {
    let mut mcu = interrupted(board(), |a| {
        store(a, OCR0A, 50);
        store(a, TIMSK0, 0b10);
        store(a, TCCR0B, 1);
        a.sei();
        forever(a);
    });
    step_to(&mut mcu, 20);
}

/// Section 10.11.5: Timer/Counter0 is clocked from XTAL1 "ONLY IF the
/// calibrated internal RC oscillator or the internal watchdog oscillator is
/// used to drive the system clock. After setting AS0, if the switching is
/// available, AS0 remains to 1, else it is forced to 0."
#[test]
fn as0_is_forced_to_0_while_the_chip_runs_from_xtal1() {
    let assr = |board: Board, is_free: bool| {
        let mut mcu = idle(board);
        if is_free {
            clock_on_xtal1(&mut mcu, 16_000);
        }
        set(&mut mcu, ASSR, EXCLK);
        set(&mut mcu, ASSR, EXCLK | AS0);
        get(&mut mcu, ASSR)
    };
    assert_eq!(assr(board(), true), EXCLK | AS0);
    assert_eq!(assr(board().fuse("CKSEL", RC_128K), true), EXCLK | AS0);
    assert_eq!(assr(crystal(), false), EXCLK);
    assert_eq!(assr(board().fuse("CKSEL", EXTERNAL).external_clock(8_000_000), false), EXCLK);
}

/// Sections 10.9 and 10.11.5: with AS0 and EXCLK the timer counts a clock on
/// XTAL1, PB4, and without EXCLK a watch crystal between PB4 and PB5. The
/// registers' writes wait for it, with their busy flags set, of which OCR0B's
/// does not exist.
#[test]
fn timer_0_counts_a_clock_or_a_crystal_on_xtal1() {
    for exclk in [EXCLK, 0] {
        let mut mcu = idle(board());
        if exclk != 0 {
            clock_on_xtal1(&mut mcu, 32_768);
        } else {
            let (input, output) = (mcu.pad("PB4").unwrap(), mcu.pad("PB5").unwrap());
            let pins = Pins { input, output, ground: mcu.rails.gnd };
            let mut y1 = mcu.sim.component_build("Y1", None);
            let crystal = Crystal::new(Frequency::from_hz(32_768));
            crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(12));
        }
        set(&mut mcu, ASSR, exclk);
        set(&mut mcu, ASSR, exclk | AS0);
        // The crystal takes "as long as one second to stabilize".
        mcu.advance_to(Time::from_ms(1_100)).unwrap();
        for (addr, busy) in [(TCNT0, 1 << 4), (OCR0A, 1 << 3), (TCCR0A, 1 << 1), (TCCR0B, 1 << 0)] {
            set(&mut mcu, addr, u8::from(addr == TCCR0B));
            assert_eq!(get(&mut mcu, ASSR), exclk | AS0 | busy, "{addr:#x}");
            // Two cycles of XTAL1 or so.
            mcu.advance_to(mcu.now() + Time::from_us(100)).unwrap();
            assert_eq!(get(&mut mcu, ASSR), exclk | AS0, "{addr:#x}");
        }
        let count = get(&mut mcu, TCNT0);
        mcu.advance_to(mcu.now() + Time::from_ms(1)).unwrap();
        let counted = get(&mut mcu, TCNT0).wrapping_sub(count);
        assert!((32..=33).contains(&counted), "{counted}");
    }
}

// ---- Timer/Counter1 ----

/// Tables 9-6 and 12-1, sections 12.8.1 and 12.11.4: each bit of TCCR1D enables
/// a pin of port B for OC1A, on the even ones, or OC1B, on the odd ones, whose
/// DDR has to be set too.
#[test]
fn each_bit_of_tccr1d_connects_its_pin() {
    let bits = [0, 2, 4, 6, 1, 3, 5, 7];
    let connected = |tccr1d: u8, ddrb: u8| {
        let mut mcu = idle(board().program("RSTDISBL"));
        for (addr, value) in [
            (DDRB, ddrb),
            (TCCR1D, tccr1d),
            // Set both on a match, which FOC1A and FOC1B force.
            (TCCR1A, 0b1111_0000),
            (TCCR1C, 0b1100_0000),
        ] {
            set(&mut mcu, addr, value);
        }
        assert_eq!(get(&mut mcu, TCCR1D), tccr1d);
        mcu.run(4).unwrap();
        (0..8)
            .filter(|bit| level(&mcu, &format!("PB{bit}")) == Level::High)
            .fold(0_u8, |pins, bit| pins | 1 << bit)
    };
    for (n, bit) in bits.into_iter().enumerate() {
        assert_eq!(connected(1 << n, 0xFF), 1 << bit, "bit {n}");
    }
    assert_eq!(connected(0xFF, 0xFF), 0xFF);
    assert_eq!(connected(0xFF, 0), 0);
    assert_eq!(connected(0, 0xFF), 0);
}

/// Section 12.8.1: "if either of the COM1A/B[1:0] bits are set and if OCnxi
/// respective bit is set in TCCR1D register", the output has the pin.
/// Otherwise it is the port's.
#[test]
fn a_pin_of_tccr1d_is_the_ports_while_com1_is_0() {
    let mut mcu = idle(board());
    for (addr, value) in [(DDRB, 0b11), (PORTB, 0b11), (TCCR1D, 0xFF)] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    assert_eq!(["PB0", "PB1"].map(|name| level(&mcu, name)), [Level::High; 2]);
    // OC1A alone, which is low until a match.
    set(&mut mcu, TCCR1A, 0b1000_0000);
    mcu.run(4).unwrap();
    assert_eq!(["PB0", "PB1"].map(|name| level(&mcu, name)), [Level::Low, Level::High]);
}

/// Table 9-3: T1 is PA5, whose falling edges CS1 of 110 counts, table 12-5.
#[test]
fn timer_1_counts_the_edges_on_pa5() {
    let mut mcu = idle(board());
    let t1 = driver(&mut mcu, "PA5", Drive::High);
    set(&mut mcu, TCCR1B, 0b110);
    mcu.run(10).unwrap();
    for _ in 0..4 {
        for drive in [Drive::Low, Drive::High] {
            mcu.drive(t1, drive);
            mcu.run(10).unwrap();
        }
    }
    assert_eq!(get(&mut mcu, TCNT1L), 4);
}

/// Table 9-3: ICP1 is PA4, whose falling edge captures Timer/Counter1. Table
/// 7-1: it takes vector 7.
#[test]
fn an_edge_on_pa4_captures_timer_1() {
    let mut mcu = interrupted(board(), |a| {
        store(a, TIMSK1, 1 << 5);
        store(a, TCCR1B, 1);
        a.sei();
        forever(a);
    });
    let icp1 = driver(&mut mcu, "PA4", Drive::High);
    mcu.run(60).unwrap();
    mcu.drive(icp1, Drive::Low);
    step_to(&mut mcu, 12);
    let low = get(&mut mcu, ICR1L);
    assert!((20..80).contains(&low), "{low}");
}

/// Section 12.11.10: TIFR1 has ICF1, OCF1B, OCF1A and TOV1 in bits 5, 2, 1 and
/// 0.
#[test]
fn timer_1_sets_its_flags_in_tifr1() {
    let mut mcu = idle(board());
    set(&mut mcu, TCCR1B, 1);
    mcu.run(66_000).unwrap();
    assert_eq!(get(&mut mcu, TIFR1), 0b111);
}

/// Sections 10.11.8 and 11.2.1: TSM keeps PSR0 and PSR1 set, which reset the
/// prescalers of Timer/Counter0 and 1.
#[test]
fn tsm_in_gtccr_halts_each_timer_by_its_bit() {
    let counts = |gtccr: u8| {
        let mut mcu = idle(board());
        set(&mut mcu, GTCCR, gtccr);
        assert_eq!(get(&mut mcu, GTCCR), gtccr);
        for control in [TCCR0B, TCCR1B] {
            set(&mut mcu, control, 0b010);
        }
        mcu.run(80).unwrap();
        [TCNT0, TCNT1L].map(|addr| get(&mut mcu, addr) != 0)
    };
    assert_eq!(counts(0), [true, true]);
    assert_eq!(counts(0b1000_0010), [false, true]);
    assert_eq!(counts(0b1000_0001), [true, false]);
    assert_eq!(counts(0b1000_0011), [false, false]);
}

// ---- SPI and USI ----

/// Table 9-3: the SPI as master sends a byte on MOSI, PA4, with SCK on PA5, and
/// its interrupt is vector 15, SPI_STC.
#[test]
fn the_spi_sends_a_byte_on_port_a() {
    let mut mcu = interrupted(board(), |a| {
        store(a, PORTA, 1 << 6);
        store(a, DDRA, 1 << 6 | 1 << 5 | 1 << 4);
        // SPIE, SPE, MSTR and a clock of clkIO/4.
        store(a, SPCR, 1 << 7 | 1 << 6 | 1 << 4);
        store(a, SPDR, 0xA5);
        a.sei();
        forever(a);
    });
    driver(&mut mcu, "PA2", Drive::Low);
    step_to(&mut mcu, 28);
    assert_eq!(shifted_out(&mcu, "PA5", "PA4"), (8, 0xA5));
}

/// The rising edges on `clock`, and the byte `data` has at the last eight.
fn shifted_out(mcu: &Standalone, clock: &str, data: &str) -> (usize, u8) {
    let nets = mcu.nets();
    let (clock, data) = (mcu.pad(clock).unwrap(), mcu.pad(data).unwrap());
    let rises = nets.history(clock).iter().filter(|&&(_, level)| level == Level::High);
    let at = |time| nets.history(data).iter().rfind(|&&(at, _)| at <= time).unwrap().1;
    rises.fold((0, 0), |(count, byte), &(rise, _)| {
        (count + 1, byte << 1 | u8::from(at(rise) == Level::High))
    })
}

/// Section 14.5.5: USIPOS of 0 has the USI on port B, with DI, DO and USCK on
/// PB0 to PB2, and 1 on port A, on PA4, PA2 and PA5.
#[test]
fn usipos_moves_the_usi_to_port_a() {
    for (usipos, ddr, clock, data) in
        [(0, (DDRB, 0b110), "PB2", "PB1"), (1, (DDRA, 0b10_0100), "PA5", "PA2")]
    {
        let mut mcu = idle(board());
        driver(&mut mcu, if usipos == 0 { "PB0" } else { "PA4" }, Drive::Low);
        for (addr, value) in [(USIPP, usipos), ddr, (USIDR, 0xA5), (USICR, 0b01 << 4)] {
            set(&mut mcu, addr, value);
        }
        assert_eq!(get(&mut mcu, USIPP), usipos);
        mcu.run(4).unwrap();
        for _ in 0..16 {
            // Three-wire mode, USITC with USICLK: software strobes USCK.
            set(&mut mcu, USICR, 0b01 << 4 | 0b10 << 2 | 0b11);
            mcu.run(4).unwrap();
        }
        assert_eq!(shifted_out(&mcu, clock, data), (8, 0xA5), "USIPOS {usipos}");
        assert_eq!(get(&mut mcu, USIDR), 0);
        // USIOIF, and USISIF, which any edge of USCK sets in this mode.
        assert_eq!(get(&mut mcu, USISR), 0b11 << 6);
    }
}

/// Table 5-1: the USI's start condition wakes the chip from power-down mode, by
/// vector 19.
#[test]
fn a_usi_start_condition_wakes_the_chip_from_power_down() {
    let (mut mcu, sda) = asleep(board(), SE | POWER_DOWN, "PB0", |a| {
        // USISIE and two-wire mode with an external clock.
        store(a, USICR, 1 << 7 | 0b10 << 4 | 0b10 << 2);
    });
    driver(&mut mcu, "PB2", Drive::High);
    mcu.drive(sda, Drive::Low);
    step_to(&mut mcu, 36);
}

// ---- pins with more than one peripheral ----

/// Table 9-5: PA2 has the SPI's MISO before the USI's DO, DO before OC0A, and
/// OC0A before PORTA2.
#[test]
fn pa2_has_miso_then_do_then_oc0a_then_the_port() {
    let mut mcu = idle(board());
    set(&mut mcu, DDRA, 1 << 2);
    set(&mut mcu, PORTA, 1 << 2);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PA2"), Level::High, "PORTA2");
    // Clear OC0A on a match, which FOC0A forces.
    set(&mut mcu, TCCR0A, 0b1000_0000);
    set(&mut mcu, TCCR0B, 1 << 7);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PA2"), Level::Low, "OC0A");
    set(&mut mcu, USIPP, 1);
    set(&mut mcu, USIDR, 0xFF);
    set(&mut mcu, USICR, 0b01 << 4);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PA2"), Level::High, "DO");
    // The SPI as slave, selected, whose MISO has the byte in SPDR.
    driver(&mut mcu, "PA6", Drive::Low);
    driver(&mut mcu, "PA5", Drive::Low);
    set(&mut mcu, SPCR, 1 << 6);
    set(&mut mcu, SPDR, 0x00);
    mcu.run(8).unwrap();
    assert_eq!(level(&mcu, "PA2"), Level::Low, "MISO");
}

/// Table 9-8: PB1 has DO before OC1BU in three-wire mode, and PB0 and PB2 are
/// the two-wire mode's SDA and SCL before OC1AU and OC1AV.
#[test]
fn the_usi_comes_before_timer_1_on_port_b() {
    let mut mcu = idle(board());
    for (addr, value) in [
        (DDRB, 0b111),
        (TCCR1D, 0b0001_0011),
        // Clear both on a match, which FOC1A and FOC1B force.
        (TCCR1A, 0b1010_0000),
        (TCCR1C, 0b1100_0000),
        (USIDR, 0xFF),
        (USICR, 0b01 << 4),
    ] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB1"), Level::High, "DO");
    // Set both, and two-wire mode with a 0 to send.
    for name in ["PB0", "PB2"] {
        driver(&mut mcu, name, Drive::PullUp);
    }
    for (addr, value) in [
        (TCCR1A, 0b1111_0000),
        (TCCR1C, 0b1100_0000),
        (PORTB, 0b111),
        (USIDR, 0),
        (USICR, 0b10 << 4),
    ] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    assert_eq!(["PB0", "PB1"].map(|n| level(&mcu, n)), [Level::Low, Level::High]);
}

/// Table 9-4: with the USI's two-wire mode on PA4 and PA5 and the SPI as master
/// the levels are the SPI's, PVOV, while the USI has the pins outputs, DDOV,
/// for as long as it pulls them low.
#[test]
fn the_spi_has_the_levels_of_the_usis_two_wire_pins() {
    let mut mcu = idle(board());
    driver(&mut mcu, "PA2", Drive::Low);
    for (addr, value) in [
        (PORTA, 1 << 6 | 1 << 5 | 1 << 4),
        (DDRA, 1 << 6 | 1 << 5 | 1 << 4),
        (USIPP, 1),
        (USICR, 0b10 << 4),
        (USIDR, 0),
    ] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PA4"), Level::Low, "SDA");
    // SPE and MSTR, and a byte of ones, whose first MOSI has at once.
    set(&mut mcu, SPCR, 1 << 6 | 1 << 4 | 0b11);
    set(&mut mcu, SPDR, 0xFF);
    mcu.run(8).unwrap();
    assert_eq!(level(&mcu, "PA4"), Level::High, "MOSI");
    set(&mut mcu, USIDR, 0xFF);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PA4"), Level::Floating);
}

// ---- EEPROM, watchdog, resets ----

/// Section 3.5.1: EEAR has nine bits. A byte written to the last address of the
/// EEPROM's 512 reads back. Table 3-2: erase and write take 3.4 ms. EE_RDY is
/// vector 17.
#[test]
fn the_eeprom_keeps_a_byte_at_its_last_address() {
    let mut mcu = interrupted(board(), |a| {
        store(a, EEARH, 0xFF);
        a.lds(22, EEARH);
        store(a, EEARL, 0xFF);
        store(a, EEDR, 0x5A);
        store(a, EECR, 0);
        // EERIE along with EEMPE, and then EEPE: EECR is I/O address 0x1F.
        a.ldi(17, 1 << 3 | 1 << 2).out(0x1F, 17).sbi(0x1F, 1).sei();
        let wait = a.here();
        a.cpi(20, 0).brbc(1, wait + 3).rjmp(wait).cbi(0x1F, 3);
        a.sbi(0x1F, 0).lds(21, EEDR).halt();
    });
    // The interrupt comes again and again until the program disables it.
    let started = mcu.now();
    while mcu.cpu.r[21] == 0 {
        mcu.step().unwrap();
        assert!(mcu.now() - started < Time::from_ms(5));
    }
    assert_eq!((mcu.cpu.r[21], mcu.cpu.r[22]), (0x5A, 1));
    assert!(mcu.now() - started > Time::from_us(3_400));
}

/// Write `value` to WDTCR after WDCE and WDE, section 6.3.1.
fn wdtcr_change(a: &mut Asm, value: u8) {
    a.ldi(16, WDCE | WDE).ldi(17, value).sts(WDTCR, 16).sts(WDTCR, 17);
}

/// Table 6-2: WDP3:0 select 2K cycles of the 128 kHz oscillator, 16 ms, up to
/// 1024K, 8 s. Table 7-1: the interrupt takes vector 6.
#[test]
fn the_watchdog_times_out_after_16_ms_to_8_s() {
    for wdp in 0..=9 {
        let mut mcu = interrupted(board().fuse("CKSEL", RC_128K), |a| {
            wdtcr_change(a, WDIE | (wdp & 8) << 2 | wdp & 7);
            a.sei();
            forever(a);
        });
        let started = mcu.now();
        while mcu.cpu.pc != 10 {
            mcu.step().unwrap();
        }
        let took = mcu.now() - started;
        let expected = Time::from_ms(16 << wdp);
        // And some cycles of 7.8 µs each to the interrupt's vector.
        assert!((expected..expected + Time::from_ms(1)).contains(&took), "WDP {wdp}: {took:?}");
    }
}

/// Section 6.3.1: without WDTON, WDE starts the watchdog, which resets the
/// chip, and section 6.1.7 has WDRF, bit 3 of MCUSR, tell.
#[test]
fn the_watchdog_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(18, MCUSR);
        store(a, WDTCR, WDE);
        forever(a);
    });
    // It times out again and again, as WDRF sets WDE.
    mcu.advance_to(Time::from_ms(100)).unwrap();
    assert_eq!(mcu.cpu.r[18], 0b1001);
}

/// Table 21-4: WDTON programmed keeps WDE set, and WDIE clear.
#[test]
fn wdton_keeps_the_watchdog_on() {
    let mut mcu = build_for(board().program("WDTON"), |a| {
        wdtcr_change(a, 0);
        a.lds(20, WDTCR);
        forever(a);
    });
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], WDE);
}

/// Section 6.1.4: a low level on RESET, PB7, resets the chip, longer than tRST
/// of table 22-3.
#[test]
fn a_low_level_on_pb7_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PB7", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 6.1.7: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Table 22-5: BODLEVEL 110 has the detector reset the chip below 1.8 V, 101
/// below 2.7 V and 100 below 4.3 V. 111 disables it.
#[test]
fn bodlevel_selects_the_level_of_the_brown_out_detector() {
    let resets = |bodlevel, volts| {
        let mut mcu = idle(board().params(Param::Typical).fuse("BODLEVEL", bodlevel));
        for kind in [FindingKind::SupplyRange, FindingKind::SpeedGrade, FindingKind::UnknownInput] {
            mcu.sim.allow(kind);
        }
        mcu.volts_set(5.0);
        mcu.advance_to(Time::from_ms(1)).unwrap();
        mcu.volts_set(volts);
        mcu.advance_to(Time::from_ms(2)).unwrap();
        mcu.chip.held_in_reset()
    };
    for (bodlevel, level) in [(0b110, 1.8), (0b101, 2.7), (0b100, 4.3)] {
        assert!(resets(bodlevel, level - 0.05), "{bodlevel:03b}");
        assert!(!resets(bodlevel, level + 0.05), "{bodlevel:03b}");
        assert!(!resets(0b111, level - 0.05), "{level} V, disabled");
    }
}

/// Section 5.9.3: the bits of PRR stop the clocks of their peripherals, whose
/// "I/O registers can not be read or written" (section 5.7).
#[test]
fn prr_shuts_each_peripheral_down() {
    let registers = [(5, LINCR), (4, SPCR), (3, TCNT1L), (2, TCNT0), (1, USISR), (0, ADCSRA)];
    for (bit, _) in registers {
        for (other, addr) in registers {
            let mut mcu = build_for(board(), |a| {
                store(a, PRR, 1 << bit);
                a.lds(20, addr).halt();
            });
            assert_eq!(mcu.run(100).is_err(), bit == other, "PRR bit {bit}, {addr:#x}");
        }
    }
}

// ---- self-programming ----

/// `program` run on a chip whose SELFPRGEN is programmed.
fn programmed(program: impl FnOnce(&mut Asm)) -> Result<Standalone, Fault> {
    let mut mcu = build_for(board().program("SELFPRGEN").calibration(0x55), |a| {
        program(a);
        a.halt();
    });
    mcu.run(1_000_000).map(|_| mcu)
}

/// SPM with `bits` and SPMEN in SPMCSR, `z` in Z and `word` in r1:r0.
fn spm(a: &mut Asm, bits: u8, z: u16, word: u16) {
    let [low, high] = word.to_le_bytes();
    a.ldi(30, z as u8).ldi(31, (z >> 8) as u8).ldi(24, low).ldi(25, high).movw(0, 24);
    // SPMCSR is I/O address 0x37.
    a.ldi(16, bits | 1).out(SPMCSR - 0x20, 16).word(0x95E8);
}

/// SPMCSR's PGERS, PGWRT and SIGRD, section 20.2.1.
const PGERS: u8 = 1 << 1;
const PGWRT: u8 = 1 << 2;
const SIGRD: u8 = 1 << 5;

/// Section 20.1 and table 21-7: SPM erases and writes a page of 64 words.
#[test]
fn spm_erases_and_writes_a_page_of_64_words() {
    let mcu = programmed(|a| {
        // A word in each of three pages, of which the second is then erased.
        for page in [0x2000, 0x2080, 0x2100] {
            spm(a, 0, page, 0);
            spm(a, PGWRT, page, 0);
        }
        spm(a, PGERS, 0x2080, 0);
        // The last word of a page.
        spm(a, 0, 0x217E + 0x80, 0x1234);
        spm(a, PGWRT, 0x2180, 0);
    });
    let mcu = mcu.unwrap();
    let words = |at: u32| mcu.mem.flash_word(at / 2).unwrap();
    assert_eq!([0x2000, 0x2080, 0x2100].map(words), [0, 0xFFFF, 0]);
    assert_eq!(words(0x21FE), 0x1234);
}

/// Table 20-1: the signature row, which LPM reads after SIGRD, has the
/// calibration of the 8 MHz oscillator at 1, and the temperature sensor's at 3
/// and 5, for which no value is known. "All other addresses are reserved."
#[test]
fn the_signature_row_has_the_calibration_of_the_rc_oscillator() {
    let read = |at: u8| {
        let mcu = programmed(|a| {
            a.ldi(30, at).ldi(31, 0).ldi(16, SIGRD | 1).out(SPMCSR - 0x20, 16).word(0x9004);
        });
        mcu.map(|mut mcu| (mcu.cpu.r[0], get(&mut mcu, OSCCAL)))
    };
    assert_eq!(read(1), Ok((0x55, 0x55)));
    let what = "a read of the calibration data of the temperature sensor";
    for at in [3, 5] {
        assert_eq!(read(at), Err(in_attiny167(ComponentFault::Unmodelled { what })));
    }
    for at in [6, 7, 0x0E] {
        let Err(Fault::Component { fault, .. }) = read(at) else { panic!("{at:#x}") };
        assert!(matches!(fault, ComponentFault::Undefined { .. }), "{at:#x}: {fault:?}");
    }
}

// ---- the dynamic clock switch ----

const CLKCSR: u16 = 0x62;
const CLKSELR: u16 = 0x63;
const CLKCCE: u8 = 1 << 7;
const CLKRDY: u8 = 1 << 4;

// The commands of table 4-11.
const DISABLE: u8 = 1;
const ENABLE: u8 = 2;
const REQUEST: u8 = 3;
const SWITCH: u8 = 4;
const RECOVER: u8 = 5;

fn undefined(what: &'static str) -> Fault {
    in_attiny167(in_peripheral("SYSTEM", PeripheralFault::Undefined { what }))
}

/// CLKSELR for the RC oscillator and the watchdog oscillator (table 4-1), with
/// a CSUT that is not reserved.
const BY_RC: u8 = 0b10 << 4 | 0b0010;
const BY_WATCHDOG: u8 = 0b10 << 4 | 0b0011;

/// Command the clock switch, as section 4.5.3 has it.
fn command(mcu: &mut Standalone, command: u8) -> Result<(), Fault> {
    write(mcu, CLKCSR, CLKCCE)?;
    write(mcu, CLKCSR, command)
}

/// Run for so long, and return CLKCSR.
fn clkcsr_after(mcu: &mut Standalone, time: Time) -> u8 {
    let end = mcu.now() + time;
    mcu.advance_to(end).unwrap();
    get(mcu, CLKCSR)
}

/// A chip that runs from the RC oscillator with the watchdog oscillator on too,
/// and named by CLKSELR.
fn both_oscillators() -> Standalone {
    let mut mcu = idle(board());
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    command(&mut mcu, ENABLE).unwrap();
    assert_eq!(clkcsr_after(&mut mcu, Time::from_us(50)), CLKRDY | ENABLE);
    mcu
}

/// Section 4.3.2.1: CLKSELR starts as CKSEL, SUT and the inverted CKOUT.
#[test]
fn clkselr_starts_as_the_fuses() {
    let read = |board: Board| {
        let mut mcu = idle(board);
        (get(&mut mcu, CLKSELR), get(&mut mcu, CLKCSR))
    };
    assert_eq!(read(board()), (BY_RC, 0));
    assert_eq!(read(board().fuse("CKSEL", 0b0011).fuse("SUT", 0b01)), (0b01_0011, 0));
    let mut mcu = idle(board());
    set(&mut mcu, CLKSELR, 0xFF);
    assert_eq!(get(&mut mcu, CLKSELR), 0x7F, "section 4.5.4: bit 7 is reserved");
}

/// Section 4.5.3: a command takes effect within 4 cycles of a write that sets
/// CLKCCE alone, and with CLKCCE clear.
#[test]
fn a_command_needs_clkcce() {
    let mut mcu = idle(board());
    let recovered = |mcu: &mut Standalone| {
        let clkselr = get(mcu, CLKSELR);
        set(mcu, CLKSELR, BY_WATCHDOG);
        clkselr == BY_RC
    };
    recovered(&mut mcu);
    set(&mut mcu, CLKCSR, RECOVER);
    assert!(!recovered(&mut mcu), "without CLKCCE");
    set(&mut mcu, CLKCSR, CLKCCE | RECOVER);
    set(&mut mcu, CLKCSR, RECOVER);
    assert!(!recovered(&mut mcu), "with CLKCCE not alone");
    set(&mut mcu, CLKCSR, CLKCCE);
    set(&mut mcu, CLKCSR, CLKCCE | RECOVER);
    assert!(!recovered(&mut mcu), "with CLKCCE set");
    command(&mut mcu, RECOVER).unwrap();
    assert!(recovered(&mut mcu));
    assert_eq!(get(&mut mcu, CLKCSR), RECOVER);
    set(&mut mcu, CLKCSR, RECOVER);
    assert!(!recovered(&mut mcu), "a second command");

    for (nops, is_late) in [(2, false), (3, true)] {
        // STS writes in its second cycle.
        let mut mcu = build_for(board(), |a| {
            a.ldi(16, BY_WATCHDOG).sts(CLKSELR, 16).ldi(16, CLKCCE).ldi(17, RECOVER);
            a.sts(CLKCSR, 16);
            for _ in 0..nops {
                a.nop();
            }
            a.sts(CLKCSR, 17).halt();
        });
        mcu.run(100).unwrap();
        assert_eq!(get(&mut mcu, CLKSELR), if is_late { BY_WATCHDOG } else { BY_RC }, "{nops}");
    }
    let mut mcu = idle(board());
    set(&mut mcu, CLKCSR, CLKCCE);
    let start = mcu.cycles();
    let mut last = 0;
    while mcu.cycles() < start + 10 {
        if get(&mut mcu, CLKCSR) & CLKCCE != 0 {
            last = mcu.cycles() - start;
            // "Rewriting the CLKCCE bit [does not] extend the time-out period."
            set(&mut mcu, CLKCSR, CLKCCE);
        }
        mcu.step().unwrap();
    }
    assert!((2..4).contains(&last), "{last}");
}

/// Section 4.3.7: enable a source, wait for CLKRDY, switch to it, recover the
/// source to see that it did, and disable the other. Section 4.3.5 has the
/// count last as long as CSUT selects: 6 cycles in tables 4-4 and 4-5.
#[test]
fn the_clock_switch_changes_between_the_oscillators_on_the_chip() {
    let mut mcu = idle(board());
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    command(&mut mcu, ENABLE).unwrap();
    // 6 cycles of 128 kHz are 46.875 µs.
    assert_eq!(clkcsr_after(&mut mcu, Time::from_us(46)), ENABLE);
    assert_eq!(clkcsr_after(&mut mcu, Time::from_us(1)), CLKRDY | ENABLE);
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    command(&mut mcu, SWITCH).unwrap();
    clkcsr_after(&mut mcu, Time::from_us(100));
    assert_eq!(mcu.chip.clock().hz(), 128_000);
    // Section 4.3.6: CSUT and COUT stay as they are.
    set(&mut mcu, CLKSELR, 0b0101_0000);
    command(&mut mcu, RECOVER).unwrap();
    assert_eq!(get(&mut mcu, CLKSELR), 0b0101_0011);

    // The RC oscillator is still on. Once it is disabled it has to be enabled.
    set(&mut mcu, CLKSELR, BY_RC);
    command(&mut mcu, SWITCH).unwrap();
    clkcsr_after(&mut mcu, Time::from_us(100));
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    command(&mut mcu, DISABLE).unwrap();
    let what = "a switch to a clock source that does not run (CLKCSR, CLKSELR)";
    assert_eq!(command(&mut mcu, SWITCH), Err(undefined(what)));
}

/// Section 4.3.7: "First, the user (code) must make sure that the new clock
/// source is operating."
#[test]
fn a_switch_to_a_source_that_has_not_started_faults() {
    let what = "a switch to a clock source that does not run (CLKCSR, CLKSELR)";
    let mut mcu = idle(board());
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    command(&mut mcu, ENABLE).unwrap();
    assert_eq!(command(&mut mcu, SWITCH), Err(undefined(what)));

    // To enable it again does not stop it.
    let mut mcu = both_oscillators();
    command(&mut mcu, ENABLE).unwrap();
    command(&mut mcu, SWITCH).unwrap();

    // One disabled during the count never gets ready.
    let mut mcu = idle(board());
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    command(&mut mcu, ENABLE).unwrap();
    command(&mut mcu, DISABLE).unwrap();
    assert_eq!(clkcsr_after(&mut mcu, Time::from_ms(1)), DISABLE);
}

/// Section 4.2: "When the CPU wakes up from Power-down", the source starts up
/// again. The RC oscillator does so in 6 cycles of 8 MHz.
#[test]
fn a_source_starts_again_after_power_down() {
    let what = "a switch to a clock source that does not run (CLKCSR, CLKSELR)";
    for (nops, result) in [(100, Err(undefined(what))), (400, Ok(()))] {
        let mut mcu = build_for(board(), |a| {
            a.rjmp(HANDLER);
            while a.here() < HANDLER {
                a.reti();
            }
            store(a, CLKSELR, BY_WATCHDOG);
            store(a, CLKCSR, CLKCCE);
            store(a, CLKCSR, ENABLE);
            (0..500).for_each(|_| _ = a.nop());
            // INT0 at a low level, and power-down mode.
            store(a, EIMSK, 1);
            store(a, SMCR, 0b101);
            // sei, sleep
            a.word(0x9478).word(0x9588);
            (0..nops).for_each(|_| _ = a.nop());
            store(a, CLKCSR, CLKCCE);
            store(a, CLKCSR, SWITCH);
            a.halt();
        });
        let int0 = driver(&mut mcu, "PB6", Drive::High);
        mcu.advance_to(Time::from_ms(1)).unwrap();
        mcu.drive(int0, Drive::Low);
        let end = mcu.now() + Time::from_us(5);
        let ran = mcu.advance_to(end).and_then(|_| {
            mcu.drive(int0, Drive::High);
            mcu.advance_to(Time::from_ms(3))
        });
        assert_eq!(ran.map(|_| ()), result, "{nops}");
    }
}

/// Table 4-7: CSEL0 and CSUT 1 and 11 count 16K cycles of the crystal.
#[test]
fn a_request_counts_the_cycles_of_the_crystal() {
    let mut mcu = idle(crystal().fuse("SUT", 0b11));
    command(&mut mcu, REQUEST).unwrap();
    assert_eq!(clkcsr_after(&mut mcu, Time::from_us(2_047)), REQUEST);
    assert_eq!(clkcsr_after(&mut mcu, Time::from_us(2)), CLKRDY | REQUEST);
}

/// Section 4.3.3: "If the clock source indicated is currently the one that is
/// used to drive the system clock, the command is not executed."
#[test]
fn the_system_clock_is_not_disabled() {
    let mut mcu = idle(board());
    command(&mut mcu, DISABLE).unwrap();
    command(&mut mcu, REQUEST).unwrap();
    assert_eq!(clkcsr_after(&mut mcu, Time::from_us(1)), CLKRDY | REQUEST);
}

/// Section 4.3.5: a request clears CLKRDY and counts again. Section 4.5.3 has
/// it stay clear for a source without a clock.
#[test]
fn a_request_counts_the_cycles_of_a_source_that_is_on() {
    let mut mcu = both_oscillators();
    command(&mut mcu, REQUEST).unwrap();
    assert_eq!(get(&mut mcu, CLKCSR), REQUEST);
    assert_eq!(clkcsr_after(&mut mcu, Time::from_us(47)), CLKRDY | REQUEST);
    command(&mut mcu, DISABLE).unwrap();
    assert_eq!(get(&mut mcu, CLKCSR), CLKRDY | DISABLE, "until the next count");
    command(&mut mcu, REQUEST).unwrap();
    assert_eq!(clkcsr_after(&mut mcu, Time::from_ms(1)), REQUEST);
}

/// Section 4.3.5: "the CKSEL and CSUT fields should not be changed while the
/// operation is running".
#[test]
fn a_change_of_clkselr_during_a_count_faults() {
    let mut mcu = idle(board());
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    command(&mut mcu, ENABLE).unwrap();
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    let what = "a change of CLKSELR while the cycles of a clock source are counted";
    assert_eq!(write(&mut mcu, CLKSELR, BY_RC), Err(undefined(what)));
}

/// DS80000850A section 2.2.2: the command to disable a source "remains running
/// after disabling the targeted clock source", until 0x80 is written to CLKCSR.
#[test]
fn a_source_that_clkselr_names_after_a_disable_command_is_disabled_too() {
    for has_workaround in [false, true] {
        let mut mcu = both_oscillators();
        set(&mut mcu, CLKSELR, BY_RC);
        command(&mut mcu, DISABLE).unwrap();
        if has_workaround {
            set(&mut mcu, CLKCSR, CLKCCE);
            assert_eq!(get(&mut mcu, CLKCSR) & 0b1111, 0);
        }
        set(&mut mcu, CLKSELR, BY_WATCHDOG);
        assert_eq!(command(&mut mcu, SWITCH).is_ok(), has_workaround);
    }
}

/// Section 4.3.2.1: a reset copies the fuses into CLKSELR.
#[test]
fn a_reset_takes_the_clock_back_to_the_fuses() {
    let mut mcu = both_oscillators();
    let reset = driver(&mut mcu, "PB7", Drive::High);
    command(&mut mcu, SWITCH).unwrap();
    clkcsr_after(&mut mcu, Time::from_us(100));
    assert_eq!(mcu.chip.clock().hz(), 128_000);
    mcu.drive(reset, Drive::Low);
    clkcsr_after(&mut mcu, Time::from_us(100));
    mcu.drive(reset, Drive::High);
    clkcsr_after(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    assert_eq!((get(&mut mcu, CLKSELR), get(&mut mcu, CLKCSR)), (BY_RC, 0));
}

/// The model has no change to or from the sources on XTAL1, and not what
/// commands 6 and 7 do. Tables 4-1, 4-4 and 4-5 reserve CSEL 0001 and CSUT 11.
#[test]
fn what_the_clock_switch_leaves_open_faults() {
    let result = |board: Board, clkselr: u8, value: u8| {
        let mut mcu = idle(board);
        write(&mut mcu, CLKSELR, clkselr).and_then(|()| command(&mut mcu, value))
    };
    let open = |what| Err(undefined(what));
    let unmodelled =
        |what| Err(in_attiny167(in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what })));
    let reserved = "a reserved clock source or start-up time (CLKSELR CSEL, CSUT)";
    for clkselr in [0b0001, 0b11_0010, 0b11_0011] {
        assert_eq!(result(board(), clkselr, ENABLE), open(reserved), "{clkselr:#b}");
    }
    let external = "a change of the clock source to or from one on XTAL1 (CLKCSR, CLKSELR CSEL)";
    for csel in [0b0000, 0b0100, 0b1000, 0b1111] {
        for value in [ENABLE, REQUEST, SWITCH] {
            assert_eq!(result(board(), csel, value), unmodelled(external), "{csel:#b} {value}");
        }
    }
    let clocked = || board().external_clock(8_000_000).fuse("CKSEL", 0);
    assert_eq!(result(clocked(), BY_RC, SWITCH), unmodelled(external));
    assert_eq!(result(clocked(), BY_RC, ENABLE), Ok(()));
    // DS80000850A section 2.2.1.
    let gain = "a change of the crystal oscillator's gain while it runs (CLKSELR CSEL)";
    let fused = get(&mut idle(crystal()), CLKSELR);
    assert_eq!(result(crystal(), fused ^ 0b0010, 0), unmodelled(gain));
    assert_eq!(result(crystal(), fused ^ 0b1_0000, RECOVER), Ok(()));
    let reload = "the watchdog's automatic reload mode (CLKCSR CLKC)";
    assert_eq!(result(board(), BY_RC, 6), unmodelled(reload));
    let output = "the clock output (CLKCSR CLKC, CLKSELR COUT)";
    assert_eq!(result(board(), 1 << 6 | BY_RC, 7), unmodelled(output));
    // Table 4-11: the clock output off, and no command.
    for value in [7, 0, 8, 15] {
        assert_eq!(result(board(), BY_RC, value), Ok(()));
    }
}

// ---- what is not modelled ----

/// What has no model faults, naming the register: debugWIRE.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, name) in [(0x51, "DWDR"), (0x49, "a reserved I/O register")] {
        let Err(Fault::Component { fault: ComponentFault::Unmodelled { what }, .. }) =
            mcu.read(address, Size::Byte)
        else {
            panic!("{name} did not fault")
        };
        assert!(what.contains(name), "{address:#x}: {what}");
    }
}
