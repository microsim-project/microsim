//! The ATtiny1634 at its pins, from doc8303H. The ADC and the comparator are in
//! `adc/tests/attiny1634.rs`.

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
use crate::{adc, clkcr, exint, timer8, timer16, usart, usi, wdt};

// The registers' addresses in data memory, chapter 27.
const DDRC: u16 = 0x28;
const PORTC: u16 = 0x29;
const PUEC: u16 = 0x2A;
const PINB: u16 = 0x2B;
const DDRB: u16 = 0x2C;
const PORTB: u16 = 0x2D;
const PUEB: u16 = 0x2E;
const DDRA: u16 = 0x30;
const PORTA: u16 = 0x31;
const PUEA: u16 = 0x32;
const PORTCR: u16 = 0x33;
const OCR0A: u16 = 0x38;
const TCNT0: u16 = 0x39;
const TCCR0B: u16 = 0x3A;
const TCCR0A: u16 = 0x3B;
const EECR: u16 = 0x3C;
const EEDR: u16 = 0x3D;
const EEARL: u16 = 0x3E;
const UCSR0C: u16 = 0x44;
const UCSR0B: u16 = 0x45;
const UCSR0A: u16 = 0x46;
const PCMSK0: u16 = 0x47;
const PCMSK1: u16 = 0x48;
const PCMSK2: u16 = 0x49;
const USICR: u16 = 0x4A;
const USISR: u16 = 0x4B;
const USIDR: u16 = 0x4C;
const CCP: u16 = 0x4F;
const WDTCSR: u16 = 0x50;
const CLKSR: u16 = 0x52;
const CLKPR: u16 = 0x53;
const PRR: u16 = 0x54;
const MCUSR: u16 = 0x55;
const MCUCR: u16 = 0x56;
const SPMCSR: u16 = 0x57;
const TIFR: u16 = 0x59;
const TIMSK: u16 = 0x5A;
const GIFR: u16 = 0x5B;
const GIMSK: u16 = 0x5C;
const SPL: u16 = 0x5D;
const SPH: u16 = 0x5E;
const OSCCAL0: u16 = 0x63;
const GTCCR: u16 = 0x67;
const ICR1L: u16 = 0x68;
const OCR1BL: u16 = 0x6A;
const OCR1AL: u16 = 0x6C;
const TCNT1L: u16 = 0x6E;
const TCCR1B: u16 = 0x71;
const UCSR1B: u16 = 0x78;
const UCSR1A: u16 = 0x79;
const TWSCRA: u16 = 0x7F;

/// The signature of table 4-1.
const SIGNATURE: u8 = 0xD8;

/// SE of MCUCR, and SM1:0 of each mode, section 7.4.1 and table 7-2.
const SE: u8 = 1 << 4;
const ADC_NOISE_REDUCTION: u8 = 0b01 << 5;
const POWER_DOWN: u8 = 0b10 << 5;
const STANDBY: u8 = 0b11 << 5;

/// INT0 and the pin change interrupts' bits of GIMSK and GIFR, sections 9.3.2
/// and 9.3.3.
const INT0: u8 = 1 << 6;
const PCIE2: u8 = 1 << 5;
const PCIE1: u8 = 1 << 4;
const PCIE0: u8 = 1 << 3;

/// CKSEL of the clock sources, table 6-3.
const RC: u8 = 0b0010;
const ULP: u8 = 0b0100;

// CLKSR's, section 6.5.1.
const OSCRDY: u8 = 1 << 7;
const CSTR: u8 = 1 << 6;

// WDTCSR's, section 8.5.2.
const WDIE: u8 = 1 << 6;
const WDE: u8 = 1 << 3;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 60;

/// An ATtiny1634 as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator. That and the ultra low power oscillator run at their nominal
/// frequencies.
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

/// The fault a run stops with where U1, the ATtiny1634 under test, faults with
/// `fault`.
fn in_attiny1634(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// The fault of its peripheral `peripheral` for `what`, which the datasheet
/// does not define.
fn undefined(peripheral: &str, what: &'static str) -> Fault {
    in_attiny1634(in_peripheral(peripheral, PeripheralFault::Undefined { what }))
}

/// That of the peripheral for `what`, which has no model.
fn unmodelled(peripheral: &str, what: &'static str) -> Fault {
    in_attiny1634(in_peripheral(peripheral, PeripheralFault::Unmodelled { what }))
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

/// The same behind the signature in CCP.
fn protected(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(17, value).ldi(16, SIGNATURE).sts(CCP, 16).sts(addr, 17);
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

/// The same behind the signature in CCP.
fn unlock_set(mcu: &mut Standalone, addr: u16, value: u8) -> Result<(), Fault> {
    set(mcu, CCP, SIGNATURE);
    write(mcu, addr, value)
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

/// A chip on `board` with a vector table, table 9-1: two words for each of the
/// 28 vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2).nop();
        while a.here() < 56 {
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

/// A wire between two pins.
fn wire(mcu: &mut Standalone, pins: [&str; 2]) {
    let ends = pins.map(|pin| mcu.pad(pin).unwrap());
    let resistance = Resistance::from_ohms(100);
    let mut wire = mcu.sim.component_build("R1", None);
    wire.element_add(Element::Resistor { ends, resistance });
}

fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

fn kinds(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

fn pin(port: char, bit: u8) -> Pin {
    Pin { port, bit }
}

/// Chapter 29 has the parts, and tables 5-1 to 5-3 the memories.
#[test]
fn every_part_of_the_attiny1634_is_built_from_its_description() {
    let chip = description().unwrap();
    assert_eq!(chip.parts.len(), 5);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 28 has JMP and CALL, but no multiply instructions.
#[test]
fn the_attiny1634_has_jmp_and_call_but_no_multiply_instructions() {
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
    assert!(!device().multiply);
    let mut mcu = build_for(board(), |a| {
        // MUL r0, r0.
        a.word(0x9C00);
    });
    let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: 0x9C00 };
    assert_eq!(mcu.run(10), Err(in_attiny1634(fault)));
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 10-3, 10-7 and 10-10 the pins. Table 19-4 has the ADC's channels.
#[test]
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn the_models_have_the_attiny1634s_vectors_and_pins() {
    let pa = |bit| pin('A', bit);
    let pb = |bit| pin('B', bit);
    let pc = |bit| pin('C', bit);
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(2), Some(3), Some(4), None] };
                expected.int[0] = Some(1);
                assert_eq!(*vectors, expected);
                assert_eq!(int[..2], [Some(pc(2)), None]);
                let port_a = (0..8).map(|bit| (bit, pa(bit as u8)));
                let port_b = (0..4).map(|bit| (8 + bit, pb(bit as u8)));
                // PCMSK2 has PCINT12 in bit 0, section 9.3.4.
                let port_c = (0..6).map(|bit| (16 + bit, pc(bit as u8)));
                assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b).chain(port_c)));
                // Note 4 of table 7-1.
                assert_eq!((synchronous & 1, *general), (1, true));
            }
            Model::Timer8 { vectors, t, outputs, tosc, .. } => {
                assert_eq!(*vectors, timer8::Vectors { compa: 10, compb: Some(11), ovf: 12 });
                assert_eq!((*t, *outputs), (Some(pa(4)), [Some(pc(0)), Some(pa(5))]));
                assert_eq!(*tosc, None);
            }
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                let expected =
                    timer16::Vectors { capt: 6, compa: 7, compb: 8, compc: None, ovf: 9 };
                assert_eq!(*vectors, expected);
                assert_eq!((*channels, *icp, *t), (2, pc(1), Some(pa(3))));
                assert_eq!(*outputs, [Some(pb(3)), Some(pa(6)), None]);
            }
            Model::Usart { vectors, start, txd, rxd, alternative, xck, flow, .. } => {
                let (first, expected) = match &planned.name[..] {
                    "USART0" => (15, [pb(0), pa(7), pc(0)]),
                    "USART1" => (19, [pb(2), pb(1), pc(1)]),
                    other => panic!("{other}"),
                };
                let expected_vectors =
                    usart::Vectors { rx: first + 1, udre: first + 2, tx: first + 3 };
                assert_eq!((*vectors, *start), (expected_vectors, Some(first)));
                assert_eq!([*txd, *rxd, *xck], expected);
                assert!(alternative.is_none() && flow.is_none());
            }
            Model::Usi { vectors, pins, .. } => {
                assert_eq!((vectors.start, vectors.overflow), (23, 24));
                let expected = usi::Pins { data_in: pb(1), data_out: pb(2), usck: pc(1) };
                assert_eq!(*pins, [expected]);
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (26, 256, 0xFF));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (5, wdt::Kind::Protected));
            }
            Model::Adc { vector, kind, inputs, comparator, second, ain, aref, .. } => {
                assert_eq!((*vector, *comparator, *second), (14, 13, None));
                assert_eq!(*kind, adc::Kind::Attiny1634);
                let channels = (3..8).map(pa).chain((0..4).map(pb)).chain((0..3).map(pc));
                let channels = channels.map(|pin| Some(SignalPin::Port(pin)));
                assert_eq!(*inputs, Vec::from_iter(channels));
                assert_eq!((ain, *aref), (&vec![pa(1), pa(2)], Some(pa(0))));
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (16, 0x2000));
                assert_eq!(flash.erase_pages, 4);
                assert_eq!(flash.sections, Sections::One { has_rsig: true });
            }
            Model::System { clkcr, clock_switch, .. } => {
                assert_eq!((*clkcr, *clock_switch), (Some(clkcr::Kind::Clksr), false));
            }
            Model::TwiSlave { vector, scl, sda, .. } => {
                assert_eq!((*vector, *scl, *sda), (25, pc(1), pb(1)));
            }
            Model::Gpior { .. } | Model::Ccp | Model::Portcr { .. } | Model::Gtccr { .. } => {}
            other => panic!("{other:?}"),
        }
    }
    let mut expected = Vec::from([
        "EXINT", "EEPROM", "ADC", "TC0", "TC1", "USART0", "USART1", "USI", "WDT", "SYSTEM",
        "GPIOR", "CCP", "PORTCR", "SPM", "GTCCR", "TWI",
    ]);
    names.sort_unstable();
    expected.sort_unstable();
    assert_eq!(names, expected);
}

/// Table 10-10: RESET is PC3, and XTAL1 and XTAL2 are PC5 and PC4.
#[test]
fn reset_and_the_crystal_are_on_port_c() {
    let pc = |bit| SignalPin::Port(pin('C', bit));
    assert_eq!(device().reset_pin, Some(pc(3)));
    assert_eq!((device().xtal1, device().xtal2), (pc(5), Some(pc(4))));
}

/// Section 6.2.5: "The default setting gives a 1MHz system clock", with the
/// internal 8 MHz oscillator divided by 8.
#[test]
fn a_shipped_attiny1634_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6-3: CKSEL selects the clock source. The values without one are
/// reserved.
#[test]
fn cksel_selects_the_clocks_of_table_6_3() {
    let clock = |cksel| board().fuse("CKSEL", cksel).external_clock(12_000_000).starts_at();
    assert_eq!(clock(0b0000), Ok(12_000_000));
    assert_eq!(clock(RC), Ok(8_000_000));
    assert_eq!(clock(ULP), Ok(32_000));
    for cksel in [0b0001, 0b0011, 0b0101, 0b0110, 0b0111] {
        let error = clock(cksel).unwrap_err();
        assert!(error.contains("reserved"), "{cksel:04b}: {error}");
    }
}

/// Section 6.2.3: the 32 kHz oscillator, "when [...] used as the chip clock",
/// is "still [...] used for the Watchdog Timer", so that both are off by as
/// much. Table 24-3: to 30 %.
#[test]
fn the_ulp_oscillator_is_as_far_off_as_the_watchdogs() {
    let board = board().param("fWDT", Param::Maximum).unwrap();
    assert_eq!(board.fuse("CKSEL", ULP).starts_at(), Ok(41_600));
}

/// Table 6-2: from a reset, every clock source adds 16 ms, or 512 cycles of the
/// ultra low power oscillator, to its cycles. SUT = 1 is reserved but for
/// CKSEL 1XX0.
#[test]
fn every_clock_starts_after_the_cycles_of_table_6_2_and_16_ms() {
    let start_up = |cksel, sut| {
        let config = board().fuse("CKSEL", cksel).fuse("SUT", sut).config;
        config.delay(0, 32_000).map(|delay| (delay.ck, delay.time_out)).ok()
    };
    assert_eq!(
        [0b0000, RC, ULP].map(|cksel| start_up(cksel, 0)),
        [22, 20, 22].map(|ck| Some((ck, 512)))
    );
    assert_eq!([0b0000, RC, ULP].map(|cksel| start_up(cksel, 1)), [None; 3]);
    for cksel in [0b1000, 0b1010, 0b1100, 0b1110] {
        let given = [(cksel, 0), (cksel, 1), (cksel | 1, 0), (cksel | 1, 1)];
        let expected = [Some((274, 512)), Some((1024, 512)), Some((16 * 1024, 512)), None];
        assert_eq!(given.map(|(cksel, sut)| start_up(cksel, sut)), expected, "{cksel:04b}");
    }
}

/// Table 6-2, on the chip: 20 cycles of the RC oscillator and 16 ms after VCC
/// has risen.
#[test]
fn a_shipped_chip_starts_16_ms_after_the_supply() {
    let mut mcu = build_for(shipped(), |a| {
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    let took = mcu.now();
    assert!((Time::from_us(16_000)..Time::from_us(16_100)).contains(&took), "{took:?}");
}

/// Table 6-3: a crystal's range by CKSEL3:1, the highest from 8 MHz on, up to
/// the 12 MHz of the front page.
#[test]
fn a_crystal_has_to_be_in_the_range_of_cksel() {
    let starts = |cksel, hz| board().fuse("CKSEL", cksel).crystal(hz).starts_at().is_ok();
    for (cksel, low, high) in [
        (0b1001, 400_000, 900_000),
        (0b1011, 900_000, 3_000_000),
        (0b1101, 3_000_000, 8_000_000),
        (0b1111, 8_000_000, 12_000_000),
    ] {
        let expected = [false, true, true, false];
        assert_eq!([low - 1, low, high, high + 1].map(|hz| starts(cksel, hz)), expected);
    }
}

/// The front page and table 24-4: 0 to 12 MHz from 4.5 V.
#[test]
fn an_external_clock_goes_up_to_12_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(config(12_000_000).starts_at(), Ok(12_000_000));
    assert!(config(12_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Section 4.8.2: SP starts at RAMEND.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let mut mcu = build_for(board(), |a| {
        a.lds(16, SPL).lds(17, SPH).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(u16::from_le_bytes([mcu.cpu.r[16], mcu.cpu.r[17]]), RAM_END);
}

/// Section 4.8.1: "CCP0 will read as one as long as the protected feature is
/// enabled, while CCP\[7:1\] will always read as zero", for "the next four CPU
/// instruction cycles". A value that is not the signature does nothing.
#[test]
fn ccp_reads_as_one_for_four_cycles() {
    let after = |signature: u8, cycles: usize| {
        let mut mcu = build_for(board(), |a| {
            store(a, CCP, signature);
            nops(a, cycles);
            // LDS reads in its second cycle.
            a.lds(20, CCP).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.cpu.r[20]
    };
    assert_eq!([0, 2, 3, 10].map(|cycles| after(SIGNATURE, cycles)), [1, 1, 0, 0]);
    assert_eq!([0, 0xD9, 0xFF].map(|other| after(other, 0)), [0; 3]);
}

/// Section 6.5.2: CLKPR is written within four cycles of the signature. Before
/// that and after it the write changes nothing. Its bits 7 to 4 read zero.
#[test]
fn ccp_opens_clkpr_for_four_cycles() {
    let after = |has_signature: bool, cycles: usize| {
        let mut mcu = build_for(board(), |a| {
            a.ldi(17, 0x81).ldi(16, if has_signature { SIGNATURE } else { 0 }).sts(CCP, 16);
            nops(a, cycles);
            // STS writes in its second cycle.
            a.sts(CLKPR, 17).lds(20, CLKPR).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        (mcu.cpu.r[20], mcu.chip.clock().hz())
    };
    assert_eq!(after(true, 0), (1, 4_000_000));
    assert_eq!(after(true, 2), (1, 4_000_000));
    assert_eq!(after(true, 3), (0, 8_000_000));
    assert_eq!(after(false, 0), (0, 8_000_000));
}

/// Section 4.8.1: "All interrupts are ignored during these cycles. After these
/// cycles interrupts are automatically handled again by the CPU, and any
/// pending interrupts will be executed".
#[test]
fn ccp_holds_interrupts_off_for_four_cycles() {
    let taken_after = |signature: u8| {
        let mut mcu = interrupted(board(), |a| {
            a.sei().ldi(16, signature).ldi(17, INT0).sts(CCP, 16);
            // The low level of INT0 asks from here on. GIMSK is I/O address
            // 0x3C.
            a.out(0x3C, 17);
            nops(a, 20);
            a.halt();
        });
        driver(&mut mcu, "PC2", Drive::Low);
        step_to(&mut mcu, 2)
    };
    // OUT is the first of the four, after which the interrupt is taken else.
    assert_eq!(taken_after(SIGNATURE), taken_after(0) + 3);
}

/// Table 6-4: the division factors, with the values from 9 on reserved.
#[test]
fn clkps_divides_the_clock() {
    for clkps in 0..9 {
        let mut mcu = idle(board());
        unlock_set(&mut mcu, CLKPR, clkps).unwrap();
        mcu.step().unwrap();
        mcu.step().unwrap();
        assert_eq!(mcu.chip.clock().hz(), 8_000_000 >> clkps);
    }
    let mut mcu = idle(board());
    let result = unlock_set(&mut mcu, CLKPR, 9).and_then(|()| mcu.step());
    assert!(result.is_err());
}

/// Section 6.5.1: SUT and CKSEL start as the fuses have them, and the others as
/// 0. CKSEL is written after the signature alone, table 4-1, and SUT is
/// read-only.
#[test]
fn clksr_starts_with_the_fuses() {
    let read = |board: Board| get(&mut idle(board), CLKSR);
    assert_eq!(read(board()), RC);
    assert_eq!(read(board().fuse("CKSEL", ULP)), ULP);
    let crystal = board().crystal(8_000_000).fuse("CKSEL", 0b1110).fuse("SUT", 1);
    assert_eq!(read(crystal), 1 << 4 | 0b1110);
    let mut mcu = idle(board());
    set(&mut mcu, CLKSR, ULP);
    assert_eq!(get(&mut mcu, CLKSR), RC);
    unlock_set(&mut mcu, CLKSR, 1 << 4 | RC).unwrap();
    assert_eq!(get(&mut mcu, CLKSR), RC);
}

/// Section 6.5.1: a write of CKSEL enables the oscillator, OSCRDY is set "when
/// oscillator time-out is complete", and CSTR changes to it. Table 6-2 has both
/// oscillators on the chip start in 6 CK.
#[test]
fn clksr_changes_between_the_oscillators_on_the_chip() {
    let mut mcu = idle(board());
    unlock_set(&mut mcu, CLKSR, ULP).unwrap();
    // 6 cycles of 32 kHz are 187.5 µs. The clock stays the RC oscillator's.
    let at = mcu.now();
    mcu.advance_to(at + Time::from_us(187)).unwrap();
    assert_eq!((get(&mut mcu, CLKSR), mcu.chip.clock().hz()), (ULP, 8_000_000));
    mcu.advance_to(at + Time::from_us(188)).unwrap();
    assert_eq!((get(&mut mcu, CLKSR), mcu.chip.clock().hz()), (OSCRDY | ULP, 8_000_000));
    unlock_set(&mut mcu, CLKSR, CSTR | ULP).unwrap();
    mcu.advance_to(at + Time::from_ms(1)).unwrap();
    assert_eq!((get(&mut mcu, CLKSR), mcu.chip.clock().hz()), (OSCRDY | ULP, 32_000));
    // And back.
    unlock_set(&mut mcu, CLKSR, RC).unwrap();
    mcu.advance_to(at + Time::from_ms(2)).unwrap();
    unlock_set(&mut mcu, CLKSR, CSTR | RC).unwrap();
    mcu.advance_to(at + Time::from_ms(3)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
}

/// Section 6.5.1 leaves these open, or the model does.
#[test]
fn what_clksr_leaves_open_faults() {
    let result = |value: u8, is_open: bool| {
        let mut mcu = idle(board());
        if is_open { unlock_set(&mut mcu, CLKSR, value) } else { write(&mut mcu, CLKSR, value) }
    };
    let open = |what| Err(undefined("SYSTEM", what));
    let unmodelled = |what| Err(unmodelled("SYSTEM", what));
    assert_eq!(result(CSTR | RC, false), open("a write of CSTR without CCP (CLKCR or CLKSR)"));
    let not_ready = "a change to an oscillator that is not ready (CLKCR or CLKSR, CSTR)";
    assert_eq!(result(CSTR | ULP, true), open(not_ready));
    let reserved = "a reserved clock source or start-up time (CLKCR or CLKSR, CKSEL, SUT)";
    assert_eq!(result(0b0011, true), open(reserved));
    let output = "the clock output (CLKCR CKOUTC, CLKSR CKOUT_IO)";
    assert_eq!(result(1 << 5 | RC, true), unmodelled(output));
    let external = "a change of the clock source to or from one on XTAL1 (CLKCR or CLKSR, CKSEL)";
    assert_eq!(result(0b0000, true), unmodelled(external));
    assert_eq!(result(0b1111, true), unmodelled(external));
}

/// Section 6.5.1: "The SUT fuse is loaded to the SUT bit when the device is
/// powered up or has been reset", and so is CKSEL.
#[test]
fn a_reset_takes_clksr_back_to_the_fuses() {
    let mut mcu = idle(board());
    let reset = driver(&mut mcu, "PC3", Drive::High);
    unlock_set(&mut mcu, CLKSR, ULP).unwrap();
    mcu.advance_to(Time::from_ms(1)).unwrap();
    unlock_set(&mut mcu, CLKSR, CSTR | ULP).unwrap();
    mcu.advance_to(Time::from_ms(2)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 32_000);
    mcu.drive(reset, Drive::Low);
    mcu.advance_to(Time::from_ms(3)).unwrap();
    mcu.drive(reset, Drive::High);
    mcu.advance_to(Time::from_ms(30)).unwrap();
    assert_eq!((get(&mut mcu, CLKSR), mcu.chip.clock().hz()), (RC, 8_000_000));
}

/// Section 10.1: PORTx drives its pins where DDRx has them be outputs. Tables
/// 10-7 and 10-10: port B has four pins, and port C six, of which PC3 is RESET.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = idle(board());
    for (addr, value) in [
        (DDRA, 0xFF),
        (PORTA, 0b1010_0110),
        (DDRB, 0b1111),
        (PORTB, 0b0101),
        (DDRC, 0b11_0111),
        (PORTC, 0b10_0101),
    ] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    for (port, bits, value) in
        [('A', 0xFF, 0b1010_0110), ('B', 0b1111, 0b0101), ('C', 0b11_0111, 0b10_0101)]
    {
        for bit in (0..8).filter(|bit| bits & 1 << bit != 0) {
            let expected = if value & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
}

/// Table 10-1: PUExn alone has the pull-up of an input, whatever PORTxn is.
#[test]
fn puex_has_the_pull_ups_and_not_portx() {
    let mut mcu = idle(board());
    for (port, pue) in [(PORTA, PUEA), (PORTB, PUEB), (PORTC, PUEC)] {
        set(&mut mcu, port, 0b011);
        set(&mut mcu, pue, 0b101);
    }
    mcu.run(4).unwrap();
    for port in ['A', 'B', 'C'] {
        let levels = [0, 1, 2].map(|bit| level(&mcu, &format!("P{port}{bit}")));
        assert_eq!(levels, [Level::High, Level::Floating, Level::High], "port {port}");
    }
}

/// Section 10.4.1: BBMA, BBMB and BBMC are bits 0 to 2 of PORTCR. Section
/// 10.2.3: each has "an immediate tri-state period lasting one system clock
/// cycle" before a pin of its port drives.
#[test]
fn break_before_make_floats_the_pins_of_each_port_for_a_cycle() {
    let floats_for = |portcr: u8| {
        let mut mcu = build_for(board(), |a| {
            store(a, PORTCR, portcr);
            for addr in [PORTA, PUEA, PORTB, PUEB, PORTC, PUEC] {
                store(a, addr, 1);
            }
            nops(a, 5);
            for addr in [DDRA, DDRB, DDRC] {
                store(a, addr, 1);
            }
            nops(a, 5);
            a.lds(20, PORTCR).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], portcr);
        ["PA0", "PB0", "PC0"].map(|name| {
            let history = mcu.nets().history(mcu.pad(name).unwrap());
            // The first level is the one before the program.
            let pairs = history[1..].windows(2);
            let floating = pairs.filter(|w| w[0].1 == Level::Floating);
            floating.map(|w| w[1].0 - w[0].0).collect::<Vec<_>>()
        })
    };
    let cycle = || vec![Time::from_ns(125)];
    assert_eq!(floats_for(0b001), [cycle(), vec![], vec![]]);
    assert_eq!(floats_for(0b010), [vec![], cycle(), vec![]]);
    assert_eq!(floats_for(0b100), [vec![], vec![], cycle()]);
}

/// Sections 7.4.1 and 9.3.1 have the bits of MCUCR, section 7.4.2 those of PRR
/// and section 9.3.2 those of GIMSK. The others are reserved and read as zero.
#[test]
fn mcucr_prr_and_gimsk_have_the_bits_of_their_sections() {
    let mut mcu = idle(board());
    driver(&mut mcu, "PC2", Drive::High);
    for (addr, bits) in [(MCUCR, 0b0111_0011), (GIMSK, 0b0111_1000), (PRR, 0b0111_1111)] {
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
        set(&mut mcu, addr, 0xFF);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
        set(&mut mcu, addr, 0);
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
    }
}

/// A chip on `board` that sleeps with `mcucr` in MCUCR, and the pin `wake`,
/// which is high. `setup` enables an interrupt.
fn asleep(
    board: Board,
    mcucr: u8,
    wake: &str,
    setup: impl FnOnce(&mut Asm),
) -> (Standalone, DriverId) {
    let mut mcu = interrupted(board, |a| {
        setup(a);
        store(a, MCUCR, mcucr);
        a.sei().sleep().halt();
    });
    let pin = driver(&mut mcu, wake, Drive::High);
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    (mcu, pin)
}

/// Whether such a chip takes the interrupt in the 100 ms after the pin falls.
fn woken(board: Board, mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let (mut mcu, pin) = asleep(board, mcucr, wake, setup);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late).unwrap();
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    !mcu.cpu.sleeping
}

/// Table 7-1: a low level on INT0 and a pin change wake the chip from every
/// sleep mode, and an edge on INT0 only from idle mode (note 4).
#[test]
fn int0_and_the_pin_changes_wake_the_chip_as_in_table_7_1() {
    let int0 = |a: &mut Asm| store(a, GIMSK, INT0);
    let pcint = |mask: u16, bit: u8, enable: u8| {
        move |a: &mut Asm| {
            store(a, mask, 1 << bit);
            store(a, GIMSK, enable);
        }
    };
    let falling = 0b10;
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY] {
        let wakes = |name, setup| woken(crystal(), SE | mode | falling, name, setup);
        assert!(wakes("PA7", pcint(PCMSK0, 7, PCIE0)), "PCINT7, {mode:#x}");
        assert!(wakes("PB2", pcint(PCMSK1, 2, PCIE1)), "PCINT10, {mode:#x}");
        assert!(wakes("PC1", pcint(PCMSK2, 1, PCIE2)), "PCINT13, {mode:#x}");
        assert_eq!(woken(crystal(), SE | mode | falling, "PC2", int0), mode == 0, "{mode:#x}");
        // A level has to be held until the chip is awake, and then interrupts
        // again and again: section 9.2.1.
        let (mut mcu, pin) = asleep(crystal(), SE | mode, "PC2", int0);
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
    }
}

/// Table 7-1: Timer/Counter0 wakes the chip from idle mode alone, and the
/// watchdog from every mode.
#[test]
fn the_watchdog_and_the_timers_wake_the_chip_as_in_table_7_1() {
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY] {
        let wakes = |setup: fn(&mut Asm)| {
            let mut mcu = interrupted(crystal(), |a| {
                setup(a);
                store(a, MCUCR, SE | mode);
                a.sei().sleep().cli().halt();
            });
            mcu.advance_to(Time::from_ms(40)).unwrap();
            mcu.cpu.r[20] != 0
        };
        assert!(wakes(|a| store(a, WDTCSR, WDIE)), "{mode:#x}");
        let timer = wakes(|a| {
            store(a, TIMSK, 1 << 1);
            store(a, TCCR0B, 0b101);
        });
        assert_eq!(timer, mode == 0, "{mode:#x}");
    }
}

/// How long a chip on `board` takes from a pin change in the sleep mode `mode`
/// to the pin change's vector.
fn wake_up(board: Board, mode: u8) -> Time {
    let (mut mcu, pin) = asleep(board, SE | mode, "PA7", |a| {
        store(a, PCMSK0, 1 << 7);
        store(a, GIMSK, PCIE0);
    });
    // Until any oscillator that takes time to stop has done so.
    mcu.advance_to(Time::from_ms(5)).unwrap();
    let at = mcu.now();
    mcu.drive(pin, Drive::Low);
    step_to(&mut mcu, 4);
    mcu.now() - at
}

/// Table 6-2: from power-down the RC oscillator starts in 6 CK, and a crystal
/// in 258, 1K or 16K CK as CKSEL0 and SUT select. Section 7.1.4: "From Standby
/// mode, the device wakes up in six clock cycles."
#[test]
fn a_crystal_wakes_after_the_cycles_of_table_6_2() {
    let cycles = |time: Time| time.as_ps() / 125_000;
    // The interrupt takes some more: section 4.7.1.
    let rc = cycles(wake_up(board(), POWER_DOWN));
    assert!((6..24).contains(&rc), "{rc}");
    for (cksel, sut, ck) in [(0b1100, 0, 258), (0b1100, 1, 1024), (0b1101, 0, 16 * 1024)] {
        let crystal = || crystal().fuse("CKSEL", cksel).fuse("SUT", sut);
        let took = cycles(wake_up(crystal(), POWER_DOWN));
        assert!((ck..ck + 24).contains(&took), "{took} for {ck}");
        let standby = cycles(wake_up(crystal(), STANDBY));
        assert!((6..24).contains(&standby), "{standby}");
    }
}

/// Note 1 of table 7-2: standby mode is "only recommended with external crystal
/// or resonator as clock source". The datasheet does not say what it is with
/// another.
#[test]
fn standby_mode_without_a_crystal_faults() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, SE | STANDBY);
        a.sleep().halt();
    });
    let what = "a standby mode without a crystal or resonator as the clock source";
    assert_eq!(mcu.run(100), Err(undefined("SYSTEM", what)));
}

/// Section 7.4.1: "The SE bit must be written logic one to make the MCU enter
/// the sleep mode when the SLEEP instruction is executed."
#[test]
fn sleep_does_nothing_with_se_clear() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, POWER_DOWN);
        a.sleep().ldi(20, 1).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Tables 8-1 and 8-2: 11 disables the brown-out detector and 10 enables it.
/// The sampled one, 01, is not modelled, and 00 is reserved. Nor is a detector
/// that only watches in sleep.
#[test]
fn bodact_and_bodpd_have_the_values_of_tables_8_1_and_8_2() {
    let starts = |bodact, bodpd| board().fuse("BODACT", bodact).fuse("BODPD", bodpd).starts_at();
    for (bodact, bodpd) in [(0b11, 0b11), (0b10, 0b11), (0b10, 0b10)] {
        assert_eq!(starts(bodact, bodpd), Ok(8_000_000), "{bodact:02b}, {bodpd:02b}");
    }
    for (bodact, bodpd, why) in [
        (0b01, 0b11, "sampled"),
        (0b10, 0b01, "sampled"),
        (0b00, 0b11, "reserved"),
        (0b10, 0b00, "reserved"),
        (0b11, 0b10, "not modelled"),
    ] {
        let error = starts(bodact, bodpd).unwrap_err();
        assert!(error.contains(why), "{bodact:02b}, {bodpd:02b}: {error}");
    }
}

/// Table 24-7: BODLEVEL 111 and 110 have the detector reset the chip below
/// 1.8 V, 101 below 2.7 V and 100 below 4.3 V. Table 8-1: only if BODACT
/// enables it.
#[test]
fn bodlevel_selects_the_level_of_the_brown_out_detector() {
    let resets = |bodact, bodlevel, volts| {
        let board = board().params(Param::Typical).fuse("BODACT", bodact);
        let mut mcu = idle(board.fuse("BODLEVEL", bodlevel));
        for kind in [FindingKind::SupplyRange, FindingKind::SpeedGrade, FindingKind::UnknownInput] {
            mcu.sim.allow(kind);
        }
        mcu.volts_set(5.0);
        mcu.advance_to(Time::from_ms(1)).unwrap();
        mcu.volts_set(volts);
        mcu.advance_to(Time::from_ms(2)).unwrap();
        mcu.chip.held_in_reset()
    };
    for (bodlevel, level) in [(0b111, 1.8), (0b110, 1.8), (0b101, 2.7), (0b100, 4.3)] {
        assert!(resets(0b10, bodlevel, level - 0.05), "{bodlevel:03b}");
        assert!(!resets(0b10, bodlevel, level + 0.05), "{bodlevel:03b}");
        assert!(!resets(0b11, bodlevel, level - 0.05), "{bodlevel:03b} disabled");
    }
}

/// Table 8-2: BODPD 11 disables the detector "in all sleep modes except idle
/// mode", so that a low supply resets the chip only as it is awake or idle.
#[test]
fn bodpd_disables_the_detector_in_the_deeper_sleep_modes() {
    let resets = |bodpd, mode| {
        let bod = board().params(Param::Typical).fuse("BODACT", 0b10).fuse("BODLEVEL", 0b100);
        let (mut mcu, _) = asleep(bod.fuse("BODPD", bodpd), SE | mode, "PA7", |_| {});
        for kind in [FindingKind::SpeedGrade, FindingKind::UnknownInput] {
            mcu.sim.allow(kind);
        }
        mcu.volts_set(3.5);
        mcu.advance_to(Time::from_ms(2)).unwrap();
        mcu.chip.held_in_reset()
    };
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN] {
        assert!(resets(0b10, mode), "{mode:#x}");
        assert_eq!(resets(0b11, mode), mode == 0, "{mode:#x}");
    }
}

/// Note 2 of table 6-2: "When BOD has been disabled by software, the wake-up
/// time from sleep mode will be approximately 60µs to ensure the BOD is working
/// correctly". BODPD is what has it disabled on this chip.
#[test]
fn waking_with_the_detector_off_in_sleep_takes_60_us() {
    let bod = |bodpd| board().fuse("BODACT", 0b10).fuse("BODPD", bodpd);
    let took = wake_up(bod(0b11), POWER_DOWN);
    // And some cycles of 125 ns to the interrupt's vector.
    assert!((Time::from_us(60)..Time::from_us(63)).contains(&took), "{took:?}");
    assert!(wake_up(bod(0b10), POWER_DOWN) < Time::from_us(3));
}

/// GIFR after INT0 falls, stays low and rises again, with `isc` in ISC01:0. The
/// program clears it in between by writing ones, section 9.3.3.
fn intf0(isc: u8) -> [bool; 3] {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, isc);
        a.ldi(17, 0xFF).sts(GIFR, 17);
        nops(a, 40);
        a.lds(20, GIFR).sts(GIFR, 17);
        a.lds(21, GIFR);
        nops(a, 40);
        a.lds(22, GIFR).halt();
    });
    let pin = driver(&mut mcu, "PC2", Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(pin, Drive::Low, mcu.time_of_cycle(20));
    mcu.driver_schedule(pin, Drive::High, mcu.time_of_cycle(70));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    [20, 21, 22].map(|r| mcu.cpu.r[r] & INT0 != 0)
}

/// Table 9-2: ISC01 and ISC00 select the low level, any change, the falling or
/// the rising edge of INT0. Section 9.3.3: the flag "is always cleared when
/// INT0 is configured as a level interrupt".
#[test]
fn isc0_in_mcucr_selects_what_sets_intf0() {
    assert_eq!(intf0(0b00), [false, false, false]);
    assert_eq!(intf0(0b01), [true, false, true]);
    assert_eq!(intf0(0b10), [true, false, false]);
    assert_eq!(intf0(0b11), [false, false, true]);
}

/// Sections 9.3.3 to 9.3.6: a change of a pin that PCMSK0, 1 or 2 has sets
/// PCIF0, 1 or 2. They have eight, four and six bits, which start as 0.
#[test]
fn a_pin_change_sets_its_groups_flag_in_gifr() {
    let mut mcu = idle(board());
    for (mask, bits) in [(PCMSK0, 0xFF), (PCMSK1, 0x0F), (PCMSK2, 0x3F)] {
        assert_eq!(get(&mut mcu, mask), 0);
        set(&mut mcu, mask, 0xFF);
        assert_eq!(get(&mut mcu, mask), bits);
    }
    for (name, mask, bit, flag) in [
        ("PA0", PCMSK0, 0, PCIE0),
        ("PA7", PCMSK0, 7, PCIE0),
        ("PB2", PCMSK1, 2, PCIE1),
        ("PC0", PCMSK2, 0, PCIE2),
        ("PC5", PCMSK2, 5, PCIE2),
    ] {
        let mut mcu = idle(board());
        let pin = driver(&mut mcu, name, Drive::High);
        set(&mut mcu, mask, 1 << bit);
        mcu.run(10).unwrap();
        set(&mut mcu, GIFR, 0xFF);
        mcu.drive(pin, Drive::Low);
        mcu.run(10).unwrap();
        assert_eq!(get(&mut mcu, GIFR), flag, "{name}");
    }
}

/// Section 13.3.1: with TSM the prescaler's reset is held, and with it both
/// timers.
#[test]
fn tsm_in_gtccr_halts_both_timers() {
    let mut mcu = idle(board());
    set(&mut mcu, GTCCR, 0b1000_0001);
    for control in [TCCR0B, TCCR1B] {
        set(&mut mcu, control, 0b010);
    }
    let counts = |mcu: &mut Standalone| [TCNT0, TCNT1L].map(|addr| get(mcu, addr));
    mcu.run(80).unwrap();
    assert_eq!(counts(&mut mcu), [0; 2]);
    set(&mut mcu, GTCCR, 0);
    mcu.run(80).unwrap();
    let [first, second] = counts(&mut mcu);
    assert!(first >= 9);
    assert_eq!(second, first);
}

/// Tables 10-3 and 10-10: T1 is PA3 and T0 PA4, whose falling edges CS of 110
/// counts, tables 11-9 and 12-6.
#[test]
fn the_timers_count_the_edges_on_pa3_and_pa4() {
    for (name, control, count) in [("PA3", TCCR1B, TCNT1L), ("PA4", TCCR0B, TCNT0)] {
        let mut mcu = idle(board());
        let t = driver(&mut mcu, name, Drive::High);
        set(&mut mcu, control, 0b110);
        mcu.run(10).unwrap();
        for _ in 0..4 {
            for drive in [Drive::Low, Drive::High] {
                mcu.drive(t, drive);
                mcu.run(10).unwrap();
            }
        }
        assert_eq!(get(&mut mcu, count), 4, "{name}");
    }
}

/// Table 25: ICP1 is PC1, whose falling edge captures Timer/Counter1. Table 16:
/// it takes vector 9.
#[test]
fn an_edge_on_pc1_captures_timer_1() {
    let mut mcu = interrupted(board(), |a| {
        store(a, TIMSK, 1 << 3);
        store(a, TCCR1B, 1);
        a.sei();
        forever(a);
    });
    let icp1 = driver(&mut mcu, "PC1", Drive::High);
    mcu.run(60).unwrap();
    mcu.drive(icp1, Drive::Low);
    step_to(&mut mcu, 12);
    let low = get(&mut mcu, ICR1L);
    assert!((20..80).contains(&low), "{low}");
}

/// The compare match flags of Timer/Counter1 in TIFR, which the datasheet has
/// in two orders. Sections 11.9.7 and 12.11.9 have OCF1B in bit 6 and OCF1A in
/// bit
/// 5. The register summary, chapter 27, and Microchip's ATDF have OCF1A in bit
///    6
/// and OCF1B in bit 5, as TIMSK has their enable bits (section 12.11.8) and as
/// every other chip with this register does. The model follows the latter. No
/// test on hardware has settled it.
#[test]
fn ocf1a_is_bit_6_of_tifr_as_the_register_summary_has_it() {
    for (register, flag) in [(OCR1AL, 1 << 6), (OCR1BL, 1 << 5)] {
        let mut mcu = idle(board());
        // The other unit matches at 0x0000 too, so both are far off first.
        for other in [OCR1AL, OCR1BL] {
            set(&mut mcu, other + 1, 0xFF);
            set(&mut mcu, other, 0xFF);
        }
        set(&mut mcu, register + 1, 0);
        set(&mut mcu, register, 0x20);
        set(&mut mcu, TCCR1B, 1);
        mcu.run(60).unwrap();
        assert_eq!(get(&mut mcu, TIFR), flag);
        // Table 9-1: the interrupts are vectors 8 and 9, by TIMSK's bits.
        let mut mcu = interrupted(board(), |a| {
            store(a, register, 0x20);
            store(a, TIMSK, flag);
            store(a, TCCR1B, 1);
            a.sei();
            forever(a);
        });
        step_to(&mut mcu, if register == OCR1AL { 14 } else { 16 });
    }
}

/// Section 5.3: a byte written to the last address of the EEPROM's 256 reads
/// back. Table 5-4: erase and write take 3.4 ms. EE_RDY is vector 27.
#[test]

fn the_eeprom_keeps_a_byte_at_its_last_address() {
    let mut mcu = interrupted(board(), |a| {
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

/// Table 8-5: WDP3:0 select 512 cycles of the 32 kHz oscillator, 16 ms, up to
/// 256K, 8 s. Table 9-1: the interrupt takes vector 6.
#[test]
fn the_watchdog_times_out_after_16_ms_to_8_s() {
    for wdp in 0..=9 {
        let mut mcu = interrupted(board().fuse("CKSEL", ULP), |a| {
            protected(a, WDTCSR, WDIE | (wdp & 8) << 2 | wdp & 7);
            a.sei();
            let done = a.here();
            a.nop().rjmp(done);
        });
        let started = mcu.now();
        loop {
            mcu.step().unwrap();
            if mcu.cpu.pc == 10 {
                break;
            }
        }
        let took = mcu.now() - started;
        let expected = Time::from_ms(16 << wdp);
        // And some cycles of 31.25 µs each to the interrupt's vector.
        assert!((expected..expected + Time::from_ms(1)).contains(&took), "WDP {wdp}: {took:?}");
    }
}

/// Section 8.4.1, safety level 1: WDE is set "without any restriction", and
/// clearing it takes the signature in CCP.
#[test]
fn clearing_wde_takes_the_signature() {
    let mut mcu = idle(board());
    set(&mut mcu, WDTCSR, WDE);
    assert_eq!(get(&mut mcu, WDTCSR), WDE);
    set(&mut mcu, WDTCSR, 0);
    assert_eq!(get(&mut mcu, WDTCSR), WDE);
    unlock_set(&mut mcu, WDTCSR, 0).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), 0);
    mcu.advance_to(Time::from_ms(100)).unwrap();
    assert_eq!(get(&mut mcu, MCUSR), 1);
}

/// Table 8-5, note 1: with WDP of 0b1010 and up "one of the valid settings
/// below 0b1010 will be used", but not which.
#[test]
fn the_reserved_time_outs_of_the_watchdog_fault() {
    for wdp in 10..16 {
        let mut mcu = idle(board());
        let value = WDIE | (wdp & 8) << 2 | wdp & 7;
        let written = unlock_set(&mut mcu, WDTCSR, value).and_then(|()| mcu.run(10).map(drop));
        assert!(written.is_err(), "WDP {wdp:04b}");
    }
}

/// Table 8-3 has no limitations on how to change the time-out with WDTON
/// unprogrammed, and section 8.5.2 the signature first: a change without it is
/// a fault.
#[test]
fn a_change_of_the_time_out_without_the_signature_faults() {
    let mut mcu = idle(board());
    let what = "a change of the watchdog's time-out without CCP (WDTCSR WDP3:0)";
    assert_eq!(write(&mut mcu, WDTCSR, WDE | 1), Err(undefined("WDT", what)));
    let mut mcu = idle(board());
    unlock_set(&mut mcu, WDTCSR, WDE | 1).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 1);
}

/// Section 8.4.1, safety level 2, with WDTON programmed: "the Watchdog Timer is
/// always enabled, and the WDE bit will always read as one", and the time-out
/// changes after the signature. Note 1 of table 8-4: WDIE "can not be set".
#[test]
fn wdton_keeps_the_watchdog_on() {
    let mut mcu = idle(board().program("WDTON"));
    assert_eq!(get(&mut mcu, WDTCSR), WDE);
    unlock_set(&mut mcu, WDTCSR, WDIE | 2).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 2);
    // After the four cycles of the signature.
    mcu.run(6).unwrap();
    set(&mut mcu, WDTCSR, 0);
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 2);
}

/// Table 8-5's time-outs start the chip again if WDE is set, and section 8.5.1
/// has WDRF, bit 3 of MCUSR, tell.
#[test]
fn the_watchdog_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(18, MCUSR);
        store(a, WDTCSR, WDE);
        let wait = a.here();
        a.nop().rjmp(wait);
    });
    // It times out again and again, as WDRF sets WDE.
    mcu.advance_to(Time::from_ms(100)).unwrap();
    assert_eq!(mcu.cpu.r[18], 0b1001);
}

/// Section 7.4.2: the bits of PRR stop the clocks of their peripherals, whose
/// "associated registers can not be read or written" (section 7.2).
#[test]
fn prr_shuts_each_peripheral_down() {
    let registers = [
        (6, TWSCRA),
        (5, TCNT1L),
        (4, TCNT0),
        (3, USISR),
        (2, UCSR1A),
        (1, UCSR0A),
        // ADMUX.
        (0, 0x24),
    ];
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

/// SPMCSR's PGERS, PGWRT and RSIG, section 21.5.1.
const PGERS: u8 = 1 << 1;
const PGWRT: u8 = 1 << 2;
const RSIG: u8 = 1 << 5;

/// Section 21.4.2 and table 23-1: a page has 16 words, and an erase takes four
/// pages: the block of 64 words that Z points into.
#[test]
fn spm_erases_four_pages_and_writes_one() {
    let mcu = programmed(|a| {
        // A word in each of the pages from 0x2020 to 0x20C0, in bytes. Those
        // from 0x2080 to 0x20E0 are a block of four.
        for page in (0x2020..=0x20C0).step_by(32) {
            spm(a, 0, page, 0);
            spm(a, PGWRT, page, 0);
        }
        // An erase through the block's second page.
        spm(a, PGERS, 0x20A0 + 6, 0);
        // The last word of a page.
        spm(a, 0, 0x20FE, 0x1234);
        spm(a, PGWRT, 0x20E0, 0);
    });
    let mcu = mcu.unwrap();
    let words = |page: u32| mcu.mem.flash_word(page / 2).unwrap();
    let firsts = [0x2020, 0x2040, 0x2060, 0x2080, 0x20A0, 0x20C0].map(words);
    assert_eq!(firsts, [0, 0, 0, 0xFFFF, 0xFFFF, 0xFFFF]);
    assert_eq!(words(0x20FE), 0x1234);
}

/// Table 22-6: the device signature imprint table, which LPM reads after RSIG,
/// has the calibration of the 8 MHz oscillator at 1, and table 22-7 the
/// signature.
#[test]
fn the_imprint_table_has_the_signature_and_osccal0s_calibration() {
    let read = |at: u8| {
        let mcu = programmed(|a| {
            a.ldi(30, at).ldi(31, 0).ldi(16, RSIG | 1).out(SPMCSR - 0x20, 16).word(0x9004);
        });
        mcu.map(|mut mcu| (mcu.cpu.r[0], get(&mut mcu, OSCCAL0)))
    };
    assert_eq!(read(1), Ok((0x55, 0x55)));
    assert_eq!([0, 2, 4].map(|at| read(at).unwrap().0), [0x1E, 0x94, 0x12]);
    for at in [0x03, 0x05, 0x07, 0x2C, 0x2D] {
        let Err(Fault::Component { fault, .. }) = read(at) else { panic!("{at:#x}") };
        assert!(matches!(fault, ComponentFault::Unmodelled { .. }), "{at:#x}: {fault:?}");
    }
    for at in [0x06, 0x08, 0x0E, 0x2B, 0x2E] {
        let Err(Fault::Component { fault, .. }) = read(at) else { panic!("{at:#x}") };
        assert!(matches!(fault, ComponentFault::Undefined { .. }), "{at:#x}: {fault:?}");
    }
}

/// What has no model faults, naming the register: debugWIRE, the calibration of
/// the 32 kHz oscillator and for the temperature, and the touch hardware's
/// QTCSR, which the datasheet does not describe.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, name) in [
        (0x4E, "DWDR"),
        (0x64, "OSCTCAL0A"),
        (0x65, "OSCTCAL0B"),
        (0x66, "OSCCAL1"),
        (0x58, "a reserved I/O register"),
        (0x51, "a reserved I/O register"),
    ] {
        let Err(Fault::Component { fault: ComponentFault::Unmodelled { what }, .. }) =
            mcu.read(address, Size::Byte)
        else {
            panic!("{address:#x} has a model")
        };
        assert!(what.contains(name), "{address:#x}: {what}");
    }
}

/// Tables 10-3 and 10-7: USART0 sends on PB0 and receives on PA7, and USART1 on
/// PB2 and PB1. Table 9-1: their receivers take vectors 17 and 21.
#[test]
fn a_usart_receives_what_the_other_sends() {
    let (first, second) = ([0x40, UCSR0B], [0x73, UCSR1B]);
    for (from, to, pins, vector) in
        [(first, second, ["PB0", "PB1"], 40), (second, first, ["PB2", "PA7"], 32)]
    {
        let mut mcu = interrupted(board(), |a| {
            // UBRRnL is above UDRn.
            store(a, from[0] + 1, 3);
            store(a, to[0] + 1, 3);
            store(a, to[1], 1 << 7 | 1 << 4);
            store(a, from[1], 1 << 3);
            store(a, from[0], 0xC5);
            a.sei();
            forever(a);
        });
        wire(&mut mcu, pins);
        step_to(&mut mcu, vector);
        assert_eq!(get(&mut mcu, to[0]), 0xC5, "{pins:?}");
    }
}

/// Section 16.12.5 and table 16-15: with SFDE and RXSIE set a start bit wakes
/// the chip from power-down mode, with vectors 16 and 20 of table 9-1.
#[test]
fn a_start_frame_wakes_the_chip_from_power_down() {
    for (udr, ucsrb, rxd, vector) in [(0x40, UCSR0B, "PA7", 30), (0x73, UCSR1B, "PB1", 38)] {
        let (mut mcu, rxd) = asleep(board(), SE | POWER_DOWN, rxd, |a| {
            store(a, udr + 1, 51);
            // UCSRnD.
            store(a, udr + 3, 1 << 7 | 1 << 5);
            store(a, ucsrb, 1 << 4);
        });
        mcu.drive(rxd, Drive::Low);
        step_to(&mut mcu, vector);
    }
}

// ---- pins with more than one peripheral ----

/// Table 10-8: TXD1 has PB2 before the USI's DO, and DO before PORTB.
#[test]
fn txd1_has_pb2_before_the_usis_do() {
    let mut mcu = idle(board());
    set(&mut mcu, DDRB, 1 << 2);
    set(&mut mcu, PORTB, 1 << 2);
    // Three-wire mode, with a 0 to send.
    set(&mut mcu, USICR, 0b01 << 4);
    set(&mut mcu, USIDR, 0);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB2"), Level::Low, "DO");
    // The line of the transmitter idles high.
    set(&mut mcu, UCSR1B, 1 << 3);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB2"), Level::High, "TXD1");
}

/// Table 10-9: the receiver makes PB1 an input, RXD1, before the USI's two-wire
/// mode has it as SDA.
#[test]
fn rxd1_has_pb1_before_the_usis_sda() {
    let mut mcu = idle(board());
    driver(&mut mcu, "PB1", Drive::PullUp);
    driver(&mut mcu, "PC1", Drive::PullUp);
    set(&mut mcu, DDRB, 1 << 1);
    set(&mut mcu, PORTB, 1 << 1);
    set(&mut mcu, USICR, 0b10 << 4);
    set(&mut mcu, USIDR, 0);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB1"), Level::Low, "SDA");
    set(&mut mcu, UCSR1B, 1 << 4);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB1"), Level::High, "RXD1");
}

/// Table 10-12: PC0 has the XCK0 or the OC0A output, whichever is enabled.
/// The table ORs the two and does not say what the pin has with both, which is
/// a contention once their levels differ.
#[test]
fn pc0_has_xck0_or_oc0a() {
    let run = |has_clock: bool, has_compare: bool| {
        let mut mcu = idle(board());
        set(&mut mcu, DDRC, 1);
        if has_clock {
            // Synchronous mode as master, sending.
            set(&mut mcu, 0x41, 3);
            set(&mut mcu, UCSR0C, 0b01 << 6 | 0b11 << 1);
            set(&mut mcu, UCSR0B, 1 << 3);
            set(&mut mcu, 0x40, 0x55);
        }
        if has_compare {
            // Toggle OC0A on a match in CTC mode, 5 cycles apart.
            set(&mut mcu, OCR0A, 4);
            write(&mut mcu, TCCR0A, 0b01 << 6 | 0b10)?;
            write(&mut mcu, TCCR0B, 1)?;
        }
        mcu.run(200).map(|_| mcu.nets().history(mcu.pad("PC0").unwrap()).len())
    };
    for (has_clock, has_compare) in [(true, false), (false, true)] {
        assert!(run(has_clock, has_compare).unwrap() > 10, "{has_clock}, {has_compare}");
    }
    let both = run(true, true);
    assert!(format!("{both:?}").contains("Contention, net: Some(\"PC0_OC\")"), "{both:?}");
}

/// Section 8.2.2: a low level on RESET, PC3, resets the chip, longer than tRST
/// of table 24-5.
#[test]
fn a_low_level_on_pc3_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PC3", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 8.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Table 24-1: 0.6 V at 10 mA for a pin of standard sink strength, or 60 Ω, and
/// at 20 mA for PA5, PA6, PB3 and PC0, or 30 Ω. PC3, an output with RSTDISBL
/// programmed, "has a weak drive strength" (note 7).
#[test]
fn the_pins_sink_as_strongly_as_table_24_1_has_them() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRA, 0xFF);
        store(a, DDRB, 0x0F);
        store(a, DDRC, 0x3F);
        a.halt();
    });
    let rails = mcu.rails;
    let mut low = |pin: &str| {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        (low, vcc)
    };
    for (pin, ohms) in
        [("PA4", 60.0), ("PB2", 60.0), ("PA5", 30.0), ("PA6", 30.0), ("PB3", 30.0), ("PC0", 30.0)]
    {
        let (low, vcc) = low(pin);
        assert!((low - vcc * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
    assert!(low("PC3").0 > 2.0 * low("PA7").0);
}

// ---- the erratum of PB3, section 31.1 ----

/// The findings of a chip whose PB3 is held high as `run` uses it, on `board`,
/// with the watchdog on if `watchdog`.
fn used(board: Board, watchdog: bool, run: impl FnOnce(&mut Standalone, DriverId)) -> usize {
    let mut mcu = idle(board);
    mcu.sim.allow(FindingKind::Erratum);
    let pb3 = driver(&mut mcu, "PB3", Drive::High);
    if watchdog {
        set(&mut mcu, WDTCSR, WDIE);
    }
    mcu.run(4).unwrap();
    run(&mut mcu, pb3);
    let kinds = kinds(&mcu);
    assert!(kinds.iter().all(|kind| *kind == FindingKind::Erratum), "{kinds:?}");
    kinds.len()
}

/// Section 31.1: "Port pin PB3 is not guaranteed to perform as a reliable input
/// when the Ultra Low Power (ULP) oscillator is not running." The workaround is
/// to enable the watchdog. Running from the oscillator does as well.
#[test]
fn a_use_of_pb3_as_an_input_without_the_ulp_oscillator_is_a_finding() {
    let ulp = || board().fuse("CKSEL", ULP);
    let read = |mcu: &mut Standalone, _: DriverId| assert_eq!(get(mcu, PINB) & 1 << 3, 1 << 3);
    assert!(used(board(), false, read) > 0);
    assert_eq!((used(board(), true, read), used(ulp(), false, read)), (0, 0));

    let pin_change = |mcu: &mut Standalone, pb3: DriverId| {
        set(mcu, PCMSK1, 1 << 3);
        set(mcu, GIMSK, PCIE1);
        mcu.run(4).unwrap();
        mcu.drive(pb3, Drive::Low);
        mcu.run(8).unwrap();
        assert_eq!(get(mcu, GIFR) & PCIE1, PCIE1);
    };
    assert!(used(board(), false, pin_change) > 0);
    assert_eq!((used(board(), true, pin_change), used(ulp(), false, pin_change)), (0, 0));

    let conversion = |mcu: &mut Standalone, _: DriverId| {
        // ADC8, at 125 kHz.
        set(mcu, 0x24, 8);
        set(mcu, 0x23, 1 << 7 | 1 << 6 | 0b110);
        mcu.run(3_000).unwrap();
    };
    assert!(used(board(), false, conversion) > 0);
    assert_eq!(used(board(), true, conversion), 0);
}

/// Section 6.5.1: a write of CKSEL enables the oscillator that it selects, and
/// with it PB3 is reliable. A reset takes CLKSR back to the fuses.
#[test]
fn clksr_starts_the_oscillator_that_pb3_needs() {
    let mut mcu = idle(board());
    mcu.sim.allow(FindingKind::Erratum);
    driver(&mut mcu, "PB3", Drive::High);
    let reset = driver(&mut mcu, "PC3", Drive::High);
    unlock_set(&mut mcu, CLKSR, ULP).unwrap();
    mcu.run(4).unwrap();
    get(&mut mcu, PINB);
    assert_eq!(kinds(&mcu), []);
    mcu.drive(reset, Drive::Low);
    mcu.advance_to(Time::from_ms(1)).unwrap();
    mcu.drive(reset, Drive::High);
    mcu.advance_to(Time::from_ms(30)).unwrap();
    get(&mut mcu, PINB);
    assert_eq!(kinds(&mcu), [FindingKind::Erratum]);
}

/// The other pins are reliable without the oscillator, and so is PB3 as an
/// output, or with nothing on it.
#[test]
fn the_erratum_is_of_pb3_as_an_input_alone() {
    let mut mcu = idle(board());
    for pin in ["PB0", "PB1", "PB2"] {
        driver(&mut mcu, pin, Drive::High);
    }
    mcu.run(4).unwrap();
    get(&mut mcu, PINB);
    set(&mut mcu, DDRB, 1 << 3);
    mcu.run(4).unwrap();
    assert_eq!(get(&mut mcu, PINB), 0b0111);
    assert_eq!(kinds(&mcu), []);
}
