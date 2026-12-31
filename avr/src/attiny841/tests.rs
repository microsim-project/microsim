//! The ATtiny841 at its pins, from doc8495H. The ADC and the comparators are in
//! `adc/tests/attiny441.rs`, the output compare pin multiplexer in
//! `tocpm/tests.rs` and REMAP in `remap/tests.rs`.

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
use crate::{adc, exint, timer8, timer16, usart, wdt};

// The registers' addresses in data memory, chapter 27.
const GPIOR0: u16 = 0x33;
const PINB: u16 = 0x36;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const PINA: u16 = 0x39;
const DDRA: u16 = 0x3A;
const PORTA: u16 = 0x3B;
const TIMSK2: u16 = 0x31;
const PCMSK0: u16 = 0x32;
const EECR: u16 = 0x3C;
const EEDR: u16 = 0x3D;
const EEARL: u16 = 0x3E;
const EEARH: u16 = 0x3F;
const PCMSK1: u16 = 0x40;
const WDTCSR: u16 = 0x41;
const GTCCR: u16 = 0x43;
const TCNT1L: u16 = 0x4C;
const TCCR1B: u16 = 0x4E;
const TCNT0: u16 = 0x52;
const TCCR0B: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const SPMCSR: u16 = 0x57;
const TIMSK0: u16 = 0x59;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;
const SPL: u16 = 0x5D;
const SPH: u16 = 0x5E;
const PUEB: u16 = 0x62;
const PUEA: u16 = 0x63;
const PORTCR: u16 = 0x64;
const PRR: u16 = 0x70;
const CCP: u16 = 0x71;
const CLKCR: u16 = 0x72;
const CLKPR: u16 = 0x73;
const OSCCAL0: u16 = 0x74;
const UCSR0A: u16 = 0x86;
const UCSR1A: u16 = 0x96;
const SPCR: u16 = 0xB2;
const ICR2L: u16 = 0xC0;
const TCNT2L: u16 = 0xC6;
const TCNT2H: u16 = 0xC7;
const TCCR2B: u16 = 0xC9;

/// The signature of table 4-1.
const SIGNATURE: u8 = 0xD8;

/// SE of MCUCR, section 7.4.1.
const SE: u8 = 1 << 5;
/// SM1:0 of each mode, table 7-2.
const ADC_NOISE_REDUCTION: u8 = 0b01 << 3;
const POWER_DOWN: u8 = 0b10 << 3;
const STANDBY: u8 = 0b11 << 3;

// The bits of GIMSK and GIFR, sections 9.3.2 and 9.3.3.
const INT0: u8 = 1 << 6;
const PCIE1: u8 = 1 << 5;
const PCIE0: u8 = 1 << 4;

// CLKCR's, section 6.6.1.
const OSCRDY: u8 = 1 << 7;
const CSTR: u8 = 1 << 6;
/// CKSEL of the RC and the ultra low power oscillator, table 6-1.
const RC: u8 = 0b0010;
const ULP: u8 = 0b0100;

// WDTCSR's, section 8.5.2.
const WDIE: u8 = 1 << 6;
const WDE: u8 = 1 << 3;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny841 as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator. That and the ultra low power oscillator run at their nominal
/// frequencies.
fn board() -> Board {
    shipped().unprogram("CKDIV8").skip_start_up()
}

/// One as it is shipped, with the same oscillators.
fn shipped() -> Board {
    Board::new(device()).param("fWDT", Param::Typical).unwrap()
}

/// One with a crystal of 8 MHz, which takes 16K CK to start from power-down.
fn crystal() -> Board {
    board().crystal(8_000_000).fuse("CKSEL", 0b1101)
}

/// The fault a run stops with where U1, the ATtiny841 under test, faults with
/// `fault`.
fn in_attiny841(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// The fault of its peripheral `peripheral` for `what`, which the datasheet
/// does not define.
fn undefined(peripheral: &str, what: &'static str) -> Fault {
    in_attiny841(in_peripheral(peripheral, PeripheralFault::Undefined { what }))
}

/// That of the peripheral for `what`, which has no model.
fn unmodelled(peripheral: &str, what: &'static str) -> Fault {
    in_attiny841(in_peripheral(peripheral, PeripheralFault::Unmodelled { what }))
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

/// A chip on `board` with a vector table, table 9-1: a word for each of the 30
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 30 {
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

fn pin(port: char, bit: u8) -> Pin {
    Pin { port, bit }
}

/// Section 29.2 has the parts, and tables 5-1 to 5-3 the memories.
#[test]
fn every_part_of_the_attiny841_is_built_from_its_description() {
    let chip = crate::attiny441_family::attiny841().unwrap();
    assert_eq!(chip.parts.len(), 3);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 28, the instruction set summary, has no multiply instructions, and
/// RJMP and RCALL, but neither JMP nor CALL.
#[test]
fn the_attiny841_has_no_multiply_instructions_and_neither_jmp_nor_call() {
    assert!(!device().multiply);
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny841(fault)));
    }
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 10-3 and 10-5 the pins.
#[test]
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn the_models_have_the_attiny841s_vectors_and_pins() {
    let pa = |bit| pin('A', bit);
    let pb = |bit| pin('B', bit);
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(2), Some(3), None, None] };
                expected.int[0] = Some(1);
                assert_eq!(*vectors, expected);
                assert_eq!(int[..2], [Some(pb(1)), None]);
                let port_a = (0..8).map(|bit| (bit, pa(bit as u8)));
                let port_b = (0..4).map(|bit| (8 + bit, pb(bit as u8)));
                assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b)));
                // Note 3 of table 7-1.
                assert_eq!((synchronous & 1, *general), (1, true));
            }
            Model::Timer8 { vectors, t, outputs, tosc, .. } => {
                assert_eq!(*vectors, timer8::Vectors { compa: 9, compb: 10, ovf: 11 });
                // The outputs go through the multiplexer.
                assert_eq!((*t, *outputs, *tosc), (Some(pa(3)), [None; 2], None));
            }
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                let (first, icp_pin, t_pin) = match &planned.name[..] {
                    "TC1" => (5, pa(7), pa(4)),
                    "TC2" => (16, pb(2), pa(5)),
                    other => panic!("{other}"),
                };
                let expected = timer16::Vectors {
                    capt: first,
                    compa: first + 1,
                    compb: first + 2,
                    compc: None,
                    ovf: first + 3,
                };
                assert_eq!(*vectors, expected);
                assert_eq!((*channels, *icp, *t), (2, icp_pin, Some(t_pin)));
                assert_eq!(*outputs, [None; 3]);
            }
            Model::Tocpm { pins, .. } => {
                assert_eq!(*pins, [pa(1), pa(2), pa(3), pa(4), pa(5), pa(6), pa(7), pb(2)]);
            }
            Model::Usart { vectors, txd, rxd, alternative, xck, flow, .. } => {
                let (first, expected, moved) = match &planned.name[..] {
                    "USART0" => (21, [pa(1), pa(2), pa(3)], Some([pa(7), pb(2)])),
                    "USART1" => (25, [pa(5), pa(4), pa(6)], None),
                    other => panic!("{other}"),
                };
                let expected_vectors =
                    usart::Vectors { rx: first + 1, udre: first + 2, tx: first + 3 };
                assert_eq!(*vectors, expected_vectors);
                assert_eq!([*txd, *rxd, *xck], expected);
                assert_eq!(*alternative, moved);
                assert!(flow.is_none());
            }
            Model::Spi { vector, ss, sck, mosi, miso, alternative, .. } => {
                assert_eq!(*vector, 20);
                assert_eq!([*ss, *sck, *mosi, *miso], [pa(7), pa(4), pa(6), pa(5)]);
                assert_eq!(*alternative, Some([pa(2), pa(3), pa(1), pa(0)]));
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (14, 512, 0x01FF));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (4, wdt::Kind::Protected));
            }
            Model::Adc { vector, kind, inputs, comparator, second, ain, aref, .. } => {
                assert_eq!((*vector, *comparator, *second), (13, 12, Some(15)));
                assert_eq!(*kind, adc::Kind::Attiny441);
                let channels = (0..8).map(pa).chain([2, 3, 1, 0].map(pb));
                let channels = channels.map(|pin| Some(SignalPin::Port(pin)));
                assert_eq!(*inputs, Vec::from_iter(channels));
                assert_eq!((ain, *aref), (&vec![pa(1), pa(2), pa(3), pa(4)], Some(pa(0))));
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (8, 0x1000));
                assert_eq!(flash.erase_pages, 4);
                assert_eq!(flash.sections, Sections::One { has_rsig: true });
            }
            Model::System { clkcr, clock_switch, .. } => {
                assert_eq!((*clkcr, *clock_switch), (true, false));
            }
            Model::Gpior { .. }
            | Model::Ccp
            | Model::Portcr { .. }
            | Model::Gtccr { .. }
            | Model::Remap { .. } => {}
            other => panic!("{other:?}"),
        }
    }
    let mut expected = Vec::from([
        "EXINT", "EEPROM", "ADC", "TC0", "TC1", "TC2", "TOCPM", "USART0", "USART1", "SPI", "WDT",
        "SYSTEM", "GPIOR", "CCP", "PORTCR", "SPM", "GTCCR", "REMAP",
    ]);
    names.sort_unstable();
    expected.sort_unstable();
    assert_eq!(names, expected);
}

/// Table 10-5: RESET is PB3, and XTAL1 and XTAL2 are PB0 and PB1.
#[test]
fn reset_and_the_crystal_are_on_port_b() {
    let pb = |bit| SignalPin::Port(pin('B', bit));
    assert_eq!(device().reset_pin, Some(pb(3)));
    assert_eq!((device().xtal1, device().xtal2), (pb(0), Some(pb(1))));
}

/// Section 6.2.6: "The device is shipped with CKSEL = 0010, SUT = 0, and CKDIV8
/// programmed", for 8 MHz from the internal oscillator, divided by 8.
#[test]
fn a_shipped_attiny841_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Tables 6-1 and 6-5: CKSEL selects the clock source. The values without one
/// are reserved.
#[test]
fn cksel_selects_the_clocks_of_table_6_1() {
    let clock = |cksel| board().fuse("CKSEL", cksel).external_clock(12_000_000).starts_at();
    assert_eq!(clock(0b0000), Ok(12_000_000));
    assert_eq!(clock(RC), Ok(8_000_000));
    assert_eq!(clock(ULP), Ok(32_000));
    let watch = |cksel| board().fuse("CKSEL", cksel).crystal(32_768).starts_at();
    assert_eq!(watch(0b0110), Ok(32_768));
    for cksel in [0b0001, 0b0011, 0b0101, 0b0111] {
        let error = clock(cksel).unwrap_err();
        assert!(error.contains("reserved"), "{cksel:04b}: {error}");
    }
}

/// Table 6-2: ULPOSCSEL selects 32, 64, 128, 256 or 512 kHz, and its other
/// values are reserved.
#[test]
fn ulposcsel_selects_the_frequency_of_the_ulp_oscillator() {
    let starts = |ulposcsel| board().fuse("CKSEL", ULP).fuse("ULPOSCSEL", ulposcsel).starts_at();
    let khz = [32, 64, 128, 256, 512];
    for (ulposcsel, khz) in [0b111, 0b110, 0b101, 0b100, 0b011].into_iter().zip(khz) {
        assert_eq!(starts(ulposcsel), Ok(khz * 1000), "{ulposcsel:03b}");
    }
    for ulposcsel in [0b010, 0b001, 0b000] {
        assert!(starts(ulposcsel).unwrap_err().contains("reserved"), "{ulposcsel:03b}");
    }
    // The fuse means nothing for another clock source.
    assert_eq!(board().fuse("ULPOSCSEL", 0).starts_at(), Ok(8_000_000));
}

/// Section 6.2.3: the oscillator that ULPOSCSEL selects the frequency of is
/// that of the watchdog, so that both are off by as much. Table 25-15: to 30 %.
#[test]
fn the_ulp_oscillator_is_as_far_off_as_the_watchdogs() {
    let board = board().param("fWDT", Param::Maximum).unwrap();
    let board = board.fuse("CKSEL", ULP).fuse("ULPOSCSEL", 0b101);
    assert_eq!(board.starts_at(), Ok(4 * 41_600));
}

/// Table 6-5: from a reset, every clock source starts in 14 CK and 16 ms, or
/// 512 cycles of the ultra low power oscillator. SUT = 1 is reserved but for
/// the crystals.
#[test]
fn every_clock_starts_in_14_ck_and_16_ms_from_a_reset() {
    let start_up = |cksel, sut| {
        let config = board().fuse("CKSEL", cksel).fuse("SUT", sut).config;
        config.delay(0, 32_000).map(|delay| (delay.ck, delay.time_out))
    };
    for cksel in [0b0000, RC, ULP, 0b0110].into_iter().chain(0b1000..=0b1111) {
        assert_eq!(start_up(cksel, 0), Ok((14, 512)), "{cksel:04b}");
        let has_two = cksel == 0b0110 || cksel >= 0b1000 && cksel & 1 == 0;
        assert_eq!(start_up(cksel, 1).is_ok(), has_two, "{cksel:04b}");
    }
}

/// Table 6-5, on the chip: 14 cycles of the RC oscillator and 16 ms after VCC
/// has risen.
#[test]
fn a_shipped_chip_starts_16_ms_after_the_supply() {
    let mut mcu = build_for(shipped(), |a| {
        store(a, GPIOR0, 1);
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    let took = mcu.now();
    assert!((Time::from_us(16_000)..Time::from_us(16_100)).contains(&took), "{took:?}");
}

/// Table 6-5: a crystal's range by CKSEL3:1, the highest from 8 MHz on, up to
/// the 16 MHz of the front page.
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

/// The front page: 0 to 16 MHz from 4.5 V.
#[test]
fn an_external_clock_goes_up_to_16_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(config(16_000_000).starts_at(), Ok(16_000_000));
    assert!(config(16_000_001).starts_at().unwrap_err().contains("highest frequency"));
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

/// Section 6.6.2: CLKPR is written within four cycles of the signature. Before
/// that and after it the write changes nothing. Its bit 7, CLKPCE on other
/// chips, "will always read zero".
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
            // 0x3B.
            a.out(0x3B, 17);
            nops(a, 20);
            a.halt();
        });
        driver(&mut mcu, "PB1", Drive::Low);
        step_to(&mut mcu, 1)
    };
    // OUT is the first of the four, after which the interrupt is taken else.
    assert_eq!(taken_after(SIGNATURE), taken_after(0) + 3);
}

/// Table 6-6: the division factors, with the values from 9 on reserved.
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

/// Section 6.6.1: SUT and CKSEL start as the fuses have them, and the others as
/// 0. CKSEL is written after the signature alone.
#[test]
fn clkcr_starts_with_the_fuses() {
    let read = |board: Board| get(&mut idle(board), CLKCR);
    assert_eq!(read(board()), RC);
    assert_eq!(read(board().fuse("CKSEL", ULP)), ULP);
    let crystal = board().crystal(8_000_000).fuse("CKSEL", 0b1110).fuse("SUT", 1);
    assert_eq!(read(crystal), 1 << 4 | 0b1110);
    let mut mcu = idle(board());
    set(&mut mcu, CLKCR, ULP);
    assert_eq!(get(&mut mcu, CLKCR), RC);
}

/// Section 6.6.1: a write of CKSEL enables the oscillator, OSCRDY is set "when
/// oscillator time-out is complete", and CSTR changes to it. Table 6-5 has both
/// oscillators on the chip start in 6 CK.
#[test]
fn clkcr_changes_between_the_oscillators_on_the_chip() {
    let mut mcu = idle(board().fuse("ULPOSCSEL", 0b011));
    unlock_set(&mut mcu, CLKCR, ULP).unwrap();
    // 6 cycles of 512 kHz are 11.7 µs. The clock stays the RC oscillator's.
    let at = mcu.now();
    mcu.advance_to(at + Time::from_us(11)).unwrap();
    assert_eq!((get(&mut mcu, CLKCR), mcu.chip.clock().hz()), (ULP, 8_000_000));
    mcu.advance_to(at + Time::from_us(12)).unwrap();
    assert_eq!((get(&mut mcu, CLKCR), mcu.chip.clock().hz()), (OSCRDY | ULP, 8_000_000));
    unlock_set(&mut mcu, CLKCR, CSTR | ULP).unwrap();
    mcu.advance_to(at + Time::from_us(30)).unwrap();
    assert_eq!((get(&mut mcu, CLKCR), mcu.chip.clock().hz()), (OSCRDY | ULP, 512_000));
    // And back.
    unlock_set(&mut mcu, CLKCR, RC).unwrap();
    mcu.advance_to(at + Time::from_us(50)).unwrap();
    unlock_set(&mut mcu, CLKCR, CSTR | RC).unwrap();
    mcu.advance_to(at + Time::from_us(70)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
}

/// Section 6.6.1 leaves these open, or the model does.
#[test]
fn what_clkcr_leaves_open_faults() {
    let result = |value: u8, is_open: bool| {
        let mut mcu = idle(board());
        if is_open { unlock_set(&mut mcu, CLKCR, value) } else { write(&mut mcu, CLKCR, value) }
    };
    let open = |what| Err(undefined("SYSTEM", what));
    let unmodelled = |what| Err(unmodelled("SYSTEM", what));
    assert_eq!(result(CSTR | RC, false), open("a write of CSTR without CCP (CLKCR)"));
    let not_ready = "a change to an oscillator that is not ready (CLKCR CSTR)";
    assert_eq!(result(CSTR | ULP, true), open(not_ready));
    let reserved = "a reserved clock source or start-up time (CLKCR CKSEL, SUT)";
    assert_eq!(result(0b0011, true), open(reserved));
    assert_eq!(result(1 << 4 | ULP, true), open(reserved));
    let output = "the clock output (CLKCR CKOUTC)";
    assert_eq!(result(1 << 5 | RC, true), unmodelled(output));
    let external = "a change of the clock source to or from one on XTAL1 (CLKCR CKSEL)";
    assert_eq!(result(0b0000, true), unmodelled(external));
    assert_eq!(result(0b1111, true), unmodelled(external));
}

/// Section 6.6.1: "The SUT fuse is loaded to the SUT bit when the device is
/// powered up or has been reset", and so is CKSEL.
#[test]
fn a_reset_takes_clkcr_back_to_the_fuses() {
    let mut mcu = idle(board());
    let reset = driver(&mut mcu, "PB3", Drive::High);
    unlock_set(&mut mcu, CLKCR, ULP).unwrap();
    mcu.advance_to(Time::from_ms(1)).unwrap();
    unlock_set(&mut mcu, CLKCR, CSTR | ULP).unwrap();
    mcu.advance_to(Time::from_ms(2)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 32_000);
    mcu.drive(reset, Drive::Low);
    mcu.advance_to(Time::from_ms(3)).unwrap();
    mcu.drive(reset, Drive::High);
    mcu.advance_to(Time::from_ms(30)).unwrap();
    assert_eq!((get(&mut mcu, CLKCR), mcu.chip.clock().hz()), (RC, 8_000_000));
}

/// Section 10.1: PORTx drives its pins where DDRx has them be outputs. Table
/// 10-5: port B has four pins, of which PB3 is RESET.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = idle(board());
    for (addr, value) in [(DDRA, 0xFF), (PORTA, 0b1010_0110), (DDRB, 0b0111), (PORTB, 0b0101)] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    for (port, bits, value) in [('A', 8, 0b1010_0110), ('B', 3, 0b0101)] {
        for bit in 0..bits {
            let expected = if value & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
}

/// Table 10-1: PUExn alone has the pull-up of an input, whatever PORTxn is.
#[test]
fn puex_has_the_pull_ups_and_not_portx() {
    let mut mcu = idle(board());
    set(&mut mcu, PORTA, 0b0011);
    set(&mut mcu, PUEA, 0b0101);
    set(&mut mcu, PUEB, 0b0100);
    set(&mut mcu, PORTB, 0b0010);
    mcu.run(4).unwrap();
    let levels = ["PA0", "PA1", "PA2", "PA3", "PB1", "PB2"].map(|pin| level(&mcu, pin));
    let (up, open) = (Level::High, Level::Floating);
    assert_eq!(levels, [up, open, up, open, open, up]);
    assert_eq!((get(&mut mcu, PUEA), get(&mut mcu, PUEB)), (0b0101, 0b0100));
    // Without the pull-ups the others float, which is a finding to read.
    set(&mut mcu, PORTA, 0);
    set(&mut mcu, PUEA, 0xFF);
    mcu.run(4).unwrap();
    assert_eq!(get(&mut mcu, PINA), 0xFF);
}

/// Table 10-1: with DDxn and PUExn set and PORTxn clear, the output is low
/// against its own pull-up.
#[test]
fn an_output_overcomes_its_own_pull_up() {
    let mut mcu = idle(board());
    set(&mut mcu, PUEA, 0b11);
    set(&mut mcu, PORTA, 0b10);
    set(&mut mcu, DDRA, 0b11);
    mcu.run(4).unwrap();
    assert_eq!([level(&mcu, "PA0"), level(&mcu, "PA1")], [Level::Low, Level::High]);
}

/// Section 10.2.2: a one written to PINxn toggles PORTxn, and leaves the
/// pull-up as it is.
#[test]
fn pinx_toggles_portx() {
    let mut mcu = idle(board());
    set(&mut mcu, PORTA, 0b0011);
    set(&mut mcu, PINA, 0b0110);
    set(&mut mcu, PINB, 0b0001);
    assert_eq!((get(&mut mcu, PORTA), get(&mut mcu, PORTB)), (0b0101, 0b0001));
    assert_eq!((get(&mut mcu, PUEA), get(&mut mcu, PUEB)), (0, 0));
}

/// Section 10.2.3 and figure 10-3: with BBMx, "switching the DDRxn bit from
/// input to output introduces an immediate tri-state period lasting one system
/// clock cycle". Section 10.4.1: BBMA is bit 0 and BBMB bit 1.
#[test]
fn break_before_make_floats_a_pin_for_a_cycle_before_it_drives() {
    let floats_for = |portcr: u8, name: &str| -> Vec<Time> {
        let mut mcu = build_for(board(), |a| {
            store(a, PORTCR, portcr);
            for addr in [PORTA, PUEA, PORTB, PUEB] {
                store(a, addr, 1);
            }
            nops(a, 5);
            store(a, DDRA, 1);
            store(a, DDRB, 1);
            nops(a, 5);
            a.lds(20, PORTCR).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], portcr);
        let history = mcu.nets().history(mcu.pad(name).unwrap());
        // The first level is the one before the program.
        let pairs = history[1..].windows(2);
        pairs.filter(|w| w[0].1 == Level::Floating).map(|w| w[1].0 - w[0].0).collect()
    };
    let cycle = Time::from_ns(125);
    assert_eq!((floats_for(0b01, "PA0"), floats_for(0b10, "PA0")), (vec![cycle], vec![]));
    assert_eq!((floats_for(0b01, "PB0"), floats_for(0b10, "PB0")), (vec![], vec![cycle]));
}

/// Sections 7.4.1 and 9.3.1 have the bits of MCUCR. The others are reserved
/// "and will always read zero". PRR has all eight, section 7.4.2, and GIMSK
/// INT0, PCIE1 and PCIE0 in bits 6 to 4.
#[test]
fn mcucr_prr_and_gimsk_have_the_bits_of_their_sections() {
    let mut mcu = idle(board());
    driver(&mut mcu, "PB1", Drive::High);
    for (addr, bits) in [(MCUCR, 0b0011_1011), (GIMSK, 0b0111_0000), (PRR, 0xFF)] {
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
/// sleep mode, and an edge on INT0 only from idle mode. INT0 is on XTAL2, so
/// that standby mode, which is for a crystal, has no INT0.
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
    }
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN] {
        assert_eq!(woken(board(), SE | mode | falling, "PB1", int0), mode == 0, "{mode:#x}");
        // A level has to be held until the chip is awake, and then interrupts
        // again and again: section 9.2.1.
        let (mut mcu, pin) = asleep(board(), SE | mode, "PB1", int0);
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
            store(a, TIMSK0, 1);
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
    step_to(&mut mcu, 2);
    mcu.now() - at
}

/// Table 6-5: from power-down the RC oscillator starts in 6 CK, and a crystal
/// in 258, 1K or 16K CK as CKSEL0 and SUT select. Section 7.1.4: "From Standby
/// mode, the device wakes up in six clock cycles."
#[test]
fn a_crystal_wakes_after_the_cycles_of_table_6_5() {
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

/// Table 6-5: the low-frequency crystal oscillator takes 1K CK with SUT 0 and
/// 32K CK with SUT 1.
#[test]
fn a_watch_crystal_wakes_after_1k_or_32k_cycles() {
    for (sut, ck) in [(0, 1024), (1, 32 * 1024)] {
        let board = board().crystal(32_768).fuse("CKSEL", 0b0110).fuse("SUT", sut);
        let mut mcu = interrupted(board, |a| {
            store(a, PCMSK0, 1 << 7);
            store(a, GIMSK, PCIE0);
            store(a, MCUCR, SE | POWER_DOWN);
            a.sei().sleep().halt();
        });
        let pin = driver(&mut mcu, "PA7", Drive::High);
        mcu.advance_to(Time::from_ms(10)).unwrap();
        assert!(mcu.cpu.sleeping);
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 2);
        let took = (mcu.now() - at).as_ps() / 30_517_578;
        assert!((ck..ck + 24).contains(&took), "{took} for {ck}");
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

/// Table 25-19: BODLEVEL 111 and 110 have the detector reset the chip below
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

/// Note 2 of table 6-5: "When BOD has been disabled by software, the wake-up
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
    let pin = driver(&mut mcu, "PB1", Drive::High);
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

/// Sections 9.3.3 to 9.3.5: a change of a pin that PCMSK0 has sets PCIF0, and
/// of one that PCMSK1 has PCIF1. They have eight and four bits, which start as
/// 0.
#[test]
fn a_pin_change_sets_its_groups_flag_in_gifr() {
    let mut mcu = idle(board());
    assert_eq!((get(&mut mcu, PCMSK0), get(&mut mcu, PCMSK1)), (0, 0));
    set(&mut mcu, PCMSK0, 0xFF);
    set(&mut mcu, PCMSK1, 0xFF);
    assert_eq!((get(&mut mcu, PCMSK0), get(&mut mcu, PCMSK1)), (0xFF, 0x0F));
    for (name, mask, bit, flag) in
        [("PA0", PCMSK0, 0, PCIE0), ("PA7", PCMSK0, 7, PCIE0), ("PB2", PCMSK1, 2, PCIE1)]
    {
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

/// Section 13.3.1: with TSM the prescaler's reset is held, "hence keeping the
/// prescaler in the reset state", for the three timers, which share it.
#[test]
fn tsm_in_gtccr_halts_the_three_timers() {
    let mut mcu = idle(board());
    set(&mut mcu, GTCCR, 0b1000_0001);
    for control in [TCCR0B, TCCR1B, TCCR2B] {
        set(&mut mcu, control, 0b010);
    }
    let counts = |mcu: &mut Standalone| [TCNT0, TCNT1L, TCNT2L].map(|addr| get(mcu, addr));
    mcu.run(80).unwrap();
    assert_eq!((counts(&mut mcu), get(&mut mcu, GTCCR)), ([0; 3], 0b1000_0001));
    set(&mut mcu, GTCCR, 0);
    mcu.run(80).unwrap();
    let [first, second, third] = counts(&mut mcu);
    assert!(first >= 9);
    assert_eq!([second, third], [first; 2]);
}

/// Table 12-8 has Timer/Counter2's CS2 as Timer/Counter1's: 110 counts the
/// falling edges on T2, which is PA5 (table 10-3).
#[test]
fn timer_2_counts_the_edges_on_pa5() {
    let mut mcu = idle(board());
    let t2 = driver(&mut mcu, "PA5", Drive::High);
    set(&mut mcu, TCCR2B, 0b110);
    mcu.run(10).unwrap();
    for _ in 0..4 {
        for drive in [Drive::Low, Drive::High] {
            mcu.drive(t2, drive);
            mcu.run(10).unwrap();
        }
    }
    assert_eq!((get(&mut mcu, TCNT2L), get(&mut mcu, TCNT2H)), (4, 0));
}

/// Section 12.6: an edge on ICP2, PB2 (table 10-5), captures Timer/Counter2 in
/// ICR2. Table 9-1 has it take vector 17.
#[test]
fn an_edge_on_pb2_captures_timer_2() {
    let mut mcu = interrupted(board(), |a| {
        store(a, TIMSK2, 1 << 5);
        store(a, TCNT2H, 0x12);
        store(a, TCNT2L, 0);
        store(a, TCCR2B, 1);
        a.sei();
        let done = a.here();
        a.nop().rjmp(done);
    });
    let icp2 = driver(&mut mcu, "PB2", Drive::High);
    mcu.run(60).unwrap();
    mcu.drive(icp2, Drive::Low);
    step_to(&mut mcu, 16);
    let low = get(&mut mcu, ICR2L);
    assert!((20..80).contains(&low), "{low}");
    assert_eq!(get(&mut mcu, ICR2L + 1), 0x12);
}

/// Section 5.3: a byte written to the last address of the EEPROM's 512 reads
/// back. Table 5-4: erase and write take 3.4 ms. EE_RDY is vector 15.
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

/// Table 8-5: WDP3:0 select 512 cycles of the 32 kHz oscillator, 16 ms, up to
/// 256K, 8 s. Table 9-1: the interrupt takes vector 5.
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
            if mcu.cpu.pc == 4 {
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
        (7, 0xA5),
        (6, UCSR1A),
        (5, UCSR0A),
        (4, SPCR),
        (3, TCNT2L),
        (2, TCNT1L),
        (1, TCNT0),
        (0, 0x25),
    ];
    for (bit, _) in registers {
        // The TWI has no model.
        for (other, addr) in registers.into_iter().filter(|&(other, _)| other != 7) {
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

/// SPMCSR's PGERS, PGWRT and RSIG, section 22.5.1.
const PGERS: u8 = 1 << 1;
const PGWRT: u8 = 1 << 2;
const RSIG: u8 = 1 << 5;

/// Section 22.4.2: a page has 8 words, and "the page erase command erases four
/// pages": the block of 32 words that Z points into.
#[test]
fn spm_erases_four_pages_and_writes_one() {
    let mcu = programmed(|a| {
        // A word in each of the pages from 0x810 to 0x860, in bytes. Those from
        // 0x840 to 0x870 are a block of four.
        for page in (0x810..=0x860).step_by(16) {
            spm(a, 0, page, 0);
            spm(a, PGWRT, page, 0);
        }
        // An erase through the block's second page.
        spm(a, PGERS, 0x850 + 6, 0);
        // The last word of a page.
        spm(a, 0, 0x87E, 0x1234);
        spm(a, PGWRT, 0x870, 0);
    });
    let mcu = mcu.unwrap();
    let words = |page: u32| mcu.mem.flash_word(page / 2).unwrap();
    let firsts = [0x810, 0x820, 0x830, 0x840, 0x850, 0x860].map(words);
    assert_eq!(firsts, [0, 0, 0, 0xFFFF, 0xFFFF, 0xFFFF]);
    assert_eq!(words(0x87E), 0x1234);
}

/// Table 23-6: the device signature imprint table, which LPM reads after RSIG,
/// has the calibration of the 8 MHz oscillator at 1. Section 23.3.1 has the
/// signature in it too, which the model has where other chips do.
#[test]
fn the_imprint_table_has_the_signature_and_osccal0s_calibration() {
    let read = |at: u8| {
        let mcu = programmed(|a| {
            a.ldi(30, at).ldi(31, 0).ldi(16, RSIG | 1).out(SPMCSR - 0x20, 16).word(0x9004);
        });
        mcu.map(|mut mcu| (mcu.cpu.r[0], get(&mut mcu, OSCCAL0)))
    };
    assert_eq!(read(1), Ok((0x55, 0x55)));
    assert_eq!([0, 2, 4].map(|at| read(at).unwrap().0), [0x1E, 0x93, 0x15]);
    // The lot number, the wafer and the coordinates.
    for at in (0x0E..=0x13).chain(0x15..=0x17) {
        assert!(read(at).is_ok(), "{at:#x}");
    }
    let what = "a read of the calibration data of the 32 kHz oscillator or of the temperature \
                sensor";
    for at in [0x07, 0x2C, 0x2D] {
        assert_eq!(read(at), Err(in_attiny841(ComponentFault::Unmodelled { what })), "{at:#x}");
    }
    // Reserved.
    for at in [0x06, 0x08, 0x14, 0x18] {
        assert!(read(at).is_err(), "{at:#x}");
    }
}

/// What has no model faults, naming the register: the TWI, the USARTs' start
/// frame detection, high drive, debugWIRE and the calibration of the 32 kHz
/// oscillator and for the temperature.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, name) in [
        (0x47, "DWDR"),
        (0x6A, "PHDE"),
        (0x75, "OSCTCAL0A"),
        (0x76, "OSCTCAL0B"),
        (0x77, "OSCCAL1"),
        (0x83, "UCSR0D"),
        (0x93, "UCSR1D"),
        (0xA0, "TWSD"),
        (0xA5, "TWSCRA"),
        (0x46, "a reserved I/O register"),
    ] {
        let Err(Fault::Component { fault: ComponentFault::Unmodelled { what }, .. }) =
            mcu.read(address, Size::Byte)
        else {
            panic!("{address:#x} has a model")
        };
        assert!(what.contains(name), "{address:#x}: {what}");
    }
}

/// Section 18.6: USART0 sends a byte on PA1, and USART1 on PA5. Table 9-1:
/// their receivers take vectors 23 and 27.
#[test]
fn a_usart_receives_what_the_other_sends() {
    for (from, to, txd, rxd, vector) in
        [(0x80, 0x90, "PA1", "PA4", 26), (0x90, 0x80, "PA5", "PA2", 22)]
    {
        let mut mcu = interrupted(board(), |a| {
            // UBRRnL, UCSRnB and UDRn, from the address of UDRn.
            store(a, from + 1, 3);
            store(a, to + 1, 3);
            store(a, to + 5, 1 << 7 | 1 << 4);
            store(a, from + 5, 1 << 3);
            store(a, from, 0xC5);
            a.sei();
            let done = a.here();
            a.nop().rjmp(done);
        });
        // The comparator on PA1 would read the wire while it floats. The
        // program is slow, and the wire there before the first bit: ACD of
        // ACSR0A.
        set(&mut mcu, 0x2A, 1 << 7);
        mcu.run(2).unwrap();
        let ends = [txd, rxd].map(|pin| mcu.pad(pin).unwrap());
        let resistance = Resistance::from_ohms(100);
        let mut wire = mcu.sim.component_build("R1", None);
        wire.element_add(Element::Resistor { ends, resistance });
        step_to(&mut mcu, vector);
        assert_eq!(get(&mut mcu, to), 0xC5, "{txd} to {rxd}");
    }
}

/// Section 8.2.2: a low level on RESET, PB3, resets the chip, longer than tRST
/// of table 25-17.
#[test]
fn a_low_level_on_pb3_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PB3", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 8.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Table 25-13: 0.6 V at 10 mA for a pin of standard sink strength, or 60 Ω,
/// at 20 mA for PA5 and PA7, or 30 Ω, and at 2 mA for PB3, or 300 Ω, which is
/// an output with RSTDISBL programmed.
#[test]
fn the_pins_sink_as_strongly_as_table_25_13_has_them() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRB, 0b1100);
        store(a, DDRA, 0xFF);
        a.halt();
    });
    let rails = mcu.rails;
    for (pin, ohms) in [("PB3", 300.0), ("PB2", 60.0), ("PA6", 60.0), ("PA5", 30.0), ("PA7", 30.0)]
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
