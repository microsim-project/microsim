//! The ATtiny828 at its pins, from doc8371A. The ADC and the comparator are in
//! `adc/tests/attiny828.rs`, the output compare pin multiplexer in
//! `tocpm/tests.rs`.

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

// The registers' addresses in data memory, chapter 26.
const PINA: u16 = 0x20;
const DDRA: u16 = 0x21;
const PUEA: u16 = 0x23;
const PIND: u16 = 0x2C;
const DDRD: u16 = 0x2D;
const PORTD: u16 = 0x2E;
const PUED: u16 = 0x2F;
const PCIFR: u16 = 0x3B;
const EIFR: u16 = 0x3C;
const EIMSK: u16 = 0x3D;
const EECR: u16 = 0x3F;
const EEDR: u16 = 0x40;
const EEARL: u16 = 0x41;
const GTCCR: u16 = 0x43;
const TCCR0B: u16 = 0x45;
const TCNT0: u16 = 0x46;
const SPCR: u16 = 0x4C;
const SPSR: u16 = 0x4D;
const SPDR: u16 = 0x4E;
const SMCR: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const CCP: u16 = 0x56;
const SPMCSR: u16 = 0x57;
const SPL: u16 = 0x5D;
const SPH: u16 = 0x5E;
const WDTCSR: u16 = 0x60;
const CLKPR: u16 = 0x61;
const PRR: u16 = 0x64;
const OSCCAL0: u16 = 0x66;
const PCICR: u16 = 0x68;
const EICRA: u16 = 0x69;
const PCMSK0: u16 = 0x6B;
const PCMSK3: u16 = 0x73;
const TIMSK0: u16 = 0x6E;
const TIMSK1: u16 = 0x6F;
const TCCR1B: u16 = 0x81;
const TCNT1L: u16 = 0x84;
const ICR1L: u16 = 0x86;
const TWSCRA: u16 = 0xB8;
const TWSCRB: u16 = 0xB9;
const UCSRA: u16 = 0xC0;
const UCSRB: u16 = 0xC1;
const UCSRD: u16 = 0xC3;
const UBRRL: u16 = 0xC4;
const UDR: u16 = 0xC6;

/// The signature of table 1.
const SIGNATURE: u8 = 0xD8;

/// SE of SMCR, and SM1:0 of each mode, section 7.4.1 and table 10.
const SE: u8 = 1 << 0;
const ADC_NOISE_REDUCTION: u8 = 0b01 << 1;
const POWER_DOWN: u8 = 0b10 << 1;

/// CKSEL of the clock sources, table 6.
const RC: u8 = 0b10;
const ULP: u8 = 0b11;

// WDTCSR's, section 8.5.2.
const WDIE: u8 = 1 << 6;
const WDE: u8 = 1 << 3;

/// IVSEL of MCUCR, section 9.3.1.
const IVSEL: u8 = 1 << 1;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny828 as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator. That and the ultra low power oscillator run at their nominal
/// frequencies.
fn board() -> Board {
    shipped().unprogram("CKDIV8").skip_start_up()
}

/// One as it is shipped, with the same oscillators.
fn shipped() -> Board {
    Board::new(device()).param("fWDT", Param::Typical).unwrap()
}

/// The fault a run stops with where U1, the ATtiny828 under test, faults with
/// `fault`.
fn in_attiny828(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// The fault of its peripheral `peripheral` for `what`, which the datasheet
/// does not define.
fn undefined(peripheral: &str, what: &'static str) -> Fault {
    in_attiny828(in_peripheral(peripheral, PeripheralFault::Undefined { what }))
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

/// A chip on `board` with a vector table, table 16: a word for each of the 26
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 26 {
            a.rjmp(HANDLER);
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

/// Section 28.1 has the parts, and tables 2 to 4 the memories.
#[test]
fn every_part_of_the_attiny828_is_built_from_its_description() {
    let chip = description().unwrap();
    assert_eq!(chip.parts.len(), 4);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 27, the instruction set summary, has no multiply instructions, and
/// RJMP and RCALL, but neither JMP nor CALL.
#[test]
fn the_attiny828_has_no_multiply_instructions_and_neither_jmp_nor_call() {
    assert!(!device().multiply());
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny828(fault)));
    }
}

/// Table 16 has the vectors, counted from 0 here as the core counts them, and
/// tables 21, 23, 25 and 27 the pins.
#[test]
fn the_models_have_the_attiny828s_vectors_and_pins() {
    let pa = |bit| pin('A', bit);
    let pc = |bit| pin('C', bit);
    let pd = |bit| pin('D', bit);
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(3), Some(4), Some(5), Some(6)] };
                expected.int[..2].copy_from_slice(&[Some(1), Some(2)]);
                assert_eq!(*vectors, expected);
                assert_eq!(int[..3], [Some(pc(1)), Some(pc(2)), None]);
                let pins = (0..28).map(|n| (n, pin(['A', 'B', 'C', 'D'][n / 8], (n % 8) as u8)));
                let pins: Vec<_> = pins.map(|(n, pin)| (n as u32, pin)).collect();
                assert_eq!(*pcint, pins);
                assert!(!general);
            }
            Model::Timer8 { vectors, t, outputs, tosc, .. } => {
                assert_eq!(*vectors, timer8::Vectors { compa: 12, compb: Some(13), ovf: 14 });
                // The outputs go through the multiplexer.
                assert_eq!((*t, *outputs, *tosc), (Some(pc(5)), [None; 2], None));
            }
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                let expected =
                    timer16::Vectors { capt: 8, compa: 9, compb: 10, compc: None, ovf: 11 };
                assert_eq!(*vectors, expected);
                assert_eq!((*channels, *icp, *t), (2, pc(5), Some(pc(7))));
                assert_eq!(*outputs, [None; 3]);
            }
            Model::Tocpm { pins, .. } => assert_eq!(*pins, std::array::from_fn(|n| pc(n as u8))),
            Model::Usart { vectors, start, txd, rxd, alternative, xck, flow, .. } => {
                assert_eq!(*vectors, usart::Vectors { rx: 17, udre: 18, tx: 19 });
                assert_eq!(*start, Some(16));
                assert_eq!([*txd, *rxd, *xck], [pc(3), pc(2), pc(0)]);
                assert!(alternative.is_none() && flow.is_none());
            }
            Model::Spi { vector, ss, sck, mosi, miso, alternative, .. } => {
                assert_eq!(*vector, 15);
                assert_eq!([*ss, *sck, *mosi, *miso], [pc(0), pd(3), pd(0), pd(1)]);
                assert!(alternative.is_none());
            }
            Model::Eeprom { vector, size, .. } => assert_eq!((*vector, *size), (21, 256)),
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (7, wdt::Kind::Protected));
            }
            Model::Adc { vector, kind, inputs, comparator, second, ain, aref, .. } => {
                assert_eq!((*vector, *comparator, *second), (20, 22, None));
                assert_eq!(*kind, adc::Kind::Attiny828);
                let channels = (0..28).map(|n| pin(['A', 'B', 'C', 'D'][n / 8], (n % 8) as u8));
                let channels = channels.map(|pin| Some(SignalPin::Port(pin)));
                assert_eq!(*inputs, Vec::from_iter(channels));
                assert_eq!((ain, *aref), (&vec![pa(1), pa(2)], None));
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words, flash.erase_pages), (32, 0x1000, 1));
                let sections = Sections::Two { rww_words: 0xC00, lock_bits: 0x3F, vector: 24 };
                assert_eq!(flash.sections, sections);
            }
            Model::System { clkcr, clock_switch, .. } => {
                assert_eq!((*clkcr, *clock_switch), (None, false));
            }
            Model::TwiSlave { vector, scl, sda, has_twhnm, .. } => {
                assert_eq!((*vector, *scl, *sda, *has_twhnm), (23, pd(3), pd(0), false));
            }
            Model::Gpior { .. } | Model::Ccp { .. } | Model::Gtccr { .. } => {}
            other => panic!("{other:?}"),
        }
    }
    let mut expected = Vec::from([
        "EXINT", "EEPROM", "ADC", "TC0", "TC1", "TOCPM", "USART0", "SPI", "WDT", "SYSTEM", "GPIOR",
        "CCP", "SPM", "GTCCR", "TWI",
    ]);
    names.sort_unstable();
    expected.sort_unstable();
    assert_eq!(names, expected);
}

/// Table 27: RESET is PD2. Table 25: the external clock comes in on PC6, and
/// the chip has no crystal oscillator.
#[test]
fn reset_is_on_pd2_and_the_clock_input_on_pc6() {
    assert_eq!(device().reset_pin, Some(SignalPin::Port(pin('D', 2))));
    assert_eq!((device().xtal1, device().xtal2), (SignalPin::Port(pin('C', 6)), None));
}

/// Section 6.2.4: the chip is shipped with the internal 8 MHz oscillator and
/// CKDIV8 programmed, for 1 MHz.
#[test]
fn a_shipped_attiny828_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6: CKSEL selects the external clock, whatever its lower bit is, the
/// 8 MHz or the 32 kHz oscillator.
#[test]
fn cksel_selects_the_clocks_of_table_6() {
    let clock = |cksel| board().fuse("CKSEL", cksel).external_clock(12_000_000).starts_at();
    let hz = [Ok(12_000_000), Ok(12_000_000), Ok(8_000_000), Ok(32_000)];
    assert_eq!([0b00, 0b01, RC, ULP].map(clock), hz);
}

/// The 32 kHz oscillator is the watchdog's, so that both are off by as much.
#[test]
fn the_ulp_oscillator_is_as_far_off_as_the_watchdogs() {
    let slow = Board::new(device()).param("fWDT", Param::Minimum).unwrap();
    let slow = slow.unprogram("CKDIV8").fuse("CKSEL", ULP).starts_at().unwrap();
    assert!(slow < 32_000, "{slow} Hz");
}

/// The front page and figure 101: 0 to 20 MHz from 4.5 V. Table 106 has an
/// external clock of no more than 12 MHz.
#[test]
fn an_external_clock_goes_up_to_20_mhz() {
    let config = |hz| board().fuse("CKSEL", 0).external_clock(hz);
    assert_eq!(config(20_000_000).starts_at(), Ok(20_000_000));
    assert!(config(20_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Table 7: every clock source starts in 20 CK from a reset, and SUT adds
/// nothing, 4 ms or 64 ms, or 128 or 2048 cycles of the 32 kHz oscillator. Note
/// 5: "At least 4ms when reset is disabled", for the internal oscillators.
#[test]
fn sut_selects_the_start_up_times_of_table_7() {
    let start_up = |board: Board, cksel, sut| {
        let config = board.fuse("CKSEL", cksel).fuse("SUT", sut).config;
        config.delay(0, 32_000).map(|delay| (delay.ck, delay.time_out))
    };
    for cksel in [0b00, 0b01, RC, ULP] {
        let times = [0b00, 0b01, 0b10, 0b11].map(|sut| start_up(board(), cksel, sut).unwrap());
        assert_eq!(times, [(20, 0), (20, 128), (20, 2048), (20, 2048)], "{cksel:02b}");
        let least = if cksel < RC { 0 } else { 128 };
        let disabled = [0b00, 0b01, 0b10]
            .map(|sut| start_up(board().program("RSTDISBL"), cksel, sut).unwrap());
        assert_eq!(disabled, [(20, least), (20, 128), (20, 2048)], "{cksel:02b}");
    }
}

/// Table 7, on the chip as shipped with SUT 10: 20 cycles of the RC oscillator
/// and 64 ms after VCC has risen.
#[test]
fn a_shipped_chip_starts_64_ms_after_the_supply() {
    let mut mcu = build_for(shipped(), |a| {
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    let took = mcu.now();
    assert!((Time::from_ms(64)..Time::from_us(64_100)).contains(&took), "{took:?}");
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

/// Sections 4.8.1 and 6.6.1: CLKPR is written within four cycles of the
/// signature in CCP. Before that and after it the write changes nothing.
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

/// Section 9.3.1: "Write the required signature to the CCP register" and
/// "Within four instruction cycles, write the desired value to IVSEL". The
/// other bits of MCUCR "will always read zero".
#[test]
fn ccp_opens_ivsel_for_four_cycles() {
    let after = |signature: u8, cycles: usize| {
        let mut mcu = build_for(board(), |a| {
            a.ldi(17, 0xFF).ldi(16, signature).sts(CCP, 16);
            nops(a, cycles);
            a.sts(MCUCR, 17).lds(20, MCUCR).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.cpu.r[20]
    };
    assert_eq!([0, 2, 3].map(|cycles| after(SIGNATURE, cycles)), [IVSEL, IVSEL, 0]);
    assert_eq!(after(0, 0), 0);
}

/// Section 9.3.1: with IVSEL set the vectors are "moved to the beginning of the
/// boot loader section", which BOOTSZ gives (table 82).
#[test]
fn ivsel_moves_the_vectors_to_the_boot_loader_section() {
    for (bootsz, start) in [(0b00, 0xC00), (0b01, 0xE00), (0b10, 0xF00), (0b11, 0xF80)] {
        for (ivsel, vector) in [(IVSEL, start + 1), (0, 1)] {
            let mut mcu = build_for(board().fuse("BOOTSZ", bootsz), |a| {
                protected(a, MCUCR, IVSEL);
                protected(a, MCUCR, ivsel);
                store(a, EIMSK, 1);
                a.sei();
                forever(a);
            });
            driver(&mut mcu, "PC1", Drive::Low);
            let mut steps = 0;
            while mcu.cpu.pc != vector {
                mcu.step().unwrap();
                steps += 1;
                assert!(steps < 50, "BOOTSZ {bootsz:02b}, IVSEL {ivsel}: {:#x}", mcu.cpu.pc);
            }
        }
    }
}

/// Table 82: with BOOTRST programmed the chip starts from the boot loader
/// section.
#[test]
fn bootrst_starts_the_chip_from_the_boot_loader_section() {
    for (bootsz, start) in [(0b00, 0xC00), (0b01, 0xE00), (0b10, 0xF00), (0b11, 0xF80)] {
        let mcu = idle(board().program("BOOTRST").fuse("BOOTSZ", bootsz));
        assert_eq!(mcu.cpu.pc, start, "{bootsz:02b}");
    }
}

/// Section 10.1: PORTx drives its pins where DDRx has them be outputs. Sections
/// 10.4.2 to 10.4.17: port D has four pins, of which PD2 is RESET, and its
/// registers' other bits read as zero.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = idle(board());
    for (pinx, port) in [(0x20, 'A'), (0x24, 'B'), (0x28, 'C'), (PIND, 'D')] {
        set(&mut mcu, pinx + 1, 0xFF);
        set(&mut mcu, pinx + 2, 0b1010_1001);
        mcu.run(4).unwrap();
        for bit in (0..8).filter(|&bit| port != 'D' || matches!(bit, 0 | 1 | 3)) {
            let expected = if 0b1010_1001 & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
    assert_eq!([DDRD, PORTD, PIND].map(|addr| get(&mut mcu, addr) & 0xF0), [0; 3]);
}

/// Table 19: PUExn alone has the pull-up, whatever PORTxn is.
#[test]
fn puex_has_the_pull_ups_and_not_portx() {
    let mut mcu = idle(board());
    set(&mut mcu, PORTD, 0b0011);
    set(&mut mcu, PUED, 0b1001);
    mcu.run(4).unwrap();
    let levels = ["PD0", "PD1", "PD3"].map(|pin| level(&mcu, pin));
    assert_eq!(levels, [Level::High, Level::Floating, Level::High]);
    set(&mut mcu, PUEA, 0xFF);
    mcu.run(4).unwrap();
    assert_eq!((get(&mut mcu, PINA), get(&mut mcu, DDRA)), (0xFF, 0));
}

/// Sections 7.4.1, 7.4.2, 9.3.7 and 9.3.8 have the bits of SMCR, PRR, EIMSK and
/// PCICR. The others are reserved "and will always read zero".
#[test]
fn smcr_prr_eimsk_and_pcicr_have_the_bits_of_their_sections() {
    let mut mcu = idle(board());
    for pin in ["PC1", "PC2"] {
        driver(&mut mcu, pin, Drive::High);
    }
    for (addr, bits) in [(SMCR, 0b0111), (PRR, 0b1010_1111), (EIMSK, 0b11), (PCICR, 0b1111)] {
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
        set(&mut mcu, addr, 0xFF);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
        set(&mut mcu, addr, 0);
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
    }
}

/// Section 7.4.2: the bits of PRR stop the clocks of their peripherals, whose
/// "associated registers can not be read or written" (section 7.2).
#[test]
fn prr_shuts_each_peripheral_down() {
    let registers = [(7, TWSCRA), (5, TCNT0), (3, TCNT1L), (2, SPCR), (1, UCSRA), (0, 0x7A)];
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

/// A chip that sleeps with `smcr` in SMCR, and the pin `wake`, which is high.
/// `setup` enables an interrupt.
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
fn woken(smcr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let (mut mcu, pin) = asleep(board(), smcr, wake, setup);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late).unwrap();
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    !mcu.cpu.sleeping
}

/// Table 9: a pin change and a low level on INT0 wake the chip from every sleep
/// mode, and an edge on INT0 only from idle mode. Section 9.2.1 has it so for
/// INT1 too, which the table leaves out.
#[test]
fn the_external_interrupts_wake_the_chip_as_in_table_9() {
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN] {
        for (group, name, bit) in [(0, "PA7", 7), (1, "PB0", 0), (2, "PC4", 4), (3, "PD1", 1)] {
            let mask = [0x6B, 0x6C, 0x6D, PCMSK3][group];
            let wakes = woken(SE | mode, name, |a| {
                store(a, mask, 1 << bit);
                store(a, PCICR, 1 << group);
            });
            assert!(wakes, "{name}, {mode:#x}");
        }
        for (n, name) in [(0, "PC1"), (1, "PC2")] {
            let falling = woken(SE | mode, name, |a| {
                store(a, EICRA, 0b10 << (2 * n));
                store(a, EIMSK, 1 << n);
            });
            assert_eq!(falling, mode == 0, "INT{n}, {mode:#x}");
            // A level has to be held until the chip is awake.
            let (mut mcu, pin) = asleep(board(), SE | mode, name, |a| store(a, EIMSK, 1 << n));
            mcu.drive(pin, Drive::Low);
            step_to(&mut mcu, HANDLER);
        }
    }
}

/// Table 9: Timer/Counter0 wakes the chip from idle mode alone, and the
/// watchdog from every mode.
#[test]
fn the_watchdog_and_the_timer_wake_the_chip_as_in_table_9() {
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
        assert!(wakes(|a| store(a, WDTCSR, WDIE)), "{mode:#x}");
        let timer = wakes(|a| {
            store(a, TIMSK0, 1);
            store(a, TCCR0B, 0b101);
        });
        assert_eq!(timer, mode == 0, "{mode:#x}");
    }
}

/// Table 10: SM1:0 of 11 is reserved.
#[test]
fn the_reserved_sleep_mode_faults() {
    let mut mcu = build_for(board(), |a| {
        store(a, SMCR, SE | 0b11 << 1);
        a.sleep().halt();
    });
    assert!(mcu.run(100).is_err());
}

/// Table 7: from power-down the chip starts in 6 CK, whatever SUT is, and the
/// CPU is halted for four cycles more (section 7.1).
#[test]
fn the_chip_wakes_from_power_down_in_6_ck() {
    let took = |smcr| {
        let (mut mcu, pin) = asleep(board(), smcr, "PA7", |a| {
            store(a, PCMSK0, 1 << 7);
            store(a, PCICR, 1);
        });
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 3);
        (mcu.now() - at).as_ps() / 125_000
    };
    let cycles = took(SE | POWER_DOWN);
    assert!((6..24).contains(&cycles), "{cycles}");
}

/// Sections 9.3.2 to 9.3.5 and 9.3.10: a change of a pin sets the flag of its
/// group in PCIFR.
#[test]
fn a_pin_change_sets_its_groups_flag() {
    for (group, name) in [(0, "PA7"), (1, "PB7"), (2, "PC7"), (3, "PD1")] {
        let mut mcu = idle(board());
        let pin = driver(&mut mcu, name, Drive::High);
        let bit = name.as_bytes()[2] - b'0';
        set(&mut mcu, [0x6B, 0x6C, 0x6D, PCMSK3][group], 1 << bit);
        mcu.run(10).unwrap();
        set(&mut mcu, PCIFR, 0xFF);
        mcu.drive(pin, Drive::Low);
        mcu.run(10).unwrap();
        assert_eq!(get(&mut mcu, PCIFR), 1 << group, "{name}");
    }
}

/// Table 18: ISC1 and ISC0 of 10 have a falling edge set INTF1 and INTF0, and
/// 11 a rising one.
#[test]
fn eicra_selects_the_edges_of_int0_and_int1() {
    for (n, name) in [(0, "PC1"), (1, "PC2")] {
        for (isc, flags) in [(0b10, [true, false]), (0b11, [false, true])] {
            let mut mcu = idle(board());
            let pin = driver(&mut mcu, name, Drive::High);
            set(&mut mcu, EICRA, isc << (2 * n));
            mcu.run(10).unwrap();
            set(&mut mcu, EIFR, 0xFF);
            let seen = [Drive::Low, Drive::High].map(|drive| {
                mcu.drive(pin, drive);
                mcu.run(10).unwrap();
                let set_ = get(&mut mcu, EIFR) == 1 << n;
                set(&mut mcu, EIFR, 0xFF);
                set_
            });
            assert_eq!(seen, flags, "INT{n}, {isc:02b}");
        }
    }
}

/// Table 25: T0 is PC5 and T1 is PC7. Their clocks 110 count falling edges.
#[test]
fn the_timers_count_the_edges_on_pc5_and_pc7() {
    for (name, control, count) in [("PC5", TCCR0B, TCNT0), ("PC7", TCCR1B, TCNT1L)] {
        let mut mcu = idle(board());
        let clock = driver(&mut mcu, name, Drive::High);
        set(&mut mcu, control, 0b110);
        mcu.run(10).unwrap();
        for _ in 0..4 {
            for drive in [Drive::Low, Drive::High] {
                mcu.drive(clock, drive);
                mcu.run(10).unwrap();
            }
        }
        assert_eq!(get(&mut mcu, count), 4, "{name}");
    }
}

/// Table 25: ICP1 is PC5, whose falling edge captures Timer/Counter1. Table 16:
/// it takes vector 9.
#[test]
fn an_edge_on_pc5_captures_timer_1() {
    let mut mcu = interrupted(board(), |a| {
        store(a, TIMSK1, 1 << 5);
        store(a, TCCR1B, 1);
        a.sei();
        forever(a);
    });
    let icp1 = driver(&mut mcu, "PC5", Drive::High);
    mcu.run(60).unwrap();
    mcu.drive(icp1, Drive::Low);
    step_to(&mut mcu, 8);
    let low = get(&mut mcu, ICR1L);
    assert!((20..80).contains(&low), "{low}");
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

/// Table 25: the USART sends on PC3 and receives on PC2. Table 16: its receiver
/// takes vector 18.
#[test]
fn the_usart_receives_on_pc2_what_it_sends_on_pc3() {
    let mut mcu = interrupted(board(), |a| {
        store(a, UBRRL, 3);
        store(a, UCSRB, 1 << 7 | 1 << 4 | 1 << 3);
        store(a, UDR, 0xC5);
        a.sei();
        forever(a);
    });
    wire(&mut mcu, ["PC3", "PC2"]);
    step_to(&mut mcu, 17);
    assert_eq!(get(&mut mcu, UDR), 0xC5);
}

/// Section 17.11.5 and table 72: with SFDE and RXSIE set a start bit wakes the
/// chip from power-down mode, with vector 17 of table 16.
#[test]
fn a_start_frame_wakes_the_chip_from_power_down() {
    let (mut mcu, rxd) = asleep(board(), SE | POWER_DOWN, "PC2", |a| {
        store(a, UBRRL, 51);
        store(a, UCSRD, 1 << 7 | 1 << 5);
        store(a, UCSRB, 1 << 4);
    });
    assert_eq!(get(&mut mcu, UCSRD), 1 << 7 | 1 << 5);
    mcu.drive(rxd, Drive::Low);
    step_to(&mut mcu, 16);
}

/// The SPI as a master sends on PD0 with its clock on PD3, and receives on PD1,
/// tables 25 and 27.
#[test]
fn the_spi_is_on_port_d() {
    let mut mcu = idle(board());
    // SS is PC0, an output so that it does not matter.
    set(&mut mcu, 0x29, 1);
    set(&mut mcu, DDRD, 1 << 3 | 1);
    wire(&mut mcu, ["PD0", "PD1"]);
    set(&mut mcu, SPCR, 1 << 6 | 1 << 4);
    set(&mut mcu, SPDR, 0xA7);
    mcu.run(60).unwrap();
    assert_eq!(get(&mut mcu, SPSR) >> 7, 1);
    assert_eq!(get(&mut mcu, SPDR), 0xA7);
}

/// Section 19.5.2: bit 3 of TWSCRB is reserved. The ATtiny841 has TWHNM there,
/// and so does the ATDF of the ATtiny828.
#[test]
fn a_write_of_the_atdfs_twhnm_faults() {
    let mut mcu = idle(board());
    let what = "a write of the reserved bit 3 of TWSCRB, which other chips have as TWHNM";
    assert_eq!(write(&mut mcu, TWSCRB, 1 << 3), Err(undefined("TWI", what)));
    let mut mcu = idle(board());
    set(&mut mcu, TWSCRB, 1 << 2);
    assert_eq!(get(&mut mcu, TWSCRB), 1 << 2);
}

/// Section 5.3: a byte written to the last address of the EEPROM's 256 reads
/// back. EE_RDY is vector 22.
#[test]
fn the_eeprom_keeps_a_byte_at_its_last_address() {
    let mut mcu = interrupted(board(), |a| {
        store(a, EEARL, 0xFF);
        store(a, EEDR, 0x5A);
        // EEMPE along with EERIE, and then EEPE: EECR is I/O address 0x1F.
        store(a, EECR, 0);
        a.ldi(17, 1 << 3 | 1 << 2).out(0x1F, 17).sbi(0x1F, 1).sei();
        forever(a);
    });
    step_to(&mut mcu, 21);
    assert!(mcu.now() > Time::from_ms(3));
    set(&mut mcu, EECR, 1);
    assert_eq!(get(&mut mcu, EEDR), 0x5A);
}

/// Table 28: WDP3:0 select 512 cycles of the 32 kHz oscillator, 16 ms, up to
/// 256K, 8 s. Table 16: the interrupt takes vector 8.
#[test]
fn the_watchdog_times_out_after_16_ms_to_8_s() {
    for wdp in 0..=9 {
        let mut mcu = interrupted(board().fuse("CKSEL", ULP), |a| {
            protected(a, WDTCSR, WDIE | (wdp & 8) << 2 | wdp & 7);
            a.sei();
            forever(a);
        });
        let started = mcu.now();
        while mcu.cpu.pc != 7 {
            mcu.step().unwrap();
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
    set(&mut mcu, WDTCSR, 0);
    assert_eq!(get(&mut mcu, WDTCSR), WDE);
    unlock_set(&mut mcu, WDTCSR, 0).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), 0);
}

/// Table 107: BODLEVEL 111 and 110 have the detector reset the chip below 1.8
/// V, 101 below 2.7 V and 100 below 4.3 V, if BODACT enables it.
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
    for (bodlevel, level) in [(0b110, 1.8), (0b101, 2.7), (0b100, 4.3)] {
        assert!(resets(0b10, bodlevel, level - 0.05), "{bodlevel:03b}");
        assert!(!resets(0b10, bodlevel, level + 0.05), "{bodlevel:03b}");
        assert!(!resets(0b11, bodlevel, level - 0.05), "{bodlevel:03b} disabled");
    }
}

/// Section 8.2.2: a low level on RESET, PD2, resets the chip.
#[test]
fn a_low_level_on_pd2_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, MCUSR).halt();
    });
    let reset = driver(&mut mcu, "PD2", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let at = mcu.now();
    mcu.driver_schedule(reset, Drive::Low, at + Time::from_us(10));
    mcu.driver_schedule(reset, Drive::High, at + Time::from_us(20));
    assert_eq!(mcu.advance_to(at + Time::from_ms(100)), Ok(Stop::Deadline));
    // Section 8.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// SPMCSR's PGERS, PGWRT and RSIG, section 21.11.1.
const PGERS: u8 = 1 << 1;
const PGWRT: u8 = 1 << 2;
const RSIG: u8 = 1 << 5;

/// SPM with `bits` and SPMEN in SPMCSR, `z` in Z and `word` in r1:r0.
fn spm(a: &mut Asm, bits: u8, z: u16, word: u16) {
    let [low, high] = word.to_le_bytes();
    a.ldi(30, z as u8).ldi(31, (z >> 8) as u8).ldi(24, low).ldi(25, high).movw(0, 24);
    // SPMCSR is I/O address 0x37.
    a.ldi(16, bits | 1).out(SPMCSR - 0x20, 16).word(0x95E8);
    // SPMEN stays set until the flash is done: SBRC r16, 0.
    let busy = a.here();
    a.lds(16, SPMCSR).word(0xFD00).rjmp(busy);
}

/// Chapter 21: SPM writes a page of 32 words from the boot loader section
/// (table 82), and does nothing from the application section.
#[test]
fn spm_writes_a_page_from_the_boot_loader_section_alone() {
    let written = |board: Board, start: u16| {
        let mut mcu = build_for(board, |a| {
            while a.here() < start {
                a.nop();
            }
            // The last word of the page from 0x0C0.
            spm(a, PGERS, 0x00C0, 0);
            spm(a, 0, 0x00FE, 0x1234);
            spm(a, PGWRT, 0x00C0, 0);
            a.halt();
        });
        assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
        [0x60, 0x7F, 0x80].map(|word| mcu.mem.flash_word(word).unwrap())
    };
    let boot = board().program("BOOTRST").fuse("BOOTSZ", 0b11);
    assert_eq!(written(boot, 0xF80), [0xFFFF, 0x1234, 0]);
    assert_ne!(written(board(), 0)[1], 0x1234);
}

/// Table 92: the device signature imprint table has the signature and the
/// calibration of the 8 MHz oscillator. The model has no calibration for the
/// temperature and for the 32 kHz oscillator.
#[test]
fn the_imprint_table_has_the_signature_and_osccal0s_calibration() {
    let read = |at: u8| {
        let mut mcu = build_for(board().calibration(0x55), |a| {
            a.ldi(30, at).ldi(31, 0).ldi(16, RSIG | 1).out(SPMCSR - 0x20, 16).word(0x9004).halt();
        });
        mcu.run(100).map(|_| (mcu.cpu.r[0], get(&mut mcu, OSCCAL0)))
    };
    assert_eq!(read(1), Ok((0x55, 0x55)));
    assert_eq!([0, 2, 4].map(|at| read(at).unwrap().0), [0x1E, 0x93, 0x14]);
    for at in [0x03, 0x05, 0x07, 0x2C, 0x2D] {
        let Err(Fault::Component { fault, .. }) = read(at) else { panic!("{at:#x}") };
        assert!(matches!(fault, ComponentFault::Unmodelled { .. }), "{at:#x}: {fault:?}");
    }
    for at in [0x06, 0x08, 0x0E, 0x2B, 0x2E] {
        let Err(Fault::Component { fault, .. }) = read(at) else { panic!("{at:#x}") };
        assert!(matches!(fault, ComponentFault::Undefined { .. }), "{at:#x}: {fault:?}");
    }
}

/// What has no model faults, naming the register: high drive, debugWIRE and the
/// calibration of the 32 kHz oscillator and for the temperature.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, name) in [
        (0x34, "PHDE"),
        (0x51, "DWDR"),
        (0x67, "OSCCAL1"),
        (0xF0, "OSCTCAL0A"),
        (0xF1, "OSCTCAL0B"),
        (0x30, "a reserved I/O register"),
    ] {
        let Err(Fault::Component { fault: ComponentFault::Unmodelled { what }, .. }) =
            mcu.read(address, Size::Byte)
        else {
            panic!("{address:#x} has a model")
        };
        assert!(what.contains(name), "{address:#x}: {what}");
    }
}

/// The findings of a chip whose PD3 is held high as `run` uses it, on `board`,
/// with the watchdog on if `watchdog`.
fn used(board: Board, watchdog: bool, run: impl FnOnce(&mut Standalone, DriverId)) -> usize {
    let mut mcu = idle(board);
    mcu.sim.allow(FindingKind::Erratum);
    let pd3 = driver(&mut mcu, "PD3", Drive::High);
    if watchdog {
        set(&mut mcu, WDTCSR, WDIE);
    }
    mcu.run(4).unwrap();
    run(&mut mcu, pd3);
    let kinds = kinds(&mcu);
    assert!(kinds.iter().all(|kind| *kind == FindingKind::Erratum), "{kinds:?}");
    kinds.len()
}

/// Section 30.1: PD3 "is not guaranteed to perform as a reliable input when the
/// Ultra Low Power (ULP) oscillator is not running". The workaround is to
/// enable the watchdog. Running from the oscillator does as well.
#[test]
fn a_use_of_pd3_as_an_input_without_the_ulp_oscillator_is_a_finding() {
    let ulp = || board().fuse("CKSEL", ULP);
    let read = |mcu: &mut Standalone, _: DriverId| assert_eq!(get(mcu, PIND) & 1 << 3, 1 << 3);
    assert!(used(board(), false, read) > 0);
    assert_eq!((used(board(), true, read), used(ulp(), false, read)), (0, 0));

    let pin_change = |mcu: &mut Standalone, pd3: DriverId| {
        set(mcu, PCMSK3, 1 << 3);
        set(mcu, PCICR, 1 << 3);
        mcu.run(4).unwrap();
        mcu.drive(pd3, Drive::Low);
        mcu.run(8).unwrap();
        assert_eq!(get(mcu, PCIFR), 1 << 3);
    };
    assert!(used(board(), false, pin_change) > 0);
    assert_eq!((used(board(), true, pin_change), used(ulp(), false, pin_change)), (0, 0));

    let spi_slave = |mcu: &mut Standalone, sck: DriverId| {
        mcu.drive(sck, Drive::Low);
        mcu.run(10).unwrap();
        driver(mcu, "PC0", Drive::Low);
        driver(mcu, "PD0", Drive::Low);
        set(mcu, SPCR, 1 << 6);
        mcu.run(10).unwrap();
        for drive in [Drive::High, Drive::Low] {
            mcu.drive(sck, drive);
            mcu.run(10).unwrap();
        }
    };
    assert!(used(board(), false, spi_slave) > 0);
    assert_eq!(used(board(), true, spi_slave), 0);

    let twi_slave = |mcu: &mut Standalone, scl: DriverId| {
        driver(mcu, "PD0", Drive::High);
        set(mcu, TWSCRA, 1 << 3);
        mcu.run(10).unwrap();
        for drive in [Drive::Low, Drive::High] {
            mcu.drive(scl, drive);
            mcu.run(100).unwrap();
        }
    };
    assert!(used(board(), false, twi_slave) > 0);
    assert_eq!(used(board(), true, twi_slave), 0);

    let conversion = |mcu: &mut Standalone, _: DriverId| {
        // ADC27, at 125 kHz.
        set(mcu, 0x7C, 27);
        set(mcu, 0x7A, 1 << 7 | 1 << 6 | 0b110);
        mcu.run(3_000).unwrap();
    };
    assert!(used(board(), false, conversion) > 0);
    assert_eq!(used(board(), true, conversion), 0);
}

/// The other pins are reliable without the oscillator, and so is PD3 as an
/// output, or with nothing on it.
#[test]
fn the_erratum_is_of_pd3_as_an_input_alone() {
    let mut mcu = idle(board());
    for pin in ["PD0", "PD1"] {
        driver(&mut mcu, pin, Drive::High);
    }
    mcu.run(4).unwrap();
    get(&mut mcu, PIND);
    set(&mut mcu, DDRD, 1 << 3);
    driver(&mut mcu, "PD3", Drive::PullUp);
    mcu.run(4).unwrap();
    assert_eq!(get(&mut mcu, PIND) & 0b1011, 0b0011);
    assert_eq!(kinds(&mcu), []);
}

/// The watchdog's reset stops the ULP oscillator again with the watchdog.
#[test]
fn the_erratum_returns_as_the_watchdog_stops() {
    let findings = used(board(), true, |mcu, _| {
        get(mcu, PIND);
        assert_eq!(kinds(mcu), []);
        set(mcu, WDTCSR, 0);
        get(mcu, PIND);
    });
    assert!(findings > 0);
}

/// Table 103: a pin of standard sink strength has 0.6 V at 10 mA, and PD2,
/// which is an output with RSTDISBL programmed, a weaker one.
#[test]
fn the_reset_pin_drives_weakly() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRD, 0b0101);
        a.halt();
    });
    let rails = mcu.rails;
    let low = |mcu: &mut Standalone, pin: &str| {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.sim.voltage(net, rails.gnd).unwrap()
    };
    let (standard, reset) = (low(&mut mcu, "PD0"), low(&mut mcu, "PD2"));
    assert!(standard > 0.0 && reset > 2.0 * standard, "{standard} V, {reset} V");
}
