//! The ATtiny861A at its pins, from doc8197C.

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
use crate::{adc, exint, timer8_16, timer10, usi, wdt};

// The registers' addresses in data memory, chapter 21.
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const DDRA: u16 = 0x3A;
const PORTA: u16 = 0x3B;
const OCR0A: u16 = 0x33;
const TCNT0H: u16 = 0x34;
const TCCR0A: u16 = 0x35;
const EECR: u16 = 0x3C;
const EEDR: u16 = 0x3D;
const EEARL: u16 = 0x3E;
const EEARH: u16 = 0x3F;
const WDTCR: u16 = 0x41;
const PCMSK1: u16 = 0x42;
const PCMSK0: u16 = 0x43;
const TCCR1D: u16 = 0x46;
const PLLCSR: u16 = 0x49;
const OCR1C: u16 = 0x4B;
const OCR1A: u16 = 0x4D;
const TCNT1: u16 = 0x4E;
const TCCR1B: u16 = 0x4F;
const TCCR1A: u16 = 0x50;
const TCNT0L: u16 = 0x52;
const TCCR0B: u16 = 0x53;
const MCUSR: u16 = 0x54;
const MCUCR: u16 = 0x55;
const PRR: u16 = 0x56;
const SPMCSR: u16 = 0x57;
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
const STANDBY: u8 = 0b11 << 3;

// The bits of GIMSK and GIFR, sections 9.3.2 and 9.3.3. GIFR has PCIF in bit 5.
const INT1: u8 = 1 << 7;
const INT0: u8 = 1 << 6;
const PCIE1: u8 = 1 << 5;
const PCIE0: u8 = 1 << 4;
const PCIF: u8 = 1 << 5;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny861A as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator.
fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

/// One with a crystal of 8 MHz, which takes 16K CK to start.
fn crystal() -> Board {
    board().crystal(8_000_000).fuse("CKSEL", 0b1101)
}

/// The fault a run stops with where U1, the ATtiny861A under test, faults with
/// `fault`.
fn in_attiny861a(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

fn nops(a: &mut Asm, count: usize) {
    (0..count).for_each(|_| _ = a.nop());
}

/// A chip on `board` with a vector table, table 9-1: a word for each of the 19
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 19 {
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

/// Section 24.3 has the parts, and sections 5.1 to 5.3 and figure 5-2 the
/// memories.
#[test]
fn every_part_of_the_attiny861a_is_built_from_its_description() {
    let chip = crate::attiny261a_family::attiny861a().unwrap();
    assert_eq!(chip.parts.len(), 4);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 22, the instruction set summary, has no multiply instructions, and
/// RJMP and RCALL, but neither JMP nor CALL.
#[test]
fn the_attiny861a_has_no_multiply_instructions_and_neither_jmp_nor_call() {
    assert!(!device().multiply());
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny861a(fault)));
    }
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 10-3 and 10-6 the pins.
#[test]
fn the_models_have_the_attiny861as_vectors_and_pins() {
    let pa = |bit| pin('A', bit);
    let pb = |bit| pin('B', bit);
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(2), Some(2), Some(2), None] };
                expected.int[..2].copy_from_slice(&[Some(1), Some(13)]);
                assert_eq!(*vectors, expected);
                assert_eq!(int[..2], [Some(pb(6)), Some(pa(2))]);
                // PCINT8 to PCINT11, and PCINT12 to PCINT15 in a group of
                // their own.
                let port_a = (0..8).map(|bit| (bit, pa(bit as u8)));
                let port_b = (0..8).map(|bit| (if bit < 4 { 8 } else { 16 } + bit, pb(bit as u8)));
                assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b)));
                // Note 1 of table 7-1.
                assert_eq!((synchronous & 0b11, *general), (0b11, true));
            }
            Model::Timer8Or16 { vectors, icp, t, .. } => {
                let expected = timer8_16::Vectors { compa: 14, compb: 15, ovf: 6, capt: 16 };
                assert_eq!((*vectors, *icp, *t), (expected, pa(4), Some(pb(6))));
            }
            Model::Timer10 { vectors, outputs, protection, .. } => {
                let expected = timer10::Vectors { compa: 3, compb: 4, compd: 17, ovf: 5 };
                assert_eq!(*vectors, expected);
                assert_eq!(*outputs, [0, 1, 2, 3, 4, 5].map(|bit| Some(pb(bit))));
                assert_eq!(*protection, Some((18, pb(6))));
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (9, 512, 0x01FF));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (12, wdt::Kind::Single));
            }
            Model::System { .. } | Model::Gpior { .. } => {}
            Model::Adc { vector, kind, inputs, comparator, ain, aref, .. } => {
                assert_eq!((*vector, *comparator), (11, 10));
                assert_eq!(*kind, adc::Kind::Attiny261);
                let channels = [0, 1, 2, 4, 5, 6, 7].map(pa).into_iter();
                let channels = channels.chain([4, 5, 6, 7].map(pb));
                let channels = channels.map(|pin| Some(SignalPin::Port(pin)));
                assert_eq!(*inputs, Vec::from_iter(channels));
                assert_eq!((ain, *aref), (&vec![pa(7), pa(6), pa(5)], Some(pa(3))));
            }
            Model::Usi { vectors, pins, .. } => {
                assert_eq!((vectors.start, vectors.overflow), (7, 8));
                let set = |port| {
                    let [data_in, data_out, usck] = [0, 1, 2].map(|bit| pin(port, bit));
                    usi::Pins { data_in, data_out, usck }
                };
                assert_eq!(*pins, ['B', 'A'].map(set));
            }
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (32, 0x1000));
                assert_eq!(flash.sections, Sections::One { has_rsig: false });
            }
            other => panic!("{other:?}"),
        }
    }
    let expected = ["EXINT", "EEPROM", "ADC", "TC0", "TC1", "USI", "WDT", "SYSTEM", "GPIOR", "SPM"];
    names.sort_unstable();
    let mut expected = Vec::from(expected);
    expected.sort_unstable();
    assert_eq!(names, expected);
}

/// Table 10-6: RESET is PB7, and XTAL1 and XTAL2 are PB4 and PB5.
#[test]
fn reset_and_the_crystal_are_on_port_b() {
    let pb = |bit| SignalPin::Port(pin('B', bit));
    assert_eq!(device().reset_pin, Some(pb(7)));
    assert_eq!((device().xtal1, device().xtal2), (pb(4), Some(pb(5))));
}

/// Section 6.2.7: "The device is shipped with CKSEL = \"0010\", SUT = \"10\",
/// and CKDIV8 programmed", for 8 MHz from the internal oscillator, divided by
/// 8.
#[test]
fn a_shipped_attiny861a_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6-1. Table 6-4: the PLL gives 16 MHz. Section 6.2.5: the low-frequency
/// crystal oscillator is selected "by setting CKSEL fuses to '0100'", and the
/// table has 01xx.
#[test]
fn cksel_selects_the_clocks_of_table_6_1() {
    let clock = |cksel| board().fuse("CKSEL", cksel).external_clock(12_000_000).starts_at();
    assert_eq!(clock(0b0000), Ok(12_000_000));
    assert_eq!(clock(0b0001), Ok(16_000_000));
    assert_eq!(clock(0b0010), Ok(8_000_000));
    assert_eq!(clock(0b0011), Ok(128_000));
    let watch = |cksel| board().fuse("CKSEL", cksel).crystal(32_768).starts_at();
    assert_eq!(watch(0b0100), Ok(32_768));
}

/// Table 6-11: a crystal's range by CKSEL3:1, the highest from 8 MHz on, up to
/// the 20 MHz of table 6-1.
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

/// Table 19-3: an external clock of up to 20 MHz, on CLKI, PB4.
#[test]
fn an_external_clock_goes_up_to_20_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(config(20_000_000).starts_at(), Ok(20_000_000));
    assert!(config(20_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Section 4.5: SP starts at RAMEND.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let mut mcu = build_for(board(), |a| {
        a.lds(16, SPL).lds(17, SPH).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(u16::from_le_bytes([mcu.cpu.r[16], mcu.cpu.r[17]]), RAM_END);
}

/// Section 10.1: PORTx drives its pins where DDRx has them be outputs. Figure
/// 1-1: both ports have eight pins, of which PB7 is RESET.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRA, 0xFF);
        store(a, PORTA, 0b1010_0110);
        store(a, DDRB, 0x7F);
        store(a, PORTB, 0b0101_1001);
        a.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    for (port, bits, value) in [('A', 8, 0b1010_0110), ('B', 7, 0b0101_1001)] {
        for bit in 0..bits {
            let expected = if value & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
}

/// Section 10.3.1: with PUD, bit 6 of MCUCR, the pull-ups are disabled "even if
/// the DDxn and PORTxn Registers are configured to enable the pull-ups".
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

/// Section 7.5.1 has the bits of MCUCR, which all keep what is written to them
/// but for the two of the BOD, written one at a time here as 0.
#[test]
fn mcucr_keeps_the_sleep_mode_and_the_sense_control() {
    let bits = PUD | SE | STANDBY | 0b11;
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, bits);
        a.lds(20, MCUCR);
        store(a, MCUCR, 0);
        a.lds(21, MCUCR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (bits, 0));
}

/// Section 7.5.1: "First, both BODS and BODSE must be set to one. Second,
/// within four clock cycles, BODS must be set to one and BODSE must be set to
/// zero", and BODS "is automatically cleared after three clock cycles".
#[test]
fn bods_takes_its_sequence_in_bits_7_and_2() {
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

/// A chip with a crystal that sleeps with `mcucr` in MCUCR, and the pin `wake`,
/// which is high. `setup` enables an interrupt.
fn asleep(mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> (Standalone, DriverId) {
    let mut mcu = interrupted(crystal(), |a| {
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
fn woken(mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let (mut mcu, pin) = asleep(mcucr, wake, setup);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late).unwrap();
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    !mcu.cpu.sleeping
}

/// Table 7-1: a low level on INT0 or INT1 and a pin change wake the chip from
/// every sleep mode, and an edge on INT0 or INT1 only from idle mode.
#[test]
fn the_external_interrupts_wake_the_chip_as_in_table_7_1() {
    // PCMSK0 has PCINT7, on PA7, set from reset, and PCMSK1 the pins of the
    // crystal.
    let pcint = |a: &mut Asm| {
        store(a, PCMSK1, 0);
        store(a, GIMSK, PCIE1);
    };
    let falling = 0b10;
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY] {
        assert!(woken(SE | mode | falling, "PA7", pcint), "a pin change, {mode:#x}");
        for (int, name) in [(INT0, "PB6"), (INT1, "PA2")] {
            let enable = |a: &mut Asm| store(a, GIMSK, int);
            assert_eq!(woken(SE | mode | falling, name, enable), mode == 0, "{name}, {mode:#x}");
            // A level has to be held until the chip is awake, and then
            // interrupts again and again: section 9.2.1.
            let (mut mcu, pin) = asleep(SE | mode, name, enable);
            mcu.drive(pin, Drive::Low);
            step_to(&mut mcu, HANDLER);
        }
    }
}

/// Section 7.1.4: standby mode is for "an external crystal/resonator clock
/// option". Table 7-2 does not say what it is with another.
#[test]
fn standby_mode_without_a_crystal_faults() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, SE | STANDBY);
        a.sleep().halt();
    });
    let what = "a standby mode without a crystal or resonator as the clock source";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_attiny861a(fault)));
}

/// How long a chip on `board` takes from a pin change in the sleep mode `mode`
/// to the pin change's vector, with the brown-out detector turned off in sleep
/// or not.
fn wake_up(board: Board, mode: u8, bods: bool) -> Time {
    let mut mcu = interrupted(board, |a| {
        store(a, PCMSK1, 0);
        store(a, GIMSK, PCIE1);
        a.ldi(16, BODS | BODSE).ldi(17, BODS | SE | mode).ldi(18, SE | mode);
        // MCUCR is I/O address 0x35.
        a.sei().out(0x35, 18);
        if bods {
            a.out(0x35, 16).out(0x35, 17);
        }
        a.sleep().halt();
    });
    let pin = driver(&mut mcu, "PA7", Drive::High);
    mcu.start().unwrap();
    mcu.advance_to(Time::from_ms(5)).unwrap();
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
    let bod = || board().fuse("BODLEVEL", 0b101);
    let took = wake_up(bod(), POWER_DOWN, true);
    // And some cycles of 125 ns to the interrupt's vector.
    assert!((Time::from_us(60)..Time::from_us(62)).contains(&took), "{took:?}");
    assert!(wake_up(bod(), POWER_DOWN, false) < Time::from_us(3));
}

/// Section 7.1.4: "This mode is identical to Power-down with the exception that
/// the Oscillator is kept running. From Standby mode, the device wakes up in
/// six clock cycles." Table 6-12 has 16K cycles from power-down mode for CKSEL0
/// 1 and SUT 10, which is 2 ms at 8 MHz.
#[test]
fn standby_mode_wakes_without_the_start_up_time() {
    assert!(wake_up(crystal(), STANDBY, false) < Time::from_us(3));
    assert!(wake_up(crystal(), POWER_DOWN, false) > Time::from_us(2_048));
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

/// GIFR after `name` falls, stays low and rises again, with `isc` in ISC01:0.
/// The program clears it in between by writing ones, section 9.3.3.
fn gifr(name: &str, isc: u8) -> [u8; 3] {
    let mut mcu = build_for(board(), |a| {
        store(a, PCMSK0, 0);
        store(a, PCMSK1, 0);
        store(a, MCUCR, isc);
        a.ldi(17, 0xFF).sts(GIFR, 17);
        nops(a, 40);
        a.lds(20, GIFR).sts(GIFR, 17);
        a.lds(21, GIFR);
        nops(a, 40);
        a.lds(22, GIFR).halt();
    });
    let pin = driver(&mut mcu, name, Drive::High);
    driver(&mut mcu, if name == "PB6" { "PA2" } else { "PB6" }, Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(pin, Drive::Low, mcu.time_of_cycle(26));
    mcu.driver_schedule(pin, Drive::High, mcu.time_of_cycle(71));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    [20, 21, 22].map(|r| mcu.cpu.r[r])
}

/// Table 9-2: ISC01 and ISC00 in MCUCR select the low level, any change, the
/// falling or the rising edge "of INT0 or INT1", for both. Section 9.3.3: each
/// flag "is always cleared" with a level interrupt.
#[test]
fn isc0_selects_what_sets_both_flags() {
    for (name, flag) in [("PB6", INT0), ("PA2", INT1)] {
        assert_eq!(gifr(name, 0b00), [0, 0, 0], "{name}, low level");
        assert_eq!(gifr(name, 0b01), [flag, 0, flag], "{name}, any change");
        assert_eq!(gifr(name, 0b10), [flag, 0, 0], "{name}, falling edge");
        assert_eq!(gifr(name, 0b11), [0, 0, flag], "{name}, rising edge");
    }
}

/// Section 9.3.2: GIMSK has INT1, INT0, PCIE1 and PCIE0 in bits 7 to 4, and the
/// others read as zero. Sections 9.3.4 and 9.3.5: PCMSK0 starts as 0xC8 and
/// PCMSK1 as 0xFF, and all their bits are R/W.
#[test]
fn gimsk_and_the_pin_change_masks_have_the_bits_of_their_sections() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, PCMSK0).lds(21, PCMSK1);
        for (register, value) in [(22, 0x35), (24, 0xCA)] {
            store(a, PCMSK0, value);
            store(a, PCMSK1, !value);
            a.lds(register, PCMSK0).lds(register + 1, PCMSK1);
        }
        store(a, GIMSK, 0xFF);
        a.lds(26, GIMSK).halt();
    });
    // The levels that INT0 and INT1 ask for, and the pins that are enabled.
    for name in ["PA1", "PA2", "PA3", "PA6", "PA7", "PB0", "PB2", "PB4", "PB5", "PB6"] {
        driver(&mut mcu, name, Drive::High);
    }
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..27], [0xC8, 0xFF, 0x35, 0xCA, 0xCA, 0x35, 0xF0]);
}

/// How often the interrupt of a pin change runs once `name` changes with
/// `gimsk` in GIMSK and every pin set in PCMSK0 and PCMSK1, and GIFR after it.
fn changed(name: &str, gimsk: u8) -> (u8, u8) {
    let mut mcu = interrupted(board(), |a| {
        store(a, PCMSK0, 0xFF);
        // Without a pin that is not RESET and that nothing drives.
        store(a, GIFR, 0xFF);
        store(a, GIMSK, gimsk);
        a.sei();
        nops(a, 40);
        a.lds(21, GIFR).halt();
    });
    let pins = (0..15).map(|n| format!("P{}{}", if n < 8 { 'A' } else { 'B' }, n % 8));
    let drivers: Vec<_> =
        pins.map(|pin| (driver(&mut mcu, &pin, Drive::High), pin == name)).collect();
    let changes = drivers.iter().find(|(_, changes)| *changes).unwrap().0;
    mcu.start().unwrap();
    mcu.driver_schedule(changes, Drive::Low, mcu.time_of_cycle(30));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    (mcu.cpu.r[20], mcu.cpu.r[21])
}

/// Section 9.3.2: PCIE1 enables "PCINT[7:0] or PCINT[15:12]", and PCIE0
/// "PCINT[11:8]". Section 9.3.3 has one flag for all of them.
#[test]
fn each_pcie_enables_the_pins_of_its_half() {
    for (name, own, other) in [
        ("PA0", PCIE1, PCIE0),
        ("PA7", PCIE1, PCIE0),
        ("PB4", PCIE1, PCIE0),
        ("PB6", PCIE1, PCIE0),
        ("PB0", PCIE0, PCIE1),
        ("PB3", PCIE0, PCIE1),
    ] {
        assert_eq!(changed(name, own), (1, 0), "{name}");
        assert_eq!(changed(name, other), (0, PCIF), "{name} with the other");
    }
}

/// Sections 9.3.4 and 9.3.5: the pins that PCMSK0 and PCMSK1 have set after
/// reset may be high then, which is no change of them.
#[test]
fn pins_that_are_high_from_reset_set_no_pcif() {
    let mut mcu = build_for(board(), |a| {
        nops(a, 10);
        a.lds(20, GIFR).halt();
    });
    for name in ["PA3", "PA6", "PA7", "PB0", "PB3", "PB4", "PB6"] {
        driver(&mut mcu, name, Drive::High);
    }
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0);
}

/// Section 9.3.5: PCMSK1 has PCINT12 and PCINT13 set from reset, on XTAL1 and
/// XTAL2, whose oscillator has no logic levels. The datasheet does not say what
/// the pin change logic makes of them: the program has to clear them first.
#[test]
fn the_pins_of_the_clock_have_no_pin_change_interrupts() {
    let external = || board().fuse("CKSEL", 0b0000).external_clock(8_000_000);
    for board in [crystal, external as fn() -> Board] {
        let run = |setup: fn(&mut Asm)| {
            let mut mcu = build_for(board(), |a| {
                setup(a);
                a.halt();
            });
            mcu.run(100)
        };
        let enabled = run(|a| store(a, GIMSK, PCIE1));
        let what = "a pin change interrupt on the clock that the chip runs from (PCMSK)";
        let fault = in_peripheral("EXINT", PeripheralFault::Undefined { what });
        assert_eq!(enabled, Err(in_attiny861a(fault)));
        let read = run(|a| _ = a.lds(20, GIFR));
        let by = "PCIF (GIFR) with a pin of the chip's clock selected (PCMSK1)";
        assert!(format!("{read:?}").contains(by), "{read:?}");
        let cleared = run(|a| {
            store(a, PCMSK1, 0b1100_1111);
            store(a, GIMSK, PCIE1 | PCIE0);
            a.lds(20, GIFR);
        });
        assert_eq!(cleared, Ok(Stop::Halted));
    }
}

/// Table 9-1: Timer/Counter0's compare match A takes vector 15. Section 11.6.2:
/// CTC0 has it count to OCR0A.
#[test]
fn timer_0_interrupts_on_compare_match() {
    let mut mcu = interrupted(board(), |a| {
        store(a, OCR0A, 99);
        store(a, TCCR0A, 1);
        store(a, TIMSK, 1 << 4);
        store(a, TCCR0B, 1);
        a.sei().halt();
    });
    step_to(&mut mcu, 14);
    let first = mcu.cycles();
    step_to(&mut mcu, 14);
    assert_eq!(mcu.cycles() - first, 100);
}

/// Table 11-4: CS0 110 counts the falling edges on T0, which is PB6.
#[test]
fn timer_0_counts_the_edges_on_pb6() {
    let mut mcu = build_for(board(), |a| {
        store(a, TCCR0B, 0b110);
        nops(a, 100);
        a.lds(20, TCNT0L).halt();
    });
    let t0 = driver(&mut mcu, "PB6", Drive::High);
    mcu.start().unwrap();
    for n in 0..4 {
        mcu.driver_schedule(t0, Drive::Low, mcu.time_of_cycle(20 + 20 * n));
        mcu.driver_schedule(t0, Drive::High, mcu.time_of_cycle(30 + 20 * n));
    }
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 4);
}

/// Section 11.5: with TCW0 and ICEN0, an edge on ICP0, PA4, captures
/// Timer/Counter0 in OCR0B and OCR0A. Table 9-1 has it take vector 17.
#[test]
fn an_edge_on_pa4_captures_timer_0() {
    let mut mcu = interrupted(board(), |a| {
        store(a, TCCR0A, 1 << 7 | 1 << 6);
        store(a, TIMSK, 1);
        store(a, TCNT0H, 0x12);
        store(a, TCNT0L, 0);
        store(a, TCCR0B, 1);
        a.sei();
        nops(a, 100);
        a.lds(21, OCR0A).lds(22, OCR0A - 1).halt();
    });
    let icp0 = driver(&mut mcu, "PA4", Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(icp0, Drive::Low, mcu.time_of_cycle(60));
    assert_eq!(mcu.run(300), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
    // OCR0A is the low byte (section 11.5).
    assert!((20..60).contains(&mcu.cpu.r[21]), "{}", mcu.cpu.r[21]);
    assert_eq!(mcu.cpu.r[22], 0x12);
}

/// Has Timer/Counter1 make a complementary PWM of 1 MHz on PB1 and PB0 from the
/// PLL: section 12.2.2.
fn pwm(a: &mut Asm) {
    store(a, DDRB, 0b11);
    store(a, PLLCSR, 1 << 1);
    // Section 6.2.2 has PLOCK, bit 0, be set "when PLL is locked".
    a.ldi(24, 250).ldi(25, 0);
    let waiting = a.here();
    a.sbiw(24, 1).brne(waiting);
    let wait = a.here();
    a.lds(17, PLLCSR).cpi(17, 0b11).brbc(1, wait);
    store(a, PLLCSR, 1 << 2 | 1 << 1);
    store(a, OCR1C, 63);
    store(a, OCR1A, 16);
    store(a, TCCR1A, 1 << 6 | 1 << 1);
    store(a, TCCR1B, 1);
}

/// Table 12-6: with COM1A 01 OC1A, PB1, and its complement, PB0, change on each
/// compare match and as TCNT1 clears. From the PLL's 64 MHz a period of OCR1C +
/// 1 = 64 steps takes 1 µs.
#[test]
fn timer_1_makes_a_complementary_pwm_of_1_mhz_from_the_pll() {
    let mut mcu = build_for(board(), |a| {
        pwm(a);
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

/// Section 12.7: with FPEN1 an edge on INT0, PB6, turns the PWM off, so that
/// PORTB has the pins, and sets FPF1. Table 9-1 has it take vector 19, which
/// needs FPIE1.
#[test]
fn a_falling_edge_on_pb6_turns_the_pwm_off() {
    let mut mcu = interrupted(board(), |a| {
        pwm(a);
        store(a, TCCR1D, 1 << 7 | 1 << 6);
        a.sei();
        let done = a.here();
        a.nop().rjmp(done);
    });
    let pb6 = driver(&mut mcu, "PB6", Drive::High);
    let pb1 = mcu.pad("PB1").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 0);
    mcu.drive(pb6, Drive::Low);
    step_to(&mut mcu, 18);
    let off = mcu.now();
    assert!(off < Time::from_us(505));
    assert_eq!(mcu.advance_to(Time::from_us(600)), Ok(Stop::Deadline));
    assert_eq!(level(&mcu, "PB1"), Level::Low);
    assert!(mcu.nets().history(pb1).last().unwrap().0 <= off);
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Sections 11.10 and 12.12: TIMSK and TIFR have the bits of both timers. Each
/// vector clears its own flag alone.
#[test]
fn the_timers_share_timsk_and_tifr() {
    let mut mcu = build_for(board(), |a| {
        a.rjmp(HANDLER);
        // Vector 6, TIMER1_OVF of table 9-1, is at 5 as counted from 0.
        while a.here() < 5 {
            a.nop();
        }
        a.rjmp(HANDLER - 6);
        while a.here() < HANDLER - 6 {
            a.nop();
        }
        a.lds(21, TIFR).ldi(16, 0).sts(TIMSK, 16).reti();
        while a.here() < HANDLER {
            a.nop();
        }
        store(a, TIMSK, 0xFF);
        a.lds(19, TIMSK);
        store(a, TIMSK, 1 << 2);
        store(a, TCNT0L, 0xFD);
        store(a, TCNT1, 0xF0);
        store(a, TCCR0B, 1);
        store(a, TCCR1B, 1);
        nops(a, 40);
        a.lds(20, TIFR).sei().nop().nop().halt();
    });
    assert_eq!(mcu.run(300), Ok(Stop::Halted));
    let (tov1, tov0) = (1 << 2, 1 << 1);
    assert_eq!(mcu.cpu.r[19], 0xFF);
    assert_eq!(mcu.cpu.r[20] & (tov1 | tov0), tov1 | tov0);
    assert_eq!(mcu.cpu.r[21] & (tov1 | tov0), tov0);
}

/// Section 5.3: a byte written to the last address of the EEPROM's 512 reads
/// back. Table 5-1: erase and write take 3.4 ms. EE_RDY is vector 10.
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
    step_to(&mut mcu, 12);
    let took = mcu.now() - started;
    assert!((Time::from_us(15_990)..Time::from_us(16_030)).contains(&took), "{took:?}");
}

/// Section 7.5.2: PRTIM1 and PRTIM0, bits 3 and 2 of PRR, stop the clocks of
/// the timers, which cannot be read then.
#[test]
fn prr_stops_the_timers() {
    for (bit, control, count) in [(2, TCCR0B, TCNT0L), (3, TCCR1B, TCNT1)] {
        let mut mcu = build_for(board(), |a| {
            store(a, control, 1);
            store(a, PRR, 1 << bit);
            nops(a, 20);
            store(a, PRR, 0);
            a.lds(20, count).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert!((1..12).contains(&mcu.cpu.r[20]), "{}", mcu.cpu.r[20]);
    }
}

/// Section 17.9.1: SPMCSR has bits 4 to 0. Bits 7 to 5 are reserved, where the
/// ATtiny85 has RSIG in bit 5. A write without SPMEN "will have no effect", and
/// SPMEN and its command are cleared after four cycles.
#[test]
fn spmcsr_has_five_bits() {
    let written = |value: u8| {
        let mut mcu = build_for(board(), |a| {
            store(a, SPMCSR, value);
            a.lds(20, SPMCSR).halt();
        });
        mcu.run(100).map(|_| mcu.cpu.r[20])
    };
    for command in [0b0_0001, 0b0_0011, 0b0_0101, 0b0_1001, 0b1_0001] {
        assert_eq!(written(command), Ok(command));
    }
    assert_eq!(written(0b0_1110), Ok(0));
    let what = "a write of a reserved bit of SPMCSR";
    let fault = in_peripheral("SPM", PeripheralFault::Undefined { what });
    assert_eq!(written(1 << 5), Err(in_attiny861a(fault)));
}

/// What has no model faults, naming the register: debugWIRE. Chapter 21 has
/// 0x5C reserved.
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    for (address, what) in [(0x40, "DWDR"), (0x5C, "a reserved I/O register")] {
        let fault = in_attiny861a(ComponentFault::Unmodelled { what });
        assert_eq!(mcu.read(address, Size::Byte), Err(fault), "{address:#x}");
    }
}

/// Section 8.1.2: a low level on RESET, PB7, resets the chip, longer than tRST
/// of table 19-4.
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
    // Section 8.5.1: EXTRF joins PORF.
    assert_eq!(mcu.cpu.r[20], 0b0011);
}

/// Note 6 of table 19-1: PB7 "has a weak drive strength as compared to regular
/// I/O pins". With RSTDISBL programmed it is an output, for which the table has
/// 0.6 V at 2 mA, or 300 Ω. PB2 has 0.6 V at 10 mA, or 60 Ω.
#[test]
fn pb7_as_an_output_drives_weakly() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRB, 0b1000_0100);
        a.halt();
    });
    let rails = mcu.rails;
    for (pin, ohms) in [("PB7", 300.0), ("PB2", 60.0)] {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        assert!((low - vcc * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
}
