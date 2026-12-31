//! The ATtiny84A at its pins, from DS40002269A.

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
use crate::{adc, atmega328p, exint, wdt};

// The registers' addresses in data memory, chapter 22.
const PORTA: u16 = 0x3B;
const DDRA: u16 = 0x3A;
const PORTB: u16 = 0x38;
const DDRB: u16 = 0x37;
const PCMSK1: u16 = 0x40;
const TIMSK0: u16 = 0x59;
const TCCR0A: u16 = 0x50;
const TCCR0B: u16 = 0x53;
const TCNT0: u16 = 0x52;
const OCR0A: u16 = 0x56;
const TCCR1A: u16 = 0x4F;
const TCCR1B: u16 = 0x4E;
const OCR1AL: u16 = 0x4A;
const GTCCR: u16 = 0x43;
const EECR: u16 = 0x3C;
const EEDR: u16 = 0x3D;
const EEARL: u16 = 0x3E;
const EEARH: u16 = 0x3F;
const WDTCSR: u16 = 0x41;
const MCUCR: u16 = 0x55;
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

/// INT0's bit in GIMSK and GIFR, sections 9.3.2 and 9.3.3.
const INT0: u8 = 1 << 6;
const PCIE1: u8 = 1 << 5;
const PCIE0: u8 = 1 << 4;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 32;

/// An ATtiny84A as it is shipped, but undivided: at 8 MHz from its RC
/// oscillator.
fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

/// The fault a run stops with where the peripheral `peripheral` of U1, the
/// ATtiny84A under test, faults with `fault`.
fn in_attiny84a(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// Write the byte `value` to the data address `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

/// A chip on `board` with a vector table, table 9-1: a word for each of the 17
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 17 {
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

/// Section 24.3 has the parts, and sections 5.1 to 5.3 and figure 5-2 the
/// memories.
#[test]
fn every_part_of_the_attiny84a_is_built_from_its_description() {
    let chip = crate::attiny24a_family::attiny84a().unwrap();
    assert_eq!(chip.parts.len(), 7);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 23, the instruction set summary, has no multiply instructions.
#[test]
fn the_attiny84a_has_no_multiply_instructions() {
    assert!(!device().multiply);
}

/// Chapter 23 has RJMP and RCALL, but neither JMP nor CALL.
#[test]
fn the_attiny84a_has_neither_jmp_nor_call() {
    for opcode in [0x940C, 0x940E] {
        let mut mcu = build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny84a(fault)));
    }
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 10-3 and 10-7 the pins.
#[test]
fn the_models_have_the_attiny84as_vectors_and_pins() {
    let mut names = Vec::new();
    for planned in &device().models {
        names.push(&planned.name[..]);
        match &planned.model {
            Model::Exint { vectors, int, pcint, synchronous, general, .. } => {
                let mut expected =
                    exint::Vectors { int: [None; 8], pcint: [Some(2), Some(3), None, None] };
                expected.int[0] = Some(1);
                assert_eq!(*vectors, expected);
                assert_eq!(int[0], Some(pin('B', 2)));
                let port_a = (0..8).map(|bit| (bit, pin('A', bit as u8)));
                let port_b = (0..4).map(|bit| (bit + 8, pin('B', bit as u8)));
                assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b)));
                // Note 1 of table 7-1.
                assert_eq!((synchronous & 1, *general), (1, true));
            }
            Model::Timer8 { vectors, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (9, 10, 11));
                assert_eq!(*t, Some(pin('A', 3)));
                assert_eq!(*outputs, [Some(pin('B', 2)), Some(pin('A', 7))]);
            }
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                assert_eq!((vectors.capt, vectors.compa, vectors.compb), (5, 6, 7));
                assert_eq!((vectors.compc, vectors.ovf), (None, 8));
                assert_eq!((*channels, *icp, *t), (2, pin('A', 7), Some(pin('A', 4))));
                assert_eq!(*outputs, [Some(pin('A', 6)), Some(pin('A', 5)), None]);
            }
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (14, 512, 0x01FF));
            }
            Model::Wdt { vector, kind, .. } => {
                assert_eq!((*vector, *kind), (4, wdt::Kind::Single));
            }
            Model::System { .. } | Model::Gpior { .. } | Model::Gtccr { .. } => {}
            // Table 10-3: ADC0 to ADC7 are PA0 to PA7, AIN0 is PA1, AIN1 PA2
            // and AREF PA0.
            Model::Adc { vector, kind, inputs, comparator, ain0, ain1, aref, .. } => {
                assert_eq!((*vector, *comparator), (13, 12));
                assert_eq!(*kind, adc::Kind::Attiny24);
                let pa = |bit| Some(SignalPin::Port(pin('A', bit)));
                assert_eq!(*inputs, (0..8).map(pa).collect::<Vec<_>>());
                assert_eq!((*ain0, *ain1), (pin('A', 1), Some(pin('A', 2))));
                assert_eq!(*aref, Some(pin('A', 0)));
            }
            Model::Usi { vectors, data_in, data_out, usck, .. } => {
                assert_eq!((vectors.start, vectors.overflow), (15, 16));
                let pins = [data_in, data_out, usck].map(|pin| *pin);
                assert_eq!(pins, [6, 5, 4].map(|bit| pin('A', bit)));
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

/// Table 10-7: RESET is PB3. Sections 6.2.1 and 6.2.5: XTAL1 and XTAL2 are PB0
/// and PB1.
#[test]
fn reset_and_the_crystal_are_on_port_b() {
    assert_eq!(device().reset_pin, Some(SignalPin::Port(pin('B', 3))));
    let pb = |bit| SignalPin::Port(pin('B', bit));
    assert_eq!((device().xtal1, device().xtal2), (pb(0), Some(pb(1))));
}

/// Section 6.2.6: "The device is shipped with CKSEL = '0010', SUT = '10', and
/// CKDIV8 programmed. The default clock source setting is therefore the
/// Internal Oscillator running at 8.0 MHz with longest start-up time and an
/// initial system clock prescaling of 8, resulting in 1.0 MHz system clock."
#[test]
fn a_shipped_attiny84a_runs_from_its_rc_oscillator_at_1_mhz() {
    assert_eq!(Board::new(device()).starts_at(), Ok(1_000_000));
}

/// Table 6-1.
#[test]
fn the_reserved_clock_options_are_refused() {
    for cksel in [0b0001, 0b0011, 0b0101, 0b0111] {
        let why = format!("CKSEL = {cksel:04b} is reserved");
        assert_eq!(board().fuse("CKSEL", cksel).starts_at(), Err(why));
    }
}

/// Table 20-3: an external clock of up to 20 MHz, on CLKI, PB0.
#[test]
fn an_external_clock_goes_up_to_20_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(config(20_000_000).starts_at(), Ok(20_000_000));
    assert!(config(20_000_001).starts_at().unwrap_err().contains("highest frequency"));
}

/// Section 4.8.1: SP starts at RAMEND.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let mut mcu = build_for(board(), |a| {
        a.lds(16, SPL).lds(17, SPH).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(u16::from_le_bytes([mcu.cpu.r[16], mcu.cpu.r[17]]), RAM_END);
}

/// Section 10.3: PORTA and PORTB drive their pins where DDRA and DDRB have them
/// be outputs. Figure 1-1: port B has PB0 to PB3 only.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRA, 0xFF);
        store(a, PORTA, 0xA5);
        store(a, DDRB, 0b0100);
        store(a, PORTB, 0b0100);
        a.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let level = |name: &str| mcu.nets().level(mcu.pad(name).unwrap());
    for bit in 0..8 {
        let expected = if 0xA5 & 1 << bit != 0 { Level::High } else { Level::Low };
        assert_eq!(level(&format!("PA{bit}")), expected, "PA{bit}");
    }
    assert_eq!(level("PB2"), Level::High);
    assert!(mcu.pad("PB4").is_err());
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
    let crystal = || board().crystal(8_000_000).fuse("CKSEL", 0b1101);
    let int0 = |a: &mut Asm| store(a, GIMSK, INT0);
    let pcint10 = |a: &mut Asm| {
        store(a, PCMSK1, 1 << 2);
        store(a, GIMSK, PCIE1);
    };
    let (level, falling) = (0b00, 0b10);
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY] {
        let wakes = |sense: u8, setup: fn(&mut Asm)| {
            woken(crystal(), SE | mode | sense, "PB2", setup).unwrap()
        };
        assert!(wakes(falling, pcint10), "a pin change, {mode:#x}");
        assert_eq!(wakes(falling, int0), mode == 0, "an edge, {mode:#x}");
    }
    // A level has to be held until the chip is awake, and then interrupts
    // again and again: section 9.2.1.
    for mode in [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY] {
        let mut mcu = interrupted(crystal(), |a| {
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

/// Section 7.1.4: standby mode is for "an external crystal/resonator clock
/// option". On the RC oscillator the datasheet leaves it undefined.
#[test]
fn standby_mode_without_a_crystal_faults() {
    let mut mcu = build_for(board(), |a| {
        store(a, MCUCR, SE | STANDBY);
        a.sleep().halt();
    });
    let what = "a standby mode without a crystal or resonator as the clock source";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_attiny84a(fault)));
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

/// The cycles from the start of a chip on `board` to INT0's vector, the word
/// `vector`, where the program writes `register` to make INT0's sense the low
/// level with `pin` low. `mask` has the register that enables INT0, and its
/// bit.
fn level_written(board: Board, register: u16, mask: (u16, u8), pin: &str, vector: u16) -> u64 {
    let mut mcu = build_for(board, |a| {
        a.rjmp(8);
        while a.here() < 8 {
            a.nop();
        }
        store(a, register, 0b10);
        store(a, mask.0, mask.1);
        a.ldi(17, 0).sei().sts(register, 17);
        (0..20).for_each(|_| _ = a.nop());
        a.halt();
    });
    driver(&mut mcu, pin, Drive::Low);
    step_to(&mut mcu, vector)
}

/// A write of the sense control takes effect in MCUCR as soon as in the
/// ATmega328P's EICRA. The datasheet does not say how soon.
#[test]
fn the_sense_control_takes_effect_as_in_eicra() {
    let mega = Board::new(atmega328p::device()).unprogram("CKDIV8").skip_start_up();
    let tiny = level_written(board(), MCUCR, (GIMSK, INT0), "PB2", 1);
    assert_eq!(tiny, level_written(mega, exint::EICRA, (exint::EIMSK, 1), "PD2", 2));
}

/// Sections 9.3.2 and 9.3.3: INT0, PCIE1 and PCIE0 are bits 6 to 4 of GIMSK,
/// and the other bits read as zero.
#[test]
fn gimsk_has_the_masks_of_the_three_interrupts() {
    let mut mcu = build_for(board(), |a| {
        store(a, GIMSK, 0xFF);
        a.lds(20, GIMSK).lds(21, GIFR).halt();
    });
    driver(&mut mcu, "PB2", Drive::High);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (INT0 | PCIE1 | PCIE0, 0));
}

/// Section 9.3.3: PCIF0 is bit 4 of GIFR for PCINT7 to 0 on port A, and PCIF1
/// bit 5 for PCINT11 to 8 on port B. Each clears by writing a one to it alone.
#[test]
fn a_pin_change_sets_its_groups_flag_in_gifr() {
    let mut mcu = build_for(board(), |a| {
        store(a, 0x32, 1 << 7);
        store(a, PCMSK1, 1 << 2);
        (0..40).for_each(|_| _ = a.nop());
        a.lds(20, GIFR);
        store(a, GIFR, PCIE0);
        a.lds(21, GIFR).halt();
    });
    let pa7 = driver(&mut mcu, "PA7", Drive::Low);
    let pb2 = driver(&mut mcu, "PB2", Drive::Low);
    mcu.start().unwrap();
    for pin in [pa7, pb2] {
        mcu.driver_schedule(pin, Drive::High, mcu.time_of_cycle(20));
    }
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (PCIE1 | PCIE0, PCIE1));
}

/// Section 11.9: Timer/Counter0 toggles OC0A, PB2, on compare match in CTC
/// mode, and requests vector 10 of table 9-1, TIM0_COMPA.
#[test]
fn timer_0_toggles_pb2_and_interrupts() {
    let mut mcu = interrupted(board(), |a| {
        store(a, DDRB, 1 << 2);
        store(a, OCR0A, 99);
        store(a, TCCR0A, 0b0100_0010);
        store(a, TIMSK0, 1 << 1);
        store(a, TCCR0B, 1);
        a.sei().halt();
    });
    let pb2 = mcu.pad("PB2").unwrap();
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 9);
    let edges: Vec<_> = mcu.nets().history(pb2).iter().map(|&(at, _)| at).collect();
    // 100 cycles of 125 ns.
    let [.., a, b, c] = edges[..] else { panic!("{edges:?}") };
    assert_eq!([b - a, c - b], [Time::from_ns(12_500); 2]);
}

/// Section 12.11: Timer/Counter1 toggles OC1A, PA6, on compare match in CTC
/// mode.
#[test]
fn timer_1_toggles_pa6() {
    let mut mcu = build_for(board(), |a| {
        store(a, DDRA, 1 << 6);
        store(a, OCR1AL + 1, 1);
        store(a, OCR1AL, 0x8F);
        store(a, TCCR1A, 0b0100_0000);
        store(a, TCCR1B, 0b0000_1001);
        let done = a.here();
        a.nop().rjmp(done);
    });
    let pa6 = mcu.pad("PA6").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(300)), Ok(Stop::Deadline));
    let edges: Vec<_> = mcu.nets().history(pa6).iter().map(|&(at, _)| at).collect();
    let [.., a, b] = edges[..] else { panic!("{edges:?}") };
    // 400 cycles of 125 ns.
    assert_eq!(b - a, Time::from_us(50));
}

/// Section 13.3.1: TSM, bit 7 of GTCCR, holds PSR10, bit 0, set, which "keeps
/// the corresponding Prescaler Reset signals asserted", so that both timers
/// halt.
#[test]
fn tsm_in_gtccr_halts_the_timers() {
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
/// back. Table 5-1: erase and write take 3.4 ms. EE_RDY is vector 15.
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
/// oscillator, 16 ms, and with WDIE takes vector 5 of table 9-1.
#[test]
fn the_watchdog_interrupts_after_16_ms() {
    let mut mcu = interrupted(board(), |a| {
        store(a, WDTCSR, 1 << 6);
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
        a.lds(18, 0x54);
        store(a, WDTCSR, 1 << 3);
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
        store(a, 0x20, 0b0100);
        (0..20).for_each(|_| _ = a.nop());
        store(a, 0x20, 0);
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
        (0x47, "DWDR"),
        // Chapter 22 has these reserved.
        (0x22, "a reserved I/O register"),
        (0x29, "a reserved I/O register"),
        (0x31, "a reserved I/O register"),
    ] {
        let fault = in_attiny84a(ComponentFault::Unmodelled { what });
        assert_eq!(mcu.read(address, Size::Byte), Err(fault), "{address:#x}");
    }
}

/// Section 8.2.2: a low level on RESET, PB3, resets the chip, longer than tRST
/// of table 20-4.
#[test]
fn a_low_level_on_pb3_resets_the_chip() {
    let mut mcu = build_for(board(), |a| {
        a.lds(20, 0x54).halt();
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

/// Note 7 of table 20-1: PB3 "has a weak drive strength as compared to regular
/// I/O pins". With RSTDISBL programmed it is an output, which sinks 5 mA at 1.0
/// V in figure 21-142, or through 200 Ω. PB2 has 0.6 V at 10 mA, or 60 Ω.
#[test]
fn pb3_as_an_output_drives_weakly() {
    let mut mcu = build_for(board().program("RSTDISBL"), |a| {
        store(a, DDRB, 0b1100);
        a.halt();
    });
    let rails = mcu.rails;
    for (pin, ohms) in [("PB3", 200.0), ("PB2", 60.0)] {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        let [low, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
        assert!((low - vcc * ohms / (1_000.0 + ohms)).abs() < 1e-6, "{pin}: {low} V");
    }
}
