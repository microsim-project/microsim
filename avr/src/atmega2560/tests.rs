//! The ATmega2560 at its pins, from DS40002211A.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use super::*;
use crate::device::{Model, Pin, SignalPin};
use crate::spm::Sections;
use crate::testing::{Board, WATCHDOG_HZ, elf_load_for, in_u1};
use crate::{exint, timer8, timer16};

/// An ATmega2560 on a 16 MHz crystal, undivided, with the JTAG interface
/// off, so that PF7 to PF4 are the firmware's: the low power crystal
/// oscillator for 8 to 16 MHz with the longest start-up, as Arduino's Mega
/// 2560 has it.
fn board() -> Board {
    Board::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up()
}

/// The fault a run stops with where U1, the ATmega2560 under test, faults
/// with `fault`.
fn in_atmega2560(fault: ComponentFault) -> Fault {
    in_u1("ATmega2560-16AU", fault)
}

fn pin(port: char, bit: u8) -> Pin {
    Pin { port, bit }
}

/// A driver on the pad `name`, from a bench of its own.
fn bench(mcu: &mut Standalone, name: &str) -> DriverId {
    let pad = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(pad, bench, Electrical::PLACEHOLDER)
}

#[test]
fn every_part_of_the_atmega2560_is_built_from_its_description() {
    for name in [PART, "ATmega2560V-8AU"] {
        let device = part(name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
        assert!(device.three_byte_pc());
    }
}

/// Table 14-1 has the vectors, counted from 0 here as the core counts them,
/// and tables 13-6 to 13-33 the pins.
#[test]
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn the_models_have_the_atmega2560s_vectors_and_pins() {
    for planned in &device().models {
        match &planned.model {
            // Tables 13-12 and 13-15: INT0 to INT3 on PD0 to PD3, and INT4
            // to INT7 on PE4 to PE7. Tables 13-6, 13-15, 13-27 and 13-30:
            // PCINT0 to 7 on port B, PCINT8 on PE0, PCINT9 to 15 on PJ0 to
            // PJ6 and PCINT16 to 23 on port K.
            Model::Exint { vectors, int, pcint, .. } => {
                let expected = exint::Vectors {
                    int: [1, 2, 3, 4, 5, 6, 7, 8].map(Some),
                    pcint: [Some(9), Some(10), Some(11), None],
                };
                assert_eq!(*vectors, expected);
                let ports = ['D', 'D', 'D', 'D', 'E', 'E', 'E', 'E'];
                let expected: [Option<Pin>; 8] =
                    std::array::from_fn(|n| Some(pin(ports[n], n as u8)));
                assert_eq!(*int, expected);
                let mut expected: Vec<_> = (0..8).map(|bit| (bit, pin('B', bit as u8))).collect();
                expected.push((8, pin('E', 0)));
                expected.extend((0..7).map(|bit| (9 + bit, pin('J', bit as u8))));
                expected.extend((0..8).map(|bit| (16 + bit, pin('K', bit as u8))));
                assert_eq!(*pcint, expected);
            }
            // Table 14-1: SPI, STC is vector 25, counted from 1. Table 13-6:
            // SS, SCK, MOSI and MISO are PB0 to PB3.
            Model::Spi { vector, ss, sck, mosi, miso, .. } => {
                assert_eq!(*vector, 24);
                let pb = |bit| pin('B', bit);
                assert_eq!([*ss, *sck, *mosi, *miso], [pb(0), pb(1), pb(2), pb(3)]);
            }
            // Chapter 33 has the registers, and tables 13-12, 13-15, 13-24
            // and 13-27 RXDn and TXDn on PE0 and PE1, PD2 and PD3, PH0 and
            // PH1, and PJ0 and PJ1.
            Model::Usart { vectors, txd, rxd, .. } => {
                let (base, first, rx, tx) = match &planned.name[..] {
                    "USART0" => (0xC0, 25, pin('E', 0), pin('E', 1)),
                    "USART1" => (0xC8, 36, pin('D', 2), pin('D', 3)),
                    "USART2" => (0xD0, 51, pin('H', 0), pin('H', 1)),
                    _ => (0x130, 54, pin('J', 0), pin('J', 1)),
                };
                let addresses: Vec<u16> = [0, 1, 2, 4, 5, 6].map(|offset| base + offset).into();
                assert_eq!(planned.addresses, addresses, "{}", planned.name);
                assert_eq!((vectors.rx, vectors.udre, vectors.tx), (first, first + 1, first + 2));
                assert_eq!((*txd, *rxd), (tx, rx), "{}", planned.name);
            }
            // Tables 13-6, 13-12 and 13-21: OC0A on PB7, T0 on PD7 and OC0B
            // on PG5.
            Model::Timer8 { vectors, kind: timer8::Kind::Pwm, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (21, Some(22), 23));
                assert_eq!(*t, Some(pin('D', 7)));
                assert_eq!(*outputs, [Some(pin('B', 7)), Some(pin('G', 5))]);
            }
            // Table 14-1 has the vectors, and tables 13-6 and 13-24 OC2A on
            // PB4 and OC2B on PH6.
            Model::Timer8 { vectors, kind: timer8::Kind::Asynchronous, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (13, Some(14), 15));
                assert_eq!(*t, None);
                assert_eq!(*outputs, [Some(pin('B', 4)), Some(pin('H', 6))]);
            }
            // Tables 13-6, 13-12, 13-15, 13-24 and 13-33: ICPn, Tn and OCnA
            // to OCnC of each timer, which has three compare units, section
            // 17.1.
            Model::Timer16 { vectors, channels, icp, t, outputs, .. } => {
                let (first, icp_pin, t_pin, ocn) = match &planned.name[..] {
                    "TC1" => (16, pin('D', 4), pin('D', 6), [5, 6, 7].map(|bit| pin('B', bit))),
                    "TC3" => (31, pin('E', 7), pin('E', 6), [3, 4, 5].map(|bit| pin('E', bit))),
                    "TC4" => (41, pin('L', 0), pin('H', 7), [3, 4, 5].map(|bit| pin('H', bit))),
                    _ => (46, pin('L', 1), pin('L', 2), [3, 4, 5].map(|bit| pin('L', bit))),
                };
                assert_eq!(*t, Some(t_pin), "{}", planned.name);
                let expected = timer16::Vectors {
                    capt: first,
                    compa: first + 1,
                    compb: first + 2,
                    compc: Some(first + 3),
                    ovf: first + 4,
                };
                assert_eq!((*vectors, *channels, *icp), (expected, 3, icp_pin), "{}", planned.name);
                assert_eq!(*outputs, ocn.map(Some), "{}", planned.name);
            }
            // Section 9.2.1.1: EEAR11 to 0 can be written, all of which 4 KB
            // takes.
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (30, 4096, 0x0FFF));
            }
            // Table 14-1: ADC is vector 30 and ANALOG COMP 29, counted from
            // 1. Tables 13-18 and 13-30: ADC0 to ADC7 on port F and ADC8 to
            // ADC15 on port K. Table 13-15: AIN0 on PE2 and AIN1 on PE3.
            Model::Ac { .. } => panic!("the ATmega2560's comparator is the ADC's"),
            Model::Ccp { .. }
            | Model::Remap { .. }
            | Model::Tocpm { .. }
            | Model::TwiSlave { .. } => {
                panic!("the ATmega2560 has no CCP")
            }
            Model::Portcr { .. } => panic!("the ATmega2560 has no PORTCR"),
            Model::RamInterface { .. } => panic!("the ATmega2560 has no RAM interface"),
            Model::Adc { vector, inputs, comparator, ain, .. } => {
                let port = |channel: u8| if channel < 8 { 'F' } else { 'K' };
                let channel = |n| Some(SignalPin::Port(pin(port(n), n % 8)));
                assert_eq!((*vector, inputs), (29, &(0..16).map(channel).collect()));
                assert_eq!((*comparator, ain), (28, &vec![pin('E', 2), pin('E', 3)]));
            }
            // Tables 13-3, 13-9 and 13-21: AD0 to AD7 on port A, A8 to A15
            // on port C, and WR, RD and ALE on PG0 to PG2. Section 9.1:
            // external memory follows SRAM, from 0x2200.
            Model::Xmem { ad, a, ale, rd, wr, external, .. } => {
                assert_eq!(*ad, std::array::from_fn(|bit| pin('A', bit as u8)));
                assert_eq!(*a, std::array::from_fn(|bit| pin('C', bit as u8)));
                assert_eq!((*wr, *rd, *ale), (pin('G', 0), pin('G', 1), pin('G', 2)));
                assert_eq!(*external, 0x2200);
            }
            // Table 14-1: TWI is vector 40, counted from 1. Table 13-12: SCL
            // and SDA are PD0 and PD1.
            Model::Twi { vector, scl, sda, wake_aborts, .. } => {
                assert!(*wake_aborts);
                assert_eq!((*vector, *scl, *sda), (39, pin('D', 0), pin('D', 1)));
            }
            // Table 14-1: WDT is vector 13, counted from 1.
            Model::Wdt { vector, .. } => assert_eq!(*vector, 12),
            // Table 14-1: SPM READY is vector 41, counted from 1. Table 30-7:
            // pages of 128 words. Table 29-14: the NRWW section is the last
            // 4096 words.
            Model::Spm { flash, .. } => {
                assert_eq!((flash.page_words, flash.words), (128, 0x2_0000));
                let sections = Sections::Two { rww_words: 0x1_F000, lock_bits: 0x3F, vector: 40 };
                assert_eq!(flash.sections, sections);
            }
            Model::System { .. } | Model::Gpior { .. } | Model::Gtccr { .. } => {}
            other => panic!("{other:?}"),
        }
    }
    let names: Vec<_> = device().models.iter().map(|planned| &planned.name[..]).collect();
    let expected = [
        "XMEM", "EXINT", "EEPROM", "ADC", "TC0", "TC2", "TC1", "TC3", "TC4", "TC5", "USART0",
        "USART1", "USART2", "USART3", "SPI", "TWI", "WDT", "SYSTEM", "GPIOR", "SPM", "GTCCR",
    ];
    assert_eq!(names, expected);
}

/// Section 2.3.14: RESET is a pin of its own, not a port's.
#[test]
fn reset_is_a_pin_of_its_own() {
    assert_eq!(device().reset_pin, Some(SignalPin::Dedicated));
}

/// Sections 2.3.15 and 2.3.16: XTAL1 and XTAL2 are pins of their own.
#[test]
fn xtal1_and_xtal2_are_pins_of_their_own() {
    assert_eq!(
        (device().xtal1, device().xtal2),
        (SignalPin::Dedicated, Some(SignalPin::Dedicated))
    );
    let mcu = board().build().unwrap();
    let names = ["XTAL1", "XTAL2"].map(|pin| mcu.nets().name(mcu.pad(pin).unwrap()));
    assert_eq!(names, ["XTAL1", "XTAL2"]);
}

/// Section 10.3.1: the chip is shipped with the internal RC oscillator at
/// 8.0 MHz and CKDIV8 programmed, "resulting in 1.0MHz system clock".
#[test]
fn a_shipped_atmega2560_runs_from_the_internal_rc_oscillator_at_1_mhz() {
    let config = Board::new(device());
    assert_eq!(config.starts_at(), Ok(1_000_000));
}

/// Table 10-1: CKSEL 0001 is reserved.
#[test]
fn the_reserved_clock_option_is_refused() {
    let why = "CKSEL = 0001 is reserved".to_string();
    assert_eq!(board().fuse("CKSEL", 0b0001).starts_at(), Err(why));
}

/// Table 10-13: an external clock of 0 to 16 MHz.
#[test]
fn an_external_clock_goes_up_to_16_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).fuse("SUT", 0b10).external_clock(hz);
    assert_eq!(config(16_000_000).starts_at(), Ok(16_000_000));
    let why = "U1 (ATmega2560-16AU): SYSTEM: a clock on XTAL1 above the highest frequency for an external clock, which the datasheet leaves undefined";
    assert_eq!(config(16_000_001).starts_at(), Err(why.into()));
}

/// Table 10-5: the full swing crystal oscillator, CKSEL 011x, runs a crystal
/// of 0.4 to 16 MHz.
#[test]
fn the_full_swing_crystal_oscillator_goes_up_to_16_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0111).crystal(hz);
    assert_eq!(config(16_000_000).starts_at(), Ok(16_000_000));
    assert_eq!(config(400_000).starts_at(), Ok(400_000));
    let why = config(20_000_000).starts_at().unwrap_err();
    assert!(why.contains("the range of the full swing crystal oscillator (CKSEL)"), "{why}");
}

/// Table 10-3: the low power crystal oscillator, CKSEL 1111, runs a crystal
/// of 8 to 16 MHz.
#[test]
fn the_low_power_crystal_oscillator_runs_8_to_16_mhz_with_cksel_111x() {
    assert_eq!(board().starts_at(), Ok(16_000_000));
    let why = board().crystal(4_000_000).starts_at().unwrap_err();
    assert!(why.contains("the range of the low power crystal oscillator (CKSEL)"), "{why}");
}

/// Table 10-8: the low-frequency crystal oscillator starts 14 CK after a
/// reset, whatever CKSEL0, with the time-out SUT selects. SUT = 11 is
/// reserved.
#[test]
fn the_low_frequency_crystal_oscillator_starts_after_14_ck() {
    let config = |cksel, sut| board().crystal(32_768).fuse("CKSEL", cksel).fuse("SUT", sut);
    for cksel in [0b0100, 0b0101] {
        for (sut, time_out) in [(0b00, 0), (0b01, 512), (0b10, 8 * 1024)] {
            let delay = config(cksel, sut).config.delay(32_768, WATCHDOG_HZ).unwrap();
            assert_eq!((delay.ck, delay.time_out), (14, time_out));
        }
        let why = format!("SUT = 11 is reserved for CKSEL = {cksel:04b}");
        assert_eq!(config(cksel, 0b11).config.delay(32_768, WATCHDOG_HZ), Err(why));
    }
}

/// Table 10-10: the internal RC oscillator starts 14 CK after a reset, with
/// the time-out SUT selects. There is no RSTDISBL to lengthen it.
#[test]
fn the_internal_rc_oscillator_starts_after_14_ck() {
    let config = |sut| board().fuse("CKSEL", 0b0010).fuse("SUT", sut);
    for (sut, time_out) in [(0b00, 0), (0b01, 512), (0b10, 8 * 1024)] {
        let delay = config(sut).config.delay(8_000_000, WATCHDOG_HZ).unwrap();
        assert_eq!((delay.ck, delay.time_out), (14, time_out));
    }
}

/// Blinks PB7, which Arduino's Mega 2560 has an LED on, every 64 cycles.
const BLINK: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sbi DDRB, 7
    loop:
        sbi PINB, 7         ; toggle, section 13.2.2
        ldi r16, 20
    wait:
        dec r16
        brne wait
        rjmp loop
    "
);

/// Section 13.2.2: "Writing a logic one to PINxn toggles the value of
/// PORTxn". The chip runs at the crystal's 16 MHz with CKDIV8 unprogrammed.
#[test]
fn a_program_blinks_pb7() {
    let mut mcu = elf_load_for(board(), BLINK);
    let pb7 = mcu.pad("PB7").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(20)), Ok(Stop::Deadline));
    let history = mcu.nets().history(pb7);
    let toggles: Vec<_> = history.iter().filter(|&&(_, level)| level != Level::Floating).collect();
    assert!(toggles.len() > 4, "{history:?}");
    // sbi takes 2 cycles, ldi 1, the wait 20 * 3 - 1, and rjmp 2: 64 cycles
    // of 62.5 ns.
    let period = toggles[2].0 - toggles[1].0;
    assert_eq!(period, Time::from_ns(4_000));
}

/// Sections 13.4.23 to 13.4.34: ports H to L are in the extended I/O space,
/// from 0x100, which only LDS, STS and the other loads and stores reach.
#[test]
fn ports_h_to_l_are_driven_through_the_extended_io_space() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0xFF
            sts DDRH, r16
            sts DDRL, r16
            ldi r16, 0x81
            sts PORTH, r16
            ldi r16, 0x7E
            sts PORTL, r16
            lds r20, PINL
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let level = |mcu: &Standalone, name| mcu.nets().level(mcu.pad(name).unwrap());
    assert_eq!(
        [level(&mcu, "PH0"), level(&mcu, "PH1"), level(&mcu, "PH7")],
        [Level::High, Level::Low, Level::High]
    );
    assert_eq!(
        [level(&mcu, "PL0"), level(&mcu, "PL1"), level(&mcu, "PL7")],
        [Level::Low, Level::High, Level::Low]
    );
    assert_eq!(mcu.cpu.r[20], 0x7E);
}

/// Section 2.3.7: port G has six pins, PG5 to PG0.
#[test]
fn port_g_has_six_pins() {
    let mcu = board().build().unwrap();
    assert!(mcu.pad("PG0").is_ok() && mcu.pad("PG5").is_ok());
    assert!(mcu.pad("PG6").is_err());
}

/// Section 15.2.2: INT7 to INT4 sense the edges EICRB selects. Table 14-1
/// has INT7's vector at 0x0010.
#[test]
fn a_rising_edge_on_int7_interrupts() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            jmp main
            .org INT7_vect_num * 4, 0xff
            jmp int7
            .org _VECTORS_SIZE, 0xff
        int7:
            inc r20
            reti
        main:
            ldi r16, (1 << ISC71) | (1 << ISC70)
            sts EICRB, r16          ; INT7 rising
            ldi r16, 1 << INT7
            out EIMSK, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let driver = bench(&mut mcu, "PE7");
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0);
    mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Sections 15.2.1 to 15.2.3: every bit of EICRA, EICRB and EIMSK is there,
/// for INT0 to INT7.
#[test]
fn eicra_eicrb_and_eimsk_have_every_bit() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0xFF
            sts EICRA, r16
            sts EICRB, r16
            out EIMSK, r16
            lds r20, EICRA
            lds r21, EICRB
            in r22, EIMSK
            ldi r16, 0
            out EIMSK, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]], [0xFF, 0xFF, 0xFF]);
}

/// Section 15: "The pin change interrupt PCI2 will trigger if any enabled
/// PCINT23:16 pin toggles", and table 14-1 has its vector at 0x0016.
/// PCINT16 is PK0, table 13-30.
#[test]
fn a_change_on_pk0_raises_pin_change_interrupt_2() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            jmp main
            .org PCINT2_vect_num * 4, 0xff
            jmp pcint2
            .org _VECTORS_SIZE, 0xff
        pcint2:
            inc r20
            reti
        main:
            ldi r16, 1 << PCINT16
            sts PCMSK2, r16
            ldi r16, 1 << PCIE2
            sts PCICR, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let driver = bench(&mut mcu, "PK0");
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Section 9.2.1.1: EEAR11 to EEAR0 address the 4K bytes of EEPROM, and bits
/// 15 to 12 read as zero. An erased EEPROM reads 0xFF.
#[test]
fn eear_reaches_the_top_of_the_4_kb_eeprom() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0xFF
            out EEARL, r16
            out EEARH, r16
            in r20, EEARH
            sbi EECR, EERE
            in r21, EEDR
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21]], [0x0F, 0xFF]);
}

/// Section 7.6: a call pushes the return address as three bytes, and RET
/// pops three.
#[test]
fn a_call_pushes_three_bytes() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            rcall sub
        done:
            rjmp done
        sub:
            in r20, SPL
            in r21, SPH
            ret
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(u16::from_le_bytes([mcu.cpu.r[20], mcu.cpu.r[21]]), RAM_END - 3);
    assert_eq!(mcu.cpu.sp, RAM_END);
}

/// What the model does not have faults, naming the register: here OCDR, the
/// on-chip debug register (section 27.9.1).
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    let unmodelled = |what| Err(in_atmega2560(ComponentFault::Unmodelled { what }));
    assert_eq!(mcu.read(0x51, Size::Byte), unmodelled("OCDR"));
}

/// Section 8.2: past the internal SRAM, at 0x2200, is the external memory
/// interface's. Section 9.1.1: while SRE is clear, that space "is not
/// mapped into the internal SRAM", and the datasheet does not say what an
/// access there does. So a load there faults.
#[test]
fn a_load_past_the_internal_sram_with_the_interface_off_faults() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            lds r20, 0x2200
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let what = "an access above SRAM while the external memory interface is off (SRE)";
    let fault = PeripheralFault::Undefined { what };
    let fault = ComponentFault::Peripheral { peripheral: "XMEM".to_owned(), fault };
    assert_eq!(mcu.run(100), Err(in_atmega2560(fault)));
}

/// Section 17.11: Timer/Counter5's registers are in the extended I/O space,
/// from 0x120. In CTC mode to OCR5A (table 17-2) it clears at OCR5A, whose
/// flag OCF5A requests TIMER5_COMPA, vector 49 of table 14-1.
#[test]
fn timer5_compare_a_interrupts_at_its_own_addresses() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            jmp main
            .org TIMER5_COMPA_vect_num * 4, 0xff
            jmp compa
            .org _VECTORS_SIZE, 0xff
        compa:
            inc r20
            reti
        main:
            ldi r16, 0
            sts OCR5AH, r16
            ldi r16, 0x40
            sts OCR5AL, r16
            ldi r16, (1 << WGM52) | (1 << CS50)
            sts TCCR5B, r16         ; CTC to OCR5A at clk/1
            ldi r16, 1 << OCIE5A
            sts TIMSK5, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    // The counter starts in the program's first 20 cycles and matches 0x40
    // cycles later, and then every 0x41: four times in 300 cycles, the last
    // early enough for its handler to run, and the fifth after them.
    assert_eq!(mcu.run(300), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 4);
    assert_eq!(mcu.run(60), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 5);
}

/// Timer/Counter2 as Arduino's `init()` and `analogWrite(10, 64)` set it
/// up on a Mega: phase correct PWM at clk/64, with OC2A on PB4. Section
/// 20.4.4: phase correct PWM runs at fclk_I/O / (N 510), here a period of
/// 32640 cycles. Non-inverting, OC2A is set on the match counting down and
/// cleared on the one counting up (table 20-4): high for the 128 counts
/// from 64 down to 0 and back, 8192 cycles.
#[test]
fn timer2_drives_phase_correct_pwm_on_pb4() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 1 << CS22
            sts TCCR2B, r16         ; clk/64
            ldi r16, 1 << WGM20
            sts TCCR2A, r16         ; phase correct, TOP 0xFF
            sbi DDRB, 4
            ldi r16, 64
            sts OCR2A, r16
            ldi r16, (1 << COM2A1) | (1 << WGM20)
            sts TCCR2A, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(200_000), Ok(Stop::Deadline));
    let pb4 = mcu.pad("PB4").unwrap();
    let cycle = |time| (0..).find(|&cycle| mcu.time_of_cycle(cycle) >= time).unwrap();
    let history = mcu.nets().history(pb4);
    let changes: Vec<(u64, Level)> = history
        .iter()
        .map(|&(time, level)| (cycle(time), level))
        .filter(|&(c, _)| c > 40_000)
        .collect();
    assert!(changes.len() > 6, "{changes:?}");
    for pair in changes.windows(2) {
        let expected = if pair[0].1 == Level::High { 8192 } else { 32640 - 8192 };
        assert_eq!(pair[1].0 - pair[0].0, expected, "{changes:?}");
    }
}
