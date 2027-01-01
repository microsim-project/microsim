//! The ATmega16U2 at its pins, from Atmel-7799E.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use super::*;
use crate::device::{FlowPins, Model, Pin, SignalPin};
use crate::spm::Sections;
use crate::testing::{Board, dm_pull_down, elf_load_for, in_u1, pd2_read};
use crate::{exint, usb, wdt};

/// An ATmega16U2 on a 16 MHz crystal, undivided, with the hardware boot
/// entry off.
fn board() -> Board {
    Board::new(device()).crystal(16_000_000).unprogram("CKDIV8").unprogram("HWBE").skip_start_up()
}

/// The fault a run stops with where U1, the ATmega16U2 under test, faults
/// with `fault`.
fn in_atmega16u2(fault: ComponentFault) -> Fault {
    in_u1("ATmega16U2-AU", fault)
}

fn pin(port: char, bit: u8) -> Pin {
    Pin { port, bit }
}

#[test]
fn every_part_of_the_atmega16u2_is_built_from_its_description() {
    for name in [PART, "ATmega16U2-MU"] {
        let device = part(name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Chapter 29, the instruction set summary, has no multiply instructions,
/// and DS40002198B table 5-1 has AVRe without them.
#[test]
fn the_atmega16u2_has_no_multiply_instructions() {
    assert!(!device().multiply());
}

/// Table 11-1 has the vectors, counted from 0 here as the core counts them,
/// and tables 12-3, 12-6 and 12-9 the pins.
#[test]
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn the_models_have_the_atmega16u2s_vectors_and_pins() {
    for planned in &device().models {
        match &planned.model {
            Model::Ac { vector, ain0, negatives, .. } => {
                assert_eq!(*vector, 26);
                // Figure 1-1.
                assert_eq!(ain0, &pin('D', 1));
                let ports = [('D', 2), ('C', 2), ('D', 4), ('D', 5), ('D', 6), ('D', 7)];
                assert_eq!(negatives, &ports.map(|(port, bit)| pin(port, bit)));
            }
            Model::Adc { .. } => panic!("the ATmega16U2 has no ADC"),
            // INT0 to INT3 are on PD0 to PD3, INT4 on PC7, INT5 on PD4, and
            // INT6 and INT7 on PD6 and PD7. PCINT0 to PCINT7 are on port B,
            // and PCINT8 to PCINT12 on PC6, PC5, PC4, PC2 and PD5.
            Model::Exint { vectors, int, pcint, .. } => {
                let vector = [1, 2, 3, 4, 5, 6, 7, 8].map(Some);
                let expected =
                    exint::Vectors { int: vector, pcint: [Some(9), Some(10), None, None] };
                assert_eq!(*vectors, expected);
                let pins = [
                    ('D', 0),
                    ('D', 1),
                    ('D', 2),
                    ('D', 3),
                    ('C', 7),
                    ('D', 4),
                    ('D', 6),
                    ('D', 7),
                ];
                assert_eq!(*int, pins.map(|(port, bit)| Some(pin(port, bit))));
                let mut expected: Vec<_> = (0..8).map(|bit| (bit, pin('B', bit as u8))).collect();
                let port_c = [(8, 'C', 6), (9, 'C', 5), (10, 'C', 4), (11, 'C', 2)];
                expected.extend(port_c.map(|(n, port, bit)| (n, pin(port, bit))));
                expected.push((12, pin('D', 5)));
                assert_eq!(*pcint, expected);
            }
            // Table 11-1: SPI, STC is vector 23, counted from 1. Table 12-3:
            // SS, SCLK, MOSI and MISO are PB0 to PB3.
            Model::Spi { vector, ss, sck, mosi, miso, .. } => {
                assert_eq!(*vector, 22);
                let pb = |bit| pin('B', bit);
                assert_eq!([*ss, *sck, *mosi, *miso], [pb(0), pb(1), pb(2), pb(3)]);
            }
            // The model names its registers by the USART's number: UCSR1A
            // to UDR1, section 18.11.
            Model::Usart { vectors, txd, rxd, xck, flow, .. } => {
                assert_eq!(planned.addresses, [0xC8, 0xC9, 0xCA, 0xCC, 0xCD, 0xCE, 0xCB]);
                let flow_pins =
                    FlowPins { rts: pin('D', 6), cts: pin('D', 7), override_direction: true };
                assert_eq!(*flow, Some(flow_pins));
                assert_eq!((vectors.rx, vectors.udre, vectors.tx), (23, 24, 25));
                assert_eq!((*txd, *rxd, *xck), (pin('D', 3), pin('D', 2), pin('D', 5)));
            }
            // Tables 12-3 and 12-9: OC0A on PB7, OC0B on PD0 and T0 on PD7.
            Model::Timer8 { vectors, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (19, Some(20), 21));
                assert_eq!(*t, Some(pin('D', 7)));
                assert_eq!(*outputs, [Some(pin('B', 7)), Some(pin('D', 0))]);
            }
            // Section 16.1: three compare units. ICP1 is on PC7, and OC1A,
            // OC1B and OC1C on PC6, PC5 and PB7.
            Model::Timer16 { vectors, channels, icp, outputs, .. } => {
                assert_eq!((vectors.capt, vectors.compa, vectors.compb), (14, 15, 16));
                assert_eq!((vectors.compc, vectors.ovf), (Some(17), 18));
                assert_eq!((*channels, *icp), (3, pin('C', 7)));
                let expected = [pin('C', 6), pin('C', 5), pin('B', 7)].map(Some);
                assert_eq!(*outputs, expected);
            }
            // Section 7.5.1: EEAR11 to 0 can be written, of which 512 bytes
            // take nine.
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (27, 512, 0x0FFF));
            }
            Model::System { clock_switch, pll, .. } => {
                assert!(*clock_switch);
                assert_eq!(*pll, Some(crate::pll::Kind::Prescaled));
            }
            // Table 11-1: USB General and USB Endpoint are vectors 12 and
            // 13, counted from 1. Section 2.2 has no VBUS pin. Section 20.1:
            // 176 bytes of DPRAM.
            Model::Usb { kind, vectors, dpram, vbus, .. } => {
                assert_eq!(*kind, usb::Kind::WithoutVbus);
                assert_eq!(*vectors, usb::Vectors { general: 11, endpoint: 12 });
                assert_eq!(*dpram, usb::endpoints::Dpram::as_on_the_atmega16u2());
                assert_eq!(dpram.size, 176);
                assert!(!vbus);
            }
            Model::Gpior { .. } | Model::Gtccr { .. } => {}
            Model::Timer10 { .. } | Model::Timer8Or16 { .. } => {
                panic!("{} is modelled", planned.name)
            }
            Model::Xmem { .. } => panic!("the ATmega16U2 has no external memory interface"),
            Model::Twi { .. } => panic!("the ATmega16U2 has no TWI"),
            Model::Usi { .. } => panic!("the ATmega16U2 has no USI"),
            Model::Lin { .. } => panic!("the ATmega16U2 has no LIN controller"),
            Model::Ccp { .. }
            | Model::Remap { .. }
            | Model::Tocpm { .. }
            | Model::TwiSlave { .. } => {
                panic!("the ATmega16U2 has no CCP")
            }
            Model::Portcr { .. } => panic!("the ATmega16U2 has no PORTCR"),
            Model::RamInterface { .. } => panic!("the ATmega16U2 has no RAM interface"),
            Model::Vlm { .. } => panic!("the ATmega16U2 has no VCC level monitor"),
            Model::FastTimer { .. } => panic!("the ATmega16U2 has no such timer"),
            // Table 11-1: WDT is vector 14, counted from 1. Section 10.5.3:
            // WDTCKD has the early warning and the clock divider.
            Model::Wdt { kind, vector, .. } => {
                assert_eq!(planned.addresses, [0x60, 0x62]);
                assert_eq!((*kind, *vector), (wdt::Kind::EarlyWarning, 13));
            }
            // Table 11-1: SPM READY is vector 29, counted from 1. Tables
            // 23-11 and 23-12: 128 pages of 64 words, 96 of them in the
            // RWW section.
            Model::Spm { flash, .. } => {
                let Sections::Two { rww_words, vector, .. } = flash.sections else {
                    panic!("{:?}", flash.sections);
                };
                assert_eq!(vector, 28);
                let (pages, rww) = (flash.words / flash.page_words, rww_words);
                assert_eq!((flash.page_words, pages, rww), (64, 128, 96 * 64));
            }
        }
    }
    let names: Vec<_> = device().models.iter().map(|planned| &planned.name[..]).collect();
    let expected = [
        "EXINT",
        "EEPROM",
        "AC",
        "TC0",
        "TC1",
        "USART1",
        "SPI",
        "WDT",
        "USB_DEVICE",
        "SYSTEM",
        "GPIOR",
        "SPM",
        "GTCCR",
    ];
    assert_eq!(names, expected);
}

/// Section 2.2.12: RESET is PC1, an I/O pin with RSTDISBL programmed.
#[test]
fn reset_is_pc1() {
    assert_eq!(device().reset_pin, Some(SignalPin::Port(pin('C', 1))));
}

/// Table 25-5: the chip is shipped with CKSEL 1110, the low power crystal
/// oscillator for 8 to 16 MHz of table 8-3, and CKDIV8 programmed.
#[test]
fn a_shipped_atmega16u2_runs_from_its_crystal_divided_by_8() {
    let config = Board::new(device()).crystal(16_000_000);
    assert_eq!(config.starts_at(), Ok(2_000_000));
}

/// Table 8-1: CKSEL 0001, 0011, 0100 and 0101 are reserved. There is no
/// low-frequency crystal oscillator and no 128 kHz oscillator.
#[test]
fn the_reserved_clock_options_are_refused() {
    for cksel in [0b0001, 0b0011, 0b0100, 0b0101] {
        let why = format!("CKSEL = {cksel:04b} is reserved");
        assert_eq!(board().fuse("CKSEL", cksel).starts_at(), Err(why));
    }
}

/// Table 26-2: an external clock of up to 16 MHz at 4.5 to 5.5 V.
#[test]
fn an_external_clock_goes_up_to_16_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(config(16_000_000).starts_at(), Ok(16_000_000));
    let why = "U1 (ATmega16U2-AU): SYSTEM: a clock on XTAL1 above the highest frequency for an external clock, which the datasheet leaves undefined";
    assert_eq!(config(16_000_001).starts_at(), Err(why.into()));
}

/// Table 8-1: CKSEL 0110 and 0111 select the full swing crystal oscillator.
/// Section 8.5 gives no frequencies for it. Section 32.2.1, the errata of
/// revisions A and B: "The maximum frequency for the Full Swing Crystal
/// Oscillator is 8MHz".
#[test]
fn the_full_swing_crystal_oscillator_takes_a_crystal_of_up_to_8_mhz() {
    let config = |cksel, hz| board().crystal(hz).fuse("CKSEL", cksel);
    for cksel in [0b0110, 0b0111] {
        assert_eq!(config(cksel, 8_000_000).starts_at(), Ok(8_000_000));
        let why = config(cksel, 16_000_000).starts_at().unwrap_err();
        assert!(why.contains("Y1 on the board, a crystal outside the range"), "{why}");
    }
}

/// Toggles PB7 every 64 cycles.
const BLINK: &[u8] = avr_asm!(
    mcu = "atmega16u2",
    "
        sbi DDRB, 7
    loop:
        sbi PINB, 7         ; toggle, section 12.2.2
        ldi r16, 20
    wait:
        dec r16
        brne wait
        rjmp loop
    "
);

/// Section 12.2.2: "Writing a logic one to PINxn toggles the value of
/// PORTxn". The chip runs at the crystal's 16 MHz with CKDIV8 unprogrammed.
#[test]
fn a_program_toggles_pb7() {
    let mut mcu = elf_load_for(board(), BLINK);
    let pb7 = mcu.pad("PB7").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(20)), Ok(Stop::Deadline));
    let history = mcu.nets().history(pb7);
    let toggles: Vec<_> = history.iter().filter(|&&(_, level)| level != Level::Floating).collect();
    assert!(toggles.len() > 4, "{history:?}");
    // sbi takes 2 cycles, ldi 1, the wait 20 * 3 - 1, and rjmp 2: 64 cycles
    // of 62.5 ns.
    assert_eq!(toggles[2].0 - toggles[1].0, Time::from_ns(4_000));
}

/// Section 13.2.5: "Any change on any enabled PCINT[12:8]/[7:0] pin will
/// cause an interrupt", and table 12-9 has PCINT12 on PD5. Table 11-1 has the
/// vector at 0x0014, two words for each vector.
#[test]
fn a_change_on_pd5_raises_pin_change_interrupt_1() {
    let program = avr_asm!(
        mcu = "atmega16u2",
        "
            jmp main
            .org PCINT1_vect_num * 4, 0xff
            jmp pcint1
            .org _VECTORS_SIZE, 0xff
        pcint1:
            inc r20
            reti
        main:
            ldi r16, 1 << PCINT12
            sts PCMSK1, r16
            ldi r16, 1 << PCIE1
            sts PCICR, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let pd5 = mcu.pad("PD5").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pd5, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0);
    mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Firmware for a 16 MHz crystal sets PLLP to 001 and PLLE, and waits for
/// PLOCK, which comes 1 ms later: sections 8.10.1 and 8.11.6, and Atmel-7707
/// table 6-10. A turn of the loop takes 6 cycles, SUBI, SBCI, IN and SBRS
/// one each and RJMP two (DS40002198B), of the 16000 cycles in a
/// millisecond.
#[test]
fn firmware_enables_the_pll_for_a_16_mhz_crystal_and_waits_for_the_lock() {
    let program = avr_asm!(
        mcu = "atmega16u2",
        "
            ldi r16, (1 << PLLP0) | (1 << PLLE)
            out PLLCSR, r16
        wait:
            subi r20, 0xFF      ; count the turns in r21:r20
            sbci r21, 0xFF
            in r16, PLLCSR
            sbrs r16, PLOCK
            rjmp wait
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    let turns = u16::from_le_bytes([mcu.cpu.r[20], mcu.cpu.r[21]]);
    assert!((2_667..=2_668).contains(&turns), "{turns}");
}

/// Figure 1-1 and table 12-6: port C has no PC3.
#[test]
fn port_c_has_no_pc3() {
    let mcu = board().build().unwrap();
    for name in ["PC0", "PC2", "PC4", "PC5", "PC6", "PC7"] {
        assert!(mcu.pad(name).is_ok(), "{name}");
    }
    assert!(mcu.pad("PC3").is_err());
}

/// What the model does not have faults, naming the register: here
/// DWDR, of debugWIRE (section 24.6.1).
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = board().build().unwrap();
    let unmodelled = |what| Err(in_atmega16u2(ComponentFault::Unmodelled { what }));
    assert_eq!(mcu.read(0x51, Size::Byte), unmodelled("DWDR"));
}

/// Chapter 28 has nothing at 0x67, where the ATmega32U4 has RCCTRL.
#[test]
fn there_is_no_rcctrl() {
    let mut mcu = board().build().unwrap();
    let fault = ComponentFault::Unmodelled { what: "a reserved I/O register" };
    assert_eq!(mcu.read(0x67, Size::Byte), Err(in_atmega16u2(fault)));
}

/// Section 26.2: VIL of the standard I/O pins is 0.8 V at most and VIH 2.0 V
/// at least, for VCC = 2.7 V to 5.5 V. Notes 1 and 2: they are the highest
/// and lowest values where the pin is guaranteed to be read as low and high.
#[test]
fn a_pin_reads_low_up_to_0v8_and_high_from_2v0() {
    let unknown = vec![FindingKind::UnknownInput];
    let read = |supply, pin| pd2_read(board(), supply, pin);
    for supply in [5.0, 3.3, 2.7] {
        assert_eq!(read(supply, 0.8), (false, vec![]));
        assert_eq!(read(supply, 0.9), (false, unknown.clone()));
        assert_eq!(read(supply, 1.9), (false, unknown.clone()));
        assert_eq!(read(supply, 2.0), (true, vec![]));
    }
}

/// Below 2.7 V, the lowest operating voltage, a driven pin reads as a
/// level nobody knows.
#[test]
fn below_2v7_a_driven_pin_is_a_finding() {
    let read = pd2_read(board(), 2.5, 2.5);
    assert_eq!(read, (false, vec![FindingKind::UnknownInput]));
}

/// Section 21.2: "The D+ pull-up will be activated as soon as the DETACH bit is
/// cleared." There is no VBUS pad to wait for.
#[test]
fn the_usb_device_attaches_at_d_plus_as_detach_is_cleared() {
    let program = avr_asm!(
        mcu = "atmega16u2",
        "
            ldi r16, (1 << USBE) | (1 << FRZCLK)
            sts USBCON, r16
            ldi r16, 0
            sts UDCON, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let dp = mcu.pad("DP").unwrap();
    dm_pull_down(&mut mcu);
    assert_eq!(mcu.nets().level(dp), Level::Floating);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(dp), Level::High);
}

/// Section 20.10.2: UPOE at 0xFB is the USB controller's. DPI and DMI read
/// the D+ and D- pins, for which the datasheet gives no input levels, so
/// reading it faults, naming the bits.
#[test]
fn reading_upoe_faults_as_unmodelled() {
    let mut mcu = board().build().unwrap();
    let what = "reading D+ and D- (UPOE DPI, DMI)";
    let fault = ComponentFault::Peripheral {
        peripheral: "USB_DEVICE".into(),
        fault: PeripheralFault::Unmodelled { what },
    };
    assert_eq!(mcu.read(0xFB, Size::Byte), Err(in_atmega16u2(fault)));
}

/// Table 12-6: XTAL2 is PC0. With CKSEL for the external clock PC0 is the
/// port's, and with a crystal it is the oscillator's until CLKSEL0 stops that,
/// section 8.2.
#[test]
fn pc0_is_the_ports_while_the_crystal_oscillator_is_off() {
    const PORTC: u32 = 0x28;
    const CLKSEL0: u32 = 0xD0;
    const RCE: u8 = 1 << 3;
    const EXTE: u8 = 1 << 2;
    const CLKS: u8 = 1 << 0;
    let mut mcu = crate::testing::build_for(board(), |a| {
        a.nop().rjmp(0);
    });
    let mut write = |addr, value: u8| {
        mcu.write(addr, Size::Byte, value.into()).unwrap();
        let end = mcu.now() + Time::from_us(10);
        mcu.advance_to(end).unwrap();
        let portc = mcu.read(PORTC, Size::Byte).unwrap();
        (portc, mcu.chip.clock().hz())
    };
    assert_eq!(write(PORTC, 1), (0, 16_000_000));
    assert_eq!(write(CLKSEL0, RCE | EXTE | CLKS), (0, 16_000_000));
    assert_eq!(write(CLKSEL0, RCE | EXTE), (0, 8_000_000));
    assert_eq!(write(CLKSEL0, RCE), (1, 8_000_000));
    // It takes the pin again as it starts, but not with the pull-up on.
    assert_eq!(write(PORTC, 0), (0, 8_000_000));
    assert_eq!(write(CLKSEL0, RCE | EXTE), (0, 8_000_000));
    assert_eq!(write(PORTC, 1), (0, 8_000_000));
    assert_eq!(write(CLKSEL0, RCE), (1, 8_000_000));
    let fault = mcu.write(CLKSEL0, Size::Byte, (RCE | EXTE).into()).unwrap_err();
    assert!(
        matches!(fault, Fault::Component { fault: ComponentFault::Circuit { .. }, .. }),
        "{fault}"
    );
}
