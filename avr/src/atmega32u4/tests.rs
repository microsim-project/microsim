//! The ATmega32U4 at its pins, from Atmel-7766J.

use microsim_asm::avr_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, Fault, Finding, FindingKind, Lines, PeripheralFault};

use super::*;
use crate::device::{FlowPins, Model, Pin, SignalPin};
use crate::spm::Sections;
use crate::system::{MCUSR, MCUSR_EXTRF, MCUSR_PORF};
use crate::testing::{
    Board, WATCHDOG_HZ, dm_pull_down, elf_load_for, in_peripheral, in_u1, part_between, pd2_read,
};
use crate::{adc, exint, timer10, timer16, usb};

/// An ATmega32U4 on a 16 MHz crystal, undivided, with the JTAG interface
/// and the hardware boot entry off, so that port F is the firmware's. Many
/// boards ship it so.
fn board() -> Board {
    Board::new(device())
        .crystal(16_000_000)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .unprogram("HWBE")
        .skip_start_up()
}

/// The fault a run stops with where U1, the ATmega32U4 under test, faults
/// with `fault`.
fn in_atmega32u4(fault: ComponentFault) -> Fault {
    in_u1("ATmega32U4-AU", fault)
}

/// A part other than [`PART`], for as long as the tests run.
fn other(name: &str) -> &'static Device {
    Box::leak(Box::new(part(name).unwrap()))
}

fn pin(port: char, bit: u8) -> Pin {
    Pin { port, bit }
}

#[test]
fn every_part_of_the_atmega32u4_is_built_from_its_description() {
    for name in [PART, "ATmega32U4-MU", "ATmega32U4RC-AU", "ATmega32U4RC-MU"] {
        let device = part(name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    }
}

/// Atmel-7766J table 9-1 has the vectors, counted from 0 here as the core
/// counts them, and tables 10-3, 10-6, 10-9, 10-10 and 10-12 the pins.
#[test]
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn the_models_have_the_atmega32u4s_vectors_and_pins() {
    for planned in &device().models {
        match &planned.model {
            // Table 9-1: ADC is vector 30 and ANALOG COMP 29, counted from 1.
            // Tables 10-3, 10-8, 10-11 and 10-13 have the pins. There is no
            // ADC2, ADC3 or AIN1.
            Model::Ac { .. } => panic!("the ATmega32U4's comparator is the ADC's"),
            Model::Ccp { .. }
            | Model::Remap { .. }
            | Model::Tocpm { .. }
            | Model::TwiSlave { .. } => {
                panic!("the ATmega32U4 has no CCP")
            }
            Model::Portcr { .. } => panic!("the ATmega32U4 has no PORTCR"),
            Model::RamInterface { .. } => panic!("the ATmega32U4 has no RAM interface"),
            Model::Vlm { .. } => panic!("the ATmega32U4 has no VCC level monitor"),
            Model::Usi { .. } => panic!("the ATmega32U4 has no USI"),
            Model::Lin { .. } => panic!("the ATmega32U4 has no LIN controller"),
            Model::FastTimer { .. } | Model::Timer8Or16 { .. } => {
                panic!("the ATmega32U4 has no such timer")
            }
            Model::Adc { vector, kind, inputs, comparator, ain, .. } => {
                assert_eq!((*vector, *kind, *comparator), (29, adc::Kind::Atmega16u4, 28));
                let pins = [
                    (0, 'F', 0),
                    (1, 'F', 1),
                    (4, 'F', 4),
                    (5, 'F', 5),
                    (6, 'F', 6),
                    (7, 'F', 7),
                    (8, 'D', 4),
                    (9, 'D', 6),
                    (10, 'D', 7),
                    (11, 'B', 4),
                    (12, 'B', 5),
                    (13, 'B', 6),
                ];
                let mut expected = vec![None; 14];
                for (channel, port, bit) in pins {
                    expected[channel] = Some(SignalPin::Port(pin(port, bit)));
                }
                assert_eq!(*inputs, expected);
                assert_eq!(*ain, [pin('E', 6)]);
            }
            Model::Exint { vectors, int, pcint, .. } => {
                let mut expected = exint::Vectors { int: [None; 8], pcint: [None; 4] };
                for (n, vector) in [(0, 1), (1, 2), (2, 3), (3, 4), (6, 7)] {
                    expected.int[n] = Some(vector);
                }
                expected.pcint[0] = Some(9);
                assert_eq!(*vectors, expected);
                let pins = [(0, 'D', 0), (1, 'D', 1), (2, 'D', 2), (3, 'D', 3), (6, 'E', 6)];
                let mut expected = [None; 8];
                for (n, port, bit) in pins {
                    expected[n] = Some(pin(port, bit));
                }
                assert_eq!(*int, expected);
                let expected: Vec<_> = (0..8).map(|bit| (bit, pin('B', bit as u8))).collect();
                assert_eq!(*pcint, expected);
            }
            // Table 9-1: SPI (STC) is vector 25, counted from 1. Table 10-3:
            // SS, SCK, MOSI and MISO are PB0 to PB3.
            Model::Spi { vector, ss, sck, mosi, miso, .. } => {
                let pins = [0, 1, 2, 3].map(|bit| pin('B', bit));
                assert_eq!((*vector, [*ss, *sck, *mosi, *miso]), (24, pins));
            }
            // The model names its registers by the USART's number: UCSR1A
            // to UDR1, section 18.11.
            Model::Usart { vectors, txd, rxd, flow, .. } => {
                assert_eq!(planned.addresses, [0xC8, 0xC9, 0xCA, 0xCC, 0xCD, 0xCE, 0xCB]);
                let flow_pins =
                    FlowPins { rts: pin('B', 7), cts: pin('D', 5), override_direction: false };
                assert_eq!(*flow, Some(flow_pins));
                assert_eq!((vectors.rx, vectors.udre, vectors.tx), (25, 26, 27));
                assert_eq!((*txd, *rxd), (pin('D', 3), pin('D', 2)));
            }
            // Tables 10-3 and 10-8: OC0A on PB7, OC0B on PD0 and T0 on PD7.
            Model::Timer8 { vectors, t, outputs, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (21, Some(22), 23));
                assert_eq!(*t, Some(pin('D', 7)));
                assert_eq!(*outputs, [Some(pin('B', 7)), Some(pin('D', 0))]);
            }
            // Table 9-1 has the vectors, and tables 10-6 and 10-9 ICP1 on
            // PD4 and ICP3 on PC7. Both timers have three compare units,
            // section 14.1. Tables 10-3 and 10-6 have OC1A to OC1C on PB5 to
            // PB7, and OC3A on PC6. OC3B and OC3C have no pin.
            Model::Timer16 { vectors, channels, icp, outputs, .. } => {
                let (first, pin, expected_outputs) = match &planned.name[..] {
                    "TC1" => (16, pin('D', 4), [5, 6, 7].map(|bit| Some(pin('B', bit)))),
                    _ => (31, pin('C', 7), [Some(pin('C', 6)), None, None]),
                };
                assert_eq!(*outputs, expected_outputs);
                let expected = timer16::Vectors {
                    capt: first,
                    compa: first + 1,
                    compb: first + 2,
                    compc: Some(first + 3),
                    ovf: first + 4,
                };
                assert_eq!((*vectors, *channels, *icp), (expected, 3, pin));
            }
            // Table 9-1: TIMER4 COMPA to OVF are vectors 39 to 42, counted
            // from 1.
            // Tables 10-3, 10-6 and 10-12 have OC4A on PC7, OC4B on PB6 and
            // OC4D on PD7, and /OC4A on PC6, /OC4B on PB5 and /OC4D on PD6,
            // as section 15.12.5 has.
            Model::Timer10 { vectors, outputs, .. } => {
                assert_eq!(*vectors, timer10::Vectors::as_on_the_atmega32u4());
                assert_eq!(*vectors, timer10::Vectors { compa: 38, compb: 39, compd: 40, ovf: 41 });
                let pins = [('C', 6), ('C', 7), ('B', 5), ('B', 6), ('D', 6), ('D', 7)];
                assert_eq!(*outputs, pins.map(|(port, bit)| Some(pin(port, bit))));
            }
            // Table 9-1: USB General and USB Endpoint are vectors 11 and
            // 12, counted from 1. Section 2.2.13: VBUS is a pin of its own.
            // Section 21.1: 832 bytes of DPRAM.
            Model::Usb { vectors, dpram, vbus, .. } => {
                assert_eq!(*vectors, usb::Vectors::as_on_the_atmega32u4());
                assert_eq!(*vectors, usb::Vectors { general: 10, endpoint: 11 });
                assert_eq!(*dpram, usb::endpoints::Dpram::as_on_the_atmega32u4());
                assert_eq!(dpram.size, 832);
                assert!(vbus);
            }
            // Section 5.3.2: EEAR11 to 0 can be written, of which 1 KB
            // takes ten.
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (30, 1024, 0x0FFF));
            }
            Model::System { .. } | Model::Gpior { .. } | Model::Gtccr { .. } => {}
            Model::Xmem { .. } => panic!("the ATmega32U4 has no external memory interface"),
            // Table 9-1: TWI is vector 37, counted from 1. Table 10-10: SCL
            // and SDA are PD0 and PD1.
            Model::Twi { vector, scl, sda, wake_aborts, .. } => {
                assert!(*wake_aborts);
                assert_eq!((*vector, *scl, *sda), (36, pin('D', 0), pin('D', 1)));
            }
            // Table 9-1: WDT is vector 13, counted from 1.
            Model::Wdt { vector, .. } => assert_eq!(*vector, 12),
            // Table 9-1: SPM READY is vector 38, counted from 1. Tables 28-11
            // and 27-9: 256 pages of 64 words, 224 of them in the RWW section.
            Model::Spm { flash, .. } => {
                let Sections::Two { rww_words, vector, .. } = flash.sections else {
                    panic!("{:?}", flash.sections);
                };
                assert_eq!(vector, 37);
                let (pages, rww) = (flash.words / flash.page_words, rww_words);
                assert_eq!((flash.page_words, pages, rww), (64, 256, 224 * 64));
            }
        }
    }
}

/// The models the ATmega32U4 has, in the order the description has them.
#[test]
fn the_atmega32u4_has_a_model_for_each_peripheral_it_models() {
    let names: Vec<_> = device().models.iter().map(|planned| &planned.name[..]).collect();
    let expected = [
        "EXINT",
        "EEPROM",
        "ADC",
        "TC0",
        "TC1",
        "TC3",
        "TC4",
        "USART1",
        "SPI",
        "TWI",
        "WDT",
        "USB_DEVICE",
        "SYSTEM",
        "GPIOR",
        "SPM",
        "GTCCR",
    ];
    assert_eq!(names, expected);
}

/// Section 2.2.14: RESET is a pin of its own, not a port's.
#[test]
fn reset_is_a_pin_of_its_own() {
    assert_eq!(device().reset_pin, Some(SignalPin::Dedicated));
}

/// Sections 2.2.15 and 2.2.16: XTAL1 and XTAL2 are pins of their own.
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

/// Table 28-5 and section 6.2.1: the chip is shipped with the low power
/// crystal oscillator for 8 to 16 MHz and CKDIV8 programmed.
#[test]
fn a_shipped_atmega32u4_runs_from_its_crystal_divided_by_8() {
    let config = Board::new(device()).crystal(16_000_000);
    assert_eq!(config.starts_at(), Ok(2_000_000));
}

/// Section 6.2.2: the RC parts are shipped with the calibrated internal RC
/// oscillator at 8 MHz and CKDIV8 programmed, "resulting in 1.0MHz system
/// clock". Table 28-3: their hardware boot entry is off.
#[test]
fn a_shipped_rc_part_runs_from_the_internal_rc_oscillator_at_1_mhz() {
    let config = Board::new(other("ATmega32U4RC-AU"));
    assert_eq!(config.starts_at(), Ok(1_000_000));
}

/// Table 6-1: CKSEL 0001, 0011, 0110 and 0111 are reserved. There is no
/// 128 kHz oscillator and no full swing crystal oscillator.
#[test]
fn the_reserved_clock_options_are_refused() {
    for cksel in [0b0001, 0b0011, 0b0110, 0b0111] {
        let why = format!("CKSEL = {cksel:04b} is reserved");
        assert_eq!(board().fuse("CKSEL", cksel).starts_at(), Err(why));
    }
}

/// Table 29-2: an external clock of up to 16 MHz at 4.5 to 5.5 V.
#[test]
fn an_external_clock_goes_up_to_16_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(config(16_000_000).starts_at(), Ok(16_000_000));
    let why = "U1 (ATmega32U4-AU): SYSTEM: a clock on XTAL1 above the highest frequency for an external clock, which the datasheet leaves undefined";
    assert_eq!(config(16_000_001).starts_at(), Err(why.into()));
}

/// Table 6-6: the low-frequency crystal oscillator starts 14 CK after a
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

/// Table 6-8: the internal RC oscillator starts 14 CK after a reset, with
/// the time-out SUT selects. There is no RSTDISBL to lengthen it.
#[test]
fn the_internal_rc_oscillator_starts_after_14_ck() {
    let config = |sut| board().fuse("CKSEL", 0b0010).fuse("SUT", sut);
    for (sut, time_out) in [(0b00, 0), (0b01, 512), (0b10, 8 * 1024)] {
        let delay = config(sut).config.delay(8_000_000, WATCHDOG_HZ).unwrap();
        assert_eq!((delay.ck, delay.time_out), (14, time_out));
    }
}

/// Blinks PC7, which many boards have an LED on, every 64 cycles.
const BLINK: &[u8] = avr_asm!(
    mcu = "atmega32u4",
    "
        sbi DDRC, 7
    loop:
        sbi PINC, 7         ; toggle, section 10.2.2
        ldi r16, 20
    wait:
        dec r16
        brne wait
        rjmp loop
    "
);

/// Section 10.2.2: "Writing a logic one to PINxn toggles the value of
/// PORTxn". The chip runs at the crystal's 16 MHz with CKDIV8 unprogrammed.
#[test]
fn a_program_blinks_pc7() {
    let mut mcu = elf_load_for(board(), BLINK);
    let pc7 = mcu.pad("PC7").unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(20)), Ok(Stop::Deadline));
    let history = mcu.nets().history(pc7);
    let toggles: Vec<_> = history.iter().filter(|&&(_, level)| level != Level::Floating).collect();
    assert!(toggles.len() > 4, "{history:?}");
    // sbi takes 2 cycles, ldi 1, the wait 20 * 3 - 1, and rjmp 2: 64 cycles
    // of 62.5 ns.
    let period = toggles[2].0 - toggles[1].0;
    assert_eq!(period, Time::from_ns(4_000));
}

/// Port C has only PC6 and PC7, and the description no other pins.
#[test]
fn port_c_has_only_pc6_and_pc7() {
    let mcu = board().build().unwrap();
    assert!(mcu.pad("PC6").is_ok() && mcu.pad("PC7").is_ok());
    assert!(mcu.pad("PC5").is_err());
}

/// Section 8.4: "An External Reset is generated by a low level on the RESET
/// pin", which sets EXTRF (section 8.11). Figure 8-1 has the pin's
/// pull-up.
#[test]
fn a_low_level_on_the_reset_pin_resets_the_chip() {
    let mut mcu = elf_load_for(board(), BLINK);
    let reset = mcu.pad("RESET").unwrap();
    assert_eq!(mcu.nets().level(reset), Level::High);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(reset, bench, Electrical::PLACEHOLDER);
    mcu.driver_schedule(button, Drive::Low, Time::from_us(10));
    assert_eq!(mcu.advance_to(Time::from_us(20)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    let mcusr = mcu.read(u32::from(MCUSR), Size::Byte).unwrap() as u8;
    assert_eq!(mcusr, MCUSR_PORF | MCUSR_EXTRF);
}

/// Section 11.1.2: INT6's sense control is ISC61 and ISC60 in EICRB, and
/// table 9-1 has its vector at 0x000E. The handler counts in r20.
///
/// Section 11 has INT6's edges detected with the I/O clock, as the model
/// detects every INTn's. It has those of INT3 to INT0 detected
/// asynchronously, so that a pulse of 50 ns sets the flag (section
/// 11.1.1),
/// where the model misses one shorter than a clock period.
#[test]
fn a_rising_edge_on_int6_interrupts() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org INT6_vect_num * 4, 0xff
            jmp int6
            .org _VECTORS_SIZE, 0xff
        int6:
            inc r20
            reti
        main:
            ldi r16, (1 << ISC61) | (1 << ISC60)
            sts EICRB, r16          ; INT6 rising
            ldi r16, 1 << INT6
            out EIMSK, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let pe6 = mcu.pad("PE6").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pe6, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0);
    mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Sections 21.11 and 21.13.1: with the VBUS pad enabled by OTGPADE, VBUS
/// arriving sets VBUSTI, which with VBUSTE requests the USB General
/// interrupt (figure 21-9), at the vector table 9-1 gives. The handler
/// clears VBUSTI, as section 21.12 has software do, and reads VBUS.
#[test]
fn vbus_arriving_raises_the_usb_general_interrupt() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org USB_GEN_vect_num * 4, 0xff
            jmp usb_gen
            .org _VECTORS_SIZE, 0xff
        usb_gen:
            inc r20
            lds r21, USBSTA
            ldi r16, 0
            sts USBINT, r16
            reti
        main:
            ldi r16, (1 << FRZCLK) | (1 << OTGPADE) | (1 << VBUSTE)
            sts USBCON, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let vbus = mcu.pad("VBUS").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(vbus, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0);
    mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 0b11));
}

/// Section 22.2: "The D+ or D- pull-up will be activated as soon as the DETACH
/// bit is cleared and VBUS is present." Firmware attaches first here, as
/// drivers that wait for the cable do, and VBUS arrives later.
#[test]
fn the_usb_device_attaches_at_d_plus_as_vbus_arrives() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, (1 << USBE) | (1 << FRZCLK) | (1 << OTGPADE)
            sts USBCON, r16
            ldi r16, 0
            sts UDCON, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let [vbus, dp] = ["VBUS", "DP"].map(|name| mcu.pad(name).unwrap());
    dm_pull_down(&mut mcu);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(vbus, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(dp), Level::Floating);
    mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(dp), Level::High);
}

/// Sections 22.6 and 22.14: an IN endpoint activated by the flow of figure
/// 22-2 has a free bank, which sets TXINI. With TXINE, that sets the
/// endpoint's EPINTx and requests the USB Endpoint interrupt (figure 22-5),
/// at the vector table 9-1 gives. The handler reads UEINT and clears TXINE.
#[test]
fn an_in_endpoint_with_a_free_bank_raises_the_usb_endpoint_interrupt() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org USB_COM_vect_num * 4, 0xff
            jmp usb_com
            .org _VECTORS_SIZE, 0xff
        usb_com:
            inc r20
            lds r21, UEINT
            ldi r16, 0
            sts UEIENX, r16
            reti
        main:
            ldi r16, (1 << USBE) | (1 << FRZCLK)
            sts USBCON, r16
            ldi r16, 1 << USBE
            sts USBCON, r16
            ldi r16, 1
            sts UENUM, r16
            ldi r16, 1 << EPEN
            sts UECONX, r16
            ldi r16, (1 << EPTYPE1) | (1 << EPDIR)
            sts UECFG0X, r16
            ldi r16, 1 << TXINE
            sts UEIENX, r16
            ldi r16, (1 << EPSIZE1) | (1 << EPSIZE0) | (1 << ALLOC)
            sts UECFG1X, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 0b10));
}

/// Section 11.1.2: bits 7, 6 and 3 to 0 of EICRB are reserved and read as
/// zero. Section 11.1.3 has no INT7, INT5 or INT4 in EIMSK.
#[test]
fn eicrb_and_eimsk_have_only_the_bits_of_the_interrupts_there_are() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, 0xFF
            sts EICRB, r16
            out EIMSK, r16
            lds r20, EICRB
            in r21, EIMSK
            sts EICRA, r16
            lds r22, EICRA
            ldi r16, 0
            out EIMSK, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]], [0x30, 0x4F, 0xFF]);
}

/// Section 11: "The Pin change interrupt PCI0 will trigger if any enabled
/// PCINT7:0 pin toggles", and table 9-1 has its vector at 0x0012.
#[test]
fn a_change_on_pb4_raises_the_pin_change_interrupt() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org PCINT0_vect_num * 4, 0xff
            jmp pcint0
            .org _VECTORS_SIZE, 0xff
        pcint0:
            inc r20
            reti
        main:
            ldi r16, 1 << PCINT4
            sts PCMSK0, r16
            ldi r16, 1 << PCIE0
            sts PCICR, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let pb4 = mcu.pad("PB4").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pb4, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Section 5.3.2: EEAR11 to EEAR0 can be written, and bits 15 to 12 read
/// as zero. An address past the 1 KB of EEPROM is not modelled: the
/// section does not say what a read there does.
#[test]
fn eear_has_twelve_bits_and_a_read_past_the_eeprom_faults() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, 0xFF
            out EEARL, r16
            out EEARH, r16
            in r20, EEARH
            sbi EECR, EERE
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let fault = in_peripheral(
        "EEPROM",
        PeripheralFault::Unmodelled { what: "an EEPROM read past its end" },
    );
    let fault = in_atmega32u4(fault);
    assert_eq!(mcu.run(100), Err(fault));
    assert_eq!(mcu.cpu.r[20], 0x0F);
}

/// The core enters the handlers of vectors past 31. Table 9-1 has the 43rd
/// and last, Timer/Counter4's fault protection interrupt, at 0x0054.
///
/// No model raises it yet, so the test hands the core the request itself.
#[test]
fn the_core_takes_an_interrupt_past_vector_31() {
    use microsim_core::chip::{Core, Request, Step};

    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    // TIMER4_FPF_vect_num, counted from 0 as the core counts.
    let vector = 42;
    let lines = Lines::line(vector);
    // The core asks the chip to acknowledge the vector, and the machine
    // answers, as it does for a request from a model.
    let machine = &mut *mcu;
    let step = machine.cpu.advance(&lines, &mut machine.mem, &machine.chip).unwrap();
    assert!(matches!(step, Step::Waiting(_, Request::Acknowledge(42))), "{step:?}");
    let machine = &mut *mcu;
    machine.cpu.resume(Ok(0), &mut machine.mem, &machine.chip).unwrap();
    assert_eq!(mcu.cpu.pc, 2 * vector);
}

/// Timer/Counter4 in normal mode counts from 0 to OCR4C and raises TOV4 as
/// it restarts (Atmel-7766J section 15.8.1), whose handler at vector 42 of
/// table 9-1 toggles PB0. So PB0 changes every OCR4C + 1 cycles at CS4 = 1
/// (table 15-14).
#[test]
fn timer_counter4_overflows_every_ocr4c_plus_one_cycles() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org TIMER4_OVF_vect_num * 4, 0xff
            jmp overflow
            .org _VECTORS_SIZE, 0xff
        overflow:
            sbi PINB, 0
            reti
        main:
            sbi DDRB, 0
            ldi r16, 99
            sts OCR4C, r16
            ldi r16, 1 << TOIE4
            sts TIMSK4, r16
            sei
            ldi r16, 1 << CS40
            sts TCCR4B, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    let pb0 = mcu.pad("PB0").unwrap();
    let history = mcu.nets().history(pb0);
    let edges: Vec<u64> =
        history.iter().map(|&(time, _)| mcu.chip.clock().edge_at_or_after(time)).collect();
    // The first change is PB0 becoming an output, the second the first
    // overflow's.
    let periods: Vec<u64> = edges.windows(2).skip(2).map(|pair| pair[1] - pair[0]).collect();
    assert!(periods.len() >= 5, "{edges:?}");
    assert!(periods.iter().all(|&period| period == 100), "{edges:?}");
}

/// Timer/Counter4 on the PLL set up as section 15.3.1 says, at the optimal
/// 96 MHz divided by 1.5 of section 6.11.6: PCK at 64 MHz. With TOP at 255
/// the overflow handler toggles PB0 every 256 counts of PCK, 64 cycles at
/// 16 MHz.
#[test]
fn timer_counter4_counts_on_the_pll_at_64_mhz() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org TIMER4_OVF_vect_num * 4, 0xff
            jmp overflow
            .org _VECTORS_SIZE, 0xff
        overflow:
            sbi PINB, 0
            reti
        main:
            sbi DDRB, 0
            ldi r16, (1 << PDIV3) | (1 << PDIV1)
            out PLLFRQ, r16         ; 96 MHz
            ldi r16, (1 << PINDIV) | (1 << PLLE)
            out PLLCSR, r16         ; from the 16 MHz crystal
        wait:
            in r16, PLLCSR
            sbrs r16, PLOCK
            rjmp wait
            ldi r16, (1 << PLLTM1) | (1 << PDIV3) | (1 << PDIV1)
            out PLLFRQ, r16         ; PCK at 96 / 1.5 MHz
            ldi r16, 1 << TOIE4
            sts TIMSK4, r16
            sei
            ldi r16, 1 << CS40
            sts TCCR4B, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    mcu.start().unwrap();
    let lock = mcu.time_of_cycle(0) + crate::pll::LOCK_TIME;
    assert_eq!(mcu.run_until(lock + Time::from_us(30)), Ok(Stop::Deadline));
    let pb0 = mcu.pad("PB0").unwrap();
    let history = mcu.nets().history(pb0);
    let edges: Vec<u64> =
        history.iter().map(|&(time, _)| mcu.chip.clock().edge_at_or_after(time)).collect();
    // The first change is PB0 becoming an output, the second the first
    // overflow's.
    let periods: Vec<u64> = edges.windows(2).skip(2).map(|pair| pair[1] - pair[0]).collect();
    assert!(periods.len() >= 5, "{edges:?}");
    assert!(periods.iter().all(|&period| period == 64), "{edges:?}");
}

/// Timer/Counter4 set up as Arduino's start-up code for the ATmega32U4
/// does, with CS4 at 64 and phase and frequency correct PWM on OCR4A and
/// OCR4D, and their outputs on PC7 and PD7 as its analogWrite connects
/// them, with COM4x = 2.
///
/// Section 15.8.3: the counter counts up to TOP, 255, and down again, so a
/// period is 510 counts, of 64 cycles. OC4x is cleared on the match
/// counting up and set on the match counting down, so it is high for twice
/// OCR4x counts.
#[test]
fn timer_counter4_makes_pwm_on_pc7_and_pd7_as_arduino_sets_it_up() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            sbi DDRC, 7
            sbi DDRD, 7
            lds r16, TCCR4B
            ori r16, (1 << CS42) | (1 << CS41) | (1 << CS40)
            sts TCCR4B, r16
            lds r16, TCCR4D
            ori r16, 1 << WGM40
            sts TCCR4D, r16
            lds r16, TCCR4A
            ori r16, 1 << PWM4A
            sts TCCR4A, r16
            lds r16, TCCR4C
            ori r16, 1 << PWM4D
            sts TCCR4C, r16
            lds r16, TCCR4A
            ori r16, 1 << COM4A1
            andi r16, ~(1 << COM4A0) & 0xff
            sts TCCR4A, r16
            ldi r16, 128
            sts OCR4A, r16
            lds r16, TCCR4C
            ori r16, 1 << COM4D1
            andi r16, ~(1 << COM4D0) & 0xff
            sts TCCR4C, r16
            ldi r16, 64
            sts OCR4D, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(200_000), Ok(Stop::Deadline));
    for (pin, ocr) in [("PC7", 128), ("PD7", 64)] {
        let history = mcu.nets().history(mcu.pad(pin).unwrap());
        let edges: Vec<(u64, Level)> = history
            .iter()
            .map(|&(time, level)| (mcu.chip.clock().edge_at_or_after(time), level))
            .collect();
        let rises: Vec<u64> =
            edges.iter().filter(|(_, level)| *level == Level::High).map(|&(at, _)| at).collect();
        let falls: Vec<u64> =
            edges.iter().filter(|(_, level)| *level == Level::Low).map(|&(at, _)| at).collect();
        let periods: Vec<u64> = rises.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert!(periods.len() >= 3 && periods.iter().all(|&p| p == 510 * 64), "{pin}: {edges:?}");
        let rise = rises[rises.len() - 2];
        let fall = falls.iter().find(|&&fall| fall > rise).unwrap();
        assert_eq!(fall - rise, 2 * ocr * 64, "{pin}");
    }
}

/// Timer/Counter4 in fast PWM with COM4A = 1, which drives OC4A on PC7
/// and the complementary /OC4A on PC6 (table 15-2), with a dead time of
/// four cycles in DT4 before each rising edge (section 15.5).
///
/// OCW4A is high from BOTTOM to the count after the match with OCR4A, 51
/// of the period of 100 counts in OCR4C, so OC4A is high for 47 cycles
/// and /OC4A for 45, each four cycles after the other falls.
#[test]
fn timer_counter4_drives_complementary_outputs_with_dead_time_on_pc6_and_pc7() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, (1 << 7) | (1 << 6)
            out DDRC, r16
            ldi r16, 99
            sts OCR4C, r16
            ldi r16, 50
            sts OCR4A, r16
            ldi r16, 0x44
            sts DT4, r16
            ldi r16, (1 << COM4A0) | (1 << PWM4A)
            sts TCCR4A, r16
            ldi r16, 1 << CS40
            sts TCCR4B, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(1_000), Ok(Stop::Deadline));
    let edges = |pin: &str| -> Vec<(u64, Level)> {
        let history = mcu.nets().history(mcu.pad(pin).unwrap());
        history
            .iter()
            .map(|&(time, level)| (mcu.chip.clock().edge_at_or_after(time), level))
            .collect()
    };
    let at = |edges: &[(u64, Level)], level| -> Vec<u64> {
        edges.iter().filter(|(_, l)| *l == level).map(|&(at, _)| at).collect()
    };
    let (pc7, pc6) = (edges("PC7"), edges("PC6"));
    let (rises7, falls7) = (at(&pc7, Level::High), at(&pc7, Level::Low));
    let (rises6, falls6) = (at(&pc6, Level::High), at(&pc6, Level::Low));
    let rise7 = rises7[rises7.len() - 2];
    let fall7 = *falls7.iter().find(|&&fall| fall > rise7).unwrap();
    let rise6 = *rises6.iter().find(|&&rise| rise > fall7).unwrap();
    let fall6 = *falls6.iter().find(|&&fall| fall > rise6).unwrap();
    let next7 = *rises7.iter().find(|&&rise| rise > fall6).unwrap();
    assert_eq!(next7 - rise7, 100, "PC7: {pc7:?}");
    assert_eq!(fall7 - rise7, 47, "PC7: {pc7:?}");
    assert_eq!((rise6 - fall7, fall6 - rise6, next7 - fall6), (4, 45, 4), "PC6: {pc6:?}");
}

/// Puts 1 in r20 from the application at address 0, and 2 from the boot
/// loader at the start of the boot section of 2048 words that BOOTSZ = 00
/// selects (table 27-8), word 0x3800.
const BOOTS: &[u8] = avr_asm!(
    mcu = "atmega32u4",
    "
        ldi r20, 1
    application:
        rjmp application
        .org 0x3800 * 2
        ldi r20, 2
    boot_loader:
        rjmp boot_loader
    "
);

/// The chip as shipped, with HWBE programmed (table 28-3) and BOOTRST not
/// (table 28-4), so that it starts the application unless HWB says
/// otherwise. SUT = 10 has it start 14 CK after a reset (table 6-4), so
/// that a reset is over within a microsecond.
fn hwbe() -> Board {
    powered_hwbe().skip_start_up()
}

/// As [`hwbe`], but waiting out the start-up time after power-on.
fn powered_hwbe() -> Board {
    Board::new(device()).crystal(16_000_000).fuse("SUT", 0b10)
}

/// A chip of `config` running [`BOOTS`], with drivers on RESET and HWB.
fn with_buttons(config: Board) -> (Standalone, DriverId, DriverId) {
    let mut mcu = elf_load_for(config, BOOTS);
    let (reset, hwb) = (mcu.pad("RESET").unwrap(), mcu.pad("PE2").unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let reset = mcu.nets_mut().driver_add(reset, bench, Electrical::PLACEHOLDER);
    let hwb = mcu.nets_mut().driver_add(hwb, bench, Electrical::PLACEHOLDER);
    mcu.drive(hwb, Drive::High);
    (mcu, reset, hwb)
}

fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// Run the chip to 5 µs and clear r20, then reset it with RESET low from 10
/// to 20 µs, and run it to 40 µs: r20 then says where it started.
fn reset_pulse(mcu: &mut Standalone, reset: DriverId) -> Result<Stop, Fault> {
    mcu.advance_to(us(5))?;
    mcu.cpu.r[20] = 0;
    mcu.driver_schedule(reset, Drive::Low, us(10));
    mcu.driver_schedule(reset, Drive::HighZ, us(20));
    mcu.advance_to(us(40))
}

/// Section 27.5.3: "When ALE/HWB pin is ‘0’ during reset rising edge, the
/// reset vector will be set as the Boot Loader Reset address and the Boot
/// Loader will be executed". Table 29-6: HWB is low from when RESET rises
/// until the chip is out of reset.
#[test]
fn a_low_hwb_as_an_external_reset_ends_starts_the_boot_loader() {
    let (mut mcu, reset, hwb) = with_buttons(hwbe());
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1, "the application starts after power-on");
    mcu.driver_schedule(hwb, Drive::Low, us(7));
    assert_eq!(reset_pulse(&mut mcu, reset), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 2);
    assert_eq!(mcu.cpu.pc, 0x3801);
}

/// Section 27.5.3: with HWB high as RESET rises, the reset vector is the
/// one BOOTRST selects (table 27-4), here the application's.
#[test]
fn a_high_hwb_as_an_external_reset_ends_starts_the_application() {
    let (mut mcu, reset, _) = with_buttons(hwbe());
    assert_eq!(reset_pulse(&mut mcu, reset), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Table 27-5: with HWBE unprogrammed, "ALE/HWB pin can not be used to
/// force Boot Loader execution after reset". Section 10.3.4: PE2 is then
/// an ordinary port pin.
#[test]
fn hwb_chooses_nothing_with_hwbe_unprogrammed() {
    let (mut mcu, reset, hwb) = with_buttons(hwbe().unprogram("HWBE"));
    mcu.drive(hwb, Drive::Low);
    assert_eq!(reset_pulse(&mut mcu, reset), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Table 29-6, tHHRH: HWB stays low until the start-up time and time-out
/// after RESET rises have passed. One that rises sooner is a finding. The
/// model has taken its level as RESET rose, as section 27.5.3 says.
#[test]
fn hwb_rising_before_the_reset_is_over_is_a_finding() {
    let (mut mcu, reset, hwb) = with_buttons(hwbe());
    mcu.sim.allow(FindingKind::HoldTime);
    mcu.drive(hwb, Drive::Low);
    let early = us(20) + Time::from_ns(100);
    mcu.driver_schedule(hwb, Drive::High, early);
    assert_eq!(reset_pulse(&mut mcu, reset), Ok(Stop::Deadline));
    let pe2 = mcu.pad("PE2").unwrap();
    let component = mcu.sim.component_of(mcu.id.device());
    assert_eq!(mcu.sim.findings(), [Finding::hold_time(pe2, early, "the HWB pin").of(component)]);
    assert_eq!(mcu.cpu.r[20], 2);
}

/// Table 29-6, tSHRH: HWB is low by the time RESET rises. One that falls
/// later, before the chip is out of reset, is a finding, and the model has
/// taken it as high, as RESET rose.
#[test]
fn hwb_falling_after_reset_rises_is_a_finding() {
    let (mut mcu, reset, hwb) = with_buttons(hwbe());
    mcu.sim.allow(FindingKind::SetupTime);
    let late = us(20) + Time::from_ns(100);
    mcu.driver_schedule(hwb, Drive::Low, late);
    assert_eq!(reset_pulse(&mut mcu, reset), Ok(Stop::Deadline));
    let pe2 = mcu.pad("PE2").unwrap();
    let component = mcu.sim.component_of(mcu.id.device());
    assert_eq!(mcu.sim.findings(), [Finding::setup_time(pe2, late, "the HWB pin").of(component)]);
    assert_eq!(mcu.cpu.r[20], 1);
}

/// HWB that floats as RESET rises reads as noise: a finding.
#[test]
fn a_floating_hwb_as_an_external_reset_ends_is_a_finding() {
    let (mut mcu, reset, hwb) = with_buttons(hwbe());
    mcu.drive(hwb, Drive::HighZ);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, .. }, .. }) =
        reset_pulse(&mut mcu, reset)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, net), (FindingKind::FloatingInput, Some("PE2".into())));
}

/// A chip on 5 V of `config` running [`BOOTS`], with a part whose low is
/// `low` volts and high `high` volts above GND on `pin`, and a bench on the
/// chip's rails with drivers on the other of RESET and HWB, holding it high.
/// Returns it, the part's driver and the bench's.
fn with_part_on(config: Board, pin: &str, low: f64, high: f64) -> (Standalone, DriverId, DriverId) {
    let mut mcu = elf_load_for(config, BOOTS);
    let part = part_between(&mut mcu, 5.0, low, high, pin);
    let other = mcu.pad(if pin == "RESET" { "PE2" } else { "RESET" }).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let bench = mcu.nets_mut().driver_add(other, bench, Electrical::PLACEHOLDER);
    mcu.drive(bench, Drive::High);
    (mcu, part, bench)
}

/// The kind of the finding a run ends with, and what noticed it.
fn finding(run: &Result<Stop, Fault>) -> (FindingKind, &'static str) {
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) = *run else {
        panic!("no finding: {run:?}")
    };
    (kind, by)
}

/// RESET reads low up to VIL2 and high from VIH2, and neither between
/// them, which is a finding.
///
/// Table 29-1: VIL2 is 0.1 VCC and VIH2 0.9 VCC, 0.5 V and 4.5 V at 5 V.
/// Table 29-3 gives VRST, the threshold at which RESET rises, as 0.2 to
/// 0.85 VCC. The chip file takes the input's own VIL2 and VIH2, which are
/// the safer.
///
/// RESET's pull-up raises a low that a part drives a little, so the part
/// drives it from 0.49 V to read low.
#[test]
fn reset_reads_low_up_to_0v1_of_vcc_and_high_from_0v9_of_vcc() {
    let pulse = |low, high| {
        let (mut mcu, reset, _) = with_part_on(hwbe(), "RESET", low, high);
        mcu.driver_schedule(reset, Drive::Low, us(10));
        mcu.driver_schedule(reset, Drive::High, us(20));
        let run = mcu.advance_to(us(40));
        (run, mcu.read(u32::from(MCUSR), Size::Byte).unwrap() as u8 & MCUSR_EXTRF)
    };
    assert_eq!(pulse(0.49, 4.5), (Ok(Stop::Deadline), MCUSR_EXTRF));
    let unknown = (FindingKind::UnknownInput, "the RESET pin");
    assert_eq!(finding(&pulse(0.6, 4.5).0), unknown, "low at 0.6 V");
    assert_eq!(finding(&pulse(0.49, 4.4).0), unknown, "high at 4.4 V");
}

/// HWB reads as the port pins do: low up to VIL, 0.2 VCC − 0.1 V, and
/// neither low nor high above it up to VIH, which is a finding as RESET
/// rises.
///
/// Table 29-1: VIL of the I/O pins but XTAL1 and RESET is 0.2 VCC − 0.1 V,
/// 0.9 V at 5 V. Section 27.5.3: a low HWB as RESET rises starts the boot
/// loader.
#[test]
fn hwb_reads_low_up_to_0v2_of_vcc_less_0v1() {
    let start = |low| {
        let (mut mcu, hwb, reset) = with_part_on(hwbe(), "PE2", low, 5.0);
        mcu.driver_schedule(hwb, Drive::Low, us(7));
        let run = reset_pulse(&mut mcu, reset);
        (run, mcu.cpu.r[20])
    };
    assert_eq!(start(0.9), (Ok(Stop::Deadline), 2), "the boot loader starts");
    assert_eq!(finding(&start(1.0).0), (FindingKind::UnknownInput, "the HWB pin"));
}

/// Sections 27.5.3 and 10.3.4 do not say whether a reset at power-on or by
/// the watchdog, with RESET high, takes a low HWB for the boot loader. The
/// model faults.
#[test]
fn a_low_hwb_as_a_reset_without_reset_low_ends_is_not_modelled() {
    let what = "a low HWB as a reset ends that RESET does not hold";
    let fault = in_atmega32u4(in_peripheral("RESET", PeripheralFault::Unmodelled { what }));
    let (mut mcu, _, hwb) = with_buttons(powered_hwbe());
    mcu.drive(hwb, Drive::Low);
    assert_eq!(mcu.advance_to(us(10)), Err(fault.clone()));

    let (mut mcu, _, hwb) = with_buttons(hwbe());
    mcu.drive(hwb, Drive::Low);
    assert_eq!(mcu.advance_to(us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    assert_eq!(mcu.advance_to(us(20)), Err(fault));
}

/// [`board`] with the JTAG interface enabled, as the chip is shipped
/// (table 28-4).
fn with_jtag() -> Board {
    board().program("JTAGEN")
}

/// The levels of PF4 to PF7: TCK, TMS, TDO and TDI.
fn jtag_pins(mcu: &Standalone) -> [Level; 4] {
    ["PF4", "PF5", "PF6", "PF7"].map(|name| mcu.nets().level(mcu.pad(name).unwrap()))
}

/// Drivers on `pins`, driving them high.
fn drive_high(mcu: &mut Standalone, pins: &[&str]) -> Vec<DriverId> {
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let mut drivers = Vec::new();
    for name in pins {
        let net = mcu.pad(name).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::High);
        drivers.push(driver);
    }
    drivers
}

/// Makes PF4 to PF7 outputs, low.
const PORT_F_LOW: &[u8] = avr_asm!(
    mcu = "atmega32u4",
    "
        ldi r16, 0xF0
        out DDRF, r16
        ldi r16, 0
        out PORTF, r16
    done:
        rjmp done
    "
);

/// Sets JTD with two writes four cycles apart, reads MCUCR into r21, and
/// makes PF4 to PF7 outputs, low.
const JTD_SET: &[u8] = avr_asm!(
    mcu = "atmega32u4",
    "
        ldi r16, 1 << JTD
        out MCUCR, r16
        nop
        nop
        nop
        out MCUCR, r16
        in r21, MCUCR
        ldi r16, 0xF0
        out DDRF, r16
        ldi r16, 0
        out PORTF, r16
    done:
        rjmp done
    "
);

/// Section 10.3.5: "If the JTAG interface is enabled, the pull-up resistors
/// on pins PF7(TDI), PF5(TMS), and PF4(TCK) will be activated". Table 10-14
/// has the port's outputs off on all four, and section 10.3.5 TDO
/// "tri-stated unless TAP states that shift out data are entered".
#[test]
fn the_jtag_interface_pulls_tck_tms_and_tdi_up_and_leaves_tdo_floating() {
    let mut mcu = elf_load_for(with_jtag(), PORT_F_LOW);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let [tck, tms, tdo, tdi] = jtag_pins(&mcu);
    assert_eq!([tck, tms, tdi], [Level::High; 3]);
    assert_eq!(tdo, Level::Floating);
}

/// Table 10-14: DIEOV is 0 for PF4 to PF7 while the JTAG interface is
/// enabled, so their bits of PINF read 0. PF0 and PF1 are the port's.
#[test]
fn pinf_reads_0_in_the_bits_of_the_jtag_pins() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            in r20, PINF
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(with_jtag(), program);
    drive_high(&mut mcu, &["PF0", "PF1", "PF4", "PF5", "PF6", "PF7"]);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0b0000_0011);
}

/// Section 26.5.1: JTD set disables the JTAG interface. "The application
/// software must write this bit to the desired value twice within four
/// cycles to change its value." The pins are then the port's.
#[test]
fn jtd_written_twice_within_four_cycles_gives_the_port_its_pins() {
    let mut mcu = elf_load_for(with_jtag(), JTD_SET);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 0x80);
    assert_eq!(jtag_pins(&mcu), [Level::Low; 4]);
}

/// Section 26.5.1: a second write more than four cycles after the first
/// does not change JTD.
#[test]
fn jtd_written_twice_five_cycles_apart_does_not_change() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, 1 << JTD
            out MCUCR, r16
            nop
            nop
            nop
            nop
            out MCUCR, r16
            in r21, MCUCR
            ldi r16, 0xF0
            out DDRF, r16
            ldi r16, 0
            out PORTF, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(with_jtag(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 0);
    let [tck, tms, tdo, tdi] = jtag_pins(&mcu);
    assert_eq!([tck, tms, tdo, tdi], [Level::High, Level::High, Level::Floating, Level::High]);
}

/// Section 26.5.1: clearing JTD takes two writes too, after which the JTAG
/// interface has its pins again.
#[test]
fn clearing_jtd_takes_two_writes_and_enables_the_jtag_interface_again() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, 1 << JTD
            out MCUCR, r16
            out MCUCR, r16
            ldi r16, 0
            out MCUCR, r16
            in r21, MCUCR
            out MCUCR, r16
            in r22, MCUCR
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(with_jtag(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[21], mcu.cpu.r[22]), (0x80, 0));
    let [tck, tms, tdo, tdi] = jtag_pins(&mcu);
    assert_eq!([tck, tms, tdo, tdi], [Level::High, Level::High, Level::Floating, Level::High]);
}

/// Section 26.5.1: JTD's initial value is 0, so a reset enables the JTAG
/// interface again. Section 10.3.5: its pull-ups are on "even if a Reset
/// occurs".
#[test]
fn a_reset_clears_jtd_and_the_jtag_pull_ups_are_on_during_it() {
    let mut mcu = elf_load_for(with_jtag(), JTD_SET);
    let reset = mcu.pad("RESET").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let reset = mcu.nets_mut().driver_add(reset, bench, Electrical::PLACEHOLDER);
    assert_eq!(mcu.advance_to(us(5)), Ok(Stop::Deadline));
    assert_eq!(jtag_pins(&mcu), [Level::Low; 4]);
    mcu.driver_schedule(reset, Drive::Low, us(10));
    assert_eq!(mcu.advance_to(us(15)), Ok(Stop::Deadline));
    let [tck, tms, tdo, tdi] = jtag_pins(&mcu);
    assert_eq!([tck, tms, tdo, tdi], [Level::High, Level::High, Level::Floating, Level::High]);
}

/// Section 25.3: the TAP controller starts in Test-Logic-Reset, and
/// figure 25-2 has it stay there while TMS is high at the rising edges of
/// TCK. TMS has its pull-up.
#[test]
fn tck_with_tms_high_keeps_the_tap_controller_in_test_logic_reset() {
    let mut mcu = elf_load_for(with_jtag(), PORT_F_LOW);
    let tck = mcu.pad("PF4").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let tck = mcu.nets_mut().driver_add(tck, bench, Electrical::PLACEHOLDER);
    for edge in 0..10 {
        let drive = if edge % 2 == 0 { Drive::Low } else { Drive::High };
        mcu.driver_schedule(tck, drive, us(1 + edge));
    }
    assert_eq!(mcu.advance_to(us(15)), Ok(Stop::Deadline));
}

/// Figure 25-2: TMS low at a rising edge of TCK leaves Test-Logic-Reset,
/// for states that are not modelled.
#[test]
fn tck_rising_with_tms_low_faults() {
    let mut mcu = elf_load_for(with_jtag(), PORT_F_LOW);
    let [tck, tms] = ["PF4", "PF5"].map(|name| mcu.pad(name).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let (tck, tms) = (
        mcu.nets_mut().driver_add(tck, bench, Electrical::PLACEHOLDER),
        mcu.nets_mut().driver_add(tms, bench, Electrical::PLACEHOLDER),
    );
    mcu.drive(tck, Drive::Low);
    mcu.drive(tms, Drive::Low);
    mcu.driver_schedule(tck, Drive::High, us(2));
    let what = "the JTAG TAP controller leaving Test-Logic-Reset";
    let fault = in_atmega32u4(in_peripheral("JTAG", PeripheralFault::Unmodelled { what }));
    assert_eq!(mcu.advance_to(us(5)), Err(fault));
}

/// Section 26.5.1: with JTD set the JTAG interface is disabled, and TCK and
/// TMS are port pins like any other.
#[test]
fn with_jtd_set_tck_and_tms_are_port_pins() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, 1 << JTD
            out MCUCR, r16
            out MCUCR, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(with_jtag(), program);
    let [tck, tms] = ["PF4", "PF5"].map(|name| mcu.pad(name).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let (tck, tms) = (
        mcu.nets_mut().driver_add(tck, bench, Electrical::PLACEHOLDER),
        mcu.nets_mut().driver_add(tms, bench, Electrical::PLACEHOLDER),
    );
    mcu.drive(tck, Drive::Low);
    mcu.drive(tms, Drive::Low);
    mcu.driver_schedule(tck, Drive::High, us(2));
    assert_eq!(mcu.advance_to(us(5)), Ok(Stop::Deadline));
}

/// Section 26.5.1: JTD is there with JTAGEN unprogrammed too, and changes
/// as it does with the interface enabled. The pins stay the port's.
#[test]
fn with_jtagen_unprogrammed_jtd_still_takes_two_writes() {
    let mut mcu = elf_load_for(board(), JTD_SET);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 0x80);
    assert_eq!(jtag_pins(&mcu), [Level::Low; 4]);
}

/// Section 14.10.14 and table 9-1: Timer/Counter3 has a third compare unit,
/// whose flag OCF3C (section 14.10.20) requests TIMER3_COMPC. Its registers
/// are at the addresses of section 31.
#[test]
fn timer3_compare_c_interrupts_at_its_own_addresses() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            jmp main
            .org TIMER3_COMPC_vect_num * 4, 0xff
            jmp compc
            .org _VECTORS_SIZE, 0xff
        compc:
            inc r20
            reti
        main:
            ldi r16, 0
            sts OCR3AH, r16
            sts OCR3CH, r16
            ldi r16, 0x40
            sts OCR3AL, r16
            ldi r16, 0x10
            sts OCR3CL, r16
            ldi r16, (1 << WGM32) | (1 << CS30)
            sts TCCR3B, r16         ; CTC to OCR3A at clk/1
            ldi r16, 1 << OCIE3C
            sts TIMSK3, r16
            sei
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    // The counter runs from cycle 18, 0x41 cycles a period, so OCF3C is set
    // in cycles 35, 100, 165 and 230.
    assert_eq!(mcu.run(20 + 4 * 0x41), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.r[20], 4);
}

/// Section 14.5: an event on ICPn captures the counter into ICRn. ICP1 is
/// PD4 (section 10.3.3) and ICP3 is PC7 (section 10.3.2), each its own
/// timer's.
#[test]
fn icp1_on_pd4_and_icp3_on_pc7_capture_into_their_own_timers() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, (1 << ICES1) | (1 << CS10)
            sts TCCR1B, r16
            ldi r16, (1 << ICES3) | (1 << CS30)
            sts TCCR3B, r16
        wait:
            sbis TIFR3, ICF3
            rjmp wait
            in r20, TIFR1
            in r21, TIFR3
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    let [pd4, pc7] = ["PD4", "PC7"].map(|name| mcu.pad(name).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let (icp1, icp3) = (
        mcu.nets_mut().driver_add(pd4, bench, Electrical::PLACEHOLDER),
        mcu.nets_mut().driver_add(pc7, bench, Electrical::PLACEHOLDER),
    );
    mcu.drive(icp1, Drive::Low);
    mcu.drive(icp3, Drive::Low);
    mcu.start().unwrap();
    mcu.driver_schedule(icp3, Drive::High, mcu.time_of_cycle(50));
    assert_eq!(mcu.run(200), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20] & 0x20, mcu.cpu.r[21] & 0x20], [0, 0x20]);
}

/// Tables 10-3 and 10-6: OC1C is on PB7 and OC3A on PC6. Table 14-1: with
/// COMnx1:0 = 1 each toggles on its compare matches, here in CTC mode with
/// TOP at OCRnA = 9, once every 10 cycles.
#[test]
fn oc1c_drives_pb7_and_oc3a_drives_pc6() {
    let program = avr_asm!(
        mcu = "atmega32u4",
        "
            ldi r16, 9
            sts OCR1AL, r16
            sts OCR1CL, r16
            sts OCR3AL, r16
            ldi r16, 1 << COM1C0
            sts TCCR1A, r16
            ldi r16, 1 << COM3A0
            sts TCCR3A, r16
            ldi r16, (1 << WGM12) | (1 << CS10)
            sts TCCR1B, r16
            ldi r16, (1 << WGM32) | (1 << CS30)
            sts TCCR3B, r16
            sbi DDRB, 7
            sbi DDRC, 6
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board(), program);
    assert_eq!(mcu.run(200), Ok(Stop::Deadline));
    for pin in ["PB7", "PC6"] {
        let net = mcu.pad(pin).unwrap();
        let times: Vec<Time> = mcu.nets().history(net).iter().map(|&(time, _)| time).collect();
        assert!(times.len() > 10, "{pin}: {times:?}");
        let ten = mcu.time_of_cycle(10) - mcu.time_of_cycle(0);
        assert!(times[2..].windows(2).all(|pair| pair[1] - pair[0] == ten), "{pin}: {times:?}");
    }
}

/// A pin reads low up to VIL, 0.2 VCC − 0.1 V, and high from VIH,
/// 0.2 VCC + 0.9 V, and a level between the two is a finding.
///
/// Atmel-7766J table 29-1, VIL and VIH, and notes 1 and 2: "Max" and "Min"
/// are the highest and lowest values where the pin is guaranteed to be
/// read as low and high.
#[test]
fn a_pin_reads_low_up_to_0v2_of_vcc_less_0v1_and_high_from_0v2_of_vcc_and_0v9() {
    let unknown = vec![FindingKind::UnknownInput];
    let read = |supply, pin| pd2_read(board(), supply, pin);
    assert_eq!(read(5.0, 0.9), (false, vec![]));
    assert_eq!(read(5.0, 1.0), (false, unknown.clone()));
    assert_eq!(read(5.0, 1.8), (false, unknown.clone()));
    assert_eq!(read(5.0, 1.9), (true, vec![]));
    assert_eq!(read(3.3, 0.56), (false, vec![]));
    assert_eq!(read(3.3, 1.56), (true, vec![]));
}

/// Below 2.7 V, the lowest operating voltage, a driven pin reads as a
/// level nobody knows.
///
/// Atmel-7766J table 29-1 gives VIL and VIH for VCC = 2.7 V to 5.5 V.
#[test]
fn below_2v7_a_driven_pin_is_a_finding() {
    let read = pd2_read(board(), 2.5, 2.5);
    assert_eq!(read, (false, vec![FindingKind::UnknownInput]));
}
