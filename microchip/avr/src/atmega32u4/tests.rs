//! The ATmega32U4 at its pins, from Atmel-7766J.

use super::*;
use crate::device::{Model, Pin, ResetPin};
use crate::exint;
use crate::fuses::{Delay, SystemClock};
use crate::system::{MCUSR, MCUSR_EXTRF, MCUSR_PORF};
use crate::testing::load_elf_for;
use microsim_asm::avr_asm;
use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

/// An ATmega32U4 on a 16 MHz crystal, undivided, with JTAG and the hardware
/// boot entry off, which are not modelled. Many boards ship it so.
fn board() -> Config {
    Config::new(device())
        .crystal(16_000_000)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .unprogram("HWBE")
        .start_up(StartUp::Skip)
}

/// A part other than [`PART`], for as long as the tests run.
fn other(name: &str) -> &'static Device {
    Box::leak(Box::new(part(name).unwrap()))
}

fn clock(config: Config) -> Result<u64, String> {
    config.system_clock().map(|clock| clock.hz())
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
/// counts them, and tables 10-3, 10-6, 10-9 and 10-12 the pins.
#[test]
fn the_models_have_the_atmega32u4s_vectors_and_pins() {
    for planned in &device().models {
        match &planned.model {
            Model::Exint { vectors, int, pcint, .. } => {
                let mut expected = exint::Vectors { int: [None; 8], pcint: [None; 3] };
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
            // The model names its registers by the USART's number: UCSR1A
            // to UDR1, section 18.11.
            Model::Usart { vectors, txd, rxd, .. } => {
                assert_eq!(planned.addresses, [0xC8, 0xC9, 0xCA, 0xCC, 0xCD, 0xCE]);
                assert_eq!((vectors.rx, vectors.udre, vectors.tx), (25, 26, 27));
                assert_eq!((*txd, *rxd), (pin('D', 3), pin('D', 2)));
            }
            Model::Timer0 { vectors, .. } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (21, 22, 23));
            }
            // Section 5.3.2: EEAR11 to 0 can be written, of which 1 KB
            // takes ten.
            Model::Eeprom { vector, size, eear_bits, .. } => {
                assert_eq!((*vector, *size, *eear_bits), (30, 1024, 0x0FFF));
            }
            Model::System { .. } | Model::Gpior { .. } => {}
        }
    }
    let names: Vec<_> = device().models.iter().map(|planned| &planned.name[..]).collect();
    assert_eq!(names, ["EXINT", "EEPROM", "TC0", "USART1", "SYSTEM", "GPIOR"]);
}

/// Section 2.2.14: RESET is a pin of its own, not a port's.
#[test]
fn reset_is_a_pin_of_its_own() {
    assert_eq!(device().reset_pin, Some(ResetPin::Dedicated));
}

/// Table 28-4: the JTAG interface is enabled as the chip is shipped, which
/// is not modelled.
#[test]
fn a_shipped_atmega32u4_is_refused_for_its_jtag_interface() {
    let shipped = Config::new(device()).crystal(16_000_000);
    let why = "JTAGEN is programmed, and the JTAG interface is not modelled";
    assert_eq!(clock(shipped), Err(why.into()));
}

/// Table 28-3: the hardware boot entry is enabled as the chip is shipped,
/// which is not modelled.
#[test]
fn hwbe_programmed_is_refused() {
    let config = Config::new(device()).crystal(16_000_000).unprogram("JTAGEN");
    let why = "HWBE is programmed, and the hardware boot entry on HWB is not modelled";
    assert_eq!(clock(config), Err(why.into()));
}

/// Table 28-5 and section 6.2.1: the chip is shipped with the low power
/// crystal oscillator for 8 to 16 MHz and CKDIV8 programmed.
#[test]
fn a_shipped_atmega32u4_runs_from_its_crystal_divided_by_8() {
    let config = Config::new(device()).crystal(16_000_000).unprogram("JTAGEN");
    let config = config.unprogram("HWBE");
    let clock = config.system_clock().unwrap();
    assert_eq!(clock, SystemClock { source_hz: 16_000_000, clkps: 0b0011 });
}

/// Section 6.2.2: the RC parts are shipped with the calibrated internal RC
/// oscillator at 8 MHz and CKDIV8 programmed, "resulting in 1.0MHz system
/// clock". Table 28-3: their hardware boot entry is off.
#[test]
fn a_shipped_rc_part_runs_from_the_internal_rc_oscillator_at_1_mhz() {
    let config = Config::new(other("ATmega32U4RC-AU")).unprogram("JTAGEN");
    assert_eq!(clock(config), Ok(1_000_000));
}

/// Table 6-1: CKSEL 0001, 0011, 0110 and 0111 are reserved. There is no
/// 128 kHz oscillator and no full swing crystal oscillator.
#[test]
fn the_reserved_clock_options_are_refused() {
    for cksel in [0b0001, 0b0011, 0b0110, 0b0111] {
        let why = format!("CKSEL = {cksel:04b} is reserved");
        assert_eq!(clock(board().fuse("CKSEL", cksel)), Err(why));
    }
}

/// Table 29-2: an external clock of up to 16 MHz at 4.5 to 5.5 V.
#[test]
fn an_external_clock_goes_up_to_16_mhz() {
    let config = |hz| board().fuse("CKSEL", 0b0000).external_clock(hz);
    assert_eq!(clock(config(16_000_000)), Ok(16_000_000));
    let why = "an external clock of 16000001 Hz, past 16 MHz";
    assert_eq!(clock(config(16_000_001)), Err(why.into()));
}

/// Table 6-6: the low-frequency crystal oscillator starts 14 CK after a
/// reset, whatever CKSEL0, with the time-out SUT selects. SUT = 11 is
/// reserved.
#[test]
fn the_low_frequency_crystal_oscillator_starts_after_14_ck() {
    let config = |cksel, sut| board().crystal(32_768).fuse("CKSEL", cksel).fuse("SUT", sut);
    for cksel in [0b0100, 0b0101] {
        for (sut, time_out) in [(0b00, 0), (0b01, 512), (0b10, 8 * 1024)] {
            let delay = config(cksel, sut).delay(32_768).unwrap();
            assert_eq!(delay, Delay { ck: 14, source_hz: 32_768, time_out });
        }
        let why = format!("SUT = 11 is reserved for CKSEL = {cksel:04b}");
        assert_eq!(config(cksel, 0b11).delay(32_768), Err(why));
    }
}

/// Table 6-8: the internal RC oscillator starts 14 CK after a reset, with
/// the time-out SUT selects. There is no RSTDISBL to lengthen it.
#[test]
fn the_internal_rc_oscillator_starts_after_14_ck() {
    let config = |sut| board().fuse("CKSEL", 0b0010).fuse("SUT", sut);
    for (sut, time_out) in [(0b00, 0), (0b01, 512), (0b10, 8 * 1024)] {
        let delay = config(sut).delay(8_000_000).unwrap();
        assert_eq!(delay, Delay { ck: 14, source_hz: 8_000_000, time_out });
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
    let mut mcu = load_elf_for(board(), BLINK);
    let pc7 = mcu.pin("PC7").unwrap();
    assert_eq!(mcu.run_to(Time::from_us(20)), Ok(Stop::Deadline));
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
    let mcu = Standalone::new(board()).unwrap();
    assert!(mcu.pin("PC6").is_ok() && mcu.pin("PC7").is_ok());
    assert!(mcu.pin("PC5").is_err());
}

/// Section 8.4: "An External Reset is generated by a low level on the RESET
/// pin", which sets EXTRF (section 8.11). Figure 8-1 has the pin's
/// pull-up.
#[test]
fn a_low_level_on_the_reset_pin_resets_the_chip() {
    let mut mcu = load_elf_for(board(), BLINK);
    let reset = mcu.pin("RESET").unwrap();
    assert_eq!(mcu.nets().level(reset), Level::High);
    let button = mcu.nets_mut().add_driver(reset);
    mcu.schedule_drive(button, Drive::Low, Time::from_us(10));
    assert_eq!(mcu.run_to(Time::from_us(20)), Ok(Stop::Deadline));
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
    let mut mcu = load_elf_for(board(), program);
    let pe6 = mcu.pin("PE6").unwrap();
    let driver = mcu.nets_mut().add_driver(pe6);
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0);
    mcu.schedule_drive(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 1);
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
    let mut mcu = load_elf_for(board(), program);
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
    let mut mcu = load_elf_for(board(), program);
    let pb4 = mcu.pin("PB4").unwrap();
    let driver = mcu.nets_mut().add_driver(pb4);
    mcu.drive(driver, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    mcu.schedule_drive(driver, Drive::High, mcu.time_of_cycle(mcu.cycles() + 10));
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
    let mut mcu = load_elf_for(board(), program);
    let fault = Fault::Unmodelled { what: "an EEPROM read past its end" };
    assert_eq!(mcu.run(100), Err(fault));
    assert_eq!(mcu.cpu.r[20], 0x0F);
}

/// What the model does not have faults, naming the register: here UCSR1D,
/// the USART's flow control (section 18.11.5), and RCCTRL, the RC
/// oscillator's 1 MHz option (section 6.5.2).
#[test]
fn registers_without_a_model_fault() {
    let mut mcu = Standalone::new(board()).unwrap();
    assert_eq!(mcu.read(0xCB, Size::Byte), Err(Fault::Unmodelled { what: "UCSR1D" }));
    assert_eq!(mcu.read(0x67, Size::Byte), Err(Fault::Unmodelled { what: "RCCTRL" }));
}

/// Section 26.5.1: JTD in MCUCR disables the JTAG interface, which is not
/// modelled.
#[test]
fn setting_jtd_faults() {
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
    let mut mcu = load_elf_for(board(), program);
    let fault = Fault::Unmodelled { what: "the JTAG interface disable (JTD)" };
    assert_eq!(mcu.run(100), Err(fault));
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
    let mut mcu = load_elf_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    // TIMER4_FPF_vect_num, counted from 0 as the core counts.
    let vector = 42;
    let lines = 1 << vector;
    // The core asks the chip to acknowledge the vector, and the machine
    // answers, as it does for a request from a model.
    let machine = &mut *mcu;
    let step = machine.cpu.advance(lines, &mut machine.mem, &machine.chip).unwrap();
    assert!(matches!(step, Step::Waiting(_, Request::Acknowledge(42))), "{step:?}");
    let machine = &mut *mcu;
    machine.cpu.resume(Ok(0), &mut machine.mem, &machine.chip).unwrap();
    assert_eq!(mcu.cpu.pc, 2 * vector);
}
