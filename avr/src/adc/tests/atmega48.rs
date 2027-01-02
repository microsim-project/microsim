//! The ADC and the analog comparator of the ATmega328P and the ATmega168P where
//! they differ from the ATmega2560's: chapters 23 and 24 of DS40002061B and of
//! DS40002065A.

use microsim_core::param::Param;
use microsim_core::sim::{Quantity, Sim};
use microsim_loader::{EM_AVR, elf_parse};

use super::*;
use crate::device::Device;
use crate::testing::crystal_for;
use crate::{atmega168p, atmega328p};

/// ADMUX's REFS for a reserved reference and for 1.1 V (table 24-3).
const RESERVED: u8 = 0b10 << 6;
const VINT: u8 = 0b11 << 6;

/// MUX3:0 for the temperature sensor, the bandgap reference and GND (table
/// 24-4).
const SENSOR: u8 = 0b1000;
const VBG: u8 = 0b1110;
const GND: u8 = 0b1111;

/// ADCSRA for a conversion at 125 kHz.
const START: u8 = ADEN | ADSC | BY_128;

/// The pins of ADC0 to ADC7 (table 14-6 and section 1.1.9).
const PINS: [&str; 8] = ["PC0", "PC1", "PC2", "PC3", "PC4", "PC5", "ADC6", "ADC7"];

fn devices() -> [&'static Device; 2] {
    [atmega328p::device(), atmega168p::device()]
}

/// `device` on a 16 MHz crystal, with every parameter typical.
fn on(device: &'static Device) -> Board {
    crystal_for(device, 16_000_000).params(Param::Typical)
}

/// The result of a conversion with `admux`, with ADC0 at `volts`.
fn converted(board: Board, admux: u8, volts: f64) -> u16 {
    let mut mcu = chip(board, CONVERT, START, admux, 0);
    hold(&mut mcu, "PC0", volts);
    step_to(&mut mcu, CONVERT, "read");
    read(&mcu)
}

/// The fault of the ADC that a conversion on the ATmega328P with `adcsra` and
/// `admux` stops the chip for.
fn refused(adcsra: u8, admux: u8) -> PeripheralFault {
    let board = on(atmega328p::device()).temperature(25.0);
    let fault = fault_of(chip(board, RUN, adcsra, admux, 0));
    let Fault::Component { fault: microsim_core::ComponentFault::Peripheral { fault, .. }, .. } =
        fault
    else {
        panic!("{fault}");
    };
    fault
}

/// Table 24-4, with table 14-6: ADC0 to ADC5 are on PC0 to PC5. Section 1.1.9:
/// ADC6 and ADC7 have pins of their own on the TQFP.
#[test]
fn each_channel_converts_its_own_pin() {
    for device in devices() {
        for channel in 0..8 {
            let mut mcu = chip(on(device), CONVERT, START, AVCC | channel as u8, 0);
            for (other, pin) in PINS.iter().enumerate() {
                hold(&mut mcu, pin, if other == channel { 2.5 } else { 1.0 });
            }
            step_to(&mut mcu, CONVERT, "read");
            assert_eq!(read(&mcu), 512, "{} ADC{channel}", device.name);
        }
    }
}

/// Section 1.1.9: ADC6 and ADC7 are pins of the TQFP and VQFN packages. The
/// 28-pin ones do not have them (figure 1-1), and the channel floats.
#[test]
fn a_channel_without_a_pin_on_the_package_floats() {
    let device: &'static Device = Box::leak(Box::new(atmega328p::part("ATmega328P-PU").unwrap()));
    let mut mcu = chip(on(device), CONVERT, START, AVCC | 6, 0);
    assert!(mcu.pad("ADC6").is_err());
    mcu.sim.allow(FindingKind::FloatingInput);
    step_to(&mut mcu, CONVERT, "read");
    // The reads of ADCL and ADCH.
    let undefined = FindingKind::UndefinedRegister;
    assert_eq!(kinds(&mcu), [FindingKind::FloatingInput, undefined, undefined]);
}

/// Table 24-3: REFS 11 is the internal 1.1 V reference, VINT of table 29-15,
/// or table 29-7 of DS40002065A.
#[test]
fn refs_11_is_the_reference_of_1v1() {
    for device in devices() {
        assert_eq!(converted(on(device), VINT, 0.551), 512, "{}", device.name);
        let low = on(device).param("VINT", Param::Minimum).unwrap();
        assert_eq!(converted(low, VINT, 0.501), 513, "{}", device.name);
    }
}

/// Table 24-4: MUX3:0 at 1110 converts the bandgap reference, and at 1111 GND.
#[test]
fn the_bandgap_and_gnd_are_channels_of_their_own() {
    for device in devices() {
        assert_eq!(converted(on(device), AVCC | VBG, 2.5), 225, "{}", device.name);
        assert_eq!(converted(on(device), AVCC | GND, 2.5), 0, "{}", device.name);
    }
}

/// Table 24-2: the temperature sensor is typically at 242 mV at -45 °C, 314 mV
/// at 25 °C and 380 mV at 85 °C. Section 24.8: it "has a linear relationship to
/// the temperature", so that it is at 278 mV at -10 °C and at 347 mV at 55 °C.
#[test]
fn the_temperature_sensor_reads_its_typical_voltage_at_the_temperature() {
    for device in devices() {
        for (celsius, code) in [(-45.0, 225), (-10.0, 258), (25.0, 292), (55.0, 323), (85.0, 353)] {
            let board = on(device).temperature(celsius);
            assert_eq!(converted(board, VINT | SENSOR, 0.0), code, "{celsius} °C");
        }
    }
}

/// The sensor is read as the first conversion samples it, 13.5 cycles of the
/// ADC's clock after it starts (table 24-1): at 85 °C if the die has stepped to
/// that by then, and else at 25 °C. The next conversion is at 85 °C either way.
#[test]
fn the_temperature_sensor_reads_the_temperature_as_it_is_sampled() {
    let us = Time::from_us(1);
    for (stepped_before, code) in [(true, 353), (false, 292)] {
        let sim = Sim::new();
        let temperature = Quantity::new(&sim, 25.0);
        let board = on(atmega328p::device()).temperature(temperature.clone());
        let mut mcu = board.build_in(sim).unwrap();
        mcu.load(&elf_parse(CONVERT, EM_AVR).unwrap()).unwrap();
        (mcu.cpu.r[16], mcu.cpu.r[17]) = (START, VINT | SENSOR);
        step_to(&mut mcu, CONVERT, "written");
        let sampled = Time::from_ns((enabled_at(&mcu) + 64 + 27 * 64) * 125 / 2);
        let at = if stepped_before { sampled - us } else { sampled + us };
        temperature.set(&mut mcu.sim, at, 85.0);
        step_to(&mut mcu, CONVERT, "read");
        assert_eq!(read(&mcu), code);
        mcu.write(ADCSRA.into(), Size::Byte, u32::from(START | ADIF)).unwrap();
        until_adif(&mut mcu);
        assert_eq!(adc(&mcu, |regs| regs.result), Some(353));
    }
}

/// Without a temperature for the sensor to read, converting it faults.
#[test]
fn the_temperature_sensor_without_a_temperature_is_not_modelled() {
    let mcu = chip(on(atmega328p::device()), RUN, START, VINT | SENSOR, 0);
    let what = "the ADC's temperature sensor without a temperature for it to read \
                (Config::temperature)";
    let fault = in_peripheral("ADC", PeripheralFault::Unmodelled { what });
    assert_eq!(fault_of(mcu), in_u1("ATmega328P-AU", fault));
}

/// Section 24.8: "The internal 1.1V voltage reference must also be selected for
/// the ADC voltage reference source in the temperature sensor measurement", and
/// "the ADC converter can be used in single conversion mode".
#[test]
fn the_temperature_sensor_needs_the_1v1_reference_and_single_conversion_mode() {
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    assert_eq!(refused(START, AVCC | SENSOR), PeripheralFault::Undefined { what });
    let what = "the ADC's temperature sensor with auto triggering (ADATE)";
    assert_eq!(refused(START | ADATE, VINT | SENSOR), PeripheralFault::Undefined { what });
}

/// Table 24-4 has MUX3:0 from 1001 to 1101 reserved, and table 24-3 REFS 10.
#[test]
fn the_reserved_channels_and_the_reserved_reference_fault() {
    for channel in 0b1001..=0b1101 {
        let what = "an ADC conversion of a reserved channel (MUX3:0)";
        assert_eq!(refused(START, AVCC | channel), PeripheralFault::Undefined { what });
    }
    let what = "a reserved reference of the ADC (REFS)";
    assert_eq!(refused(START, RESERVED), PeripheralFault::Undefined { what });
}

/// Table 24-3: REFS 00 takes AREF as the reference, as on the ATmega2560.
#[test]
fn refs_00_takes_the_voltage_of_aref_as_the_reference() {
    for device in devices() {
        let mut mcu = chip(on(device).aref(), CONVERT, START, AREF, 0);
        hold(&mut mcu, "PC0", 1.0);
        let (net, gnd) = (crate::testing::aref(&mcu, device), mcu.rails.gnd);
        mcu.sim.source_add(net, gnd, 2.5);
        step_to(&mut mcu, CONVERT, "read");
        assert_eq!(read(&mcu), 409, "{}", device.name);
    }
}

/// Section 24.9.1: bit 4 of ADMUX "will always read as zero". Section 24.9.4:
/// bits 7 and 5:3 of ADCSRB are read-only and zero.
#[test]
fn the_reserved_bits_of_admux_and_adcsrb_read_as_zero() {
    for device in devices() {
        let mut mcu = chip(on(device), RUN, 0, 0, 0);
        // ACME with MUX3, DS80000855C section 2.4.1.
        mcu.sim.allow(FindingKind::Erratum);
        for (register, expected) in [(ADMUX, 0b1110_1111), (ADCSRB, 0b0100_0111)] {
            mcu.write(register.into(), Size::Byte, 0xFF).unwrap();
            assert_eq!(mcu.read(register.into(), Size::Byte), Ok(expected), "{register:#x}");
        }
    }
}

/// Section 24.9.5: bits 7:6 of DIDR0 are read-only, as "ADC pins ADC7 and
/// ADC6 do not have digital input buffers". ADC0D:ADC5D make the bits of PC0
/// to PC5 in PINC read 0 (table 14-6).
#[test]
fn didr0_has_no_bits_for_adc7_and_adc6_and_disables_pc0_to_pc5() {
    for device in devices() {
        let mut mcu = chip(on(device), RUN, 0, 0, 0);
        for pin in &PINS[..6] {
            hold(&mut mcu, pin, VCC);
        }
        mcu.write(DIDR0.into(), Size::Byte, 0xFF).unwrap();
        assert_eq!(mcu.read(DIDR0.into(), Size::Byte), Ok(0b0011_1111));
        mcu.step().unwrap();
        assert_eq!(mcu.read(0x26, Size::Byte), Ok(0), "PINC");
        mcu.write(DIDR0.into(), Size::Byte, 0b0010_0000).unwrap();
        mcu.step().unwrap();
        assert_eq!(mcu.read(0x26, Size::Byte), Ok(0b0001_1111), "PINC");
    }
}

/// Table 24-1: the first conversion takes 25 cycles of the ADC's clock and one
/// after it 13. Where its edges fall is as on the ATmega2560.
#[test]
fn a_conversion_takes_25_cycles_and_then_13() {
    let mut mcu = chip(on(atmega328p::device()), RUN, ADEN | ADSC | ADATE | BY_16, AVCC, 0);
    hold(&mut mcu, "PC0", 1.0);
    let first = until_adif(&mut mcu);
    assert_eq!(first, enabled_at(&mcu) + 8 + 25 * 16 + SEEN_AFTER);
    mcu.write(ADCSRA.into(), Size::Byte, u32::from(ADEN | ADATE | ADIF | BY_16)).unwrap();
    assert_eq!(until_adif(&mut mcu), first + 13 * 16);
}

/// Enable the interrupts and write ADMUX, ADCSRA and ACSR from r17, r16 and
/// r19, then SMCR from r21, and SLEEP. The ADC's interrupt counts in r20 and
/// reads the result, and the comparator's counts in r22.
const INTERRUPTS: &[u8] = avr_asm!(
    "
        jmp main
        .org 4 * ADC_vect_num, 0xff
        jmp converted
        .org 4 * ANALOG_COMP_vect_num, 0xff
        jmp compared
        .org _VECTORS_SIZE, 0xff
    main:
        sts ADMUX, r17
        out ACSR, r19
        sei
        sts ADCSRA, r16
        out SMCR, r21
        sleep
    halt:
        rjmp halt
    converted:
        lds r24, ADCL
        lds r25, ADCH
        inc r20
        reti
    compared:
        inc r22
        reti
    "
);

/// Section 24.6: ADC noise reduction mode starts a conversion, whose interrupt
/// wakes the chip, vector 22 of table 12-6. SMCR's SM 001 selects the mode
/// (table 10-2).
#[test]
fn adc_noise_reduction_mode_starts_a_conversion_that_wakes_the_chip() {
    for device in devices() {
        let mut mcu = chip(on(device), INTERRUPTS, ADEN | ADIE | BY_128, AVCC, 0);
        mcu.cpu.r[21] = NOISE_REDUCTION;
        hold(&mut mcu, "PC0", 2.5);
        mcu.advance_to(Time::from_us(300)).unwrap();
        assert_eq!((mcu.cpu.r[20], read(&mcu)), (1, 512), "{}", device.name);
    }
}

/// Section 23.1: ACO is set while AIN0, PD6, is above AIN1, PD7 (table 14-9).
/// Its change raises the interrupt, vector 24 of table 12-6, which wakes the
/// chip from idle mode.
#[test]
fn the_comparators_interrupt_wakes_the_chip_from_idle_mode() {
    for device in devices() {
        let mut mcu = chip(on(device), INTERRUPTS, 0, 0, 0);
        (mcu.cpu.r[19], mcu.cpu.r[21]) = (ACIE | RISING, IDLE);
        let ain0 = hold(&mut mcu, "PD6", 1.0);
        hold(&mut mcu, "PD7", 2.0);
        mcu.advance_to(Time::from_us(20)).unwrap();
        assert!(mcu.cpu.sleeping);
        mcu.sim.source_set(ain0, 3.0);
        mcu.advance_to(Time::from_us(40)).unwrap();
        assert_eq!(mcu.cpu.r[22], 1, "{}", device.name);
        assert_eq!(acsr(&mcu) & ACO, ACO, "{}", device.name);
    }
}

/// Table 23-1: with ACME set and ADEN clear, MUX2:0 select the negative input
/// from ADC0 to ADC7. With either not so it is AIN1.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_negative_input() {
    let aco = |adcsra, adcsrb, channel: usize| {
        let mut mcu = chip(on(atmega328p::device()), RUN, adcsra, channel as u8, adcsrb);
        hold(&mut mcu, "PD6", 2.0);
        hold(&mut mcu, "PD7", 3.0);
        for (other, pin) in PINS.iter().enumerate() {
            hold(&mut mcu, pin, if other == channel { 1.0 } else { 3.0 });
        }
        mcu.advance_to(Time::from_us(20)).unwrap();
        acsr(&mcu) & ACO != 0
    };
    for channel in 0..8 {
        assert!(aco(0, ACME, channel), "ADC{channel}");
        assert!(!aco(0, 0, channel), "ADC{channel} without ACME");
        assert!(!aco(ADEN | BY_128, ACME, channel), "ADC{channel} with ADEN");
    }
}
