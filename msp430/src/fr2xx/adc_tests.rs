//! The ADC of the MSP430FR2433, at its pins. SLAU445I chapter 21.
//!
//! ADCCTL0 is at 0700h, ADCCTL1 at 0702h, ADCCTL2 at 0704h, ADCLO at 0706h,
//! ADCHI at 0708h, ADCMCTL0 at 070Ah, ADCMEM0 at 0712h, ADCIE at 071Ah, ADCIFG
//! at 071Ch and ADCIV at 071Eh, SLASE59F table 6-44. SYSCFG2 is at 0164h. The
//! ADC's interrupt is vector 47, at 0FFDEh, table 6-2. A1 is P1.1, table 6-15.
//! The chip runs on 3 V, MCLK from the DCO at about 1 MHz, and MODCLK at its
//! typical 4.8 MHz. The programs stop the watchdog first, and most make A1
//! analog and convert it with ADCSHTx = 2, 16 cycles, in pulse sample mode,
//! ADCSHP set.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Element, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use super::adc::ctl1;
use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{MAX_CYCLES, config, load, named, of_u1, r};

const ADCCTL1: u32 = 0x0702;

/// The chip on 3 V with `elf` loaded.
fn chip(elf: &[u8]) -> Standalone {
    let mut mcu = load(config(), elf);
    mcu.set_volts(3.0);
    mcu
}

/// A resistor of `ohms` between `ends`, as the part `reference`.
fn resistor(mcu: &mut Standalone, reference: &str, ends: [NetId; 2], ohms: u64) {
    let mut part = mcu.sim.build_component(reference, Some("resistor")).on(mcu.rails);
    part.add_element(Element::Resistor { ends, resistance: Resistance::from_ohms(ohms) });
}

/// A divider on the pin `pin`: `up` ohms to VCC and `down` to GND.
fn divider(mcu: &mut Standalone, pin: &str, up: u64, down: u64) {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    resistor(mcu, &format!("R{pin}+"), [rails.vcc, net], up);
    resistor(mcu, &format!("R{pin}-"), [net, rails.gnd], down);
}

/// The chip with `elf` loaded and A1, P1.1, at 2.25 V, three quarters of VCC,
/// through a divider of 10 kΩ and 30 kΩ.
fn on_a1(elf: &[u8]) -> Standalone {
    let mut mcu = chip(elf);
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    mcu
}

/// Run `mcu` for the program's cycles, or until nothing more can happen.
fn finish(mcu: &mut Standalone) {
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// The chip after it ran `elf`, with A1 at 2.25 V.
fn run(elf: &[u8]) -> Standalone {
    let mut mcu = on_a1(elf);
    finish(&mut mcu);
    mcu
}

/// The fault that `mcu` stops with.
fn fault(mut mcu: Standalone) -> ComponentFault {
    of_u1(mcu.run(MAX_CYCLES).unwrap_err())
}

/// The ADC's fault that `mcu` stops with.
fn adc_fault(mcu: Standalone) -> PeripheralFault {
    match fault(mcu) {
        ComponentFault::Peripheral { peripheral, fault } if peripheral == "ADC" => fault,
        other => panic!("not the ADC's: {other:?}"),
    }
}

/// Whether `mcu` stops with the ADC's undefined behaviour that `what`
/// describes.
fn undefined(mcu: Standalone, what: &str) -> bool {
    match adc_fault(mcu) {
        PeripheralFault::Undefined { what: by } => by.contains(what),
        other => panic!("{other:?}"),
    }
}

/// Whether `mcu` stops with the ADC's unmodelled behaviour that `what`
/// describes.
fn unmodelled(mcu: Standalone, what: &str) -> bool {
    match adc_fault(mcu) {
        PeripheralFault::Unmodelled { what: by } => by.contains(what),
        other => panic!("{other:?}"),
    }
}

/// The finding that `mcu` stops with: its kind and what noticed it.
fn finding(mcu: Standalone) -> (FindingKind, &'static str) {
    match fault(mcu) {
        ComponentFault::Finding { kind, by, .. } => (kind, by),
        other => panic!("no finding: {other:?}"),
    }
}

/// How long ADCBUSY is set, reading ADCCTL1 at every step of the core, which
/// loops on a `jmp .` of 2 cycles as the ADC converts.
fn busy_for(mcu: &mut Standalone) -> Time {
    let busy = |mcu: &mut Standalone| {
        mcu.step().unwrap();
        let busy = mcu.read(ADCCTL1, Size::Half).unwrap() as u16 & ctl1::ADCBUSY != 0;
        (busy, mcu.now())
    };
    let from = (0..1000).map(|_| busy(mcu)).find(|&(busy, _)| busy).expect("it starts").1;
    let to = (0..1000).map(|_| busy(mcu)).find(|&(busy, _)| !busy).expect("it ends").1;
    to - from
}

// ---- conversions ----

/// "NADC = 1024 × (Vin – VR–) / (VR+ – VR–)": A1 at three quarters of AVCC,
/// VR+ with ADCSREFx = 0, converts to 768. ADCPCTL1 in SYSCFG2 makes the pin
/// analog. SLAU445I sections 21.2.1 and 21.2.7.1, and table 21-8.
#[test]
fn a_conversion_reads_a_voltage_divider_on_a_pin() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         mov &0x071c, r6
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 768);
    // Reading ADCMEM0 cleared ADCIFG0, and left the window comparator's
    // ADCINIFG, as 768 is between ADCLO and ADCHI. Table 21-14.
    assert_eq!(r(&mcu, 6), 0x0002);
}

/// The result is rounded down: A1 at 2 V, two thirds of AVCC, is 682.67
/// codes, 682. Section 21.2.1.
#[test]
fn a_conversion_rounds_down() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 20_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 682);
}

/// With ADCRES = 00b the result has 8 bits: 256 × 3/4 is 192, 0C0h. Changing
/// ADCRES resets the thresholds, which the program writes again in 8 bits.
/// Table 21-5, and section 21.2.7.7.
#[test]
fn an_8_bit_conversion_gives_8_bits() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0000, &0x0704
         mov #0x0000, &0x0706
         mov #0x00ff, &0x0708
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0xC0);
}

/// With ADCDF set, ADCMEM0 reads "left aligned" in 2s complement: 768 is 100h
/// above the middle of 10 bits, so 4000h. Changing ADCDF resets the
/// thresholds, which the program writes again in its format. Table 21-7, and
/// section 21.2.7.7.
#[test]
fn adcdf_reads_the_result_left_aligned_in_twos_complement() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0018, &0x0704
         mov #0x8000, &0x0706
         mov #0x7fc0, &0x0708
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x071c, r6
         mov &0x0712, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x4000);
    // The window comparator compares in 2s complement: 4000h is between the
    // lowest, 8000h, and the highest, 7FC0h.
    assert_eq!(r(&mcu, 6), 0x0003);
}

/// Channel 15 is DVCC and 14 DVSS, SLASE59F table 6-15: against AVCC they
/// convert to full scale and to 0.
#[test]
fn channels_15_and_14_read_dvcc_and_dvss() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x000f, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         bic #0x0002, &0x0700
         mov #0x000e, &0x070a
         bis #0x0003, &0x0700
     again:
         bit #0x0001, &0x071c
         jz again
         mov &0x0712, r6
         jmp ."
    ));
    assert_eq!([r(&mcu, 5), r(&mcu, 6)], [0x3FF, 0]);
}

/// ADCSREFx = 011b has VR+ on VEREF+, A0's pin, and 111b VR− on VEREF-, A2's:
/// A1 at 2.25 V between 2.5 V and 1.5 V is three quarters of the way, 768.
/// VEREF+ at 2.5 V and VEREF- at 1.5 V come through dividers of their own.
/// Table 21-8, and SLASE59F table 6-15.
#[test]
fn veref_pins_are_the_references_that_adcsrefx_selects() {
    let mut mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0007, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0071, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 2_000, 10_000);
    divider(&mut mcu, "P1.2", 10_000, 10_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 768);
}

/// A conversion of a pin that ADCPCTLx does not make analog is undefined.
/// SLAU445I section 21.2.2.1 has the digital buffers disabled for an input.
#[test]
fn a_conversion_of_a_pin_without_adcpctlx_is_undefined() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(mcu, "that ADCPCTLx in SYSCFG2 does not make analog"));
}

/// A floating input is a finding, and leaves ADCMEM0 without a defined value.
#[test]
fn a_floating_input_is_a_finding() {
    let mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert_eq!(finding(mcu), (FindingKind::FloatingInput, "an ADC input"));
}

// ---- timing ----

/// "The ADCSHTx bits select the sampling time in 4× multiples of ADCCLK", after
/// synchronisation with ADCCLK, and the conversion takes "12 clock cycle
/// conversion time" with 10 bits and 10 with 8. ADCCLK is MODCLK divided by 8,
/// 600 kHz, 1.67 µs a cycle. SLAU445I section 21.2.5.2, tables 21-3 and 21-5,
/// and figure 21-6.
#[test]
fn a_conversion_samples_for_adcshtx_and_converts_for_adcres() {
    let cases = [(0x0010, 0x0010, 4 + 12), (0x0210, 0x0010, 16 + 12), (0x0210, 0x0000, 16 + 10)];
    for (ctl0, ctl2, cycles) in cases {
        let mut mcu = on_a1(msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0x0002, &0x0164
             mov &0x2000, &0x0700
             mov #0x02e0, &0x0702
             mov &0x2002, &0x0704
             mov #0x0001, &0x070a
             bis #0x0003, &0x0700
             jmp ."
        ));
        mcu.write(0x2000, Size::Half, ctl0).unwrap();
        mcu.write(0x2002, Size::Half, ctl2).unwrap();
        let busy = busy_for(&mut mcu).as_ps() as f64 / 1e6;
        // Sampling starts within a cycle of ADCCLK of ADCSC, and the loop
        // sees each change within its 2 µs.
        let cycle = 8.0 / 4.8;
        let (least, most) = (f64::from(cycles) * cycle - 2.0, f64::from(cycles + 1) * cycle + 2.0);
        assert!((least..=most).contains(&busy), "{cycles} cycles: {busy} µs");
    }
}

/// An fADCCLK below SLASE59F table 5-21's 0.45 MHz is a finding: MODCLK
/// predivided by 4 and divided by 8 is 150 kHz. Table 21-5.
#[test]
fn an_adcclk_outside_fadcclk_is_a_finding() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x02e0, &0x0702
         mov #0x0110, &0x0704
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    let by = "the ADC's ADCCLK, outside SLASE59F's fADCCLK";
    assert_eq!(finding(mcu), (FindingKind::ClockFrequency, by));
}

/// A conversion on SMCLK from the DCO that ends before the FLL has locked is
/// a finding, as its time is not known. ADCSSELx = 11b is SMCLK, SLASE59F
/// table 6-7.
#[test]
fn a_conversion_on_smclk_before_the_fll_locks_is_a_finding() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0218, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert_eq!(finding(mcu), (FindingKind::UnknownFrequency, "the ADC"));
}

/// The chip with `elf` loaded, its FLL locking in 1 ms, and A1 at 2.25 V.
fn locking_on_a1(elf: &[u8]) -> Standalone {
    let mut mcu = load(config().param("tFLL,lock", Time::from_ms(1)).unwrap(), elf);
    mcu.set_volts(3.0);
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    mcu
}

/// A conversion takes ADCCLK as it starts: DIVS = /8 in CSCTL5, SLAU445I
/// table 3-9, between two conversions on SMCLK takes the second's ADCCLK
/// below SLASE59F table 5-21's 0.45 MHz, to 131 kHz.
#[test]
fn a_change_of_smclk_between_conversions_times_the_next() {
    let mcu = locking_on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0218, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         mov #0x0030, &0x018a
         bis #0x0001, &0x0700
         jmp ."
    ));
    let by = "the ADC's ADCCLK, outside SLASE59F's fADCCLK";
    assert_eq!(finding(mcu), (FindingKind::ClockFrequency, by));
}

/// SLAU445I does not say what a conversion does when its clock changes
/// during it: DIVS = /2 in CSCTL5 while the ADC converts on SMCLK faults.
#[test]
fn a_change_of_smclk_during_a_conversion_faults() {
    let mcu = locking_on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0218, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         mov #0x0010, &0x018a
         jmp ."
    ));
    let what = "a change of SMCLK while a peripheral counts it";
    assert_eq!(fault(mcu), named("CS", PeripheralFault::Unmodelled { what }));
}

// ---- modes ----

/// A sequence with ADCMSC set converts from ADCINCHx down to A0, each
/// conversion starting the next, and ADCINCHx reads as the channel being
/// converted. A0 at 0 V and A1 at 2.25 V. ADCCLK is MODCLK divided by 8, so
/// the loop reads each result before the next. Sections 21.2.7.2 and 21.2.7.5,
/// and table 21-8.
#[test]
fn a_sequence_converts_from_adcinchx_down_to_a0() {
    let mut mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0003, &0x0164
         mov #0x0290, &0x0700
         mov #0x02e2, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         mov &0x070a, r7
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         mov &0x070a, r8
     again:
         bit #0x0001, &0x071c
         jz again
         mov &0x0712, r6
     idle:
         bit #0x0001, &0x0702
         jnz idle
         mov &0x071c, r9
         jmp ."
    ));
    let (gnd, p10) = (mcu.rails.gnd, mcu.pad("P1.0").unwrap());
    resistor(&mut mcu, "RP1.0", [p10, gnd], 1);
    finish(&mut mcu);
    assert_eq!([r(&mcu, 5), r(&mcu, 6)], [768, 0]);
    assert_eq!([r(&mcu, 7), r(&mcu, 8)], [1, 0]);
    // The sequence ended at A0, with no conversion after it: ADCIFG has only
    // the window comparator's ADCINIFG.
    assert_eq!(r(&mcu, 9), 0x0002);
}

/// Repeat-single-channel mode converts again as each conversion ends, with
/// ADCMSC set, until ADCENC is cleared, which stops it at the end of the
/// conversion going on. Sections 21.2.7.3 and 21.2.7.6.
#[test]
fn clearing_adcenc_stops_a_repeated_conversion_at_its_end() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0290, &0x0700
         mov #0x02e4, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         mov #0, r5
     wait:
         bit #0x0001, &0x071c
         jz wait
         inc r5
         mov &0x0712, r6
         cmp #3, r5
         jne wait
         bic #0x0002, &0x0700
         mov &0x0702, r7
     idle:
         bit #0x0001, &0x0702
         jnz idle
         mov &0x0712, r8
         mov &0x0702, r9
         jmp ."
    ));
    assert_eq!(r(&mcu, 6), 768);
    // ADCBUSY was set after ADCENC was cleared, and the conversion going on
    // ended with a result.
    assert_eq!(r(&mcu, 7) & 1, 1);
    assert_eq!([r(&mcu, 8), r(&mcu, 9) & 1], [768, 0]);
}

/// "Setting ADCENC = 0 in single-channel single-conversion mode stops a
/// conversion immediately and the results are unpredictable": a read of
/// ADCMEM0 then is a finding, after a conversion that ended. Section 21.2.7.6.
#[test]
fn clearing_adcenc_stops_a_single_conversion_at_once() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         bis #0x0001, &0x0700
         bic #0x0002, &0x0700
         mov &0x0712, r6
         jmp ."
    ));
    assert_eq!(finding(mcu), (FindingKind::UndefinedRegister, "the ADC's ADCMEM0"));
}

// ---- window comparator and interrupts ----

/// A result above ADCHI sets ADCHIIFG, which with ADCHIIE requests the ADC's
/// interrupt, and ADCIV reads 06h for it and clears it. 768 is above 200h.
/// Sections 21.2.7.7 and 21.2.7.10, and table 21-15.
#[test]
fn a_result_above_adchi_trips_the_window_comparators_interrupt() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0200, &0x0708
         mov #0x0001, &0x070a
         mov #0x0008, &0x071a
         eint
         bis #0x0003, &0x0700
         jmp .
     isr:
         mov &0x071e, r5
         mov &0x071c, r6
         mov &0x0712, r7
         mov &0x071c, r8
         mov #0, &0x071a
         reti
         .section .vectors, \"a\"
         .space 2 * 47
         .word isr
         "
    ));
    assert_eq!(r(&mcu, 5), 0x06);
    // ADCIFG0 is left for ADCMEM0's read to clear.
    assert_eq!([r(&mcu, 6), r(&mcu, 7), r(&mcu, 8)], [0x0001, 768, 0]);
}

/// A result below ADCLO sets ADCLOIFG, and one between ADCLO and ADCHI
/// ADCINIFG. One equal to both is neither above ADCHI nor below ADCLO.
/// Section 21.2.7.7.
#[test]
fn the_window_comparator_sets_adcloifg_below_and_adcinifg_inside() {
    let cases = [(0x0301, 0x03FF, 0x05), (0x0100, 0x0310, 0x03), (0x0300, 0x0300, 0x03)];
    for (lo, hi, flag) in cases {
        let mut mcu = on_a1(msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0x0002, &0x0164
             mov #0x0210, &0x0700
             mov #0x0200, &0x0702
             mov &0x2000, &0x0706
             mov &0x2002, &0x0708
             mov #0x0001, &0x070a
             bis #0x0003, &0x0700
         wait:
             bit #0x0001, &0x071c
             jz wait
             mov &0x071c, r5
             jmp ."
        ));
        mcu.write(0x2000, Size::Half, lo).unwrap();
        mcu.write(0x2002, Size::Half, hi).unwrap();
        finish(&mut mcu);
        assert_eq!(r(&mcu, 5), flag);
    }
}

/// ADCIV gives the highest-priority enabled flag: ADCOVIFG, set by a result
/// written before the last was read, above ADCIFG0. Its read clears
/// ADCOVIFG, and ADCIFG0 stays. Writing ADCIV clears every flag. Sections
/// 21.2.7.10 and 21.2.7.10.1, and table 21-15.
#[test]
fn adciv_gives_the_highest_flag_and_clears_it() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         mov #0x0011, &0x071a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         bic #0x0001, &0x071c
         bis #0x0001, &0x0700
     again:
         bit #0x0001, &0x071c
         jz again
         mov &0x071e, r5
         mov &0x071e, r6
         mov &0x071e, r7
         mov #0, &0x071e
         mov &0x071c, r8
         jmp ."
    ));
    assert_eq!([r(&mcu, 5), r(&mcu, 6), r(&mcu, 7), r(&mcu, 8)], [0x02, 0x0C, 0x0C, 0]);
}

/// "Changing the ADCDF or ADCRES bit resets the threshold registers", to
/// values that SLAU445I does not give: a read of ADCHI then is a finding.
/// Section 21.2.7.7.
#[test]
fn changing_adcres_resets_the_thresholds_to_values_not_given() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0000, &0x0704
         mov &0x0708, r5
         jmp ."
    ));
    let by = "the ADC's ADCHI, which ADCDF or ADCRES reset";
    assert_eq!(finding(mcu), (FindingKind::UndefinedRegister, by));
}

/// After power-on ADCHI is 3FFh and ADCLO 0, ADCCTL2 0010h, and ADCIV 0.
/// Table 21-2.
#[test]
fn the_registers_have_their_reset_values() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0708, r5
         mov &0x0706, r6
         mov &0x0704, r7
         mov &0x071e, r8
         mov &0x0702, r9
         jmp ."
    ));
    assert_eq!(
        [r(&mcu, 5), r(&mcu, 6), r(&mcu, 7), r(&mcu, 8), r(&mcu, 9)],
        [0x03FF, 0, 0x0010, 0, 0]
    );
}

/// The registers are `-(0)`, reset by a POR: a PUC keeps them. The PUC comes
/// from a write of WDTCTL without its password, SYSRSTIV 18h. Figure 21-31.
#[test]
fn a_puc_keeps_the_registers() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x18, r5
         jeq after
         mov #0x0015, &0x071a
         mov #0, &0x01cc
     after:
         mov &0x071a, r6
         jmp ."
    ));
    assert_eq!(r(&mcu, 6), 0x0015);
}

/// A PUC leaves the registers alone, and with them a conversion going on,
/// which is not modelled. The PUC comes from a write of WDTCTL without its
/// password, as the ADC samples for 1024 cycles of MODCLK divided by 8.
#[test]
fn a_conversion_through_a_puc_is_not_modelled() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0c10, &0x0700
         mov #0x02e0, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         mov #0, &0x01cc
         jmp ."
    ));
    assert!(unmodelled(mcu, "the ADC converting through a PUC"));
}

// ---- low-power modes ----

/// A conversion on MODCLK goes on in LPM0, and its interrupt wakes the core.
/// SLASE59F table 6-1.
#[test]
fn a_conversion_goes_on_in_lpm0() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         mov #0x0001, &0x071a
         bis #0x0003, &0x0700
         bis #0x0018, sr
         mov r5, r6
         jmp .
     isr:
         mov &0x0712, r5
         bic #0x0010, 0(sp)
         reti
         .section .vectors, \"a\"
         .space 2 * 47
         .word isr
         "
    ));
    assert_eq!(r(&mcu, 6), 768);
}

/// LPM3 while the ADC converts on MODCLK is undefined: SLASE59F table 6-1 has
/// MODCLK off in LPM3, and SLAU445I section 3.2.15.1 has the ADC's request
/// keep it.
#[test]
fn lpm3_while_converting_on_modclk_is_undefined() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         bis #0x00d0, sr
         jmp ."
    ));
    assert!(undefined(mcu, "LPM3 while the ADC converts on MODCLK"));
}

// ---- faults ----

/// ADCSHTx's reset value is 1h in table 21-2 and figure 21-21, and 0h for a
/// 10-bit ADC in the note of table 21-3: a read of it before it is written is
/// a finding, and a conversion with it undefined.
#[test]
fn adcshtx_before_it_is_written_is_not_known() {
    let mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0700, r5
         jmp ."
    ));
    let by = "the ADC's ADCSHTx, whose reset value SLAU445I tables 21-2 and 21-3 differ on";
    assert_eq!(finding(mcu), (FindingKind::UndefinedRegister, by));
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis.b #0x13, &0x0700
         jmp ."
    ));
    assert!(undefined(mcu, "a conversion before ADCSHTx is written"));
}

/// A change of a field that "can be modified only when ADCENC = 0" with
/// ADCENC set is undefined. Table 21-8.
#[test]
fn a_change_of_adcinchx_with_adcenc_set_is_undefined() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0212, &0x0700
         mov #0x0002, &0x070a
         jmp ."
    ));
    assert!(undefined(mcu, "a change of ADCMCTL0 with ADCENC set"));
}

/// ADCSSELx = 10b is SMCLK in SLAU445I table 21-4, and not in SLASE59F table
/// 6-7, which has SMCLK as 11b: it is undefined.
#[test]
fn adcssel_10b_is_undefined() {
    let mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0210, &0x0702
         jmp ."
    ));
    assert!(undefined(mcu, "ADCSSELx = 10b"));
}

/// SLAZ664S ADC63: "ADCHI/ADCLO may be reset unexpectedly when ADCCTL2 high
/// byte is written byte-wise", so such a write is undefined.
#[test]
fn a_byte_write_to_adcctl2s_upper_byte_is_undefined() {
    let mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x01, &0x0705
         jmp ."
    ));
    assert!(undefined(mcu, "SLAZ664S ADC63"));
}

/// Extended sample mode, ADCSHP clear, with ADCSC as SHI is undefined, as
/// SLAU445I does not say how long ADCSC stays set. Section 21.2.5.1.
#[test]
fn extended_sample_mode_with_adcsc_is_undefined() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(mcu, "extended sample mode with ADCSC"));
}

/// ADCSC with ADCON clear is undefined: section 21.2.1 has the core enabled
/// with ADCON.
#[test]
fn adcsc_with_adcon_clear_is_undefined() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0200, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(mcu, "ADCSC set with ADCON clear"));
}

/// ADCSC while a conversion goes on without ADCMSC sets ADCTOVIFG, and
/// SLAU445I does not say whether it ends the conversion: it is undefined.
/// Section 21.2.7.10.
#[test]
fn adcsc_while_converting_is_undefined() {
    let mcu = on_a1(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0002, &0x0164
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0001, &0x070a
         bis #0x0003, &0x0700
         bis #0x0001, &0x0700
         jmp ."
    ));
    assert!(undefined(mcu, "ADCSC set while the ADC samples or converts"));
}
