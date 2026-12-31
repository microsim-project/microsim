//! The MSP430FR2433's internal 1.5-V reference and temperature sensor, which
//! PMMCTL2 enables, at the ADC. SLAU445I sections 2.2.8, 2.2.9 and 21.2.3, and
//! SLASE59F section 6.10.1.
//!
//! PMMCTL0 is at 0120h, and its upper byte takes the password, A5h. PMMCTL2 is
//! at 0124h, SYSRSTIV at 015Eh, SYSCFG2 at 0164h and WDTCTL at 01CCh. The
//! ADC's registers are those of [`super::adc_tests`]. The chip runs on 3 V,
//! MCLK from the DCO at about 1 MHz, so a cycle is about 1 µs, and MODCLK at
//! its typical 4.8 MHz. The programs stop the watchdog first. Delays of
//! `mov #15, r4` and a `dec r4` and `jnz` loop take about 47 µs, longer than
//! tSETTLE(REF)'s 30 µs.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Element, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::tests::{MAX_CYCLES, config, load, of_u1, r};
use crate::fr2xx::chip::{Config, Standalone};

const PMMCTL2: u32 = 0x0124;

/// The chip built from `config` on 3 V with `elf` loaded.
fn chip_of(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = load(config, elf);
    mcu.volts_set(3.0);
    mcu
}

/// The chip at 25 °C on 3 V with `elf` loaded.
fn chip(elf: &[u8]) -> Standalone {
    chip_of(config().temperature(25.0), elf)
}

/// A divider on the pin `pin`: `up` ohms to VCC and `down` to GND.
fn divider(mcu: &mut Standalone, pin: &str, up: u64, down: u64) {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let mut resistor = |reference: String, ends: [NetId; 2], ohms| {
        let mut part = mcu.sim.component_build(&reference, Some("resistor")).on(rails);
        part.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(ohms) });
    };
    resistor(format!("R{pin}+"), [rails.vcc, net], up);
    resistor(format!("R{pin}-"), [net, rails.gnd], down);
}

/// `mcu` after it ran to its end.
fn finish(mut mcu: Standalone) -> Standalone {
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    mcu
}

/// The fault that `mcu` stops with, of the peripheral `peripheral`.
fn fault_of(mut mcu: Standalone, peripheral: &str) -> PeripheralFault {
    match of_u1(mcu.run(MAX_CYCLES).unwrap_err()) {
        ComponentFault::Peripheral { peripheral: name, fault } if name == peripheral => fault,
        other => panic!("not the {peripheral}'s: {other:?}"),
    }
}

/// Whether `mcu` stops with `peripheral`'s undefined behaviour that `what`
/// describes.
fn undefined(mcu: Standalone, peripheral: &str, what: &str) -> bool {
    match fault_of(mcu, peripheral) {
        PeripheralFault::Undefined { what: by } => by.contains(what),
        other => panic!("{other:?}"),
    }
}

/// Whether `mcu` stops with `peripheral`'s unmodelled behaviour that `what`
/// describes.
fn unmodelled(mcu: Standalone, peripheral: &str, what: &str) -> bool {
    match fault_of(mcu, peripheral) {
        PeripheralFault::Unmodelled { what: by } => by.contains(what),
        other => panic!("{other:?}"),
    }
}

// ---- PMMCTL2 ----

/// INTREFEN and TSENSOREN read back, with REFGENACT and REFBGACT, and
/// REFGENRDY and REFBGRDY once the reference has settled, within 30 µs.
/// SLAU445I table 2-4 and section 21.2.3.1.
#[test]
fn pmmctl2_reports_the_reference_ready_once_it_has_settled() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0009, &0x0124
         mov &0x0124, r5
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov &0x0124, r6
         jmp ."
    )));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x0309, 0x3309));
}

/// PMMCTL2's bits are `-(0)`, reset by a POR, so that a PUC keeps them, here
/// from a write of WDTCTL without its password, SYSRSTIV 18h. SLAU445I figure
/// 2-6.
#[test]
fn a_puc_keeps_pmmctl2() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x18, r5
         jeq after
         mov.b #0xa5, &0x0121
         mov #0x0009, &0x0124
         mov #0, &0x01cc
     after:
         mov &0x0124, r6
         jmp ."
    )));
    assert_eq!(r(&mcu, 6) & 0xFF, 0x09);
}

/// A POR, here PMMSWPOR, SYSRSTIV 14h, clears PMMCTL2. SLAU445I figure 2-6.
#[test]
fn a_por_clears_pmmctl2() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x14, r5
         jeq after
         mov.b #0xa5, &0x0121
         mov #0x0009, &0x0124
         mov #0xa548, &0x0120
     after:
         mov &0x0124, r6
         jmp ."
    )));
    assert_eq!(r(&mcu, 6), 0);
}

/// Writing PMMCTL2 again with INTREFEN still set keeps the reference on: here
/// TSENSOREN set after the reference settled, which reads it ready at once.
#[test]
fn a_write_that_keeps_intrefen_keeps_the_reference_settled() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0001, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0009, &0x0124
         mov &0x0124, r5
         jmp ."
    )));
    assert_eq!(r(&mcu, 5), 0x3309);
}

/// The reference that a POR turns off is off at the ADC too: channel 13 after
/// PMMSWPOR, SYSRSTIV 14h, is undefined without INTREFEN set again. SLAU445I
/// figure 2-6.
#[test]
fn a_por_turns_the_reference_off_at_the_adc() {
    let mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x14, r5
         jeq after
         mov.b #0xa5, &0x0121
         mov #0x0001, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0xa548, &0x0120
     after:
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x000d, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(mcu, "ADC", "channel 13 without PMMCTL2's INTREFEN"));
}

/// The reference that a PUC keeps on stays at the ADC: channel 13 converts
/// after a write of WDTCTL without its password, SYSRSTIV 18h. SLAU445I figure
/// 2-6.
#[test]
fn a_puc_keeps_the_reference_at_the_adc() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x18, r5
         jeq after
         mov.b #0xa5, &0x0121
         mov #0x0001, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0, &0x01cc
     after:
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x000d, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r6
         jmp ."
    )));
    assert_eq!(r(&mcu, 6), 512);
}

/// PMMCTL2's upper byte is read-only: a byte written to it changes nothing.
/// SLAU445I table 2-4.
#[test]
fn pmmctl2s_status_bits_are_read_only() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov.b #0x33, &0x0125
         mov &0x0124, r5
         jmp ."
    )));
    assert_eq!(r(&mcu, 5), 0);
}

/// The triggers REFGEN and REFBGEN, whose effect table 2-4 does not say, are
/// not modelled. A REFVSEL other than 00b is undefined: the MSP430FR2433 has
/// the 1.5-V reference alone, SLASE59F section 6.10.1.
#[test]
fn what_pmmctl2_has_beyond_the_references_and_the_sensor_faults() {
    let refgen = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0040, &0x0124
         jmp ."
    );
    assert!(unmodelled(chip(refgen), "PMM", "REFGEN and REFBGEN"));
    let refbgen = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0080, &0x0124
         jmp ."
    );
    assert!(unmodelled(chip(refbgen), "PMM", "REFGEN and REFBGEN"));
    let refvsel = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0010, &0x0124
         jmp ."
    );
    assert!(undefined(chip(refvsel), "PMM", "REFVSEL other than 00b"));
}

/// tSETTLE(REF) is a parameter of the chip, 30 µs at most: a chip whose
/// reference settles in 20 µs reports it ready 25 µs after INTREFEN, and one
/// that takes the 30 µs not yet.
#[test]
fn pmmctl2_reports_the_reference_ready_after_this_chips_settling_time() {
    for (settle, ready) in [("20 us", 0x3301), ("30 us", 0x0301)] {
        let mut mcu = chip_of(
            config().param("tSETTLE(REF)", settle).unwrap(),
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 mov.b #0xa5, &0x0121
                 mov #0x0001, &0x0124
                 jmp ."
            ),
        );
        // INTREFEN is set as the third instruction ends, at about 14 µs.
        mcu.advance_to(Time::from_us(14 + 25)).unwrap();
        let value = mcu.read(PMMCTL2, Size::Half).unwrap();
        assert_eq!(value, ready, "tSETTLE(REF) {settle}");
    }
}

// ---- the internal reference at the ADC ----

/// Channel 13 is the 1.5-V reference, SLASE59F table 6-15: against AVCC at
/// 3 V, it converts to 512, half of full scale. SLASE59F section 6.10.1's
/// "DVCC = (1023 × 1.5 V) ÷ 1.5-V reference ADC result".
#[test]
fn channel_13_converts_the_internal_reference() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0001, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x000d, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         jmp ."
    )));
    assert_eq!(r(&mcu, 5), 512);
}

/// ADCSREFx = 001b makes the internal 1.5-V reference VR+: A1 at 0.75 V, of a
/// divider of 30 kΩ and 10 kΩ, converts to 512. SLAU445I table 21-8.
#[test]
fn the_internal_reference_is_full_scale_with_adcsrefx_001b() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0001, &0x0124
         mov #0x0002, &0x0164
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0011, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 30_000, 10_000);
    let mcu = finish(mcu);
    assert_eq!(r(&mcu, 5), 512);
}

/// A conversion against the reference within SLAU445I section 21.2.3.1's
/// 30 µs of INTREFEN is undefined, and so it is on a chip whose reference
/// settled in 20 µs, as another chip's may not have: here about 25 µs after.
#[test]
fn a_conversion_against_the_reference_within_its_longest_settling_time_faults() {
    for settle in ["20 us", "30 us"] {
        let mcu = chip_of(
            config().param("tSETTLE(REF)", settle).unwrap(),
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 mov.b #0xa5, &0x0121
                 mov #0x0001, &0x0124
                 mov #0x0210, &0x0700
                 mov #0x0200, &0x0702
                 mov #0x000d, &0x070a
                 bis #0x0003, &0x0700
                 jmp ."
            ),
        );
        assert!(undefined(mcu, "ADC", "within the longest tSETTLE(REF)"), "{settle}");
    }
}

/// SLAU445I does not say whether ADCSREFx = 001b turns the reference on by
/// itself, and section 2.2.8 has INTREFEN make it available to channel 13:
/// without INTREFEN either is undefined.
#[test]
fn the_reference_without_intrefen_faults() {
    let reference = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x001e, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(reference, "ADC", "ADCSREFx = x01b without PMMCTL2's INTREFEN"));
    let channel = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x000d, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(channel, "ADC", "channel 13 without PMMCTL2's INTREFEN"));
}

// ---- the 1.2-V reference on A4 ----

/// The voltage and the level of P1.4, which carries VREF+.
fn vref_pin(mcu: &Standalone) -> (Option<f64>, Level) {
    let net = mcu.pad("P1.4").unwrap();
    (mcu.sim.voltage(net, mcu.rails.gnd), mcu.sim.nets().level(net))
}

/// `mcu` run to `us` µs.
fn run_to(mcu: &mut Standalone, us: u64) {
    let stop = mcu.advance_to(Time::from_us(us));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// The finding that `mcu` stops with, and who reports it.
fn finding(mut mcu: Standalone) -> (FindingKind, &'static str) {
    match of_u1(mcu.run(MAX_CYCLES).unwrap_err()) {
        ComponentFault::Finding { kind, by, .. } => (kind, by),
        other => panic!("no finding: {other:?}"),
    }
}

/// EXTREFEN reads back, with the reference's status. SLAU445I table 2-4.
#[test]
fn pmmctl2_reads_back_extrefen() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0010, &0x0164
         mov #0x0003, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov &0x0124, r5
         jmp ."
    )));
    assert_eq!(r(&mcu, 5), 0x3303);
}

/// SLAU445I section 2.2.8 has EXTREFEN put out the reference that INTREFEN
/// turns on, and does not say that EXTREFEN turns it on by itself: without
/// INTREFEN it is undefined.
#[test]
fn extrefen_without_intrefen_faults() {
    let mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0010, &0x0164
         mov #0x0002, &0x0124
         jmp ."
    ));
    assert!(undefined(mcu, "PMM", "EXTREFEN without INTREFEN"));
}

/// EXTREFEN puts the 1.2-V reference on P1.4/A4/VREF+ with A4 selected,
/// SYSCFG2's ADCPCTL4: at a level nobody knows until it has settled for
/// tSETTLE(REF), 30 µs, then at VREF+'s typical 1.19 V, SLASE59F table 5-12,
/// and off again when EXTREFEN is cleared. SLAU445I section 2.2.8.
#[test]
fn extrefen_puts_the_settled_12_v_reference_on_a4() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0010, &0x0164
         mov #0x0003, &0x0124
         mov #30, r4
     delay:
         dec r4
         jnz delay
         mov #0x0001, &0x0124
         jmp ."
    ));
    let mut seen = vec![vref_pin(&mcu)];
    for us in 1..200 {
        run_to(&mut mcu, us);
        if seen.last() != Some(&vref_pin(&mcu)) {
            seen.push(vref_pin(&mcu));
        }
    }
    let off = (None, Level::Floating);
    let settling = (None, Level::Unknown);
    assert_eq!(seen, [off, settling, (Some(1.19), Level::Unknown), off]);
}

/// A POR, here PMMSWPOR, SYSRSTIV 14h, clears EXTREFEN, SLAU445I figure 2-6:
/// INTREFEN set again after it leaves A4 alone.
#[test]
fn a_por_takes_the_12_v_reference_off_a4() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0010, &0x0164
         mov &0x015e, r5
         cmp #0x14, r5
         jeq after
         mov #0x0003, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0xa548, &0x0120
     after:
         mov #0x0001, &0x0124
         jmp ."
    ));
    run_to(&mut mcu, 300);
    assert_eq!(r(&mcu, 5), 0x14);
    assert_eq!(vref_pin(&mcu), (None, Level::Floating));
}

/// A PUC keeps PMMCTL2, SLAU445I figure 2-6, and with it the 1.2-V reference
/// on A4: here after a write of WDTCTL without its password, SYSRSTIV 18h.
#[test]
fn a_puc_keeps_the_12_v_reference_on_a4() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0010, &0x0164
         mov &0x015e, r5
         cmp #0x18, r5
         jeq after
         mov.b #0xa5, &0x0121
         mov #0x0003, &0x0124
         mov #0, &0x01cc
     after:
         jmp ."
    ));
    run_to(&mut mcu, 300);
    assert_eq!(r(&mcu, 5), 0x18);
    assert_eq!(vref_pin(&mcu), (Some(1.19), Level::Unknown));
}

/// The 1.2-V output "only works when the ADC is selected as the function on
/// this pin", SLAU445I section 2.2.8: without ADCPCTL4 the pin is not driven.
#[test]
fn extrefen_without_a4_selected_leaves_the_pin_alone() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0003, &0x0124
         jmp ."
    ));
    run_to(&mut mcu, 100);
    assert_eq!(vref_pin(&mcu), (None, Level::Floating));
}

/// A4 converts the reference that it carries, SLASE59F section 6.10.1: 1.19 V
/// against AVCC at 3 V is 406 of 1024.
#[test]
fn channel_4_converts_the_12_v_reference() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0010, &0x0164
         mov #0x0003, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0210, &0x0700
         mov #0x0200, &0x0702
         mov #0x0004, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         jmp ."
    )));
    assert_eq!(r(&mcu, 5), 406);
}

/// The output "supports up to 1-mA drive capability", SLAU445I section 2.2.8:
/// 10 kΩ to ground draws 119 µA, and 1 kΩ 1.19 mA, which is a finding.
#[test]
fn a_load_on_vref_may_draw_1_ma() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0010, &0x0164
         mov #0x0003, &0x0124
         jmp ."
    );
    let load = |ohms| {
        let mut mcu = chip(elf);
        let ends = [mcu.pad("P1.4").unwrap(), mcu.rails.gnd];
        let mut part = mcu.sim.component_build("RL", Some("resistor")).on(mcu.rails);
        part.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(ohms) });
        mcu
    };
    let mut light = load(10_000);
    run_to(&mut light, 100);
    let volts = vref_pin(&light).0.unwrap();
    assert!((1.189..1.19).contains(&volts), "{volts} V");
    assert_eq!(finding(load(1000)), (FindingKind::Overcurrent, "VREF+"));
}

// ---- the temperature sensor ----

/// Channel 12 is the temperature sensor, SLASE59F table 6-15, at "VSENSE =
/// TCSENSOR × (Temperature, °C) + VSENSOR", 913 mV and 3.35 mV/°C typical,
/// table 5-22: 0.99675 V at 25 °C, 340 of 1024 against AVCC at 3 V. It is
/// sampled for 192 cycles of MODCLK, 40 µs, more than tSENSOR(sample)'s 30 µs.
#[test]
fn the_temperature_sensor_reads_its_typical_voltage_at_the_temperature() {
    let mcu = finish(chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0009, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0710, &0x0700
         mov #0x0200, &0x0702
         mov #0x000c, &0x070a
         bis #0x0003, &0x0700
     wait:
         bit #0x0001, &0x071c
         jz wait
         mov &0x0712, r5
         jmp ."
    )));
    assert_eq!(r(&mcu, 5), 340);
}

/// "When using the temperature sensor, the sample period must be greater than
/// 30 µs", SLAU445I section 21.2.7.8, SLASE59F table 5-22's tSENSOR(sample):
/// 128 cycles of MODCLK, 26.7 µs, are undefined.
#[test]
fn the_temperature_sensor_sampled_for_less_than_tsensor_faults() {
    let mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0009, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0610, &0x0700
         mov #0x0200, &0x0702
         mov #0x000c, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(mcu, "ADC", "sampled for less than its tSENSOR(sample)"));
}

/// "The TSENSOREN bit in the PMMCTL2 register must be set to turn on the
/// sensor before it is used", SLAU445I section 2.2.9. Whether it needs INTREFEN
/// too SLAU445I does not say, and TI's examples set both: without either it is
/// undefined.
#[test]
fn the_temperature_sensor_without_tsensoren_or_intrefen_faults() {
    let without_sensor = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0001, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0710, &0x0700
         mov #0x0200, &0x0702
         mov #0x000c, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(without_sensor, "ADC", "with PMMCTL2's TSENSOREN clear"));
    let without_reference = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         mov #0x0008, &0x0124
         mov #0x0710, &0x0700
         mov #0x0200, &0x0702
         mov #0x000c, &0x070a
         bis #0x0003, &0x0700
         jmp ."
    ));
    assert!(undefined(without_reference, "ADC", "without PMMCTL2's INTREFEN"));
}

/// The sensor reads the temperature that the test gives, which it has to.
#[test]
fn the_temperature_sensor_without_a_temperature_is_not_modelled() {
    let mcu = chip_of(
        config(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov.b #0xa5, &0x0121
             mov #0x0009, &0x0124
             mov #15, r4
         delay:
             dec r4
             jnz delay
             mov #0x0710, &0x0700
             mov #0x0200, &0x0702
             mov #0x000c, &0x070a
             bis #0x0003, &0x0700
             jmp ."
        ),
    );
    assert!(unmodelled(mcu, "ADC", "without a temperature for it to read"));
}

/// SLAZ664S ADC50: "When ACLK is used as ADC clock source and device is in LPM3
/// mode while sampling the on-chip temperature sensor, the ADC may generate
/// erroneous conversion results." The sensor sampled on ACLK, from the REFO
/// with CSCTL4's SELA = 01b, for 4 cycles while the chip sleeps in LPM3 is
/// undefined. ACLK is slower than SLASE59F table 5-21's fADCCLK, which is a
/// finding the test allows.
#[test]
fn the_temperature_sensor_sampled_in_lpm3_on_aclk_faults() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0100, &0x0188
         mov.b #0xa5, &0x0121
         mov #0x0009, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0010, &0x0700
         mov #0x0208, &0x0702
         mov #0x000c, &0x070a
         bis #0x0003, &0x0700
         bis #0x00d0, sr
         jmp ."
    ));
    mcu.sim.allow(FindingKind::ClockFrequency);
    assert!(undefined(mcu, "ADC", "SLAZ664S ADC50"));
}

/// ADC50 holds too for a sensor that a sequence samples once the chip sleeps:
/// channels 13 and then 12, ADCCTL1's CONSEQx = 01b with ADCMSC, LPM3 entered
/// while channel 13 samples. SLAZ664S ADC50 and SLAU445I section 21.2.7.2.
#[test]
fn the_temperature_sensor_sampled_in_lpm3_by_a_sequence_faults() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0100, &0x0188
         mov.b #0xa5, &0x0121
         mov #0x0009, &0x0124
         mov #15, r4
     delay:
         dec r4
         jnz delay
         mov #0x0090, &0x0700
         mov #0x020a, &0x0702
         mov #0x000d, &0x070a
         bis #0x0003, &0x0700
         bis #0x00d0, sr
         jmp ."
    ));
    mcu.sim.allow(FindingKind::ClockFrequency);
    assert!(undefined(mcu, "ADC", "SLAZ664S ADC50"));
}
