//! The ADC10 of the MSP430G2553, at its pins. SLAU144K chapter 22.
//!
//! ADC10CTL0 is at 1B0h, ADC10CTL1 at 1B2h, ADC10MEM at 1B4h and ADC10SA at
//! 1BCh, and ADC10DTC0, ADC10DTC1, ADC10AE0 and ADC10AE1 at 48h to 4Bh.
//! SLAS735J tables 14 and 15. The chip runs on 3 V, MCLK and SMCLK from the
//! DCO at 1 MHz, and ADC10OSC at 5 MHz, the middle of fADC10OSC. The
//! programs stop the watchdog first.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Element, Level, NetId};
use microsim_core::sim::{Quantity, Sim, Stop, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::{EM_MSP430, elf_parse};

use super::ctl1;
use crate::chip::tests::{config, named, of_u1, r, standalone_in};
use crate::chip::{Config, Standalone};
use crate::usci_a::tests::bench;

const ADC10CTL0: u32 = 0x01B0;
const ADC10CTL1: u32 = 0x01B2;
const ADC10MEM: u32 = 0x01B4;

/// The most cycles a test program runs.
const CYCLES: u64 = 20_000;

/// The chip on 3 V with `elf` loaded.
fn chip(elf: &[u8]) -> Standalone {
    built(config(), elf)
}

/// The chip that `config` builds, on 3 V with `elf` loaded.
fn built(config: Config, elf: &[u8]) -> Standalone {
    built_in(Sim::new(), config, elf)
}

/// The same in `sim`, for a config with something of it.
fn built_in(sim: Sim, config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = standalone_in(sim, config).unwrap();
    mcu.volts_set(3.0);
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    mcu
}

/// A resistor of `ohms` between `ends`, as the part `reference`.
fn resistor(mcu: &mut Standalone, reference: &str, ends: [NetId; 2], ohms: u64) {
    let mut part = mcu.sim.component_build(reference, Some("resistor")).on(mcu.rails);
    part.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(ohms) });
}

/// A divider on the pin `pin`: `up` ohms to VCC and `down` to GND.
fn divider(mcu: &mut Standalone, pin: &str, up: u64, down: u64) {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    resistor(mcu, &format!("R{pin}+"), [rails.vcc, net], up);
    resistor(mcu, &format!("R{pin}-"), [net, rails.gnd], down);
}

/// Run `mcu` for the program's cycles, or until nothing more can happen.
fn finish(mcu: &mut Standalone) {
    let stop = mcu.run(CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// Run `mcu` to `us` microseconds, or until nothing more can happen.
fn run_to(mcu: &mut Standalone, us: u64) {
    let stop = mcu.advance_to(Time::from_us(us));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// The fault that `mcu` stops with.
fn fault(mut mcu: Standalone) -> ComponentFault {
    of_u1(mcu.run(CYCLES).unwrap_err())
}

/// The ADC10's fault that `mcu` stops with.
fn adc10_fault(mcu: Standalone) -> PeripheralFault {
    match fault(mcu) {
        ComponentFault::Peripheral { peripheral, fault } if peripheral == "ADC10" => fault,
        other => panic!("not the ADC10's: {other:?}"),
    }
}

/// Whether `mcu` stops with the ADC10's undefined behaviour that `what`
/// describes.
fn undefined(mcu: Standalone, what: &str) -> bool {
    match adc10_fault(mcu) {
        PeripheralFault::Undefined { what: by } => by.contains(what),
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

/// How long ADC10BUSY is set, reading ADC10CTL1 at every cycle of the
/// core, which loops on a `jmp .` of 2 cycles as the ADC10 converts.
fn busy_for(mcu: &mut Standalone) -> Time {
    let busy = |mcu: &mut Standalone| {
        mcu.step().unwrap();
        let busy = mcu.read(ADC10CTL1, Size::Half).unwrap() as u16 & ctl1::BUSY != 0;
        (busy, mcu.now())
    };
    let from = (0..1000).map(|_| busy(mcu)).find(|&(busy, _)| busy).expect("it starts").1;
    let to = (0..1000).map(|_| busy(mcu)).find(|&(busy, _)| !busy).expect("it ends").1;
    Time::from_ps(to.as_ps() - from.as_ps())
}

// ---- conversions ----

/// "NADC = 1023 × (VIN – VR–) / (VR+ – VR–)": a divider of 10 kΩ and 30 kΩ
/// holds A1, P1.1, at 2.25 V, three quarters of VCC, which is VR+ with
/// SREFx = 0. SLAU144K sections 22.2.1 and 22.2.6.1.
#[test]
fn a_conversion_reads_a_voltage_divider_on_a_pin() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1000, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0010, &0x01b0
         bis #0x0003, &0x01b0
     wait:
         bit #0x0004, &0x01b0
         jz wait
         mov &0x01b4, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 767);
}

/// With ADC10DF set, ADC10MEM reads "left-justified 2s-complement": 767,
/// 2FFh, is 0FFh above the middle, so 3FC0h. SLAU144K table 22-8.
#[test]
fn adc10df_reads_the_result_left_justified_in_twos_complement() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1200, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0010, &0x01b0
         bis #0x0003, &0x01b0
     wait:
         bit #0x0004, &0x01b0
         jz wait
         mov &0x01b4, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0x3FC0);
}

/// "When REF2_5V = 1, the internal reference is 2.5 V", VR+ with SREFx = 1,
/// once it has settled for tREFON, 30 µs: a divider of 10 kΩ and 40 kΩ
/// holds A0 at 2.4 V, 982 of 1023. SLAU144K section 22.2.3, SLAS735J
/// "10-Bit ADC, Built-In Voltage Reference".
#[test]
fn the_internal_reference_is_full_scale_once_settled() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x004a
         mov #0x2070, &0x01b0
         mov #20, r4
     settle:
         dec r4
         jnz settle
         bis #0x0003, &0x01b0
     wait:
         bit #0x0004, &0x01b0
         jz wait
         mov &0x01b4, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 40_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 982);
}

/// A conversion against the internal reference within tREFON of setting
/// REFON: SLAS735J gives the reference only its 30 µs to settle.
#[test]
fn a_conversion_against_the_internal_reference_while_it_settles_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x004a
         mov #0x2070, &0x01b0
         bis #0x0003, &0x01b0
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 40_000);
    assert!(undefined(mcu, "tREFON"));
}

/// SREFx = 1 selects VREF+, which "REFON = 1 enables". SLAU144K section
/// 22.2.3.
#[test]
fn a_conversion_against_the_internal_reference_with_refon_clear_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x004a
         mov #0x2010, &0x01b0
         bis #0x0003, &0x01b0
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 40_000);
    assert!(undefined(mcu, "REFON clear"));
}

/// With REFBURST set, "the buffer is automatically disabled when the ADC10
/// is not actively converting", and sampling must last tREFBURST, 2 µs for
/// the internal reference at 2.5 V with ADC10SR = 0. Sixteen cycles of
/// ADC10OSC, 3.2 µs, are enough, and the conversion reads as without
/// REFBURST. SLAU144K sections 22.2.3.1 and 22.2.5, SLAS735J "10-Bit ADC,
/// Built-In Voltage Reference".
#[test]
fn refburst_sampled_for_trefburst_converts_against_the_internal_reference() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x004a
         mov #0x3170, &0x01b0
         mov #20, r4
     settle:
         dec r4
         jnz settle
         bis #0x0003, &0x01b0
     wait:
         bit #0x0004, &0x01b0
         jz wait
         mov &0x01b4, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 40_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 982);
}

/// Four cycles of ADC10OSC, 0.8 µs, are less than the 2 µs of tREFBURST
/// that the buffer takes to settle in burst mode. SLAU144K section 22.2.5,
/// SLAS735J "10-Bit ADC, Built-In Voltage Reference".
#[test]
fn refburst_sampled_for_less_than_trefburst_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x004a
         mov #0x2170, &0x01b0
         mov #20, r4
     settle:
         dec r4
         jnz settle
         bis #0x0003, &0x01b0
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 40_000);
    assert!(undefined(mcu, "tREFBURST"));
}

/// With VCC as VR+ no buffer is in the way, so REFBURST leaves even a short
/// sampling time alone. SLAU144K section 22.2.3.
#[test]
fn refburst_against_vcc_needs_no_trefburst() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1000, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0110, &0x01b0
         bis #0x0003, &0x01b0
     wait:
         bit #0x0004, &0x01b0
         jz wait
         mov &0x01b4, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 767);
}

/// "tREFBURST = SR × VRef − 0.5 µs", SR "~1 µs/V when ADC10SR = 0 and ~2
/// µs/V when ADC10SR = 1": 2 µs at 2.5 V with ADC10SR = 0, SLAS735J's
/// tREFBURST, and the 2.5 µs at 1.5 V with ADC10SR = 1 of SLAU144K's
/// example. SLAU144K section 22.2.5.
#[test]
fn trefburst_follows_the_buffers_slew_rate() {
    assert_eq!(super::t_refburst(2.5, false), Time::from_us(2));
    assert_eq!(super::t_refburst(1.5, true), Time::from_ns(2500));
    assert_eq!(super::t_refburst(1.5, false), Time::from_us(1));
}

/// The voltage and the level of P1.4, which carries VREF+.
fn vref_pin(mcu: &Standalone) -> (Option<f64>, Level) {
    let net = mcu.pad("P1.4").unwrap();
    (mcu.sim.voltage(net, mcu.rails.gnd), mcu.sim.nets().level(net))
}

/// "The internal reference voltage may be used ... when REFOUT = 1, externally
/// on pin VREF+", which is P1.4 with ADC10AE0's bit 4 set. It is known once it
/// has settled for tREFON, 30 µs. SLAU144K section 22.2.3, SLAS735J table 18
/// and "10-Bit ADC, Built-In Voltage Reference".
#[test]
fn refout_puts_the_settled_reference_on_its_pin() {
    for (elf, volts) in [
        (
            msp430_asm!(
                "mov #0x5a80, &0x0120
                 mov.b #0x10, &0x004a
                 mov #0x0220, &0x01b0
                 jmp ."
            ),
            1.5,
        ),
        (
            msp430_asm!(
                "mov #0x5a80, &0x0120
                 mov.b #0x10, &0x004a
                 mov #0x0260, &0x01b0
                 jmp ."
            ),
            2.5,
        ),
    ] {
        let mut mcu = chip(elf);
        run_to(&mut mcu, 30);
        assert_eq!(vref_pin(&mcu), (None, Level::Unknown), "it settles");
        run_to(&mut mcu, 100);
        assert_eq!(vref_pin(&mcu).0, Some(volts));
    }
}

/// tREFON is a parameter of the chip, 30 µs at most by SLAS735J "10-Bit ADC,
/// Built-In Voltage Reference": 25 µs after REFON, a chip whose reference
/// settles in 20 µs has it on VREF+, and one that takes the 30 µs not yet.
#[test]
fn refout_puts_the_reference_on_its_pin_once_this_chip_has_settled() {
    for (trefon, volts) in [("20 us", Some(1.5)), ("30 us", None)] {
        let mut mcu = built(
            config().param("tREFON", trefon).unwrap(),
            msp430_asm!(
                "mov #0x5a80, &0x0120
                 mov.b #0x10, &0x004a
                 mov #0x0220, &0x01b0
                 jmp ."
            ),
        );
        // REFON is set as the third instruction ends, at about 19 µs.
        run_to(&mut mcu, 19 + 25);
        assert_eq!(vref_pin(&mcu).0, volts, "tREFON {trefon}");
    }
}

/// A conversion against the internal reference within the 30 µs of tREFON
/// faults on a chip whose reference has settled in 20 µs too, as another
/// chip's may not have: here 25 µs after REFON. SLAS735J "10-Bit ADC, Built-In
/// Voltage Reference".
#[test]
fn a_conversion_against_a_reference_that_settled_early_faults_within_the_longest_trefon() {
    let config = config().param("tREFON", "20 us").unwrap();
    let mut mcu = built(
        config,
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x01, &0x004a
             mov #0x2070, &0x01b0
             mov #6, r4
         settle:
             dec r4
             jnz settle
             bis #0x0003, &0x01b0
             jmp ."
        ),
    );
    divider(&mut mcu, "P1.0", 10_000, 40_000);
    assert!(undefined(mcu, "tREFON"));
}

/// SLAS735J table 18 has VREF+ on P1.4 with ADC10AE.4 set, and says nothing of
/// the pin with REFOUT set and that clear.
#[test]
fn refout_without_the_pins_analog_enable_leaves_it_at_a_level_nobody_knows() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0220, &0x01b0
         jmp ."
    ));
    run_to(&mut mcu, 100);
    assert_eq!(vref_pin(&mcu), (None, Level::Unknown));
}

/// "0b = Reference output off", and with REFON clear the reference and its
/// buffer are disabled. SLAU144K section 22.2.3.1 and table 22-4.
#[test]
fn clearing_refout_or_refon_lets_go_of_the_pin() {
    let refout = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x10, &0x004a
         mov #0x0220, &0x01b0
         mov #100, r4
     settle:
         dec r4
         jnz settle
         bic #0x0200, &0x01b0
         jmp ."
    );
    let refon = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x10, &0x004a
         mov #0x0220, &0x01b0
         mov #100, r4
     settle:
         dec r4
         jnz settle
         bic #0x0020, &0x01b0
         jmp ."
    );
    for elf in [refout, refon] {
        let mut mcu = chip(elf);
        run_to(&mut mcu, 200);
        assert_eq!(vref_pin(&mcu).0, Some(1.5));
        run_to(&mut mcu, 1000);
        assert_eq!(vref_pin(&mcu), (None, Level::Floating));
    }
}

/// "When REFBURST = 1, the buffer is automatically disabled when the ADC10 is
/// not actively converting": the pin has the reference only during the
/// conversion, once the buffer has settled. SLAU144K section 22.2.3.1.
#[test]
fn refburst_has_the_reference_on_its_pin_only_during_a_conversion() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x11, &0x004a
         mov #0x3b70, &0x01b0
         mov #20, r4
     settle:
         dec r4
         jnz settle
         bis #0x0003, &0x01b0
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 10_000);
    let mut seen = vec![vref_pin(&mcu)];
    for us in 1..200 {
        run_to(&mut mcu, us);
        if seen.last() != Some(&vref_pin(&mcu)) {
            seen.push(vref_pin(&mcu));
        }
    }
    let off = (None, Level::Floating);
    let settling = (None, Level::Unknown);
    assert_eq!(seen, [off, settling, (Some(2.5), Level::Unknown), off]);
}

/// ILD,VREF+, the "maximum VREF+ load current", is 1 mA: 1 kΩ draws 1.5 mA, and
/// 10 kΩ takes 4 mV of the 1.5 V. SLAS735J "10-Bit ADC, Built-In Voltage
/// Reference".
#[test]
fn a_load_on_vref_may_draw_1_ma() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x10, &0x004a
         mov #0x0220, &0x01b0
         jmp ."
    );
    let load = |ohms| {
        let mut mcu = chip(elf);
        let ends = [mcu.pad("P1.4").unwrap(), mcu.rails.gnd];
        resistor(&mut mcu, "RL", ends, ohms);
        mcu
    };
    let mut light = load(10_000);
    run_to(&mut light, 100);
    let volts = vref_pin(&light).0.unwrap();
    assert!((1.495..1.497).contains(&volts), "{volts} V");
    assert_eq!(finding(load(1000)), (FindingKind::Overcurrent, "VREF+"));
}

/// VCC,REF+ is 2.9 V at least for the reference of 2.5 V. SLAS735J "10-Bit ADC,
/// Built-In Voltage Reference".
#[test]
fn refout_with_vcc_below_the_references_least_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x10, &0x004a
         mov #0x0260, &0x01b0
         jmp ."
    ));
    mcu.volts_set(2.5);
    assert!(undefined(mcu, "VCC,REF+"));
}

/// INCHx = 1011b is "(VCC – VSS) / 2", 1.5 V, which against the 2.5 V
/// reference is 614 of 1023. Eight cycles of ADC10OSC sample it for 1.6 µs,
/// more than tVMID(sample). SLAU144K table 22-5, SLAS735J "10-Bit ADC,
/// Temperature Sensor and Built-In VMID".
#[test]
fn vmid_is_half_of_vcc() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xb000, &0x01b2
         mov #0x2870, &0x01b0
         mov #20, r4
     settle:
         dec r4
         jnz settle
         bis #0x0003, &0x01b0
     wait:
         bit #0x0004, &0x01b0
         jz wait
         mov &0x01b4, r5
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 614);
}

/// Four cycles of ADC10OSC, 0.8 µs, are less than tVMID(sample), 1220 ns.
/// SLAS735J "10-Bit ADC, Temperature Sensor and Built-In VMID".
#[test]
fn vmid_sampled_for_less_than_tvmid_faults() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xb000, &0x01b2
         mov #0x0010, &0x01b0
         bis #0x0003, &0x01b0
         jmp ."
    ));
    assert!(undefined(mcu, "tVMID"));
}

/// Converts the temperature sensor, INCHx = 1010b, against the internal
/// reference at 1.5 V, settled for 60 µs, more than tREFON. ADC10OSC
/// divided by 4 is 1.25 MHz, and 64 of its cycles sample the sensor for
/// 51.2 µs, more than tSensor(sample). The result goes to r5.
const TEMPERATURE: &[u8] = msp430_asm!(
    "mov #0x5a80, &0x0120
     mov #0xa060, &0x01b2
     mov #0x3830, &0x01b0
     mov #20, r4
 settle:
     dec r4
     jnz settle
     bis #0x0003, &0x01b0
 wait:
     bit #0x0004, &0x01b0
     jz wait
     mov &0x01b4, r5
     jmp ."
);

/// The temperature sensor's typical transfer function, "VTEMP =
/// 0.00355(TEMPC) + 0.986", SLAU144K figure 22-13, with SLAS735J's TCSENSOR
/// of 3.55 mV/°C: 1.07475 V at 25 °C, 1.0925 V at 30 °C and 1.28775 V at
/// 85 °C, which against 1.5 V are 733, 745 and 878 of 1023.
#[test]
fn the_temperature_sensor_reads_its_typical_voltage_at_the_temperature() {
    for (celsius, code) in [(25.0, 733), (30.0, 745), (85.0, 878)] {
        let mut mcu = built(config().temperature(celsius), TEMPERATURE);
        finish(&mut mcu);
        assert_eq!(r(&mcu, 5), code, "{celsius} °C");
    }
}

/// The chip with [`TEMPERATURE`], its die at 25 °C, run until ADC10BUSY is set.
/// The next 51.2 µs sample the sensor, and the 10.4 µs after convert.
fn sampling_at_25_degrees() -> (Standalone, Quantity<f64>) {
    let sim = Sim::new();
    let temperature = Quantity::new(&sim, 25.0);
    let mut mcu = built_in(sim, config().temperature(temperature.clone()), TEMPERATURE);
    while mcu.read(ADC10CTL1, Size::Half).unwrap() & u32::from(ctl1::BUSY) == 0 {
        mcu.step().unwrap();
    }
    (mcu, temperature)
}

/// The sensor is read as SAMPCON falls, SLAU144K figure 22-3: at 85 °C if the
/// die steps to that while it is sampled, and at 25 °C if only the conversion
/// is still going on.
#[test]
fn the_temperature_sensor_reads_the_temperature_as_its_sampling_ends() {
    for (after, code) in [(40, 878), (56, 733)] {
        let (mut mcu, temperature) = sampling_at_25_degrees();
        let at = mcu.now() + Time::from_us(after);
        temperature.set(&mut mcu.sim, at, 85.0);
        finish(&mut mcu);
        assert_eq!(r(&mcu, 5), code, "after {after} µs");
    }
}

/// A conversion before the die's temperature steps and one after it read the
/// two temperatures.
#[test]
fn the_temperature_sensor_follows_a_temperature_that_changes() {
    let (mut mcu, temperature) = sampling_at_25_degrees();
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 733);
    temperature.set_now(&mut mcu.sim, 85.0);
    // ADC10SC with ENC set starts another. ADC10ON, REFON, ADC10SHT = 64 and
    // SREF = 1 stay as they are.
    mcu.write(ADC10CTL0, Size::Half, 0x3833).unwrap();
    finish(&mut mcu);
    assert_eq!(mcu.read(ADC10MEM, Size::Half), Ok(878));
}

/// "When using the temperature sensor, the sample period must be greater
/// than 30 µs", SLAU144K section 22.2.8, SLAS735J tSensor(sample). Four
/// cycles of ADC10OSC are 0.8 µs.
#[test]
fn the_temperature_sensor_sampled_for_less_than_tsensor_faults() {
    let mcu = built(
        config().temperature(25.0),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov #0xa000, &0x01b2
             mov #0x0010, &0x01b0
             bis #0x0003, &0x01b0
             jmp ."
        ),
    );
    assert!(undefined(mcu, "tSensor(sample)"));
}

/// Without a temperature for the sensor to read, converting it faults.
#[test]
fn the_temperature_sensor_without_a_temperature_is_not_modelled() {
    let mcu = chip(TEMPERATURE);
    let what = "the ADC10's temperature sensor without a temperature for it to read \
                (Config::temperature, or the Die of a part built by name)";
    assert_eq!(adc10_fault(mcu), PeripheralFault::Unmodelled { what });
}

/// A pin that nothing drives has no voltage to convert.
#[test]
fn converting_a_floating_pin_is_a_finding() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1000, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0010, &0x01b0
         bis #0x0003, &0x01b0
         jmp ."
    ));
    assert_eq!(finding(mcu), (FindingKind::FloatingInput, "an ADC10 input"));
}

/// ADC10MEM is "Unchanged" by a reset, table 22-3, so it holds nothing
/// defined until a conversion.
#[test]
fn adc10mem_holds_no_defined_value_before_a_conversion() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov &0x01b4, r5
         jmp ."
    ));
    assert_eq!(finding(mcu), (FindingKind::UndefinedRegister, "the ADC10's ADC10MEM"));
}

/// "Resetting ENC in single-channel single-conversion mode stops a
/// conversion immediately and the results are unpredictable." SLAU144K
/// section 22.2.6.6.
#[test]
fn clearing_enc_during_a_single_conversion_leaves_adc10mem_undefined() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1000, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x1810, &0x01b0
         bis #0x0003, &0x01b0
         bic #0x0002, &0x01b0
         mov &0x01b2, r5
         mov &0x01b4, r6
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    assert_eq!(finding(mcu), (FindingKind::UndefinedRegister, "the ADC10's ADC10MEM"));
}

// ---- timing ----

/// "The SHTx bits select the sample period tsample to be 4, 8, 16, or 64
/// ADC10CLK cycles", after synchronisation with ADC10CLK, and the
/// conversion "requires 13 ADC10CLK cycles". ADC10CLK is SMCLK divided by
/// 2, 500 kHz, so 2 µs a cycle. SLAU144K section 22.2.5 and figure 22-3.
#[test]
fn a_conversion_samples_for_adc10shtx_and_converts_for_13_cycles() {
    for (ctl0, cycles) in [(0x0010, 4), (0x0810, 8), (0x1010, 16), (0x1810, 64)] {
        let mut mcu = chip(msp430_asm!(
            "mov #0x5a80, &0x0120
             mov #0x1038, &0x01b2
             mov.b #0x02, &0x004a
             mov &0x0200, r4
             mov r4, &0x01b0
             bis #0x0003, &0x01b0
             jmp ."
        ));
        mcu.write(0x0200, Size::Half, ctl0).unwrap();
        divider(&mut mcu, "P1.1", 10_000, 30_000);
        // Sampling starts within a cycle of ADC10CLK of SHI's edge, and the
        // loop sees each change within its 2 µs.
        let busy = busy_for(&mut mcu).as_ps() / 1_000_000;
        let (least, most) = (2 * (cycles + 13) - 2, 2 * (cycles + 14) + 2);
        assert!((least..=most).contains(&busy), "{cycles}: {busy} µs");
    }
}

/// Timer0_A3's OUT1, also on P1.2, triggers a conversion of A1 at TACCR1,
/// 200 counts of SMCLK at 1 MHz. Sampling starts at the next edge of
/// ADC10CLK, SMCLK too, and ends four later. A1 is low, and high from
/// `step` after SHI rises, if given. The result, and when SHI rose.
fn sampled_with_mclk_slow(step: Option<Time>) -> (u16, Time) {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x30, &0x0058
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0022
         mov.b #0x02, &0x004a
         mov #0x1418, &0x01b2
         mov #0x0010, &0x01b0
         bis #0x0002, &0x01b0
         mov #200, &0x0174
         mov #0x0020, &0x0164
         mov #0x0220, &0x0160
     wait:
         bit #0x0004, &0x01b0
         jz wait
         mov &0x01b4, r5
         jmp ."
    ));
    let input = bench(&mut mcu, "P1.1");
    mcu.drive(input, Drive::Low);
    if let Some(step) = step {
        mcu.driver_schedule(input, Drive::High, Time::from_us(SHI_US) + step);
    }
    run_to(&mut mcu, 2_000);
    let rising = mcu.nets().history(mcu.pad("P1.2").unwrap());
    let rising = rising.iter().find(|&&(_, level)| level == Level::High).map(|&(time, _)| time);
    (r(&mcu, 5), rising.expect("SHI rose"))
}

/// When SHI rises in [`sampled_with_mclk_slow`], as P1.2 shows.
const SHI_US: u64 = 541;

/// The ADC10 counts ADC10CLK, whatever MCLK: with MCLK at an eighth of
/// SMCLK, sampling still ends five SMCLK cycles after SHI rises, and not at
/// MCLK's next edge. SLAU144K section 22.2.5 and figure 22-3.
#[test]
fn sampling_ends_at_an_edge_of_adc10clk_whatever_mclk() {
    let (_, shi) = sampled_with_mclk_slow(None);
    assert_eq!(shi, Time::from_us(SHI_US));
    assert_eq!(sampled_with_mclk_slow(Some(Time::from_ns(4_500))).0, 1023);
    assert_eq!(sampled_with_mclk_slow(Some(Time::from_ns(5_500))).0, 0);
}

/// An fADC10CLK below SLAS735J's 0.45 MHz: SMCLK divided by 8 is 125 kHz.
#[test]
fn an_adc10clk_outside_fadc10clk_is_a_finding() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x10f8, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0010, &0x01b0
         bis #0x0003, &0x01b0
         jmp ."
    ));
    let by = "the ADC10's ADC10CLK, outside SLAS735J's fADC10CLK";
    assert_eq!(finding(mcu), (FindingKind::ClockFrequency, by));
}

/// A conversion takes ADC10CLK as it starts: DIVSx = 11b, /8, SLAU144K
/// section 5.3.3, between two conversions on SMCLK takes the second's
/// ADC10CLK below SLAS735J's fADC10CLK of 0.45 MHz, to 125 kHz.
#[test]
fn a_change_of_smclk_between_conversions_times_the_next() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1018, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0010, &0x01b0
         bis #0x0003, &0x01b0
     wait:
         bit #0x0004, &0x01b0
         jz wait
         bic #0x0004, &0x01b0
         mov.b #0x06, &0x0058
         bis #0x0001, &0x01b0
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    let by = "the ADC10's ADC10CLK, outside SLAS735J's fADC10CLK";
    assert_eq!(finding(mcu), (FindingKind::ClockFrequency, by));
}

/// SLAU144K does not say what a conversion does when its clock changes
/// during it: DIVSx = 01b, /2, while the ADC10 converts on SMCLK faults.
#[test]
fn a_change_of_smclk_during_a_conversion_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1018, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0010, &0x01b0
         bis #0x0003, &0x01b0
         mov.b #0x02, &0x0058
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    let what = "a change of SMCLK while a peripheral counts it";
    assert_eq!(fault(mcu), named("BCS", PeripheralFault::Unmodelled { what }));
}

// ---- sequences and the DTC ----

/// "The sequence begins with the channel selected by INCHx and decrements
/// to channel A0", with MSC set each conversion starting the next, and the
/// DTC writes each result from ADC10SA up, setting ADC10IFG once the block
/// of ADC10DTC1 = 3 is full, which wakes the CPU from LPM0. SLAU144K
/// sections 22.2.6.2, 22.2.6.5 and 22.2.7.1.
#[test]
fn the_dtc_stores_a_sequence_of_channels() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0400, sp
         mov #0x2002, &0x01b2
         mov.b #0x07, &0x004a
         mov.b #3, &0x0049
         mov #0x0098, &0x01b0
         mov #0x0300, &0x01bc
         bis #0x0003, &0x01b0
         bis #0x0018, sr
         jmp .
     done:
         mov &0x0300, r5
         mov &0x0302, r6
         mov &0x0304, r7
         jmp .
         .section .vectors, \"a\"
         .space 2 * 21
         .word done
         "
    ));
    divider(&mut mcu, "P1.0", 10_000, 30_000);
    divider(&mut mcu, "P1.1", 30_000, 10_000);
    divider(&mut mcu, "P1.2", 20_000, 30_000);
    finish(&mut mcu);
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [614, 256, 767]);
}

/// The results of a program that converts A2 to A0 into 300h to 304h with
/// the DTC, and then reads them into R5 to R7.
fn stored(elf: &[u8]) -> [u16; 3] {
    let mut mcu = chip(elf);
    divider(&mut mcu, "P1.0", 10_000, 30_000);
    divider(&mut mcu, "P1.1", 30_000, 10_000);
    divider(&mut mcu, "P1.2", 20_000, 30_000);
    finish(&mut mcu);
    [5, 6, 7].map(|n| r(&mcu, n))
}

/// "If the MCLK source is off, the DTC temporarily restarts MCLK, sourced
/// with DCOCLK, only during a transfer. The CPU remains off": in LPM3 and
/// in LPM4 the DTC stores the sequence as in LPM0, ADC10OSC converting.
/// SLAU144K section 22.2.7.4.
#[test]
fn the_dtc_writes_with_mclk_off_in_lpm3_and_lpm4() {
    let lpm3 = stored(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0400, sp
         mov #0x2002, &0x01b2
         mov.b #0x07, &0x004a
         mov.b #3, &0x0049
         mov #0x0098, &0x01b0
         mov #0x0300, &0x01bc
         bis #0x0003, &0x01b0
         bis #0x00d8, sr
         jmp .
     done:
         mov &0x0300, r5
         mov &0x0302, r6
         mov &0x0304, r7
         jmp .
         .section .vectors, \"a\"
         .space 2 * 21
         .word done
         "
    ));
    let lpm4 = stored(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0400, sp
         mov #0x2002, &0x01b2
         mov.b #0x07, &0x004a
         mov.b #3, &0x0049
         mov #0x0098, &0x01b0
         mov #0x0300, &0x01bc
         bis #0x0003, &0x01b0
         bis #0x00f8, sr
         jmp .
     done:
         mov &0x0300, r5
         mov &0x0302, r6
         mov &0x0304, r7
         jmp .
         .section .vectors, \"a\"
         .space 2 * 21
         .word done
         "
    ));
    assert_eq!(lpm3, [614, 256, 767]);
    assert_eq!(lpm4, [614, 256, 767]);
}

/// The DTC restarts MCLK "sourced with DCOCLK", so in LPM3 with MCLK from
/// the VLO its timing is the DCO's, which is not modelled. LFXT1Sx = 10
/// selects the VLO, and OFIFG is cleared, as MCLK is the DCO while it is
/// set. A0 is converted again and again, each conversion 77 cycles of
/// ADC10OSC divided by 8, 123 µs, so that the later transfers come once
/// the CPU sleeps. SLAU144K sections 5.2.7, 22.2.6.3 and 22.2.7.4.
#[test]
fn a_dtc_write_in_lpm3_with_mclk_from_the_vlo_is_not_modelled() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x20, &0x0053
         bic.b #0x02, &0x0002
         mov #0x00e4, &0x01b2
         mov.b #0x01, &0x004a
         mov.b #8, &0x0049
         mov #0x1898, &0x01b0
         mov #0x0300, &0x01bc
         bis #0x0003, &0x01b0
         mov.b #0xc0, &0x0058
         bis #0x00d8, sr
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 30_000);
    let what = "a DTC write of the ADC10's in LPM2 to LPM4 with MCLK from LFXT1 or the VLO, for \
                which the DTC restarts MCLK from the DCO";
    assert_eq!(adc10_fault(mcu), PeripheralFault::Unmodelled { what });
}

/// "Any instruction that modifies a destination can be used to modify a
/// flash location": SLAU144K says nothing of the DTC writing flash, so a
/// block at E000h is undefined. SLAU144K sections 7.3.3 and 22.2.7.1.
#[test]
fn a_dtc_write_to_flash_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x004a
         mov.b #1, &0x0049
         mov #0x0010, &0x01b0
         mov #0xe000, &0x01bc
         bis #0x0003, &0x01b0
         jmp ."
    ));
    divider(&mut mcu, "P1.0", 10_000, 30_000);
    assert!(undefined(mcu, "to flash"));
}

/// A program that converts A2 to A0 with the DTC set to `transfers`, while
/// the CPU counts in R4.
fn counting(transfers: u16) -> Standalone {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x2002, &0x01b2
         mov.b #0x07, &0x004a
         mov.b &0x0200, &0x0049
         mov #0x0090, &0x01b0
         mov #0x0300, &0x01bc
         clr r4
         bis #0x0003, &0x01b0
         .rept 300
         inc r4
         .endr
         jmp ."
    ));
    mcu.write(0x0200, Size::Byte, transfers.into()).unwrap();
    divider(&mut mcu, "P1.0", 10_000, 30_000);
    divider(&mut mcu, "P1.1", 30_000, 10_000);
    divider(&mut mcu, "P1.2", 20_000, 30_000);
    mcu
}

/// "Each DTC transfer requires one CPU MCLK. To avoid any bus contention
/// during the DTC transfer, the CPU is halted, if active, for the one MCLK
/// required for the transfer." Three writes cost the CPU three cycles.
/// SLAU144K section 22.2.7.
#[test]
fn each_dtc_write_halts_the_active_cpu_for_a_cycle_of_mclk() {
    let count = |transfers| {
        let mut mcu = counting(transfers);
        run_to(&mut mcu, 200);
        r(&mcu, 4)
    };
    assert_eq!(count(0) - count(3), 3);
}

/// "The block ends at ADC10SA + 2n – 2", and "No additional DTC transfers
/// occur until a write to ADC10SA". SLAU144K section 22.2.7.1.
#[test]
fn the_dtc_writes_one_block_and_stops() {
    let mut mcu = counting(2);
    mcu.write(0x0304, Size::Half, 0x1234).unwrap();
    run_to(&mut mcu, 200);
    let words = [0x0300, 0x0302, 0x0304].map(|addr| mcu.read(addr, Size::Half).unwrap());
    assert_eq!(words, [614, 256, 0x1234]);
}

/// In two-block mode ADC10IFG and ADC10B1 are set once block one is full,
/// and ADC10IFG again, with ADC10B1 cleared, once block two is. The
/// repeated conversions of A1 fill both blocks of ADC10DTC1 = 2, each in
/// 77 cycles of ADC10OSC divided by 8, 123 µs, which the CPU sees between.
/// SLAU144K section 22.2.7.2.
#[test]
fn two_block_mode_fills_block_one_then_block_two() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x10e4, &0x01b2
         mov.b #0x02, &0x004a
         mov.b #0x08, &0x0048
         mov.b #2, &0x0049
         mov #0x1890, &0x01b0
         mov #0x0300, &0x01bc
         bis #0x0003, &0x01b0
     one:
         bit #0x0004, &0x01b0
         jz one
         mov.b &0x0048, r5
         bic #0x0004, &0x01b0
     two:
         bit #0x0004, &0x01b0
         jz two
         mov.b &0x0048, r6
         bic #0x0002, &0x01b0
     idle:
         bit #0x0001, &0x01b2
         jnz idle
         mov &0x0300, r7
         mov &0x0306, r8
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    finish(&mut mcu);
    assert_eq!([5, 6, 7, 8].map(|n| r(&mcu, n)), [0x0A, 0x08, 767, 767]);
}

/// "A continuous transfer is selected if ADC10CT bit is set. The DTC does
/// not stop after block one", and starts again at ADC10SA: the third result
/// of a block of two goes to ADC10SA, not past the block. SLAU144K section
/// 22.2.7.3.
#[test]
fn adc10ct_starts_the_block_again() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1234, &0x0304
         mov #0x10e4, &0x01b2
         mov.b #0x02, &0x004a
         mov.b #0x04, &0x0048
         mov.b #2, &0x0049
         mov #0x1890, &0x01b0
         mov #0x0300, &0x01bc
         bis #0x0003, &0x01b0
     one:
         bit #0x0004, &0x01b0
         jz one
         bic #0x0004, &0x01b0
     two:
         bit #0x0004, &0x01b0
         jz two
         bic #0x0002, &0x01b0
     idle:
         bit #0x0001, &0x01b2
         jnz idle
         mov &0x0304, r5
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0x1234);
}

// ---- triggers ----

/// A program that converts A1 each time Timer0_A3's OUT1 rises, every
/// 100 µs, in mode `conseq`, and counts the ADC10's interrupts in R5.
fn timed(conseq: u16) -> Standalone {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0400, sp
         mov &0x0200, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x0018, &0x01b0
         bis #0x0002, &0x01b0
         mov #99, &0x0172
         mov #50, &0x0174
         mov #0x00e0, &0x0164
         clr r5
         eint
         mov #0x0210, &0x0160
         jmp .
     done:
         inc r5
         reti
         .section .vectors, \"a\"
         .space 2 * 21
         .word done
         "
    ));
    mcu.write(0x0200, Size::Half, (0x1400 | conseq << 1).into()).unwrap();
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    mcu
}

/// In repeat-single-channel mode each rising edge of SHI, here Timer0_A3's
/// OUT1 with SHSx = 01b, starts a conversion, ten in 1 ms after the first
/// period. SLAU144K
/// sections 22.2.5 and 22.2.6.3, table 22-5.
#[test]
fn a_timer_output_triggers_each_repeated_conversion() {
    let mut mcu = timed(2);
    run_to(&mut mcu, 1080);
    assert_eq!(r(&mcu, 5), 10);
}

/// "When any other trigger source is used, ENC must be toggled between each
/// conversion." SLAU144K section 22.2.6.1.
#[test]
fn a_timer_triggers_one_single_conversion_until_enc_is_toggled() {
    let mut mcu = timed(0);
    run_to(&mut mcu, 1080);
    assert_eq!(r(&mcu, 5), 1);
}

// ---- analog enables ----

/// "The ADC10AEx bits provide the ability to disable the port pin input
/// and output buffers": an output that drives P1.0 high lets it float.
/// SLAU144K section 22.2.2.1, SLAS735J table 16.
#[test]
fn an_analog_enable_takes_the_pin_from_its_port() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x0021
         mov.b #0x01, &0x0022
         mov &0x0200, r4
         mov.b r4, &0x004a
         jmp ."
    ));
    mcu.write(0x0200, Size::Half, 0).unwrap();
    let net = mcu.pad("P1.0").unwrap();
    finish(&mut mcu);
    assert_eq!(mcu.nets().level(net), Level::High);
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x0021
         mov.b #0x01, &0x0022
         mov.b #0x01, &0x004a
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!(mcu.nets().level(net), Level::Floating);
}

/// "The analog enable bit of not implemented channels should not be
/// programmed to 1": the MSP430G2553 has no A12 to A15. SLAU144K table
/// 22-7.
#[test]
fn an_analog_enable_of_a_channel_without_a_pad_faults() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x10, &0x004b
         jmp ."
    ));
    assert!(undefined(mcu, "no pad carries"));
}

// ---- registers ----

/// ADC10SA is "200h with POR" by SLAU144K table 22-3, and resets to 0h by
/// table 22-11: no defined value until written.
#[test]
fn adc10sa_holds_no_defined_value_until_written() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov &0x01bc, r5
         jmp ."
    ));
    assert_eq!(finding(mcu), (FindingKind::UndefinedRegister, "the ADC10's ADC10SA"));
}

/// The bits of ADC10CTL0 and ADC10CTL1 that "can be modified only when ENC
/// = 0", here ADC10SHTx. SLAU144K tables 22-4 and 22-5.
#[test]
fn changing_a_bit_that_enc_locks_faults() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0012, &0x01b0
         mov #0x0812, &0x01b0
         jmp ."
    ));
    assert!(undefined(mcu, "can be modified only when ENC = 0"));
}

/// ADC10SC starts a conversion only with ENC set. SLAU144K figure 22-5.
#[test]
fn adc10sc_with_enc_clear_faults() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0011, &0x01b0
         jmp ."
    ));
    assert!(undefined(mcu, "ADC10SC set with ENC clear"));
}

/// "A DTC transfer must not be initiated while the ADC10 is busy."
/// SLAU144K section 22.2.7.
#[test]
fn writing_the_dtc_while_busy_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1000, &0x01b2
         mov.b #0x02, &0x004a
         mov #0x1810, &0x01b0
         bis #0x0003, &0x01b0
         mov.b #1, &0x0049
         jmp ."
    ));
    divider(&mut mcu, "P1.1", 10_000, 30_000);
    assert!(undefined(mcu, "while ADC10BUSY is set"));
}

/// ADC10FETCH "should normally be reset", and SLAU144K says nothing of
/// setting it. Table 22-9.
#[test]
fn setting_adc10fetch_faults() {
    let mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x0048
         jmp ."
    ));
    assert!(undefined(mcu, "ADC10FETCH"));
}
