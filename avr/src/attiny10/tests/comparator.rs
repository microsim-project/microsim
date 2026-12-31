//! The analog comparator of the four chips, from chapter 13 of DS40002060A.

use microsim_core::sim::net::SourceId;

use super::*;

const DIDR0: u16 = 0x17;
const ACSR: u16 = 0x1F;

// ACSR's, section 13.1.1.
const ACD: u8 = 1 << 7;
const ACO: u8 = 1 << 5;
const ACI: u8 = 1 << 4;
const ACIE: u8 = 1 << 3;
const ACIC: u8 = 1 << 2;
const FALLING: u8 = 0b10;
const RISING: u8 = 0b11;

/// Chips without the ADC, whose comparator is a peripheral of its own, and with
/// it.
fn devices() -> [&'static Device; 4] {
    [attiny4::device(), attiny5::device(), attiny9::device(), device()]
}

fn hold(mcu: &mut Standalone, pin: &str, volts: f64) -> SourceId {
    let (net, gnd) = (mcu.pad(pin).unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(net, gnd, volts)
}

/// A `device` that runs NOPs, with AIN0 and AIN1 at `volts`.
fn comparing(device: &'static Device, volts: [f64; 2]) -> (Standalone, [SourceId; 2]) {
    let mut mcu = idle(started(device).skip_start_up().param("tACID", Param::Typical).unwrap());
    let sources = [hold(&mut mcu, "PB0", volts[0]), hold(&mut mcu, "PB1", volts[1])];
    mcu.run(20).unwrap();
    (mcu, sources)
}

/// Chapter 13: "When the voltage on the positive pin AIN0 is higher than the
/// voltage on the negative pin AIN1, the Analog Comparator output, ACO, is
/// set." Section 11.3.1: AIN0 is PB0, and AIN1 PB1.
#[test]
fn aco_is_set_while_pb0_is_above_pb1() {
    for device in devices() {
        for (volts, aco) in [([2.0, 1.0], ACO), ([1.0, 2.0], 0)] {
            let (mut mcu, _) = comparing(device, volts);
            assert_eq!(get(&mut mcu, ACSR) & ACO, aco, "{} {volts:?}", device.name);
        }
    }
}

/// Section 13.1.1: bit 6 "is reserved and will always read zero". There is no
/// bandgap reference for it to select.
#[test]
fn acsr_has_no_acbg() {
    for device in devices() {
        let (mut mcu, _) = comparing(device, [2.0, 1.0]);
        set(&mut mcu, ACSR, 1 << 6 | ACIE | ACIC | RISING);
        assert_eq!(get(&mut mcu, ACSR) & !ACO, ACIE | ACIC | RISING, "{}", device.name);
        assert_eq!(get(&mut mcu, ACSR) & ACO, ACO, "{}", device.name);
    }
}

/// Table 13-1: ACIS1:0 of 00 have ACO's toggle set ACI, 10 its fall and 11 its
/// rise. 01 is reserved.
#[test]
fn acis_selects_the_edges_that_set_aci() {
    for device in devices() {
        for (acis, [rise, fall]) in
            [(0, [true; 2]), (FALLING, [false, true]), (RISING, [true, false])]
        {
            let (mut mcu, [ain0, _]) = comparing(device, [1.0, 2.0]);
            set(&mut mcu, ACSR, acis | ACI);
            for (volts, expected) in [(3.0, rise), (1.0, fall)] {
                mcu.sim.source_set(ain0, volts);
                mcu.run(20).unwrap();
                assert_eq!(get(&mut mcu, ACSR) & ACI != 0, expected, "{acis:#b} {volts} V");
                set(&mut mcu, ACSR, acis | ACI);
                assert_eq!(get(&mut mcu, ACSR) & ACI, 0);
            }
        }
        let (mut mcu, _) = comparing(device, [1.0, 2.0]);
        assert!(write(&mut mcu, ACSR, 0b01).is_err());
    }
}

/// Section 13.1.1: with ACD set "the power to the analog comparator is switched
/// off".
#[test]
fn acd_switches_the_comparator_off() {
    let (mut mcu, _) = comparing(device(), [2.0, 1.0]);
    set(&mut mcu, ACSR, ACD);
    mcu.run(20).unwrap();
    assert_eq!(get(&mut mcu, ACSR) & (ACD | ACO), ACD);
}

/// Table 10-1: the comparator takes vector 8. Table 8-1: it wakes the chip from
/// idle mode, and not from power-down and standby mode. Nor does it from ADC
/// noise reduction mode there, where the model has it do so.
// TODO: stop the comparator with clkI/O in ADC noise reduction mode.
#[test]
fn the_comparators_interrupt_wakes_the_chip_from_idle_mode() {
    for device in devices() {
        for mode in [0, POWER_DOWN, STANDBY] {
            let mut mcu = interrupted(started(device).skip_start_up(), |a| {
                store(a, ACSR, ACIE | RISING);
                store(a, SMCR, SE | mode);
                a.sei().sleep().halt();
            });
            let ain0 = hold(&mut mcu, "PB0", 1.0);
            hold(&mut mcu, "PB1", 2.0);
            mcu.advance_to(Time::from_us(200)).unwrap();
            assert!(mcu.cpu.sleeping);
            mcu.sim.source_set(ain0, 3.0);
            if mode == 0 {
                step_to(&mut mcu, 7);
            } else {
                mcu.advance_to(Time::from_us(400)).unwrap();
                assert!(mcu.cpu.sleeping, "{} {mode:#x}", device.name);
            }
        }
    }
}

/// Section 13.1.1: ACIC has the comparator trigger "the input capture function
/// in Timer/Counter0". Without it ICP0, PB1, does.
#[test]
fn acic_has_timer_0_capture_the_comparator() {
    for device in devices() {
        for (acic, captures) in [(ACIC, true), (0, false)] {
            let (mut mcu, [ain0, _]) = comparing(device, [1.0, 2.0]);
            set(&mut mcu, ACSR, acic);
            // ICES0, for a rise.
            set(&mut mcu, TCCR0B, 1 << 6 | 1);
            mcu.run(40).unwrap();
            set(&mut mcu, TIFR0, 1 << 5);
            mcu.sim.source_set(ain0, 3.0);
            mcu.run(20).unwrap();
            let low = get(&mut mcu, ICR0L);
            assert_eq!(get(&mut mcu, TIFR0) & 1 << 5 != 0, captures, "{}", device.name);
            assert_eq!((38..60).contains(&low), captures, "{}: {low}", device.name);
        }
    }
}

/// Section 13.1.2: ADC1D and ADC0D disable the digital inputs of AIN1 and AIN0,
/// which "will read as zero". On the ATtiny4 and 9 DIDR0 has these bits alone:
/// the table there has ADC3D and ADC2D as writable, but the text describes bits
/// 1:0, and the ATDF has no others.
#[test]
fn didr0_of_the_attiny4_and_9_disables_ain0_and_ain1() {
    for device in [attiny4::device(), attiny9::device()] {
        let mut mcu = idle(started(device).skip_start_up());
        set(&mut mcu, PUEB, 0b111);
        for (didr0, pinb) in [(0, 0b111), (0b01, 0b110), (0b10, 0b101), (0b11, 0b100)] {
            set(&mut mcu, DIDR0, didr0);
            mcu.run(4).unwrap();
            assert_eq!(get(&mut mcu, PINB) & 0b111, pinb, "{}", device.name);
        }
        set(&mut mcu, DIDR0, 0xFF);
        assert_eq!(get(&mut mcu, DIDR0), 0b11);
        // Table 11-5: a pin change interrupt keeps the input on.
        set(&mut mcu, PCMSK, 1);
        set(&mut mcu, PCICR, 1);
        mcu.run(4).unwrap();
        assert_eq!(get(&mut mcu, PINB) & 0b111, 0b101, "{}", device.name);
    }
}
