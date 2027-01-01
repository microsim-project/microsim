//! The VCC level monitor on the ATtiny104, from sections 12.4.2 and 12.6.2 of
//! doc42505D. `attiny10/tests/vlm.rs` has the rest of what it does.

use super::*;
use crate::testing::in_peripheral;

const VLMCSR: u16 = 0x34;

const VLMF: u8 = 1 << 7;
const VLMIE: u8 = 1 << 6;
// VLM2:0, table 12-4.
const VLM1L: u8 = 0b001;
const VLM1H: u8 = 0b010;
const VLM2: u8 = 0b011;
const VLM3: u8 = 0b100;

/// Let `mcu` run on too low a supply.
fn low_supply(mut mcu: Standalone) -> Standalone {
    for kind in [FindingKind::SupplyRange, FindingKind::SpeedGrade, FindingKind::UnknownInput] {
        mcu.sim.allow(kind);
    }
    mcu
}

/// A chip that runs NOPs, with `vlmcsr` in VLMCSR for longer than the monitor
/// takes to settle.
fn monitoring(board: Board, vlmcsr: u8) -> Standalone {
    let mut mcu = low_supply(idle(board));
    set(&mut mcu, VLMCSR, vlmcsr);
    mcu.run(60).unwrap();
    mcu
}

/// Put `mcu` on `volts` for `time`.
fn supply(mcu: &mut Standalone, volts: f64, time: Time) {
    mcu.volts_set(volts);
    let end = mcu.now() + time;
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
}

fn undefined(what: &'static str) -> Fault {
    in_attiny104(in_peripheral("VLM", PeripheralFault::Undefined { what }))
}

/// Table 12-4: triggering at VLM2 and VLM3 sets VLMF. Section 12.6.2: it is
/// cleared "when voltage at VCC rises above the selected trigger level".
#[test]
fn vlmf_is_set_while_vcc_is_below_vlm2_or_vlm3() {
    for (level, volts) in [(VLM2, 2.5), (VLM3, 3.7)] {
        let mut mcu = monitoring(board().params(Param::Typical), level);
        assert_eq!(get(&mut mcu, VLMCSR), level);
        for (supplied, flag) in [(volts + 0.05, 0), (volts - 0.05, VLMF), (volts + 0.05, 0)] {
            supply(&mut mcu, supplied, US * 10);
            assert_eq!(get(&mut mcu, VLMCSR), flag | level, "{supplied} V");
        }
    }
}

/// Section 12.4.2: "detection takes some time and it is therefore recommended
/// to leave the circuitry on long enough for signals to settle". Table 22-6: 5
/// µs for VLM2 and VLM3.
#[test]
fn a_read_of_vlmf_within_5_us_is_a_finding() {
    for (cycles, found) in [(3, true), (6, false)] {
        let mut mcu = idle(board());
        mcu.sim.allow(FindingKind::SetupTime);
        set(&mut mcu, VLMCSR, VLM2);
        mcu.run(cycles).unwrap();
        get(&mut mcu, VLMCSR);
        let kinds: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.kind).collect();
        assert_eq!(kinds, Vec::from_iter(found.then_some(FindingKind::SetupTime)), "{cycles}");
    }
}

/// Table 13-1: the interrupt takes vector 11. Table 11-1: it wakes the chip
/// from idle and ADC noise reduction mode, and not from standby and power-down.
#[test]
fn the_monitors_interrupt_wakes_the_chip_as_in_table_11_1() {
    for (mode, wakes) in
        [(0, true), (ADC_NOISE_REDUCTION, true), (STANDBY, false), (POWER_DOWN, false)]
    {
        let mut mcu = low_supply(interrupted(board().params(Param::Typical), |a| {
            store(a, VLMCSR, VLMIE | VLM3);
            store(a, SMCR, SE | mode);
            nops(a, 10);
            a.sei().sleep().halt();
        }));
        supply(&mut mcu, 5.0, US * 100);
        assert!(mcu.cpu.sleeping);
        mcu.volts_set(3.0);
        if wakes {
            step_to(&mut mcu, 10);
        } else {
            supply(&mut mcu, 3.0, US * 100);
            assert!(mcu.cpu.sleeping, "{mode:#x}");
        }
    }
}

/// Section 12.4.2 has VLMF cleared "by writing it to zero", and section 12.6.2
/// has the bit read-only, and cleared by the level and VCC alone.
#[test]
fn a_zero_written_to_a_set_vlmf_faults() {
    let mut mcu = monitoring(board().params(Param::Typical), VLM3);
    supply(&mut mcu, 3.0, US * 10);
    set(&mut mcu, VLMCSR, VLMF | VLM3);
    let what = "a zero written to VLMF with VCC still below the level";
    assert_eq!(write(&mut mcu, VLMCSR, VLM3), Err(undefined(what)));
}

/// Table 12-4: triggering at VLM1L and VLM1H "generates a regular Power-On
/// Reset (POR). The VLM flag is not set". Section 12.4.2: "it will keep the
/// device in reset as long as VCC is below the reset level", and then the chip
/// will "initiate the power-up start-up sequence", of 64 ms.
#[test]
fn below_vlm1l_or_vlm1h_the_chip_is_in_power_on_reset() {
    for (level, volts) in [(VLM1L, 1.4), (VLM1H, 1.6)] {
        let mut mcu = low_supply(idle(started().params(Param::Typical)));
        supply(&mut mcu, 5.0, Time::from_ms(70));
        set(&mut mcu, RSTFLR, 0);
        set(&mut mcu, VLMCSR, level);
        supply(&mut mcu, volts + 0.02, US * 60);
        assert!(!mcu.chip.held_in_reset());
        assert_eq!(get(&mut mcu, VLMCSR), level);
        supply(&mut mcu, volts - 0.02, Time::from_ms(100));
        assert!(mcu.chip.held_in_reset(), "{volts} V");
        supply(&mut mcu, volts + 0.02, Time::from_ms(63));
        assert!(mcu.chip.held_in_reset(), "{volts} V");
        supply(&mut mcu, volts + 0.02, Time::from_ms(2));
        assert!(!mcu.chip.held_in_reset(), "{volts} V");
        assert_eq!(get(&mut mcu, RSTFLR), PORF);
        assert_eq!(get(&mut mcu, VLMCSR), 0);
    }
}
