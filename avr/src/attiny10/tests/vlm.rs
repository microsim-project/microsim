//! The VCC level monitor, from sections 9.2.2 and 9.4.2 of DS40002060A. The
//! levels are the typical ones of table 17-6.

use microsim_core::PeripheralFault;

use super::*;
use crate::testing::in_peripheral;

const VLMCSR: u16 = 0x34;

const VLMF: u8 = 1 << 7;
const VLMIE: u8 = 1 << 6;
// VLM2:0, table 9-4.
const VLM1L: u8 = 0b001;
const VLM1H: u8 = 0b010;
const VLM2: u8 = 0b011;
const VLM3: u8 = 0b100;

fn typical() -> Board {
    started(device()).params(Param::Typical)
}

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
    in_attiny10(in_peripheral("VLM", PeripheralFault::Undefined { what }))
}

/// Table 9-4: triggering at VLM2 and VLM3 sets VLMF. Section 9.4.2: it is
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

/// Section 9.4.2: VLMF is cleared "when the trigger level selection is set to
/// 'Disabled'", and section 9.2.2 "by changing the trigger level".
#[test]
fn another_level_clears_vlmf() {
    for level in [0, VLM2] {
        let mut mcu = monitoring(board().params(Param::Typical), VLM3);
        supply(&mut mcu, 3.0, US * 10);
        assert_eq!(get(&mut mcu, VLMCSR), VLMF | VLM3);
        set(&mut mcu, VLMCSR, level);
        mcu.run(20).unwrap();
        assert_eq!(get(&mut mcu, VLMCSR), level);
    }
}

/// Section 9.4.2: bits 5:3 are reserved. Table 9-4: VLM2:0 of 101, 110 and 111
/// are "Not allowed".
#[test]
fn vlmcsr_has_vlmie_and_five_levels() {
    let mut mcu = idle(board());
    for level in 0..=VLM3 {
        set(&mut mcu, VLMCSR, 0b0111_1000 | level);
        mcu.run(60).unwrap();
        assert_eq!(get(&mut mcu, VLMCSR), VLMIE | level);
    }
    for level in 0b101..=0b111 {
        let what = "a trigger level of the VCC level monitor that is not allowed (VLM2:0)";
        assert_eq!(write(&mut mcu, VLMCSR, level), Err(undefined(what)));
    }
}

/// Section 9.2.2: "detection takes some time and it is therefore recommended to
/// leave the circuitry on long enough for signals to settle". Table 17-6: 5 µs
/// for VLM2 and VLM3.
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

/// Table 10-1: the interrupt takes vector 10. Table 8-1: it wakes the chip from
/// idle and ADC noise reduction mode, and not from standby and power-down.
#[test]
fn the_monitors_interrupt_wakes_the_chip_as_in_table_8_1() {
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
            step_to(&mut mcu, 9);
        } else {
            supply(&mut mcu, 3.0, US * 100);
            assert!(mcu.cpu.sleeping, "{mode:#x}");
        }
    }
}

/// "A VLM interrupt is generated every time the VLMF flag is set" (section
/// 9.4.2). Whether one that stays set requests it again is not said, and a
/// handler that clears VLMIE does not ask.
#[test]
fn a_second_interrupt_for_one_vlmf_faults() {
    let what = "a second interrupt of the VCC level monitor for a VLMF that stays set";
    for (disables, expected) in [(false, Some(undefined(what))), (true, None)] {
        let mut mcu = low_supply(reduced_build_for(board().params(Param::Typical), |a| {
            a.rjmp(HANDLER);
            while a.here() < 9 {
                a.nop();
            }
            a.subi(20, 0xFF);
            if disables {
                a.ldi(17, VLMF | VLM3).out(VLMCSR, 17);
            }
            a.reti();
            while a.here() < HANDLER {
                a.nop();
            }
            store(a, VLMCSR, VLMIE | VLM3);
            a.sei();
            forever(a);
        }));
        mcu.run(50).unwrap();
        mcu.volts_set(3.0);
        assert_eq!(mcu.run(100).err(), expected);
        assert_eq!(mcu.cpu.r[20], 1);
    }
}

/// Section 9.2.2 has VLMF cleared "by writing it to zero", and section 9.4.2
/// has the bit read-only, and cleared by the level and VCC alone.
#[test]
fn a_zero_written_to_a_set_vlmf_faults() {
    let mut mcu = monitoring(board().params(Param::Typical), VLM3);
    supply(&mut mcu, 3.0, US * 10);
    set(&mut mcu, VLMCSR, VLMF | VLM3);
    let what = "a zero written to VLMF with VCC still below the level";
    assert_eq!(write(&mut mcu, VLMCSR, VLM3), Err(undefined(what)));
}

/// Table 9-4: triggering at VLM1L and VLM1H "generates a regular Power-On Reset
/// (POR). The VLM flag is not set". Section 9.2.2: "it will keep the device in
/// reset as long as VCC is below the reset level", and then the chip will
/// "initiate the power-up start-up sequence", of 64 ms.
#[test]
fn below_vlm1l_or_vlm1h_the_chip_is_in_power_on_reset() {
    for (level, volts) in [(VLM1L, 1.4), (VLM1H, 1.6)] {
        let mut mcu = low_supply(idle(typical()));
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

/// Table 17-6: the comparison takes 50 µs to settle for VLM1L and VLM1H.
#[test]
fn a_level_resets_the_chip_from_50_us_after_it_is_selected() {
    let mut mcu = low_supply(idle(board().params(Param::Typical)));
    supply(&mut mcu, 1.5, US * 10);
    set(&mut mcu, RSTFLR, 0);
    set(&mut mcu, VLMCSR, VLM1H);
    supply(&mut mcu, 1.5, US * 45);
    assert!(!mcu.chip.held_in_reset());
    supply(&mut mcu, 1.5, US * 10);
    assert!(mcu.chip.held_in_reset());
}

/// Section 9.2.1: below VPOT the chip is in the power-on reset proper, which it
/// leaves at 1.4 V (table 17-5), and no more waits for the monitor's 1.6 V.
#[test]
fn a_drop_below_vpot_takes_over_from_the_monitor() {
    let mut mcu = low_supply(idle(typical()));
    supply(&mut mcu, 5.0, Time::from_ms(70));
    set(&mut mcu, VLMCSR, VLM1H);
    supply(&mut mcu, 5.0, US * 60);
    supply(&mut mcu, 1.5, Time::from_ms(70));
    assert!(mcu.chip.held_in_reset());
    supply(&mut mcu, 1.0, Time::from_ms(1));
    supply(&mut mcu, 1.5, Time::from_ms(70));
    assert!(!mcu.chip.held_in_reset());
}

/// Section 9.2.2: without the monitor "the Power-On Reset (POR) does not
/// activate before supply voltage has dropped" to VPOT.
#[test]
fn without_a_level_the_chip_runs_down_to_vpot() {
    let mut mcu = low_supply(idle(board().params(Param::Typical)));
    supply(&mut mcu, 5.0, US * 10);
    supply(&mut mcu, 1.35, Time::from_ms(1));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(get(&mut mcu, VLMCSR), 0);
}
