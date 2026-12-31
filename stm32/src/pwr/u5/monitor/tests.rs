//! Tests of the PVD and the monitors of the supplies, on the whole STM32U545.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::SourceId;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::super::tests::{SPIN, chip, pass, read, refusal, write};
use super::super::{IO2VMEN, reg};
use super::*;
use crate::exti::reg as exti;
use crate::stm32u545::{PART, Standalone, device};
use crate::timer::{BIE, BIF, BKE, MOE, SBIF, reg as tim};
use crate::{Config, Param};

const RCC: u32 = 0x4602_0C00;
const EXTI: u32 = 0x4602_2000;
const SYSCFG_CFGR2: u32 = 0x4600_0414;
const PVDL: u32 = 1 << 2;
/// EXTI's lines, table 189.
const PVD_LINE: u32 = 1 << 16;
const VDDUSB_LINE: u32 = 1 << 19;
const VDDA1_LINE: u32 = 1 << 21;
const VDDA2_LINE: u32 = 1 << 22;
/// PVD_PVM, table 186.
const PVD_PVM: u32 = 1;

/// The chip on `volts`, with PWR, SYSCFG, TIM1, TIM8 and TIM15 to TIM17
/// clocked.
fn on(volts: f64, param: Param) -> Standalone {
    let config = Config::new(device()).params(param).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    mcu.volts_set(volts);
    pass(&mut mcu, 1);
    mcu
}

fn clock(mcu: &mut Standalone) {
    for (enr, bits) in
        [(0x94, 1 << 31 | 1 << 2), (0xA8, 1 << 1), (0xA4, 1 << 11 | 1 << 13 | 0b111 << 16)]
    {
        mcu.write(RCC + enr, Size::Word, bits).unwrap();
    }
}

/// The chip with VDD at 3.3 V, and VDDA, pin 13 of the LQFP64, at `volts` from
/// a source of its own.
fn with_vdda(volts: f64) -> (Standalone, SourceId) {
    let mut source = None;
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::wired(config, |sim, rails, chip| {
        let vdda = sim.net_add("VDDA");
        source = Some(sim.source_add(vdda, rails.gnd, volts));
        chip.supply("13", vdda)
    })
    .unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    (mcu, source.unwrap())
}

/// Give the chip `volts`, and return PVDO once PWR has seen them.
fn pvdo(mcu: &mut Standalone, volts: f64) -> bool {
    mcu.volts_set(volts);
    pass(mcu, 2);
    read(mcu, reg::SVMSR) & PVDO != 0
}

/// PWR_SVMCR's PVDE, with PVDLS at `level`.
fn pvd(level: u32) -> u32 {
    PVDE | level << 5
}

/// PWR finding something that hardware does not define.
fn undefined(what: &'static str) -> Fault {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = PeripheralFault::Undefined { what };
    let fault = ComponentFault::Peripheral { peripheral: "PWR".into(), fault };
    Fault::Component { component, fault }
}

fn requests(mcu: &mut Standalone) -> bool {
    pass(mcu, 2);
    let cycle = mcu.cycles();
    mcu.chip.io.interrupts(cycle).iter().any(|line| line == PVD_PVM)
}

/// RM0456 rev 7 section 10.10.16: PVDO is "1: VDD is below the PVD threshold
/// selected by PVDLS[2:0]". DS14216 rev 5 table 35: VPVD0 to VPVD6 on a rising
/// and on a falling edge, typical and at most.
#[test]
fn pvdo_follows_vdd_with_the_thresholds_of_the_datasheet() {
    for (param, thresholds) in [
        (
            Param::Typical,
            [
                [2.13, 2.03],
                [2.29, 2.18],
                [2.44, 2.34],
                [2.59, 2.50],
                [2.72, 2.62],
                [2.88, 2.78],
                [2.96, 2.88],
            ],
        ),
        (
            Param::Maximum,
            [
                [2.23, 2.12],
                [2.39, 2.28],
                [2.55, 2.44],
                [2.7, 2.61],
                [2.83, 2.73],
                [3.0, 2.9],
                [3.08, 3.0],
            ],
        ),
    ] {
        for (level, [rising, falling]) in (0..).zip(thresholds) {
            let mut mcu = on(3.3, param);
            write(&mut mcu, reg::SVMCR, pvd(level)).unwrap();
            assert_eq!(read(&mut mcu, reg::SVMCR), pvd(level));
            for (volts, expected) in [
                (3.3, false),
                (falling + 0.005, false),
                (falling - 0.005, true),
                (rising - 0.005, true),
                (rising + 0.005, false),
                (falling + 0.005, false),
            ] {
                assert_eq!(pvdo(&mut mcu, volts), expected, "level {level}, {volts} V");
            }
        }
    }
}

/// The PVD "is enabled by setting PVDE bit" (RM0456 rev 7 section 10.6.2), and
/// a reset clears it (section 10.10.5).
#[test]
fn pvdo_is_clear_while_the_pvd_is_off() {
    let mut mcu = on(2.0, Param::Typical);
    write(&mut mcu, reg::SVMCR, 5 << 5).unwrap();
    assert_eq!(read(&mut mcu, reg::SVMSR) & PVDO, 0);
    write(&mut mcu, reg::SVMCR, pvd(5)).unwrap();
    assert_eq!(read(&mut mcu, reg::SVMSR) & PVDO, PVDO);
    write(&mut mcu, reg::SVMCR, 5 << 5).unwrap();
    assert_eq!(read(&mut mcu, reg::SVMSR) & PVDO, 0);

    write(&mut mcu, reg::SVMCR, pvd(5)).unwrap();
    mcu.reset(Reset::Software).unwrap();
    clock(&mut mcu);
    assert_eq!(read(&mut mcu, reg::SVMCR), 0);
    assert_eq!(read(&mut mcu, reg::SVMSR) & PVDO, 0);
}

/// Another level compares at once, from where VDD was.
#[test]
fn pvdls_changes_while_the_pvd_is_on() {
    let mut mcu = on(2.5, Param::Typical);
    for (level, expected) in [(0, 0), (6, PVDO), (3, PVDO), (2, 0), (3, 0)] {
        write(&mut mcu, reg::SVMCR, pvd(level)).unwrap();
        // 2.5 V is VPVD3 falling, and 2.59 V is VPVD3 rising.
        mcu.volts_set(2.51);
        pass(&mut mcu, 2);
        assert_eq!(read(&mut mcu, reg::SVMSR) & PVDO, expected, "level {level}");
    }
}

#[test]
fn a_monitor_switched_on_between_its_thresholds_is_undefined() {
    for (enable, volts, what) in [
        (pvd(3), 2.55, "the PVD switched on with VDD between its two thresholds"),
        (AVM1EN, 1.66, "monitor 1 of VDDA switched on with VDDA between its two thresholds"),
        (AVM2EN, 1.84, "monitor 2 of VDDA switched on with VDDA between its two thresholds"),
    ] {
        let mut mcu =
            if enable & PVDE != 0 { on(volts, Param::Typical) } else { with_vdda(volts).0 };
        assert_eq!(write(&mut mcu, reg::SVMCR, enable), Err(undefined(what)));
    }
}

/// RM0456 rev 7 section 10.10.5: PVDLS at 111 selects the "External input
/// analog voltage PVD_IN (compared internally to VREFINT)". DS14216 rev 5 table
/// 26 has it on PB7, and table 37 has VREFINT at 1.215 V.
#[test]
fn pvdls_7_compares_pvd_in_with_vrefint() {
    let mut mcu = on(3.3, Param::Typical);
    mcu.write(RCC + 0x8C, Size::Word, 1 << 30 | 0b11).unwrap();
    let pb7 = mcu.pad("PB7").unwrap();
    let gnd = mcu.rails.gnd;
    let source = mcu.sim.source_add(pb7, gnd, 1.5);
    pass(&mut mcu, 1);
    write(&mut mcu, reg::SVMCR, pvd(7)).unwrap();
    for (volts, expected) in [(1.5, 0), (1.22, 0), (1.21, PVDO), (1.22, 0)] {
        mcu.sim.source_set(source, volts);
        pass(&mut mcu, 2);
        assert_eq!(read(&mut mcu, reg::SVMSR) & PVDO, expected, "{volts} V");
    }
    // GPIOB_MODER: PB7 an input.
    write(&mut mcu, reg::SVMCR, 0).unwrap();
    mcu.write(0x4202_0400, Size::Word, 0xFFFF_3EBF).unwrap();
    let what = "the PVD on PVD_IN, whose pin PB7 is not in analog mode";
    assert_eq!(write(&mut mcu, reg::SVMCR, pvd(7)), Err(undefined(what)));
}

/// RM0456 rev 7 section 10.10.16: VDDA1RDY and VDDA2RDY say whether VDDA is
/// "equal or above the threshold". DS14216 rev 5 table 35: VAVM1 is 1.68 V
/// rising and 1.65 V falling, and VAVM2 1.86 V and 1.82 V.
#[test]
fn the_monitors_of_vdda_follow_their_thresholds() {
    for (enable, rising, falling) in [(AVM1EN, 1.68, 1.65), (AVM2EN, 1.86, 1.82)] {
        let (mut mcu, source) = with_vdda(3.3);
        write(&mut mcu, reg::SVMCR, enable).unwrap();
        for (volts, flag) in [
            (falling + 0.005, enable),
            (falling - 0.005, 0),
            (rising - 0.005, 0),
            (rising + 0.005, enable),
        ] {
            mcu.sim.source_set(source, volts);
            pass(&mut mcu, 2);
            let status = read(&mut mcu, reg::SVMSR) & (UVMEN | IO2VMEN | AVM1EN | AVM2EN);
            assert_eq!(status, flag, "{volts} V");
        }
    }
}

/// RM0456 rev 7 table 110: PVDO, VDDUSBRDY, VDDA1RDY and VDDA2RDY are on EXTI's
/// lines 16, 19, 21 and 22, which request PVD_PVM. Section 10.6.2: with rising
/// edge sensitivity "the interrupt is generated when VDD drops below the PVD
/// threshold".
#[test]
fn the_edges_of_the_outputs_request_pvd_pvm() {
    // Each time, whether the edge for the pending register comes as the supply
    // falls.
    for (enable, line, as_it_falls, between) in [
        (pvd(4), PVD_LINE, exti::RPR1, 2.67),
        (AVM1EN, VDDA1_LINE, exti::FPR1, 1.665),
        (AVM2EN, VDDA2_LINE, exti::FPR1, 1.84),
    ] {
        for falls in [true, false] {
            let is_pvd = line == PVD_LINE;
            let (mut mcu, source) = if is_pvd {
                (on(3.3, Param::Typical), None)
            } else {
                let (mcu, source) = with_vdda(3.3);
                (mcu, Some(source))
            };
            let supply = |mcu: &mut Standalone, volts: f64| match source {
                Some(source) => mcu.sim.source_set(source, volts),
                None => mcu.volts_set(volts),
            };
            let [low, high] = if is_pvd { [2.0, 3.3] } else { [1.6, 3.3] };
            supply(&mut mcu, if falls { high } else { low });
            pass(&mut mcu, 2);
            write(&mut mcu, reg::SVMCR, enable).unwrap();
            pass(&mut mcu, 2);
            let rises = falls == (as_it_falls == exti::RPR1);
            let (trigger, pending) =
                if rises { (exti::RTSR1, exti::RPR1) } else { (exti::FTSR1, exti::FPR1) };
            mcu.write(EXTI + trigger, Size::Word, line).unwrap();
            mcu.write(EXTI + exti::IMR1, Size::Word, line).unwrap();
            assert!(!requests(&mut mcu));
            // Between the two thresholds, nothing changes yet.
            supply(&mut mcu, between);
            assert!(!requests(&mut mcu));
            supply(&mut mcu, if falls { low } else { high });
            assert!(requests(&mut mcu), "line {line:#x}, falls: {falls}");
            assert_eq!(mcu.read(EXTI + pending, Size::Word), Ok(line));
            mcu.write(EXTI + pending, Size::Word, line).unwrap();
            assert!(!requests(&mut mcu));
        }
    }
}

/// VDDUSB is on VDD's net, below whose brown-out reset VUVM is, so that only
/// switching the monitor on and off changes VDDUSBRDY.
#[test]
fn the_monitor_of_vddusb_is_on_line_19() {
    let mut mcu = on(3.3, Param::Typical);
    mcu.write(EXTI + exti::RTSR1, Size::Word, VDDUSB_LINE).unwrap();
    mcu.write(EXTI + exti::IMR1, Size::Word, VDDUSB_LINE).unwrap();
    assert!(!requests(&mut mcu));
    write(&mut mcu, reg::SVMCR, UVMEN).unwrap();
    assert!(requests(&mut mcu));
    assert_eq!(mcu.read(EXTI + exti::RPR1, Size::Word), Ok(VDDUSB_LINE));
}

/// RM0456 rev 7 section 15.3.6: PVDL enables and locks "the PVD connection to
/// the TIM1/8/15/16/17 break input", and PVDE and PVDLS "are read only". Tables
/// 543 and 582: it is a system break, which sets SBIF in TIM1 and TIM8.
#[test]
fn pvdl_makes_the_pvd_a_break_of_the_timers_and_locks_it() {
    for (timer, flag) in [
        (0x4001_2C00, SBIF),
        (0x4001_3400, SBIF),
        (0x4001_4000, 0),
        (0x4001_4400, 0),
        (0x4001_4800, 0),
    ] {
        for lock in [0, PVDL] {
            let mut mcu = on(3.3, Param::Typical);
            mcu.write(timer + tim::AF1, Size::Word, 0).unwrap();
            mcu.write(timer + tim::BDTR, Size::Word, BKE | MOE).unwrap();
            write(&mut mcu, reg::SVMCR, pvd(4)).unwrap();
            mcu.write(SYSCFG_CFGR2, Size::Word, lock).unwrap();
            assert!(!pvdo(&mut mcu, 3.0));
            let state = |mcu: &mut Standalone| {
                let [sr, bdtr] =
                    [tim::SR, tim::BDTR].map(|reg| mcu.read(timer + reg, Size::Word).unwrap());
                (sr & (SBIF | BIF), bdtr & MOE)
            };
            assert_eq!(state(&mut mcu), (0, MOE), "{timer:#x}");
            assert!(pvdo(&mut mcu, 2.0));
            let expected = if lock == 0 { (0, MOE) } else { (flag | BIF, 0) };
            assert_eq!(state(&mut mcu), expected, "{timer:#x}, PVDL {lock}");

            write(&mut mcu, reg::SVMCR, UVMEN).unwrap();
            let svmcr = if lock == 0 { UVMEN } else { UVMEN | pvd(4) };
            assert_eq!(read(&mut mcu, reg::SVMCR), svmcr);
        }
    }
}

/// PVDL set while VDD is low is a break at once, and a system reset clears it.
#[test]
fn pvdl_is_a_break_while_pvdo_is_set() {
    const TIM1: u32 = 0x4001_2C00;
    let mut mcu = on(2.0, Param::Typical);
    mcu.write(TIM1 + tim::AF1, Size::Word, 0).unwrap();
    mcu.write(TIM1 + tim::BDTR, Size::Word, BKE | MOE).unwrap();
    write(&mut mcu, reg::SVMCR, pvd(4)).unwrap();
    pass(&mut mcu, 2);
    let moe = |mcu: &mut Standalone| mcu.read(TIM1 + tim::BDTR, Size::Word).unwrap() & MOE;
    assert_eq!(moe(&mut mcu), MOE);
    mcu.write(SYSCFG_CFGR2, Size::Word, PVDL).unwrap();
    pass(&mut mcu, 2);
    assert_eq!(moe(&mut mcu), 0);

    // RCC_APB2RSTR's TIM1RST (section 11.8.27). The break is still there.
    for reset in [1 << 11, 0] {
        mcu.write(RCC + 0x7C, Size::Word, reset).unwrap();
    }
    mcu.write(TIM1 + tim::DIER, Size::Word, BIE).unwrap();
    pass(&mut mcu, 2);
    assert_eq!(mcu.read(TIM1 + tim::SR, Size::Word), Ok(SBIF));

    mcu.reset(Reset::Software).unwrap();
    clock(&mut mcu);
    assert_eq!(mcu.read(SYSCFG_CFGR2, Size::Word), Ok(0));
    write(&mut mcu, reg::SVMCR, pvd(4)).unwrap();
    assert_eq!(read(&mut mcu, reg::SVMCR), pvd(4), "no longer locked");
    mcu.write(TIM1 + tim::AF1, Size::Word, 0).unwrap();
    mcu.write(TIM1 + tim::BDTR, Size::Word, BKE | MOE).unwrap();
    pass(&mut mcu, 2);
    assert_eq!(moe(&mut mcu), MOE);
    assert_eq!(mcu.read(TIM1 + tim::SR, Size::Word), Ok(0));
}

#[test]
fn a_monitor_of_a_supply_without_a_voltage_is_refused() {
    let mut mcu = chip();
    let pb7 = mcu.pad("PB7").unwrap();
    mcu.volts_set(3.3);
    mcu.write(RCC + 0x8C, Size::Word, 1 << 30 | 0b11).unwrap();
    pass(&mut mcu, 1);
    assert_eq!(mcu.nets().level(pb7), Level::Floating);
    let what = "the PVD with no voltage known for what it compares";
    assert_eq!(write(&mut mcu, reg::SVMCR, pvd(7)), refusal("PWR", what));
}
