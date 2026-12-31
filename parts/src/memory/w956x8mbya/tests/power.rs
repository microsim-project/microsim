//! Power-up, RESET#, Hybrid Sleep and Deep Power Down.

use super::*;

const HYBRID_SLEEP: u16 = CR1_RESET | 1 << 5;
const DEEP_POWER_DOWN: u16 = CR0_RESET & !(1 << 15);

fn quiet() -> Timing {
    Timing { refresh: Refresh::Never, ..Timing::STANDARD }
}

/// Table 15: tVCS, 150 µs from power-up to the first access.
#[test]
fn a_transaction_too_early_after_power_up_is_a_finding() {
    let power_up = (FindingKind::SetupTime, "a transaction after power-up (tVCS)");
    for (wait, found) in [(ns(149_999), vec![power_up]), (ns(150_000), vec![])] {
        let mut rig = Rig::cold(quiet()).lenient();
        rig.wait(wait);
        rig.register_read(14, ID0);
        assert_eq!(rig.findings(), found);
    }
}

/// Section 11.3.4: "If RESET# is Low during power up, the device delays start
/// of the tVCS period until RESET# is High."
#[test]
fn reset_during_power_up_starts_the_wait_again() {
    for (wait, found) in [(ns(149_999), 1), (ns(150_000), 0)] {
        let mut rig = Rig::cold(quiet()).lenient();
        rig.wait(Time::from_us(100));
        rig.reset_pulse(Time::from_us(1));
        rig.wait(wait);
        rig.register_read(14, ID0);
        assert_eq!(rig.findings().len(), found);
    }
}

/// Section 11.3.6: the registers return to their defaults, and the "array data
/// is considered as invalid". Table 17: tRH, 200 ns to the next CS# low.
#[test]
fn reset_restores_the_registers_and_loses_the_memory() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2]);
    rig.register_write(CR0, VARIABLE);
    rig.reset_pulse(ns(200));
    rig.wait(ns(200));
    assert_eq!(rig.register_read(14, CR0), CR0_RESET);
    assert_eq!(rig.memory(8, 2), [None, None]);
    assert_eq!(rig.findings(), []);
}

/// Table 17: tRP and tRH.
#[test]
fn a_short_reset_is_a_finding() {
    let pulse = (FindingKind::PulseDuration, "RESET# low (tRP)");
    let after = (FindingKind::SetupTime, "a transaction after RESET# (tRH)");
    for (low, high, found) in [(199, 200, pulse), (200, 199, after)] {
        let mut rig = Rig::new().lenient();
        rig.reset_pulse(ns(low));
        rig.wait(ns(high));
        rig.register_read(14, ID0);
        assert_eq!(rig.findings(), [found]);
    }
}

/// Section 11.3.6: "While RESET# is Low (during tRP), and during tRPH, bus
/// transactions are not allowed."
#[test]
fn reset_during_a_transaction_is_undefined() {
    for ck in [Drive::Low, Drive::High] {
        let mut rig = Rig::new();
        rig.sim.drive(rig.cs, Drive::Low);
        rig.drive(Driven { byte: Some(0xA0), mask: None });
        rig.wait(ns(20));
        rig.sim.drive(rig.ck, ck);
        rig.wait(ns(5));
        rig.sim.drive(rig.reset, Drive::Low);
        let what = "RESET# of a HyperRAM low while CS# is";
        assert_eq!(rig.step(ns(200)), Err(ComponentFault::Undefined { what }));
    }
}

/// Table 17: after the power-up, tRH is all that a reset takes, also when it
/// comes soon after Hybrid Sleep.
#[test]
fn a_reset_after_hybrid_sleep_is_not_one_of_the_power_up() {
    let mut rig = Rig::new();
    rig.register_write(CR1, HYBRID_SLEEP);
    rig.select_pulse(ns(60));
    rig.wait(Time::from_us(10));
    rig.reset_pulse(ns(200));
    rig.wait(ns(200));
    assert_eq!(rig.register_read(14, CR1), CR1_RESET);
    assert_eq!(rig.findings(), []);
}

/// Section 10.2.3: Hybrid Sleep keeps the memory and the registers. "Bringing
/// CS# Low will cause the device to exit HS state and set CR1\[5\] to 0", and
/// Standby comes after tEXTHS, table 25.
#[test]
fn hybrid_sleep_keeps_the_memory_and_the_registers() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2]);
    rig.register_write(CR0, VARIABLE);
    rig.register_write(CR1, HYBRID_SLEEP);
    rig.wait(Time::from_us(10));
    rig.select_pulse(ns(60));
    assert_eq!(rig.level_at(rig.pins.rwds, rig.sim.now()), Level::Floating);
    rig.wait(Time::from_us(100));
    assert_eq!(rig.register_read(7, CR1), CR1_RESET);
    assert_eq!(rig.register_read(7, CR0), VARIABLE);
    assert_eq!(rig.read_after(7, Kind::Read, 8, 2), known(&[1, 2]));
    assert_eq!(rig.findings(), []);
}

/// Section 10.2.4: the memory and the registers are lost in Deep Power Down,
/// and "the device is in the same state as following POR". Table 26: tEXTDPD.
#[test]
fn deep_power_down_loses_the_memory_and_the_registers() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2]);
    rig.register_write(CR0, DEEP_POWER_DOWN & !(1 << 3));
    rig.wait(Time::from_us(10));
    rig.select_pulse(ns(200));
    rig.wait(Time::from_us(150));
    assert_eq!(rig.register_read(14, CR0), CR0_RESET);
    assert_eq!(rig.memory(8, 2), [None, None]);
    assert_eq!(rig.findings(), []);
}

/// Sections 10.2.3 and 10.2.4: a hardware reset ends both too.
#[test]
fn reset_ends_the_power_down_modes() {
    for (register, value) in [(CR1, HYBRID_SLEEP), (CR0, DEEP_POWER_DOWN)] {
        let mut rig = Rig::new();
        rig.register_write(register, value);
        rig.reset_pulse(ns(200));
        rig.wait(ns(200));
        assert_eq!(rig.register_read(14, CR1), CR1_RESET);
        assert_eq!(rig.findings(), []);
    }
}

/// Tables 25 and 26: how long CS# is low to wake the chip, and how long it
/// takes after that.
#[test]
fn a_wake_up_that_is_too_short_is_a_finding() {
    let hybrid = "CS# low to exit Hybrid Sleep (tCSHS)";
    let deep = "CS# low to exit Deep Power Down (tCSDPD)";
    let (after_hybrid, after_deep) = (
        "a transaction after Hybrid Sleep (tEXTHS)",
        "a transaction after Deep Power Down (tEXTDPD)",
    );
    for (value, low, wait, found) in [
        (HYBRID_SLEEP, 60, 100_000, None),
        (HYBRID_SLEEP, 59, 100_000, Some(hybrid)),
        (HYBRID_SLEEP, 3_000, 100_000, None),
        (HYBRID_SLEEP, 3_001, 100_000, Some(hybrid)),
        (HYBRID_SLEEP, 60, 99_999, Some(after_hybrid)),
        (DEEP_POWER_DOWN, 200, 150_000, None),
        (DEEP_POWER_DOWN, 199, 150_000, Some(deep)),
        (DEEP_POWER_DOWN, 3_001, 150_000, Some(deep)),
        (DEEP_POWER_DOWN, 200, 149_999, Some(after_deep)),
    ] {
        let mut rig = Rig::new().lenient();
        let register = if value == HYBRID_SLEEP { CR1 } else { CR0 };
        rig.register_write(register, value);
        rig.select_pulse(ns(low));
        rig.wait(ns(wait));
        assert_eq!(rig.register_read(14, ID0), 0x0C86);
        let found: Vec<_> = found.into_iter().collect();
        let findings: Vec<_> = rig.findings().into_iter().map(|(_, by)| by).collect();
        assert_eq!(findings, found, "{value:#x} {low} {wait}");
    }
}

/// Section 10.2.4: "Only CS# and RESET# signals are monitored during DPD mode."
#[test]
fn a_transaction_in_deep_power_down_only_wakes_the_chip() {
    let mut rig = Rig::new();
    rig.register_write(CR0, DEEP_POWER_DOWN);
    rig.write(Kind::Write, 8, &counted(1, 10));
    assert_eq!(rig.memory(8, 2), [None, None]);
    rig.wait(Time::from_us(150));
    assert_eq!(rig.register_read(14, CR0), CR0_RESET);
    assert_eq!(rig.findings(), []);
}

/// The supply comes back: the chip powers up as at first.
#[test]
fn a_power_cycle_loses_the_memory() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2]);
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_ms(1));
    rig.sim.source_set(rig.supply, 3.0);
    rig.wait(Time::from_us(151));
    assert_eq!(rig.memory(8, 2), [None, None]);
    assert_eq!(rig.register_read(14, CR0), CR0_RESET);
}
