//! The PPI, tried between EGUs. 4413_417 v1.11 section 6.16.

use microsim_core::peripheral::Reset;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, idle};

const PPI: u32 = 0x4001_F000;
const CHEN: u32 = PPI + 0x500;
const CHENSET: u32 = PPI + 0x504;
const CHENCLR: u32 = PPI + 0x508;

const fn eep(channel: u32) -> u32 {
    PPI + 0x510 + 8 * channel
}

const fn tep(channel: u32) -> u32 {
    PPI + 0x514 + 8 * channel
}

const fn fork(channel: u32) -> u32 {
    PPI + 0x910 + 4 * channel
}

const fn group(group: u32) -> u32 {
    PPI + 0x800 + 4 * group
}

const fn group_enable(group: u32) -> u32 {
    PPI + 8 * group
}

const fn group_disable(group: u32) -> u32 {
    PPI + 4 + 8 * group
}

/// TASKS_TRIGGER[n] and EVENTS_TRIGGERED[n] of EGU `egu`.
const fn trigger(egu: u32, n: u32) -> u32 {
    0x4001_4000 + 0x1000 * egu + 4 * n
}

const fn triggered(egu: u32, n: u32) -> u32 {
    trigger(egu, n) + 0x100
}

/// Have channel `channel` trigger `task` on the event `event`.
fn connect(mcu: &mut Standalone, channel: u32, event: u32, task: u32) {
    mcu.set(eep(channel), event);
    mcu.set(tep(channel), task);
    mcu.set(CHENSET, 1 << channel);
}

/// Run until `cycle`.
fn until(mcu: &mut Standalone, cycle: u64) {
    mcu.advance_to(mcu.time_of_cycle(cycle)).unwrap();
    assert_eq!(mcu.cycles(), cycle);
}

/// "The PPI provides a mechanism to automatically trigger a task in one
/// peripheral as a result of an event occurring in another peripheral."
#[test]
fn a_channel_triggers_its_task_on_its_event() {
    for channel in [0, 7, 19] {
        let mut mcu = idle();
        connect(&mut mcu, channel, triggered(0, 1), trigger(3, 2));
        mcu.set(trigger(0, 0), 1);
        mcu.run(8).unwrap();
        assert_eq!(mcu.get(triggered(3, 2)), 0);
        mcu.set(trigger(0, 1), 1);
        mcu.run(8).unwrap();
        assert_eq!(mcu.get(triggered(3, 2)), 1);
    }
}

/// "events that are synchronous to the 16 MHz clock will be delayed by one
/// clock period, while other asynchronous events will be delayed by up to one
/// 16 MHz clock period." A period is 4 cycles of the core's clock.
#[test]
fn a_task_follows_at_the_next_edge_of_the_16_mhz_clock() {
    for (event, task) in [(1000, 1004), (1001, 1004), (1002, 1004), (1003, 1004), (1004, 1008)] {
        let mut mcu = idle();
        connect(&mut mcu, 0, triggered(0, 0), trigger(1, 0));
        until(&mut mcu, event);
        mcu.set(trigger(0, 0), 1);
        until(&mut mcu, task - 1);
        assert_eq!(mcu.get(triggered(1, 0)), 0, "{event}");
        until(&mut mcu, task);
        assert_eq!(mcu.get(triggered(1, 0)), 1, "{event}");
    }
}

/// A task that generates an event passes it on, here back to where it started,
/// so that the EGUs trigger each other for ever.
#[test]
fn channels_can_go_round_in_a_circle() {
    let mut mcu = idle();
    connect(&mut mcu, 0, triggered(0, 0), trigger(1, 0));
    connect(&mut mcu, 1, triggered(1, 0), trigger(0, 0));
    until(&mut mcu, 1000);
    mcu.set(trigger(0, 0), 1);
    for cycle in [1004, 1012, 1020] {
        mcu.set(triggered(1, 0), 0);
        until(&mut mcu, cycle - 1);
        assert_eq!(mcu.get(triggered(1, 0)), 0);
        until(&mut mcu, cycle);
        assert_eq!(mcu.get(triggered(1, 0)), 1);
    }
}

/// "Each TEP implements a fork mechanism that enables a second task to be
/// triggered at the same time".
#[test]
fn a_fork_triggers_a_second_task() {
    let mut mcu = idle();
    connect(&mut mcu, 4, triggered(0, 0), trigger(1, 0));
    mcu.set(fork(4), trigger(2, 5));
    until(&mut mcu, 1001);
    mcu.set(trigger(0, 0), 1);
    until(&mut mcu, 1004);
    assert_eq!([mcu.get(triggered(1, 0)), mcu.get(triggered(2, 5))], [1, 1]);
}

/// "One event can trigger multiple tasks by using multiple channels and one
/// task can be triggered by multiple events in the same way."
#[test]
fn channels_can_share_an_event_or_a_task() {
    let mut mcu = idle();
    connect(&mut mcu, 0, triggered(0, 0), trigger(1, 0));
    connect(&mut mcu, 1, triggered(0, 0), trigger(1, 1));
    connect(&mut mcu, 2, triggered(0, 1), trigger(1, 1));
    mcu.set(trigger(0, 0), 1);
    mcu.run(8).unwrap();
    assert_eq!([mcu.get(triggered(1, 0)), mcu.get(triggered(1, 1))], [1, 1]);
    mcu.set(triggered(1, 1), 0);
    mcu.set(trigger(0, 1), 1);
    mcu.run(8).unwrap();
    assert_eq!(mcu.get(triggered(1, 1)), 1);
}

/// Section 6.16.2.7 to 6.16.2.9.
#[test]
fn channels_are_enabled_and_disabled_one_by_one() {
    let mut mcu = idle();
    mcu.set(CHEN, 0x0F0F);
    mcu.set(CHENSET, 0x0010);
    mcu.set(CHENCLR, 0x0001);
    assert_eq!([CHEN, CHENSET, CHENCLR].map(|register| mcu.get(register)), [0x0F1E; 3]);

    connect(&mut mcu, 0, triggered(0, 0), trigger(1, 0));
    mcu.set(CHENCLR, 1);
    mcu.set(trigger(0, 0), 1);
    mcu.run(8).unwrap();
    assert_eq!(mcu.get(triggered(1, 0)), 0);
}

/// "Enable or disable PPI channels in PPI channel groups through the groups'
/// ENABLE and DISABLE tasks."
#[test]
fn a_group_enables_and_disables_its_channels() {
    for n in 0..6 {
        let mut mcu = idle();
        mcu.set(CHEN, 0x8001);
        mcu.set(group(n), 0x8030_0006);
        mcu.set(group_enable(n), 1);
        assert_eq!(mcu.get(CHEN), 0x8030_8007);
        mcu.set(group(n), 0x0000_8002);
        mcu.set(group_disable(n), 1);
        assert_eq!(mcu.get(CHEN), 0x8030_0005);
        assert_eq!(mcu.get(group(n)), 0x0000_8002);
    }
}

/// "PPI tasks (for example, CHG[0].EN) can be triggered through the PPI like
/// any other task". A channel that is in the group it disables runs once.
#[test]
fn a_channel_can_disable_itself_through_its_group() {
    let mut mcu = idle();
    connect(&mut mcu, 3, triggered(0, 0), trigger(1, 0));
    mcu.set(fork(3), group_disable(2));
    mcu.set(group(2), 1 << 3);
    mcu.set(trigger(0, 0), 1);
    mcu.run(8).unwrap();
    assert_eq!([mcu.get(triggered(1, 0)), mcu.get(CHEN)], [1, 0]);
    mcu.set(triggered(1, 0), 0);
    mcu.set(trigger(0, 0), 1);
    mcu.run(8).unwrap();
    assert_eq!(mcu.get(triggered(1, 0)), 0);
}

/// "When a channel belongs to two groups m and n, and the tasks CHG[m].EN and
/// CHG[n].DIS occur simultaneously (m and n can be equal or different), the
/// CHG[m].EN on that channel has priority."
#[test]
fn enabling_a_group_has_priority_over_disabling_one() {
    for (enabled, disabled) in [(1, 4), (4, 1), (2, 2)] {
        let mut mcu = idle();
        connect(&mut mcu, 0, triggered(0, 0), group_enable(enabled));
        mcu.set(fork(0), group_disable(disabled));
        mcu.set(group(enabled), 1 << 9);
        mcu.set(group(disabled), 1 << 9);
        mcu.set(trigger(0, 0), 1);
        mcu.run(8).unwrap();
        assert_eq!(mcu.get(CHEN), 1 << 9 | 1, "{enabled} {disabled}");
    }
}

/// Table 29 has the events and tasks of channels 20 to 31. They have no EEP or
/// TEP register, and their FORK "are still programmable".
#[test]
fn the_fixed_channels_have_only_a_fork_to_set() {
    let mut mcu = idle();
    mcu.set(fork(31), trigger(1, 0));
    assert_eq!(mcu.get(fork(31)), trigger(1, 0));
    mcu.set(CHENSET, 0xFFF0_0000);
    assert_eq!(mcu.get(CHEN), 0xFFF0_0000);
    let text = mcu.try_get(eep(20)).unwrap_err().to_string();
    assert!(text.contains("PPI: offset 0x5b0, where it has no register"), "{text}");
}

#[test]
fn a_channel_to_a_task_without_a_model_faults_by_its_name() {
    let mut mcu = idle();
    // RADIO, TASKS_TXEN.
    connect(&mut mcu, 0, triggered(0, 0), 0x4000_1000);
    mcu.set(trigger(0, 0), 1);
    let text = mcu.run(8).unwrap_err().to_string();
    assert!(text.contains("RADIO: TASKS_TXEN is not modelled yet"), "{text}");
}

/// Nothing says what a channel does with another address.
#[test]
fn a_channel_that_is_not_between_an_event_and_a_task_faults_as_it_is_enabled() {
    let mut mcu = idle();
    mcu.set(eep(0), trigger(0, 0));
    let text = mcu.try_set(CHEN, 1).unwrap_err().to_string();
    assert!(text.contains("PPI: an enabled channel whose EEP is not an event"), "{text}");
    for register in [tep(0), fork(0)] {
        let mut mcu = idle();
        mcu.set(CHEN, 1);
        let text = mcu.try_set(register, triggered(0, 0)).unwrap_err().to_string();
        assert!(text.contains("PPI: an enabled channel whose TEP is not a task"), "{text}");
    }
}

#[test]
fn a_reset_disconnects_the_channels() {
    let mut mcu = idle();
    connect(&mut mcu, 0, triggered(0, 0), trigger(1, 0));
    mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!([mcu.get(CHEN), mcu.get(eep(0)), mcu.get(tep(0))], [0; 3]);
    mcu.set(trigger(0, 0), 1);
    mcu.run(8).unwrap();
    assert_eq!(mcu.get(triggered(1, 0)), 0);
}

/// POWER's SLEEPENTER, which nothing here generates.
#[test]
fn a_channel_from_an_event_that_never_comes_is_a_fault() {
    let mut mcu = idle();
    mcu.set(eep(0), 0x4000_0114);
    let text = mcu.try_set(CHEN, 1).unwrap_err().to_string();
    assert!(text.contains("PPI: a channel from an event without a model"), "{text}");
}
