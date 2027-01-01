//! The TIMERs. 4413_417 v1.11 section 6.30.

use microsim_core::peripheral::Reset;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, idle, skip, until};

const TIMER0: u32 = 0x4000_8000;
const TIMER3: u32 = 0x4001_A000;
const TIMERS: [(u32, u32, usize); 5] = [
    (TIMER0, 8, 4),
    (0x4000_9000, 9, 4),
    (0x4000_A000, 10, 4),
    (TIMER3, 26, 6),
    (0x4001_B000, 27, 6),
];

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const COUNT: u32 = 0x008;
const CLEAR: u32 = 0x00C;
const SHUTDOWN: u32 = 0x010;
const CAPTURE: u32 = 0x040;
const COMPARE: u32 = 0x140;
const SHORTS: u32 = 0x200;
const INTENSET: u32 = 0x304;
const MODE: u32 = 0x504;
const BITMODE: u32 = 0x508;
const PRESCALER: u32 = 0x510;
const CC: u32 = 0x540;

const PPI: u32 = 0x4001_F000;
const CHENSET: u32 = PPI + 0x504;
const CH: u32 = PPI + 0x510;

/// EGU0, whose tasks generate the events that a test wants.
const EGU: u32 = 0x4001_4000;

/// A TIMER0 that is started at cycle 1000, an edge of the 16 MHz clock, with
/// `registers`.
fn started(registers: &[(u32, u32)]) -> Standalone {
    let mut mcu = idle();
    for &(register, value) in registers {
        mcu.set(TIMER0 + register, value);
    }
    until(&mut mcu, 1000);
    mcu.set(TIMER0 + START, 1);
    mcu
}

/// The counter, through CC[3].
fn counter(mcu: &mut Standalone) -> u32 {
    mcu.set(TIMER0 + CAPTURE + 12, 1);
    mcu.get(TIMER0 + CC + 12)
}

/// The cycle, up to `end`, from which the event of CC[n] reads as 1.
fn compare(mcu: &mut Standalone, n: u32, end: u64) -> Option<u64> {
    while mcu.get(TIMER0 + COMPARE + 4 * n) == 0 {
        if mcu.cycles() == end {
            return None;
        }
        let next = mcu.cycles() + 1;
        until(mcu, next);
    }
    Some(mcu.cycles())
}

/// "fTIMER = 16 MHz / (2^PRESCALER)". The chip has 64 cycles for each
/// microsecond.
#[test]
fn the_counter_counts_16_mhz_divided_by_the_prescaler() {
    for prescaler in 0..10 {
        let mut mcu = started(&[(PRESCALER, prescaler)]);
        let period = 4 << prescaler;
        until(&mut mcu, 1000 + 7 * period - 1);
        assert_eq!(counter(&mut mcu), 6, "{prescaler}");
        until(&mut mcu, 1000 + 7 * period);
        assert_eq!(counter(&mut mcu), 7, "{prescaler}");
    }
}

/// Section 6.30.5.23: PRESCALER is 4 after reset, which gives 1 MHz.
#[test]
fn a_timer_counts_microseconds_after_reset() {
    let mut mcu = started(&[]);
    assert_eq!(mcu.get(TIMER0 + PRESCALER), 4);
    until(&mut mcu, 1000 + 64 * 5);
    assert_eq!(counter(&mut mcu), 5);
}

/// "Every time the CAPTURE[n] task is triggered, the Counter value is copied to
/// the CC[n] register."
#[test]
fn each_capture_task_has_its_register() {
    for (base, _, channels) in TIMERS {
        let mut mcu = idle();
        until(&mut mcu, 1000);
        mcu.set(base + START, 1);
        for n in 0..channels as u32 {
            skip(&mut mcu, 64);
            mcu.set(base + CAPTURE + 4 * n, 1);
        }
        let captured: Vec<_> = (0..channels as u32).map(|n| mcu.get(base + CC + 4 * n)).collect();
        assert_eq!(captured, (1..=channels as u32).collect::<Vec<_>>());
    }
}

/// "A COMPARE event is generated when the Counter is incremented and then
/// becomes equal to the value specified in one of the capture compare
/// registers."
#[test]
fn a_compare_event_comes_as_the_counter_reaches_the_register() {
    let mut mcu = started(&[(PRESCALER, 0), (CC, 100), (CC + 4, 101)]);
    assert_eq!(compare(&mut mcu, 0, 2000), Some(1400));
    assert_eq!(compare(&mut mcu, 1, 2000), Some(1404));
}

#[test]
fn a_compare_event_requests_the_interrupt() {
    for (base, irq, channels) in TIMERS {
        let last = channels as u32 - 1;
        let mut mcu = idle();
        mcu.set(base + CC + 4 * last, 2);
        mcu.set(base + INTENSET, 1 << (16 + last));
        mcu.set(base + START, 1);
        assert!(!mcu.requested(irq));
        skip(&mut mcu, 128);
        assert!(mcu.requested(irq));
    }
}

/// The counter is not incremented to the value that it has as it starts, or
/// that it is cleared to.
#[test]
fn a_counter_that_has_the_value_already_generates_no_event() {
    let mut mcu = started(&[(PRESCALER, 0), (BITMODE, 1), (CC, 0)]);
    until(&mut mcu, 1100);
    mcu.set(TIMER0 + CLEAR, 1);
    assert_eq!(compare(&mut mcu, 0, 1100 + 4 * 255), None);
    // It overflows to 0.
    assert_eq!(compare(&mut mcu, 0, 3000), Some(1100 + 4 * 256));
}

/// "When the timer is incremented beyond its maximum value, the Counter
/// register will overflow and the timer will automatically start over from
/// zero."
#[test]
fn bitmode_gives_the_counters_width() {
    for (bitmode, bits) in [(1, 8), (0, 16), (2, 24)] {
        let mut mcu = started(&[(PRESCALER, 0), (BITMODE, bitmode)]);
        let turn = 4_u64 << bits;
        until(&mut mcu, 1000 + turn - 1);
        assert_eq!(counter(&mut mcu), (1 << bits) - 1, "{bits}");
        until(&mut mcu, 1000 + turn);
        assert_eq!(counter(&mut mcu), 0, "{bits}");
        until(&mut mcu, 1000 + turn + 40);
        assert_eq!(counter(&mut mcu), 10, "{bits}");
    }
    let mut mcu = started(&[(PRESCALER, 0), (BITMODE, 3)]);
    until(&mut mcu, 1000 + (4 << 24));
    assert_eq!(counter(&mut mcu), 1 << 24);
}

/// "BITMODE specifies how many bits of the Counter register and the
/// capture/compare register that are used when the comparison is performed.
/// Other bits will be ignored."
#[test]
fn the_comparison_ignores_the_bits_above_the_width() {
    let mut mcu = started(&[(PRESCALER, 0), (BITMODE, 1), (CC, 0xABCD_EF10)]);
    assert_eq!(compare(&mut mcu, 0, 2000), Some(1000 + 4 * 0x10));
    assert_eq!(mcu.get(TIMER0 + CC), 0xABCD_EF10);
}

/// "When timing/counting is resumed, the timer will continue from the value it
/// had prior to being stopped." SHUTDOWN is used "instead of the STOP task"
/// (4413_679 v1.4 section 3.5). That it clears the counter too is not in the
/// document, but it did on an nRF52840-QIAA-D.
#[test]
fn a_stopped_timer_keeps_its_value_and_goes_on_from_it_but_not_after_shutdown() {
    for (stop, kept) in [(STOP, 10), (SHUTDOWN, 0)] {
        let mut mcu = started(&[(PRESCALER, 0)]);
        until(&mut mcu, 1042);
        mcu.set(TIMER0 + stop, 1);
        until(&mut mcu, 1500);
        assert_eq!(counter(&mut mcu), kept);
        mcu.set(TIMER0 + START, 1);
        until(&mut mcu, 1520);
        assert_eq!(counter(&mut mcu), kept + 5);
    }
}

/// TIMER0 has four CC registers (section 6.30.5). On an nRF52840-QIAA-D
/// its CC\[4\] and COMPARE\[4\] read as 0 after a write.
#[test]
fn the_registers_of_a_cc_that_a_timer_does_not_have_read_as_0() {
    let mut mcu = idle();
    for register in [CC + 16, COMPARE + 16] {
        mcu.set(TIMER0 + register, 0x1234);
        assert_eq!(mcu.get(TIMER0 + register), 0);
    }
}

#[test]
fn a_stopped_timer_can_be_cleared() {
    let mut mcu = started(&[]);
    until(&mut mcu, 1640);
    mcu.set(TIMER0 + STOP, 1);
    mcu.set(TIMER0 + CLEAR, 1);
    assert_eq!(counter(&mut mcu), 0);
}

/// Section 6.30.3: the tasks "are guaranteed to take effect within one clock
/// cycle of the PCLK16M."
#[test]
fn a_task_takes_effect_at_the_edge_of_the_16_mhz_clock_that_follows() {
    for (cycle, edge) in [(1096, 1096), (1097, 1100), (1099, 1100), (1100, 1100)] {
        let mut mcu = started(&[(PRESCALER, 0)]);
        until(&mut mcu, cycle);
        mcu.set(TIMER0 + CLEAR, 1);
        assert_eq!(counter(&mut mcu), 0, "{cycle}");
        until(&mut mcu, edge + 3);
        assert_eq!(counter(&mut mcu), 0, "{cycle}");
        until(&mut mcu, edge + 4);
        assert_eq!(counter(&mut mcu), 1, "{cycle}");
    }
    let mut mcu = idle();
    mcu.set(TIMER0 + PRESCALER, 0);
    until(&mut mcu, 1001);
    mcu.set(TIMER0 + START, 1);
    until(&mut mcu, 1007);
    assert_eq!(counter(&mut mcu), 0);
    until(&mut mcu, 1008);
    assert_eq!(counter(&mut mcu), 1);
}

/// Section 6.30.4: "If the START task and the STOP task are triggered at the
/// same time, meaning within the same period of PCLK16M, the STOP task will be
/// prioritized." On an nRF52840-QIAA-D a START by the instruction after that of
/// the STOP still counts, so the two only have to be at the same cycle, as from
/// the PPI.
#[test]
fn a_stop_wins_over_a_start_at_the_same_time() {
    for (tasks, counts) in [
        ([(1001, START), (1003, STOP)], false),
        ([(1001, START), (1001, STOP)], false),
        ([(1001, STOP), (1001, START)], false),
        ([(1001, STOP), (1002, START)], true),
        ([(1004, STOP), (1005, START)], true),
    ] {
        let mut mcu = idle();
        for (cycle, task) in tasks {
            until(&mut mcu, cycle);
            mcu.set(TIMER0 + task, 1);
        }
        until(&mut mcu, 1500);
        assert_eq!(counter(&mut mcu) != 0, counts, "{tasks:?}");
    }
}

/// "In counter mode, the TIMER's internal Counter register is incremented by
/// one each time the COUNT task is triggered". Mode 2 is the deprecated Low
/// Power Counter mode.
#[test]
fn a_counter_counts_the_count_tasks() {
    for mode in [1, 2] {
        let mut mcu = started(&[(MODE, mode), (BITMODE, 1), (CC, 2)]);
        for n in 1..=2 {
            assert_eq!(mcu.get(TIMER0 + COMPARE), 0);
            skip(&mut mcu, 1000);
            mcu.set(TIMER0 + COUNT, 1);
            assert_eq!(counter(&mut mcu), n);
        }
        assert_eq!(mcu.get(TIMER0 + COMPARE), 1);
        (0..254).for_each(|_| mcu.set(TIMER0 + COUNT, 1));
        assert_eq!(counter(&mut mcu), 0);
        mcu.set(TIMER0 + STOP, 1);
        mcu.set(TIMER0 + COUNT, 1);
        assert_eq!(counter(&mut mcu), 0);
    }
}

/// "the COUNT task has no effect in Timer mode."
#[test]
fn a_count_task_does_nothing_in_timer_mode() {
    let mut mcu = started(&[]);
    mcu.set(TIMER0 + COUNT, 1);
    assert_eq!(counter(&mut mcu), 0);
}

/// Section 6.30.5.18. The timer turns every CC\[n\] increments.
#[test]
fn a_shortcut_clears_the_timer_on_a_compare_event() {
    for (base, _, channels) in TIMERS {
        for n in 0..channels as u32 {
            let mut mcu = idle();
            for (register, value) in [(PRESCALER, 0), (CC + 4 * n, 10), (SHORTS, 1 << n)] {
                mcu.set(base + register, value);
            }
            until(&mut mcu, 1000);
            mcu.set(base + START, 1);
            let event = base + COMPARE + 4 * n;
            for turn in [1040, 1080, 1120] {
                until(&mut mcu, turn - 1);
                assert_eq!(mcu.get(event), 0);
                until(&mut mcu, turn);
                assert_eq!(mcu.get(event), 1);
                mcu.set(event, 0);
            }
        }
    }
}

#[test]
fn a_shortcut_stops_the_timer_on_a_compare_event() {
    let mut mcu = started(&[(PRESCALER, 0), (CC + 4, 10), (SHORTS, 1 << 9)]);
    until(&mut mcu, 2000);
    assert_eq!(counter(&mut mcu), 10);
}

/// TIMER0 to TIMER2 have no CC\[4\] and CC\[5\].
#[test]
fn a_timer_has_only_the_shortcuts_of_its_registers() {
    let mut mcu = idle();
    mcu.set(TIMER3 + SHORTS, 0x3F3F);
    mcu.set(TIMER0 + SHORTS, 0x0F0F);
    let text = mcu.try_set(TIMER0 + SHORTS, 1 << 4).unwrap_err().to_string();
    assert!(text.contains("TIMER0: a write of 1 to a reserved bit of SHORTS"), "{text}");
}

/// Section 6.16: an event at an edge of the 16 MHz clock triggers a task at the
/// next.
#[test]
fn the_ppi_captures_with_an_event() {
    let mut mcu = started(&[(PRESCALER, 0)]);
    mcu.set(CH, EGU + 0x100);
    mcu.set(CH + 4, TIMER0 + CAPTURE);
    mcu.set(CHENSET, 1);
    until(&mut mcu, 1100);
    mcu.set(EGU, 1);
    until(&mut mcu, 1200);
    assert_eq!(mcu.get(TIMER0 + CC), 26);
}

/// "If these registers are updated while the timer is started, unpredictable
/// behavior may occur."
#[test]
fn a_change_of_a_started_timer_is_a_fault() {
    for (register, name) in [(MODE, "MODE"), (BITMODE, "BITMODE"), (PRESCALER, "PRESCALER")] {
        let mut mcu = started(&[]);
        let text = mcu.try_set(TIMER0 + register, 1).unwrap_err().to_string();
        let expected = format!("TIMER0: a write of {name} while the timer is started");
        assert!(text.contains(&expected), "{text}");
        let mut mcu = started(&[]);
        mcu.set(TIMER0 + STOP, 1);
        mcu.set(TIMER0 + register, 1);
        assert_eq!(mcu.get(TIMER0 + register), 1);
    }
}

#[test]
fn a_reserved_value_of_a_timers_register_is_a_fault() {
    for (register, value) in [(MODE, 3), (BITMODE, 4), (PRESCALER, 10)] {
        let text = idle().try_set(TIMER0 + register, value).unwrap_err().to_string();
        assert!(text.contains("a reserved value of MODE, BITMODE or PRESCALER"), "{text}");
    }
}

#[test]
fn a_reset_stops_and_clears_the_timer() {
    let mut mcu = started(&[(PRESCALER, 0), (CC, 5)]);
    skip(&mut mcu, 100);
    mcu.reset(Reset::Software).unwrap();
    skip(&mut mcu, 100);
    assert_eq!(counter(&mut mcu), 0);
    assert_eq!([PRESCALER, CC, COMPARE].map(|register| mcu.get(TIMER0 + register)), [4, 0, 0]);
}
