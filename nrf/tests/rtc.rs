//! The RTCs. 4413_417 v1.11 section 6.22.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, crystal_place, idle, run, skip, until, word};

const RTC0: u32 = 0x4000_B000;
const RTCS: [(u32, u32, u32); 3] = [(RTC0, 11, 3), (0x4001_1000, 17, 4), (0x4002_4000, 36, 4)];

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const CLEAR: u32 = 0x008;
const TRIGOVRFLW: u32 = 0x00C;
const TICK: u32 = 0x100;
const OVRFLW: u32 = 0x104;
const COMPARE: u32 = 0x140;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const EVTEN: u32 = 0x340;
const EVTENSET: u32 = 0x344;
const EVTENCLR: u32 = 0x348;
const COUNTER: u32 = 0x504;
const PRESCALER: u32 = 0x508;
const CC: u32 = 0x540;

/// The bits of the events in EVTEN and INTEN.
const TICK_BIT: u32 = 1;
const OVRFLW_BIT: u32 = 1 << 1;
const COMPARE_BIT: u32 = 1 << 16;

const LFCLKSTART: u32 = 0x4000_0008;
const LFCLKSTOP: u32 = 0x4000_000C;
const LFCLKSRC: u32 = 0x4000_0518;

/// The cycle from which [`clocked`] has the LFCLK run.
const FROM: u64 = 1000;

/// The cycle of the LFCLK's rising edge `n`, of which one is 1953.125 cycles
/// after the other, and that of the falling edge before it.
fn rising(n: u64) -> u64 {
    FROM + (n * 15_625).div_ceil(8)
}

fn falling(n: u64) -> u64 {
    FROM + ((2 * n - 1) * 15_625).div_ceil(16)
}

/// A chip whose LFCLK runs from the high frequency clock, which starts at once.
fn clocked() -> Standalone {
    let mut mcu = idle();
    mcu.set(LFCLKSRC, 2);
    until(&mut mcu, FROM);
    mcu.set(LFCLKSTART, 1);
    mcu
}

/// An RTC0 with `registers` that is started before the first falling edge, so
/// that the counter is 1 from the first rising edge on, without a prescaler.
fn started(registers: &[(u32, u32)]) -> Standalone {
    let mut mcu = clocked();
    for &(register, value) in registers {
        mcu.set(RTC0 + register, value);
    }
    mcu.set(RTC0 + START, 1);
    mcu
}

/// The counter as `cycle` comes, which is at least 20 cycles after the last
/// read of it, as a read halts the core for that long.
#[track_caller]
fn counter(mcu: &mut Standalone, cycle: u64) -> u32 {
    until(mcu, cycle);
    mcu.get(RTC0 + COUNTER)
}

/// The counter of `mcu` a cycle before the rising edge `edge`, and that of
/// `again`, which is like it, at the edge.
fn around(mut mcu: Standalone, mut again: Standalone, edge: u64) -> [u32; 2] {
    [counter(&mut mcu, rising(edge) - 1), counter(&mut again, rising(edge))]
}

/// Section 6.22.2: "fRTC [kHz] = 32.768 / (PRESCALER + 1)".
#[test]
fn the_counter_counts_the_lfclk_divided_by_the_prescaler() {
    for prescaler in [0, 1, 32, 4095] {
        let new = || started(&[(PRESCALER, prescaler)]);
        for n in [1, 2, 3] {
            let edge = u64::from(n * (prescaler + 1));
            assert_eq!(around(new(), new(), edge), [n - 1, n], "{prescaler}");
        }
    }
}

/// 32768 increments are a second.
#[test]
fn a_second_has_32768_increments() {
    assert_eq!(rising(32_768), FROM + 64_000_000);
    assert_eq!(around(started(&[]), started(&[]), 32_768), [32_767, 32_768]);
}

/// Figures 149 and 150: the first increment comes at the rising edge after the
/// falling edge that follows the START.
#[test]
fn a_start_takes_effect_after_a_falling_and_a_rising_edge() {
    for (cycle, first) in
        [(rising(5), 6), (falling(6), 6), (falling(6) + 1, 7), (rising(6) - 1, 7), (rising(6), 7)]
    {
        let new = || {
            let mut mcu = clocked();
            until(&mut mcu, cycle);
            mcu.set(RTC0 + START, 1);
            mcu
        };
        assert_eq!(around(new(), new(), first), [0, 1], "{cycle}");
    }
}

/// An RTC0 that is started and has `task` triggered at `cycle`.
fn started_and(task: u32, cycle: u64) -> Standalone {
    let mut mcu = started(&[]);
    until(&mut mcu, cycle);
    mcu.set(RTC0 + task, 1);
    mcu
}

/// Figure 147: "CLEAR and STOP [...] will be delayed as long as it takes for
/// the peripheral to clock a falling edge and rising of the LFCLK."
#[test]
fn a_clear_takes_effect_after_a_falling_and_a_rising_edge() {
    for (cycle, edge) in [(falling(10), 10), (falling(10) + 1, 11), (rising(10), 11)] {
        let new = || started_and(CLEAR, cycle);
        assert_eq!(around(new(), new(), edge), [edge as u32 - 1, 0], "{cycle}");
        assert_eq!(around(new(), new(), edge + 1), [0, 1], "{cycle}");
    }
}

/// Figure 148.
#[test]
fn a_stop_takes_effect_after_a_falling_and_a_rising_edge() {
    for (cycle, edge) in [(falling(10), 10), (falling(10) + 1, 11), (rising(10), 11)] {
        let new = || started_and(STOP, cycle);
        assert_eq!(around(new(), new(), edge), [edge as u32 - 1; 2], "{cycle}");
        let mut mcu = new();
        assert_eq!(counter(&mut mcu, rising(edge + 5)), edge as u32 - 1, "{cycle}");
        mcu.set(RTC0 + START, 1);
        assert_eq!(counter(&mut mcu, rising(edge + 6)), edge as u32, "{cycle}");
    }
}

/// "The PRESCALER is restarted on START, CLEAR, and TRIGOVRFLW".
#[test]
fn a_clear_restarts_the_prescaler() {
    let mut mcu = started(&[(PRESCALER, 9)]);
    until(&mut mcu, rising(14));
    mcu.set(RTC0 + CLEAR, 1);
    assert_eq!(counter(&mut mcu, rising(15)), 0);
    assert_eq!(counter(&mut mcu, rising(24)), 0);
    assert_eq!(counter(&mut mcu, rising(25)), 1);
}

/// "Writing to the PRESCALER register when the RTC is started has no effect."
#[test]
fn the_prescaler_is_read_only_while_the_rtc_is_started() {
    let mut mcu = started(&[(PRESCALER, 1)]);
    mcu.set(RTC0 + PRESCALER, 7);
    assert_eq!(mcu.get(RTC0 + PRESCALER), 1);
    mcu.set(RTC0 + STOP, 1);
    mcu.set(RTC0 + PRESCALER, 7);
    assert_eq!(mcu.get(RTC0 + PRESCALER), 7);
}

/// Section 6.22.5: "If enabled, the TICK event occurs on each increment of the
/// COUNTER."
#[test]
fn a_tick_event_comes_with_each_increment() {
    let mut mcu = started(&[(PRESCALER, 2), (EVTENSET, TICK_BIT)]);
    for n in [3, 6, 9] {
        until(&mut mcu, rising(n) - 1);
        assert_eq!(mcu.get(RTC0 + TICK), 0);
        until(&mut mcu, rising(n));
        assert_eq!(mcu.get(RTC0 + TICK), 1);
        mcu.set(RTC0 + TICK, 0);
    }
}

/// Section 6.22.4: "The TRIGOVRFLW task sets the COUNTER value to 0xFFFFF0 to
/// allow SW test of the overflow condition. OVRFLW occurs when COUNTER
/// overflows from 0xFFFFFF to 0."
#[test]
fn the_overflow_can_be_tried() {
    let mut mcu = started(&[(EVTENSET, OVRFLW_BIT)]);
    until(&mut mcu, rising(4));
    mcu.set(RTC0 + TRIGOVRFLW, 1);
    assert_eq!(counter(&mut mcu, rising(5)), 0xFF_FFF0);
    assert_eq!(counter(&mut mcu, rising(20)), 0xFF_FFFF);
    until(&mut mcu, rising(21) - 1);
    assert_eq!(mcu.get(RTC0 + OVRFLW), 0);
    assert_eq!(counter(&mut mcu, rising(21)), 0);
    assert_eq!(mcu.get(RTC0 + OVRFLW), 1);
}

/// Figure 140: an event reaches its register if EVTEN or INTEN has its bit. The
/// ones of an RTC are disabled after reset.
#[test]
fn an_event_that_is_not_enabled_does_not_set_its_register() {
    for (enable, sets) in [(None, 0), (Some(EVTENSET), 1), (Some(INTENSET), 1)] {
        let mut mcu = clocked();
        if let Some(register) = enable {
            mcu.set(RTC0 + register, TICK_BIT);
        }
        mcu.set(RTC0 + START, 1);
        until(&mut mcu, rising(3));
        assert_eq!(mcu.get(RTC0 + TICK), sets, "{enable:?}");
    }
}

/// Figure 140 has the PPI after a switch of EVTEN's alone.
#[test]
fn only_an_event_that_evten_routes_reaches_the_ppi() {
    for (register, reaches) in [(INTENSET, 0), (EVTENSET, 1)] {
        let mut mcu = clocked();
        // From TICK to EGU0's first task.
        mcu.set(0x4001_F510, RTC0 + TICK);
        mcu.set(0x4001_F514, 0x4001_4000);
        mcu.set(0x4001_F504, 1);
        mcu.set(RTC0 + register, TICK_BIT);
        mcu.set(RTC0 + START, 1);
        until(&mut mcu, rising(1) + 4);
        assert_eq!(mcu.get(0x4001_4100), reaches);
    }
}

/// An event that is enabled late comes at the next increment, not for those
/// that were.
#[test]
fn enabling_an_event_does_not_bring_back_those_that_were() {
    for register in [EVTENSET, INTENSET] {
        let mut mcu = started(&[(CC, 3)]);
        until(&mut mcu, rising(5) + 10);
        mcu.set(RTC0 + register, TICK_BIT | COMPARE_BIT);
        until(&mut mcu, rising(6) - 1);
        assert_eq!([TICK, COMPARE].map(|event| mcu.get(RTC0 + event)), [0, 0]);
        until(&mut mcu, rising(6));
        assert_eq!([TICK, COMPARE].map(|event| mcu.get(RTC0 + event)), [1, 0]);
    }
}

/// Figure 143: "COMPARE occurs when a CC register is N and the COUNTER value
/// transitions from N-1 to N."
#[test]
fn a_compare_event_comes_as_the_counter_reaches_the_register() {
    for (base, irq, channels) in RTCS {
        for n in 0..channels {
            let mut mcu = clocked();
            mcu.set(base + CC + 4 * n, 5);
            mcu.set(base + INTENSET, COMPARE_BIT << n);
            mcu.set(base + START, 1);
            until(&mut mcu, rising(5) - 1);
            assert_eq!(mcu.get(base + COMPARE + 4 * n), 0);
            until(&mut mcu, rising(5));
            assert_eq!(mcu.get(base + COMPARE + 4 * n), 1);
            assert!(mcu.requested(irq));
            mcu.set(base + INTENCLR, COMPARE_BIT << n);
            assert!(!mcu.requested(irq));
        }
    }
}

/// Figures 141 and 142.
#[test]
fn a_counter_that_is_set_to_the_value_generates_no_event() {
    let mut mcu = started(&[(EVTENSET, COMPARE_BIT)]);
    until(&mut mcu, rising(4));
    mcu.set(RTC0 + CLEAR, 1);
    until(&mut mcu, rising(9));
    assert_eq!(mcu.get(RTC0 + COMPARE), 0);
}

/// "If the COUNTER is N, writing N+2 to a CC register is guaranteed to trigger
/// a COMPARE event at N+2", if it is written more than 62.5 ns before the
/// counter is N+1 (figure 144). "writing N or N+1 to a CC register may not
/// trigger a COMPARE event" (figure 145). On an nRF52840-QIAA-D N+1 did in 21
/// and 22 of 32 writes spread over the first 25 µs of a period of 30.5 µs,
/// which is those before the LFCLK falls. N never did, and N+2 always.
#[test]
fn a_value_that_is_too_close_to_the_counter_is_missed() {
    let last = rising(11) - 5;
    let falling = (rising(10) + rising(11)) / 2;
    for (cycle, ahead, comes) in [
        (rising(10), 2, true),
        (last, 2, true),
        (last + 1, 2, false),
        (rising(10), 1, true),
        (falling - 2, 1, true),
        (falling + 2, 1, false),
        (last, 1, false),
        (rising(10), 0, false),
        (last, 0, false),
    ] {
        let mut mcu = started(&[(EVTENSET, COMPARE_BIT)]);
        until(&mut mcu, cycle);
        mcu.set(RTC0 + CC, 10 + ahead);
        until(&mut mcu, rising(20));
        assert_eq!(mcu.get(RTC0 + COMPARE) == 1, comes, "{cycle} {ahead}");
    }
}

/// "If the COUNTER is N and the current CC register value is N+1 or N+2 when a
/// new CC value is written, a match may trigger on the previous CC value before
/// the new value takes effect." For N+1 it does here if the new one is written
/// in the second half of a period (figure 146). "If the current CC value is
/// greater than N+2 when the new value is written, there will be no event due
/// to the old value."
#[test]
fn the_value_before_can_still_match() {
    let [first, second] = [rising(10), rising(11) - 100];
    for (cycle, before, comes) in
        [(first, 11, false), (second, 11, true), (second, 12, false), (second, 13, false)]
    {
        let mut mcu = started(&[(EVTENSET, COMPARE_BIT), (CC, before)]);
        until(&mut mcu, cycle);
        mcu.set(RTC0 + CC, 100);
        assert_eq!(mcu.get(RTC0 + CC), 100);
        until(&mut mcu, rising(20));
        assert_eq!(mcu.get(RTC0 + COMPARE) == 1, comes, "{before}");
        mcu.set(RTC0 + COMPARE, 0);
        until(&mut mcu, rising(100));
        assert_eq!(mcu.get(RTC0 + COMPARE), 1, "{before}");
    }
}

/// Section 6.22.8: the RTC may be "STARTed before the LFCLK is running".
#[test]
fn a_task_waits_for_the_lfclk() {
    let mut mcu = idle();
    mcu.set(RTC0 + CLEAR, 1);
    mcu.set(RTC0 + START, 1);
    mcu.set(LFCLKSRC, 2);
    until(&mut mcu, FROM);
    mcu.set(LFCLKSTART, 1);
    // The CLEAR and the START take effect at the same edge.
    assert_eq!(counter(&mut mcu, rising(1)), 0);
    assert_eq!(counter(&mut mcu, rising(2)), 1);
}

/// Without the LFCLK the counter stands still.
#[test]
fn the_counter_stops_with_the_lfclk() {
    let mut mcu = started(&[(EVTENSET, TICK_BIT)]);
    until(&mut mcu, rising(3) + 1);
    mcu.set(LFCLKSTOP, 1);
    mcu.set(RTC0 + TICK, 0);
    skip(&mut mcu, 10_000);
    assert_eq!(mcu.get(RTC0 + TICK), 0);
    mcu.set(LFCLKSTART, 1);
    assert_eq!(mcu.get(RTC0 + COUNTER), 3);
    skip(&mut mcu, 1954);
    assert_eq!(mcu.get(RTC0 + COUNTER), 4);
}

/// Section 5.4.2.3: the LFCLK runs from the LFRC until the LFXO has started.
#[test]
fn the_counter_goes_on_as_the_crystal_takes_over() {
    let mut mcu = idle();
    crystal_place(&mut mcu, ["P0.00", "P0.01"], 32_768, Some(Time::from_ms(2)));
    mcu.set(LFCLKSRC, 1);
    until(&mut mcu, 1000);
    mcu.set(LFCLKSTART, 1);
    mcu.set(RTC0 + START, 1);
    // The LFRC runs after a millisecond.
    let runs = 1000 + 64_000;
    assert_eq!(counter(&mut mcu, runs + 1954), 1);
    assert_eq!(counter(&mut mcu, runs + 1000 * 15_625 / 8), 1000);
}

/// 4413_679 v1.4 section 3.1, erratum 20: "RTC registers will not contain the
/// correct/expected value if read", until the LFCLK runs.
#[test]
fn a_read_without_the_lfclk_is_a_finding() {
    for register in [EVTEN, COUNTER, PRESCALER, CC] {
        let text = idle().try_get(RTC0 + register).unwrap_err().to_string();
        assert!(
            text.contains("a read of an RTC while the LFCLK does not run, erratum 20"),
            "{text}"
        );
    }
    // Firmware that does so may still work.
    let mut mcu = idle();
    mcu.sim.allow(FindingKind::Erratum);
    assert_eq!([mcu.get(RTC0 + COUNTER), mcu.get(RTC0 + EVTEN)], [0, 0]);
}

/// Section 6.22.10.13 to 6.22.10.15. RTC0 has no CC\[3\].
#[test]
fn evten_has_a_bit_for_each_event() {
    let mut mcu = clocked();
    mcu.set(RTC0 + EVTEN, 0x7_0003);
    mcu.set(RTC0 + EVTENCLR, 0x1_0001);
    mcu.set(RTC0 + EVTENSET, 0x1_0000);
    assert_eq!([EVTEN, EVTENSET, EVTENCLR].map(|at| mcu.get(RTC0 + at)), [0x7_0002; 3]);
    let text = mcu.try_set(RTC0 + EVTENSET, 1 << 19).unwrap_err().to_string();
    assert!(text.contains("a write of 1 to a reserved bit of EVTEN"), "{text}");
}

#[test]
fn a_value_that_a_register_does_not_have_is_a_fault() {
    for (register, value, why) in [
        (PRESCALER, 0x1000, "a write of 1 to a reserved bit of PRESCALER"),
        (CC, 0x100_0000, "a write of 1 to a reserved bit of CC"),
        (COUNTER, 0, "a write of COUNTER"),
    ] {
        let text = clocked().try_set(RTC0 + register, value).unwrap_err().to_string();
        assert!(text.contains(why), "{text}");
    }
}

/// Section 6.22.9: "the COUNTER register read taking a fixed five PCLK16M clock
/// cycles", which are 20 of the core's.
#[test]
fn a_read_of_the_counter_takes_20_cycles() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            @ SYST_RVR and SYST_CSR, for SysTick to count down each cycle
            ldr r0, =0xE000E010
            ldr r1, =0xFFFFFF
            str r1, [r0, #4]
            movs r1, #5
            str r1, [r0]
            @ LFCLKSRC and LFCLKSTART
            ldr r2, =0x40000000
            movs r1, #2
            ldr r7, =0x40000518
            str r1, [r7]
            movs r1, #1
            str r1, [r2, #8]
            ldr r3, =0x4000B504
            ldr r4, [r0, #8]
            ldr r5, [r3]
            ldr r6, [r0, #8]
            subs r6, r4, r6
            ldr r1, =0x20000000
            str r6, [r1]
            b .
        "
    ));
    assert!(stop.is_ok(), "{stop:?}");
    // The first read of SYST_CVR takes 2 cycles itself.
    assert_eq!(word(&mcu, 0x2000_0000), 20 + 2);
}

#[test]
fn a_reset_stops_and_clears_the_rtc() {
    let mut mcu = started(&[(PRESCALER, 1), (CC, 7), (EVTENSET, TICK_BIT)]);
    until(&mut mcu, rising(8));
    mcu.reset(Reset::Software).unwrap();
    skip(&mut mcu, 16);
    mcu.set(LFCLKSRC, 2);
    mcu.set(LFCLKSTART, 1);
    skip(&mut mcu, 10_000);
    for register in [COUNTER, PRESCALER, CC, EVTEN, TICK] {
        assert_eq!(mcu.get(RTC0 + register), 0, "{register:#x}");
    }
}
