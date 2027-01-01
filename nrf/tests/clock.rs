//! CLOCK. 4413_417 v1.11 section 5.4.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Element};
use microsim_core::units::{Capacitance, Frequency};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, crystal_place, idle, wait};

const CLOCK: u32 = 0x4000_0000;
const HFCLKSTART: u32 = CLOCK;
const HFCLKSTOP: u32 = CLOCK + 0x004;
const LFCLKSTART: u32 = CLOCK + 0x008;
const LFCLKSTOP: u32 = CLOCK + 0x00C;
const CAL: u32 = CLOCK + 0x010;
const CTSTART: u32 = CLOCK + 0x014;
const CTSTOP: u32 = CLOCK + 0x018;
const HFCLKSTARTED: u32 = CLOCK + 0x100;
const LFCLKSTARTED: u32 = CLOCK + 0x104;
const DONE: u32 = CLOCK + 0x10C;
const CTTO: u32 = CLOCK + 0x110;
const CTSTARTED: u32 = CLOCK + 0x128;
const CTSTOPPED: u32 = CLOCK + 0x12C;
const INTENSET: u32 = CLOCK + 0x304;
const HFCLKRUN: u32 = CLOCK + 0x408;
const HFCLKSTAT: u32 = CLOCK + 0x40C;
const LFCLKRUN: u32 = CLOCK + 0x414;
const LFCLKSTAT: u32 = CLOCK + 0x418;
const LFCLKSRCCOPY: u32 = CLOCK + 0x41C;
const LFCLKSRC: u32 = CLOCK + 0x518;
const HFXODEBOUNCE: u32 = CLOCK + 0x528;
const CTIV: u32 = CLOCK + 0x538;

/// STATE of HFCLKSTAT and LFCLKSTAT.
const RUNNING: u32 = 1 << 16;

const XC: [&str; 2] = ["XC1", "XC2"];
const XL: [&str; 2] = ["P0.00", "P0.01"];

fn with_crystal(pads: [&str; 2], hz: u64, start_up: Option<Time>) -> Standalone {
    let mut mcu = idle();
    crystal_place(&mut mcu, pads, hz, start_up);
    mcu
}

/// Check that `event` comes `time` after now.
#[track_caller]
fn comes_after(mcu: &mut Standalone, event: u32, time: Time) {
    wait(mcu, time - Time::from_ns(100));
    assert_eq!(mcu.get(event), 0);
    wait(mcu, Time::from_ns(200));
    assert_eq!(mcu.get(event), 1);
}

#[track_caller]
fn refuses(mcu: &mut Standalone, register: u32, value: u32, why: &str) {
    let text = mcu.try_set(register, value).unwrap_err().to_string();
    assert!(text.contains(why), "{text}");
}

/// Section 5.4.1: "The HFINT source will be used when HFCLK is requested and
/// HFXO has not been started."
#[test]
fn the_chip_starts_from_the_internal_oscillator() {
    let mut mcu = idle();
    assert_eq!([mcu.get(HFCLKRUN), mcu.get(HFCLKSTAT)], [0, RUNNING]);
    assert_eq!([mcu.get(LFCLKRUN), mcu.get(LFCLKSTAT)], [0, 0]);
}

/// Section 5.4.1: "the HFCLKSTARTED event is generated once the HFXO startup
/// time has elapsed", which is the power-up time and the debounce time, that is
/// "HFXODEBOUNCE * 16 µs" (section 5.4.3.22), 0x10 after reset.
#[test]
fn the_hfxo_starts_after_its_power_up_and_debounce_times() {
    for (debounce, power_up, time) in
        [(None, Some(75), 331), (Some(0x40), Some(195), 1219), (Some(1), None, 66)]
    {
        let mut mcu = with_crystal(XC, 32_000_000, power_up.map(Time::from_us));
        if let Some(debounce) = debounce {
            mcu.set(HFXODEBOUNCE, debounce);
        }
        mcu.set(HFCLKSTART, 1);
        assert_eq!([mcu.get(HFCLKRUN), mcu.get(HFCLKSTAT)], [1, RUNNING]);
        comes_after(&mut mcu, HFCLKSTARTED, Time::from_us(time));
        assert_eq!([mcu.get(HFCLKRUN), mcu.get(HFCLKSTAT)], [1, RUNNING | 1]);
    }
}

/// The document does not say what a start of an oscillator that runs does. On
/// an nRF52840-QIAA-D the event came again within a microsecond, and the clock
/// went on.
#[test]
fn a_second_start_of_an_oscillator_generates_its_event_at_once() {
    let mut mcu = started(0);
    for (start, event, stat, state) in [
        (HFCLKSTART, HFCLKSTARTED, HFCLKSTAT, RUNNING | 1),
        (LFCLKSTART, LFCLKSTARTED, LFCLKSTAT, RUNNING),
    ] {
        mcu.set(event, 0);
        mcu.set(start, 1);
        assert_eq!([mcu.get(event), mcu.get(stat)], [1, state]);
    }
}

/// Neither the document nor a measurement says what it does.
#[test]
fn a_second_start_of_an_oscillator_that_still_starts_is_a_fault() {
    let mut mcu = with_crystal(XC, 32_000_000, None);
    mcu.set(HFCLKSTART, 1);
    refuses(&mut mcu, HFCLKSTART, 1, "HFCLKSTART while the HFXO starts");
    let mut mcu = idle();
    mcu.set(LFCLKSTART, 1);
    refuses(&mut mcu, LFCLKSTART, 1, "LFCLKSTART while the LFCLK starts");
}

/// Section 5.4.3.14: HFCLKSTARTED is bit 0 of INTENSET, of interrupt 0.
#[test]
fn the_start_of_the_hfxo_requests_the_interrupt() {
    let mut mcu = with_crystal(XC, 32_000_000, None);
    mcu.set(INTENSET, 1);
    mcu.set(HFCLKSTART, 1);
    assert!(!mcu.requested(0));
    wait(&mut mcu, Time::from_us(400));
    assert!(mcu.requested(0));
}

/// Section 5.4.1: "stopped by triggering the HFCLKSTOP task", also while it
/// starts.
#[test]
fn a_stopped_hfxo_leaves_the_clock_to_the_internal_oscillator() {
    let mut mcu = with_crystal(XC, 32_000_000, None);
    mcu.set(HFCLKSTART, 1);
    wait(&mut mcu, Time::from_us(400));
    mcu.set(HFCLKSTOP, 1);
    assert_eq!([mcu.get(HFCLKRUN), mcu.get(HFCLKSTAT)], [0, RUNNING]);

    mcu.set(HFCLKSTARTED, 0);
    mcu.set(HFCLKSTART, 1);
    wait(&mut mcu, Time::from_us(10));
    mcu.set(HFCLKSTOP, 1);
    wait(&mut mcu, Time::from_us(400));
    assert_eq!([mcu.get(HFCLKSTARTED), mcu.get(HFCLKSTAT)], [0, RUNNING]);
}

/// Section 5.4.1.1: "controlled by a 32 MHz external crystal".
#[test]
fn the_hfxo_needs_its_crystal() {
    refuses(&mut idle(), HFCLKSTART, 1, "without a crystal between XC1 and XC2");
    let mut mcu = with_crystal(XC, 16_000_000, None);
    refuses(&mut mcu, HFCLKSTART, 1, "Y1");
}

/// Figure 23: "C1 and C2 are ceramic SMD capacitors connected between each
/// crystal terminal and ground."
#[test]
fn a_crystal_without_load_capacitors_is_a_finding() {
    let mut mcu = idle();
    let ends = XC.map(|pad| mcu.pad(pad).unwrap());
    let crystal = Crystal::new(Frequency::from_mhz(32));
    let ground = mcu.rails.gnd;
    let mut board = mcu.sim.component_build("Y1", None);
    board.element_add(Element::Crystal { ends, crystal });
    let capacitance = Capacitance::from_pf(12);
    board.element_add(Element::Capacitor { ends: [ends[0], ground], capacitance });
    refuses(&mut mcu, HFCLKSTART, 1, "XC2");
}

/// Section 5.4.3.22: "It is not allowed to change the value of this register
/// while the HFXO is starting", and its values are 0x01 to 0xFF.
#[test]
fn the_debounce_time_cannot_change_while_the_hfxo_starts() {
    let mut mcu = with_crystal(XC, 32_000_000, None);
    assert_eq!(mcu.get(HFXODEBOUNCE), 0x10);
    mcu.set(HFCLKSTART, 1);
    refuses(&mut mcu, HFXODEBOUNCE, 0x40, "while the HFXO is starting");
    refuses(&mut idle(), HFXODEBOUNCE, 0, "an HFXODEBOUNCE outside 1 to 255");
}

/// Section 5.4.4.4: tSTART_LFRC is 1000 µs. The LFRC is source 0, "the default
/// source" (section 5.4.2.1).
#[test]
fn the_lfrc_starts_in_a_millisecond() {
    let mut mcu = idle();
    mcu.set(LFCLKSTART, 1);
    assert_eq!([mcu.get(LFCLKRUN), mcu.get(LFCLKSTAT)], [1, 0]);
    comes_after(&mut mcu, LFCLKSTARTED, Time::from_us(1000));
    assert_eq!([mcu.get(LFCLKRUN), mcu.get(LFCLKSTAT)], [1, RUNNING]);
}

/// Section 5.4.2: "If the LFXO is selected as the clock source, the LFCLK will
/// initially start running from the 32.768 kHz LFRC while the LFXO is starting
/// up and automatically switch to using the LFXO once this oscillator is
/// running. The LFCLKSTARTED event will be generated when the LFXO has been
/// started." Section 5.4.4.3: tSTART_LFXO is 0.25 s.
#[test]
fn the_lfclk_runs_from_the_lfrc_until_the_lfxo_has_started() {
    for (start_up, time) in [(None, 250), (Some(Time::from_ms(300)), 300)] {
        let mut mcu = with_crystal(XL, 32_768, start_up);
        mcu.set(LFCLKSRC, 1);
        mcu.set(LFCLKSTART, 1);
        wait(&mut mcu, Time::from_us(1100));
        assert_eq!([mcu.get(LFCLKSTAT), mcu.get(LFCLKSTARTED)], [RUNNING, 0]);
        comes_after(&mut mcu, LFCLKSTARTED, Time::from_ms(time) - Time::from_us(1100));
        assert_eq!(mcu.get(LFCLKSTAT), RUNNING | 1);
    }
}

#[test]
fn the_lfxo_needs_its_crystal() {
    let mut mcu = idle();
    mcu.set(LFCLKSRC, 1);
    refuses(&mut mcu, LFCLKSTART, 1, "without a crystal between XL1 and XL2");
}

/// Section 5.4.2.5: LFSYNT needs no crystal. The time that it takes to start is
/// not given.
#[test]
fn the_lfclk_can_be_synthesized_from_the_hfclk() {
    let mut mcu = idle();
    mcu.set(LFCLKSRC, 2);
    mcu.set(LFCLKSTART, 1);
    assert_eq!([mcu.get(LFCLKSTARTED), mcu.get(LFCLKSTAT)], [1, RUNNING | 2]);
}

/// Section 5.4.3.20: LFCLKSRCCOPY is a "Copy of LFCLKSRC register, set when
/// LFCLKSTART task was triggered".
#[test]
fn a_stopped_lfclk_can_start_from_another_source() {
    let mut mcu = idle();
    mcu.set(LFCLKSRC, 2);
    assert_eq!(mcu.get(LFCLKSRCCOPY), 0);
    mcu.set(LFCLKSTART, 1);
    assert_eq!(mcu.get(LFCLKSRCCOPY), 2);
    mcu.set(LFCLKSTOP, 1);
    assert_eq!([mcu.get(LFCLKRUN), mcu.get(LFCLKSTAT)], [0, 0]);
    mcu.set(LFCLKSRC, 0);
    assert_eq!([mcu.get(LFCLKSRC), mcu.get(LFCLKSRCCOPY)], [0, 2]);
}

/// Section 5.4.2: "It is not allowed to write to register LFCLKSRC when the
/// LFCLK is running", and "the LFCLKSTOP task can only be triggered after the
/// STATE field in register LFCLKSTAT indicates LFCLK running state".
#[test]
fn the_lfclk_is_left_alone_as_the_document_says() {
    let mut mcu = with_crystal(XL, 32_768, None);
    mcu.set(LFCLKSRC, 1);
    mcu.set(LFCLKSTART, 1);
    refuses(&mut mcu, LFCLKSTOP, 1, "LFCLKSTOP before the LFCLK runs");
    // Without a start before it does nothing, as Adafruit's boot loader shows.
    let mut mcu = idle();
    mcu.set(LFCLKSTOP, 1);
    assert_eq!([mcu.get(LFCLKRUN), mcu.get(LFCLKSTAT)], [0, 0]);
    mcu.set(LFCLKSTART, 1);
    refuses(&mut mcu, LFCLKSRC, 1, "a write of LFCLKSRC while the LFCLK is started");
    // Table 8: "DO NOT USE".
    for source in [1 << 16, 1 << 17, 1 | 1 << 16, 2 | 1 << 16, 2 | 1 << 17] {
        let mut mcu = idle();
        mcu.set(LFCLKSRC, source);
        refuses(&mut mcu, LFCLKSTART, 1, "an LFCLKSRC that table 8 says not to use");
    }
}

/// Section 5.4.2 does not allow it, but Adafruit's boot loader does it after
/// each soft reset, and the programs behind it start.
#[test]
fn a_stop_takes_back_a_start_of_the_lfrc() {
    let mut mcu = idle();
    mcu.set(LFCLKSTART, 1);
    mcu.set(LFCLKSTOP, 1);
    wait(&mut mcu, Time::from_ms(3));
    assert_eq!([mcu.get(LFCLKSTARTED), mcu.get(LFCLKRUN), mcu.get(LFCLKSTAT)], [0; 3]);
    mcu.set(LFCLKSTART, 1);
    comes_after(&mut mcu, LFCLKSTARTED, Time::from_us(1000));
    assert_eq!(mcu.get(LFCLKSTAT), RUNNING);
}

/// A chip whose LFCLK runs from `source`, and whose HFXO runs.
fn started(source: u32) -> Standalone {
    let mut mcu = with_crystal(XC, 32_000_000, None);
    crystal_place(&mut mcu, XL, 32_768, Some(Time::from_ms(2)));
    mcu.set(LFCLKSRC, source);
    mcu.set(LFCLKSTART, 1);
    mcu.set(HFCLKSTART, 1);
    wait(&mut mcu, Time::from_ms(3));
    mcu
}

/// Section 5.4.2.2: "A DONE event will be generated when calibration has
/// finished." The document has no number for its time. On an nRF52840-QIAA-D
/// three took 31 765 to 31 768 µs.
#[test]
fn a_calibration_of_the_lfrc_ends_with_done() {
    let mut mcu = started(0);
    mcu.set(INTENSET, 1 << 3);
    mcu.set(CAL, 1);
    assert!(!mcu.requested(0));
    comes_after(&mut mcu, DONE, Time::from_us(31_768) - Time::from_ps(6 * 15_625));
    assert!(mcu.requested(0));
    mcu.set(DONE, 0);
    mcu.set(CAL, 1);
    wait(&mut mcu, Time::from_ms(32));
    assert_eq!(mcu.get(DONE), 1);
}

/// Section 5.4.2.2: the LFRC has to be "started and running", and "the HFCLK
/// crystal oscillator has to be started".
#[test]
fn a_calibration_needs_the_lfrc_and_the_hfxo() {
    refuses(&mut idle(), CAL, 1, "CAL while the LFCLK does not run from the LFRC");
    refuses(&mut started(1), CAL, 1, "CAL while the LFCLK does not run from the LFRC");
    let mut mcu = started(0);
    mcu.set(HFCLKSTOP, 1);
    refuses(&mut mcu, CAL, 1, "CAL while the HFXO does not run");
}

/// Section 5.4.2.2: "It is not allowed to stop the LFRC or write to LFRCMODE
/// during an ongoing calibration."
#[test]
fn a_calibration_is_left_to_end() {
    for (task, why) in [
        (LFCLKSTOP, "a stop of an oscillator before DONE"),
        (HFCLKSTOP, "a stop of an oscillator before DONE"),
        (CAL, "CAL before the last calibration is done"),
    ] {
        let mut mcu = started(0);
        mcu.set(CAL, 1);
        refuses(&mut mcu, task, 1, why);
    }
}

/// Section 5.4.2.3: "The calibration timer will always start counting down from
/// the value specified in CTIV", in steps of 0.25 s (section 5.4.3.23), "and
/// generate a CTTO event when it reaches 0. The calibration timer will
/// automatically stop when it reaches 0."
#[test]
fn the_calibration_timer_counts_quarters_of_a_second() {
    let mut mcu = started(1);
    mcu.set(CTIV, 3);
    mcu.set(CTSTART, 1);
    assert_eq!([mcu.get(CTSTARTED), mcu.get(CTTO)], [1, 0]);
    comes_after(&mut mcu, CTTO, Time::from_ms(750));
    mcu.set(CTTO, 0);
    wait(&mut mcu, Time::from_secs(1));
    assert_eq!(mcu.get(CTTO), 0);
    mcu.set(CTSTART, 1);
    comes_after(&mut mcu, CTTO, Time::from_ms(750));
}

/// Section 5.4.2.3: "Triggering CTSTART while the calibration timer is running
/// will immediately return a CTSTARTED event."
#[test]
fn a_second_start_does_not_restart_the_calibration_timer() {
    let mut mcu = started(0);
    mcu.set(CTIV, 1);
    mcu.set(CTSTART, 1);
    mcu.set(CTSTARTED, 0);
    wait(&mut mcu, Time::from_ms(100));
    mcu.set(CTSTART, 1);
    assert_eq!(mcu.get(CTSTARTED), 1);
    comes_after(&mut mcu, CTTO, Time::from_ms(150));
}

/// Section 5.4.2.3: "Triggering CTSTOP when the calibration timer is stopped
/// will immediately return a CTSTOPPED event."
#[test]
fn a_stopped_calibration_timer_has_no_timeout() {
    let mut mcu = started(0);
    mcu.set(CTIV, 1);
    mcu.set(CTSTART, 1);
    mcu.set(CTSTOP, 1);
    assert_eq!(mcu.get(CTSTOPPED), 1);
    wait(&mut mcu, Time::from_ms(300));
    assert_eq!(mcu.get(CTTO), 0);
    mcu.set(CTSTOPPED, 0);
    mcu.set(CTSTOP, 1);
    assert_eq!(mcu.get(CTSTOPPED), 1);
}

#[test]
fn the_calibration_timer_needs_the_lfclk_and_an_interval() {
    let mut mcu = idle();
    mcu.set(CTIV, 1);
    refuses(&mut mcu, CTSTART, 1, "CTSTART while the LFCLK does not run");
    refuses(&mut started(0), CTSTART, 1, "CTSTART with a CTIV of 0");
    let mut mcu = started(0);
    mcu.set(CTIV, 1);
    mcu.set(CTSTART, 1);
    refuses(&mut mcu, LFCLKSTOP, 1, "LFCLKSTOP while the calibration timer runs");
}

/// 4413_679 v1.4 section 3.2, erratum 36: nor are EVENTS_DONE and EVENTS_CTTO,
/// which "may cause undesired interrupts in case of enabling interrupts without
/// clearing the DONE or CTTO events".
#[test]
fn only_a_reset_of_the_supply_clears_done_and_ctto() {
    for (cause, left) in [(Reset::Software, 1), (Reset::External, 1), (Reset::PowerOn, 0)] {
        let mut mcu = started(0);
        mcu.set(CTIV, 1);
        mcu.set(CTSTART, 1);
        mcu.set(CAL, 1);
        wait(&mut mcu, Time::from_ms(260));
        mcu.reset(cause).unwrap();
        let events = [DONE, CTTO, CTSTARTED].map(|event| mcu.get(event));
        assert_eq!(events, [left, left, 0], "{cause:?}");
        assert!(!mcu.requested(0));
        mcu.set(INTENSET, 1 << 3);
        assert_eq!(mcu.requested(0), left == 1);
    }
}

/// 4413_679 v1.4 section 3.2, erratum 36: "After watchdog timeout reset, CPU
/// lockup reset, soft reset, or pin reset", CTIV is not reset.
#[test]
fn only_a_reset_of_the_supply_resets_ctiv() {
    for (cause, ctiv) in [
        (Reset::Software, 16),
        (Reset::External, 16),
        (Reset::Watchdog, 16),
        (Reset::PowerOn, 0),
        (Reset::BrownOut, 0),
    ] {
        let mut mcu = idle();
        mcu.set(CTIV, 16);
        mcu.reset(cause).unwrap();
        assert_eq!(mcu.get(CTIV), ctiv, "{cause:?}");
    }
}

#[test]
fn a_reset_stops_the_oscillators() {
    let mut mcu = with_crystal(XC, 32_000_000, None);
    mcu.set(HFCLKSTART, 1);
    mcu.set(LFCLKSRC, 2);
    mcu.set(LFCLKSTART, 1);
    wait(&mut mcu, Time::from_us(400));
    mcu.reset(Reset::Software).unwrap();
    let state = [HFCLKRUN, HFCLKSTAT, HFCLKSTARTED, LFCLKRUN, LFCLKSTAT, LFCLKSRC];
    assert_eq!(state.map(|register| mcu.get(register)), [0, RUNNING, 0, 0, 0, 0]);
}
