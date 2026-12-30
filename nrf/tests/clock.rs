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
const HFCLKSTARTED: u32 = CLOCK + 0x100;
const LFCLKSTARTED: u32 = CLOCK + 0x104;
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
    let mut mcu = idle();
    mcu.set(LFCLKSTART, 1);
    refuses(&mut mcu, LFCLKSTOP, 1, "LFCLKSTOP before the LFCLK runs");
    let mut mcu = idle();
    mcu.set(LFCLKSTART, 1);
    refuses(&mut mcu, LFCLKSRC, 1, "a write of LFCLKSRC while the LFCLK is started");
    // Table 8: "DO NOT USE".
    for source in [1 << 16, 1 << 17, 1 | 1 << 16, 2 | 1 << 16, 2 | 1 << 17] {
        let mut mcu = idle();
        mcu.set(LFCLKSRC, source);
        refuses(&mut mcu, LFCLKSTART, 1, "an LFCLKSRC that table 8 says not to use");
    }
}

/// TASKS_CAL, and the events of the calibration and its timer.
#[test]
fn the_calibration_of_the_lfrc_is_a_fault() {
    refuses(&mut idle(), CLOCK + 0x010, 1, "TASKS_CAL is not modelled yet");
    refuses(&mut idle(), INTENSET, 1 << 3, "the interrupt of an event without a model");
    let text = idle().try_get(CLOCK + 0x10C).unwrap_err().to_string();
    assert!(text.contains("EVENTS_DONE is not modelled yet"), "{text}");
    // Firmware clears them after a reset, for erratum 36.
    idle().set(CLOCK + 0x10C, 0);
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
