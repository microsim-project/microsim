//! The GPIOTE. 4413_417 v1.11 section 6.10.

use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, idle, level, until, wait};

const GPIOTE: u32 = 0x4000_6000;
const OUT: u32 = GPIOTE;
const SET: u32 = GPIOTE + 0x030;
const CLR: u32 = GPIOTE + 0x060;
const IN: u32 = GPIOTE + 0x100;
const PORT: u32 = GPIOTE + 0x17C;
const INTENSET: u32 = GPIOTE + 0x304;
const CONFIG: u32 = GPIOTE + 0x510;
const IRQ: u32 = 6;

/// CONFIG.
const EVENT: u32 = 1;
const TASK: u32 = 3;
const NONE: u32 = 0;
const LO_TO_HI: u32 = 1 << 16;
const HI_TO_LO: u32 = 2 << 16;
const TOGGLE: u32 = 3 << 16;
const OUTINIT: u32 = 1 << 20;

const fn psel(pin: u32) -> u32 {
    pin << 8
}

const P0: u32 = 0x5000_0000;
const P1: u32 = 0x5000_0300;
const OUTSET: u32 = 0x508;
const DIRSET: u32 = 0x518;
const LATCH: u32 = 0x520;
const DETECTMODE: u32 = 0x524;

const fn cnf(n: u32) -> u32 {
    0x700 + 4 * n
}

const SENSE_HIGH: u32 = 2 << 16;

const PPI: u32 = 0x4001_F000;

/// A chip with channel 2 in event mode on P0.13, which a test bench drives low.
fn waiting(polarity: u32) -> (Standalone, DriverId) {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P0.13");
    mcu.sim.drive(pin, Drive::Low);
    mcu.set(P0 + cnf(13), 0);
    mcu.set(CONFIG + 8, EVENT | psel(13) | polarity);
    (mcu, pin)
}

/// Drive the pin, and return whether the event of channel 2 has come. Clears
/// it.
fn event(mcu: &mut Standalone, pin: DriverId, drive: Drive) -> bool {
    mcu.sim.drive(pin, drive);
    wait(mcu, Time::from_us(2));
    let came = mcu.get(IN + 8) == 1;
    mcu.set(IN + 8, 0);
    came
}

/// Section 6.10.4.36: LoToHi, HiToLo, Toggle and None.
#[test]
fn an_event_comes_with_the_edges_that_polarity_names() {
    for (polarity, rising, falling) in [
        (LO_TO_HI, true, false),
        (HI_TO_LO, false, true),
        (TOGGLE, true, true),
        (NONE, false, false),
    ] {
        let (mut mcu, pin) = waiting(polarity);
        assert!(!event(&mut mcu, pin, Drive::Low));
        for _ in 0..2 {
            assert_eq!(event(&mut mcu, pin, Drive::High), rising, "{polarity:#x}");
            assert_eq!(event(&mut mcu, pin, Drive::Low), falling, "{polarity:#x}");
        }
    }
}

#[test]
fn each_channel_has_its_event_and_interrupt() {
    for n in 0..8 {
        let mut mcu = idle();
        let pin = bench(&mut mcu, "P1.09");
        mcu.sim.drive(pin, Drive::High);
        mcu.set(P1 + cnf(9), 0);
        mcu.set(CONFIG + 4 * n, EVENT | psel(32 + 9) | HI_TO_LO);
        mcu.set(INTENSET, 1 << n);
        assert!(!mcu.requested(IRQ));
        mcu.sim.drive(pin, Drive::Low);
        wait(&mut mcu, Time::from_us(1));
        let events: Vec<_> = (0..8).map(|n| mcu.get(IN + 4 * n)).collect();
        assert_eq!(events, (0..8).map(|other| u32::from(other == n)).collect::<Vec<_>>());
        assert!(mcu.requested(IRQ));
    }
}

/// "the pin specified by CONFIG.PSEL will be configured as an input, overriding
/// the DIR setting in GPIO."
#[test]
fn a_pin_in_event_mode_is_an_input() {
    let mut mcu = idle();
    mcu.set(P0 + OUTSET, 1 << 13);
    // An output with a pull-down.
    mcu.set(P0 + cnf(13), 1 | 1 << 2);
    assert_eq!(level(&mcu, "P0.13"), Level::High);
    mcu.set(CONFIG, EVENT | psel(13) | LO_TO_HI);
    assert_eq!(level(&mcu, "P0.13"), Level::Low);
    mcu.set(CONFIG, 0);
    assert_eq!(level(&mcu, "P0.13"), Level::High);
}

/// "The SET task will set the pin selected in GPIOTE.CONFIG[n].PSEL to high.
/// The CLR task will set the pin low."
#[test]
fn set_and_clr_drive_the_pin() {
    for n in 0..8 {
        let mut mcu = idle();
        mcu.set(CONFIG + 4 * n, TASK | psel(32 + 4));
        assert_eq!(level(&mcu, "P1.04"), Level::Low);
        mcu.set(SET + 4 * n, 1);
        assert_eq!(level(&mcu, "P1.04"), Level::High);
        mcu.set(CLR + 4 * n, 1);
        assert_eq!(level(&mcu, "P1.04"), Level::Low);
    }
}

/// Section 6.10.4.36: "Operation to be performed on output when OUT[n] task is
/// triggered."
#[test]
fn out_does_what_polarity_says() {
    use Level::{High, Low};
    for (polarity, levels) in [
        (NONE, [Low, Low, High, High]),
        (LO_TO_HI, [High, High, High, High]),
        (HI_TO_LO, [Low, Low, Low, Low]),
        (TOGGLE, [High, Low, Low, High]),
    ] {
        let mut seen = Vec::new();
        for init in [0, OUTINIT] {
            let mut mcu = idle();
            mcu.set(CONFIG, TASK | psel(13) | polarity | init);
            for _ in 0..2 {
                mcu.set(OUT, 1);
                wait(&mut mcu, Time::from_us(1));
                seen.push(level(&mcu, "P0.13"));
            }
        }
        assert_eq!(seen, levels, "{polarity:#x}");
    }
}

/// "The pin's output value, as specified in the GPIO, will be ignored as long
/// as the pin is controlled by GPIOTE. [...] When the GPIOTE is disconnected
/// from a pin, the associated pin gets the output and configuration values
/// specified in the GPIO module".
#[test]
fn a_pin_in_task_mode_is_no_longer_the_gpios() {
    let mut mcu = idle();
    mcu.set(P0 + DIRSET, 1 << 13);
    mcu.set(CONFIG, TASK | psel(13) | OUTINIT);
    assert_eq!(level(&mcu, "P0.13"), Level::High);
    mcu.set(CLR, 1);
    mcu.set(P0 + OUTSET, 1 << 13);
    assert_eq!(level(&mcu, "P0.13"), Level::Low);
    mcu.set(CONFIG, psel(13));
    assert_eq!(level(&mcu, "P0.13"), Level::High);
}

/// "MODE=Disabled": "Pin specified by PSEL will not be acquired by the GPIOTE
/// module."
#[test]
fn a_task_of_a_disabled_channel_does_nothing() {
    let mut mcu = idle();
    mcu.set(P0 + DIRSET, 1 << 13);
    mcu.set(CONFIG, psel(13));
    mcu.set(SET, 1);
    assert_eq!(level(&mcu, "P0.13"), Level::Low);
}

/// Table 20: of tasks at the same time, OUT has priority over CLR, and CLR over
/// SET. "a CLR or SET task occurring at the exact same time as OUT will end up
/// with no change on the pin", if POLARITY is None.
#[test]
fn conflicting_tasks_have_priorities() {
    for (tasks, polarity, high) in [
        ([SET, CLR], TOGGLE, false),
        ([CLR, SET], TOGGLE, false),
        ([OUT, SET], HI_TO_LO, false),
        ([SET, OUT], TOGGLE, true),
        ([CLR, OUT], TOGGLE, true),
        ([OUT, CLR], LO_TO_HI, true),
        ([SET, OUT], NONE, false),
        ([OUT, SET], NONE, false),
    ] {
        let mut mcu = idle();
        mcu.set(CONFIG, TASK | psel(13) | polarity);
        // A channel of the PPI from EGU0's first event to both.
        mcu.set(PPI + 0x510, 0x4001_4100);
        mcu.set(PPI + 0x514, tasks[0]);
        mcu.set(PPI + 0x910, tasks[1]);
        mcu.set(PPI + 0x504, 1);
        mcu.set(0x4001_4000, 1);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(level(&mcu, "P0.13") == Level::High, high, "{tasks:x?} {polarity:#x}");
    }
}

/// An edge that toggles another pin through the PPI: the event a cycle after
/// the edge, and the task at the next edge of the 16 MHz clock.
#[test]
fn a_pin_can_follow_another_through_the_ppi() {
    let (mut mcu, pin) = waiting(TOGGLE);
    mcu.set(CONFIG, TASK | psel(14) | TOGGLE);
    mcu.set(PPI + 0x510, IN + 8);
    mcu.set(PPI + 0x514, OUT);
    mcu.set(PPI + 0x504, 1);
    for high in [true, false] {
        mcu.sim.drive(pin, if high { Drive::High } else { Drive::Low });
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(level(&mcu, "P0.14") == Level::High, high);
    }
}

/// A pin in event mode whose input buffer is disconnected. The document says
/// only that the GPIO needs it for IN and SENSE (section 6.9.1). On an
/// nRF52840-QIAA-D the events came, and IN read the pin.
#[test]
fn an_edge_without_the_input_buffer_gives_its_event_and_a_finding() {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P0.13");
    mcu.sim.drive(pin, Drive::Low);
    mcu.set(CONFIG, EVENT | psel(13) | TOGGLE);
    wait(&mut mcu, Time::from_us(1));
    mcu.sim.drive(pin, Drive::High);
    mcu.sim.allow(FindingKind::Undocumented);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!([mcu.get(IN), mcu.get(P0 + 0x510)], [1, 1 << 13]);
    assert_eq!(mcu.sim.findings()[0].by, "the GPIOTE with a pin without its input buffer");
}

/// "A pin can only be assigned to one GPIOTE channel at a time. Failing to do
/// so may result in unpredictable behavior."
#[test]
fn two_channels_with_a_pin_are_a_fault() {
    let mut mcu = idle();
    mcu.set(CONFIG, TASK | psel(13));
    let text = mcu.try_set(CONFIG + 4, TASK | psel(13)).unwrap_err().to_string();
    assert!(text.contains("GPIOTE: a pin of two channels"), "{text}");
    let mut mcu = idle();
    mcu.set(CONFIG, TASK | psel(13));
    mcu.set(CONFIG, psel(13));
    mcu.set(CONFIG + 4, TASK | psel(13));
}

#[test]
fn a_reserved_value_of_config_is_a_fault() {
    for (value, why) in [
        (2, "a reserved value of CONFIG"),
        (1 << 2, "a reserved value of CONFIG"),
        (1 << 21, "a reserved value of CONFIG"),
        // P1 has 16 pins (section 6.9.2).
        (EVENT | psel(48), "a pin that the ports do not have"),
    ] {
        let text = idle().try_set(CONFIG, value).unwrap_err().to_string();
        assert!(text.contains(why), "{text}");
    }
}

/// 4413_679 v1.4 section 3.11.
#[test]
fn the_workaround_for_erratum_155_can_be_written() {
    let mut mcu = idle();
    for n in 0..8 {
        mcu.set(GPIOTE + 0x600 + 4 * n, 1);
        mcu.set(GPIOTE + 0x600 + 4 * n, 0);
    }
    assert!(mcu.try_set(GPIOTE + 0x620, 1).is_err());
}

/// A chip that senses a high level on P0.13 and P0.14, which test benches drive
/// low.
fn sensing(detectmode: u32) -> (Standalone, [DriverId; 2]) {
    let mut mcu = idle();
    let pins = ["P0.13", "P0.14"].map(|pad| bench(&mut mcu, pad));
    pins.iter().for_each(|&pin| mcu.sim.drive(pin, Drive::Low));
    mcu.set(P0 + DETECTMODE, detectmode);
    mcu.set(P0 + cnf(13), SENSE_HIGH);
    mcu.set(P0 + cnf(14), SENSE_HIGH);
    mcu.set(INTENSET, 1 << 31);
    (mcu, pins)
}

/// Whether PORT comes as `pin` is driven. Clears it.
fn port(mcu: &mut Standalone, pin: DriverId, drive: Drive) -> bool {
    mcu.sim.drive(pin, drive);
    wait(mcu, Time::from_us(1));
    let came = mcu.get(PORT) == 1;
    assert_eq!(mcu.requested(IRQ), came);
    mcu.set(PORT, 0);
    came
}

/// Section 6.10.2: "PORT is an event that can be generated from multiple input
/// pins using the GPIO DETECT signal. The event will be generated on the rising
/// edge of the DETECT signal." Figure 50 has it stay high while any pin's is.
#[test]
fn port_comes_as_the_first_pin_meets_its_level() {
    let (mut mcu, [one, two]) = sensing(0);
    assert!(port(&mut mcu, one, Drive::High));
    assert!(!port(&mut mcu, two, Drive::High));
    assert!(!port(&mut mcu, one, Drive::Low));
    assert!(!port(&mut mcu, two, Drive::Low));
    assert!(port(&mut mcu, two, Drive::High));
}

/// The document does not say how the signals of the ports make one event. On an
/// nRF52840-QIAA-D PORT did not come for a pin of P1 while one of P0 was at its
/// level.
#[test]
fn port_does_not_come_for_a_port_while_the_others_signal_is_high() {
    let (mut mcu, [one, _]) = sensing(0);
    let other = bench(&mut mcu, "P1.01");
    mcu.sim.drive(other, Drive::Low);
    mcu.set(P1 + cnf(1), SENSE_HIGH);
    assert!(port(&mut mcu, one, Drive::High));
    assert!(!port(&mut mcu, other, Drive::High));
    assert!(!port(&mut mcu, one, Drive::Low));
    assert!(!port(&mut mcu, one, Drive::High));
    assert!(!port(&mut mcu, other, Drive::Low));
    assert!(!port(&mut mcu, one, Drive::Low));
    assert!(port(&mut mcu, other, Drive::High));
}

/// The document does not say how long a pulse has to be. On an nRF52840-QIAA-D
/// one of a cycle of the CPU set LATCH but gave no PORT, and one of two cycles
/// gave both.
#[test]
fn a_pulse_of_one_cycle_is_latched_without_a_port_event() {
    for (cycles, event) in [(1, 0), (2, 1), (4, 1)] {
        let (mut mcu, [pin, _]) = sensing(0);
        wait(&mut mcu, Time::from_us(1));
        let start = mcu.cycles() + 100;
        for (cycle, drive) in [(start, Drive::High), (start + cycles, Drive::Low)] {
            let at = mcu.time_of_cycle(cycle);
            mcu.driver_schedule(pin, drive, at);
        }
        wait(&mut mcu, Time::from_us(3));
        assert_eq!([mcu.get(P0 + LATCH), mcu.get(PORT)], [1 << 13, event], "{cycles}");
    }
}

/// Figure 50, with DETECTMODE as LDETECT: the signal stays high until LATCH is
/// cleared.
#[test]
fn port_comes_again_once_the_latch_was_cleared() {
    let (mut mcu, [one, two]) = sensing(1);
    assert!(port(&mut mcu, one, Drive::High));
    assert!(!port(&mut mcu, one, Drive::Low));
    assert!(!port(&mut mcu, two, Drive::High));
    assert!(!port(&mut mcu, two, Drive::Low));
    // "If one or more bits in the LATCH register are 1 after the CPU has
    // performed a clear operation on the LATCH register, a rising edge will be
    // generated on the LDETECT signal."
    mcu.set(P0 + LATCH, 1 << 13);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(PORT), 1);
    mcu.set(PORT, 0);
    mcu.set(P0 + LATCH, 1 << 14);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(PORT), 0);
    assert!(port(&mut mcu, one, Drive::High));
}

/// "If the SENSE condition configured in the PIN_CNF registers is met when the
/// sense mechanism is enabled, the DETECT signal will immediately go high. A
/// PORT event is triggered if the DETECT signal was low before" (section
/// 6.9.1).
#[test]
fn port_comes_as_a_pin_at_its_level_is_sensed() {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P1.01");
    mcu.sim.drive(pin, Drive::High);
    mcu.set(P1 + cnf(1), SENSE_HIGH);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(PORT), 1);
}

#[test]
fn a_reset_gives_the_pins_back() {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P0.13");
    mcu.set(CONFIG, TASK | psel(13) | OUTINIT);
    mcu.reset(Reset::Software).unwrap();
    mcu.sim.drive(pin, Drive::Low);
    let cycle = mcu.cycles() + 100;
    until(&mut mcu, cycle);
    assert_eq!(level(&mcu, "P0.13"), Level::Low);
    assert_eq!(mcu.get(CONFIG), 0);
}
