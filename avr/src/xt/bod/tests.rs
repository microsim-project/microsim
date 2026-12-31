//! The brown-out detector's registers and the voltage level monitor of an
//! ATtiny1614. Its level is 2.6 V, with LVL = 2. Section numbers are
//! DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

use crate::xt::chip::Config;
use crate::xt::testing::{Bench, assert_fault, config, of_u1};

const CTRLA: u32 = 0x80;
const CTRLB: u32 = 0x81;
const VLMCTRLA: u32 = 0x88;
const INTCTRL: u32 = 0x89;
const INTFLAGS: u32 = 0x8A;
const STATUS: u32 = 0x8B;

/// With the detector as ACTIVE and SLEEP say.
fn detecting(active: u8, sleep: u8) -> Config {
    let config = config().fuse("ACTIVE", active).fuse("SLEEP", sleep);
    config.fuse("LVL", 2).fuse("SUT", 0)
}

/// A chip that never idles, at 3.3 V.
fn chip(config: Config) -> Bench {
    let mut mcu =
        Bench::with(config, avr_asm!(mcu = "attiny1614", "loop: sts 0x3800, r0\n rjmp loop"));
    mcu.volts_set(3.3);
    mcu.run_for(100);
    mcu
}

/// Section 17.5.1: CTRLA and CTRLB have what the fuses say.
#[test]
fn the_registers_start_as_the_fuses_say() {
    let mut mcu = chip(detecting(1, 1).fuse("SAMPFREQ", 1));
    assert_eq!((mcu.get(CTRLA), mcu.get(CTRLB)), (0x15, 0x02));
    mcu.put(CTRLB, 7).unwrap();
    mcu.put(CTRLA, 0x0C).unwrap();
    assert_eq!((mcu.get(CTRLA), mcu.get(CTRLB)), (0x14, 0x02));
}

/// Table 36-11: the monitor's levels are 4, 13 and 25 % above the detector's,
/// here 2.70, 2.94 and 3.25 V. Section 17.5.6: VLMS says that VDD is below.
#[test]
fn the_status_compares_the_supply_with_the_monitors_level() {
    for (volts, expected) in [(3.3, [0, 0, 0]), (3.0, [0, 0, 1]), (2.8, [0, 1, 1])] {
        let mut mcu = chip(detecting(1, 0));
        mcu.volts_set(volts);
        mcu.run_for(10);
        let read = [0, 1, 2].map(|level| {
            mcu.put(VLMCTRLA, level).unwrap();
            mcu.get(STATUS)
        });
        assert_eq!(read, expected, "{volts} V");
    }
}

/// Section 17.5.4: VLMCFG selects a crossing from above, from below or both.
#[test]
fn a_crossing_of_the_level_requests_an_interrupt_as_vlmcfg_says() {
    for (vlmcfg, fall, rise) in [(0, 1, 0), (1, 0, 1), (2, 1, 1)] {
        let mut mcu = chip(detecting(1, 0));
        mcu.put(VLMCTRLA, 1).unwrap();
        mcu.put(INTFLAGS, 1).unwrap();
        mcu.put(INTCTRL, vlmcfg << 1 | 1).unwrap();
        for (volts, expected) in [(2.8, fall), (3.3, rise)] {
            mcu.volts_set(volts);
            mcu.run_for(10);
            assert_eq!(mcu.get(INTFLAGS), expected, "VLMCFG {vlmcfg}, {volts} V");
            // VLM is vector 2: table 7-2.
            let cycle = mcu.cycles();
            assert_eq!(mcu.chip.io.interrupts(cycle).low() >> 2 & 1, expected.into());
            mcu.put(INTFLAGS, 1).unwrap();
        }
    }
}

/// Sections 17.3.1 and 17.5.5 differ on whether the flag needs VLMIE.
#[test]
fn the_flag_of_a_crossing_without_the_interrupt_enabled_faults() {
    let mut mcu = chip(detecting(1, 0));
    mcu.volts_set(2.65);
    mcu.run_for(10);
    assert_fault(&mcu.put(INTCTRL, 1).unwrap_err(), "BOD", "VLMIE clear");
}

/// Section 17.5.6: VLMS "is only valid when the BOD is enabled".
#[test]
fn the_status_faults_while_the_detector_is_disabled() {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "lds r16, BOD_STATUS\n rjmp .-2"));
    assert_fault(&mcu.fault(), "BOD", "VLMS");
}

#[test]
fn a_setting_without_a_model_faults() {
    for (register, value, text) in
        [(CTRLA, 2, "sampled"), (VLMCTRLA, 3, "reserved level"), (INTCTRL, 6, "reserved trigger")]
    {
        assert_fault(&chip(detecting(1, 0)).put(register, value).unwrap_err(), "BOD", text);
    }
    assert_fault(&chip(detecting(0, 0)).put(CTRLA, 1).unwrap_err(), "BOD", "sleep alone");
}

/// Section 17.5.1: SLEEP says what the detector does in standby and power-down
/// mode: at 0 it is off, and at 1 it goes on.
#[test]
fn the_detector_resets_a_sleeping_chip_only_if_it_runs_there() {
    for (sleep, resets) in [(0, false), (1, true)] {
        let program =
            avr_asm!(mcu = "attiny1614", "ldi r16, 5\n sts SLPCTRL_CTRLA, r16\n sleep\n rjmp .-2");
        let mut mcu = Bench::with(detecting(1, sleep), program);
        mcu.run_for(100);
        assert!(mcu.sleeps());
        mcu.volts_set(2.4);
        let deadline = mcu.now() + Time::from_ms(1);
        assert!(mcu.advance_to(deadline).is_ok());
        assert_eq!(mcu.chip.held_in_reset(), resets, "SLEEP {sleep}");
    }
}

/// Section 17.5.1: with ACTIVE at 1 the chip runs on without the detector as it
/// wakes, for the 40 us that this takes to start (table 36-10).
#[test]
fn a_chip_that_does_not_wait_wakes_before_the_detector() {
    let mut mcu = Bench::with(
        detecting(1, 0),
        avr_asm!(
            mcu = "attiny1614",
            "
                jmp start
                .org 12
                sbi VPORTB_OUT, 0
                rjmp .-2
                .org 0x80
            start:
                ldi r16, 1
                sts PORTA_PIN2CTRL, r16
                out VPORTB_DIR, r16
                ldi r16, 5
                sts SLPCTRL_CTRLA, r16
                sei
                sleep
            "
        ),
    );
    mcu.pin("PA2", Drive::Low);
    mcu.run_to(100);
    let woken = mcu.now();
    mcu.pin("PA2", Drive::High);
    assert!(mcu.advance_to(woken + Time::from_us(20)).is_ok());
    assert_eq!(mcu.level("PB0"), Level::High);
    mcu.volts_set(2.4);
    assert!(mcu.advance_to(woken + Time::from_us(45)).is_ok());
    assert!(!mcu.chip.held_in_reset());
    assert!(mcu.advance_to(woken + Time::from_us(80)).is_ok());
    assert!(mcu.chip.held_in_reset());
}

/// Table 12-1 and section 12.3.1 differ on whether another reset than a
/// power-on reset loads SLEEP from the fuse again.
#[test]
fn a_changed_sleep_setting_is_in_doubt_after_a_reset() {
    let mut mcu = chip(detecting(1, 0));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.get(CTRLA), 0x04);
    mcu.put(CTRLA, 1).unwrap();
    mcu.reset(Reset::External).unwrap();
    let fault = mcu.read(CTRLA, Size::Byte).unwrap_err();
    assert_fault(&of_u1(fault), "BOD", "table 12-1");
    mcu.put(CTRLA, 1).unwrap();
    assert_eq!(mcu.get(CTRLA), 0x05);
}
