//! The beeper on an STM8S103F3 at the 2 MHz of reset, on PD4, which
//! PD_CR1 makes push-pull. DS6120 rev 15 table 6.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_loader::parse_ihex;

use crate::Description;
use crate::chip::{Config, Standalone};
use crate::halt::tests::{fault_by, read, run, unmodelled_in};
use crate::{stm8s103, stm8s105};

/// The LSI's start-up time, the only one the datasheets give: DS6120 rev 15
/// table 35.
const LSI_START_UP: Time = Time::from_us(7);

/// Makes PD4 push-pull and writes BEEP_CSR with what is at 0x0010, which
/// the test writes.
const BEEPS: &str = stm8_asm!("mov 0x5012, #0x10\n ld a, 0x0010\n ld 0x50F3, a\n loop: jra loop");

/// A chip from `config`, starting at once, running `hex`.
fn chip_with(config: Config, hex: &str) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// A chip of `device` with a typical LSI running [`BEEPS`], which writes
/// `csr`.
fn beeping(device: &'static Description, csr: u8) -> Standalone {
    let mut mcu = chip_with(Config::new(device), BEEPS);
    mcu.write(0x0010, Size::Byte, csr.into()).unwrap();
    mcu
}

/// When the pin `name` went to `level`.
fn times(mcu: &Standalone, name: &str, level: Level) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pin(name).unwrap());
    history.iter().filter(|&&(_, at)| at == level).map(|&(time, _)| time).collect()
}

/// Whether every period from one rise of PD4 to the next is `period`, and
/// PD4 high for half of it, from when the beeper first drives it low, after
/// the pull-up. The LSI's edges are at whole picoseconds, so each time may be
/// one off.
fn beeps_at(mcu: &Standalone, period: Time) -> bool {
    let falls = times(mcu, "PD4", Level::Low);
    let Some(&start) = falls.first() else { return false };
    let rises = times(mcu, "PD4", Level::High);
    let rises: Vec<_> = rises.into_iter().filter(|&rise| rise > start).collect();
    let near = |time: Time, expected: Time| time.as_ps().abs_diff(expected.as_ps()) <= 1;
    let periods = rises.windows(2).all(|pair| near(pair[1] - pair[0], period));
    let half = Time::from_ps(period.as_ps() / 2);
    let highs = rises.iter().filter_map(|&rise| Some(*falls.iter().find(|&&f| f > rise)? - rise));
    rises.len() > 3 && periods && highs.into_iter().all(|high| near(high, half))
}

/// RM0016 rev 14 section 13.3.1: BEEPSEL 00 gives fLS / (8 × BEEPDIV), 01
/// fLS / (4 × BEEPDIV) and 1x fLS / (2 × BEEPDIV), and BEEPDIV 0x0E is 16:
/// 1, 2 and 4 kHz at 128 kHz, as section 13.1 has them.
#[test]
fn the_beeper_drives_1_2_and_4_khz_from_a_128_khz_lsi() {
    for (csr, us) in [(0x2E, 1_000), (0x6E, 500), (0xAE, 250), (0xEE, 250)] {
        let mut mcu = beeping(stm8s103::device(), csr);
        run(&mut mcu, Time::from_ms(10));
        assert!(beeps_at(&mcu, Time::from_us(us)), "BEEP_CSR {csr:#x}");
    }
}

/// RM0016 rev 14 section 13.3.1 and figure 26: the beeper counts the LSI, not
/// fMASTER, so PD4 changes at the LSI's edges, between the cycles of 500 ns.
/// BEEPSEL 11 and BEEPDIV 2 change it every 2 periods of 128 kHz, 15.625 µs,
/// from the LSI's first edge, 7 µs after BEEPEN starts it. Section 11.8.1:
/// the port passes the output on by "a direct path".
#[test]
fn the_output_changes_at_the_lsis_edges_between_those_of_fmaster() {
    let mut mcu = beeping(stm8s103::device(), 0xE0);
    run(&mut mcu, Time::from_us(200));
    let history = mcu.nets().history(mcu.pin("PD4").unwrap());
    let changes: Vec<_> = history.iter().skip_while(|&&(_, at)| at != Level::Low).collect();
    let (started, _) = *changes[0];
    let ready = started + LSI_START_UP;
    for (k, &&(time, level)) in (1..).zip(&changes[1..]) {
        assert_eq!(time, ready + Time::from_ns(k * 15_625), "change {k}");
        assert_eq!(level, if k % 2 == 1 { Level::High } else { Level::Low }, "change {k}");
    }
    assert!(changes.len() > 10);
}

/// RM0016 rev 14 section 13.2.2: with A and x the integer and fractional
/// parts of fLS / 8 in kHz, BEEPDIV is A - 2 when x is at most A / (1 +
/// 2A), else A - 1. At 110 kHz, fLS / 8 is 13.75, which gives 12, a
/// BEEPDIV of 14 and 0.98 kHz with BEEPSEL 00.
#[test]
fn the_calibration_of_section_13_2_2_gives_about_1_khz() {
    let config = Config::new(stm8s103::device()).param("fLSI", "110 kHz").unwrap();
    let mut mcu = chip_with(config, BEEPS);
    mcu.write(0x0010, Size::Byte, 0x20 | 12).unwrap();
    run(&mut mcu, Time::from_ms(10));
    assert!(beeps_at(&mcu, Time::from_ps(8 * 14 * 1_000_000_000_000 / 110_000)));
}

/// RM0016 rev 14 section 13.2.1: BEEPEN enables "the LS clock source", and
/// clearing it stops the beeper, which leaves PD4 to the port: an input
/// with its pull-up.
#[test]
fn clearing_beepen_stops_the_beeper() {
    let mut mcu = chip_with(
        Config::new(stm8s103::device()),
        stm8_asm!(
            "mov 0x5012, #0x10\n mov 0x50F3, #0x2E\n ldw x, #2000\n wait: decw x\n jrne wait\n\
             mov 0x50F3, #0x0E\n loop: jra loop"
        ),
    );
    run(&mut mcu, Time::from_ms(10));
    let rises = times(&mcu, "PD4", Level::High);
    assert!(rises.len() >= 2, "{rises:?}");
    assert!(rises.iter().all(|&rise| rise < Time::from_ms(5)), "{rises:?}");
    assert_eq!(mcu.nets().level(mcu.pin("PD4").unwrap()), Level::High);
}

/// A write of BEEPSEL while the beeper runs changes its frequency, from
/// 1 kHz to 2 kHz.
#[test]
fn a_new_beepsel_changes_the_frequency() {
    let mut mcu = chip_with(
        Config::new(stm8s103::device()),
        stm8_asm!(
            "mov 0x5012, #0x10\n mov 0x50F3, #0x2E\n ldw x, #2000\n wait: decw x\n jrne wait\n\
             mov 0x50F3, #0x6E\n loop: jra loop"
        ),
    );
    run(&mut mcu, Time::from_ms(10));
    // The first rise is the pull-up's.
    let rises = &times(&mcu, "PD4", Level::High)[1..];
    let (first, last) = (rises[1] - rises[0], rises[rises.len() - 1] - rises[rises.len() - 2]);
    assert_eq!((first, last), (Time::from_ms(1), Time::from_us(500)));
}

/// RM0016 rev 14 table 20 note 2: "If activated, BEEP or IWDG stay switched
/// on", in Halt mode too.
#[test]
fn the_beeper_runs_on_in_halt_mode() {
    let mut mcu = chip_with(
        Config::new(stm8s103::device()),
        stm8_asm!("mov 0x5012, #0x10\n mov 0x50F3, #0x2E\n halt"),
    );
    run(&mut mcu, Time::from_ms(10));
    assert!(beeps_at(&mcu, Time::from_ms(1)));
    assert!(times(&mcu, "PD4", Level::High).len() >= 9);
}

/// RM0016 rev 14 section 13.3.1: BEEP_CSR "must not be kept at its reset
/// value (0x1F)", and section 13.2.1: "The prescaler counter starts to
/// count only if BEEPDIV\[4:0\] value is different from its reset value".
#[test]
fn beepen_with_beepdiv_at_its_reset_value_faults() {
    let mut mcu = beeping(stm8s103::device(), 0x3F);
    let what = "BEEP_CSR.BEEPEN with BEEPDIV at its reset value, which \"must not be kept\" \
                (RM0016 rev 14 section 13.3.1)";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("BEEP", what));
}

/// DS5855 rev 16 table 5 and section 4.9: the STM8S105 has BEEP on PD4
/// only with AFR7 set in OPT2, table 13.
#[test]
fn the_stm8s105_beeps_on_pd4_only_with_afr7() {
    let mut mcu = beeping(stm8s105::device(), 0x2E);
    let what = "the beeper enabled with BEEP on no pin, as the AFR bits of OPT2 have it";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("BEEP", what));

    let mut mcu = beeping(stm8s105::device(), 0x2E);
    // OPT2 and NOPT2, DS5855 rev 16 table 12.
    mcu.write(0x4803, Size::Byte, 0x80).unwrap();
    mcu.write(0x4804, Size::Byte, 0x7F).unwrap();
    run(&mut mcu, Time::from_ms(10));
    assert!(beeps_at(&mcu, Time::from_ms(1)));
}

/// DS6120 rev 15 table 6: PD4 carries TIM2_CH1 and BEEP, and RM0016 does
/// not say which wins when both drive it. TIM2's channel 1 forced inactive,
/// OC1M = 100 with CC1E (RM0016 rev 14 sections 18.6.8 and 18.6.11).
#[test]
fn tim2_ch1_and_beep_on_pd4_at_once_fault() {
    let mut mcu = chip_with(
        Config::new(stm8s103::device()),
        stm8_asm!(
            "mov 0x5012, #0x10\n mov 0x5307, #0x40\n mov 0x530A, #0x01\n mov 0x50F3, #0x2E\n\
             loop: jra loop"
        ),
    );
    let fault = unmodelled_in("PD", "two peripheral outputs on one pin");
    assert_eq!(fault_by(&mut mcu, Time::from_ms(2)), fault);
}

/// RM0016 rev 14 table 27: BEEP_CSR resets to 0x1F, and every bit can be
/// written.
#[test]
fn beep_csr_resets_to_0x1f() {
    let mut mcu = chip_with(Config::new(stm8s103::device()), stm8_asm!("loop: jra loop"));
    run(&mut mcu, Time::from_us(10));
    assert_eq!(read(&mut mcu, 0x50F3), 0x1F);
    mcu.write(0x50F3, Size::Byte, 0xCE).unwrap();
    assert_eq!(read(&mut mcu, 0x50F3), 0xCE);
}
