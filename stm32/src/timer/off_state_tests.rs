//! The idle levels of the outputs after a break, and LOCK, on TIM1 of the bench
//! of `tim1_tests.rs`. HCLK is the timer clock, so a DTG of 4 is 4 cycles.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

use super::tim1_tests::{Bench, bench, refused};
use super::*;

const L: Level = Level::Low;
const H: Level = Level::High;

/// Channels 1 to 3 at OCxREF = 1 with both outputs enabled, a dead-time of 4,
/// `on` in TIM1_BDTR and MOE set, with BKIN and BKIN2 high.
fn running(cr2: u32, ccer: u32, on: u32) -> Bench {
    let mut b = bench();
    b.drive_break(0, Drive::High, 20).drive_break(1, Drive::High, 20).at(30);
    let active = oc1m(mode::FORCE_ACTIVE);
    b.set(reg::CCMR1, active | active << 8).set(reg::CCMR2, active | active << 8);
    b.set(reg::CR2, cr2).set(reg::CCER, ccer).set(reg::BDTR, MOE | OSSI | OSSR | 4 | on).at(60);
    b
}

/// Channel 1's pair at `cycle`.
fn pair(b: &mut Bench, cycle: u64) -> (Level, Level) {
    let (main, complement) = b.at(cycle).levels();
    (main[0], complement[0])
}

/// RM0490 rev 6 section 17.3.16: "The outputs are first put in inactive
/// state", then driven "with the level programmed in the OISx and OISxN bits
/// after a dead-time", which is "slightly longer than usual (around 2 ck_tim
/// clock cycles)". Figure 101 has the levels, also with CCxNE clear.
#[test]
fn a_break_has_the_idle_levels_follow_a_dead_time() {
    let both = CC1E | CC1NE;
    for (cr2, ccer, inactive, idle) in [
        (oisn(1), both, (L, L), (L, H)),
        (ois(1) | oisn(1), both | CC1NP, (L, H), (H, H)),
        (oisn(1), CC1E, (L, L), (L, H)),
        (ois(1), CC1E, (L, L), (H, L)),
        (0, both | CC1P, (H, L), (L, L)),
    ] {
        let case = format!("CR2 {cr2:#x}, CCER {ccer:#x}");
        let mut b = running(cr2, ccer, BKE);
        b.drive_break(0, Drive::Low, 100);
        assert_eq!(pair(&mut b, 100), inactive, "{case}");
        assert_eq!(pair(&mut b, 105), inactive, "{case}");
        assert_eq!(pair(&mut b, 106), idle, "{case}");
        assert_eq!(pair(&mut b, 200), idle, "{case}");
    }
}

/// RM0490 rev 6 section 17.3.16: "The OCx and OCxN outputs cannot be set both
/// to active level at a given time, whatever the OISx and OISxN values." The
/// last case of figure 101 has both inactive then.
#[test]
fn idle_levels_that_are_both_active_leave_both_outputs_inactive() {
    let mut b = running(ois(1) | oisn(1), CC1E | CC1NE, BKE);
    b.drive_break(0, Drive::Low, 100);
    assert_eq!(pair(&mut b, 200), (L, L));
    let mut b = running(0, CC1E | CC1NE | CC1P | CC1NP, BKE);
    b.drive_break(0, Drive::Low, 100);
    assert_eq!(pair(&mut b, 200), (H, H));
}

/// RM0490 rev 6 section 17.3.16: an output without a complementary one "is
/// driven with the level programmed in the OISx bit in the TIMx_CR2 register as
/// soon as MOE=0", as in the first four cases of figure 101.
#[test]
fn a_channel_without_a_complementary_output_is_idle_at_once() {
    for (cr2, polarity, idle) in [(ois(4), 0, H), (0, 0, L), (ois(4), ccp(4), H), (0, ccp(4), L)] {
        let mut b = running(cr2, cce(4) | polarity, BKE);
        b.drive_break(0, Drive::Low, 100);
        assert_eq!(b.at(100).level(4), idle, "OIS4 {cr2:#x}, CC4P {polarity:#x}");
    }
}

/// RM0490 rev 6 section 17.4.20: with OSSI set and MOE clear "due to a break
/// event or by a software write", the outputs "are first forced with their
/// inactive level then forced to their idle level after the deadtime".
/// Section 17.4.6: BG generates a break event.
#[test]
fn software_brings_the_idle_levels_too() {
    for (offset, value) in [(reg::BDTR, OSSI | OSSR | 4), (reg::EGR, BG)] {
        let mut b = running(oisn(1), CC1E | CC1NE, 0);
        b.at(100).set(offset, value);
        assert_eq!(pair(&mut b, 105), (L, L), "{offset:#x}");
        assert_eq!(pair(&mut b, 106), (L, H), "{offset:#x}");
    }
}

/// RM0490 rev 6 table 78 and figure 102: "BRK2 can only disable (inactive
/// state) the PWM outputs", and BRK after it brings the idle levels, after a
/// dead-time.
#[test]
fn break_2_holds_the_outputs_inactive_until_break_1() {
    let mut b = running(oisn(1), CC1E | CC1NE, BKE | BK2E);
    b.drive_break(1, Drive::Low, 100);
    assert_eq!(pair(&mut b, 100), (L, L));
    assert_eq!(pair(&mut b, 200), (L, L));
    b.drive_break(0, Drive::Low, 300);
    assert_eq!(pair(&mut b, 305), (L, L));
    assert_eq!(pair(&mut b, 306), (L, H));
    let mut b = running(oisn(1), CC1E | CC1NE, 0);
    b.at(100).set(reg::EGR, B2G);
    assert_eq!(pair(&mut b, 200), (L, L), "B2G");
}

/// RM0490 rev 6 table 78: with BRK active, the outputs go to the idle levels
/// whatever BRK2 is.
#[test]
fn break_1_has_priority_over_break_2() {
    let mut b = running(oisn(1), CC1E | CC1NE, BKE | BK2E);
    b.drive_break(0, Drive::Low, 100).drive_break(1, Drive::Low, 103);
    assert_eq!(pair(&mut b, 105), (L, L));
    assert_eq!(pair(&mut b, 106), (L, H));
    b.drive_break(1, Drive::High, 150).drive_break(1, Drive::Low, 160);
    assert_eq!(pair(&mut b, 200), (L, H));
}

/// RM0490 rev 6 section 17.3.16: with AOE set, MOE is set again at the next
/// update event, which ends the idle levels.
#[test]
fn aoe_ends_the_idle_levels() {
    let mut b = running(oisn(1), CC1E | CC1NE, BKE | AOE);
    b.drive_break(0, Drive::Low, 100).drive_break(0, Drive::High, 120);
    assert_eq!(pair(&mut b, 150), (L, H));
    b.set(reg::EGR, UG);
    assert_eq!(pair(&mut b, 151), (H, L));
}

/// RM0490 rev 6 section 17.3.16: "If the MOE is reset by the CPU while the AOE
/// bit is set, the outputs are in idle state and forced to inactive level", but
/// section 17.4.20 has them go to the idle level after any write that clears
/// MOE. They differ for an idle level that is active.
#[test]
fn clearing_moe_with_aoe_set_is_refused_for_an_active_idle_level() {
    let what = "an active timer idle level (OISx, OISxN) after clearing MOE with AOE set";
    let mut b = running(oisn(1), CC1E | CC1NE, AOE);
    assert_eq!(b.write(reg::BDTR, AOE | OSSI | OSSR), refused(what));
    let mut b = running(0, CC1E | CC1NE, AOE);
    assert_eq!(b.write(reg::BDTR, AOE | OSSI | OSSR), Ok(()));
    assert_eq!(pair(&mut b, 200), (L, L));
    assert_eq!(b.write(reg::CR2, ois(1)), refused(what));
    b.set(reg::EGR, BG).set(reg::CR2, ois(1));
    assert_eq!(pair(&mut b, 300), (H, L), "a break has no such difference");
}

/// LOCK at `level`, with `with` in TIM1_BDTR.
fn locked(level: u32, with: u32) -> Bench {
    let mut b = bench();
    b.set(reg::BDTR, level << 8 | with).at(50);
    b
}

/// RM0490 rev 6 section 17.4.20: "Once the TIMx_BDTR register has been written,
/// their content is frozen until the next reset", of LOCK, bits 9 and 8.
#[test]
fn lock_is_written_once() {
    for first in 0..4 {
        let mut b = locked(first, 0);
        for other in 0..4 {
            b.set(reg::BDTR, other << 8);
            assert_eq!(b.read(reg::BDTR), first << 8, "{first}, then {other}");
        }
    }
}

/// RM0490 rev 6 section 17.4.20: a reset ends the lock, here that of
/// RCC_APBRSTR2, bit 11.
#[test]
fn a_reset_of_the_timer_ends_the_lock() {
    let mut b = locked(3, 0);
    for value in [1 << 11, 0] {
        b.mcu.write(0x4002_1030, Size::Word, value).unwrap();
    }
    b.set(reg::BDTR, 0x55);
    assert_eq!(b.read(reg::BDTR), 0x55);
}

/// RM0490 rev 6 sections 17.4.2, 17.4.20, 17.4.26 and 17.4.27: LOCK level 1
/// protects DTG, the break's settings, AOE, the idle levels, TIM1_AF1 and
/// TIM1_AF2. MOE stays writable.
#[test]
fn lock_level_1_protects_the_dead_time_the_break_and_the_idle_levels() {
    let settings = DTG | BKP | AOE | BKF | BK2P | BK2F | BKBID | BK2BID;
    for level in 0..4 {
        let mut b = locked(level, OSSI | OSSR);
        b.set(reg::BDTR, settings | OSSI | OSSR).set(reg::CR2, ois(1) | oisn(3) | ois(6) | TI1S);
        b.set(reg::AF1, BKINP).set(reg::AF2, 0).at(100);
        let expected = if level == 0 {
            (settings, ois(1) | oisn(3) | ois(6), BKINP, 0)
        } else {
            (0, 0, BKINE, BK2INE)
        };
        let bdtr = b.read(reg::BDTR) & !(OSSI | OSSR | LOCK);
        let read = (bdtr, b.read(reg::CR2) & !TI1S, b.read(reg::AF1), b.read(reg::AF2));
        assert_eq!(read, expected, "level {level}");
        assert_eq!(b.read(reg::CR2) & TI1S, TI1S, "level {level}");
        b.set(reg::BDTR, MOE | OSSI | OSSR).at(200);
        assert_eq!(b.read(reg::BDTR) & MOE, MOE, "level {level}");
    }
}

/// RM0490 rev 6 section 17.4.20: BKE and BK2E "cannot be modified" from LOCK
/// level 1, so that the break stays on.
#[test]
fn a_locked_break_stays_enabled() {
    let mut b = bench();
    b.drive_break(0, Drive::Low, 20).at(30).set(reg::BDTR, 1 << 8 | BKE | BKP | OSSI | OSSR);
    b.at(50).set(reg::BDTR, MOE | OSSI | OSSR).drive_break(0, Drive::High, 100).at(100);
    assert_eq!(b.read(reg::SR) & BIF, BIF);
    assert_eq!(b.read(reg::BDTR), 1 << 8 | BKE | BKP | OSSI | OSSR);
}

/// RM0490 rev 6 sections 17.4.11 and 17.4.20: LOCK level 2 protects OSSI, OSSR
/// and CCxP and CCxNP of the channels that are outputs. CCxE and CCxNE stay
/// writable, and so does the polarity of an input.
#[test]
fn lock_level_2_protects_the_off_states_and_the_polarities() {
    for level in 0..4 {
        let mut b = bench();
        b.set(reg::CCMR1, 0b01 << 8).set(reg::BDTR, level << 8).at(50);
        b.set(reg::CCER, CC1E | CC1P | CC1NE | CC1NP | ccp(2) | ccp(5));
        let expected = CC1E | CC1NE | ccp(2);
        let expected = if level < 2 { expected | CC1P | CC1NP | ccp(5) } else { expected };
        assert_eq!(b.read(reg::CCER), expected, "level {level}");
        if level >= 2 {
            b.set(reg::BDTR, OSSI | OSSR);
            assert_eq!(b.read(reg::BDTR), level << 8, "level {level}");
        }
    }
}

/// RM0490 rev 6 section 17.4.20: LOCK level 3 protects OCxM and OCxPE of the
/// channels that are outputs. OCxM's bit 3 is bit 16 of TIM1_CCMR1 for channel
/// 1. OCxFE stays writable, and so does an input's byte.
#[test]
fn lock_level_3_protects_the_modes() {
    for level in 0..4 {
        let mut b = bench();
        b.set(reg::CCMR1, oc1m(mode::PWM1) | 0b01 << 8).set(reg::BDTR, level << 8).at(50);
        let input = 0b1101 << 8;
        b.set(reg::CCMR1, oc1m(mode::PWM2) | OC1PE | OC1FE | input);
        let modes = if level == 3 { oc1m(mode::PWM1) } else { oc1m(mode::PWM2) | OC1PE };
        assert_eq!(b.read(reg::CCMR1), modes | OC1FE | input, "level {level}");
    }
}

/// RM0490 rev 6 section 17.4.20: level 1 has OSSI and OSSR locked in the text
/// of LOCK, and level 2 there too and in their own. BKDSRM and BK2DSRM are
/// locked in the text of LOCK alone, and firmware has to set them to end a
/// break. What becomes of a locked OCxM as the channel turns into an input is
/// not said.
#[test]
fn what_the_manual_leaves_open_under_lock_is_refused() {
    let mut b = locked(1, OSSI);
    let states = "changing the off-state bits (OSSI, OSSR) under timer LOCK level 1";
    assert_eq!(b.write(reg::BDTR, 0), refused(states));
    assert_eq!(b.write(reg::BDTR, OSSI | OSSR), refused(states));
    let disarm = "changing a break disarm bit (BKDSRM, BK2DSRM) under timer LOCK";
    for level in 1..4 {
        let mut b = locked(level, 0);
        assert_eq!(b.write(reg::BDTR, BKDSRM), refused(disarm), "level {level}");
        assert_eq!(b.write(reg::BDTR, BK2DSRM), refused(disarm), "level {level}");
    }
    let mut b = locked(3, 0);
    let input = "making an input of a timer channel whose mode LOCK protects";
    assert_eq!(b.write(reg::CCMR1, 0b01), refused(input));
}

/// RM0490 rev 6 section 17.3.16: the outputs go off "asynchronously", whatever
/// else came earlier in the same cycle of the clock, here a pulse on BKIN2
/// and an edge that channel 4 captures.
#[test]
fn a_break_is_immediate_after_another_change_in_its_cycle() {
    let mut b = running(oisn(1), CC1E | CC1NE, BKE | BK2E);
    b.drive_at(4, Drive::Low, b.mcu.time_of_cycle(70));
    b.at(80).set(reg::CCMR2, 0b01 << 8).set(reg::CCER, CC1E | CC1NE | cce(4)).at(90);
    let time = b.mcu.time_of_cycle(100) - Time::from_ns(40);
    b.drive_at(4, Drive::High, time);
    b.drive_break_at(1, Drive::Low, time + Time::from_ns(10));
    b.drive_break_at(1, Drive::High, time + Time::from_ns(15));
    b.drive_break_at(0, Drive::Low, time + Time::from_ns(20));
    assert_eq!(b.at(100).read(reg::SR) & (BIF | B2IF | ccif(4)), BIF | B2IF | ccif(4));
    assert_eq!(pair(&mut b, 105), (L, L));
    assert_eq!(pair(&mut b, 106), (L, H), "BKIN brings the idle levels");
    let main = b.mcu.nets().history(b.mcu.pad("PA8").unwrap());
    assert_eq!(main.last(), Some(&(time + Time::from_ns(10), L)), "off by BKIN2");
}
