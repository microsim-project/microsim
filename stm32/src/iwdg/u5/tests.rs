//! Tests of the IWDG of the STM32U545, on the whole chip: RM0456 rev 7 chapter
//! 61.
//!
//! The LSI runs at its typical 32 kHz, 230 µs after it starts (DS14216 rev 5
//! table 86). The tests write between two of its edges.

use microsim_core::sim::Time;
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::super::*;
use super::{EWCR, EWIC, EWIE, EWIF, EWU};
use crate::Param;
use crate::rcc::u5::tests::{SPIN, chip, pass, refusal, refusal_of};
use crate::stm32u545::{Config, Standalone, device};

/// RM0456 rev 7 table 6.
const IWDG: u32 = 0x4000_3000;
const RCC: u32 = 0x4602_0C00;
const RCC_CSR: u32 = RCC + 0xF4;
const RCC_BDCR: u32 = RCC + 0xF0;
const IWDGRSTF: u32 = 1 << 29;

/// The LSI's start-up time and period, in nanoseconds.
const START_UP: u64 = 230_000;
const PERIOD: u64 = 31_250;

struct Bench {
    mcu: Standalone,
    /// When the LSI started.
    start: Time,
}

/// The chip with the watchdog just started.
fn started() -> Bench {
    let mut mcu = chip();
    mcu.write(IWDG + reg::KR, Size::Word, START).unwrap();
    let start = mcu.sim.now();
    Bench { mcu, start }
}

impl Bench {
    /// Let the chip run to the middle of the period after LSI edge `edge`.
    fn after(&mut self, edge: u64) -> &mut Self {
        let time = self.start + Time::from_ns(START_UP + edge * PERIOD + PERIOD / 2);
        self.mcu.advance_to(time).unwrap();
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(IWDG + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(IWDG + offset, Size::Word).unwrap()
    }

    /// Whether the watchdog has reset the chip.
    fn has_reset(&mut self) -> bool {
        self.mcu.read(RCC_CSR, Size::Word).unwrap() & IWDGRSTF != 0
    }

    /// The watchdog resets the chip at LSI edge `edge`, and not before.
    #[track_caller]
    fn resets_at(&mut self, edge: u64) {
        assert!(!self.after(edge - 1).has_reset(), "before edge {edge}");
        assert!(self.after(edge).has_reset(), "at edge {edge}");
    }

    /// Whether the IWDG requests its interrupt, and no other is requested.
    fn requested(&self) -> bool {
        // RM0456 rev 7 table 186: position 27.
        *self.mcu.chip.io.interrupts(self.mcu.cycles()) == Lines::line(27)
    }
}

/// DS14216 rev 5 table 126: 512 ms at /4 with RL at 0xFFF, 4096 steps, and
/// section 61.4.3 of RM0456 rev 7 has the counter start at 0xFFF.
#[test]
fn the_iwdg_of_the_u545_resets_the_chip_512_ms_after_its_start() {
    started().resets_at(4096 * 4);
}

/// RM0456 rev 7 table 623: TDRVU and TDPVU are 5 to 6 periods of the LSI, and
/// TDWVU and TDEWU at most 6.
#[test]
fn an_update_takes_up_to_six_periods_of_the_lsi() {
    for (offset, value, flag) in
        [(reg::PR, 1, PVU), (reg::RLR, 100, RVU), (reg::WINR, 100, WVU), (EWCR, 100, EWU)]
    {
        let mut b = started();
        let before = b.read(offset);
        b.after(10).set(reg::KR, UNLOCK).set(offset, value);
        b.after(15);
        assert_eq!((b.read(reg::SR), b.read(offset)), (flag, before));
        b.after(16);
        assert_eq!((b.read(reg::SR), b.read(offset)), (0, value));
    }
}

/// RM0456 rev 7 section 61.4.3 starts the watchdog first. Embassy writes
/// IWDG_PR and IWDG_RLR before 0xCCCC. The updates take up to 6 periods of the
/// LSI from the start on (table 623), and a refresh loads the reload value.
#[test]
fn values_written_before_the_start_count_from_it_on() {
    let mut mcu = chip();
    pass(&mut mcu, Time::from_ms(1));
    for (offset, value) in [(reg::KR, UNLOCK), (reg::PR, 1), (reg::RLR, 99)] {
        mcu.write(IWDG + offset, Size::Word, value).unwrap();
    }
    pass(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.read(IWDG + reg::SR, Size::Word), Ok(PVU | RVU));
    let fault = "writing IWDG_PR while PVU is set";
    assert!(mcu.write(IWDG + reg::PR, Size::Word, 2).unwrap_err().to_string().contains(fault));
    mcu.write(IWDG + reg::KR, Size::Word, START).unwrap();
    let start = mcu.sim.now();
    let mut b = Bench { mcu, start };
    b.after(4);
    assert_eq!((b.read(reg::SR), b.read(reg::PR)), (PVU | RVU, 0));
    b.after(6);
    assert_eq!([reg::SR, reg::PR, reg::RLR].map(|offset| b.read(offset)), [0, 1, 99]);
    // A step at 8 has the old divider, and those from then on have 8 edges.
    b.after(9).set(reg::KR, RELOAD);
    b.resets_at(16 + 100 * 8);
}

/// RM0456 rev 7 section 61.4.6: the registers take writes only after 0x5555,
/// until another key.
#[test]
fn the_registers_are_locked_without_the_key() {
    let mut b = started();
    b.set(reg::KR, UNLOCK).set(reg::KR, 0);
    b.set(reg::PR, 1).set(reg::RLR, 5).set(reg::WINR, 5).set(EWCR, EWIE | 5);
    b.after(10);
    assert_eq!(
        [reg::PR, reg::RLR, reg::WINR, EWCR].map(|offset| b.read(offset)),
        [0, 0xFFF, 0xFFF, 0]
    );
}

/// RM0456 rev 7 table 623: TDRefresh is 2 Tk to 2 Tk + Tp. The refresh after
/// edge 201 is through at edge 204, which is a step of the prescaler, and the
/// one after edge 202 at the step after, 208.
#[test]
fn a_refresh_loads_the_counter_at_a_step_two_periods_later() {
    for (refresh, step) in [(201, 204), (202, 208), (204, 208), (205, 208)] {
        let mut b = started();
        b.after(1).set(reg::KR, UNLOCK).set(reg::RLR, 99);
        b.after(refresh).set(reg::KR, RELOAD);
        b.resets_at(step + 100 * 4);
    }
}

/// RM0456 rev 7 section 61.4.4: "If a refresh command is sent while the
/// previous refresh command is not yet completed, this last refresh command is
/// ignored."
#[test]
fn a_refresh_during_another_is_ignored() {
    let mut b = started();
    b.after(1).set(reg::KR, UNLOCK).set(reg::RLR, 99);
    // The second alone would load the counter at edge 208.
    b.after(201).set(reg::KR, RELOAD);
    b.after(203).set(reg::KR, RELOAD);
    b.resets_at(204 + 100 * 4);
}

/// RM0456 rev 7 section 61.7.2: 0000 divides by 4, 0111 by 512, "Others:
/// divider / 1024".
#[test]
fn the_prescaler_divides_by_up_to_1024() {
    for (pr, divider) in [(0, 4), (1, 8), (6, 256), (7, 512), (8, 1024), (15, 1024)] {
        let mut b = started();
        b.after(1).set(reg::KR, UNLOCK).set(reg::PR, pr).set(reg::RLR, 2);
        // Both are there at edge 7. The refresh loads the counter at the first
        // step from edge 13 on. The new division starts at the step at edge 8.
        b.after(10).set(reg::KR, RELOAD);
        let step = (8..).step_by(divider).find(|&step| step >= 13).unwrap();
        b.resets_at(step + 3 * divider as u64);
    }
}

/// RM0456 rev 7 section 61.4.4: "the new division ratio is effective when the
/// current division sequence is completed". The new one is there at edge 16,
/// which is a step, or at 17, whose division ends at 20.
#[test]
fn a_new_division_waits_for_the_step() {
    for (write, step) in [(10, 16), (11, 20)] {
        let mut b = started();
        b.after(write).set(reg::KR, UNLOCK).set(reg::PR, 1);
        b.resets_at(step + (4096 - step / 4) * 8);
    }
}

/// RM0456 rev 7 section 61.4.4: "As soon as the window value changes, the
/// down-counter (IWDCNT) is reloaded with the RL[11:0] value". Table 623:
/// TDRefAuto is at most a step.
#[test]
fn a_new_window_loads_the_counter() {
    let mut b = started();
    b.after(1).set(reg::KR, UNLOCK).set(reg::RLR, 99);
    // The update ends at edge 107, and the step after it is at 108.
    b.after(101).set(reg::WINR, 50);
    b.resets_at(108 + 100 * 4);
}

/// RM0456 rev 7 section 61.4.4: a refresh above the window resets the chip "one
/// period of presc_ck after the unexpected refresh command". Section 61.7.5:
/// one at a counter "lower than WIN\[11:0\] + 1" does not.
#[test]
fn a_refresh_above_the_window_resets_the_chip() {
    let windowed = || {
        let mut b = started();
        b.after(1).set(reg::KR, UNLOCK).set(reg::RLR, 99);
        // The counter is loaded with 99 at edge 108.
        b.after(101).set(reg::WINR, 50);
        b
    };
    let at = |count: u64| 108 + (99 - count) * 4;
    let mut b = windowed();
    b.after(at(52)).set(reg::KR, RELOAD);
    b.resets_at(at(52) + 4);

    let mut b = windowed();
    let what = "a refresh of the IWDG with its counter at WIN + 1, which RM0456 rev 7 \
                sections 61.4.4 and 61.7.5 disagree on";
    assert_eq!(b.after(at(51)).write(reg::KR, RELOAD), refusal_of("IWDG", what));

    let mut b = windowed();
    b.after(at(50)).set(reg::KR, RELOAD);
    b.resets_at(at(50) + 4 + 100 * 4);
}

/// RM0456 rev 7 section 61.4.3: "the IWDG must be refreshed before the IWDCNT
/// down-counter reaches 1".
#[test]
fn a_refresh_at_a_counter_of_1_is_refused() {
    let at = |count: u64| (0xFFF - count) * 4;
    let mut b = started();
    b.after(at(2)).set(reg::KR, RELOAD);
    let mut b = started();
    let what = "a refresh of the IWDG with its counter at 1 or 0, which is too late \
                (RM0456 rev 7 section 61.4.3)";
    assert_eq!(b.after(at(1)).write(reg::KR, RELOAD), refusal_of("IWDG", what));
}

/// RM0456 rev 7 section 61.6: "When the IWDCNT down-counter reaches the value
/// of EWIT\[11:0\] - 1", EWIF is set. "The EWI interrupt is acknowledged by
/// writing 1 to the EWIC bit", and "Writing into the IWDG_EWCR register also
/// triggers a refresh".
#[test]
fn the_early_interrupt_comes_before_the_reset() {
    let mut b = started();
    b.after(1).set(reg::KR, UNLOCK).set(reg::RLR, 99);
    // The update ends at edge 107, and the counter is loaded with 99 at 108.
    b.after(101).set(EWCR, EWIE | 10);
    let at = |count: u64| 108 + (99 - count) * 4;
    b.after(at(9) - 1);
    assert_eq!((b.read(reg::SR), b.requested()), (0, false));
    b.after(at(9));
    assert_eq!((b.read(reg::SR), b.requested()), (EWIF, true));
    // The refresh is through at the first step from the sixth edge on.
    b.set(EWCR, EWIC | EWIE | 10);
    assert_eq!((b.read(reg::SR), b.requested()), (EWU, false));
    b.after(at(9) + 6);
    assert_eq!((b.read(reg::SR), b.read(EWCR), b.requested()), (0, EWIE | 10, false));
    b.resets_at(at(9) + 8 + 100 * 4);
}

/// RM0456 rev 7 section 61.7.6: "EWIT\[11:0\] must be bigger than 1", and bits
/// 13:12 are reserved.
#[test]
fn an_early_interrupt_below_2_is_refused() {
    let mut b = started();
    b.set(reg::KR, UNLOCK);
    let what = "an EWIT below 2 in IWDG_EWCR (RM0456 rev 7 section 61.7.6)";
    assert_eq!(b.write(EWCR, EWIE), refusal_of("IWDG", what));
    assert_eq!(b.write(EWCR, 1), refusal_of("IWDG", what));
    let what = "a reserved bit of IWDG_EWCR";
    assert_eq!(b.write(EWCR, 1 << 12 | 5), refusal_of("IWDG", what));
}

/// RM0456 rev 7 section 61.7.4: "it is mandatory to wait until RVU bit is reset
/// before changing the reload value", and so for the others.
#[test]
fn a_value_is_not_written_while_its_update_is_under_way() {
    for (offset, what) in [
        (reg::PR, "writing IWDG_PR while PVU is set"),
        (reg::RLR, "writing IWDG_RLR while RVU is set"),
        (reg::WINR, "writing IWDG_WINR while WVU is set"),
        (EWCR, "writing IWDG_EWCR while EWU is set"),
    ] {
        let mut b = started();
        b.set(reg::KR, UNLOCK).set(offset, 5);
        assert_eq!(b.write(offset, 6), refusal_of("IWDG", what));
    }
}

/// RM0456 rev 7 section 61.4.3: in the hardware watchdog mode, the watchdog
/// starts "every time it is reset". Section 7.9.13: IWDG_SW 0 selects it.
#[test]
fn the_option_iwdg_sw_starts_the_watchdog_at_reset() {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config.option("IWDG_SW", 0)).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    pass(&mut mcu, Time::from_ms(511));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & IWDGRSTF, 0);
    pass(&mut mcu, Time::from_ms(2));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & IWDGRSTF, IWDGRSTF);
}

/// RM0456 rev 7 section 11.4.16: "the LSI oscillator is forced on and cannot be
/// disabled". ES0587 rev 6 section 2.13.1: "the LSI (IWDG clock) is stopped
/// when BDRST is set".
#[test]
fn the_lsi_runs_for_the_watchdog() {
    const LSION: u32 = 1 << 26;
    const LSIRDY: u32 = 1 << 27;
    let mut b = started();
    // PWREN, and DBP in PWR_DBPR.
    b.mcu.write(RCC + 0x94, Size::Word, 1 << 31 | 1 << 2).unwrap();
    b.mcu.write(0x4602_0828, Size::Word, 1).unwrap();
    b.after(1);
    assert_eq!(b.mcu.read(RCC_BDCR, Size::Word), Ok(LSIRDY));
    for value in [LSION, 0] {
        b.mcu.write(RCC_BDCR, Size::Word, value).unwrap();
        b.after(100 + u64::from(value == 0) * 100);
        assert_eq!(b.mcu.read(RCC_BDCR, Size::Word), Ok(value | LSIRDY));
    }
    let what = "a backup domain reset while the IWDG runs, which stops its LSI \
                (ES0587 rev 6 section 2.13.1)";
    assert_eq!(b.mcu.write(RCC_BDCR, Size::Word, 1 << 16), refusal(what));
}
