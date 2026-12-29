//! The STM32U545's low-power timers, on the whole chip.
//!
//! At its reset clocks, HCLK, PCLK and MSIK are all 4 MHz and in phase, so that
//! an edge of the kernel clock is one of HCLK. There the core sleeps, so that a
//! write falls on the edge that the test chose.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, FindingKind, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::rcc::u5::backup::{LSEON, LSESYSEN, LSION};
use crate::rcc::u5::kernels::tests::{hsi16_start, lse_start, lsi_start};
use crate::rcc::u5::pll_tests::at_160_mhz;
use crate::rcc::u5::tests::{chip, pass, refusal, refusal_of};
use crate::stm32u545::{Config, Param, Standalone, device};

const RCC: u32 = 0x4602_0C00;
/// RCC_CR and RCC_ICSCR1, sections 11.8.1 and 11.8.2, with their values after a
/// reset but for the ready flags.
const RCC_CR: u32 = RCC;
const RCC_ICSCR1: u32 = RCC + 0x08;
const MSISON: u32 = 1 << 0;
/// RCC_APB1ENR2 and RCC_APB3ENR, sections 11.8.34 and 11.8.36, and the reset
/// registers for the same, sections 11.8.26 and 11.8.28.
const APB1ENR2: u32 = 0xA0;
const APB3ENR: u32 = 0xA8;
const ENR_TO_RSTR: u32 = 0x28;

/// An LPTIM: its base (table 6), its RCC enable bit, its interrupt (table 186),
/// and the signals of its outputs.
#[derive(Clone, Copy)]
struct Lptim {
    name: &'static str,
    base: u32,
    enable: (u32, u32),
    irq: u32,
    outputs: &'static [&'static str],
}

const LPTIM1: Lptim = Lptim {
    name: "LPTIM1",
    base: 0x4600_4400,
    enable: (APB3ENR, 11),
    irq: 67,
    outputs: &["LPTIM1_CH1", "LPTIM1_CH2"],
};
const LPTIM2: Lptim = Lptim {
    name: "LPTIM2",
    base: 0x4000_9400,
    enable: (APB1ENR2, 5),
    irq: 68,
    outputs: &["LPTIM2_CH1", "LPTIM2_CH2"],
};
const LPTIM3: Lptim = Lptim {
    name: "LPTIM3",
    base: 0x4600_4800,
    enable: (APB3ENR, 12),
    irq: 98,
    outputs: &["LPTIM3_CH1", "LPTIM3_CH2"],
};
const LPTIM4: Lptim = Lptim {
    name: "LPTIM4",
    base: 0x4600_4C00,
    enable: (APB3ENR, 13),
    irq: 110,
    outputs: &["LPTIM4_OUT"],
};
const ALL: [Lptim; 4] = [LPTIM1, LPTIM2, LPTIM3, LPTIM4];

/// RCC_CCIPR1 or RCC_CCIPR3 and the lowest bit of the field that selects the
/// kernel clock of each: sections 11.8.46 and 11.8.48.
const FIELDS: [(u32, u32); 4] = [(0xE8, 10), (0xE0, 18), (0xE8, 8), (0xE8, 8)];
const BDCR: u32 = RCC + 0xF0;
const NOT_READY: &str = "enabling an LPTIM while its kernel clock (RCC_CCIPR) is off or not ready";

/// CC1E and CC2E.
const BOTH: u32 = CC1E | CC1E << 16;

impl Lptim {
    fn clock(self, mcu: &mut Standalone, on: bool) -> Result<(), Fault> {
        let (offset, bit) = self.enable;
        let old = mcu.read(RCC + offset, Size::Word).unwrap() & !(1 << bit);
        mcu.write(RCC + offset, Size::Word, old | u32::from(on) << bit)
    }

    fn write(self, mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
        mcu.write(self.base + offset, Size::Word, value)
    }

    fn set(self, mcu: &mut Standalone, offset: u32, value: u32) {
        self.write(mcu, offset, value).unwrap();
    }

    fn read(self, mcu: &mut Standalone, offset: u32) -> u32 {
        mcu.read(self.base + offset, Size::Word).unwrap()
    }

    /// Whether it refuses `value` at `offset` with `what`.
    #[track_caller]
    fn refuses(self, mcu: &mut Standalone, offset: u32, value: u32, what: &'static str) {
        assert_eq!(self.write(mcu, offset, value), refusal_of(self.name, what), "{value:#x}");
    }

    /// Clock it, take `cfgr`, enable it, write `values` and wait until they
    /// have arrived, clear the flags of that, and enable its outputs.
    fn prepare(self, mcu: &mut Standalone, cfgr: u32, values: &[(u32, u32)]) {
        self.clock(mcu, true).unwrap();
        self.set(mcu, reg::CFGR, cfgr);
        self.set(mcu, reg::CR, ENABLE);
        for &(offset, value) in values {
            self.set(mcu, offset, value);
        }
        pass(mcu, Time::from_us(200));
        let flags = self.read(mcu, reg::ISR);
        self.set(mcu, reg::ICR, flags);
        if self.outputs.len() == 2 {
            self.set(mcu, reg::CCMR1, BOTH);
        }
    }

    fn output(self, mcu: &Standalone, index: usize) -> NetId {
        mcu.nets().find(self.outputs[index]).unwrap()
    }
}

/// The chip at its reset clocks with its core asleep.
fn asleep() -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu
}

/// Let the sleeping chip run `cycles` on.
fn step(mcu: &mut Standalone, cycles: u64) {
    let cycle = mcu.cycles() + cycles;
    let time = mcu.time_of_cycle(cycle);
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), cycle);
}

/// The changes of `net` after `start`, by the cycle of HCLK since then.
fn edges(mcu: &Standalone, net: NetId, start: Time) -> Vec<(u64, Level)> {
    let clock = mcu.chip.clock();
    let from = clock.edge_at_or_after(start);
    let history = mcu.nets().history(net).iter().filter(|&&(time, _)| time > start);
    history.map(|&(time, level)| (clock.edge_at_or_after(time) - from, level)).collect()
}

/// How many cycles of HCLK `net` is high and low for from now on, over `time`.
#[track_caller]
fn assert_pwm(mcu: &mut Standalone, net: NetId, time: Time, high: u64, low: u64) {
    let start = mcu.sim.now();
    pass(mcu, time);
    let edges = edges(mcu, net, start);
    assert!(edges.len() > 6, "{edges:?}");
    for pair in edges.windows(2) {
        let expected = if pair[0].1 == Level::High { high } else { low };
        assert_eq!(pair[1].0 - pair[0].0, expected, "{pair:?}");
    }
}

fn interrupts(mcu: &mut Standalone) -> Lines {
    *mcu.chip.io.interrupts(mcu.cycles())
}

/// RM0456 rev 7 section 58.4.19, with the pins and alternate functions of
/// DS14216 rev 5 table 28. The output is high from LPTIM_CCRx + 1 to LPTIM_ARR.
///
/// Sections 11.8.46 and 11.8.48: after a reset, MSIK, at 4 MHz, clocks LPTIM1
/// and LPTIM3, and PCLK1 LPTIM2.
#[test]
fn the_lptims_give_pwm_at_the_pins_at_160_mhz() {
    for (lptim, pads, count) in [
        (LPTIM1, [("PB3", 2), ("PB4", 1)], 40),
        (LPTIM2, [("PA4", 14), ("PA7", 13)], 1),
        (LPTIM3, [("PB0", 4), ("PB1", 4)], 40),
    ] {
        let mut mcu = at_160_mhz();
        let nets = pads.map(|(pad, af)| alternate(&mut mcu, pad, af));
        lptim.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::CCR1, 6), (reg::CCR2, 1)]);
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        pass(&mut mcu, Time::from_us(5));
        assert_pwm(&mut mcu, nets[0], Time::from_us(20), 3 * count, 7 * count);
        assert_pwm(&mut mcu, nets[1], Time::from_us(20), 8 * count, 2 * count);
    }
}

/// Give `pad` the alternate function `af`, and return its net.
fn alternate(mcu: &mut Standalone, pad: &str, af: u32) -> NetId {
    let port = u32::from(pad.as_bytes()[1] - b'A');
    let pin: u32 = pad[2..].parse().unwrap();
    let gpio = 0x4202_0000 + 0x400 * port;
    let mut set = |addr: u32, mask: u32, value: u32| {
        let old = mcu.read(addr, Size::Word).unwrap();
        mcu.write(addr, Size::Word, old & !mask | value).unwrap();
    };
    // RCC_AHB2ENR1, section 11.8.30.
    set(RCC + 0x8C, 0, 1 << port);
    set(gpio + 0x20 + pin / 8 * 4, 0xF << (pin % 8 * 4), af << (pin % 8 * 4));
    set(gpio, 0b11 << (2 * pin), 0b10 << (2 * pin));
    mcu.pad(pad).unwrap()
}

/// RM0456 rev 7 table 599 and figure 737: LPTIM4 has no channels but one
/// output. DS14216 rev 5 table 28 has it on PD7, which the LQFP64 lacks, so
/// this looks at the signal.
#[test]
fn lptim4_gives_pwm_at_its_output_at_160_mhz() {
    let mut mcu = at_160_mhz();
    let net = LPTIM4.output(&mcu, 0);
    LPTIM4.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::CCR1, 6)]);
    LPTIM4.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    pass(&mut mcu, Time::from_us(5));
    assert_pwm(&mut mcu, net, Time::from_us(20), 120, 280);
    for offset in [reg::CCMR1, reg::CCR2] {
        LPTIM4.refuses(&mut mcu, offset, 0, NO_CHANNELS);
    }
}

/// RM0456 rev 7 section 58.4.6, table 611.
#[test]
fn presc_divides_the_kernel_clock_by_up_to_128() {
    for presc in 0..8 {
        let mut mcu = asleep();
        LPTIM1.prepare(&mut mcu, presc << 9, &[(reg::ARR, 3), (reg::CCR1, 1)]);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 3);
        let (net, time) = (LPTIM1.output(&mcu, 0), Time::from_us(2 << presc) * 4);
        assert_pwm(&mut mcu, net, time, 2 << presc, 2 << presc);
    }
}

/// RM0456 rev 7 section 58.4.7: "a delay of 3 kernel clock cycles between the
/// LPTIM_CR register update [...] and the effective start of the counter".
///
/// Section 58.4.19, figures 747 and 748: CCxIF and the output change as the
/// counter leaves LPTIM_CCRx, and ARRM is set as it leaves LPTIM_ARR.
#[test]
fn the_flags_and_the_output_follow_a_match_by_a_count() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 8), (reg::CCR1, 3), (reg::CCR2, 6)]);
    let nets = [LPTIM1.output(&mcu, 0), LPTIM1.output(&mcu, 1)];
    let level = |high| if high { Level::High } else { Level::Low };
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 2);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CR), ENABLE | CNTSTRT, "the start is on its way");
    step(&mut mcu, 1);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CR), ENABLE);
    for count in 0..=8 {
        assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), count);
        let (first, second) = (count > 3, count > 6);
        let flags = if first { CC1IF } else { 0 } | if second { CC2IF } else { 0 };
        assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), flags, "{count}");
        assert_eq!(nets.map(|net| mcu.nets().level(net)), [first, second].map(level));
        step(&mut mcu, 1);
    }
    assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 0);
    assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), CC1IF | CC2IF | ARRM | UE);
    assert_eq!(nets.map(|net| mcu.nets().level(net)), [Level::Low; 2]);
}

/// RM0456 rev 7 section 58.4.13: "a delay of two counter clock cycles is needed
/// before the LPTIM is actually enabled." Section 58.4.16: LPTIM_RCR takes
/// "four APB clock cycles plus three LPTIM kernel clock cycles".
#[test]
fn a_write_arrives_three_kernel_cycles_after_the_lptim_is_enabled() {
    for presc in [0, 2] {
        let mut mcu = asleep();
        LPTIM3.clock(&mut mcu, true).unwrap();
        // The clock runs from the next edge on.
        step(&mut mcu, 1);
        LPTIM3.set(&mut mcu, reg::CFGR, presc << 9);
        LPTIM3.set(&mut mcu, reg::CR, ENABLE);
        LPTIM3.set(&mut mcu, reg::ARR, 100);
        LPTIM3.set(&mut mcu, reg::CCR2, 50);
        let enabled = 2 << presc;
        step(&mut mcu, enabled + 2);
        assert_eq!(LPTIM3.read(&mut mcu, reg::ISR), 0);
        step(&mut mcu, 1);
        assert_eq!(LPTIM3.read(&mut mcu, reg::ISR), ARROK | CMP2OK, "{presc}");
        LPTIM3.set(&mut mcu, reg::ICR, ARROK | CMP2OK);
        LPTIM3.set(&mut mcu, reg::CCR1, 10);
        LPTIM3.set(&mut mcu, reg::RCR, 4);
        step(&mut mcu, 3);
        assert_eq!(LPTIM3.read(&mut mcu, reg::ISR), CMP1OK);
        step(&mut mcu, 3);
        assert_eq!(LPTIM3.read(&mut mcu, reg::ISR), CMP1OK);
        step(&mut mcu, 1);
        assert_eq!(LPTIM3.read(&mut mcu, reg::ISR), CMP1OK | REPOK);
        let registers = [reg::ARR, reg::CCR1, reg::CCR2, reg::RCR];
        assert_eq!(registers.map(|offset| LPTIM3.read(&mut mcu, offset)), [100, 10, 50, 4]);
    }
}

/// RM0456 rev 7 section 58.4.16: "A repetition counter underflow event is
/// generated when the repetition counter contains zero and the LPTIM counter
/// overflows." It sets UE. ARRM is set at every overflow.
#[test]
fn the_repetition_counter_spaces_the_update_events() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, PRELOAD, &[(reg::ARR, 9), (reg::RCR, 2)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 3);
    for overflow in 1..=9 {
        step(&mut mcu, 10);
        let update = if overflow % 3 == 0 { UE } else { 0 };
        let flags = CC1IF | CC2IF | ARRM | update;
        assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), flags, "{overflow}");
        LPTIM1.set(&mut mcu, reg::ICR, flags);
    }
}

/// RM0456 rev 7 section 58.4.11 and figure 744: with PRELOAD, the new values
/// count from the next update event on, and so does LPTIM_RCR.
#[test]
fn preloaded_values_wait_for_the_update_event() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, PRELOAD, &[(reg::ARR, 9), (reg::CCR1, 4), (reg::RCR, 1)]);
    let net = LPTIM1.output(&mcu, 0);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 3);
    let start = mcu.sim.now();
    // LPTIM_CCR1 is above the old LPTIM_ARR, which matters to neither.
    for (offset, value) in [(reg::CCR1, 14), (reg::ARR, 19), (reg::RCR, 0)] {
        LPTIM1.set(&mut mcu, offset, value);
    }
    step(&mut mcu, 60);
    let [high, low] = [Level::High, Level::Low];
    let expected =
        [(5, high), (10, low), (15, high), (20, low), (35, high), (40, low), (55, high), (60, low)];
    assert_eq!(edges(&mcu, net, start), expected);
}

/// RM0456 rev 7 section 58.4.19: without PRELOAD, the output goes high at once
/// if the new compare value "does not exceed the current counter value and the
/// current compare value exceeds the counter", low at once in the reverse case,
/// and is "left unchanged when none [...] exceed the counter".
#[test]
fn a_compare_value_without_preload_changes_the_output_at_once() {
    let [high, low] = [Level::High, Level::Low];
    // The old and new LPTIM_CCR1, and the output's changes in a period of 100
    // counts, with the write arriving at 50.
    for (old, new, expected) in [
        (80, 20, vec![(50, high), (100, low)]),
        (80, 50, vec![(50, high), (100, low)]),
        (80, 60, vec![(61, high), (100, low)]),
        (20, 80, vec![(21, high), (50, low), (81, high), (100, low)]),
        (20, 30, vec![(21, high), (100, low)]),
        // The match at 50 shows at 51.
        (50, 20, vec![(51, high), (100, low)]),
        // That at 49 shows as the write arrives.
        (49, 20, vec![(50, high), (100, low)]),
    ] {
        let mut mcu = asleep();
        LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 99), (reg::CCR1, old)]);
        let net = LPTIM1.output(&mcu, 0);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 3);
        let start = mcu.sim.now();
        step(&mut mcu, 47);
        LPTIM1.set(&mut mcu, reg::CCR1, new);
        step(&mut mcu, 53);
        assert_eq!(edges(&mcu, net, start), expected, "{old} to {new}");
        assert_eq!(LPTIM1.read(&mut mcu, reg::ISR) & CC1IF != 0, !(new < 50 && old > 50));
    }
}

/// RM0456 rev 7 section 58.4.8: in one-shot mode, the counter "stops when an
/// LPTIM update event is generated", after the repetitions, and a new start
/// counts them again.
#[test]
fn a_one_shot_counts_its_repetitions_and_stops() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::CCR1, 4), (reg::RCR, 1)]);
    let net = LPTIM1.output(&mcu, 0);
    for _ in 0..2 {
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
        step(&mut mcu, 3);
        let start = mcu.sim.now();
        step(&mut mcu, 50);
        let [high, low] = [Level::High, Level::Low];
        assert_eq!(edges(&mcu, net, start), [(5, high), (10, low), (15, high), (20, low)]);
        assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 0);
    }
}

/// RM0456 rev 7 section 58.4.8: SNGSTRT stops continuous counting at the next
/// update event, and CNTSTRT makes one-shot counting go on.
#[test]
fn the_mode_changes_on_the_fly() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
    step(&mut mcu, 6);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 10);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 3);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
    step(&mut mcu, 10);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 0);
    step(&mut mcu, 3);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 0);
}

/// RM0456 rev 7 section 58.4.10: in set-once mode, "the output is kept to the
/// last signal level". Clearing ENABLE resets it.
#[test]
fn the_set_once_output_stays_high() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, WAVE, &[(reg::ARR, 9), (reg::CCR1, 4)]);
    let net = LPTIM1.output(&mcu, 0);
    let start = mcu.sim.now();
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
    step(&mut mcu, 100);
    assert_eq!(edges(&mcu, net, start), [(8, Level::High)]);
    LPTIM1.set(&mut mcu, reg::CR, 0);
    step(&mut mcu, 1);
    assert_eq!(mcu.nets().level(net), Level::Low);
}

/// RM0456 rev 7 section 58.4.10: a change of the polarity "takes effect
/// immediately [...] even before the timer is enabled". CCxP inverts a channel
/// (section 58.7.17) and WAVPOL LPTIM4's output (section 58.7.10), and is
/// reserved on the others.
#[test]
fn the_polarity_shows_before_the_lptim_is_enabled() {
    let mut mcu = asleep();
    LPTIM1.clock(&mut mcu, true).unwrap();
    LPTIM4.clock(&mut mcu, true).unwrap();
    let nets = [LPTIM1.output(&mcu, 0), LPTIM1.output(&mcu, 1), LPTIM4.output(&mcu, 0)];
    let levels = |mcu: &Standalone| nets.map(|net| mcu.nets().level(net));
    let [low, high, open] = [Level::Low, Level::High, Level::Floating];
    step(&mut mcu, 1);
    assert_eq!(levels(&mcu), [open, open, low], "CCxE is clear");
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E | (CC1E | CC1P) << 16);
    LPTIM4.set(&mut mcu, reg::CFGR, WAVPOL);
    step(&mut mcu, 1);
    assert_eq!(levels(&mcu), [low, high, high]);
    LPTIM1.refuses(&mut mcu, reg::CFGR, WAVPOL, "a reserved bit of LPTIM_CFGR");
}

/// RM0456 rev 7 section 58.4.14: COUNTRST resets the counter after "3 clock
/// cycles of the kernel clock", and is "automatically reset by hardware"
/// (section 58.7.11).
#[test]
fn countrst_resets_the_counter_after_three_kernel_cycles() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 99)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 23);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | COUNTRST);
    let what = "setting LPTIM_CR's COUNTRST before it has cleared";
    LPTIM1.refuses(&mut mcu, reg::CR, ENABLE | COUNTRST, what);
    step(&mut mcu, 2);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 22);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CR), ENABLE | COUNTRST);
    step(&mut mcu, 1);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 0);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CR), ENABLE);
    step(&mut mcu, 7);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CNT), 7);
}

/// RM0456 rev 7 section 58.6 and table 186.
#[test]
fn an_enabled_flag_requests_the_interrupt_of_the_lptim() {
    for lptim in ALL {
        let mut mcu = asleep();
        lptim.prepare(&mut mcu, 0, &[(reg::ARR, 99), (reg::CCR1, 49), (reg::DIER, ARRM)]);
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 102);
        assert_eq!(interrupts(&mut mcu), Lines::NONE);
        step(&mut mcu, 1);
        assert_eq!(interrupts(&mut mcu), Lines::line(lptim.irq), "{}", lptim.name);
        lptim.set(&mut mcu, reg::ICR, ARRM);
        assert_eq!(interrupts(&mut mcu), Lines::NONE);
    }
}

/// RM0456 rev 7 section 58.7.8: LPTIM_DIER "must only be modified when the
/// LPTIM is enabled", and DIEROK says that the write is done. ES0587 rev 6
/// section 2.12.3: "When any interrupt bit of the LPTIM_DIER register is
/// modified, the corresponding flag of the LPTIM_ISR register is cleared".
#[test]
fn changing_an_interrupt_enable_clears_its_flag() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::DIER, UE)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
    step(&mut mcu, 20);
    let flags = CC1IF | CC2IF | ARRM | UE;
    assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), flags);
    LPTIM1.set(&mut mcu, reg::DIER, ARRM | UE);
    let what = "writing LPTIM_DIER before the last write to it has arrived (DIEROK)";
    LPTIM1.refuses(&mut mcu, reg::DIER, 0, what);
    step(&mut mcu, 2);
    assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), flags);
    step(&mut mcu, 1);
    assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), flags & !ARRM | DIEROK, "UE is as it was");
    LPTIM1.set(&mut mcu, reg::CR, 0);
    LPTIM1.refuses(&mut mcu, reg::DIER, 0, "writing LPTIM_DIER while ENABLE is clear");
}

/// RM0456 rev 7 sections 58.4.21 and 58.7.2: UE "is automatically cleared by
/// hardware once the LPTIM_ARR register is written", on LPTIM1 to LPTIM3.
/// Section 58.7.1 does not say so of LPTIM4.
#[test]
fn a_write_of_arr_clears_ue_but_on_lptim4() {
    for lptim in ALL {
        let mut mcu = asleep();
        lptim.prepare(&mut mcu, 0, &[(reg::ARR, 9)]);
        lptim.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
        step(&mut mcu, 20);
        assert_ne!(lptim.read(&mut mcu, reg::ISR) & UE, 0);
        lptim.set(&mut mcu, reg::ARR, 9);
        let kept = lptim.name == "LPTIM4";
        assert_eq!(lptim.read(&mut mcu, reg::ISR) & UE != 0, kept, "{}", lptim.name);
    }
}

/// RM0456 rev 7 section 58.4.13: LPTIM_CFGR "must be modified only when the
/// LPTIM is disabled". Sections 58.7.12, 58.7.13 and 58.7.16: the values only
/// when it is enabled. Section 58.4.11: not again before the OK flag.
#[test]
fn the_registers_take_writes_only_when_they_may() {
    let mut mcu = asleep();
    LPTIM1.clock(&mut mcu, true).unwrap();
    for (offset, value, disabled, early) in [
        (
            reg::ARR,
            99,
            "writing LPTIM_ARR while ENABLE is clear",
            "writing LPTIM_ARR before the last write to it has arrived (ARROK)",
        ),
        (
            reg::CCR1,
            9,
            "writing LPTIM_CCRx while ENABLE is clear",
            "writing LPTIM_CCRx before the last write to it has arrived (CMPxOK)",
        ),
        (
            reg::RCR,
            1,
            "writing LPTIM_RCR while ENABLE is clear",
            "writing LPTIM_RCR before the last write to it has arrived (REPOK)",
        ),
    ] {
        LPTIM1.refuses(&mut mcu, offset, value, disabled);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE);
        LPTIM1.set(&mut mcu, offset, value);
        LPTIM1.refuses(&mut mcu, offset, value, early);
        let what = "clearing LPTIM_CR's ENABLE before a write of a register has arrived";
        LPTIM1.refuses(&mut mcu, reg::CR, 0, what);
        LPTIM1.refuses(&mut mcu, reg::CFGR, PRELOAD, "changing LPTIM_CFGR while ENABLE is set");
        step(&mut mcu, 20);
        LPTIM1.set(&mut mcu, reg::CR, 0);
    }
}

/// RM0456 rev 7 section 58.7.17: another write of LPTIM_CCMR1 only after
/// "(PRESC × 3) kernel clock cycles", and a channel's polarity only while CCxE
/// is clear.
#[test]
fn ccmr1_takes_a_write_every_three_counter_clocks() {
    let mut mcu = asleep();
    LPTIM1.clock(&mut mcu, true).unwrap();
    step(&mut mcu, 1);
    LPTIM1.set(&mut mcu, reg::CFGR, 2 << 9);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1P);
    step(&mut mcu, 11);
    let what = "writing LPTIM_CCMR1 again within PRESC × 3 kernel clock cycles";
    LPTIM1.refuses(&mut mcu, reg::CCMR1, CC1E, what);
    step(&mut mcu, 1);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E | CC1P);
    step(&mut mcu, 12);
    let what = "changing a channel in LPTIM_CCMR1 while its CCxE is set";
    LPTIM1.refuses(&mut mcu, reg::CCMR1, CC1E, what);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E | CC1P | CC1P << 16);
}

/// RM0456 rev 7 section 58.4.10: LPTIM_ARR must be "strictly greater than the
/// LPTIM_CCRx register value".
#[test]
fn counting_with_arr_not_above_ccr_is_a_fault() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::CCR2, 9)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    let until = mcu.sim.now() + Time::from_us(5);
    assert_eq!(mcu.advance_to(until).map(|_| ()), refusal_of("LPTIM1", ARR_TOO_LOW));
}

/// ES0587 rev 6 section 2.12.2: one-shot counting with an odd REP may miss ARRM
/// and the compare flags unless "{ARR, CMP} ≥ KER_CLK / (2* APB_CLK)", which is
/// 8 with PCLK3 at a sixteenth of MSIK.
#[test]
fn a_one_shot_that_may_miss_its_flags_is_refused() {
    let what = "one-shot counting on an APB clock so slow that ARRM and CCxIF may not be set \
                (ES0587 rev 6 section 2.12.2)";
    // PPRE3 is section 11.8.8's, 111 for a division by 16.
    for (ppre3, arr, ccr, rcr, misses) in [
        (0b111, 100, 7, 1, true),
        (0b111, 100, 8, 1, false),
        (0b111, 100, 7, 2, false),
        (0b110, 100, 4, 1, false),
        (0, 1, 0, 1, false),
    ] {
        let mut mcu = asleep();
        mcu.write(RCC + 0x24, Size::Word, ppre3 << 4).unwrap();
        LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, arr), (reg::CCR1, ccr), (reg::RCR, rcr)]);
        // Channel 2 drives nothing.
        LPTIM1.set(&mut mcu, reg::CR, 0);
        step(&mut mcu, 20);
        LPTIM1.set(&mut mcu, reg::CCMR1, CC1E);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE);
        let result = LPTIM1.write(&mut mcu, reg::CR, ENABLE | SNGSTRT);
        let expected = if misses { refusal_of("LPTIM1", what) } else { Ok(()) };
        assert_eq!(result, expected, "{ppre3:03b} {arr} {ccr} {rcr}");
    }
}

/// What has no model is refused by name, and so is what an LPTIM lacks: LPTIM3
/// and LPTIM4 the encoder, and LPTIM4 the channels (RM0456 rev 7 table 599).
#[test]
fn what_has_no_model_is_refused_by_name() {
    let mut mcu = asleep();
    for lptim in ALL {
        lptim.clock(&mut mcu, true).unwrap();
        let encoder = if matches!(lptim.name, "LPTIM1" | "LPTIM2") {
            "the LPTIM encoder mode (LPTIM_CFGR ENC)"
        } else {
            "a reserved bit of LPTIM_CFGR"
        };
        for (value, what) in [
            (CKSEL, "an LPTIM clocked through Input1 (LPTIM_CFGR CKSEL)"),
            (COUNTMODE, "an LPTIM counting the edges of Input1 (LPTIM_CFGR COUNTMODE)"),
            (1 << 17, "an LPTIM started by an external trigger (LPTIM_CFGR TRIGEN)"),
            (TIMOUT, "the LPTIM timeout function (LPTIM_CFGR TIMOUT)"),
            (CKPOL, "LPTIM_CFGR CKPOL = 11, which RM0456 rev 7 does not allow"),
            (ENC, encoder),
        ] {
            lptim.refuses(&mut mcu, reg::CFGR, value, what);
        }
        lptim.set(&mut mcu, reg::CR, ENABLE);
        let what = "resetting LPTIM_CNT by reading it (LPTIM_CR RSTARE) while the LPTIM has a \
                    clock";
        lptim.refuses(&mut mcu, reg::CR, ENABLE | RSTARE, what);
        let reserved = "a reserved bit of LPTIM_DIER";
        let channels = lptim.name != "LPTIM4";
        let dma = "a DMA request of an LPTIM (LPTIM_DIER UEDE, CC1DE and CC2DE)";
        lptim.refuses(&mut mcu, reg::DIER, 1 << 23, if channels { dma } else { reserved });
        let capture = "input capture of an LPTIM (LPTIM_DIER CC1OIE and CC2OIE)";
        lptim.refuses(&mut mcu, reg::DIER, 1 << 12, if channels { capture } else { reserved });
        lptim.refuses(&mut mcu, reg::DIER, DIEROK, reserved);
        if channels {
            let what = "input capture of an LPTIM (LPTIM_CCMR1 CC1SEL and CC2SEL)";
            lptim.refuses(&mut mcu, reg::CCMR1, CC1SEL << 16, what);
        }
    }
}

/// RM0456 rev 7 section 58.4.16: how a write of LPTIM_RCR without PRELOAD acts
/// on the repetition counter while it runs is not said.
#[test]
fn a_repetition_without_preload_is_refused_while_counting() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 99)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 10);
    LPTIM1.set(&mut mcu, reg::RCR, 1);
    let until = mcu.sim.now() + Time::from_us(5);
    let what = "LPTIM_RCR changing without PRELOAD while the counter runs";
    assert_eq!(mcu.advance_to(until).map(|_| ()), refusal_of("LPTIM1", what));
}

/// RM0456 rev 7 section 58.7: "The peripheral registers can only be accessed by
/// words (32-bit)."
#[test]
fn the_registers_take_only_words() {
    let mut mcu = asleep();
    LPTIM1.clock(&mut mcu, true).unwrap();
    let refused = refusal_of("LPTIM1", "an access to an LPTIM register that is not of a word");
    assert_eq!(mcu.write(LPTIM1.base + reg::CFGR, Size::Half, 0), refused);
    assert!(mcu.read(LPTIM1.base + reg::CFGR, Size::Byte).is_err());
}

/// RM0456 rev 7 sections 11.4.3 and 11.8.2: MSIKRANGE gives MSIK 2 MHz in range
/// 5, which halves the counting of LPTIM1 while HCLK stays.
#[test]
fn lptim1_follows_the_range_of_msik() {
    let mut mcu = asleep();
    // MSISRANGE 4, MSIKRANGE 5 and MSIRGSEL.
    mcu.write(RCC_ICSCR1, Size::Word, 0x4580_0000).unwrap();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::CCR1, 6)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 10);
    let net = LPTIM1.output(&mcu, 0);
    assert_pwm(&mut mcu, net, Time::from_us(50), 6, 14);
}

/// RM0456 rev 7 section 11.8.46: PCLK1 clocks LPTIM2, which counts at a quarter
/// of HCLK with PPRE1 at 4.
#[test]
fn lptim2_counts_a_divided_pclk1() {
    let mut mcu = asleep();
    mcu.write(RCC + 0x20, Size::Word, 0b101 << 4).unwrap();
    LPTIM2.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::CCR1, 6)]);
    LPTIM2.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 40);
    let net = LPTIM2.output(&mcu, 0);
    assert_pwm(&mut mcu, net, Time::from_us(100), 12, 28);
}

/// RCC keeps MSIK as it is while an LPTIM counts its edges, and an LPTIM needs
/// it on. A reset of the LPTIM in RCC lets go of it.
#[test]
fn msik_stays_on_while_an_lptim_runs_from_it() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[]);
    let used = "switching MSIK off or changing its range while a peripheral runs from it";
    assert_eq!(mcu.write(RCC_CR, Size::Word, MSISON), refusal(used));
    assert_eq!(mcu.write(RCC_ICSCR1, Size::Word, 0x4580_0000), refusal(used));
    let gated = "stopping the clock of an enabled LPTIM whose kernel clock is not PCLK";
    assert_eq!(LPTIM1.clock(&mut mcu, false), refusal(gated));
    for reset in [1 << 11, 0] {
        mcu.write(RCC + APB3ENR - ENR_TO_RSTR, Size::Word, reset).unwrap();
        step(&mut mcu, 1);
    }
    assert_eq!(LPTIM1.read(&mut mcu, reg::CR), 0);
    mcu.write(RCC_CR, Size::Word, MSISON).unwrap();
    LPTIM1.refuses(&mut mcu, reg::CR, ENABLE, NOT_READY);
    LPTIM2.clock(&mut mcu, true).unwrap();
    LPTIM2.set(&mut mcu, reg::CR, ENABLE);
}

/// RM0456 rev 7 sections 11.8.46 and 11.8.48: 01 selects the LSI, 10 the HSI16
/// and 11 the LSE. The LSI runs at 32 kHz (DS14216 rev 5 table 86).
#[test]
fn each_lptim_counts_the_kernel_clock_that_rcc_selects() {
    for (lptim, (register, field)) in ALL.into_iter().zip(FIELDS) {
        for (value, hz) in [(0b01, 32_000), (0b10, 16_000_000), (0b11, 32_768)] {
            let mut mcu = asleep();
            hsi16_start(&mut mcu);
            lse_start(&mut mcu);
            lsi_start(&mut mcu);
            mcu.write(RCC + register, Size::Word, value << field).unwrap();
            lptim.prepare(&mut mcu, 0, &[(reg::ARR, 39), (reg::CCR1, 29)]);
            lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
            let net = lptim.output(&mcu, 0);
            let (start, period) = (mcu.now(), 40 * 1_000_000_000_000 / hz);
            pass(&mut mcu, Time::from_ps(period * 11));
            let history = mcu.nets().history(net).iter().filter(|edge| edge.0 > start);
            let rises: Vec<_> =
                history.filter(|edge| edge.1 == Level::High).map(|edge| edge.0).collect();
            assert!(rises.len() >= 10, "{} {value:b}: {} periods", lptim.name, rises.len());
            for (index, &rise) in rises.iter().enumerate() {
                let off = (rise - rises[0]).as_ps().abs_diff(period * index as u64);
                // A cycle of HCLK.
                assert!(off <= 250_000, "{} {value:b}: {off} ps off", lptim.name);
            }
        }
    }
}

/// While an LPTIM is enabled, RCC keeps the clock that it counts, and the
/// selection.
#[test]
fn an_enabled_lptim_keeps_its_clock() {
    let all_on = LSEON | LSESYSEN | LSION;
    let hsi16 = "switching off the HSI16 while a peripheral with it as kernel clock is clocked in \
                 RCC";
    let lse = "switching off the LSE while a peripheral with it as kernel clock is clocked in RCC, or MCO carries it";
    let lsi = "switching off the LSI while an LPTIM runs from it or MCO carries it";
    for (value, register, off, what) in [
        (0b01, BDCR, LSEON | LSESYSEN, lsi),
        (0b10, RCC_CR, MSISON, hsi16),
        (0b11, BDCR, LSEON | LSION, lse),
        (0b11, BDCR, LSION, lse),
    ] {
        let mut mcu = asleep();
        mcu.write(RCC + 0xE8, Size::Word, value << 8).unwrap();
        LPTIM3.clock(&mut mcu, true).unwrap();
        LPTIM3.refuses(&mut mcu, reg::CR, ENABLE, NOT_READY);
        hsi16_start(&mut mcu);
        lse_start(&mut mcu);
        lsi_start(&mut mcu);
        LPTIM3.set(&mut mcu, reg::CR, ENABLE);
        assert_eq!(mcu.write(register, Size::Word, off), refusal(what));
        let what = "a change of an LPTIM's kernel clock in RCC_CCIPR while it is enabled";
        assert_eq!(mcu.write(RCC + 0xE8, Size::Word, 0), refusal(what));
        // LPTIM1's may change.
        mcu.write(RCC + 0xE8, Size::Word, value << 8 | 1 << 10).unwrap();
        LPTIM3.set(&mut mcu, reg::CR, 0);
        assert_eq!(mcu.read(BDCR, Size::Word).unwrap() & all_on, all_on);
        mcu.write(register, Size::Word, off).unwrap();
        mcu.write(RCC + 0xE8, Size::Word, 0).unwrap();
    }
}

/// The IWDG has the LSI run without LSION (RM0456 rev 7 section 11.4.16), so
/// LSION may clear then, and the LPTIM counts on.
#[test]
fn the_watchdogs_lsi_clocks_an_lptim_without_lsion() {
    let mut mcu = asleep();
    lse_start(&mut mcu);
    lsi_start(&mut mcu);
    mcu.write(RCC + 0xE8, Size::Word, 0b01 << 10).unwrap();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 999)]);
    // IWDG_KR.
    mcu.write(0x4000_3000, Size::Word, 0xCCCC).unwrap();
    mcu.write(BDCR, Size::Word, LSEON | LSESYSEN).unwrap();
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    pass(&mut mcu, Time::from_ms(10));
    assert!((315..=320).contains(&LPTIM1.read(&mut mcu, reg::CNT)));
}

/// Section 11.4.7: LSESYSRDY rises some time after LSESYSEN is set. The LSE
/// stays ready for the LPTIMs over a reset, after which MSIK is selected again.
#[test]
fn an_lptim_needs_lsesysrdy_which_a_reset_keeps() {
    let mut mcu = asleep();
    lse_start(&mut mcu);
    let select = |mcu: &mut Standalone| {
        mcu.write(RCC + 0xE8, Size::Word, 0b11 << 10).unwrap();
        LPTIM1.clock(mcu, true).unwrap();
        step(mcu, 1);
    };
    select(&mut mcu);
    mcu.write(BDCR, Size::Word, LSEON).unwrap();
    LPTIM1.refuses(&mut mcu, reg::CR, ENABLE, NOT_READY);
    mcu.write(BDCR, Size::Word, LSEON | LSESYSEN).unwrap();
    LPTIM1.refuses(&mut mcu, reg::CR, ENABLE, NOT_READY);
    pass(&mut mcu, Time::from_us(62));
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
    mcu.reset(Reset::Software).unwrap();
    pass(&mut mcu, Time::from_us(10));
    select(&mut mcu);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
}

/// While LPTIM2 is enabled on PCLK1, the APB prescaler may not change.
#[test]
fn the_apb_prescaler_may_change_once_lptim2_is_disabled() {
    let mut mcu = asleep();
    LPTIM2.prepare(&mut mcu, 0, &[]);
    assert!(mcu.write(RCC + 0x20, Size::Word, 0b101 << 4).is_err());
    LPTIM2.set(&mut mcu, reg::CR, 0);
    mcu.write(RCC + 0x20, Size::Word, 0b101 << 4).unwrap();
}

/// An LPTIM on PCLK stands still without its clock, which is a finding.
#[test]
fn lptim2_stands_still_without_its_clock() {
    let mut mcu = asleep();
    mcu.sim.allow(FindingKind::ClockStopped);
    LPTIM2.prepare(&mut mcu, 0, &[(reg::ARR, 999)]);
    LPTIM2.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 53);
    LPTIM2.clock(&mut mcu, false).unwrap();
    step(&mut mcu, 100);
    LPTIM2.clock(&mut mcu, true).unwrap();
    step(&mut mcu, 1);
    assert!(LPTIM2.read(&mut mcu, reg::CNT).abs_diff(51) <= 1);
}

/// The registers after a reset, with RCC's gate open: RM0456 rev 7 table 616.
#[test]
fn the_registers_have_their_reset_values() {
    let mut mcu = chip();
    let what = "an LPTIM with its clock disabled in RCC";
    LPTIM1.refuses(&mut mcu, reg::CFGR, 0, what);
    for lptim in ALL {
        lptim.clock(&mut mcu, true).unwrap();
        for register in REGISTERS {
            let channels = matches!(register.offset, reg::CCMR1 | reg::CCR2);
            if lptim.name != "LPTIM4" || !channels {
                let value = lptim.read(&mut mcu, register.offset);
                assert_eq!(Some(value), register.reset, "{} {}", lptim.name, register.name);
            }
        }
    }
}
