//! The STM32G071's LPTIM1 and LPTIM2, on a whole chip whose core sleeps while
//! the test reads and writes registers at chosen cycles, as a debugger would.
//!
//! HCLK and PCLK are 16 MHz, so a kernel cycle is an HCLK cycle. LPTIM1_OUT is
//! on PA0 (AF5, DS12232 rev 5 table 13). Expected cycle numbers are worked out
//! by hand from the timing model in `lptim.rs`.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32g071::{Config, device};

const LPTIM1: u32 = 0x4000_7C00;
const LPTIM2: u32 = 0x4000_9400;
/// RM0444 rev 6 table 61: vector 17, shared with TIM6 and the DAC.
const IRQ_LPTIM1: u32 = 17;

/// LPTIM `peripheral` refusing something it does not model.
fn refused<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    let component = Component { reference: "U1".into(), value: Some("STM32G071RBT".into()) };
    let fault = ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    };
    Err(Fault::Component { component, fault })
}

struct Bench {
    mcu: Standalone,
    /// PA0, LPTIM1_OUT.
    out: NetId,
    base: u32,
}

/// A G071 sleeping in a WFI loop, with GPIOA, LPTIM1 and LPTIM2 clocked and
/// PA0 on LPTIM1_OUT.
fn bench() -> Bench {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let w =
        |mcu: &mut Standalone, addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    // RM0444 rev 6 sections 5.4.13 and 5.4.15: IOPENR's GPIOA, APBENR1's
    // LPTIM1 and LPTIM2.
    w(&mut mcu, 0x4002_1034, 1);
    w(&mut mcu, 0x4002_103C, 0b11 << 30);
    // PA0: AF5, alternate-function mode.
    w(&mut mcu, 0x5000_0020, 5);
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0000, moder & !0b11 | 0b10);
    let out = mcu.pad("PA0").unwrap();
    Bench { mcu, out, base: LPTIM1 }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(self.base + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(self.base + offset, Size::Word).unwrap()
    }

    /// Whether LPTIM1's vector is requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> IRQ_LPTIM1 & 1 != 0
    }

    /// The changes on PA0 from cycle 90 on, when [`Bench::run`] writes
    /// LPTIM_CFGR.
    fn out_history(&self) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(self.out).iter();
        let history = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
        history.filter(|&(cycle, _)| cycle >= 90).collect()
    }

    /// ENABLE at 100, then ARR and CMP, and CNTSTRT or SNGSTRT `start` at 130,
    /// which arrives at 133. With PRESC at /1 the LPTIM is enabled from 102,
    /// ARR arrives at 113 and CMP at 123.
    fn run(&mut self, cfgr: u32, arr: u32, cmp: u32, start: u32) -> &mut Self {
        self.at(90).set(reg::CFGR, cfgr);
        self.at(100).set(reg::CR, ENABLE);
        self.at(110).set(reg::ARR, arr);
        self.at(120).set(reg::CMP, cmp);
        self.at(130).set(reg::CR, ENABLE | start)
    }
}

// ---- counting and the output ----

/// The output is set when the counter exceeds LPTIM_CMP and reset when it
/// goes back to 0, with CMPM and ARRM at the matches.
///
/// RM0444 rev 6 section 26.4.10: "the LPTIM output is set as soon as the
/// counter value in LPTIM_CNT exceeds the compare value in LPTIM_CMP. The
/// LPTIM output is reset as soon as a match occurs between the LPTIM_ARR and
/// the LPTIM_CNT registers." A revision B STM32G071 on a NUCLEO-G071RB keeps
/// it set while CNT is ARR, and resets it when CNT goes back to 0 (ENG-1147,
/// 2026-12-22). With ARR 9 and CMP 4 from 133: CNT 4 at 137, 5 at 138, 9 at
/// 142, and 0 again at 143.
#[test]
fn pwm_sets_the_output_above_cmp_and_resets_it_after_arr() {
    let mut b = bench();
    b.run(0, 9, 4, CNTSTRT);
    b.at(136);
    assert_eq!(b.read(reg::ISR) & (CMPM | ARRM), 0);
    b.at(137);
    assert_eq!(b.read(reg::ISR) & (CMPM | ARRM), CMPM);
    b.at(142);
    assert_eq!(b.read(reg::ISR) & (CMPM | ARRM), CMPM | ARRM);
    assert_eq!(b.read(reg::CNT), 9);
    b.at(143);
    assert_eq!(b.read(reg::CNT), 0, "the period is ARR + 1 counts");
    b.at(155);
    let expected = [(138, Level::High), (143, Level::Low), (148, Level::High), (153, Level::Low)];
    assert_eq!(b.out_history(), expected);
}

/// A software start takes effect three kernel cycles after the write, and
/// CNTSTRT reads as 1 until then.
///
/// RM0444 rev 6 section 26.4.7: "there is a delay of 3 kernel clock cycles
/// between the LPTIM_CR register update (set one of SNGSTRT or CNTSTRT bits)
/// and the effective start of the counter", and section 26.7.5: CNTSTRT "is
/// set by software and cleared by hardware".
#[test]
fn the_counter_starts_three_kernel_cycles_after_cntstrt() {
    let mut b = bench();
    b.run(0, 9, 4, CNTSTRT);
    assert_eq!(b.read(reg::CR), ENABLE | CNTSTRT);
    b.at(133);
    assert_eq!((b.read(reg::CR), b.read(reg::CNT)), (ENABLE, 0));
    b.at(135);
    assert_eq!(b.read(reg::CNT), 2);
}

/// A write of LPTIM_ARR or LPTIM_CMP arrives three kernel cycles later and
/// sets ARROK or CMPOK. Another write before then is refused.
///
/// RM0444 rev 6 section 26.4.11: "Any successive write before respectively the
/// ARROK flag or the CMPOK flag be set, will lead to unpredictable results."
/// The latency is not given: the model takes the three kernel cycles that
/// section 26.4.7 gives a software start.
#[test]
fn arr_and_cmp_writes_arrive_three_kernel_cycles_later() {
    let mut b = bench();
    b.at(100).set(reg::CR, ENABLE);
    b.at(110).set(reg::ARR, 9);
    let refusal =
        refused("LPTIM1", "writing LPTIM_ARR before the last write to it has arrived (ARROK)");
    assert_eq!(b.at(112).write(reg::ARR, 8), refusal);
    assert_eq!(b.read(reg::ISR) & ARROK, 0);
    b.at(113);
    assert_eq!(b.read(reg::ISR) & ARROK, ARROK);
    b.set(reg::ICR, ARROK).set(reg::CMP, 3);
    assert_eq!(b.read(reg::ISR) & (ARROK | CMPOK), 0);
    b.at(116);
    assert_eq!(b.read(reg::ISR) & CMPOK, CMPOK);
    assert_eq!((b.read(reg::ARR), b.read(reg::CMP)), (9, 3));
}

/// PRESC divides the kernel clock, and the LPTIM is enabled two counter
/// clocks after ENABLE is set. A write before then arrives three kernel cycles
/// after that.
///
/// RM0444 rev 6 section 26.4.6, table 143: 010 divides by 4, and section
/// 26.4.13: "After setting the ENABLE bit, a delay of two counter clock is
/// needed before the LPTIM is actually enabled." Enabled at 100, the LPTIM is
/// enabled from 108, so an ARR written at 101 arrives at 111.
#[test]
fn the_prescaler_divides_the_counter_clock() {
    let mut b = bench();
    b.at(90).set(reg::CFGR, 0b010 << 9);
    b.at(100).set(reg::CR, ENABLE);
    b.at(101).set(reg::ARR, 9);
    b.at(110);
    assert_eq!(b.read(reg::ISR) & ARROK, 0);
    b.at(111);
    assert_eq!(b.read(reg::ISR) & ARROK, ARROK);
    b.set(reg::CR, ENABLE | CNTSTRT);
    b.at(114 + 4 * 3);
    assert_eq!(b.read(reg::CNT), 3);
    b.at(114 + 4 * 3 + 3);
    assert_eq!(b.read(reg::CNT), 3);
}

/// In one-shot mode the counter stops at 0 at the end of its first period,
/// leaving a single pulse.
///
/// RM0444 rev 6 section 26.4.8: "One-shot mode: the timer is started from a
/// trigger event and stops when reaching the ARR value", and section 26.4.10:
/// "The One-pulse mode: the output waveform is similar to the one of the PWM
/// mode for the first pulse, then the output is permanently reset".
#[test]
fn one_shot_mode_makes_one_pulse() {
    let mut b = bench();
    b.run(0, 9, 4, SNGSTRT);
    b.at(200);
    assert_eq!(b.read(reg::CNT), 0);
    assert_eq!(b.out_history(), [(138, Level::High), (143, Level::Low)], "low at the end");
    b.set(reg::CR, ENABLE | SNGSTRT);
    b.at(203 + 5);
    assert_eq!(b.out_history().last(), Some(&(208, Level::High)), "SNGSTRT starts it again");
}

/// SNGSTRT while the counter runs makes it stop at the end of the period, and
/// CNTSTRT in one-shot mode keeps it going.
///
/// RM0444 rev 6 section 26.4.8: "If the Continuous mode was previously
/// selected, setting SNGSTRT will switch the LPTIM to the One-shot mode. The
/// counter (if active) will stop as soon as it reaches ARR."
#[test]
fn the_mode_changes_on_the_fly() {
    let mut b = bench();
    b.run(0, 9, 4, SNGSTRT);
    b.at(140).set(reg::CR, ENABLE | CNTSTRT);
    b.at(150);
    assert_eq!(b.read(reg::CNT), 7, "past the first period");
    b.set(reg::CR, ENABLE | SNGSTRT);
    b.at(170);
    assert_eq!(b.read(reg::CNT), 0);
    assert_eq!(b.out_history().len(), 4, "two pulses");
}

/// In set-once mode the output stays set.
///
/// RM0444 rev 6 section 26.4.10: "The Set-once mode: the output waveform is
/// similar to the One-pulse mode except that the output is kept to the last
/// signal level".
#[test]
fn set_once_mode_keeps_the_output_set() {
    let mut b = bench();
    b.run(WAVE, 9, 4, SNGSTRT);
    b.at(200);
    assert_eq!(b.out_history(), [(138, Level::High)]);
}

/// WAVPOL inverts the output, and shows at once, before ENABLE.
///
/// RM0444 rev 6 section 26.4.10: "The change takes effect immediately, so the
/// output default value will change immediately after the polarity is
/// re-configured, even before the timer is enabled."
#[test]
fn wavpol_inverts_the_output_at_once() {
    let mut b = bench();
    b.run(WAVPOL, 9, 4, CNTSTRT);
    b.at(150);
    let expected = [(90, Level::High), (138, Level::Low), (143, Level::High), (148, Level::Low)];
    assert_eq!(b.out_history(), expected);
}

/// With PRELOAD a write that arrives while the counter runs waits for the end
/// of the period. Without it, it takes effect when it arrives.
///
/// RM0444 rev 6 section 26.4.11: "When the PRELOAD bit is set to '1', the
/// LPTIM_ARR and the LPTIM_CMP registers are updated at the end of the current
/// period, if the timer has been already started."
#[test]
fn preload_waits_for_the_end_of_the_period() {
    let mut b = bench();
    b.run(PRELOAD, 9, 4, CNTSTRT);
    b.at(134).set(reg::ARR, 19);
    b.at(150);
    assert_eq!(b.read(reg::CNT), 7, "the first period still ended at 143");
    b.at(160);
    assert_eq!(b.read(reg::CNT), 17, "the second is 20 counts");

    let mut b = bench();
    b.run(0, 9, 4, CNTSTRT);
    b.at(134).set(reg::ARR, 19);
    b.at(150);
    assert_eq!(b.read(reg::CNT), 17, "the new ARR arrived at 137");
}

// ---- interrupts ----

/// A flag requests the interrupt from the cycle after it rises, while its
/// enable is set. ICR clears it.
///
/// RM0444 rev 6 sections 26.6, 26.7.2 and 26.7.3.
#[test]
fn flags_request_the_interrupt_while_enabled() {
    let mut b = bench();
    b.at(90).set(reg::IER, CMPM);
    b.run(0, 9, 4, CNTSTRT);
    b.at(137);
    assert!(!b.requested(137) && b.requested(138));
    b.set(reg::ICR, CMPM);
    assert!(!b.requested(138));
}

/// An interrupt enabled while its flag is set is not requested until the flag
/// rises again.
///
/// RM0444 rev 6 section 26.6: "If any bit in the LPTIM_IER register
/// (Interrupt Enable Register) is set after that its corresponding flag in the
/// LPTIM_ISR register (Status Register) is set, the interrupt is not
/// asserted."
#[test]
fn an_enable_set_after_its_flag_requests_nothing() {
    let mut b = bench();
    b.run(0, 9, 4, CNTSTRT);
    b.at(150).set(reg::CR, 0).set(reg::IER, ARRM);
    assert_eq!(b.read(reg::ISR) & ARRM, ARRM);
    assert!(!b.requested(151));
    b.at(160).set(reg::CR, ENABLE);
    b.at(170).set(reg::CR, ENABLE | CNTSTRT);
    // ARR and CMP stay 9 and 4. The start arrives at 173, ARR is reached at
    // 182.
    b.at(182);
    assert!(!b.requested(182) && b.requested(183));
}

// ---- counter resets ----

/// COUNTRST resets the counter three kernel cycles later, and reads as 1
/// until then. Setting it again before it has cleared is refused.
///
/// RM0444 rev 6 section 26.7.5: the reset "only takes place after a
/// synchronization delay of 3 LPTimer core clock cycles", and "COUNTRST must
/// never be set to '1' by software before it is already cleared to '0' by
/// hardware".
#[test]
fn countrst_resets_the_counter_three_kernel_cycles_later() {
    let mut b = bench();
    b.run(0, 99, 4, CNTSTRT);
    b.at(150).set(reg::CR, ENABLE | COUNTRST);
    assert_eq!(b.read(reg::CR), ENABLE | COUNTRST);
    let refusal = refused("LPTIM1", "setting LPTIM_CR's COUNTRST before it has cleared");
    assert_eq!(b.write(reg::CR, ENABLE | COUNTRST), refusal);
    b.at(152);
    assert_eq!(b.read(reg::CNT), 19);
    b.at(153);
    assert_eq!((b.read(reg::CR), b.read(reg::CNT)), (ENABLE, 0));
}

/// With RSTARE each read of LPTIM_CNT resets the counter.
///
/// RM0444 rev 6 section 26.7.5: "When RSTARE is set to '1', any read access to
/// LPTIM_CNT register will asynchronously reset LPTIM_CNT register content."
#[test]
fn rstare_resets_the_counter_on_each_read() {
    let mut b = bench();
    b.run(0, 99, 4, CNTSTRT);
    b.at(140).set(reg::CR, ENABLE | RSTARE);
    assert_eq!(b.read(reg::CNT), 7);
    b.at(145);
    assert_eq!(b.read(reg::CNT), 5);
    assert_eq!(b.read(reg::CR), ENABLE | RSTARE);
}

/// Clearing ENABLE stops the counter at 0 and puts the output back to its
/// inactive level.
///
/// RM0444 rev 6 section 26.4.13: ENABLE "is used to enable/disable the LPTIM
/// kernel logic". What that does to LPTIM_CNT and the output is not given: the
/// model resets them.
#[test]
fn clearing_enable_resets_the_counter_and_the_output() {
    let mut b = bench();
    b.run(0, 9, 4, CNTSTRT);
    b.at(140).set(reg::CR, 0);
    assert_eq!(b.read(reg::CNT), 0);
    assert_eq!(b.out_history(), [(138, Level::High), (140, Level::Low)]);
}

// ---- what is refused ----

/// SNGSTRT and CNTSTRT written while the LPTIM is disabled are discarded.
///
/// RM0444 rev 6 section 26.4.7: "Any write on these bits when the timer is
/// disabled will be discarded by hardware."
#[test]
fn a_start_while_disabled_is_discarded() {
    let mut b = bench();
    b.at(100).set(reg::CR, CNTSTRT);
    b.at(200);
    assert_eq!((b.read(reg::CR), b.read(reg::CNT)), (0, 0));
    let refusal = refused("LPTIM1", "setting LPTIM_CR's ENABLE together with another of its bits");
    assert_eq!(b.write(reg::CR, ENABLE | CNTSTRT), refusal);
}

/// LPTIM_CFGR, LPTIM_IER and LPTIM_CFGR2 may change only while ENABLE is
/// clear, and LPTIM_ARR and LPTIM_CMP only while it is set.
///
/// RM0444 rev 6 sections 26.7.3, 26.7.4, 26.7.6, 26.7.7 and 26.7.9.
#[test]
fn registers_change_only_while_enabled_or_disabled_as_documented() {
    let mut b = bench();
    let refusal = refused("LPTIM1", "writing LPTIM_ARR while ENABLE is clear");
    assert_eq!(b.write(reg::ARR, 5), refusal);
    b.set(reg::CR, ENABLE);
    let refusal = refused("LPTIM1", "changing LPTIM_CFGR while ENABLE is set");
    assert_eq!(b.write(reg::CFGR, PRELOAD), refusal);
    let refusal = refused("LPTIM1", "changing LPTIM_IER while ENABLE is set");
    assert_eq!(b.write(reg::IER, ARRM), refusal);
    let refusal = refused("LPTIM1", "changing LPTIM_CFGR2 while ENABLE is set");
    assert_eq!(b.write(reg::CFGR2, 1), refusal);
}

/// Starting with LPTIM_ARR not above LPTIM_CMP is refused.
///
/// RM0444 rev 6 section 26.4.10: the waveforms "require that the LPTIM_ARR
/// register value be strictly greater than the LPTIM_CMP register value".
#[test]
fn arr_must_be_above_cmp() {
    let mut b = bench();
    b.at(100).set(reg::CR, ENABLE);
    b.at(110).set(reg::ARR, 4);
    b.at(120).set(reg::CMP, 4);
    let refusal = refused("LPTIM1", "an LPTIM counting with LPTIM_ARR not above LPTIM_CMP");
    assert_eq!(b.at(130).write(reg::CR, ENABLE | CNTSTRT), refusal);
}

/// The inputs the model lacks, and LPTIM2's encoder bits, are refused.
///
/// RM0444 rev 6 section 26.7.4, and table 135: LPTIM2 has no encoder, so its
/// ENC, UP, DOWN and IN2SEL bits are reserved (sections 26.7.1 to 26.7.4 and
/// 26.7.9).
#[test]
fn what_the_model_lacks_is_refused() {
    let mut b = bench();
    let cases = [
        (CKSEL, "an LPTIM clocked through Input1 (LPTIM_CFGR CKSEL)"),
        (COUNTMODE, "an LPTIM counting the edges of Input1 (LPTIM_CFGR COUNTMODE)"),
        (ENC, "the LPTIM encoder mode (LPTIM_CFGR ENC)"),
        (0b01 << 17, "an LPTIM started by an external trigger (LPTIM_CFGR TRIGEN)"),
        (TIMOUT, "the LPTIM timeout function (LPTIM_CFGR TIMOUT)"),
    ];
    for (cfgr, what) in cases {
        assert_eq!(b.write(reg::CFGR, cfgr), refused("LPTIM1", what));
    }
    b.set(reg::IER, 0b11 << 5).set(reg::CFGR2, 0b01 << 4);
    b.base = LPTIM2;
    assert_eq!(b.write(reg::CFGR, ENC), refused("LPTIM2", "a reserved bit of LPTIM_CFGR"));
    assert_eq!(b.write(reg::IER, 1 << 5), refused("LPTIM2", "a reserved bit of LPTIM_IER"));
    assert_eq!(b.write(reg::CFGR2, 1 << 4), refused("LPTIM2", "a reserved bit of LPTIM_CFGR2"));
}

// ---- without the clock ----

const RCC_CFGR: u32 = 0x4002_1008;

/// Stop or start the clocks of LPTIM1 and LPTIM2 after the edge of `cycle`.
fn gate(b: &mut Bench, on: bool, cycle: u64) -> Result<(), Fault> {
    b.at(cycle).mcu.write(0x4002_103C, Size::Word, if on { 0b11 << 30 } else { 0 })
}

/// The counter and the output stand still without the clock, and go on where
/// they were. That is a finding.
///
/// RM0444 rev 6 section 4.3, "Peripheral clock gating": "the HCLK and PCLK for
/// individual peripherals and memories can be stopped at any time to reduce the
/// power consumption". With ARR 9 and CMP 4 from 133, CNT is 5 at 138.
#[test]
fn a_running_lptim_stands_still_without_its_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.run(0, 9, 4, CNTSTRT);
    gate(&mut b, false, 138).unwrap();
    gate(&mut b, true, 500).unwrap();
    b.at(503);
    assert_eq!((b.read(reg::CNT), b.read(reg::ISR) & ARRM), (8, 0));
    b.at(504);
    assert_eq!((b.read(reg::CNT), b.read(reg::ISR) & ARRM), (9, ARRM));
    b.at(506);
    assert_eq!(b.out_history(), [(138, Level::High), (505, Level::Low)]);
    let findings: Vec<_> = b.mcu.sim.findings().iter().map(|f| (f.kind, f.by)).collect();
    assert_eq!(findings, [(FindingKind::ClockStopped, "an LPTIM")]);
}

/// An LPTIM that is enabled but does not count may lose its clock.
#[test]
fn an_idle_lptim_may_lose_its_clock() {
    let mut b = bench();
    b.run(0, 9, 4, SNGSTRT);
    gate(&mut b, false, 200).unwrap();
    gate(&mut b, true, 300).unwrap();
    assert_eq!(b.at(302).read(reg::ARR), 9);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// The gate is after the APB prescaler (RM0444 rev 6 figure 10), whose phase a
/// running LPTIM would have to keep. A reset of the LPTIM alone lets go of the
/// clocks.
#[test]
fn a_running_lptim_on_a_divided_clock_keeps_it() {
    let mut b = bench();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.run(0, 99, 4, CNTSTRT);
    let what = "stopping the clock of a running LPTIM with an APB prescaler above 1";
    assert_eq!(gate(&mut b, false, 150), refused("RCC", what));
    for value in [1 << 31, 0] {
        b.mcu.write(0x4002_102C, Size::Word, value).unwrap(); // RCC_APBRSTR1
    }
    assert_eq!(b.mcu.write(RCC_CFGR, Size::Word, 0), Ok(()));
    assert_eq!(gate(&mut b, false, 160), Ok(()));
}
