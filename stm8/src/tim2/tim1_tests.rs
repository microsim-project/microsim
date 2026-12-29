//! TIM1 on an STM8S105, at the 2 MHz of reset, where a cycle of fMASTER
//! lasts 0.5 µs. Its channels CH1 to CH4 are on PC1 to PC4 (DS5855 rev 16
//! table 6), which PC_CR1 makes push-pull. The tests set TIM1 up through the
//! debugger, at the core's cycle, while the core sleeps, and watch its
//! channels at the pins.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;

use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_chip, named};
use crate::stm8s105;

mod clock;

/// TIM1's registers. DS5855 rev 16 table 8, RM0016 rev 14 table 39.
const CR1: u32 = 0x5250;
const CR2: u32 = 0x5251;
const SMCR: u32 = 0x5252;
const ETR: u32 = 0x5253;
const IER: u32 = 0x5254;
const SR1: u32 = 0x5255;
const EGR: u32 = 0x5257;
const CCMR1: u32 = 0x5258;
const CCMR2: u32 = 0x5259;
const CCMR4: u32 = 0x525B;
const CCER1: u32 = 0x525C;
const CCER2: u32 = 0x525D;
const CNTRH: u32 = 0x525E;
const CNTRL: u32 = 0x525F;
const PSCRH: u32 = 0x5260;
const ARRH: u32 = 0x5262;
const RCR: u32 = 0x5264;
const CCR1H: u32 = 0x5265;
const CCR4H: u32 = 0x526B;
const BKR: u32 = 0x526D;
const DTR: u32 = 0x526E;
const OISR: u32 = 0x526F;
const PC_CR1: u32 = 0x500D;

/// TIM1's interrupts: update, overflow, underflow, trigger and break, and
/// capture/compare. DS5855 rev 16 table 11.
const UPDATE_IRQ: u32 = 11;

// TIM1_CR1's bits. Section 17.7.1.
const ARPE: u32 = 1 << 7;
const CMS1: u32 = 0b01 << 5;
const CMS3: u32 = 0b11 << 5;
const DIR: u32 = 1 << 4;
const OPM: u32 = 1 << 3;
const CEN: u32 = 1 << 0;
// TIM1_SR1's and TIM1_EGR's bits. Sections 17.7.6 and 17.7.8.
const UIF: u32 = 1 << 0;
const UG: u32 = 1 << 0;
const CC1IF: u32 = 1 << 1;
const CC4IF: u32 = 1 << 4;
const TIF: u32 = 1 << 6;
const TG: u32 = 1 << 6;
const TIE: u32 = 1 << 6;
// TIM1_CCMRi in output mode: OCiM in bits 6:4, OCiPE and OCiCE. Section
// 17.7.9.
const FORCE_ACTIVE: u32 = 0b101 << 4;
const PWM1: u32 = 0b110 << 4;
const OCPE: u32 = 1 << 3;
const OCCE: u32 = 1 << 7;
/// TIM1_BKR's MOE. Section 17.7.30.
const MOE: u32 = 1 << 7;

/// The most cycles a test program runs.
const MAX_CYCLES: u64 = 10_000;

/// An STM8S105 whose core sleeps in WFI, so that it can stop at any cycle,
/// with PC1 to PC4 push-pull.
fn idle() -> Standalone {
    let config = Config::new(stm8s105::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(stm8_asm!("wfi")).unwrap()).unwrap();
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    write(&mut mcu, PC_CR1, 0x1E);
    mcu
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Byte, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// Write a 16-bit register, the high byte first.
fn write16(mcu: &mut Standalone, high: u32, value: u32) {
    write(mcu, high, value >> 8);
    write(mcu, high + 1, value & 0xFF);
}

/// Read a 16-bit register, the high byte first.
fn read16(mcu: &mut Standalone, high: u32) -> u32 {
    let high_byte = read(mcu, high);
    high_byte << 8 | read(mcu, high + 1)
}

/// Run until `cycles` cycles after `from`.
fn run_to(mcu: &mut Standalone, from: u64, cycles: u64) {
    let deadline = mcu.time_of_cycle(from + cycles);
    assert_eq!(mcu.advance_to(deadline), Ok(Stop::Deadline));
}

/// Start the counter, and give the cycle at which it was started.
fn start(mcu: &mut Standalone, cr1: u32) -> u64 {
    let cycle = mcu.cycles();
    write(mcu, CR1, cr1 | CEN);
    cycle
}

/// The counter and UIF, which a read leaves set.
fn counter(mcu: &mut Standalone) -> (u32, u32) {
    (read16(mcu, CNTRH), read(mcu, SR1) & UIF)
}

/// The changes of `pin` after cycle `from`, by cycle after it.
fn changes(mcu: &Standalone, pin: &str, from: u64) -> Vec<(u64, Level)> {
    let net = mcu.pad(pin).unwrap();
    let clock = mcu.chip.clock();
    let start = mcu.time_of_cycle(from);
    let history = mcu.nets().history(net).iter().filter(|&&(time, _)| time > start);
    history.map(|&(time, level)| (clock.edge_at_or_after(time) - from, level)).collect()
}

/// Run a cycle.
fn step(mcu: &mut Standalone) {
    let now = mcu.cycles();
    run_to(mcu, now, 1);
}

fn level(mcu: &Standalone, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
}

/// RM0016 rev 14 section 17.3.3: "fCK_CNT = fCK_PSC/(PSCR[15:0]+1)", and
/// the new value counts from the next update event, which UG makes. PSCR
/// takes two writes, the high byte first.
#[test]
fn the_prescaler_divides_by_pscr_plus_1() {
    let mut mcu = idle();
    write16(&mut mcu, PSCRH, 2);
    let ug = mcu.cycles();
    write(&mut mcu, EGR, UG);
    start(&mut mcu, 0);
    run_to(&mut mcu, ug, 2);
    assert_eq!(read16(&mut mcu, CNTRH), 0);
    run_to(&mut mcu, ug, 3);
    assert_eq!(read16(&mut mcu, CNTRH), 1);
    run_to(&mut mcu, ug, 30);
    assert_eq!(read16(&mut mcu, CNTRH), 10);
    write16(&mut mcu, PSCRH, 0x1234);
    assert_eq!(read16(&mut mcu, PSCRH), 0x1234);
}

/// RM0016 rev 14 section 17.3.5: counting down, "the counter counts from
/// the auto-reload value ... down to 0. It then restarts from the
/// auto-reload value and generates a counter underflow", figure 38. UG
/// loads ARR into the counter counting down (section 17.7.8).
#[test]
fn counting_down_goes_from_arr_to_0_and_underflows_to_arr() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    write(&mut mcu, CR1, DIR);
    write(&mut mcu, EGR, UG);
    write(&mut mcu, SR1, 0);
    assert_eq!(counter(&mut mcu), (9, 0));
    let cen = start(&mut mcu, DIR);
    run_to(&mut mcu, cen, 1);
    assert_eq!(counter(&mut mcu), (8, 0));
    run_to(&mut mcu, cen, 9);
    assert_eq!(counter(&mut mcu), (0, 0));
    run_to(&mut mcu, cen, 10);
    assert_eq!(counter(&mut mcu), (9, UIF));
    assert_eq!(read(&mut mcu, CR1), DIR | CEN);
}

/// RM0016 rev 14 section 17.3.6: centre-aligned, "the counter counts from 0
/// to the auto-reload value ... This generates a counter overflow event.
/// The counter then counts down to 0 and generates a counter underflow
/// event", figures 40 and 41. DIR "is updated by hardware and gives the
/// current direction of the counter".
#[test]
fn centre_aligned_counts_up_to_arr_and_down_to_0() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 4);
    write(&mut mcu, CR1, CMS1);
    let cen = start(&mut mcu, CMS1);
    run_to(&mut mcu, cen, 3);
    assert_eq!(counter(&mut mcu), (3, 0));
    assert_eq!(read(&mut mcu, CR1) & DIR, 0);
    run_to(&mut mcu, cen, 4);
    assert_eq!(counter(&mut mcu), (4, UIF), "the overflow");
    assert_eq!(read(&mut mcu, CR1) & DIR, DIR);
    write(&mut mcu, SR1, 0);
    run_to(&mut mcu, cen, 7);
    assert_eq!(counter(&mut mcu), (1, 0));
    run_to(&mut mcu, cen, 8);
    assert_eq!(counter(&mut mcu), (0, UIF), "the underflow");
    assert_eq!(read(&mut mcu, CR1) & DIR, 0);
    run_to(&mut mcu, cen, 9);
    assert_eq!(counter(&mut mcu), (1, UIF));
}

/// RM0016 rev 14 section 17.3.7: an update event comes only when the
/// repetition counter reaches 0, which counts the overflows counting up,
/// and the overflows and underflows centre-aligned. UG reloads it from RCR.
/// With RCR = 2 every third overflow is one.
#[test]
fn the_repetition_counter_makes_every_rcr_plus_1st_end_an_update() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 4);
    write(&mut mcu, RCR, 2);
    write(&mut mcu, EGR, UG);
    write(&mut mcu, SR1, 0);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 14);
    assert_eq!(counter(&mut mcu), (4, 0), "two overflows without an update");
    run_to(&mut mcu, cen, 15);
    assert_eq!(counter(&mut mcu), (0, UIF));

    let mut mcu = idle();
    write16(&mut mcu, ARRH, 4);
    write(&mut mcu, RCR, 1);
    write(&mut mcu, CR1, CMS3);
    write(&mut mcu, EGR, UG);
    write(&mut mcu, SR1, 0);
    let cen = start(&mut mcu, CMS3);
    run_to(&mut mcu, cen, 7);
    assert_eq!(counter(&mut mcu), (1, 0), "the overflow without an update");
    run_to(&mut mcu, cen, 8);
    assert_eq!(counter(&mut mcu), (0, UIF), "the underflow with one");
}

/// RM0016 rev 14 section 17.7.13 and table 38: with MOE clear, and OSSI
/// clear, OCi is "Output disabled (not driven by the timer)", and the pin
/// is its port's: an input that PC_CR1 pulls up. MOE puts OC1 on the pin
/// (section 17.7.30), forced active and active low with CC1P.
#[test]
fn a_channel_drives_its_pin_only_with_moe() {
    let mut mcu = idle();
    write(&mut mcu, CCMR1, FORCE_ACTIVE);
    write(&mut mcu, CCER1, 0x03);
    step(&mut mcu);
    assert_eq!(level(&mcu, "PC1"), Level::High, "the port's pull-up");
    write(&mut mcu, BKR, MOE);
    step(&mut mcu);
    assert_eq!(level(&mcu, "PC1"), Level::Low);
    write(&mut mcu, BKR, 0);
    step(&mut mcu);
    assert_eq!(level(&mcu, "PC1"), Level::High);
}

/// RM0016 rev 14 section 17.5.7: counting down, "In PWM mode 1, the
/// reference signal OCiREF is low as long as TIM1_CNT> TIM1_CCRi.
/// Otherwise, it becomes high." ARR = 9 and CCR1 = 3: high for the 4 ticks
/// from 3 to 0.
#[test]
fn pwm_mode_1_counting_down_is_active_while_the_counter_is_at_most_ccri() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    write16(&mut mcu, CCR1H, 3);
    write(&mut mcu, CCMR1, PWM1 | OCPE);
    write(&mut mcu, CCER1, 0x01);
    write(&mut mcu, CR1, DIR);
    write(&mut mcu, EGR, UG);
    write(&mut mcu, BKR, MOE);
    let cen = start(&mut mcu, DIR | ARPE);
    run_to(&mut mcu, cen, 30);
    let edges = changes(&mcu, "PC1", cen);
    let expected = [(6, Level::High), (10, Level::Low), (16, Level::High), (20, Level::Low)];
    assert_eq!(edges[..4], expected, "{edges:?}");
}

/// RM0016 rev 14 section 17.5.7 and figure 71: centre-aligned PWM mode 1
/// with ARR = 8 and CCR1 = 4 is active below 4 counting up and at 4 and
/// below counting down. In centre-aligned mode 1, CC1IF is set only
/// counting down.
#[test]
fn centre_aligned_pwm_is_symmetric_and_mode_1_flags_counting_down() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 8);
    write16(&mut mcu, CCR1H, 4);
    write(&mut mcu, CCMR1, PWM1 | OCPE);
    write(&mut mcu, CCER1, 0x01);
    write(&mut mcu, CR1, CMS1);
    write(&mut mcu, EGR, UG);
    write(&mut mcu, SR1, 0);
    write(&mut mcu, BKR, MOE);
    let cen = start(&mut mcu, CMS1 | ARPE);
    run_to(&mut mcu, cen, 5);
    assert_eq!(read(&mut mcu, SR1) & CC1IF, 0, "no flag counting up");
    run_to(&mut mcu, cen, 12);
    assert_eq!(read(&mut mcu, SR1) & CC1IF, CC1IF, "the flag counting down");
    run_to(&mut mcu, cen, 40);
    let edges = changes(&mcu, "PC1", cen);
    let expected = [(4, Level::Low), (12, Level::High), (20, Level::Low), (28, Level::High)];
    assert_eq!(edges[..4], expected, "{edges:?}");
}

/// RM0016 rev 14 figure 71: centre-aligned, the counter already counts
/// down at ARR and up at 0. CCR1 = ARR holds PWM mode 1 high, with CC1IF set
/// at ARR in mode 1, counting down. CCR1 = 0 holds it low, with CC1IF set
/// at 0 in mode 3 but not in mode 1, which flags counting down.
#[test]
fn centre_aligned_the_counter_turns_at_arr_and_0() {
    for (ccr, cms, flag_at, held) in [
        (8, CMS1, Some(8), Level::High),
        (0, CMS1, None, Level::Low),
        (0, CMS3, Some(16), Level::Low),
    ] {
        let mut mcu = idle();
        write16(&mut mcu, ARRH, 8);
        write16(&mut mcu, CCR1H, ccr);
        write(&mut mcu, CCMR1, PWM1 | OCPE);
        write(&mut mcu, CCER1, 0x01);
        write(&mut mcu, CR1, cms);
        write(&mut mcu, EGR, UG);
        write(&mut mcu, SR1, 0);
        write(&mut mcu, BKR, MOE);
        let cen = start(&mut mcu, cms | ARPE);
        let mut flagged = None;
        for cycle in 1..=17 {
            run_to(&mut mcu, cen, cycle);
            if flagged.is_none() && read(&mut mcu, SR1) & CC1IF != 0 {
                flagged = Some(cycle);
            }
        }
        assert_eq!(flagged, flag_at, "CCR1 {ccr}, CMS {cms:#x}");
        assert_eq!(changes(&mcu, "PC1", cen), [], "CCR1 {ccr}");
        assert_eq!(level(&mcu, "PC1"), held, "CCR1 {ccr}");
    }
}

/// RM0016 rev 14 section 17.7.6, CC1IF: "When the contents of TIMx_CCRi are
/// greater than the contents of TIMx_ARR, the CCiIF bit goes high on the
/// counter overflow". CCR2 to CCR4, at 0, match at the overflow too.
#[test]
fn ccri_above_arr_sets_cciif_at_the_overflow() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    write16(&mut mcu, CCR1H, 20);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 9);
    assert_eq!(read(&mut mcu, SR1) & CC1IF, 0);
    run_to(&mut mcu, cen, 10);
    assert_eq!(read(&mut mcu, SR1) & (UIF | CC1IF), UIF | CC1IF);
}

/// RM0016 rev 14 section 17.7.12: CC4S = 10 maps IC4 on TI3, the input of
/// channel 3 on PC3. A rising edge captures the counter in CCR4 and sets
/// CC4IF. The model sees an edge at the first cycle after it.
#[test]
fn channel_4_captures_from_channel_3s_input() {
    let mut mcu = idle();
    let pc3 = mcu.pad("PC3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pc3, bench, Electrical::PLACEHOLDER);
    mcu.driver_schedule(driver, Drive::Low, mcu.time_of_cycle(mcu.cycles()));
    write(&mut mcu, CCMR4, 0x02);
    write(&mut mcu, CCER2, 0x10);
    let cen = start(&mut mcu, 0);
    let at = mcu.time_of_cycle(cen + 100) + Time::from_ns(200);
    mcu.driver_schedule(driver, Drive::High, at);
    run_to(&mut mcu, cen, 150);
    assert_eq!(read(&mut mcu, SR1), CC4IF);
    assert_eq!(read16(&mut mcu, CCR4H), 101);
}

/// RM0016 rev 14 section 17.7.8, TG: "The TIF flag is set in TIM1_SR1
/// register. An interrupt is generated if enabled by the TIE bit", on the
/// update vector, IRQ 11 (DS5855 rev 16 table 11), from the next cycle.
#[test]
fn tg_sets_tif_which_requests_the_update_interrupt() {
    let mut mcu = idle();
    write(&mut mcu, IER, TIE);
    let tg = mcu.cycles();
    write(&mut mcu, EGR, TG);
    assert_eq!(read(&mut mcu, SR1), TIF);
    let requested = |mcu: &Standalone, cycle| mcu.chip.io.interrupts(cycle).low() & 1 << UPDATE_IRQ;
    assert_eq!(requested(&mcu, tg), 0);
    assert_ne!(requested(&mcu, tg + 1), 0);
    write(&mut mcu, SR1, 0);
    assert_eq!(requested(&mcu, tg + 2), 0);
}

/// RM0016 rev 14 section 17.3.1: the counter's high byte buffers the low
/// byte, as TIM2's.
#[test]
fn reading_cntrh_buffers_cntrl() {
    let mut mcu = idle();
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 0x1FE);
    assert_eq!(read(&mut mcu, CNTRH), 0x01);
    run_to(&mut mcu, cen, 0x203);
    assert_eq!(read(&mut mcu, CNTRL), 0xFE);
}

/// What TIM1's model leaves out faults.
#[test]
fn what_is_not_modelled_faults() {
    let mut mcu = idle();
    let unmodelled =
        |what| Err(in_chip(stm8s105::PART, named("TIM1", PeripheralFault::Unmodelled { what })));
    let mut fault = |addr, value| mcu.write(addr, Size::Byte, value);
    assert_eq!(fault(SMCR, 0x80), unmodelled("TIM1's master/slave mode (MSM)"));
    let outside = "TIM1's trigger selection (TS) without a trigger mode";
    assert_eq!(fault(SMCR, 0x50), unmodelled(outside));
    assert_eq!(fault(SMCR, 0x51), unmodelled(outside), "in encoder mode 1");
    assert_eq!(fault(SMCR, 0x08), unmodelled("setting a reserved bit of TIM1"));
    // Without AFR5, ETR is on no pin of the STM8S105 (DS5855 rev 16 table
    // 5).
    let unpinned = "TIM1's external trigger (ETR) without a pin";
    for sms in 0b100..=0b111 {
        assert_eq!(fault(SMCR, 0x70 | sms), unmodelled(unpinned));
        assert_eq!(fault(SMCR, 0x30 | sms), unmodelled("TIM1's internal triggers (ITRi)"));
    }
    assert_eq!(fault(SMCR, 0), Ok(()));
    assert_eq!(fault(ETR, 0x40), unmodelled(unpinned));
    assert_eq!(fault(ETR, 0), Ok(()));
    assert_eq!(fault(CR2, 0x01), unmodelled("TIM1's preloaded control bits (CCPC and COMS)"));
    assert_eq!(fault(CR2, 0x20), Ok(()), "MMS selects TRGO, which nothing takes");
    assert_eq!(fault(EGR, 0x20), unmodelled("TIM1's commutation event (COMG)"));
    assert_eq!(fault(BKR, 0x01), unmodelled("TIM1's write protection (LOCK)"));
    assert_eq!(fault(CCMR1, OCCE), unmodelled("clearing TIM1's OCiREF on ETR (OCiCE)"));
    assert_eq!(fault(CCMR1, 0x03), unmodelled("TIM1's capture from TRC, the trigger"));
    assert_eq!(fault(CR1, OPM), unmodelled("TIM1's one-pulse mode (OPM)"));
    assert_eq!(fault(CR1, CMS1 | DIR), unmodelled("changing TIM1's CMS and DIR at once"));
    assert_eq!(fault(DTR, 0x10), Ok(()));
    assert_eq!(fault(OISR, 0x80), unmodelled("setting a reserved bit of TIM1"));
    assert_eq!(fault(CR1, CEN), Ok(()));
    assert_eq!(
        fault(CR1, CEN | CMS1),
        unmodelled("switching TIM1 to centre-aligned mode while the counter runs")
    );
    assert_eq!(fault(CR1, 0), Ok(()));
    assert_eq!(fault(CR1, CMS1 | CEN), Ok(()));
    assert_eq!(fault(CNTRL, 1), unmodelled("writing TIM1's counter while it runs centre-aligned"));
}

// ---- encoder interface ----

/// TIM1 with `smcr`, such as an encoder mode, with CC1S = CC2S = 01 as
/// figure 80 has them, counting from `cnt`, and the board's drivers on TI1
/// and TI2, PC1 and PC2, both low. RM0016 rev 14 section 17.5.10.
fn encoder(smcr: u32, cnt: u32) -> (Standalone, [DriverId; 2]) {
    let mut mcu = idle();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let drivers = ["PC1", "PC2"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.driver_schedule(driver, Drive::Low, mcu.time_of_cycle(mcu.cycles()));
        driver
    });
    step(&mut mcu);
    write(&mut mcu, SMCR, smcr);
    write(&mut mcu, CCMR1, 0x01);
    write(&mut mcu, CCMR2, 0x01);
    write16(&mut mcu, CNTRH, cnt);
    start(&mut mcu, 0);
    (mcu, drivers)
}

/// Drive TI1 (0) or TI2 (1) to each level of `steps` in turn, one every 10
/// cycles from 10 cycles on, between two edges of the clock, and give the
/// counter and DIR after each.
fn turn(mcu: &mut Standalone, drivers: [DriverId; 2], steps: &[(usize, bool)]) -> Vec<(u32, bool)> {
    steps
        .iter()
        .map(|&(input, high)| {
            let now = mcu.cycles();
            let at = mcu.time_of_cycle(now + 10) + Time::from_ns(200);
            let drive = if high { Drive::High } else { Drive::Low };
            mcu.driver_schedule(drivers[input], drive, at);
            run_to(mcu, now, 15);
            (read16(mcu, CNTRH), read(mcu, CR1) & DIR != 0)
        })
        .collect()
}

/// A turn forwards: TI1 leads TI2 by a quarter of a period.
const FORWARDS: [(usize, bool); 4] = [(0, true), (1, true), (0, false), (1, false)];
/// A turn backwards: TI2 leads TI1.
const BACKWARDS: [(usize, bool); 4] = [(1, true), (0, true), (1, false), (0, false)];

/// RM0016 rev 14 section 17.5.10, table 37: in encoder mode 3 the counter
/// counts on both TI1FP1 and TI2FP2, up on TI1 rising with TI2 low, on TI2
/// rising with TI1 high, on TI1 falling with TI2 high and on TI2 falling
/// with TI1 low, and down the other way. DIR reads the direction.
#[test]
fn encoder_mode_3_counts_each_edge_of_ti1_and_ti2_by_the_other_level() {
    let (mut mcu, drivers) = encoder(0b011, 100);
    let up = [(101, false), (102, false), (103, false), (104, false)];
    assert_eq!(turn(&mut mcu, drivers, &FORWARDS), up);
    let down = [(103, true), (102, true), (101, true), (100, true)];
    assert_eq!(turn(&mut mcu, drivers, &BACKWARDS), down);
}

/// RM0016 rev 14 section 17.7.3, SMS = 001: "Counter counts up or down on
/// TI2FP2 edge depending on TI1FP1 level". Section 17.5.10: DIR is
/// calculated at each transition of either input "without this being
/// dependent on whether the counter is counting pulses on TI1, TI2 or
/// both".
#[test]
fn encoder_mode_1_counts_on_ti2_and_takes_dir_from_both() {
    let (mut mcu, drivers) = encoder(0b001, 100);
    let up = [(100, false), (101, false), (101, false), (102, false)];
    assert_eq!(turn(&mut mcu, drivers, &FORWARDS), up);
    let down = [(101, true), (101, true), (100, true), (100, true)];
    assert_eq!(turn(&mut mcu, drivers, &BACKWARDS), down);
}

/// RM0016 rev 14 section 17.7.3, SMS = 010: "Counter counts up or down on
/// TI1FP1 edge depending on TI2FP2 level".
#[test]
fn encoder_mode_2_counts_on_ti1() {
    let (mut mcu, drivers) = encoder(0b010, 100);
    let up = [(101, false), (101, false), (102, false), (102, false)];
    assert_eq!(turn(&mut mcu, drivers, &FORWARDS), up);
}

/// RM0016 rev 14 section 17.5.10, figure 81: with CC1P set, TI1FP1 is TI1
/// inverted, and the same turn counts the other way.
#[test]
fn cc1p_inverts_ti1_and_so_the_direction() {
    let (mut mcu, drivers) = encoder(0b011, 100);
    write(&mut mcu, CCER1, 0x02);
    let down = [(99, true), (98, true), (97, true), (96, true)];
    assert_eq!(turn(&mut mcu, drivers, &FORWARDS), down);
}

/// RM0016 rev 14 section 17.5.10: "The counter counts continuously between
/// 0 and the auto-reload value", so counting down from 0 it underflows to
/// ARR, and up from ARR it overflows to 0, each an update event that sets
/// UIF.
#[test]
fn an_encoder_counts_between_0_and_arr_with_updates() {
    let (mut mcu, drivers) = encoder(0b011, 0);
    write16(&mut mcu, ARRH, 9);
    let down = turn(&mut mcu, drivers, &BACKWARDS[..1]);
    assert_eq!(down, [(9, true)]);
    assert_eq!(read(&mut mcu, SR1) & UIF, UIF);
    write(&mut mcu, SR1, 0);
    let up = turn(&mut mcu, drivers, &BACKWARDS[1..3]);
    assert_eq!(up, [(8, true), (7, true)]);
    assert_eq!(read(&mut mcu, SR1) & UIF, 0);
}

/// RM0016 rev 14 section 17.5.10: "The capture, compare, prescaler, and
/// trigger output features continue to work as normal in this mode", so
/// with PSCR = 1, after an update event takes it, every second count pulse
/// steps the counter.
#[test]
fn the_prescaler_divides_the_count_pulses() {
    let (mut mcu, drivers) = encoder(0b011, 0);
    write16(&mut mcu, PSCRH, 1);
    write(&mut mcu, EGR, UG);
    let up = [(0, false), (1, false), (1, false), (2, false)];
    assert_eq!(turn(&mut mcu, drivers, &FORWARDS), up);
}

/// RM0016 rev 14 section 17.5.10: "When needed, the input filter can also
/// be programmed". With IC1F = 0011, fSAMPLING = fMASTER and N = 8
/// (section 17.7.9), TI1's edge counts at the eighth sample at its new
/// level, and a pulse that fewer samples catch does not count.
#[test]
fn the_input_filter_delays_and_drops_the_encoders_edges() {
    let (mut mcu, drivers) = encoder(0b011, 100);
    write(&mut mcu, CR1, 0);
    write(&mut mcu, CCMR1, 0x31);
    write(&mut mcu, CR1, CEN);
    let from = mcu.cycles();
    mcu.driver_schedule(drivers[0], Drive::High, mcu.time_of_cycle(from + 10) + Time::from_ns(200));
    run_to(&mut mcu, from, 17);
    assert_eq!(read16(&mut mcu, CNTRH), 100, "seven samples");
    run_to(&mut mcu, from, 19);
    assert_eq!(read16(&mut mcu, CNTRH), 101);
    let from = mcu.cycles();
    mcu.driver_schedule(drivers[0], Drive::Low, mcu.time_of_cycle(from + 10) + Time::from_ns(200));
    mcu.driver_schedule(drivers[0], Drive::High, mcu.time_of_cycle(from + 15) + Time::from_ns(200));
    run_to(&mut mcu, from, 40);
    assert_eq!(read16(&mut mcu, CNTRH), 101, "five samples");
}

/// RM0016 rev 14 section 17.7.1, DIR: "This bit is read-only when the
/// timer is configured in center-aligned mode or encoder mode".
#[test]
fn dir_is_read_only_in_encoder_mode() {
    let (mut mcu, drivers) = encoder(0b011, 100);
    write(&mut mcu, CR1, CEN | DIR);
    assert_eq!(read(&mut mcu, CR1) & DIR, 0);
    assert_eq!(turn(&mut mcu, drivers, &FORWARDS[..1]), [(101, false)]);
}

/// Encoder mode without what the model needs faults once the counter is
/// enabled: in centre-aligned mode, which section 17.7.1, CMS, rules out,
/// or with CC1S or CC2S other than 01. So does changing SMS or IC1F while
/// the counter runs.
#[test]
fn encoder_mode_without_what_it_needs_faults() {
    let unmodelled =
        |what| Err(in_chip(stm8s105::PART, named("TIM1", PeripheralFault::Unmodelled { what })));
    let (mut mcu, _) = encoder(0b011, 0);
    let mut fault = |addr, value| mcu.write(addr, Size::Byte, value);
    let running = "changing TIM1's SMCR while the counter runs";
    assert_eq!(fault(SMCR, 0b001), unmodelled(running));
    let filter = "changing TIM1's IC1F or IC2F while its slave mode controller reads it";
    assert_eq!(fault(CCMR1, 0x31), unmodelled(filter));
    assert_eq!(fault(CR1, 0), Ok(()));
    assert_eq!(fault(CCMR2, 0x02), Ok(()), "set up while the counter is stopped");
    let mapped = "TIM1's encoder mode with CC1S or CC2S other than 01";
    assert_eq!(fault(CR1, CEN), unmodelled(mapped));
    let (mut mcu, _) = encoder(0b011, 0);
    let mut fault = |addr, value| mcu.write(addr, Size::Byte, value);
    assert_eq!(fault(CR1, 0), Ok(()));
    let centre = "TIM1's encoder mode in centre-aligned mode";
    assert_eq!(fault(CR1, CMS1), Ok(()));
    assert_eq!(fault(CR1, CMS1 | CEN), unmodelled(centre));
}

/// Closing TIM1's gate, PCKEN17 (RM0016 rev 14 section 9.9.7), in encoder
/// mode faults, as the model would count the edges that the timer missed
/// without its clock.
#[test]
fn gating_off_tim1s_clock_in_encoder_mode_faults() {
    let (mut mcu, _) = encoder(0b011, 0);
    let what = "stopping TIM1's clock in encoder mode";
    assert_eq!(
        mcu.write(0x50C7, Size::Byte, 0x7F),
        Err(in_chip(stm8s105::PART, named("CLK", PeripheralFault::Unmodelled { what })))
    );
}

// ---- external clock mode 1 ----

/// SMCR's external clock mode 1, SMS = 111, with TRGI from TS: 100 for
/// TI1F_ED, 101 for TI1FP1 and 110 for TI2FP2. RM0016 rev 14 section 17.7.3.
const fn external(ts: u32) -> u32 {
    ts << 4 | 0b111
}

/// RM0016 rev 14 section 17.4.3: in external clock mode 1 with TS = 110,
/// "When a rising edge occurs on TI2, the counter counts once and the
/// trigger flag is set (TIF bit in the TIM1_SR1 register)". A falling edge
/// does not count.
#[test]
fn external_clock_mode_1_counts_the_rises_of_ti2fp2_and_sets_tif() {
    let (mut mcu, drivers) = encoder(external(0b110), 100);
    let counts = turn(&mut mcu, drivers, &[(1, true)]);
    assert_eq!(counts, [(101, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
    write(&mut mcu, SR1, 0);
    let counts = turn(&mut mcu, drivers, &[(1, false), (0, true), (1, true)]);
    assert_eq!(counts, [(101, false), (101, false), (102, false)]);
}

/// RM0016 rev 14 section 17.4.3, step 3: CC2P selects the polarity, and
/// with it set the falls of TI2 count.
#[test]
fn cc2p_makes_external_clock_mode_1_count_the_falls() {
    let (mut mcu, drivers) = encoder(external(0b110), 100);
    write(&mut mcu, CCER1, 0x20);
    let counts = turn(&mut mcu, drivers, &[(1, true), (1, false)]);
    assert_eq!(counts, [(100, false), (101, false)]);
}

/// RM0016 rev 14 section 17.7.3: "TI1F_ED outputs 1 pulse for each
/// transition on TI1F", so with TS = 100 both edges of TI1 count. The
/// counter counts down with DIR set, as it is not read-only outside the
/// encoder and centre-aligned modes (section 17.7.1).
#[test]
fn ti1f_ed_counts_both_edges_of_ti1() {
    let (mut mcu, drivers) = encoder(external(0b100), 100);
    write(&mut mcu, CR1, CEN | DIR);
    let counts = turn(&mut mcu, drivers, &[(0, true), (0, false), (1, true)]);
    assert_eq!(counts, [(99, true), (98, true), (98, true)]);
}

/// RM0016 rev 14 section 17.7.6, TIF: "This flag is set by hardware on a
/// trigger event (the active edge is detected on a TRGI signal". It is set
/// with CEN clear too, while the counter, which counts only with CEN set
/// (section 17.4.3, step 6), stays.
#[test]
fn trgi_sets_tif_but_counts_only_with_cen() {
    let (mut mcu, drivers) = encoder(external(0b101), 100);
    write(&mut mcu, CR1, 0);
    let counts = turn(&mut mcu, drivers, &[(0, true)]);
    assert_eq!(counts, [(100, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
}

/// External clock mode 1 with the counter enabled needs the channel of its
/// input mapped on it, CCiS = 01, as step 1 of RM0016 rev 14 section
/// 17.4.3's procedure has it. Closing TIM1's gate in it faults, as the
/// model would count the edges that the timer missed.
#[test]
fn external_clock_mode_1_without_what_it_needs_faults() {
    let unmodelled = |what, peripheral| {
        let fault = PeripheralFault::Unmodelled { what };
        Err(in_chip(stm8s105::PART, named(peripheral, fault)))
    };
    let (mut mcu, _) = encoder(external(0b110), 0);
    let stopped = "stopping TIM1's clock in external clock mode 1";
    assert_eq!(mcu.write(0x50C7, Size::Byte, 0x7F), unmodelled(stopped, "CLK"));
    let (mut mcu, _) = encoder(external(0b110), 0);
    let mut fault = |addr, value| mcu.write(addr, Size::Byte, value);
    assert_eq!(fault(CR1, 0), Ok(()));
    assert_eq!(fault(CCMR2, 0x02), Ok(()));
    let mapped = "TIM1's external clock mode 1 with CC1S or CC2S other than 01";
    assert_eq!(fault(CR1, CEN), unmodelled(mapped, "TIM1"));
}

// ---- reset, gated and trigger modes ----

/// SMCR's slave mode `sms` with TRGI from TS = `ts`. RM0016 rev 14 section
/// 17.7.3.
const fn slave(sms: u32, ts: u32) -> u32 {
    ts << 4 | sms
}

const RESET: u32 = 0b100;
const GATED: u32 = 0b101;
const TRIGGERED: u32 = 0b110;
/// TS for TI1FP1 and TI2FP2.
const TI1FP1: u32 = 0b101;
const TI2FP2: u32 = 0b110;

/// RM0016 rev 14 section 17.4.5, trigger reset mode: "When TI1 rises, the
/// counter is cleared and restarts from 0. In the meantime, the trigger
/// flag is set", and with URS clear "a UEV is generated", which sets UIF.
/// The rise is seen at the first cycle after it, cycle 11 of the turn, and
/// the counter steps from the next. A fall does not reset it.
#[test]
fn reset_mode_clears_the_counter_at_each_rise_of_ti1() {
    let (mut mcu, drivers) = encoder(slave(RESET, TI1FP1), 0);
    write(&mut mcu, SR1, 0);
    let counts = turn(&mut mcu, drivers, &[(0, true)]);
    assert_eq!(counts, [(4, false)]);
    assert_eq!(read(&mut mcu, SR1) & (TIF | UIF), TIF | UIF);
    let counts = turn(&mut mcu, drivers, &[(0, false), (1, true)]);
    assert_eq!(counts, [(19, false), (34, false)]);
}

/// RM0016 rev 14 section 17.7.1, URS: with it set, only an overflow or
/// underflow sets UIF, so the reset of reset mode sets TIF alone.
#[test]
fn reset_mode_with_urs_set_leaves_uif_clear() {
    let (mut mcu, drivers) = encoder(slave(RESET, TI1FP1), 0);
    write(&mut mcu, CR1, CEN | 1 << 2);
    write(&mut mcu, SR1, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(0, true)]), [(4, false)]);
    assert_eq!(read(&mut mcu, SR1) & (TIF | UIF), TIF);
}

/// RM0016 rev 14 section 17.7.3, SMS = 100: "Rising edge of the selected
/// trigger signal (TRGI) re-initializes the counter". Nothing there makes
/// it wait for CEN, so the model resets a stopped counter too.
#[test]
fn reset_mode_resets_a_stopped_counter_too() {
    let (mut mcu, drivers) = encoder(slave(RESET, TI2FP2), 0);
    write(&mut mcu, CR1, 0);
    write16(&mut mcu, CNTRH, 100);
    assert_eq!(turn(&mut mcu, drivers, &[(1, true)]), [(0, false)]);
}

/// RM0016 rev 14 section 17.4.5, trigger gated mode, as its example: with
/// CC1P set, "The counter starts counting on the internal clock as long as
/// TI1 is low. It stops as soon as TI1 becomes high", keeping its count
/// (section 17.7.3, SMS = 101), and "The TIF flag is set when the counter
/// starts or stops".
#[test]
fn gated_mode_counts_while_trgi_is_high() {
    let (mut mcu, drivers) = encoder(slave(GATED, TI1FP1), 0);
    write(&mut mcu, CR1, 0);
    write(&mut mcu, CCER1, 0x02);
    write16(&mut mcu, CNTRH, 100);
    write(&mut mcu, SR1, 0);
    start(&mut mcu, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(0, true)]), [(111, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
    write(&mut mcu, SR1, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(1, true)]), [(111, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, 0, "TI2 is not TRGI");
    assert_eq!(turn(&mut mcu, drivers, &[(0, false)]), [(115, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
}

/// RM0016 rev 14 section 17.4.5: "in trigger gated mode, the counter does
/// not start if CEN = 0 irrespective of the trigger input level", while
/// TIF is set at both edges of TRGI (section 17.7.6, TIF).
#[test]
fn gated_mode_does_not_count_with_cen_clear() {
    let (mut mcu, drivers) = encoder(slave(GATED, TI1FP1), 100);
    write(&mut mcu, CR1, 0);
    write(&mut mcu, SR1, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(0, true)]), [(100, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
    write(&mut mcu, SR1, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(0, false)]), [(100, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
}

/// RM0016 rev 14 section 17.4.5, trigger standard mode, as its example,
/// which leaves CC2S at 00: "When a rising edge occurs on TI2, the counter
/// starts counting on the internal clock and the TIF flag is set". Section
/// 17.7.1, CEN: "trigger mode can set the CEN bit automatically by
/// hardware". The counter steps a cycle after the rise is seen, as after a
/// write of CEN.
#[test]
fn trigger_mode_starts_the_counter_at_a_rise_of_ti2() {
    let (mut mcu, drivers) = encoder(slave(TRIGGERED, TI2FP2), 0);
    write(&mut mcu, CR1, 0);
    write(&mut mcu, CCMR2, 0);
    write16(&mut mcu, CNTRH, 100);
    write(&mut mcu, SR1, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(0, true)]), [(100, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(1, true)]), [(104, false)]);
    assert_eq!(read(&mut mcu, CR1) & CEN, CEN);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
    assert_eq!(turn(&mut mcu, drivers, &[(1, false)]), [(119, false)]);
}

/// RM0016 rev 14 section 17.7.3, SMS = 110: "Only the start of the counter
/// is controlled", so stopping it takes CEN, and with it clear the next rise
/// starts it again. TI1F_ED, TS = 100, has a rise at each transition of TI1.
#[test]
fn trigger_mode_on_ti1f_ed_starts_at_either_edge() {
    let (mut mcu, drivers) = encoder(slave(TRIGGERED, 0b100), 0);
    write(&mut mcu, CR1, 0);
    write16(&mut mcu, CNTRH, 100);
    assert_eq!(turn(&mut mcu, drivers, &[(0, true)]), [(104, false)]);
    write(&mut mcu, CR1, 0);
    let stopped = read16(&mut mcu, CNTRH);
    assert_eq!(turn(&mut mcu, drivers, &[(0, false)]), [(stopped + 4, false)]);
}

/// What the reset, gated and trigger modes need faults without it: gated
/// mode on TI1F_ED, which RM0016 rev 14 section 17.7.3, SMS, rules out, and
/// TRGI's channel mapped on the other input or in output mode with OCiM
/// set, where bits 7:4 of CCMRi would be IC1F's. Closing TIM1's gate in
/// these modes faults too, as the model would see the edges the timer
/// missed.
#[test]
fn the_trigger_modes_without_what_they_need_fault() {
    let unmodelled = |what, peripheral| {
        let fault = PeripheralFault::Unmodelled { what };
        Err(in_chip(stm8s105::PART, named(peripheral, fault)))
    };
    let mut mcu = idle();
    let mut fault = |addr, value| mcu.write(addr, Size::Byte, value);
    let gated = "TIM1's gated mode on TI1F_ED";
    assert_eq!(fault(SMCR, slave(GATED, 0b100)), unmodelled(gated, "TIM1"));
    assert_eq!(fault(SMCR, 0), Ok(()));
    assert_eq!(fault(CCMR1, PWM1), Ok(()));
    let mapped = "TIM1's TRGI from a channel on the other input or in output mode with OCiM set";
    assert_eq!(fault(SMCR, slave(RESET, TI1FP1)), unmodelled(mapped, "TIM1"));
    assert_eq!(fault(CCMR1, 0x02), unmodelled(mapped, "TIM1"));
    assert_eq!(fault(CCMR1, 0x01), Ok(()));
    let stopped = "stopping TIM1's clock in its reset, gated or trigger mode";
    assert_eq!(fault(0x50C7, 0x7F), unmodelled(stopped, "CLK"));
}

// ---- external trigger input ----

/// OPT2 and NOPT2. DS5855 rev 16 table 12.
const OPT2: u32 = 0x4803;
const NOPT2: u32 = 0x4804;
/// TIM1_ETR's bits. RM0016 rev 14 section 17.7.4.
const ETP: u32 = 1 << 7;
const ECE: u32 = 1 << 6;
/// ETPS = 01, ETRP at half ETR's frequency.
const ETPS_2: u32 = 0b01 << 4;
/// TS = 111, ETRF.
const ETRF: u32 = 0b111;

/// An STM8S105 with AFR5, which puts TIM1_ETR on PB3 (DS5855 rev 16 table
/// 13), whose core sleeps in WFI, with PC1 to PC4 push-pull and the board's
/// drivers on ETR and on TI1, PC1, both low. TIM1 has `etr` in TIM1_ETR and
/// `smcr` in TIM1_SMCR, and counts from 100 with CEN set.
fn external_trigger(etr: u32, smcr: u32) -> (Standalone, [DriverId; 2]) {
    let config = Config::new(stm8s105::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(stm8_asm!("wfi")).unwrap()).unwrap();
    write(&mut mcu, OPT2, 1 << 5);
    write(&mut mcu, NOPT2, !(1 << 5) & 0xFF);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    write(&mut mcu, PC_CR1, 0x1E);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let drivers = ["PB3", "PC1"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.driver_schedule(driver, Drive::Low, mcu.time_of_cycle(mcu.cycles()));
        driver
    });
    step(&mut mcu);
    write(&mut mcu, CCMR1, 0x01);
    write(&mut mcu, ETR, etr);
    write(&mut mcu, SMCR, smcr);
    write16(&mut mcu, CNTRH, 100);
    write(&mut mcu, SR1, 0);
    start(&mut mcu, 0);
    (mcu, drivers)
}

/// RM0016 rev 14 section 17.4.4: with ECE set, "The counter can count at
/// each rising or falling edge on the ETR", here each rise, as ETP is clear
/// (section 17.7.4). The counter does not count fMASTER then.
#[test]
fn external_clock_mode_2_counts_the_rises_of_etr() {
    let (mut mcu, drivers) = external_trigger(ECE, 0);
    let counts = turn(&mut mcu, drivers, &[(0, true), (0, false), (0, true)]);
    assert_eq!(counts, [(101, false), (101, false), (102, false)]);
}

/// RM0016 rev 14 section 17.7.4, ETP: "1: ETR is inverted, active at low
/// level or falling edge".
#[test]
fn etp_makes_external_clock_mode_2_count_the_falls() {
    let (mut mcu, drivers) = external_trigger(ECE | ETP, 0);
    let counts = turn(&mut mcu, drivers, &[(0, true), (0, false), (0, true)]);
    assert_eq!(counts, [(100, false), (101, false), (101, false)]);
}

/// RM0016 rev 14 section 17.4.4's procedure: with ETPS = 01 and ECE set,
/// "The counter counts once every two ETR rising edges".
#[test]
fn the_etr_prescaler_counts_every_second_rise() {
    let (mut mcu, drivers) = external_trigger(ECE | ETPS_2, 0);
    let steps = [(0, true), (0, false), (0, true), (0, false), (0, true), (0, false), (0, true)];
    let counts: Vec<u32> = turn(&mut mcu, drivers, &steps).into_iter().map(|(c, _)| c).collect();
    assert_eq!(counts, [100, 100, 101, 101, 101, 101, 102]);
}

/// RM0016 rev 14 section 17.7.4, ETF: with 0011, fSAMPLING = fMASTER and
/// N = 8, so ETR's rise counts at the eighth sample at its new level, and a
/// pulse that fewer samples catch does not count, as the input capture
/// filter does.
#[test]
fn the_etr_filter_delays_and_drops_its_edges() {
    let (mut mcu, drivers) = external_trigger(ECE | 0b0011, 0);
    let from = mcu.cycles();
    mcu.driver_schedule(drivers[0], Drive::High, mcu.time_of_cycle(from + 10) + Time::from_ns(200));
    run_to(&mut mcu, from, 17);
    assert_eq!(read16(&mut mcu, CNTRH), 100, "seven samples");
    run_to(&mut mcu, from, 19);
    assert_eq!(read16(&mut mcu, CNTRH), 101);
    let from = mcu.cycles();
    mcu.driver_schedule(drivers[0], Drive::Low, mcu.time_of_cycle(from + 10) + Time::from_ns(200));
    run_to(&mut mcu, from, 30);
    let from = mcu.cycles();
    mcu.driver_schedule(drivers[0], Drive::High, mcu.time_of_cycle(from + 10) + Time::from_ns(200));
    mcu.driver_schedule(drivers[0], Drive::Low, mcu.time_of_cycle(from + 15) + Time::from_ns(200));
    run_to(&mut mcu, from, 40);
    assert_eq!(read16(&mut mcu, CNTRH), 101, "five samples");
}

/// RM0016 rev 14 section 17.7.4, ETF: "N events are needed to validate a
/// transition on the output". So a clock counts as its samples say, taken one
/// by one: each period while a half of it lasts N of them, and never if it is
/// so fast that no N in a row read alike. One of fSAMPLING's own frequency
/// reads as a level.
#[test]
fn the_etr_filter_passes_a_clock_only_if_n_samples_in_a_row_read_alike() {
    // ETF, with fSAMPLING's divider of fMASTER, 2 MHz, and N.
    for (etf, divider, n) in [(0b0001, 1, 2), (0b0011, 1, 8), (0b0110, 4, 6), (0b1111, 32, 8)] {
        for hz in [3_000, 30_000, 100_000, 130_000, 500_000, 999_999, 2_000_000] {
            let (mut mcu, drivers) = external_trigger(ECE | etf, 0);
            // ETRP must be at most a quarter of fMASTER, filter or not.
            mcu.sim.allow(FindingKind::ClockFrequency);
            let from = mcu.cycles();
            let first = mcu.time_of_cycle(from + 5) + Time::from_ns(123);
            let clock = Square::new(Frequency::from_hz(hz), first);
            mcu.driver_schedule(drivers[0], Drive::Clock(clock), mcu.time_of_cycle(from + 1));
            // An access at each cycle at first has the filter go sample by
            // sample, and later it is left alone.
            for _ in 0..600 {
                step(&mut mcu);
                read(&mut mcu, SR1);
            }
            run_to(&mut mcu, from, 3_000);

            let high = |cycle: u64| {
                let before = mcu.time_of_cycle(cycle) - Time::from_ps(1);
                let since = before.as_ps().checked_sub(first.as_ps());
                since.is_some_and(|ps| {
                    (u128::from(ps) * 2 * u128::from(hz) / 1_000_000_000_000).is_multiple_of(2)
                })
            };
            let (mut output, mut run, mut rises) = (false, 0, 0);
            let end = mcu.cycles();
            for sample in (from + 1..=end).filter(|cycle| cycle.is_multiple_of(divider)) {
                run = if high(sample) == output { 0 } else { run + 1 };
                if run == n {
                    (output, run) = (!output, 0);
                    rises += u32::from(output);
                }
            }
            assert_eq!(read16(&mut mcu, CNTRH), 100 + rises, "ETF {etf:#06b} at {hz} Hz");
        }
    }
}

/// RM0016 rev 14 section 17.7.6, TIF: an active edge of TRGI sets it, here
/// ETRF's at the eighth sample, and with TIE it requests the interrupt from
/// the next cycle on, without an access to the timer.
#[test]
fn a_filtered_rise_of_etr_requests_the_interrupt_by_itself() {
    let (mut mcu, drivers) = external_trigger(0b0011, 0);
    write(&mut mcu, CR1, 0);
    write(&mut mcu, SMCR, slave(0b111, ETRF));
    write(&mut mcu, SR1, 0);
    write(&mut mcu, IER, TIE);
    let from = mcu.cycles();
    mcu.driver_schedule(drivers[0], Drive::High, mcu.time_of_cycle(from + 10) + Time::from_ns(200));
    run_to(&mut mcu, from, 18);
    let requested = |cycle| mcu.chip.io.interrupts(cycle).low() & 1 << UPDATE_IRQ != 0;
    assert_eq!((requested(from + 18), requested(from + 19)), (false, true));
}

/// RM0016 rev 14 section 17.7.4, ECE: "Setting the ECE bit has the same
/// effect as selecting external clock mode 1 with TRGI connected to ETRF
/// (SMS = 111 and TS = 111", in which each rise also sets TIF (section
/// 17.7.6, TIF).
#[test]
fn external_clock_mode_1_on_etrf_counts_its_rises_and_sets_tif() {
    let (mut mcu, drivers) = external_trigger(0, slave(0b111, ETRF));
    let counts = turn(&mut mcu, drivers, &[(0, true), (0, false)]);
    assert_eq!(counts, [(101, false), (101, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
}

/// RM0016 rev 14 section 17.7.3, TS = 111: ETRF is a TRGI as TI1FP1 is, so
/// in reset mode its rise clears the counter, which counts fMASTER.
#[test]
fn reset_mode_on_etrf_clears_the_counter_at_a_rise_of_etr() {
    let (mut mcu, drivers) = external_trigger(0, slave(RESET, ETRF));
    assert_eq!(turn(&mut mcu, drivers, &[(0, true)]), [(4, false)]);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
}

/// RM0016 rev 14 section 17.4.5, combining trigger modes with external
/// clock mode 2, as its example: "A rising edge on TI1 enables the counter
/// and sets the TIF flag. Consequently, the counter counts on the ETR
/// rising edges."
#[test]
fn trigger_mode_on_ti1_starts_a_counter_that_etr_clocks() {
    let (mut mcu, drivers) = external_trigger(ECE, slave(TRIGGERED, TI1FP1));
    write(&mut mcu, CR1, 0);
    assert_eq!(turn(&mut mcu, drivers, &[(0, true), (0, false)]), [(100, false); 2]);
    assert_eq!(turn(&mut mcu, drivers, &[(1, true)]), [(100, false)]);
    assert_eq!(read(&mut mcu, CR1) & CEN, CEN);
    assert_eq!(read(&mut mcu, SR1) & TIF, TIF);
    let counts = turn(&mut mcu, drivers, &[(0, true), (0, false), (0, true)]);
    assert_eq!(counts, [(101, false), (101, false), (102, false)]);
}

/// RM0016 rev 14 section 17.7.4, ETPS: "The ETRP frequency must be, at
/// most, 1/4 of fMASTER frequency", so rises of ETR four cycles of fMASTER
/// apart are no finding, and three apart are one.
#[test]
fn etrp_faster_than_a_quarter_of_fmaster_is_a_finding() {
    let (mut mcu, drivers) = external_trigger(ECE, 0);
    mcu.sim.allow(FindingKind::ClockFrequency);
    let rises = |mcu: &mut Standalone, period: u64| {
        let from = mcu.cycles();
        for k in 0..4 {
            let at = |offset| mcu.time_of_cycle(from + 10 + period * k + offset);
            let (high, low) = (at(0) + Time::from_ns(200), at(1) + Time::from_ns(200));
            mcu.driver_schedule(drivers[0], Drive::High, high);
            mcu.driver_schedule(drivers[0], Drive::Low, low);
        }
        run_to(mcu, from, 30);
    };
    rises(&mut mcu, 4);
    assert_eq!(read16(&mut mcu, CNTRH), 104);
    assert!(mcu.sim.findings().is_empty());
    rises(&mut mcu, 3);
    assert_eq!(read16(&mut mcu, CNTRH), 108);
    let findings: Vec<_> = mcu.sim.findings().iter().map(|f| (f.kind, f.by)).collect();
    assert_eq!(findings, [(FindingKind::ClockFrequency, "TIM1's external trigger (ETRP)")]);
}

/// What ETR needs faults without it: external clock mode 2 with the
/// encoder modes or external clock mode 1, or with ETRF as TRGI, which
/// RM0016 rev 14 section 17.7.4, ECE, rules out, and ETRF's level where it
/// matters with ETR's prescaler on, which the manual does not give. So do
/// changing TIM1_ETR while the counter runs on it, and closing TIM1's gate.
#[test]
fn etr_without_what_it_needs_faults() {
    let unmodelled = |what, peripheral| {
        let fault = PeripheralFault::Unmodelled { what };
        Err(in_chip(stm8s105::PART, named(peripheral, fault)))
    };
    let (mut mcu, _) = external_trigger(ECE, 0);
    let mut fault = |addr, value| mcu.write(addr, Size::Byte, value);
    let running = "changing TIM1's ETR while the counter runs";
    assert_eq!(fault(ETR, ECE | ETP), unmodelled(running, "TIM1"));
    assert_eq!(fault(CR1, 0), Ok(()));
    let both = "TIM1's ETR prescaler and filter at once";
    assert_eq!(fault(ETR, ECE | ETPS_2 | 1), unmodelled(both, "TIM1"));
    assert_eq!(fault(ETR, ECE), Ok(()));
    for (smcr, what) in [
        (0b011, "TIM1's external clock mode 2 in encoder mode"),
        (slave(0b111, TI1FP1), "TIM1's external clock modes 1 and 2 at once"),
        (slave(RESET, ETRF), "TIM1's external clock mode 2 with ETRF as TRGI"),
    ] {
        assert_eq!(fault(SMCR, smcr), unmodelled(what, "TIM1"));
        assert_eq!(fault(SMCR, 0), Ok(()));
    }
    assert_eq!(fault(ETR, ETPS_2), Ok(()));
    let gated = "TIM1's gated mode on ETRF with ETR's prescaler";
    assert_eq!(fault(SMCR, slave(GATED, ETRF)), unmodelled(gated, "TIM1"));
    let stopped = "stopping TIM1's clock with its external trigger (ETR) in use";
    assert_eq!(fault(0x50C7, 0x7F), unmodelled(stopped, "CLK"));
}
