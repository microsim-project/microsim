//! TIM1 on an STM8S105, at the 2 MHz of reset, where a cycle of fMASTER
//! lasts 0.5 µs. Its channels CH1 to CH4 are on PC1 to PC4 (DS5855 rev 16
//! table 6), which PC_CR1 makes push-pull. The tests set TIM1 up through the
//! debugger, at the core's cycle, while the core sleeps, and watch its
//! channels at the pins.

use microsim_asm::stm8_asm;
use microsim_core::Fault;
use microsim_core::chip::StartUp;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::parse_ihex;

use crate::chip::{Config, Standalone};
use crate::stm8s105;

/// TIM1's registers. DS5855 rev 16 table 8, RM0016 rev 14 table 39.
const CR1: u32 = 0x5250;
const CR2: u32 = 0x5251;
const SMCR: u32 = 0x5252;
const ETR: u32 = 0x5253;
const IER: u32 = 0x5254;
const SR1: u32 = 0x5255;
const EGR: u32 = 0x5257;
const CCMR1: u32 = 0x5258;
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
    let config = Config::new(stm8s105::device()).start_up(StartUp::Skip);
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_ihex(stm8_asm!("wfi")).unwrap()).unwrap();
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
    assert_eq!(mcu.run_to(deadline), Ok(Stop::Deadline));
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
    let net = mcu.pin(pin).unwrap();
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
    mcu.nets().level(mcu.pin(pin).unwrap())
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
    let pc3 = mcu.pin("PC3").unwrap();
    let driver = mcu.nets_mut().add_driver(pc3);
    mcu.schedule_drive(driver, Drive::Low, mcu.time_of_cycle(mcu.cycles()));
    write(&mut mcu, CCMR4, 0x02);
    write(&mut mcu, CCER2, 0x10);
    let cen = start(&mut mcu, 0);
    let at = mcu.time_of_cycle(cen + 100) + Time::from_ns(200);
    mcu.schedule_drive(driver, Drive::High, at);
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
    let requested = |mcu: &Standalone, cycle| mcu.chip.io.interrupts(cycle) & 1 << UPDATE_IRQ;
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

/// What the first step of TIM1's model leaves out faults.
#[test]
fn what_is_not_modelled_faults() {
    let mut mcu = idle();
    let unmodelled = |what| Err(Fault::Unmodelled { what });
    let mut fault = |addr, value| mcu.write(addr, Size::Byte, value);
    assert_eq!(fault(SMCR, 0x01), unmodelled("TIM1's clock/trigger controller (SMCR)"));
    assert_eq!(fault(ETR, 0x40), unmodelled("TIM1's external trigger (ETR)"));
    assert_eq!(fault(CR2, 0x01), unmodelled("TIM1's preloaded control bits (CCPC and COMS)"));
    assert_eq!(fault(CR2, 0x20), Ok(()), "MMS selects TRGO, which nothing takes");
    assert_eq!(fault(EGR, 0x80), unmodelled("TIM1's break (BG)"));
    assert_eq!(fault(EGR, 0x20), unmodelled("TIM1's commutation event (COMG)"));
    assert_eq!(fault(CCER1, 0x04), unmodelled("TIM1's complementary outputs (CCiNE and CCiNP)"));
    assert_eq!(
        fault(BKR, 0x10),
        unmodelled(
            "TIM1's break, off states, automatic output enable or lock (BKR other than MOE)"
        )
    );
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
