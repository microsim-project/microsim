//! TIM2 on an STM8S103F3, in the spaced layout, at the 2 MHz of reset, where
//! a cycle of fMASTER lasts 0.5 µs, and TIM2 and TIM3 on an STM8S105. Most
//! tests set the timer up through the debugger, at the core's cycle, while
//! the core sleeps, and watch its channels at the pins.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;

use crate::chip::{Config, Standalone};
use crate::description::Description;
use crate::halt::tests::{in_chip, in_u1, named, of_u1};
use crate::{stm8s103, stm8s105};

/// TIM2's registers on the STM8S103F3. DS6120 rev 15 table 8.
const CR1: u32 = 0x5300;
const IER: u32 = 0x5303;
const SR1: u32 = 0x5304;
const SR2: u32 = 0x5305;
const EGR: u32 = 0x5306;
const CCMR1: u32 = 0x5307;
const CCMR2: u32 = 0x5308;
const CCMR3: u32 = 0x5309;
const CCER1: u32 = 0x530A;
const CNTRH: u32 = 0x530C;
const CNTRL: u32 = 0x530D;
const PSCR: u32 = 0x530E;
const ARRH: u32 = 0x530F;
const ARRL: u32 = 0x5310;
const CCR1H: u32 = 0x5311;
const CCR2H: u32 = 0x5313;
const CCR2L: u32 = 0x5314;
const CLK_PCKENR1: u32 = 0x50C7;
const PD_DDR: u32 = 0x5011;
const PD_CR1: u32 = 0x5012;

// TIMx_CR1's bits. RM0016 rev 14, section 18.6.1.
const ARPE: u32 = 1 << 7;
const URS: u32 = 1 << 2;
const UDIS: u32 = 1 << 1;
const CEN: u32 = 1 << 0;
const UIF: u32 = 1 << 0;
const UG: u32 = 1 << 0;
const CC1IF: u32 = 1 << 1;
const CC2IF: u32 = 1 << 2;

// TIMx_CCMRi in output mode: OCiM in bits 6:4 and OCiPE. Section 18.6.8.
const TOGGLE: u32 = 0b011 << 4;
const FORCE_INACTIVE: u32 = 0b100 << 4;
const FORCE_ACTIVE: u32 = 0b101 << 4;
const PWM1: u32 = 0b110 << 4;
const PWM2: u32 = 0b111 << 4;
const OCPE: u32 = 1 << 3;

/// The most cycles a test program runs.
const MAX_CYCLES: u64 = 10_000;

/// A cycle of fMASTER at 2 MHz.
const CYCLE: Time = Time::from_ns(500);

/// A chip of `device` running `hex` from power-on.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

/// TIMx_SR1's UIF. The channels' flags rise at each overflow too, as their
/// CCRi reset to 0, which the counter then matches (section 17.5.6).
fn uif(mcu: &mut Standalone) -> u32 {
    read(mcu, SR1) & UIF
}

/// A chip of `device` whose core sleeps in WFI, so that it can stop at any
/// cycle. CH1's pin, PD4, is push-pull.
fn idle_of(device: &'static Description) -> Standalone {
    let mut mcu = chip_of(device, stm8_asm!("wfi"));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    write(&mut mcu, PD_CR1, 0x12);
    mcu
}

/// An idle STM8S103F3.
fn idle() -> Standalone {
    idle_of(stm8s103::device())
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

/// The changes of `pin` from `from` on.
fn changes(mcu: &Standalone, pin: &str, from: Time) -> Vec<(Time, Level)> {
    let net = mcu.pad(pin).unwrap();
    mcu.nets().history(net).iter().copied().filter(|&(time, _)| time >= from).collect()
}

/// A driver on `pin` from the board, which holds it low from the next
/// cycle on.
fn board(mcu: &mut Standalone, pin: &str) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    let now = mcu.cycles();
    mcu.driver_schedule(driver, Drive::Low, mcu.time_of_cycle(now));
    run_to(mcu, now, 1);
    driver
}

/// Drive the board's `driver` to `level` at `cycle`, between two edges of
/// the clock when `between`.
fn drive_at(mcu: &mut Standalone, driver: DriverId, cycle: u64, level: Drive, between: bool) {
    let at = mcu.time_of_cycle(cycle) + if between { Time::from_ns(200) } else { Time::ZERO };
    mcu.driver_schedule(driver, level, at);
}

/// RM0016 rev 14 section 17.3: "The actual counter enable signal CNT_EN is
/// set 1 clock cycle after CEN", section 18.4.1: with PSC = 0 the counter
/// counts fMASTER, and section 17.3.4: it counts from 0 to ARR, then
/// "restarts from 0 and generates a counter overflow event", which sets UIF
/// (section 18.6.5).
#[test]
fn the_counter_counts_from_0_to_arr_and_sets_uif_at_the_overflow() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    let cen = start(&mut mcu, 0);
    assert_eq!(read16(&mut mcu, CNTRH), 0);
    run_to(&mut mcu, cen, 1);
    assert_eq!(read16(&mut mcu, CNTRH), 1);
    run_to(&mut mcu, cen, 9);
    assert_eq!((read16(&mut mcu, CNTRH), uif(&mut mcu)), (9, 0));
    run_to(&mut mcu, cen, 10);
    assert_eq!((read16(&mut mcu, CNTRH), uif(&mut mcu)), (0, UIF));
    run_to(&mut mcu, cen, 13);
    assert_eq!(read16(&mut mcu, CNTRH), 3);
}

/// RM0016 rev 14 section 18.4.1: the prescaler divides "by any power of 2
/// from 1 to 32768", fCK_CNT = fCK_PSC / 2^PSCR[3:0], and "The new
/// prescaler value is taken into account in the following period (after
/// the next counter update event)". UG makes one (section 18.6.7).
#[test]
fn the_prescaler_divides_by_2_to_the_psc_from_the_next_update_event() {
    let mut mcu = idle();
    write(&mut mcu, PSCR, 3);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 4);
    assert_eq!(read16(&mut mcu, CNTRH), 4, "the old prescaler, /1");
    let ug = mcu.cycles();
    write(&mut mcu, EGR, UG);
    run_to(&mut mcu, ug, 7);
    assert_eq!(read16(&mut mcu, CNTRH), 0);
    run_to(&mut mcu, ug, 8);
    assert_eq!(read16(&mut mcu, CNTRH), 1);
    run_to(&mut mcu, ug, 80);
    assert_eq!(read16(&mut mcu, CNTRH), 10);
    write(&mut mcu, PSCR, 15);
    assert_eq!(read(&mut mcu, PSCR), 15);
}

/// RM0016 rev 14 section 18.6.1: with URS set, UG updates the registers
/// without setting UIF, and with UDIS set an overflow sets nothing, but UG
/// still clears the counter.
#[test]
fn urs_and_udis_keep_uif_clear() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 4);
    let cen = start(&mut mcu, URS);
    run_to(&mut mcu, cen, 3);
    write(&mut mcu, EGR, UG);
    assert_eq!((read16(&mut mcu, CNTRH), uif(&mut mcu)), (0, 0));
    write(&mut mcu, CR1, CEN | UDIS);
    run_to(&mut mcu, cen, 20);
    assert_eq!(uif(&mut mcu), 0);
    write(&mut mcu, CR1, CEN);
    run_to(&mut mcu, cen, 30);
    assert_eq!(uif(&mut mcu), UIF);
    write(&mut mcu, SR1, !UIF & 0xFF);
    assert_eq!(uif(&mut mcu), 0);
}

/// RM0016 rev 14 section 17.3.1: "Software must read the MS byte first,
/// after which the LS byte value is buffered automatically", until it is
/// read.
#[test]
fn reading_cntrh_buffers_cntrl() {
    let mut mcu = idle();
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 0x1FE);
    assert_eq!(read(&mut mcu, CNTRH), 0x01);
    run_to(&mut mcu, cen, 0x203);
    assert_eq!(read(&mut mcu, CNTRL), 0xFE, "the buffered byte");
    assert_eq!(read(&mut mcu, CNTRL), 0x03);
}

/// RM0016 rev 14 section 17.3.1: "Do not use the LDW instruction to read the
/// 16-bit counter. It reads the LS byte first and returns an incorrect
/// result": the low byte is the one that the read of CNTRH before it
/// buffered. An STM8S103F3 gives the same words with TIM1.
#[test]
fn ldw_reads_the_low_byte_that_the_read_before_buffered() {
    let hex = stm8_asm!(
        "
        mov 0x530C, #0
        mov 0x530D, #0x77
        tnz 0x530C
        mov 0x530C, #0x12
        mov 0x530D, #0x34
        ldw x, 0x530C
        ldw 0x0000, x
        ldw x, 0x530C
        ldw 0x0002, x
        sim
        wfi
        "
    );
    let mut mcu = chip_of(stm8s103::device(), hex);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let ram = [0, 1, 2, 3].map(|addr| mcu.mem.peek(addr).unwrap());
    assert_eq!(ram, [0x12, 0x77, 0x12, 0x34]);
}

/// CLR reads its operand, and so buffers CNTRL as a read of CNTRH does. MOV
/// does not. An STM8S103F3 does the same with TIM1.
#[test]
fn clr_of_cntrh_buffers_cntrl() {
    let hex = stm8_asm!(
        "
        mov 0x530D, #0x77
        clr 0x530C
        mov 0x530D, #0x34
        mov 0x0000, 0x530D
        mov 0x530C, #0
        mov 0x530D, #0x56
        mov 0x0001, 0x530D
        sim
        wfi
        "
    );
    let mut mcu = chip_of(stm8s103::device(), hex);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!([0, 1].map(|addr| mcu.mem.peek(addr).unwrap()), [0x77, 0x56]);
}

/// RM0016 rev 14 section 17.3.2: "The shadow register update is blocked as
/// soon as the MS byte has been written, and stays blocked until the LS
/// byte has been written". With ARPE, ARR takes the new value at the next
/// update event (section 17.3).
#[test]
fn arr_takes_both_bytes_at_the_update_event_with_preload() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    let cen = start(&mut mcu, ARPE);
    write(&mut mcu, ARRH, 0x01);
    assert_eq!(read(&mut mcu, ARRH), 0x01);
    run_to(&mut mcu, cen, 10);
    assert_eq!(uif(&mut mcu), UIF, "the update came at the old ARR");
    write(&mut mcu, ARRL, 0x00);
    assert_eq!(read16(&mut mcu, ARRH), 0x100);
    run_to(&mut mcu, cen, 20);
    write(&mut mcu, SR1, 0);
    run_to(&mut mcu, cen, 20 + 0x100);
    assert_eq!((uif(&mut mcu), read16(&mut mcu, CNTRH)), (0, 0x100));
    run_to(&mut mcu, cen, 20 + 0x101);
    assert_eq!((uif(&mut mcu), read16(&mut mcu, CNTRH)), (UIF, 0));
}

/// RM0016 rev 14 section 17.5.7: in PWM mode 1, OCiREF "is high as long as
/// TIM1_CNT < TIM1_CCRi. Otherwise, it becomes low", and a period lasts ARR
/// plus one ticks. TIM2_CH1 is on PD4 (DS6120 rev 15 table 6), and CC1E puts
/// OC1 on the pin (section 18.6.11). ARR = 9 and CCR1 = 3 give 5 µs with 1.5 µs
/// high.
#[test]
fn pwm_mode_1_drives_the_channel_high_while_the_counter_is_below_ccri() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    write(&mut mcu, CCMR1, PWM1 | OCPE);
    write16(&mut mcu, CCR1H, 3);
    write(&mut mcu, CCER1, 0x01);
    write(&mut mcu, EGR, UG);
    let cen = start(&mut mcu, ARPE);
    let from = mcu.time_of_cycle(cen);
    run_to(&mut mcu, cen, 99);
    let changes = changes(&mcu, "PD4", from);
    assert_eq!(changes[0], (from, Level::High), "{changes:?}");
    let edges = &changes[1..];
    assert_eq!(edges.len(), 19, "{changes:?}");
    for pair in edges.as_chunks::<2>().0 {
        assert_eq!(pair[0].1, Level::Low, "{changes:?}");
        assert_eq!(pair[1].1, Level::High, "{changes:?}");
        assert_eq!(pair[1].0 - pair[0].0, Time::from_ns(3500), "{changes:?}");
    }
    assert_eq!(edges[2].0 - edges[0].0, Time::from_us(5));
    assert_eq!(edges[0].0, mcu.time_of_cycle(cen + 3));
}

/// RM0016 rev 14 section 18.6.8: PWM mode 2 is inactive while CNT < CCRi,
/// and CCiP inverts the output, "OC1 active low" (section 18.6.11). With
/// CCR1 = 0, PWM mode 1 holds OCiREF low, and with CCR1 above ARR high
/// (section 17.5.7).
#[test]
fn pwm_mode_2_and_the_polarity_invert_the_output() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    write16(&mut mcu, CCR1H, 3);
    write(&mut mcu, CCMR1, PWM2);
    write(&mut mcu, CCER1, 0x03);
    let cen = start(&mut mcu, 0);
    let from = mcu.time_of_cycle(cen);
    run_to(&mut mcu, cen, 10);
    let pd4 = changes(&mcu, "PD4", from);
    // PWM mode 2 inverted: high below CCR1, as PWM mode 1.
    assert_eq!(pd4[0].1, Level::High, "{pd4:?}");
    assert_eq!(pd4[1], (mcu.time_of_cycle(cen + 3), Level::Low), "{pd4:?}");
    write(&mut mcu, CCMR1, PWM1);
    write(&mut mcu, CCER1, 0x01);
    write16(&mut mcu, CCR1H, 0);
    let held = mcu.time_of_cycle(mcu.cycles()) + CYCLE;
    run_to(&mut mcu, cen, 40);
    assert_eq!(changes(&mcu, "PD4", held), [], "held low");
    write16(&mut mcu, CCR1H, 10);
    let held = mcu.time_of_cycle(mcu.cycles()) + CYCLE;
    run_to(&mut mcu, cen, 70);
    assert_eq!(mcu.nets().level(mcu.pad("PD4").unwrap()), Level::High);
    assert_eq!(changes(&mcu, "PD4", held), [], "held high");
}

/// RM0016 rev 14 section 17.5.6: on a match of the counter and CCRi, OCiM =
/// 011 toggles the output, and the match sets CCiIF. Section 17.5.5: 100
/// and 101 force OCiREF low and high.
#[test]
fn output_compare_toggles_at_each_match_and_sets_cc1if() {
    let mut mcu = idle();
    write16(&mut mcu, ARRH, 9);
    write16(&mut mcu, CCR1H, 5);
    write(&mut mcu, CCMR1, TOGGLE);
    write(&mut mcu, CCER1, 0x01);
    let cen = start(&mut mcu, 0);
    let from = mcu.time_of_cycle(cen);
    run_to(&mut mcu, cen, 30);
    assert_eq!(read(&mut mcu, SR1) & CC1IF, CC1IF);
    let pd4 = changes(&mcu, "PD4", from);
    let at = |cycles| mcu.time_of_cycle(cen + cycles);
    assert_eq!(
        pd4,
        [(at(0), Level::Low), (at(5), Level::High), (at(15), Level::Low), (at(25), Level::High)]
    );
    write(&mut mcu, CCMR1, FORCE_INACTIVE);
    run_to(&mut mcu, cen, 31);
    assert_eq!(mcu.nets().level(mcu.pad("PD4").unwrap()), Level::Low);
    write(&mut mcu, CCMR1, FORCE_ACTIVE);
    run_to(&mut mcu, cen, 32);
    assert_eq!(mcu.nets().level(mcu.pad("PD4").unwrap()), Level::High);
}

/// RM0016 rev 14 section 18.6.11: with CC1E clear, OC1 is not on its pin,
/// which is the port's again: here a low output.
#[test]
fn clearing_ccie_gives_the_pin_back_to_its_port() {
    let mut mcu = idle();
    write(&mut mcu, PD_DDR, 0x10);
    write(&mut mcu, CCMR1, FORCE_ACTIVE);
    write(&mut mcu, CCER1, 0x01);
    let now = mcu.cycles();
    run_to(&mut mcu, now, 1);
    assert_eq!(mcu.nets().level(mcu.pad("PD4").unwrap()), Level::High);
    write(&mut mcu, CCER1, 0x00);
    let now = mcu.cycles();
    run_to(&mut mcu, now, 1);
    assert_eq!(mcu.nets().level(mcu.pad("PD4").unwrap()), Level::Low);
}

/// RM0016 rev 14 section 17.5.3: in input capture mode, "The TIM1_CCR1
/// register gets the value of the counter on the active transition", the
/// rising edge with CCiP clear, and CCiIF is set. "CCiIF can be cleared by
/// software by writing it to 0 or by reading the captured data stored in
/// the TIMx_CCRiL registers". TIM2_CH2 is on PD3 (DS6120 rev 15 table 6).
/// The model sees an edge at the first cycle after it.
#[test]
fn a_rising_edge_captures_the_counter_in_ccri() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x01);
    write(&mut mcu, CCER1, 0x10);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 100, Drive::High, true);
    run_to(&mut mcu, cen, 150);
    assert_eq!(read(&mut mcu, SR1), CC2IF);
    assert_eq!(read16(&mut mcu, CCR2H), 101);
    assert_eq!(read(&mut mcu, SR1), 0, "reading CCR2L cleared CC2IF");
    drive_at(&mut mcu, pd3, cen + 200, Drive::Low, false);
    drive_at(&mut mcu, pd3, cen + 300, Drive::High, false);
    run_to(&mut mcu, cen, 350);
    assert_eq!(read16(&mut mcu, CCR2H), 301, "the falling edge did not capture");
}

/// RM0016 rev 14 section 18.6.8, IC1F: "N events are needed to validate a
/// transition on the output", with 0011 "fSAMPLING= fMASTER, N = 8", and
/// section 17.5.3: "a transition on TI1 is valid only when eight
/// consecutive samples with the new level have been detected". The edge
/// between cycles 100 and 101 is sampled from 101 on, and the eighth sample,
/// at 108, captures.
#[test]
fn a_filter_captures_at_the_nth_sample_of_the_new_level() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x31);
    write(&mut mcu, CCER1, 0x10);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 100, Drive::High, true);
    run_to(&mut mcu, cen, 107);
    assert_eq!(read(&mut mcu, SR1), 0, "seven samples");
    run_to(&mut mcu, cen, 150);
    assert_eq!(read(&mut mcu, SR1), CC2IF);
    assert_eq!(read16(&mut mcu, CCR2H), 108);
}

/// RM0016 rev 14 section 17.5.3: "if the input signal is unstable for up
/// to five tMASTER cycles when it toggles, the filter duration must be
/// performed for longer than five clock cycles". A pulse that only five
/// samples catch does not get through a filter of 8, and a level that
/// stays does.
#[test]
fn a_pulse_shorter_than_the_filter_is_not_captured() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x31);
    write(&mut mcu, CCER1, 0x10);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 100, Drive::High, true);
    drive_at(&mut mcu, pd3, cen + 105, Drive::Low, true);
    run_to(&mut mcu, cen, 150);
    assert_eq!(read(&mut mcu, SR1), 0, "filtered out");
    drive_at(&mut mcu, pd3, cen + 200, Drive::High, true);
    run_to(&mut mcu, cen, 250);
    assert_eq!(read16(&mut mcu, CCR2H), 208);
}

/// RM0016 rev 14 section 17.5.3: a channel latches the counter "after a
/// transition detected on the corresponding ICi signal", its own, so two that
/// have an edge in the same cycle both do.
#[test]
fn two_inputs_that_change_in_one_cycle_are_both_captured() {
    let mut mcu = idle();
    let [pd4, pd3] = ["PD4", "PD3"].map(|pin| board(&mut mcu, pin));
    write(&mut mcu, CCMR1, 0x01);
    write(&mut mcu, CCMR2, 0x01);
    write(&mut mcu, CCER1, 0x11);
    let cen = start(&mut mcu, 0);
    let between = mcu.time_of_cycle(cen + 100);
    mcu.driver_schedule(pd4, Drive::High, between + Time::from_ns(100));
    mcu.driver_schedule(pd3, Drive::High, between + Time::from_ns(300));
    run_to(&mut mcu, cen, 150);
    assert_eq!(read(&mut mcu, SR1), CC1IF | CC2IF);
    assert_eq!([CCR1H, CCR2H].map(|ccr| read16(&mut mcu, ccr)), [101; 2]);
}

/// A filter's sample at an edge of fMASTER reads its input just before that
/// edge, and not as another input changes earlier in the cycle.
#[test]
fn a_filter_samples_after_all_changes_of_a_cycle() {
    let mut mcu = idle();
    let [pd4, pd3] = ["PD4", "PD3"].map(|pin| board(&mut mcu, pin));
    write(&mut mcu, CCMR1, 0x01);
    write(&mut mcu, CCMR2, 0x31);
    write(&mut mcu, CCER1, 0x11);
    let cen = start(&mut mcu, 0);
    // The eighth sample is at cycle 108, just after PD3 fell again.
    for (driver, drive, cycle, ns) in
        [(pd3, Drive::High, 100, 200), (pd4, Drive::High, 107, 100), (pd3, Drive::Low, 107, 300)]
    {
        let time = mcu.time_of_cycle(cen + cycle) + Time::from_ns(ns);
        mcu.driver_schedule(driver, drive, time);
    }
    run_to(&mut mcu, cen, 150);
    assert_eq!(read(&mut mcu, SR1), CC1IF);
}

/// RM0016 rev 14 section 18.6.8, IC1F: with 0011, "N=8" samples at
/// fMASTER, 2 MHz, validate a transition. Half a period of a 200 kHz clock
/// has five of them, so it is never captured, and one of 100 kHz has ten.
#[test]
fn a_clock_too_fast_for_the_filter_is_not_captured() {
    for (hz, captured) in [(200_000, 0), (100_000, CC2IF)] {
        let mut mcu = idle();
        let pd3 = board(&mut mcu, "PD3");
        write(&mut mcu, CCMR2, 0x31);
        write(&mut mcu, CCER1, 0x10);
        let cen = start(&mut mcu, 0);
        let clock = Square::new(Frequency::from_hz(hz), mcu.time_of_cycle(cen + 100));
        drive_at(&mut mcu, pd3, cen + 1, Drive::Clock(clock), false);
        run_to(&mut mcu, cen, 1_000);
        assert_eq!(read(&mut mcu, SR1) & CC2IF, captured, "{hz} Hz");
    }
}

/// RM0016 rev 14 section 18.6.8, IC1F: 0110 is "fSAMPLING= fMASTER/4, N =
/// 6". The model samples on the cycles of fMASTER that are multiples of 4,
/// and the sixth sample of the new level captures, 20 cycles after the
/// first.
#[test]
fn a_filter_samples_at_fsampling() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x61);
    write(&mut mcu, CCER1, 0x10);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 100, Drive::High, true);
    run_to(&mut mcu, cen, 150);
    let first = (cen + 101).div_ceil(4) * 4;
    assert_eq!(u64::from(read16(&mut mcu, CCR2H)), first + 20 - cen);
}

/// The model starts a filter as its channel starts to capture, so a change
/// of ICiF while CCiE is set faults.
#[test]
fn changing_the_filter_while_the_channel_captures_faults() {
    let mut mcu = idle();
    board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x31);
    write(&mut mcu, CCER1, 0x10);
    let what = "changing a timer channel's ICiF while CCiE is set";
    assert_eq!(
        mcu.write(CCMR2, Size::Byte, 0x11),
        Err(in_u1(named("TIM2", PeripheralFault::Unmodelled { what })))
    );
    write(&mut mcu, CCMR2, 0x31);
}

/// On the STM8S103F3, TIM1_BKIN is on PB5 only with AFR4 (DS6120 rev 15
/// table 6), which is not modelled, so enabling the break input faults.
#[test]
fn tim1s_break_input_without_a_pin_faults() {
    let mut mcu = idle();
    assert_eq!(
        mcu.write(0x526D, Size::Byte, 0x10),
        Err(in_u1(named(
            "TIM1",
            PeripheralFault::Unmodelled { what: "TIM1's break input without a pin" }
        )))
    );
}

/// RM0016 rev 14 section 17.5.3: a capture sets CCiIF, and "An interrupt
/// is generated depending on the CCiIE bit", here TIM2's capture/compare
/// IRQ 14 (DS6120 rev 15 table 10), without any access to the timer, from
/// the cycle after the one that sees the edge.
#[test]
fn a_capture_requests_the_interrupt_by_itself() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x01);
    write(&mut mcu, CCER1, 0x10);
    write(&mut mcu, IER, CC2IF);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 100, Drive::High, true);
    run_to(&mut mcu, cen, 101);
    let requested = |cycle| mcu.chip.io.interrupts(cycle).low() & 1 << 14 != 0;
    assert_eq!((requested(cen + 101), requested(cen + 102)), (false, true));
}

/// A filtered capture requests the interrupt by itself too, from the cycle
/// after the eighth sample of the new level.
#[test]
fn a_filtered_capture_requests_the_interrupt_by_itself() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x31);
    write(&mut mcu, CCER1, 0x10);
    write(&mut mcu, IER, CC2IF);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 100, Drive::High, true);
    run_to(&mut mcu, cen, 108);
    let requested = |cycle| mcu.chip.io.interrupts(cycle).low() & 1 << 14 != 0;
    assert_eq!((requested(cen + 108), requested(cen + 109)), (false, true));
}

/// RM0016 rev 14 section 18.6.11: with CCiP set, "Capture is done on a
/// falling edge". Section 17.5.3: a capture while CCiIF is set sets CCiOF
/// (section 18.6.6), which only writing 0 clears.
#[test]
fn a_capture_while_cciif_is_set_sets_cciof() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x01);
    write(&mut mcu, CCER1, 0x30);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 10, Drive::High, false);
    drive_at(&mut mcu, pd3, cen + 20, Drive::Low, false);
    drive_at(&mut mcu, pd3, cen + 30, Drive::High, false);
    drive_at(&mut mcu, pd3, cen + 40, Drive::Low, false);
    run_to(&mut mcu, cen, 50);
    assert_eq!((read(&mut mcu, SR1), read(&mut mcu, SR2)), (CC2IF, CC2IF));
    assert_eq!(read16(&mut mcu, CCR2H), 41);
    assert_eq!(read(&mut mcu, SR2), CC2IF);
    write(&mut mcu, SR2, 0);
    assert_eq!(read(&mut mcu, SR2), 0);
}

/// RM0016 rev 14 section 18.6.8: IC2PSC = 01 captures "once every 2
/// events", and CC1S = 10 maps IC1 on TI2: CC1 captures from CH2's pin.
#[test]
fn the_input_prescaler_and_the_other_channels_input() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR1, 0x02);
    write(&mut mcu, CCMR2, 0x05);
    write(&mut mcu, CCER1, 0x11);
    let cen = start(&mut mcu, 0);
    for (index, cycle) in [10, 20, 30, 40, 50, 60].into_iter().enumerate() {
        let level = if index % 2 == 0 { Drive::High } else { Drive::Low };
        drive_at(&mut mcu, pd3, cen + cycle, level, false);
    }
    run_to(&mut mcu, cen, 70);
    assert_eq!(read16(&mut mcu, CCR1H), 51, "CC1 at each rising edge of TI2");
    assert_eq!(read16(&mut mcu, CCR2H), 31, "CC2 at every second one");
}

/// RM0016 rev 14 section 17.5: "When a capture occurs, the content of the
/// counter is captured into the TIM1_CCRi shadow registers. Then this value
/// is loaded into the preload register, except during a read sequence, when
/// the preload register is frozen."
#[test]
fn reading_ccrih_freezes_ccri_until_ccril_is_read() {
    let mut mcu = idle();
    let pd3 = board(&mut mcu, "PD3");
    write(&mut mcu, CCMR2, 0x01);
    write(&mut mcu, CCER1, 0x10);
    let cen = start(&mut mcu, 0);
    drive_at(&mut mcu, pd3, cen + 10, Drive::High, false);
    drive_at(&mut mcu, pd3, cen + 20, Drive::Low, false);
    drive_at(&mut mcu, pd3, cen + 0x130, Drive::High, false);
    run_to(&mut mcu, cen, 20);
    assert_eq!(read(&mut mcu, CCR2H), 0x00);
    run_to(&mut mcu, cen, 0x140);
    assert_eq!(read(&mut mcu, CCR2L), 11, "the frozen capture");
    assert_eq!(read16(&mut mcu, CCR2H), 0x131);
}

/// RM0016 rev 14 section 18.6.7: CC1G sets CC1IF, and in input mode
/// captures the counter.
#[test]
fn ccig_sets_cciif_and_captures_in_input_mode() {
    let mut mcu = idle();
    write(&mut mcu, EGR, 0x02);
    assert_eq!(read(&mut mcu, SR1), CC1IF);
    write(&mut mcu, SR1, 0);
    write(&mut mcu, CCMR2, 0x01);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 7);
    write(&mut mcu, EGR, 0x04);
    assert_eq!((read(&mut mcu, SR1), read16(&mut mcu, CCR2H)), (CC2IF, 7));
}

/// An input that captures and floats reads as noise on hardware.
#[test]
fn capturing_from_a_floating_pin_is_a_finding() {
    let mut mcu = idle();
    mcu.sim.allow(FindingKind::FloatingInput);
    write(&mut mcu, CCMR2, 0x01);
    write(&mut mcu, CCER1, 0x10);
    let now = mcu.cycles();
    run_to(&mut mcu, now, 10);
    let findings = mcu.sim.findings();
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].kind, FindingKind::FloatingInput);
    assert_eq!(findings[0].by, "a timer's input capture");
}

/// The capture reads its pin by its voltage. 2.5 V on the chip on 5 V is
/// above VIL, at most 0.3 VDD, and below VIH, at least 0.7 VDD, by DS6120
/// rev 15 table 38, so capturing from TIM2_CH2 on PD3 there is a finding.
#[test]
fn capturing_from_a_pin_between_the_thresholds_is_a_finding() {
    let mut mcu = idle();
    mcu.volts_set(5.0);
    let (pd3, gnd) = (mcu.pad("PD3").unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(pd3, gnd, 2.5);
    mcu.sim.allow(FindingKind::UnknownInput);
    write(&mut mcu, CCMR2, 0x01);
    write(&mut mcu, CCER1, 0x10);
    let now = mcu.cycles();
    run_to(&mut mcu, now, 10);
    let findings = mcu.sim.findings();
    assert_eq!(findings.len(), 1, "{findings:?}");
    let seen = (findings[0].kind, findings[0].net, findings[0].by);
    assert_eq!(seen, (FindingKind::UnknownInput, Some(pd3), "a timer's input capture"));
}

/// DS6120 rev 15 table 10: TIM2's update interrupt is IRQ 13, the 16th
/// vector after the reset vector and TRAP. Its handler
/// toggles PD5, so that the pin shows the overflows: (999 + 1) × 2^2 cycles
/// of 0.5 µs are 2 ms.
#[test]
fn the_update_interrupt_comes_at_each_overflow() {
    let mut mcu = chip_of(
        stm8s103::device(),
        stm8_asm!(
            "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int update\n int compare\n\
         start: mov 0x5011, #0x20\n mov 0x5012, #0x22\n mov 0x530E, #2\n\
         mov 0x530F, #0x03\n mov 0x5310, #0xE7\n mov 0x5306, #1\n clr 0x5304\n\
         mov 0x5303, #1\n mov 0x5300, #1\n rim\n jra .\n\
         update: bcpl 0x500F, #5\n bres 0x5304, #0\n iret\n compare: iret"
        ),
    );
    let deadline = mcu.time_of_cycle(0) + Time::from_ms(13);
    assert_eq!(mcu.run_until(deadline), Ok(Stop::Deadline));
    let toggles = changes(&mcu, "PD5", Time::ZERO)[2..].to_vec();
    assert_eq!(toggles.len(), 6, "{toggles:?}");
    for pair in toggles.windows(2) {
        assert_eq!(pair[1].0 - pair[0].0, Time::from_ms(2), "{toggles:?}");
    }
}

/// DS6120 rev 15 table 10: TIM2's capture/compare interrupt is IRQ 14. A
/// match of CCR1 sets CC1IF, which requests it with CC1IE (section 18.5).
/// The handler toggles PD5 at each match, once per period of 100 ticks.
#[test]
fn the_capture_compare_interrupt_comes_at_each_match() {
    let mut mcu = chip_of(
        stm8s103::device(),
        stm8_asm!(
            "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int update\n int compare\n\
         start: mov 0x5011, #0x20\n mov 0x5012, #0x22\n\
         mov 0x530F, #0\n mov 0x5310, #99\n mov 0x5311, #0\n mov 0x5312, #50\n\
         mov 0x5303, #2\n mov 0x5300, #1\n rim\n jra .\n\
         update: iret\n compare: bcpl 0x500F, #5\n bres 0x5304, #1\n iret"
        ),
    );
    let deadline = mcu.time_of_cycle(0) + Time::from_us(400);
    assert_eq!(mcu.run_until(deadline), Ok(Stop::Deadline));
    let toggles = changes(&mcu, "PD5", Time::ZERO)[2..].to_vec();
    assert!(toggles.len() >= 6, "{toggles:?}");
    for pair in toggles.windows(2) {
        assert_eq!(pair[1].0 - pair[0].0, Time::from_us(50), "{toggles:?}");
    }
}

/// RM0016 rev 14 section 9.5: CLK_PCKENR1 bit 5 gates TIM2's fMASTER, table
/// 17. What its registers do without a clock is not described.
#[test]
fn tim2_with_its_clock_gated_off_faults() {
    let mut mcu = idle();
    write(&mut mcu, CLK_PCKENR1, 0xDF);
    assert_eq!(
        mcu.read(CR1, Size::Byte),
        Err(in_u1(named(
            "TIM2",
            PeripheralFault::Unmodelled {
                what: "TIM2 or TIM3 with its clock gated off in CLK_PCKENR1"
            }
        )))
    );
}

/// A channel that captures sees the edges of its input at the cycles of
/// fMASTER after them (section 17.5.3), which a stopped clock would miss,
/// and the model does not: closing the gate of a timer that captures
/// faults, and of one that counts is a finding (section 9.5).
#[test]
fn gating_off_the_clock_of_a_timer_that_captures_faults() {
    let mut mcu = idle();
    write(&mut mcu, CCMR1, 0x01);
    write(&mut mcu, CCER1, 0x01);
    let what = "stopping the clock of a timer with a channel that captures";
    assert_eq!(
        mcu.write(CLK_PCKENR1, Size::Byte, 0xDF),
        Err(in_u1(named("CLK", PeripheralFault::Unmodelled { what })))
    );
    write(&mut mcu, CCER1, 0);
    write(&mut mcu, CR1, CEN);
    let Err(ComponentFault::Finding { kind, by, .. }) =
        mcu.write(CLK_PCKENR1, Size::Byte, 0xDF).map_err(of_u1)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::ClockStopped, "TIM2"));
}

#[test]
fn what_is_not_modelled_faults() {
    let unmodelled = |what| Err(in_u1(named("TIM2", PeripheralFault::Unmodelled { what })));
    let mut mcu = idle();
    board(&mut mcu, "PD3");
    assert_eq!(
        mcu.write(CR1, Size::Byte, 0x08),
        unmodelled("TIM2 and TIM3's one-pulse mode bit (OPM)")
    );
    assert_eq!(
        mcu.write(CR1, Size::Byte, 0x10),
        unmodelled("setting a reserved bit of TIM2 or TIM3")
    );
    assert_eq!(
        mcu.write(PSCR, Size::Byte, 0x10),
        unmodelled("setting a reserved bit of TIM2 or TIM3")
    );
    assert_eq!(
        mcu.write(CCMR1, Size::Byte, 0x03),
        unmodelled("a reserved CCiS of a timer channel")
    );
    assert_eq!(
        mcu.write(CCMR3, Size::Byte, 0x02),
        unmodelled("a reserved CCiS of a timer channel")
    );
    write(&mut mcu, ARRH, 0);
    assert_eq!(
        mcu.write(ARRL, Size::Byte, 0),
        unmodelled("an auto-reload value of 0, which blocks the counter")
    );
    write(&mut mcu, CCMR2, 0x01);
    assert_eq!(
        mcu.write(CCR2L, Size::Byte, 1),
        unmodelled("writing CCRi of a timer channel in capture mode")
    );
    write(&mut mcu, CCER1, 0x10);
    assert_eq!(
        mcu.write(CCMR2, Size::Byte, 0x00),
        unmodelled("changing a timer channel's CCiS while CCiE is set")
    );
    write16(&mut mcu, ARRH, 10);
    assert_eq!(mcu.write(CNTRL, Size::Byte, 11), unmodelled("a timer's counter set above its ARR"));
    assert_eq!(
        mcu.read(CR1, Size::Half),
        Err(in_u1(named(
            "TIM2",
            PeripheralFault::Unmodelled { what: "an access to TIM2 or TIM3 wider than a byte" }
        )))
    );
    assert_eq!(read(&mut mcu, IER), 0);
}

/// DS5855 rev 16 table 8: on the STM8S105, TIM2's registers after CR1 are
/// two bytes lower than on the STM8S103, and TIM3 is at 0x5320 with two
/// channels, without CCMR3 and CCER2 (RM0016 rev 14 table 41). TIM3_CH1 is
/// on PD2 (DS5855 rev 16 table 5).
#[test]
fn the_stm8s105s_tim2_is_compact_and_its_tim3_drives_pd2() {
    let mut mcu = idle_of(stm8s105::device());
    write(&mut mcu, 0x5301, 0x01);
    assert_eq!(read(&mut mcu, 0x5301), 0x01, "TIM2_IER");
    write(&mut mcu, PD_CR1, 0x16);
    write(&mut mcu, 0x5325, FORCE_ACTIVE);
    write(&mut mcu, 0x5327, 0x01);
    let now = mcu.cycles();
    run_to(&mut mcu, now, 1);
    assert_eq!(mcu.nets().level(mcu.pad("PD2").unwrap()), Level::High);
    write(&mut mcu, 0x532B, 0);
    write(&mut mcu, 0x532C, 9);
    write(&mut mcu, 0x532D, 0);
    write(&mut mcu, 0x532E, 3);
    write(&mut mcu, 0x5325, PWM1);
    let cen = mcu.cycles();
    write(&mut mcu, 0x5320, CEN);
    run_to(&mut mcu, cen, 19);
    let pd2 = changes(&mcu, "PD2", mcu.time_of_cycle(cen) + CYCLE);
    let at = |cycles| mcu.time_of_cycle(cen + cycles);
    assert_eq!(pd2, [(at(3), Level::Low), (at(10), Level::High), (at(13), Level::Low)]);
    assert_eq!(
        mcu.read(0x5331, Size::Byte),
        Err(in_chip(stm8s105::PART, ComponentFault::BadDataAddress { addr: 0x5331 })),
        "TIM3 ends with CCR2L"
    );
}
