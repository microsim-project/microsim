//! The RTC and the PIT of an ATtiny1614, whose CLK_RTC has edges 1/32768 s
//! apart from power-on. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;

use crate::xt::chip::Config;
use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault, config, of_u1};

const CTRLA: u32 = 0x140;
const STATUS: u32 = 0x141;
const INTCTRL: u32 = 0x142;
const INTFLAGS: u32 = 0x143;
const TEMP: u32 = 0x144;
const CLKSEL: u32 = 0x147;
const CNT: u32 = 0x148;
const PER: u32 = 0x14A;
const CMP: u32 = 0x14C;
const PITCTRLA: u32 = 0x150;
const PITSTATUS: u32 = 0x151;
const PITINTFLAGS: u32 = 0x153;

const OVF: u8 = 1;
const COMPARE: u8 = 2;

/// A chip that never idles, half an edge after power-on.
fn chip() -> Bench {
    of(config())
}

fn of(config: Config) -> Bench {
    let program = avr_asm!(mcu = "attiny1614", "loop: sts 0x3800, r0\n rjmp loop");
    let mut mcu = Bench::with(config, program);
    run_to(&mut mcu, 0.5);
    mcu
}

/// Run to the time of `edges` edges of CLK_RTC.
fn run_to(mcu: &mut Bench, edges: f64) {
    let time = Time::from_ns((edges * 1e9 / 32768.0) as u64);
    assert!(mcu.advance_to(time).is_ok());
}

/// Write the 16-bit register at `addr`, its low byte first.
fn put16(mcu: &mut Bench, addr: u32, value: u16) {
    let [low, high] = value.to_le_bytes();
    mcu.put(addr, low).unwrap();
    mcu.put(addr + 1, high).unwrap();
}

fn get16(mcu: &mut Bench, addr: u32) -> u16 {
    u16::from_le_bytes([mcu.get(addr), mcu.get(addr + 1)])
}

/// Sections 23.12.1 and 23.12.8: a write takes effect after two cycles of
/// CLK_RTC, and the counter then counts every 1 << PRESCALER of them.
#[test]
fn the_counter_counts_the_prescaled_clock() {
    for prescaler in [0, 1, 4, 10] {
        let mut mcu = chip();
        let division = f64::from(1 << prescaler);
        mcu.put(CTRLA, prescaler << 3 | 1).unwrap();
        run_to(&mut mcu, 1.9 + 5.0 * division);
        assert_eq!(get16(&mut mcu, CNT), 4, "PRESCALER {prescaler}");
        run_to(&mut mcu, 2.1 + 5.0 * division);
        assert_eq!(get16(&mut mcu, CNT), 5, "PRESCALER {prescaler}");
    }
}

/// Section 23.12.7: INT1K, the oscillator divided by 32.
#[test]
fn the_counter_counts_the_oscillator_divided_by_32() {
    let mut mcu = chip();
    mcu.put(CLKSEL, 1).unwrap();
    mcu.put(CTRLA, 1).unwrap();
    run_to(&mut mcu, 32.0 * 9.9);
    assert_eq!(get16(&mut mcu, CNT), 7);
    run_to(&mut mcu, 32.0 * 10.1);
    assert_eq!(get16(&mut mcu, CNT), 8);
}

/// Section 23.12.2: each synchronised register has a busy flag.
#[test]
fn a_write_sets_the_registers_busy_flag_for_two_cycles() {
    let mut mcu = chip();
    for (addr, busy) in [(CNT, 2), (PER, 4), (CMP, 8)] {
        put16(&mut mcu, addr, 7);
        assert_eq!(mcu.get(STATUS) & busy, busy, "{addr:#x}");
    }
    mcu.put(CTRLA, 0).unwrap();
    mcu.put(PITCTRLA, 0).unwrap();
    assert_eq!((mcu.get(STATUS), mcu.get(PITSTATUS)), (0xF, 1));
    assert_eq!((get16(&mut mcu, PER), get16(&mut mcu, CNT)), (7, 0));
    run_to(&mut mcu, 1.9);
    assert_eq!((mcu.get(STATUS), mcu.get(PITSTATUS)), (0xF, 1));
    run_to(&mut mcu, 2.1);
    assert_eq!((mcu.get(STATUS), mcu.get(PITSTATUS)), (0, 0));
    assert_eq!(get16(&mut mcu, CNT), 7);
}

/// Section 23.9: "Check these flags before writing to the mentioned registers."
#[test]
fn a_write_of_a_busy_register_faults() {
    let mut mcu = chip();
    mcu.put(CTRLA, 1).unwrap();
    assert_fault(&mcu.put(CTRLA, 0).unwrap_err(), "RTC", "busy");
    mcu.put(PITCTRLA, 1).unwrap();
    assert_fault(&mcu.put(PITCTRLA, 0).unwrap_err(), "RTC", "busy");
}

/// Section 8.5.6: the low byte of a 16-bit register goes through TEMP.
#[test]
fn the_low_byte_of_a_16_bit_register_waits_in_temp() {
    let mut mcu = chip();
    mcu.put(PER, 0x34).unwrap();
    assert_eq!((mcu.get(TEMP), mcu.get(STATUS)), (0x34, 0));
    mcu.put(PER + 1, 0x12).unwrap();
    assert_eq!(get16(&mut mcu, PER), 0x1234);
}

/// Section 23.2: the flags are set at the count after the counter equals CMP or
/// PER, and then the counter is 0.
#[test]
fn the_flags_are_set_at_the_count_after_a_match() {
    let mut mcu = chip();
    put16(&mut mcu, PER, 9);
    put16(&mut mcu, CMP, 4);
    mcu.put(CTRLA, 1).unwrap();
    // The counter is N from edge 2 + N.
    for (edge, flags, count) in
        [(6.9, 0, 4), (7.1, COMPARE, 5), (11.9, COMPARE, 9), (12.1, COMPARE | OVF, 0)]
    {
        run_to(&mut mcu, edge);
        assert_eq!((mcu.get(INTFLAGS), get16(&mut mcu, CNT)), (flags, count), "{edge}");
    }
    mcu.put(INTFLAGS, COMPARE).unwrap();
    assert_eq!(mcu.get(INTFLAGS), OVF);
    mcu.put(INTFLAGS, OVF).unwrap();
    run_to(&mut mcu, 21.9);
    assert_eq!(mcu.get(INTFLAGS), COMPARE);
    run_to(&mut mcu, 22.1);
    assert_eq!(mcu.get(INTFLAGS), COMPARE | OVF);
}

/// Figure 23-2: the PIT follows a bit of the prescaler, so that its interrupts
/// are PERIOD apart, and the first comes half of that from when the prescaler
/// starts.
#[test]
fn the_pit_raises_its_flag_once_a_period() {
    for (period, cycles) in [(1, 4.0), (3, 16.0), (9, 1024.0), (0xE, 32768.0)] {
        let mut mcu = chip();
        mcu.put(PITCTRLA, period << 3 | 1).unwrap();
        for count in 0..3 {
            let at = 2.0 + cycles * (f64::from(count) + 0.5);
            run_to(&mut mcu, at - 0.1);
            assert_eq!(mcu.get(PITINTFLAGS), 0, "PERIOD {period}, {count}");
            run_to(&mut mcu, at + 0.1);
            assert_eq!(mcu.get(PITINTFLAGS), 1, "PERIOD {period}, {count}");
            mcu.put(PITINTFLAGS, 1).unwrap();
        }
    }
}

/// Section 23.12.11: with PERIOD at 0, OFF, there is no interrupt.
#[test]
fn the_pit_without_a_period_raises_nothing() {
    let mut mcu = chip();
    mcu.put(PITCTRLA, 1).unwrap();
    run_to(&mut mcu, 70_000.0);
    assert_eq!(mcu.get(PITINTFLAGS), 0);
}

/// DS80000886C section 2.6.1: "Any write to the RTC.CTRLA register resets the
/// 15-bit prescaler".
#[test]
fn a_write_of_ctrla_resets_the_prescaler() {
    let mut mcu = chip();
    mcu.put(PITCTRLA, 3 << 3 | 1).unwrap();
    // The first would come at 10.
    run_to(&mut mcu, 7.5);
    mcu.put(CTRLA, 1).unwrap();
    run_to(&mut mcu, 16.9);
    assert_eq!(mcu.get(PITINTFLAGS), 0);
    run_to(&mut mcu, 17.1);
    assert_eq!(mcu.get(PITINTFLAGS), 1);
}

/// DS80000887C section 2.6.1: "The next count occurs ½ prescaler period after
/// the reset, resulting in a period length of 0.5 to 1.5 times the expected
/// period". DS80000886C section 2.6.1 has "a longer period" alone.
#[test]
fn a_count_can_come_half_a_period_after_a_write_of_ctrla() {
    for (mut mcu, first) in [(chip(), 18.0), (of(config().with(Erratum::RtcHalfPeriod)), 10.0)] {
        mcu.put(CTRLA, 4 << 3 | 1).unwrap();
        for (count, edge) in [(0, first), (1, first + 16.0)] {
            run_to(&mut mcu, edge - 0.1);
            assert_eq!(get16(&mut mcu, CNT), count);
            run_to(&mut mcu, edge + 0.1);
            assert_eq!(get16(&mut mcu, CNT), count + 1);
        }
    }
}

/// DS80000886C section 2.6.2.
#[test]
fn disabling_one_of_the_two_stops_the_other() {
    let mut mcu = chip();
    mcu.put(CTRLA, 1).unwrap();
    mcu.put(PITCTRLA, 1 << 3 | 1).unwrap();
    run_to(&mut mcu, 10.5);
    mcu.put(PITCTRLA, 0).unwrap();
    run_to(&mut mcu, 20.5);
    // It counted to edge 12.
    assert_eq!(get16(&mut mcu, CNT), 10);
    assert_fault(&mcu.put(PITCTRLA, 1).unwrap_err(), "RTC", "has stopped the other");
    mcu.put(CTRLA, 1).unwrap();
    run_to(&mut mcu, 25.1);
    assert_eq!(get16(&mut mcu, CNT), 13);

    let mut mcu = chip();
    mcu.put(CTRLA, 1).unwrap();
    mcu.put(PITCTRLA, 1 << 3 | 1).unwrap();
    run_to(&mut mcu, 10.5);
    mcu.put(CTRLA, 0).unwrap();
    run_to(&mut mcu, 12.5);
    mcu.put(PITINTFLAGS, 1).unwrap();
    run_to(&mut mcu, 100.5);
    assert_eq!(mcu.get(PITINTFLAGS), 0);
}

/// DS40002205A section 23.5.2.2: the prescaler is the PIT's too and "is OFF
/// when both functions are OFF". DS80000887C section 2.6 has revision C without
/// the errata.
#[test]
fn without_the_errata_the_counter_and_the_pit_leave_each_other_alone() {
    let mut mcu = of(config().without(Erratum::RtcPrescaler).without(Erratum::RtcStopsPit));
    // The flag comes every 16 edges, first at 10.
    mcu.put(PITCTRLA, 3 << 3 | 1).unwrap();
    run_to(&mut mcu, 7.5);
    mcu.put(CTRLA, 1).unwrap();
    run_to(&mut mcu, 9.9);
    assert_eq!(mcu.get(PITINTFLAGS), 0);
    run_to(&mut mcu, 10.1);
    assert_eq!(mcu.get(PITINTFLAGS), 1);
    // The counter counts from edge 9 on.
    mcu.put(PITCTRLA, 0).unwrap();
    run_to(&mut mcu, 20.5);
    assert_eq!(get16(&mut mcu, CNT), 11);
    mcu.put(PITCTRLA, 3 << 3 | 1).unwrap();
    mcu.put(CTRLA, 0).unwrap();
    run_to(&mut mcu, 25.9);
    mcu.put(PITINTFLAGS, 1).unwrap();
    run_to(&mut mcu, 42.1);
    assert_eq!((mcu.get(PITINTFLAGS), get16(&mut mcu, CNT)), (1, 13));
}

/// Section 23.8 and table 11-1: the PIT wakes the chip from power-down mode, in
/// which the counter holds.
#[test]
fn the_pit_wakes_the_chip_from_power_down_mode() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
        .org 0
            jmp main
        .org 28
            jmp pit
        main:
            clr r20
            ldi r16, 1
            sts 0x140, r16
            sts 0x152, r16
            ldi r16, (6 << 3) | 1
            sts 0x150, r16
            ldi r16, 5
            sts 0x50, r16
            sei
        loop:
            sleep
            rjmp loop
        pit:
            inc r20
            ldi r16, 1
            sts 0x153, r16
            reti
        "
    ));
    run_to(&mut mcu, 60.0);
    assert!(mcu.sleeps());
    assert_eq!(mcu.r(20), 0);
    // Every 128 edges from 64.
    run_to(&mut mcu, 1000.0);
    assert_eq!(mcu.r(20), 8);
    assert!(get16(&mut mcu, CNT) < 40);
}

/// Section 23.8: the counter runs in standby mode with RUNSTDBY set.
#[test]
fn the_counter_runs_in_standby_mode_if_told_to() {
    for (runstdby, expected) in [(0x80, 1), (0, 0)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "
            .org 0
                jmp main
            .org 24
                jmp counter
            main:
                clr r20
                ldi r16, 1
                sts 0x142, r16
                ldi r16, 3
                sts 0x50, r16
                sei
            loop:
                sleep
                rjmp loop
            counter:
                inc r20
                ldi r16, 3
                sts 0x143, r16
                reti
            "
        ));
        put16(&mut mcu, PER, 99);
        mcu.put(CTRLA, runstdby | 1).unwrap();
        run_to(&mut mcu, 150.0);
        assert_eq!(mcu.r(20), expected, "RUNSTDBY {runstdby}");
    }
}

/// Section 23.3: "The peripheral clock (CLK_PER) is required to be at least
/// four times faster than the RTC clock (CLK_RTC) for reading the counter
/// value".
#[test]
fn reading_the_counter_takes_a_faster_clock() {
    let mut mcu = chip();
    mcu.put(CTRLA, 1).unwrap();
    // OSCULP32K, undivided, as the main clock.
    mcu.put(0x61, 0).unwrap();
    mcu.put(0x60, 1).unwrap();
    run_to(&mut mcu, 100.0);
    let fault = mcu.read(CNT, Size::Byte).unwrap_err();
    assert_fault(&of_u1(fault), "RTC", "four times");
}

#[test]
fn what_is_not_modelled_faults() {
    let mut mcu = chip();
    for source in [2, 3] {
        assert_fault(&mcu.put(CLKSEL, source).unwrap_err(), "RTC", "CLKSEL");
    }
    assert_fault(&mcu.put(PITCTRLA, 0xF << 3 | 1).unwrap_err(), "RTC", "reserved");
    mcu.put(CTRLA, 1).unwrap();
    assert_fault(&mcu.put(CLKSEL, 1).unwrap_err(), "RTC", "while it runs");
    // INTCTRL holds what the program writes.
    mcu.put(INTCTRL, 0xFF).unwrap();
    assert_eq!(mcu.get(INTCTRL), 3);
}

const ASYNCCH0: u32 = 0x182;
const ASYNCCH3: u32 = 0x185;
const EVOUT0: u32 = 0x19A;

/// A chip whose event `generator` of the channel `channel` is on the pin PA2.
fn event_output(channel: u32, generator: u8) -> Bench {
    let mut mcu = chip();
    mcu.put(0x400, 1 << 2).unwrap();
    mcu.put(0x200, 1).unwrap();
    mcu.put(ASYNCCH0 + channel, generator).unwrap();
    mcu.put(EVOUT0, 3 + channel as u8).unwrap();
    mcu
}

/// When PA2 changed, in edges of CLK_RTC.
fn output_edges(mcu: &Bench) -> Vec<u64> {
    let history = mcu.nets().history(mcu.pad("PA2").unwrap());
    let edge = |time: Time| (time.as_ps() as f64 * 32768.0 / 1e12).round() as u64;
    history.iter().map(|&(time, _)| edge(time)).filter(|&edge| edge > 1).collect()
}

/// Table 23-1: OVF and CMP are pulses of one CLK_RTC period.
#[test]
fn an_overflow_and_a_match_are_events() {
    for generator in [8, 9] {
        let mut mcu = event_output(0, generator);
        put16(&mut mcu, PER, 9);
        put16(&mut mcu, CMP, 4);
        mcu.put(CTRLA, 1).unwrap();
        run_to(&mut mcu, 25.5);
        let first = if generator == 8 { 12 } else { 7 };
        assert_eq!(output_edges(&mcu), [first, first + 1, first + 10, first + 11]);
    }
}

/// Table 23-1: the events of the PIT are levels, the prescaled CLK_RTC.
#[test]
fn the_pits_prescaler_is_an_event() {
    for (generator, divider) in [(0x11, 64), (0x10, 128), (0x0A, 8192)] {
        let mut mcu = event_output(ASYNCCH3 - ASYNCCH0, generator);
        mcu.put(PITCTRLA, 1).unwrap();
        run_to(&mut mcu, 2.6 * divider as f64);
        let edges = output_edges(&mcu);
        assert_eq!(edges[..2], [2 + divider / 2, 2 + divider], "{divider}");
    }
}

/// No document says what the prescaler does while the RTC alone runs.
#[test]
fn an_event_of_the_pit_without_the_pit_faults() {
    let mut mcu = event_output(ASYNCCH3 - ASYNCCH0, 0x11);
    mcu.put(CTRLA, 1).unwrap();
    assert_fault(&mcu.fault(), "RTC", "the PIT does not");
}
