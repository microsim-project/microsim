//! What the TCA of an ATtiny1614 counts and puts on its pins. The test bench
//! writes its registers, as the program would. Section numbers are
//! DS40002204A's.

use microsim_asm::avr_asm;

use crate::xt::testing::{Bench, assert_fault};

const CTRLA: u32 = 0xA00;
const CTRLB: u32 = 0xA01;
const CTRLC: u32 = 0xA02;
const CTRLD: u32 = 0xA03;
const CTRLECLR: u32 = 0xA04;
const CTRLESET: u32 = 0xA05;
const CTRLFCLR: u32 = 0xA06;
const CTRLFSET: u32 = 0xA07;
const EVCTRL: u32 = 0xA09;
const INTCTRL: u32 = 0xA0A;
const INTFLAGS: u32 = 0xA0B;
const CNT: u32 = 0xA20;
const PER: u32 = 0xA26;
const CMP0: u32 = 0xA28;
const CMP1: u32 = 0xA2A;
const CMP2: u32 = 0xA2C;
const PERBUF: u32 = 0xA36;
const CMP0BUF: u32 = 0xA38;
const CMP1BUF: u32 = 0xA3A;

const SYNCSTROBE: u32 = 0x181;
const SYNCUSER0: u32 = 0x1A2;
const PORTMUX_CTRLC: u32 = 0x202;
const PORTA_DIR: u32 = 0x400;
const PORTB_DIR: u32 = 0x420;

const OVF: u8 = 1 << 0;
const HUNF: u8 = 1 << 1;
const DIR: u8 = 1 << 0;
const LUPD: u8 = 1 << 1;
const ALUPD: u8 = 1 << 3;
const UPDATE: u8 = 1 << 2;
const RESTART: u8 = 2 << 2;
const RESET: u8 = 3 << 2;

const NORMAL: u8 = 0;
const FRQ: u8 = 1;
const SINGLESLOPE: u8 = 3;
const DSTOP: u8 = 5;
const DSBOTH: u8 = 6;
const DSBOTTOM: u8 = 7;

/// WO0 to WO5 by default: table 5-1.
const WO: [&str; 6] = ["PB0", "PB1", "PB2", "PA3", "PA4", "PA5"];

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

fn put16(mcu: &mut Bench, addr: u32, value: u16) {
    let [low, high] = value.to_le_bytes();
    mcu.put(addr, low).unwrap();
    mcu.put(addr + 1, high).unwrap();
}

fn get16(mcu: &mut Bench, addr: u32) -> u16 {
    u16::from_le_bytes([mcu.get(addr), mcu.get(addr + 1)])
}

/// An idle chip whose TCA has the mode and enabled outputs of `ctrlb`, `period`
/// and `compares`, and all of its pins as outputs.
fn bench(ctrlb: u8, period: u16, compares: [u16; 3]) -> Bench {
    let mut mcu = Bench::new(IDLE);
    mcu.run_for(10);
    mcu.put(PORTB_DIR, 0x0F).unwrap();
    mcu.put(PORTA_DIR, 0x38).unwrap();
    mcu.put(CTRLB, ctrlb).unwrap();
    put16(&mut mcu, PER, period);
    for (register, compare) in [CMP0, CMP1, CMP2].into_iter().zip(compares) {
        put16(&mut mcu, register, compare);
    }
    mcu
}

/// Start the timer with CLKSEL at `clksel`, and return the cycle.
fn start(mcu: &mut Bench, clksel: u8) -> u64 {
    mcu.put(CTRLA, clksel << 1 | 1).unwrap();
    mcu.cycles()
}

/// The counts from the cycle `start` on, every second cycle.
fn counts(mcu: &mut Bench, start: u64, cycles: u64) -> Vec<u16> {
    let at = |mcu: &mut Bench, cycle| {
        mcu.run_to(cycle);
        get16(mcu, CNT)
    };
    (0..=cycles).step_by(2).map(|cycle| at(mcu, start + cycle)).collect()
}

/// When `pin` changed since the cycle `start`, in cycles from there.
fn edges(mcu: &Bench, pin: &str, start: u64) -> Vec<u64> {
    let edges = mcu.edges(pin).into_iter();
    edges.filter_map(|edge| edge.checked_sub(start)).filter(|&edge| edge > 0).collect()
}

/// Section 20.3.3.1: "When TOP is reached while the counter is counting up, the
/// counter will wrap to '0' at the next clock tick."
#[test]
fn the_counter_counts_up_to_top_and_starts_again() {
    let mut mcu = bench(NORMAL, 5, [0; 3]);
    let start = start(&mut mcu, 0);
    assert_eq!(counts(&mut mcu, start, 14), [0, 2, 4, 0, 2, 4, 0, 2]);
}

/// Section 20.3.3.1: "When counting down, the counter is reloaded with the
/// Period (TCAn.PER) register value when BOTTOM is reached."
#[test]
fn the_counter_counts_down_to_bottom_and_is_reloaded() {
    let mut mcu = bench(NORMAL, 5, [0; 3]);
    mcu.put(CTRLESET, DIR).unwrap();
    let start = start(&mut mcu, 0);
    assert_eq!(counts(&mut mcu, start, 12), [0, 4, 2, 0, 4, 2, 0]);
    assert_eq!(mcu.get(CTRLECLR), DIR);
}

/// Section 20.5.1: the values of CLKSEL.
#[test]
fn clksel_divides_the_clock() {
    for (clksel, divider) in [1, 2, 4, 8, 16, 64, 256, 1024].into_iter().enumerate() {
        let mut mcu = bench(NORMAL, 0xFFFF, [0; 3]);
        let start = start(&mut mcu, clksel as u8);
        mcu.run_to(start + 4 * divider - 2);
        assert_eq!(get16(&mut mcu, CNT), if divider == 1 { 2 } else { 3 }, "{divider}");
        mcu.run_to(start + 4 * divider);
        assert_eq!(get16(&mut mcu, CNT), 4, "{divider}");
    }
}

/// Figure 20-6: a new TOP below the counter has it count on to MAX.
#[test]
fn a_period_below_the_counter_has_it_wrap_at_max() {
    let mut mcu = bench(NORMAL, 0xFFFF, [0; 3]);
    put16(&mut mcu, CNT, 0xFFF0);
    let start = start(&mut mcu, 0);
    put16(&mut mcu, PER, 0x100);
    mcu.run_to(start + 14);
    assert_eq!((get16(&mut mcu, CNT), mcu.get(INTFLAGS) & OVF), (0xFFFE, 0));
    mcu.run_to(start + 20);
    assert_eq!((get16(&mut mcu, CNT), mcu.get(INTFLAGS) & OVF), (4, 0));
}

/// Table 20-6: OVF is set at TOP, or at BOTTOM when counting down. Section
/// 20.5.11: CMPn is set by a match. Both with the next tick: section 20.2.1.
/// OVF is cleared "only by writing a '1' to its bit location".
#[test]
fn flags_are_set_with_the_tick_after_a_match() {
    let mut mcu = bench(NORMAL, 7, [3, 5, 9]);
    let start = start(&mut mcu, 0);
    for (cycle, flags) in [(2, 0), (4, 0x10), (6, 0x30), (8, 0x31), (20, 0x31)] {
        mcu.run_to(start + cycle);
        assert_eq!(mcu.get(INTFLAGS), flags, "{cycle}");
    }
    mcu.put(INTFLAGS, 0x11).unwrap();
    assert_eq!(mcu.get(INTFLAGS), 0x20);
}

/// Table 20-6: OVF is set at TOP, BOTTOM or both in the dual-slope modes, and
/// at BOTTOM in single-slope mode.
#[test]
fn each_mode_has_its_overflow() {
    for (mode, at_top, at_bottom) in
        [(DSTOP, true, false), (DSBOTH, true, true), (DSBOTTOM, false, true)]
    {
        let mut mcu = bench(mode, 10, [20; 3]);
        put16(&mut mcu, CNT, 1);
        let start = start(&mut mcu, 0);
        mcu.run_to(start + 8);
        assert_eq!(mcu.get(INTFLAGS), 0, "{mode}");
        mcu.run_to(start + 10);
        assert_eq!(mcu.get(INTFLAGS), at_top.into(), "{mode}");
        mcu.put(INTFLAGS, OVF).unwrap();
        mcu.run_to(start + 18);
        assert_eq!(mcu.get(INTFLAGS), 0, "{mode}");
        mcu.run_to(start + 20);
        assert_eq!(mcu.get(INTFLAGS), at_bottom.into(), "{mode}");
    }
    let mut mcu = bench(SINGLESLOPE, 10, [20; 3]);
    put16(&mut mcu, CNT, 1);
    let start = start(&mut mcu, 0);
    mcu.run_to(start + 10);
    assert_eq!((get16(&mut mcu, CNT), mcu.get(INTFLAGS)), (0, 0));
    mcu.run_to(start + 12);
    assert_eq!(mcu.get(INTFLAGS), OVF);
}

/// Section 20.3.5: a flag requests its interrupt while that is enabled, from
/// the vectors 8 to 12 of table 7-2.
#[test]
fn flags_request_their_interrupts() {
    for (bit, compares, flag) in [(0, [99; 3], 0x01), (4, [2; 3], 0x71), (6, [99, 99, 2], 0x41)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "
            jmp start
            .rept 7
            jmp other
            .endr
            .rept 5
            jmp handler
            .endr
        start:
            sei
        other:
            rjmp .-2
        handler:
            lds r20, 0xA0B
            rjmp .-2
            "
        ));
        mcu.put(PER, 5).unwrap();
        mcu.put(PER + 1, 0).unwrap();
        for (register, compare) in [CMP0, CMP1, CMP2].into_iter().zip(compares) {
            put16(&mut mcu, register, compare);
        }
        mcu.put(INTCTRL, 1 << bit).unwrap();
        mcu.run_for(20);
        mcu.put(CTRLA, 1).unwrap();
        mcu.run_for(50);
        assert_eq!(mcu.r(20), flag, "{bit}");
    }
}

/// Section 20.3.3.4.3: the output is set at BOTTOM and cleared on the match, so
/// that it is high for CMPn of PER + 1 counts. "CMPn = BOTTOM will produce a
/// static low signal on WOn while CMPn > TOP will produce a static high
/// signal".
#[test]
fn single_slope_mode_has_the_duty_cycle_of_the_compare_value() {
    let mut mcu = bench(SINGLESLOPE | 0x70, 9, [3, 0, 10]);
    let start = start(&mut mcu, 0);
    mcu.run_to(start + 30);
    assert_eq!(edges(&mcu, WO[0], start), [1, 4, 11, 14, 21, 24]);
    assert_eq!(edges(&mcu, WO[1], start), []);
    assert_eq!(edges(&mcu, WO[2], start), [1]);
}

/// Section 20.3.3.4.4: "set at BOTTOM, cleared on compare match when
/// up-counting and set on compare match when down-counting". The period is
/// 2 * PER.
#[test]
fn dual_slope_mode_centres_its_pulses_on_bottom() {
    let mut mcu = bench(DSBOTTOM | 0x70, 8, [3, 0, 8]);
    let start = start(&mut mcu, 0);
    mcu.run_to(start + 50);
    assert_eq!(edges(&mcu, WO[0], start), [1, 4, 14, 20, 30, 36, 46]);
    assert_eq!(edges(&mcu, WO[1], start), []);
    assert_eq!(edges(&mcu, WO[2], start), [1]);
}

/// Section 20.3.3.4.2: the output "is toggled on each compare match", with CMP0
/// as TOP: a period of 2 * (CMP0 + 1).
#[test]
fn frequency_mode_toggles_its_outputs() {
    let mut mcu = bench(FRQ | 0x30, 0xFFFF, [4, 2, 0]);
    let start = start(&mut mcu, 1);
    mcu.run_to(start + 42);
    assert_eq!(edges(&mcu, WO[0], start), [10, 20, 30, 40]);
    assert_eq!(edges(&mcu, WO[1], start), [6, 16, 26, 36]);
}

/// Section 20.3.3.4.1: a channel needs CMPnEN, a waveform mode, and its pin as
/// an output. PORTMUX.CTRLC selects its other pin.
#[test]
fn an_output_needs_its_channel_enabled_and_its_pin_an_output() {
    let mut mcu = bench(SINGLESLOPE | 0x10, 9, [5; 3]);
    let from = start(&mut mcu, 0);
    mcu.run_for(20);
    assert_eq!(edges(&mcu, WO[1], from), []);
    mcu.put(PORTB_DIR, 0x0E).unwrap();
    mcu.run_for(2);
    let from = mcu.cycles();
    mcu.run_for(20);
    assert_eq!(edges(&mcu, WO[0], from), []);
    mcu.put(PORTMUX_CTRLC, 1).unwrap();
    let from = mcu.cycles();
    mcu.run_for(20);
    assert_eq!(edges(&mcu, "PB3", from).windows(2).map(|e| e[1] - e[0]).max(), Some(5));

    let mut mcu = bench(NORMAL | 0x70, 9, [5; 3]);
    let from = start(&mut mcu, 0);
    mcu.run_for(20);
    assert_eq!(edges(&mcu, WO[0], from), []);
}

/// Section 20.5.3: CMPnOV sets the output "when the timer/counter is not
/// enabled".
#[test]
fn ctrlc_sets_the_outputs_of_a_timer_that_stands_still() {
    let mut mcu = bench(SINGLESLOPE | 0x70, 9, [5; 3]);
    mcu.put(CTRLC, 0b101).unwrap();
    mcu.run_for(2);
    let levels = WO[..3].iter().map(|pin| mcu.level(pin).bit().unwrap());
    assert_eq!(levels.collect::<Vec<_>>(), [true, false, true]);
    start(&mut mcu, 0);
    let fault = mcu.put(CTRLC, 0).unwrap_err();
    assert_fault(&fault, "TCA0", "CTRLC");
}

/// Section 20.3.3.2: a buffer is valid once it is written, and copied at the
/// UPDATE condition, which is BOTTOM in single-slope mode.
#[test]
fn buffers_are_taken_over_at_the_update() {
    let mut mcu = bench(SINGLESLOPE | 0x10, 9, [3, 0, 0]);
    let start = start(&mut mcu, 0);
    mcu.run_to(start + 4);
    put16(&mut mcu, CMP0BUF, 5);
    put16(&mut mcu, PERBUF, 11);
    assert_eq!(mcu.get(CTRLFSET), 0b11);
    mcu.run_to(start + 10);
    assert_eq!((get16(&mut mcu, CMP0), get16(&mut mcu, PER)), (3, 9));
    mcu.run_to(start + 12);
    assert_eq!((get16(&mut mcu, CMP0), get16(&mut mcu, PER)), (5, 11));
    assert_eq!(mcu.get(CTRLFCLR), 0);
    mcu.run_to(start + 40);
    assert_eq!(edges(&mcu, WO[0], start), [1, 4, 11, 16, 23, 28, 35, 40]);
}

/// Table 20-6: in normal mode the UPDATE condition is TOP.
#[test]
fn normal_mode_updates_at_top() {
    let mut mcu = bench(NORMAL, 9, [0; 3]);
    let start = start(&mut mcu, 0);
    put16(&mut mcu, PERBUF, 3);
    assert_eq!(counts(&mut mcu, start, 18), [0, 2, 4, 6, 8, 0, 2, 0, 2, 0]);
}

/// Section 20.5.5: with LUPD "no update of the buffered registers is
/// performed". Section 20.3.3.5: the UPDATE command does it anyway.
#[test]
fn lupd_holds_the_update_but_for_the_command() {
    let mut mcu = bench(NORMAL, 9, [0; 3]);
    mcu.put(CTRLESET, LUPD).unwrap();
    put16(&mut mcu, PERBUF, 3);
    start(&mut mcu, 0);
    mcu.run_for(30);
    assert_eq!((get16(&mut mcu, PER), mcu.get(CTRLFSET)), (9, 1));
    mcu.put(CTRLESET, UPDATE).unwrap();
    assert_eq!((get16(&mut mcu, PER), mcu.get(CTRLFSET)), (3, 0));
}

/// Section 20.5.2: with ALUPD, LUPD is set until the buffers of all enabled
/// channels are valid, and again with the update.
#[test]
fn alupd_waits_for_the_buffers_of_all_enabled_channels() {
    let mut mcu = bench(SINGLESLOPE | 0x30 | ALUPD, 9, [3, 4, 0]);
    start(&mut mcu, 0);
    put16(&mut mcu, CMP0BUF, 5);
    mcu.run_for(30);
    assert_eq!((get16(&mut mcu, CMP0), mcu.get(CTRLESET)), (3, LUPD));
    put16(&mut mcu, CMP1BUF, 6);
    assert_eq!(mcu.get(CTRLESET), 0);
    mcu.run_for(12);
    assert_eq!((get16(&mut mcu, CMP0), get16(&mut mcu, CMP1)), (5, 6));
    assert_eq!(mcu.get(CTRLESET), LUPD);
}

/// Section 20.3.3.5: with RESTART "the counter, direction, and all compare
/// outputs are set to '0'".
#[test]
fn restart_clears_the_counter_the_direction_and_the_outputs() {
    let mut mcu = bench(DSTOP | 0x10, 20, [15, 0, 0]);
    let start = start(&mut mcu, 0);
    mcu.run_to(start + 30);
    assert_eq!((get16(&mut mcu, CNT), mcu.get(CTRLESET), mcu.get(CTRLC)), (10, DIR, 1));
    mcu.put(CTRLESET, RESTART).unwrap();
    assert_eq!((get16(&mut mcu, CNT), mcu.get(CTRLESET), mcu.get(CTRLC)), (0, 0, 0));
    mcu.run_for(4);
    assert_eq!(get16(&mut mcu, CNT), 4);
}

/// Section 20.3.3.5: RESET sets all registers to their initial values, "only
/// when the timer/counter is not running".
#[test]
fn reset_works_while_the_timer_stands_still() {
    let mut mcu = bench(SINGLESLOPE | 0x10, 20, [15, 0, 0]);
    start(&mut mcu, 0);
    mcu.put(CTRLESET, RESET).unwrap();
    assert_eq!(get16(&mut mcu, PER), 20);
    mcu.put(CTRLA, 0).unwrap();
    mcu.put(CTRLESET, RESET).unwrap();
    assert_eq!((get16(&mut mcu, PER), get16(&mut mcu, CNT)), (0xFFFF, 0));
    assert_eq!((mcu.get(CTRLB), get16(&mut mcu, CMP0)), (0, 0));
    mcu.put(CTRLECLR, RESET).unwrap_err();
}

/// Section 20.3.3.1: "The write access to TCAn.CNT has higher priority than
/// count, clear or reload, and will be immediate."
#[test]
fn the_counter_can_be_written_while_it_runs() {
    let mut mcu = bench(NORMAL, 0xFFFF, [0; 3]);
    start(&mut mcu, 0);
    mcu.run_for(8);
    put16(&mut mcu, CNT, 0x1234);
    assert_eq!(get16(&mut mcu, CNT), 0x1234);
    mcu.run_for(2);
    assert_eq!(get16(&mut mcu, CNT), 0x1236);
}

fn split(low: [u8; 4], high: [u8; 4], outputs: u8) -> Bench {
    let mut mcu = bench(NORMAL, 0xFFFF, [0; 3]);
    mcu.put(CTRLD, 1).unwrap();
    for (at, register) in [PER, CMP0, CMP1, CMP2].into_iter().enumerate() {
        mcu.put(register, low[at]).unwrap();
        mcu.put(register + 1, high[at]).unwrap();
    }
    mcu.put(CTRLB, outputs).unwrap();
    mcu
}

/// Section 20.3.3.6: split mode has two 8-bit timers that count down, each
/// with its own period, and with underflow flags. The high one has no compare
/// flags.
#[test]
fn split_mode_has_two_timers_that_count_down() {
    let mut mcu = split([9, 3, 0xFF, 0xFF], [5, 0xFF, 2, 0xFF], 0);
    let start = start(&mut mcu, 0);
    let mut seen = Vec::new();
    for cycle in (0..=12).step_by(2) {
        mcu.run_to(start + cycle);
        seen.push((mcu.get(CNT), mcu.get(CNT + 1)));
    }
    assert_eq!(seen, [(0, 0), (8, 4), (6, 2), (4, 0), (2, 4), (0, 2), (8, 0)]);
    assert_eq!(mcu.get(INTFLAGS), 0x10 | HUNF | OVF);
}

/// Section 20.3.3.6: each timer has three outputs with single-slope waveforms.
/// Those of Microchip's simulator are high for HCMPn counts, up to BOTTOM.
#[test]
fn split_mode_has_six_outputs() {
    let mut mcu = split([9, 3, 0, 9], [5, 2, 5, 0], 0x77);
    let start = start(&mut mcu, 0);
    mcu.run_to(start + 24);
    // The low timer is reloaded at 1, 11 and 21, and the high one at 1, 7, 13
    // and 19.
    assert_eq!(edges(&mcu, WO[0], start), [8, 11, 18, 21]);
    assert_eq!(edges(&mcu, WO[1], start), []);
    assert_eq!(edges(&mcu, WO[2], start), [2, 11, 12, 21, 22]);
    assert_eq!(edges(&mcu, WO[3], start), [5, 7, 11, 13, 17, 19, 23]);
    assert_eq!(edges(&mcu, WO[4], start), [2, 7, 8, 13, 14, 19, 20]);
    assert_eq!(edges(&mcu, WO[5], start), []);
}

/// Section 20.7.6: a command needs CMDEN to be BOTH.
#[test]
fn commands_of_split_mode_need_both_timers() {
    let mut mcu = split([9, 0, 0, 0], [5, 0, 0, 0], 0);
    start(&mut mcu, 0);
    mcu.run_for(4);
    mcu.put(CTRLESET, RESTART).unwrap();
    assert_eq!((mcu.get(CNT), mcu.get(CNT + 1)), (6, 2));
    assert_fault(&mcu.put(CTRLESET, RESTART | 1).unwrap_err(), "TCA0", "reserved command");
    mcu.put(CTRLESET, RESTART | 3).unwrap();
    assert_eq!((mcu.get(CNT), mcu.get(CNT + 1)), (0, 0));
}

/// Section 20.6: split mode has no buffers, event actions or TEMP.
#[test]
fn split_mode_does_not_have_every_register() {
    for register in [CTRLFSET, EVCTRL, 0xA0F, PERBUF, CMP0BUF + 1] {
        let mut mcu = split([9; 4], [5; 4], 0);
        assert_fault(&mcu.put(register, 0).unwrap_err(), "TCA0", "split mode");
    }
}

#[test]
fn what_no_document_settles_faults() {
    let mut mcu = split([9, 11, 0, 0], [5, 0, 0, 0], 1);
    start(&mut mcu, 0);
    assert_fault(&mcu.fault(), "TCA0", "above the period");

    let mut mcu = bench(SINGLESLOPE | 0x10, 9, [5; 3]);
    assert_fault(&mcu.put(CTRLESET, DIR).unwrap_err(), "TCA0", "counts down");
    let mut mcu = bench(DSTOP, 9, [5; 3]);
    assert_fault(&mcu.put(EVCTRL, 3 << 1 | 1).unwrap_err(), "TCA0", "dual-slope");
    let mut mcu = bench(NORMAL, 9, [5; 3]);
    assert_fault(&mcu.put(CTRLB, 2).unwrap_err(), "TCA0", "WGMODE");
    assert_fault(&mcu.put(EVCTRL, 4 << 1).unwrap_err(), "TCA0", "EVACT");
    start(&mut mcu, 0);
    assert_fault(&mcu.put(CTRLD, 1).unwrap_err(), "TCA0", "SPLITM");
}

/// A TCA that takes the software events of SYNCCH0 with the event action
/// `action`.
fn listening(action: u8) -> Bench {
    let mut mcu = bench(NORMAL, 0xFFFF, [0; 3]);
    mcu.put(SYNCUSER0, 1).unwrap();
    mcu.put(EVCTRL, action << 1 | 1).unwrap();
    start(&mut mcu, 0);
    mcu
}

/// Section 20.5.9: EVACT_POSEDGE counts positive edges, and EVACT_ANYEDGE both.
/// Section 14.3.2.4: a strobe inverts the channel for a cycle.
#[test]
fn events_are_counted_in_place_of_the_clock() {
    for (action, per_event) in [(0, 1), (1, 2)] {
        let mut mcu = listening(action);
        mcu.run_for(10);
        assert_eq!(get16(&mut mcu, CNT), 0);
        for event in 1..=3 {
            mcu.put(SYNCSTROBE, 1).unwrap();
            mcu.run_for(4);
            assert_eq!(get16(&mut mcu, CNT), event * per_event, "{action}");
        }
        // The other channel is not its.
        mcu.put(SYNCSTROBE, 2).unwrap();
        mcu.run_for(4);
        assert_eq!(get16(&mut mcu, CNT), 3 * per_event);
    }
}

/// Section 20.5.9: EVACT_HIGHLVL counts "prescaled clock cycles while the event
/// signal is high", and EVACT_UPDOWN counts down then.
#[test]
fn the_level_of_an_event_gates_or_turns_the_counter() {
    let mut mcu = listening(2);
    mcu.run_for(10);
    mcu.put(SYNCSTROBE, 1).unwrap();
    mcu.run_for(10);
    assert_eq!(get16(&mut mcu, CNT), 1);

    let mut mcu = listening(3);
    mcu.run_for(10);
    mcu.put(SYNCSTROBE, 1).unwrap();
    mcu.run_for(10);
    // Nineteen up and one down.
    assert_eq!((get16(&mut mcu, CNT), mcu.get(CTRLESET)), (18, 0));
}

/// Table 11-1: the timer runs in idle mode, and not in standby.
#[test]
fn the_timer_stands_still_in_standby_mode() {
    for (mode, counts) in [(0u8, true), (1, false)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "lds r16, 0x1C\n sts 0x50, r16\n sleep\n rjmp .-2"
        ));
        mcu.put(0x1C, mode << 1 | 1).unwrap();
        mcu.put(CTRLA, 1).unwrap();
        mcu.run_for(500);
        assert!(mcu.sleeps());
        assert_eq!(get16(&mut mcu, CNT) > 100, counts, "{mode}");
    }
}
