//! Tests of the timestamp and the timeout counter: RM0456 rev 7 sections 70.3.4
//! and 70.4.8 to 70.4.11.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::timer::reg as timer;

const TCP_4: u32 = 3 << 16;

/// Let `bits` bit times pass.
fn bits(b: &mut Bench, bits: u64) {
    b.pass(2 * bits);
}

/// With TSS at 01 the counter counts bit times, or TCP + 1 of them, and a write
/// "resets the counter to 0". Otherwise it reads as 0.
#[test]
fn the_timestamp_counts_bit_times() {
    for (tscc, expected) in [(0b01, 100), (TCP_4 | 0b01, 25), (0b00, 0), (0b11, 0)] {
        let mut b = bench();
        b.set(reg::TSCC, tscc);
        bits(&mut b, 20);
        assert_eq!(b.get(reg::TSCV), 0, "INIT is set");
        b.set(reg::CCCR, 0);
        bits(&mut b, 100);
        let count = b.get(reg::TSCV);
        assert!((expected..=expected + 2).contains(&count), "{tscc:#x} {count}");
        b.set(reg::TSCV, 0x1234);
        assert_eq!(b.get(reg::TSCV), 0);
        bits(&mut b, 100);
        assert!((expected..=expected + 2).contains(&b.get(reg::TSCV)));
    }
}

/// Reads FDCAN_TSCV and TIM3_CNT again and again, with interrupts of neither.
const READS: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r4, =0x4000A424 @ FDCAN_TSCV
        ldr r5, =0x40000424 @ TIM3_CNT
        ldr r7, =0x20000800 @ the test sets it once the clocks run
        movs r3, #0
    1:
        ldr r0, [r7]
        cmp r0, #0
        beq 1b
        ldr r1, [r5]
        ldr r0, [r4]
        ldr r2, [r5]
        str r0, [r7, #4]
        str r1, [r7, #8]
        str r2, [r7, #12]
        adds r3, #1
        str r3, [r7, #16]
        b 1b
    "
);

const TIM3: u32 = 0x4000_0400;
const APB1ENR1: u32 = 0x9C;

/// Have TIM3 count every `prescaler` cycles, 0.25 µs each, from `count`.
fn tim3_start(b: &mut Bench, prescaler: u32, count: u32) {
    b.or(RCC + APB1ENR1, 1 << 1).poke(TIM3 + timer::PSC, prescaler - 1).poke(TIM3 + timer::EGR, 1);
    b.poke(TIM3 + timer::CNT, count).poke(TIM3 + timer::CR1, 1);
}

/// Section 70.4.9: with TSS at 10, "TSC[15:0] reflects the external timestamp
/// counter value", which is "tim3_cnt[0:15]". "A write access has no impact."
#[test]
fn the_timestamp_reads_as_the_count_of_tim3() {
    // INIT does not stop it, and it has the lower half of the count alone.
    for (cccr, count) in [(INIT, 0), (0, 0), (0, 0x5_0000)] {
        let mut b = unclocked();
        b.mcu.load(&elf_parse(READS, EM_ARM).unwrap()).unwrap();
        let mut b = ready(b);
        b.set(reg::TSCC, 0b10).set(reg::CCCR, cccr);
        tim3_start(&mut b, 1, count);
        let mut last = 0;
        for _ in 0..3 {
            b.set(reg::TSCV, 0).poke(0x2000_0800, 1).pass(50).poke(0x2000_0800, 0).pass(20);
            let [stamp, before, after] = [4, 8, 12].map(|at| b.peek(0x2000_0800 + at));
            assert!(before & 0xFFFF < stamp && stamp < after & 0xFFFF, "{before} {stamp} {after}");
            assert_eq!(before >> 16, count >> 16);
            assert!(stamp >= last + 150, "{last} {stamp}");
            last = stamp;
        }
    }
}

/// TIM3 without its clock reads as 0 if its count is 0, and is a fault
/// otherwise. A debugger cannot wait for the count.
#[test]
fn timestamps_from_tim3_need_it_clocked() {
    let mut b = bench();
    b.set(reg::TSCC, 0b10).start(0).send(std(1, &[])).pass(200);
    assert_eq!(b.element(FIFO_0, 0)[1] & 0xFFFF, 0);
    tim3_start(&mut b, 1, 1000);
    b.poke(TIM3 + timer::CR1, 0).poke(RCC + APB1ENR1, 0).send(std(1, &[]));
    assert_eq!(what(b.stops(100)), "a timer with its clock disabled in RCC");
    let read = b.mcu.read(FDCAN1 + reg::TSCV, Size::Word).unwrap_err();
    assert_eq!(what(read), "an access from outside the core that is answered later");
}

/// Section 70.4.9: "The internal/external timestamp counter value is captured
/// on start of frame (both Rx and Tx)." With TIM3's, that goes for a frame with
/// a bit rate switch too: "CAN FD requires an external counter".
#[test]
fn a_frame_has_the_count_of_tim3_at_its_start() {
    let mut b = bench();
    b.set(reg::TSCC, 0b10).fill(0, &std(1, &[]), EFC).start(0);
    // It counts microseconds.
    tim3_start(&mut b, 4, 0x3_1000);
    b.send(std(1, &[1; 8])).pass(400);
    let received = b.element(FIFO_0, 0)[1] & 0xFFFF;
    // SOF is sampled 1.5 µs after its start, which may be a bit away.
    assert!((0x1001..=0x1005).contains(&received), "{received:#x}");
    let now = b.peek(TIM3 + timer::CNT) & 0xFFFF;
    b.set(reg::TXBAR, 1).pass(200);
    let sent = b.peek(EVENTS + 4) & 0xFFFF;
    assert!((now + 1..=now + 5).contains(&sent), "{now} {sent}");
}

/// Whether the wrap-around of TIM3's count sets TSW is open, so that enabling
/// its interrupt is refused.
#[test]
fn the_wrap_around_of_tim3_has_no_interrupt() {
    let mut b = bench();
    b.set(reg::TSCC, 0b10);
    assert!(b.refused(reg::IE, TSW).contains("TSWE"));
    let mut b = bench();
    b.set(reg::IE, TSW);
    assert!(b.refused(reg::TSCC, 0b10).contains("TSWE"));
}

/// "On start of frame reception/transmission, the counter value is captured and
/// stored" with the frame, or its Tx event.
#[test]
fn a_frame_has_the_timestamp_of_its_start() {
    let mut b = bench();
    b.set(reg::TSCC, 0b01).fill(0, &std(1, &[]), EFC).start(0);
    b.set(reg::TSCV, 0).send(std(1, &[1; 8])).pass(400);
    let received = b.element(FIFO_0, 0)[1] & 0xFFFF;
    assert!((1..=3).contains(&received), "{received}");
    bits(&mut b, 100);
    let now = b.get(reg::TSCV);
    b.set(reg::TXBAR, 1).pass(200);
    let sent = b.peek(EVENTS + 4) & 0xFFFF;
    assert!((now + 1..=now + 3).contains(&sent), "{now} {sent}");
}

/// "When the timestamp counter wraps around, the interrupt flag" TSW "is set",
/// but not by a write.
#[test]
fn the_timestamp_wraps_around() {
    let mut b = bench();
    b.set(reg::TSCC, 0b01).set(reg::IE, TSW).set(reg::ILE, 1).set(reg::CCCR, 0);
    bits(&mut b, 60_000);
    b.set(reg::TSCV, 0);
    bits(&mut b, 65_530);
    while b.get(reg::TSCV) < 0xFFFF {
        bits(&mut b, 1);
    }
    assert_eq!((b.get(reg::IR), b.lines()), (0, [false, false]));
    bits(&mut b, 5);
    // Without an access.
    assert_eq!(b.lines(), [true, false]);
    assert_eq!(b.get(reg::IR), TSW);
    assert!(b.get(reg::TSCV) < 10);
    bits(&mut b, 65_520);
    b.set(reg::IR, TSW);
    bits(&mut b, 20);
    assert_eq!(b.get(reg::IR), TSW);
}

/// Continuous operation: "the counter starts when INIT is cleared", sets TOO as
/// it reaches 0, and "is immediately restarted at" TOP. A write to FDCAN_TOCV
/// presets it.
#[test]
fn the_timeout_counter_runs_on() {
    let mut b = bench();
    b.set(reg::TOCC, 100 << 16 | ETOC).set(reg::IE, TOO).set(reg::ILE, 1);
    // CCE presets it.
    b.stop(0);
    assert_eq!(b.get(reg::TOCV), 100);
    bits(&mut b, 200);
    assert_eq!((b.get(reg::TOCV), b.get(reg::IR)), (100, 0));
    b.set(reg::CCCR, 0);
    bits(&mut b, 60);
    let left = b.get(reg::TOCV);
    assert!((38..=40).contains(&left), "{left}");
    b.set(reg::TOCV, 7);
    assert_eq!(b.get(reg::TOCV), 100);
    bits(&mut b, 95);
    assert_eq!(b.get(reg::IR), 0);
    bits(&mut b, 10);
    assert_eq!(b.lines(), [true, false]);
    assert!((90..=99).contains(&b.get(reg::TOCV)));
    b.set(reg::IR, TOO);
    bits(&mut b, 100);
    assert_eq!(b.get(reg::IR), TOO);
    // TCP divides it too.
    let mut b = bench();
    b.set(reg::TOCC, 100 << 16 | ETOC).set(reg::TSCC, TCP_4).stop(0).set(reg::CCCR, 0);
    bits(&mut b, 100);
    assert!((74..=75).contains(&b.get(reg::TOCV)));
    // It stands still without ETOC, and a period of 0 is no use.
    let mut b = bench();
    b.set(reg::TOCC, 100 << 16).stop(0).set(reg::CCCR, 0);
    bits(&mut b, 200);
    assert_eq!((b.get(reg::TOCV), b.get(reg::IR)), (100, 0));
    let mut b = bench();
    b.set(reg::TOCC, ETOC);
    assert!(b.refused(reg::CCCR, 0).contains("a period of 0"));
}

/// Controlled by a FIFO: "an empty FIFO presets the counter", and
/// "Down-counting is started when the first FIFO element is stored. Writing to
/// FDCAN_TOCV has no effect." It "is stopped" at 0 (section 70.4.11).
#[test]
fn a_fifo_controls_the_timeout_counter() {
    for (tos, rxgfc, acknowledge) in
        [(1, 0b10 << 4, reg::TXEFA), (2, 0, reg::RXF0A), (3, 0b01 << 4, reg::RXF1A)]
    {
        let mut b = bench();
        b.set(reg::TOCC, 200 << 16 | tos << 1 | ETOC).set(reg::RXGFC, rxgfc);
        b.set(reg::IE, TOO).set(reg::ILE, 1).fill(0, &std(1, &[]), EFC).start(0);
        bits(&mut b, 300);
        assert_eq!((b.get(reg::TOCV), b.get(reg::IR)), (200, 0));
        if tos == 1 {
            b.set(reg::TXBAR, 1);
        } else {
            b.send(std(1, &[]));
        }
        bits(&mut b, 150);
        let left = b.get(reg::TOCV);
        assert!((90..=110).contains(&left), "{tos} {left}");
        b.set(reg::TOCV, 0);
        assert_eq!(b.get(reg::TOCV), left);
        bits(&mut b, 120);
        assert_eq!((b.lines(), b.get(reg::TOCV)), ([true, false], 0));
        b.set(reg::IR, FLAGS);
        bits(&mut b, 300);
        assert_eq!((b.get(reg::IR), b.get(reg::TOCV)), (0, 0));
        b.set(acknowledge, 0);
        bits(&mut b, 300);
        assert_eq!((b.get(reg::IR), b.get(reg::TOCV)), (0, 200));
    }
}
