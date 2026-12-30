//! The frame timer: sections 71.6.2 and 71.6.3.

use super::*;

/// Section 71.6.3: FN has the number of the last SOF, and LCK is set after two
/// consecutive ones following a reset.
#[test]
fn each_start_of_frame_sets_sof_with_its_number() {
    let mut b = Bench::ready();
    let mut last = None;
    for n in 1..=3 {
        while b.read(reg::ISTR) & SOF == 0 {
            b.pass(Time::from_us(10));
        }
        b.set(reg::ISTR, 0);
        let frame = b.read(reg::FNR);
        assert_eq!(frame & LCK != 0, n >= 2, "{n}");
        assert_eq!(frame & LSOF, 0);
        assert!(last.is_none_or(|last| frame & 0x7FF == last + 1));
        last = Some(frame & 0x7FF);
    }
    assert_eq!(b.read(reg::ISTR) & (ESOF | SUSP), 0);
}

/// Section 71.6.2: ESOF "when an SOF packet is expected but not received", each
/// millisecond, and with three in a row SUSP. Section 71.6.3: LSOF counts them.
#[test]
fn three_missing_starts_of_frames_suspend() {
    let mut b = Bench::ready();
    b.pass(Time::from_ms(2)).run(async |mut host| host.suspend().await);
    while b.read(reg::FNR) & LSOF == 0 {
        b.set(reg::ISTR, 0).pass(Time::from_us(1));
    }
    // The bus has been idle for a frame, and the 2 µs that the model leaves.
    let dp = b.mcu.pad("PA12").unwrap();
    let idle = b.mcu.now() - b.mcu.nets().history(dp).last().unwrap().0;
    assert!(idle < Time::from_us(1_005), "{idle:?}");
    for lost in 2..=3 {
        assert_eq!(b.read(reg::ISTR) & SUSP, 0, "{lost}");
        b.set(reg::ISTR, 0);
        while b.read(reg::ISTR) & ESOF == 0 {
            b.pass(Time::from_us(1));
        }
        assert_eq!(b.read(reg::FNR) & LSOF, lost << 11);
    }
    assert_eq!(b.read(reg::ISTR) & (ESOF | SUSP), ESOF | SUSP);
    assert_eq!(b.read(reg::FNR) & (LSOF | LCK), LSOF);
}

/// A bus that has nothing on it from the start suspends after 3 ms too, and is
/// told of again until the device is suspended.
#[test]
fn an_idle_bus_suspends_after_3_ms() {
    let mut b = Bench::attached();
    b.pass(Time::from_us(2_900));
    assert_eq!(b.read(reg::ISTR) & (SUSP | ESOF), ESOF);
    b.pass(Time::from_us(200));
    assert_eq!(b.read(reg::ISTR) & SUSP, SUSP);
    b.set(reg::ISTR, 0).pass(Time::from_ms(4));
    assert_eq!(b.read(reg::ISTR) & SUSP, SUSP);
    // LSOF counts to 3.
    assert_eq!(b.read(reg::FNR) & (LSOF | LCK), LSOF);
    b.set(reg::CNTR, SUSPEN).set(reg::ISTR, 0).pass(Time::from_ms(10));
    assert_eq!(b.read(reg::ISTR), 0);
}

/// No document has the width of the pulse, only that the signal is there:
/// DS14216 rev 5 table 28.
#[test]
fn usb_sof_is_a_pulse_at_each_start_of_frame() {
    let mut b = Bench::ready();
    // PA8 on AF10.
    b.modify(GPIOA + 0x24, 0xF, 0xA).modify(GPIOA, 0b01 << 16, 0);
    let (mut rises, mut high) = (Vec::new(), 0);
    let mut was_high = false;
    for _ in 0..30_000 {
        b.pass(Time::from_ns(125));
        let is_high = b.level("PA8") == Level::High;
        if is_high && !was_high {
            rises.push(b.mcu.now());
        }
        high += usize::from(is_high);
        was_high = is_high;
    }
    assert!((3..=4).contains(&rises.len()), "{rises:?}");
    // Of 500 ns by the model.
    assert!(high <= 5 * rises.len(), "{high}");
    let span = rises[1] - rises[0];
    assert!(span > Time::from_us(999) && span < Time::from_us(1001), "{span:?}");
}
