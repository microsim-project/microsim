//! The port, its frames and its suspend.

use microsim_core::units::Frequency;

use super::super::power::{FLAG, STOP, stop};
use super::*;

const MS: fn(u64) -> Time = Time::from_ms;
const US: fn(u64) -> Time = Time::from_us;

/// Section 71.6.6 of DPPU_DPD in host mode: it enables "the embedded pull-down
/// on DP and DM lines". They are the board's without it.
#[test]
fn a_host_pulls_both_lines_down() {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench::open(mcu);
    let pads = ["PA12", "PA11"].map(|name| b.mcu.pad(name).unwrap());
    let volts = |b: &Bench| pads.map(|pad| b.mcu.sim.voltage(pad, b.mcu.rails.gnd));
    b.set(reg::CNTR, HOST | PDWN).set(reg::CNTR, HOST).pass(US(5));
    assert_eq!(volts(&b), [None, None]);
    b.set(reg::BCDR, DPPU_DPD).pass(US(1));
    assert!(volts(&b).iter().all(|volts| volts.is_some_and(|volts| volts < 0.1)));
    b.set(reg::CNTR, HOST | PDWN).pass(US(1));
    assert_eq!(volts(&b), [None, None]);
}

/// Section 71.6.2: LS_DCON is set "after LS J-state is sampled for 22
/// consecutive cycles of the USB clock (48 MHz) from the unconnected state",
/// with DCON_STAT, and RST_DCON "when device connection or device disconnection
/// is detected". The first two are read-only.
#[test]
fn a_device_connects_after_22_cycles_of_j() {
    for (speed, status) in [(Speed::Full, DCON_STAT), (Speed::Low, DCON_STAT | LS_DCON)] {
        let mut b = HostBench::new(speed);
        assert_eq!(b.read(reg::ISTR), 0);
        let pull_up = b.device.pull_up;
        b.mcu.sim.drive(pull_up, Drive::PullUp);
        b.pass(Time::from_ns(400));
        assert_eq!(b.read(reg::ISTR), 0);
        b.pass(Time::from_ns(150));
        assert_eq!(b.read(reg::ISTR), status | RST_DCON);
        assert!(!b.requests());
        b.set(reg::CNTR, RUNS | RST_DCON).pass(US(1));
        assert!(b.requests());
        b.set(reg::ISTR, 0);
        assert_eq!(b.read(reg::ISTR), status);
    }
}

/// Section 71.6.2: "device disconnection is signaled after SE0 state is seen
/// for 22 bit times consecutively from connected state".
///
/// DDISC is "set when a device connection is detected" by its text there, but
/// "Device disconnection interrupt" by DDISCM in section 71.6.1. The model goes
/// by the latter and the name.
#[test]
fn a_device_disconnects_after_22_bit_times_of_se0() {
    for (speed, before, after) in [(Speed::Full, 1_700, 250), (Speed::Low, 14_400, 400)] {
        let mut b = HostBench::ready(speed);
        // The device takes its disconnection for a short reset.
        b.mcu.sim.allow(FindingKind::Protocol);
        assert_eq!(b.read(reg::ISTR) & (RST_DCON | DDISC | DCON_STAT), DCON_STAT);
        let pull_up = b.device.pull_up;
        b.mcu.sim.drive(pull_up, Drive::HighZ);
        b.pass(Time::from_ns(before));
        assert_eq!(b.read(reg::ISTR) & (RST_DCON | DDISC | DCON_STAT), DCON_STAT);
        b.pass(Time::from_ns(after));
        assert_eq!(b.read(reg::ISTR) & (RST_DCON | DDISC | DCON_STAT), RST_DCON | DDISC);
        b.set(reg::ISTR, 0).pass(MS(2));
        assert_eq!(b.read(reg::ISTR), 0);
        b.plug();
        assert_eq!(b.read(reg::ISTR) & (RST_DCON | DDISC | DCON_STAT), RST_DCON | DCON_STAT);
    }
}

/// Section 71.6.1 of USBRST in host mode: it drives "USB reset state on the
/// bus", and "USB reset terminates as soon as this bit is cleared by software".
/// It is no disconnection, and RST_DCON does not tell of it.
#[test]
fn usbrst_resets_the_bus() {
    for speed in [Speed::Full, Speed::Low] {
        let mut b = HostBench::new(speed);
        b.plug();
        b.set(reg::ISTR, 0).set(reg::CNTR, RUNS | USBRST).pass(MS(11));
        assert_eq!((b.level("PA12"), b.level("PA11")), (Level::Low, Level::Low));
        b.set(reg::CNTR, RUNS).pass(US(1));
        assert_ne!(b.level("PA12"), b.level("PA11"));
        b.pass(US(20));
        assert_eq!(b.read(reg::ISTR) & (RST_DCON | DCON_STAT), DCON_STAT);
        assert_eq!(b.log().resets, 1);
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// The same with nothing connected, as USBRST is set after reset.
#[test]
fn usbrst_drives_the_lines_without_a_device() {
    let mut b = HostBench::new(Speed::Full);
    b.set(reg::CNTR, RUNS | USBRST).pass(US(5));
    b.plug();
    assert_eq!(b.level("PA12"), Level::Low);
    assert_eq!(b.read(reg::ISTR), 0);
    b.set(reg::CNTR, RUNS).pass(US(1));
    assert_eq!(b.read(reg::ISTR), DCON_STAT | RST_DCON);
}

/// A device that goes during a reset is gone at its end.
#[test]
fn a_device_that_leaves_in_a_reset_is_found_gone_after_it() {
    let mut b = HostBench::new(Speed::Full);
    b.plug();
    b.set(reg::CNTR, RUNS | USBRST).pass(MS(5)).set(reg::ISTR, 0);
    b.unplug();
    assert_eq!(b.read(reg::ISTR), DCON_STAT);
    b.set(reg::CNTR, RUNS).pass(US(5));
    assert_eq!(b.read(reg::ISTR), RST_DCON | DDISC);
}

/// Section 71.6.7: the channels "are also reset when an USB reset is [...]
/// forced through bit USBRST", "except the VTRX and VTTX bits".
#[test]
fn usbrst_resets_the_channels() {
    let mut b = HostBench::ready(Speed::Full);
    b.load(1, 0, &[1]).chep_set(1, BULK | ADDRESS | tx(VALID) | 1).pass(US(50));
    assert_eq!(b.chep(1) & VTTX, VTTX);
    b.chep_set(1, BULK | ADDRESS | VTTX | DTOGRX | 1);
    b.set(reg::CNTR, RUNS | USBRST);
    assert_eq!(b.chep(1), VTTX);
    assert!(b.refused(reg::CHEP0R, 0).contains("USBRST set"));
}

/// Section 71.6.3: FN "is incremented for every frame sent by the host", each
/// millisecond, and "is updated on the generation of an SOF interrupt". A
/// low-speed device gets keep-alive strobes instead (USB 2.0 section 7.1.7.6).
#[test]
fn a_frame_starts_every_ms_with_the_next_number() {
    let mut b = HostBench::ready(Speed::Full);
    b.pass(MS(4));
    assert_eq!(b.read(reg::ISTR) & SOF, SOF);
    let frames = b.log().frames.clone();
    assert_eq!(frames.len(), 4);
    for pair in frames.windows(2) {
        assert_eq!(pair[1].1, pair[0].1 + 1);
        let span = pair[1].0 - pair[0].0;
        assert!((Time::from_ns(999_900)..=Time::from_ns(1_000_100)).contains(&span), "{span:?}");
    }
    // D+ is high, and the bits that only a device has are 0.
    assert_eq!(b.read(reg::FNR), RXDP | u32::from(frames[3].1));

    let mut b = HostBench::ready(Speed::Low);
    b.pass(MS(4));
    assert_eq!(b.read(reg::ISTR) & SOF, SOF);
    assert_eq!(b.read(reg::FNR), RXDM | 4);
    assert_eq!(b.log().frames, []);
    assert_eq!(b.mcu.sim.findings(), []);
}

/// Table 733: USB_SOF is the "start of frame indicator", and USB_NOE low while
/// the host drives the lines.
#[test]
fn usb_sof_and_usb_noe_follow_the_frames() {
    let mut b = HostBench::ready(Speed::Full);
    // PA8 is USB_SOF on AF10.
    b.modify(GPIOA + 0x24, 0xF, 0xA).modify(GPIOA, 0b11 << 16, 0b10 << 16);
    assert_eq!(b.level("PA8"), Level::Low);
    while b.read(reg::ISTR) & SOF == 0 {
        b.pass(Time::from_ns(100));
    }
    assert_eq!(b.level("PA8"), Level::High);
    b.pass(US(1));
    assert_eq!(b.level("PA8"), Level::Low);
}

/// Section 71.6.1 of SUSPEN in host mode: "it stops immediately SOF generation
/// and any other host activity", and SUSPRDY follows. L2RES drives the resume,
/// and its end restarts the "SOF generation". The host's own signalling clears
/// SUSPEN with WKUP, as ST's HAL leaves that to the hardware.
#[test]
fn the_host_suspends_and_resumes_the_bus() {
    let mut b = HostBench::ready(Speed::Full);
    b.pass(MS(2)).set(reg::CNTR, RUNS | SUSPEN);
    assert_eq!(b.read(reg::CNTR), RUNS | SUSPEN);
    b.pass(US(1));
    assert_eq!(b.read(reg::CNTR), RUNS | SUSPEN | SUSPRDY);
    let frames = b.log().frames.len();
    b.set(reg::ISTR, 0).pass(MS(10));
    assert_eq!(b.log().frames.len(), frames);
    assert_eq!(b.read(reg::ISTR), DCON_STAT);
    b.set(reg::CNTR, RUNS | SUSPEN | L2RES).pass(US(5));
    assert_eq!((b.level("PA12"), b.level("PA11")), (Level::Low, Level::High));
    assert_eq!(b.read(reg::CNTR), RUNS | L2RES);
    assert_eq!(b.read(reg::ISTR), DCON_STAT | WKUP);
    b.pass(MS(21)).set(reg::CNTR, RUNS).pass(MS(3));
    assert_eq!(b.log().resumes, 1);
    assert!(b.log().frames.len() > frames);
    assert_eq!(b.mcu.sim.findings(), []);
}

/// Section 71.6.1: "If any USB transaction is on-going at the time SUSPEN is
/// set, suspend is entered at the end of the current transaction."
#[test]
fn a_suspend_waits_for_the_end_of_a_transaction() {
    let mut b = HostBench::ready(Speed::Full);
    b.load(1, 0, &[1; 64]).chep_set(1, BULK | ADDRESS | tx(VALID) | 1);
    b.replies([Reply::Ack]).pass(US(10)).set(reg::CNTR, RUNS | SUSPEN).pass(US(10));
    assert_eq!(b.read(reg::CNTR), RUNS | SUSPEN);
    b.pass(US(50));
    assert_eq!(b.read(reg::CNTR), RUNS | SUSPEN | SUSPRDY);
    assert_eq!(b.chep(1) & (VTTX | ERR_TX | STATTX), VTTX);
}

/// Table 740: K on a suspended bus is a remote wakeup. WKUP is set and SUSPEN
/// cleared (section 71.6.2), for which the host needs no clock. Firmware then
/// sets L2RES "following the WAKEUP interrupt", and until that there are no
/// frames.
#[test]
fn a_remote_wakeup_sets_wkup() {
    for speed in [Speed::Full, Speed::Low] {
        let mut b = HostBench::ready(speed);
        b.pass(MS(2)).set(reg::CNTR, RUNS | WKUP | SUSPEN).pass(MS(6)).set(reg::ISTR, 0);
        b.modify(RCC + rcc::CR, HSI48ON, 0).pass(MS(1));
        let drivers = b.wake_drive();
        b.pass(US(1));
        assert_eq!(b.read(reg::CNTR), RUNS | WKUP);
        assert_eq!(b.read(reg::ISTR) & (WKUP | SOF), WKUP);
        assert!(b.requests());
        b.modify(RCC + rcc::CR, 0, HSI48ON).pass(US(100));
        b.set(reg::ISTR, 0).set(reg::CNTR, RUNS | L2RES).pass(MS(2));
        b.wake_release(drivers);
        b.pass(MS(20));
        assert_eq!(b.read(reg::ISTR) & SOF, 0);
        b.set(reg::CNTR, RUNS).pass(MS(3));
        assert_eq!(b.read(reg::ISTR) & SOF, SOF);
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// A device that goes wakes the host from a suspend, which then finds it gone.
#[test]
fn a_disconnection_ends_a_suspend() {
    let mut b = HostBench::ready(Speed::Full);
    b.mcu.sim.allow(FindingKind::Protocol);
    b.set(reg::CNTR, RUNS | SUSPEN).pass(MS(5)).set(reg::ISTR, 0);
    b.unplug();
    assert_eq!(b.read(reg::ISTR), WKUP | RST_DCON | DDISC);
    assert_eq!(b.read(reg::CNTR), RUNS);
    // And a device that comes wakes one without a device.
    b.set(reg::ISTR, 0).set(reg::CNTR, RUNS | SUSPEN).pass(US(5));
    assert_eq!(b.read(reg::CNTR), RUNS | SUSPEN | SUSPRDY);
    b.plug();
    assert_eq!(b.read(reg::ISTR), WKUP | RST_DCON | DCON_STAT);
}

/// Section 71.6.1: "Software must poll this bit to confirm it to be set before
/// any STOP mode entry", of SUSPRDY.
#[test]
fn a_suspended_host_allows_stop_mode() {
    for suspends in [true, false] {
        let mut b = HostBench::of(config(), STOP, Speed::Full);
        b.mcu.write(FLAG, Size::Word, 0).unwrap();
        b.plug();
        b.port_reset();
        b.pass(MS(1)).set(reg::CNTR, RUNS | WKUP | if suspends { SUSPEN } else { 0 });
        b.pass(US(5)).set(reg::ISTR, 0);
        let stopped = stop(&mut b, 0);
        if !suspends {
            assert!(stopped.unwrap_err().contains("SUSPRDY of USB_CNTR clear"));
            continue;
        }
        stopped.unwrap();
        assert_eq!(b.mcu.read(FLAG, Size::Word).unwrap(), 1);
        b.wake_drive();
        b.pass(US(200));
        assert_eq!(b.mcu.read(FLAG, Size::Word).unwrap(), 2);
        assert_eq!(b.read(reg::ISTR) & WKUP, WKUP);
    }
}

/// USB 2.0 section 7.1.11: the data rate of a host has to be "within ±0.05%",
/// which is less than what a device may have.
#[test]
fn a_host_needs_a_better_clock_than_a_device() {
    for (khz, sends) in [(47_970, false), (47_980, true), (48_020, true), (48_030, false)] {
        let hsi48 = Frequency::from_khz(khz);
        let config = config().param("fHSI48", hsi48).unwrap();
        let mut b = HostBench::of(config, SLEEP, Speed::Full);
        b.plug();
        b.set(reg::CNTR, RUNS | USBRST);
        let result = b.try_pass(US(100));
        assert_eq!(result.is_ok(), sends, "{khz} {result:?}");
        assert!(sends || result.unwrap_err().contains("0.05%"));
    }
    // It needs one without signalling on the bus too.
    let mut b = HostBench::ready(Speed::Full);
    b.modify(RCC + rcc::CR, HSI48ON, 0);
    let fault = b.try_pass(MS(2)).unwrap_err();
    assert!(fault.contains("USB_ker_ck"), "{fault}");
}

#[test]
fn what_the_port_cannot_do_is_a_fault_by_name() {
    let mut b = HostBench::ready(Speed::Full);
    for (value, why) in [
        (0, "HOST of USB_CNTR changed"),
        (RUNS | L2RES, "not suspended"),
        (RUNS | L1RES, "link power management"),
    ] {
        let refused = b.refused(reg::CNTR, value);
        assert!(refused.contains(why), "{value:#x}: {refused}");
    }
    let mut b = HostBench::ready(Speed::Full);
    b.set(reg::CNTR, RUNS | SUSPEN).pass(US(5));
    assert!(b.refused(reg::CNTR, RUNS).contains("without L2RES"));
    let mut b = Bench::attached();
    assert!(b.refused(reg::CNTR, HOST).contains("HOST of USB_CNTR changed"));
    let mut b = HostBench::new(Speed::Full);
    b.plug();
    b.load(0, 0, &[1]).chep_set(0, BULK | tx(VALID));
    let fault = b.try_pass(US(5)).unwrap_err();
    assert!(fault.contains("has not been reset"), "{fault}");
}

/// A reset by RCC lets go of the lines.
#[test]
fn a_reset_by_rcc_ends_host_mode() {
    let mut b = HostBench::ready(Speed::Full);
    b.mcu.sim.allow(FindingKind::Protocol);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.modify(RCC + APB2RSTR, 0, USB_BIT).modify(RCC + APB2RSTR, USB_BIT, 0);
    assert_eq!((b.read(reg::CNTR), b.read(reg::ISTR)), (PDWN | USBRST, 0));
    let frames = b.log().frames.len();
    b.pass(MS(3));
    assert_eq!(b.log().frames.len(), frames);
}
