//! The OTG_HS as a host at full and at low speed, and with a device that is
//! capable of more: RM0456 rev 7 chapter 73.

use super::super::hs::{TURNAROUND, bring_up, chip};
use super::*;
use crate::otg::hs::REGISTERS;

const MS: fn(u64) -> Time = Time::from_ms;
const US: fn(u64) -> Time = Time::from_us;

/// An STM32U595 whose OTG_HS is a host by FHMOD, with `bits` of OTG_GUSBCFG and
/// a device of `speed` that is not connected.
pub fn new(speed: Speed, bits: u32) -> HostBench {
    let mut b = bring_up(chip(SLEEP));
    let pins = Pins { dp: b.mcu.pad("PA12").unwrap(), dm: b.mcu.pad("PA11").unwrap() };
    let rails = b.mcu.rails;
    let device = Device::add(&mut b.mcu.sim, rails, pins, speed);
    b.set(reg::GUSBCFG, FHMOD | TURNAROUND | bits).pass(MS(26));
    b.set(reg::GINTSTS, u32::MAX).set(reg::GCCFG, FORCEHOSTPD);
    b.set(reg::GRXFSIZ, 128).set(reg::DIEPTXF0, NON_PERIODIC).set(reg::HPTXFSIZ, PERIODIC);
    b.set(reg::HPRT, PPWR).pass(US(10));
    HostBench { b, device }
}

/// The same with the device reset, and OTG_HCFG and OTG_HFIR at `clock` and
/// `clocks`.
pub fn ready(speed: Speed, bits: u32, (clock, clocks): (u32, u32)) -> HostBench {
    let mut b = new(speed, bits);
    b.plug();
    b.port_reset();
    b.set(reg::HCFG, clock).set(reg::HFIR, clocks);
    b.set(reg::HPRT, PPWR | PCDET | PENCHNG);
    b
}

/// What ST's HAL has at full speed.
pub const FULL: (u32, u32) = (MHZ_60, 60_000);

/// Section 73.14.63, for the registers of host mode.
#[test]
fn registers_of_host_mode_have_their_reset_values() {
    let mut b = bring_up(chip(SLEEP));
    b.set(reg::GUSBCFG, FHMOD).pass(MS(26));
    let is_hosts =
        |offset| matches!(offset, reg::HNPTXSTS | reg::HPTXFSIZ | reg::HCFG..reg::HOST_END);
    let hosts: Vec<_> = REGISTERS.iter().filter(|register| is_hosts(register.offset)).collect();
    assert_eq!(hosts.len(), 9 + 6 * 16);
    for register in hosts {
        let value = b.read(register.offset);
        assert_eq!(value, register.reset.unwrap_or(value), "{}", register.name);
    }
    // The depths of the FIFOs, and "up to 8 entries" of the queues, section
    // 73.7.4.
    assert_eq!((b.read(reg::HNPTXSTS), b.read(reg::HPTXSTS)), (0x0008_0200, 0x0008_0400));
}

/// Section 73.14.18 of FORCEHOSTPD: "If the ID pin functions are enabled, the
/// host mode pull-downs on DP and DM activate automatically. However, whenever
/// that is not the case, yet host mode is required, this bit must be used".
#[test]
fn the_pull_downs_are_by_forcehostpd_or_by_id() {
    let volts = |b: &Bench| {
        let gnd = b.mcu.rails.gnd;
        ["PA12", "PA11"].map(|pad| b.mcu.sim.voltage(b.mcu.pad(pad).unwrap(), gnd))
    };
    let is_low = |volts: [Option<f64>; 2]| volts.iter().all(|volts| volts.is_some_and(|v| v < 0.1));
    let mut b = bring_up(chip(SLEEP));
    b.set(reg::GUSBCFG, FHMOD).pass(MS(26));
    assert_eq!(volts(&b), [None, None]);
    b.set(reg::GCCFG, FORCEHOSTPD).pass(US(1));
    assert!(is_low(volts(&b)));
    let mut b = bring_up(chip(SLEEP));
    b.modify(GPIOA, 0b11 << 20, 0b10 << 20).modify(GPIOA + 0x24, 0xF << 8, 10 << 8);
    let pad = b.mcu.pad("PA10").unwrap();
    let mut part = b.mcu.sim.component_build("a cable", None).on(b.mcu.rails);
    let driver = part.driver_add(pad, Electrical::PLACEHOLDER);
    part.drive(driver, Drive::Low);
    b.pass(US(1));
    assert_eq!(b.read(reg::GINTSTS) & CMOD, CMOD);
    assert!(is_low(volts(&b)));
}

/// Without them the line that the device does not pull up floats, which the
/// device reads too.
#[test]
fn a_device_on_a_port_without_pull_downs_is_a_fault() {
    let mut b = new(Speed::Full, 0);
    b.b.mcu.sim.allow(FindingKind::FloatingInput);
    b.set(reg::GCCFG, 0);
    let pull_up = b.device.pull_up;
    b.b.mcu.sim.drive(pull_up, Drive::PullUp);
    let fault = b.try_pass(US(10)).unwrap_err();
    assert!(fault.contains("FORCEHOSTPD"), "{fault}");
}

/// Sections 73.14.4 and 73.14.25: a frame is 1 ms of the clock of the PHY, of
/// 48 MHz with PHYLPC and of 60 MHz without, and FTREM counts that. At low
/// speed FSLSPCS is 10 for 6 MHz (section 73.14.24).
#[test]
fn a_frame_is_a_millisecond_of_the_phys_clock() {
    for (speed, bits, clock, clocks) in [
        (Speed::Full, 0, MHZ_60, 60_000),
        (Speed::Full, PHYLPC, MHZ_48, 48_000),
        (Speed::Low, 0, MHZ_6, 6_000),
    ] {
        let mut b = ready(speed, bits, (clock, clocks));
        b.pass(MS(5));
        let number = b.read(reg::HFNUM);
        b.pass(US(10));
        let passed = (number >> 16) - (b.read(reg::HFNUM) >> 16);
        assert!(passed.abs_diff(clocks / 100) <= 1, "{passed}");
        let start = b.read(reg::HFNUM) & 0xFFFF;
        b.pass(MS(10));
        assert_eq!((b.read(reg::HFNUM) & 0xFFFF) - start, 10);
        if speed == Speed::Full {
            let frames = b.frames(Time::ZERO);
            let span = frames[3].0 - frames[2].0;
            assert!((Time::from_ns(999_900)..=Time::from_ns(1_000_100)).contains(&span));
        }
    }
}

/// Section 73.14.24 has FSLSPCS at 01 for a PHY at 48 MHz, which PHYLPC
/// selects. It has 00 as reserved at full speed, where ST's HAL and Linux have
/// it so with the PHY at 60 MHz.
#[test]
fn fslspcs_has_to_go_with_phylpc() {
    for (bits, clock, is_good) in [
        (0, MHZ_60, true),
        (0, MHZ_48, false),
        (PHYLPC, MHZ_48, true),
        (PHYLPC, MHZ_60, false),
        (0, MHZ_6, false),
    ] {
        let mut b = ready(Speed::Full, bits, (clock, 48_000));
        b.set(channel(0, HCTSIZ), DATA0 << 29 | size(1, 0));
        let result = b.write(channel(0, 0), to(0, CONTROL, 64) | CHENA);
        assert_eq!(result.is_ok(), is_good, "{bits:#x} {clock:#b}");
    }
}

/// Section 73.2: sixteen channels, here the last. OTG_HAINT has a bit for each.
#[test]
fn the_last_channel_transfers_data() {
    let mut b = ready(Speed::Full, 0, FULL);
    let data: Vec<u8> = (0..64).collect();
    b.set(channel(15, HCINTMSK), XFRC).set(reg::HAINTMSK, 1 << 15);
    b.replies([Reply::Ack]).start(15, to(3, BULK, 64), DATA0, 1, 64);
    b.push(15, &data).pass(US(100));
    assert_eq!(b.seen()[0].data, Some((DataPid::Data0, data)));
    assert_eq!(b.interrupts(15), ACK | XFRC);
    assert_eq!(b.read(reg::HAINT), 1 << 15);
    assert!(b.mcu.sim.findings().is_empty());
}

/// Sections 73.14.32 to 73.14.36.
#[test]
fn the_registers_of_a_channel_keep_the_fields_of_the_otg_hs() {
    let mut b = new(Speed::Full, 0);
    for (register, value) in [(HCSPLT, 0x1_C123), (HCINTMSK, 0x7FF), (HCDMA, 0x2000_0000)] {
        b.set(channel(15, register), value);
        assert_eq!(b.read(channel(15, register)), value, "{register:#x}");
    }
    for (register, value, why) in
        [(HCSPLT, 1 << 31, "split"), (HCSPLT, 1 << 17, "a reserved bit of OTG_HCSPLTx")]
    {
        let refused = b.refused(channel(2, register), value);
        assert!(refused.contains(why), "{refused}");
    }
}

/// A control transfer's setup stage and a bulk IN, at full speed.
#[test]
fn a_host_sends_a_setup_and_reads() {
    let mut b = ready(Speed::Full, 0, FULL);
    b.replies([Reply::Ack]).start(0, to(0, CONTROL, 64), SETUP, 1, 8);
    b.push(0, &[0x80, 6, 0, 1, 0, 0, 18, 0]).pass(US(100));
    assert_eq!(b.interrupts(0), ACK | XFRC);
    b.replies([Reply::Data(DataPid::Data0, vec![1, 2, 3])]);
    b.start(1, to(2, BULK, 64) | EPDIR, DATA0, 1, 64).pass(US(100));
    assert_eq!(b.pop().1, [1, 2, 3]);
}
