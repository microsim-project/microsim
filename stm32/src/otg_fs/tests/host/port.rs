//! The mode, the port and its frames.

use microsim_core::units::Frequency;

use super::*;

const MS: fn(u64) -> Time = Time::from_ms;

/// Section 72.15.55, for the registers of host mode. OTG_HPTXSTS has the depth
/// that OTG_HPTXFSIZ resets to.
#[test]
fn registers_of_host_mode_have_their_reset_values() {
    let mut b = Bench::new();
    b.set(reg::GUSBCFG, FHMOD).pass(MS(26));
    let is_hosts =
        |offset| matches!(offset, reg::HNPTXSTS | reg::HPTXFSIZ | reg::HCFG..reg::HOST_END);
    let hosts: Vec<_> = REGISTERS.iter().filter(|register| is_hosts(register.offset)).collect();
    assert_eq!(hosts.len(), 9 + 4 * CHANNELS);
    for register in hosts {
        let value = b.read(register.offset);
        assert_eq!(value, register.reset.unwrap_or(value), "{}", register.name);
    }
    assert_eq!(b.read(reg::HPTXSTS), 0x0008_0200);
    // "Reset value: 0x0400 0021" of section 72.15.6 in host mode, as MMIS and
    // CIDSCHG have not been cleared.
    assert_eq!(b.read(reg::GINTSTS), 0x0400_0021 | CIDSCHG);
}

/// Section 72.15.4: "After setting the force bit, the application must wait at
/// least 25 ms before the change takes effect." CMOD and CURMOD have the mode.
#[test]
fn a_forced_mode_takes_25_ms() {
    let mut b = Bench::new();
    let mode = |b: &mut Bench| (b.read(reg::GINTSTS) & CMOD, b.read(reg::GOTGCTL) >> 21 & 1);
    b.set(reg::GUSBCFG, FHMOD).pass(Time::from_us(24_900));
    assert_eq!(mode(&mut b), (0, 0));
    b.pass(Time::from_us(200));
    assert_eq!(mode(&mut b), (1, 1));
    b.set(reg::GUSBCFG, FDMOD).pass(Time::from_us(24_900));
    assert_eq!(mode(&mut b), (1, 1));
    b.pass(Time::from_us(200));
    assert_eq!(mode(&mut b), (0, 0));
}

/// Section 72.15.6 of MMIS, as in device mode.
#[test]
fn an_access_to_a_register_of_device_mode_sets_mmis_in_host_mode() {
    for offset in [reg::DCFG, reg::DCTL, reg::DAINTMSK, ins(1, 0), outs(0, reg::TSIZ)] {
        let mut b = HostBench::new(Speed::Full);
        b.set(offset, 3);
        assert_eq!(b.read(reg::GINTSTS) & MMIS, MMIS, "{offset:#x}");
        b.set(reg::GINTSTS, MMIS);
        assert_eq!((b.read(offset), b.read(reg::GINTSTS) & MMIS), (0, MMIS), "{offset:#x}");
    }
}

/// Section 72.7: "the integrated pulldown resistors are automatically set on
/// the DP/DM lines".
#[test]
fn a_host_pulls_both_lines_down() {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench::open(mcu);
    let pads = ["PA12", "PA11"].map(|name| b.mcu.pad(name).unwrap());
    let volts = |b: &Bench| pads.map(|pad| b.mcu.sim.voltage(pad, b.mcu.rails.gnd));
    b.set(reg::GUSBCFG, FHMOD).pass(MS(26));
    assert_eq!(volts(&b), [None, None]);
    b.set(reg::GCCFG, PWRDWN).pass(Time::from_us(1));
    assert!(volts(&b).iter().all(|volts| volts.is_some_and(|volts| volts < 0.1)));
}

/// Section 72.7.2: a connection sets PCDET, by which HPRTINT is set, and
/// PENCHNG says "that the speed of the enumerated peripheral can be read" from
/// PSPD once the reset is over. Each flag "must be cleared by writing a 1"
/// (72.15.27), and a 1 to PENA disables the port.
#[test]
fn a_device_connects_and_a_reset_enables_the_port() {
    for (speed, pspd) in [(Speed::Full, 0b01), (Speed::Low, 0b10)] {
        let line = if speed == Speed::Full { 0b01 } else { 0b10 } << 10;
        let mut b = HostBench::new(speed);
        assert_eq!(b.read(reg::HPRT), PPWR);
        b.plug();
        assert_eq!(b.read(reg::HPRT), PPWR | PCDET | PCSTS | line);
        assert_eq!(b.read(reg::GINTSTS) & HPRTINT, HPRTINT);
        b.set(reg::HPRT, PPWR | PCDET);
        assert_eq!(b.read(reg::GINTSTS) & HPRTINT, 0);
        b.set(reg::HPRT, PPWR | PRST).pass(MS(11));
        assert_eq!(b.read(reg::HPRT), PPWR | PRST | PCSTS);
        b.set(reg::HPRT, PPWR).pass(Time::from_us(5));
        let enabled = PPWR | PCSTS | line | pspd << 17 | PENA;
        assert_eq!(b.read(reg::HPRT), enabled | PENCHNG);
        assert_eq!(b.log().resets, 1);
        b.set(reg::HPRT, PPWR | PENCHNG);
        assert_eq!(b.read(reg::HPRT), enabled);
        b.set(reg::HPRT, PPWR | PENA);
        assert_eq!(b.read(reg::HPRT), PPWR | PCSTS | line | PENCHNG);
        assert!(b.mcu.sim.findings().is_empty());
    }
}

/// Without PPWR there is no VBUS for a device, and nothing connects.
#[test]
fn a_port_without_power_has_no_device() {
    let mut b = HostBench::new(Speed::Full);
    b.set(reg::HPRT, 0).plug();
    assert_eq!(b.read(reg::HPRT) & (PCDET | PCSTS), 0);
    b.set(reg::HPRT, PPWR).pass(Time::from_us(10));
    assert_eq!(b.read(reg::HPRT) & (PCDET | PCSTS), PCDET | PCSTS);
}

/// Section 72.7.2: "The peripheral disconnection event triggers the disconnect
/// detected interrupt". The port is disabled then.
#[test]
fn a_disconnection_sets_discint() {
    let mut b = HostBench::ready(Speed::Full);
    // The device takes its disconnection for a short reset.
    b.mcu.sim.allow(FindingKind::Protocol);
    b.set(reg::GINTSTS, u32::MAX).unplug();
    assert_eq!(b.read(reg::GINTSTS) & (DISCINT | HPRTINT), DISCINT | HPRTINT);
    assert_eq!(b.read(reg::HPRT), PPWR | PENCHNG);
    b.set(reg::HPRT, PPWR | PENCHNG).plug();
    assert_eq!(b.read(reg::HPRT) & (PCDET | PCSTS), PCDET | PCSTS);
}

/// A device that goes during a reset is gone at its end.
#[test]
fn a_device_that_leaves_in_a_reset_is_found_gone_after_it() {
    let mut b = HostBench::new(Speed::Full);
    b.plug();
    b.set(reg::GINTSTS, u32::MAX).set(reg::HPRT, PPWR | PRST | PCDET).pass(MS(5));
    b.unplug();
    assert_eq!(b.read(reg::GINTSTS) & DISCINT, 0);
    b.set(reg::HPRT, PPWR).pass(Time::from_us(5));
    assert_eq!(b.read(reg::GINTSTS) & DISCINT, DISCINT);
    assert_eq!(b.read(reg::HPRT), PPWR);
}

/// Section 72.15.23 of FRNUM: it "increments when a new SOF is transmitted on
/// the USB, and is cleared to 0 when it reaches 0x3FFF", and FTREM is the
/// "amount of time remaining in the current frame in terms of PHY clocks".
#[test]
fn a_frame_starts_every_ms_with_the_next_number() {
    let mut b = HostBench::ready(Speed::Full);
    b.set(reg::GINTSTS, u32::MAX).pass(MS(4));
    assert_eq!(b.read(reg::GINTSTS) & SOF, SOF);
    let frames = b.frames(Time::ZERO);
    assert!(frames.len() >= 3, "{frames:?}");
    for (n, pair) in frames.windows(2).enumerate() {
        assert_eq!(usize::from(pair[0].1), n);
        let span = pair[1].0 - pair[0].0;
        assert!((Time::from_ns(999_900)..=Time::from_ns(1_000_100)).contains(&span), "{span:?}");
    }
    let number = b.read(reg::HFNUM);
    assert_eq!(number & 0xFFFF, u32::from(frames.last().unwrap().1));
    b.pass(Time::from_us(10));
    let passed = (number >> 16) - (b.read(reg::HFNUM) >> 16);
    assert!((479..=481).contains(&passed), "{passed}");
}

/// Section 72.15.5: with FCRST "the subsequent SOF sent out by the core has a
/// frame number of 0".
#[test]
fn fcrst_starts_the_numbers_of_frames_again() {
    let mut b = HostBench::ready(Speed::Full);
    b.pass(MS(4)).set(reg::GRSTCTL, FCRST).pass(MS(1));
    assert_eq!(b.read(reg::GRSTCTL), AHBIDL);
    assert_eq!(b.read(reg::HFNUM) & 0xFFFF, 0);
}

/// Section 72.10: "the SOF period correction is applied in the next frame", and
/// for that "it is required to set RLDCTRL=1".
#[test]
fn a_new_hfir_acts_from_the_next_frame_on() {
    let mut b = HostBench::ready(Speed::Full);
    while b.frames(Time::ZERO).len() < 2 {
        b.pass(Time::from_us(10));
    }
    assert!(b.refused(reg::HFIR, 47_952).contains("RLDCTRL"));
    b.set(reg::HFIR, RLDCTRL | 47_952).pass(MS(4));
    let frames = b.frames(Time::ZERO);
    let spans: Vec<_> = frames.windows(2).map(|pair| pair[1].0 - pair[0].0).collect();
    let is = |span: Time, us| {
        span + Time::from_ns(50) > Time::from_us(us) && span < Time::from_us(us) + Time::from_ns(50)
    };
    assert!(is(spans[1], 1000) && is(spans[2], 999), "{spans:?}");
    assert!(b.refused(reg::HFIR, RLDCTRL).contains("without length"));
}

/// Section 72.15.27 of PSUSP: "The core stops sending SOFs when this is set",
/// and of PRES, which "the application sets [...] to drive resume signaling on
/// the port", until it is cleared.
#[test]
fn the_host_suspends_and_resumes_the_bus() {
    let mut b = HostBench::ready(Speed::Full);
    b.pass(MS(3)).set(reg::HPRT, PPWR | PSUSP).pass(Time::from_us(10));
    let now = b.mcu.now();
    b.pass(MS(8));
    assert!(b.frames(now).is_empty());
    assert_eq!(b.read(reg::HPRT) & PSUSP, PSUSP);
    b.set(reg::HPRT, PPWR | PRES).pass(MS(21));
    assert_eq!(b.read(reg::HPRT) & (PSUSP | PRES | PENA), PRES | PENA);
    b.set(reg::HPRT, PPWR).pass(MS(4));
    assert_eq!(b.read(reg::HPRT) & (PSUSP | PRES | PENA), PENA);
    assert_eq!(b.log().resumes, 1);
    assert!(b.frames(now).len() >= 3);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// Section 72.7.2: on a remote wakeup WKUPINT "is generated", PRES "self-sets,
/// and resume signaling is automatically driven over the USB", which needs no
/// clock to be seen (section 72.9).
#[test]
fn a_remote_wakeup_sets_pres() {
    for speed in [Speed::Full, Speed::Low] {
        let mut b = HostBench::ready(speed);
        b.pass(MS(3)).set(reg::HPRT, PPWR | PSUSP).pass(MS(8));
        b.set(reg::PCGCCTL, STPPCLK).set(reg::GINTSTS, u32::MAX);
        assert!(b.log().replies.is_empty());
        let drivers = b.wake_drive();
        b.pass(Time::from_us(5));
        assert_eq!(b.read(reg::GINTSTS) & WKUPINT, WKUPINT);
        assert_eq!(b.read(reg::HPRT) & (PRES | PSUSP), PRES);
        b.set(reg::PCGCCTL, 0).pass(MS(2));
        b.wake_release(drivers);
        b.pass(MS(20));
        // The host still drives it.
        let levels = b.read(reg::HPRT) >> 10 & 0b11;
        assert_eq!(levels, if speed == Speed::Full { 0b10 } else { 0b01 });
        b.set(reg::HPRT, PPWR).pass(MS(3));
        assert_eq!(b.read(reg::HPRT) & (PRES | PSUSP | PENA), PENA);
    }
}

/// Section 72.15.54 has STPPCLK for a bus that is suspended.
#[test]
fn the_clock_of_a_host_stops_only_on_a_suspended_bus() {
    let mut b = HostBench::ready(Speed::Full);
    assert!(b.refused(reg::PCGCCTL, STPPCLK).contains("on a bus in use"));
    b.set(reg::HPRT, PPWR | PSUSP).pass(MS(4)).set(reg::PCGCCTL, STPPCLK);
    b.modify(RCC + rcc::CR, HSI48ON, 0).pass(MS(1));
    let mut b = HostBench::ready(Speed::Full);
    b.modify(RCC + rcc::CR, HSI48ON, 0);
    assert!(b.try_pass(MS(1)).unwrap_err().contains("USB_ker_ck"));
}

/// USB 2.0 section 7.1.11: the data rate of a host has to be "within ±0.05%",
/// which is less than what a device may have.
#[test]
fn a_host_needs_a_better_clock_than_a_device() {
    for (khz, sends) in [(47_970, false), (47_980, true), (48_020, true), (48_030, false)] {
        let hsi48 = Frequency::from_khz(khz);
        let mut b = HostBench::of(config().param("fHSI48", hsi48).unwrap(), SLEEP, Speed::Full);
        b.plug();
        b.set(reg::HPRT, PPWR | PRST);
        let result = b.try_pass(MS(1));
        assert_eq!(result.is_ok(), sends, "{khz} {result:?}");
        assert!(sends || result.unwrap_err().contains("0.05%"));
    }
}

/// Section 72.4.3: "the AHB frequency must be higher than 14.2 MHz".
#[test]
fn a_host_with_a_slow_hclk_is_a_fault() {
    let mut b = HostBench::ready(Speed::Full);
    // HPRE for a division by 2.
    b.modify(RCC + rcc::CFGR2, 0b1111, 0b1000);
    assert!(b.try_pass(MS(2)).unwrap_err().contains("HCLK below 14.2 MHz"));
}

/// Section 72.9: in Stop mode the OTG_FS "automatically reactivates both system
/// and USB clocks by asynchronous detection of remote wake-up (as an host)".
#[test]
fn a_host_on_a_suspended_bus_allows_stop_mode() {
    let stopping = || {
        let mut b = HostBench::of(config(), power::STOP, Speed::Full);
        b.mcu.write(power::FLAG, Size::Word, 0).unwrap();
        b.connect(Speed::Full);
        b
    };
    let mut b = stopping();
    let fault = power::stop(&mut b, 0).unwrap_err();
    assert!(fault.contains("STPPCLK of OTG_PCGCCTL clear"), "{fault}");
    let mut b = stopping();
    b.set(reg::GINTMSK, WKUPINT).set(reg::GAHBCFG, GINTMSK).pass(MS(3));
    b.set(reg::HPRT, PPWR | PSUSP).pass(MS(8));
    b.set(reg::PCGCCTL, STPPCLK).set(reg::GINTSTS, u32::MAX);
    power::stop(&mut b, 0).unwrap();
    assert_eq!(b.mcu.read(power::FLAG, Size::Word), Ok(1));
    let drivers = b.wake_drive();
    b.pass(Time::from_us(300));
    assert_eq!(b.mcu.read(power::FLAG, Size::Word), Ok(2));
    assert_eq!(b.read(reg::GINTSTS) & WKUPINT, WKUPINT);
    b.set(reg::PCGCCTL, 0).pass(MS(2)).wake_release(drivers);
    let mut b = stopping();
    b.set(reg::HPRT, PPWR | PSUSP).pass(MS(4)).set(reg::PCGCCTL, STPPCLK);
    let fault = power::stop(&mut b, 2).unwrap_err();
    assert!(fault.contains("Stop 2 or Stop 3"), "{fault}");
}

/// Section 72.15.27 of PSUSP: "The read value of this bit reflects the current
/// suspend status of the port." It says nothing of a port that is not enabled,
/// and TinyUSB sets the bit there.
#[test]
fn suspending_a_port_that_is_not_enabled_is_a_finding_without_effect() {
    let mut b = HostBench::new(Speed::Full);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.set(reg::HPRT, PPWR | PSUSP);
    assert_eq!(b.read(reg::HPRT) & PSUSP, 0);
    let found = |finding: &Finding| finding.by.contains("PSUSP of OTG_HPRT");
    assert!(b.mcu.sim.findings().iter().any(found));
}

#[test]
fn what_the_port_does_not_model_is_a_fault_by_name() {
    for (offset, value, why) in [
        (reg::HPRT, PPWR | 1 << 13, "PTCTL"),
        (reg::HPRT, PPWR | PRES, "not suspended"),
        (reg::HCFG, 1 << 8, "a reserved bit of OTG_HCFG"),
        (reg::HFIR, 1 << 17, "a reserved bit of OTG_HFIR"),
        (reg::HFIR, 0, "without length"),
        (reg::GRSTCTL, 2 << 6 | TXFFLSH, "has not"),
    ] {
        let refused = HostBench::new(Speed::Full).refused(offset, value);
        assert!(refused.contains(why), "{offset:#x} {value:#x}: {refused}");
    }
    for offset in [0x40C, 0x41C, 0x444, 0x518, 0x700] {
        let mut b = HostBench::new(Speed::Full);
        assert!(b.mcu.read(OTG + offset, Size::Word).is_err(), "{offset:#x}");
    }
}

/// Section 72.15.5: CSRST keeps FSLSPCS, and clears FHMOD, with which the mode
/// goes.
#[test]
fn a_soft_reset_ends_host_mode() {
    let mut b = HostBench::ready(Speed::Full);
    // The pull-downs go with the mode.
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.set(reg::GRSTCTL, CSRST).pass(Time::from_us(5));
    assert_eq!(b.read(reg::GINTSTS) & CMOD, 0);
    b.set(reg::GUSBCFG, FHMOD).pass(MS(26));
    assert_eq!(b.read(reg::HCFG), MHZ_48);
    assert_eq!(b.read(reg::HPRT) & (PPWR | PCSTS | PENA), 0);
}
