//! The clock, and how the USB adjusts the FRO: sections 4.5.40, 4.5.55, 11.5.4
//! and 40.4.7.

use microsim_core::units::Frequency;

use super::*;
use crate::pll::{CLKEN, PLL0, PLL1, bandwidth, configure};

const MAINCLKSELA: u32 = SYSCON + 0x280;
const FMCCR: u32 = SYSCON + 0x400;

/// The finding of a clock that is too far off for USB 2.0 section 7.1.11.
const OFF: &str = "USB TFDRATE, the full-speed data rate, by the clock of USB0";

/// A chip whose FRO runs at `hz`.
fn with_fro(hz: u64) -> Usb {
    let config = config().param("fFRO_HF", Frequency::from_hz(hz)).unwrap();
    let mut b = Bench::with(config);
    b.0.sim.allow(FindingKind::Protocol);
    Usb::on(b)
}

/// USB 2.0 section 7.1.11: 12 Mb/s within 0.25 %. The FRO is within 2 % (data
/// sheet table 29), so that it is not enough by itself.
#[test]
fn an_answer_by_a_clock_that_is_off_is_a_finding() {
    for (hz, is_off) in [(96_240_000, false), (96_250_000, true), (95_750_000, true)] {
        let mut b = with_fro(hz).attach();
        b.setup();
        // It is reported once.
        b.setup();
        let findings = b.b.findings();
        let expected = is_off.then_some((FindingKind::Protocol, OFF));
        assert_eq!(findings, Vec::from_iter(expected), "{hz}");
    }
}

/// Table 279: with USBCLKADJ "the USB block will provide FRO clock adjustments
/// to lock it to the host clock using the SOF packets", which DAC_TRIM shows,
/// in steps of "roughly" 0.1 %. Its other output is divided from the same
/// clock.
#[test]
fn usbclkadj_locks_the_fro_to_the_host() {
    for hz in [94_080_000, 95_000_000, 97_000_000, 97_920_000] {
        let mut b = with_fro(hz);
        b.write(FRO192M_CTRL, FRO | USBCLKADJ);
        assert_eq!(b.b.hz(), hz / 8);
        let mut b = b.attach();
        b.setup();
        assert_eq!(b.b.findings(), []);
        assert!(b.b.hz().abs_diff(12_000_000) <= 12_000, "{hz}");
        let trim = b.read(FRO192M_CTRL) >> 16 & 0xFF;
        let steps = (96_000_000 - hz as i64) * 1000 / hz as i64;
        assert!((i64::from(trim) - 0x80 - steps).abs() <= 1, "{hz}: {trim:#x}");

        // "Read the register to pick up the adjusted DAC_TRIM and then write
        // back with the USBADJ cleared. The FRO will continue to use the
        // adjusted value." Or the factory's "can be written back".
        let ctrl = b.read(FRO192M_CTRL);
        b.write(FRO192M_CTRL, ctrl & !USBCLKADJ);
        assert_eq!(b.read(FRO192M_CTRL), ctrl & !USBCLKADJ);
        assert!(b.b.hz().abs_diff(12_000_000) <= 12_000, "{hz}");
        b.write(FRO192M_CTRL, FRO);
        assert_eq!(b.b.hz(), hz / 8);
    }
}

/// Table 78: the main clock, PLL0, the 96 MHz FRO and PLL1, which USB0CLKDIV
/// divides (table 107).
#[test]
fn the_clock_has_four_sources() {
    // 12 MHz x 32 / (2 x 4).
    let pll_start = |b: &mut Usb, pll| {
        configure(&mut b.b, pll, 0, (1, 32, 4), CLKEN | bandwidth(19, 9));
        b.write(PDRUNCFGCLR0, pll.power);
        b.wait(Time::from_us(600));
    };
    let attaches = |start: &dyn Fn(&mut Usb)| {
        [0, 1, 3, 5].map(|source| {
            let mut b = Usb::ready();
            b.write(FRO192M_CTRL, FRO & !(1 << 30));
            b.write(USB0CLKDIV, 0);
            start(&mut b);
            b.write(USB0CLKSEL, source);
            b.wait(Time::from_us(1));
            b.b.0.write(DEVCMDSTAT, Size::Word, ON).is_ok()
        })
    };
    assert_eq!(attaches(&|_| {}), [false; 4]);
    assert_eq!(attaches(&|b| pll_start(b, PLL0)), [false, true, false, false]);
    assert_eq!(attaches(&|b| pll_start(b, PLL1)), [false, false, false, true]);
    let main = |b: &mut Usb| {
        b.write(FRO192M_CTRL, FRO);
        b.write(FMCCR, 11 << 12 | 0x1A);
        b.write(MAINCLKSELA, 3);
        b.write(USB0CLKDIV, 1);
    };
    assert_eq!(attaches(&main), [true, false, true, false]);
}

/// Table 279: "If USBCLKADJ = 1, this field is read-only".
#[test]
fn dac_trim_only_reads_with_usbclkadj() {
    let mut b = Bench::sleeping();
    b.write(AHBCLKCTRLSET2, ANALOG_CTRL);
    b.write(FRO192M_CTRL, FRO & 0xFF00_FFFF | USBCLKADJ);
    assert_eq!(b.read(FRO192M_CTRL), FRO | USBCLKADJ);
}

/// Section 40.4.7: "The minimum frequency of the CPU clock is 12 MHz when the
/// USB device controller is receiving or transmitting USB packets."
#[test]
fn a_system_clock_below_12_mhz_is_a_fault() {
    let mut b = Usb::attached();
    b.write(SYSCON + 0x380, 1);
    let fault = b.try_setup([0; 8]).unwrap_err().to_string();
    assert!(fault.contains("below 12 MHz"), "{fault}");
}

/// The registers' clock, AHBCLKCTRL1.
#[test]
fn a_packet_without_the_clock_of_the_registers_is_a_fault() {
    let mut b = Usb::attached();
    b.write(AHBCLKCTRLCLR1, USB0_DEV);
    assert!(b.try_setup([0; 8]).is_err());
}
