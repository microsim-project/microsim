//! The USB device on a bus with a host, on the ATmega32U4 and the ATmega16U2,
//! from Atmel-7766J chapters 21 and 22, and Atmel-7799E chapters 20 and 21.

use microsim_core::Fault;
use microsim_core::sim::TaskCx;
use microsim_proto::usb::packet::Packet;
use microsim_proto::usb::transaction::Host;
use microsim_proto::usb::{Connection, Event, Pins, Speed};

use super::*;
use crate::asm::Asm;
use crate::mega::Standalone;
use crate::pll::{PLLCSR, PLLFRQ};
use crate::testing::{Board, build_for, in_peripheral, in_u1};
use crate::{atmega16u2, atmega32u4, system};

/// PLLCSR's PLLE with the prescaler that takes 16 MHz to 8 MHz: PINDIV on the
/// ATmega32U4 and PLLP0 on the ATmega16U2.
const PLL_32U4: u8 = 1 << 4 | 1 << 1;
const PLL_16U2: u8 = 1 << 2 | 1 << 1;

/// GPIOR0, section 5.4.4.
const GPIOR0: u16 = 0x3E;

pub(super) const KINDS: [Kind; 2] = [Kind::WithVbus, Kind::WithoutVbus];

/// USBCON for a device that is awake, with the VBUS pad where there is one.
pub(super) fn awake(kind: Kind) -> u8 {
    USBCON_USBE | if kind == Kind::WithVbus { USBCON_OTGPADE } else { 0 }
}

fn board(kind: Kind) -> Board {
    let device = match kind {
        Kind::WithVbus => atmega32u4::device(),
        Kind::WithoutVbus => atmega16u2::device(),
    };
    let board = Board::new(device).crystal(16_000_000).unprogram("CKDIV8").unprogram("HWBE");
    // From the crystal, with the shortest start-up time.
    board.fuse("CKSEL", 0b1111).fuse("SUT", 0b01).skip_start_up()
}

pub(super) fn ms(ms: u64) -> Time {
    Time::from_ms(ms)
}

/// A chip with a device of `kind`, whose CPU runs `program`, on a bus with VBUS
/// and a host that does `script`.
fn on_a_bus<F: Future<Output = ()> + Send + 'static>(
    kind: Kind,
    program: impl FnOnce(&mut Asm),
    script: impl FnOnce(TaskCx, Host) -> F + Send + 'static,
) -> Standalone {
    on_a_bus_at(Speed::Full, kind, program, script)
}

/// As [`on_a_bus`], with a bus at `speed`.
fn on_a_bus_at<F: Future<Output = ()> + Send + 'static>(
    speed: Speed,
    kind: Kind,
    program: impl FnOnce(&mut Asm),
    script: impl FnOnce(TaskCx, Host) -> F + Send + 'static,
) -> Standalone {
    let mut mcu = build_for(board(kind), program);
    let pins = Pins { dp: mcu.pad("DP").unwrap(), dm: mcu.pad("DM").unwrap() };
    let vbus = mcu.pad("VBUS").ok();
    let mut part = mcu.sim.component_build("J1", None).on(mcu.rails);
    // The model's levels take no side between two pulls, so the host has only
    // the pull-down of the line that the device leaves alone.
    let low = if speed == Speed::Full { pins.dm } else { pins.dp };
    let pull_down = part.driver_add(low, Electrical::PLACEHOLDER);
    part.drive(pull_down, Drive::PullDown);
    if let Some(vbus) = vbus {
        let driver = part.driver_add(vbus, Electrical::PLACEHOLDER);
        part.drive(driver, Drive::High);
    }
    let connection = Connection::new(&mut part, pins, "a USB host").with_speed(speed);
    let host = Host::connect(part.cx(), connection);
    part.spawn(|cx| script(cx, host));
    mcu
}

/// A device of `kind` that has attached to the bus at 2 ms, with its clock from
/// the PLL, and a CPU that does nothing. The script runs from 3 ms on.
pub(super) fn attached<F: Future<Output = ()> + Send + 'static>(
    kind: Kind,
    script: impl FnOnce(TaskCx, Host) -> F + Send + 'static,
) -> Standalone {
    attached_at(Speed::Full, kind, script)
}

/// As [`attached`], at `speed`.
pub(super) fn attached_at<F: Future<Output = ()> + Send + 'static>(
    speed: Speed,
    kind: Kind,
    script: impl FnOnce(TaskCx, Host) -> F + Send + 'static,
) -> Standalone {
    let mut mcu = on_a_bus_at(
        speed,
        kind,
        // SLEEP is for a test that has the CPU go on there.
        |a| _ = a.halt().sleep().halt(),
        move |cx, host| async move {
            cx.until(ms(3)).await;
            script(cx, host).await;
        },
    );
    set(&mut mcu, USBCON, USBCON_USBE | USBCON_FRZCLK);
    set(&mut mcu, PLLCSR, if kind == Kind::WithVbus { PLL_32U4 } else { PLL_16U2 });
    to(&mut mcu, ms(2)).unwrap();
    set(&mut mcu, USBCON, awake(kind));
    set(&mut mcu, UDCON, if speed == Speed::Low { UDCON_LSM } else { 0 });
    mcu
}

pub(super) fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(addr.into(), Size::Byte, value.into()).unwrap();
}

pub(super) fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(addr.into(), Size::Byte).unwrap() as u8
}

/// Read UDINT and clear its flags.
pub(super) fn take_udint(mcu: &mut Standalone) -> u8 {
    let flags = get(mcu, UDINT);
    set(mcu, UDINT, 0);
    flags
}

pub(super) fn to(mcu: &mut Standalone, time: Time) -> Result<(), Fault> {
    mcu.advance_to(time).map(|_| ())
}

/// The fault that a chip of `kind` stops with as its peripheral `peripheral`
/// faults with `fault`.
pub(super) fn fault(kind: Kind, peripheral: &str, fault: PeripheralFault) -> Result<(), Fault> {
    let chip = if kind == Kind::WithVbus { "ATmega32U4-AU" } else { "ATmega16U2-AU" };
    Err(in_u1(chip, in_peripheral(peripheral, fault)))
}

/// Section 22.18.1: EORSTI is "set by hardware when an "End Of Reset" has been
/// detected by the USB controller", so not while the host still drives SE0.
/// Section 22.4: "all the endpoints are disabled", and "the default control
/// endpoint remains configured". Section 22.7: UADD "contains the default
/// address 00h after a power-up or USB reset", and ADDEN is cleared "when an
/// USB reset is received". Atmel-7799E sections 21.4, 21.7 and 21.18.2 say the
/// same.
#[test]
fn a_reset_disables_the_endpoints_and_its_end_sets_eorsti() {
    for kind in KINDS {
        let mut mcu = attached(kind, |_, mut host| async move { host.reset().await });
        // Endpoint 0 is a control endpoint and 1 a bulk IN one, of 8 bytes.
        for (n, uecfg0) in [(0, 0), (1, 0b10 << 6 | 1)] {
            set(&mut mcu, UENUM, n);
            set(&mut mcu, UECONX, 1);
            set(&mut mcu, UECFG0X, uecfg0);
            set(&mut mcu, UECFG1X, 1 << 1);
        }
        set(&mut mcu, UDADDR, 5);
        set(&mut mcu, UDADDR, UDADDR_ADDEN | 5);
        to(&mut mcu, ms(3)).unwrap();
        assert_eq!(get(&mut mcu, UDADDR), UDADDR_ADDEN | 5, "{kind:?}");

        to(&mut mcu, ms(52)).unwrap();
        assert_eq!(get(&mut mcu, UDINT) & UDINT_EORSTI, 0, "{kind:?}: the reset goes on");
        assert_eq!(get(&mut mcu, UDADDR), 0, "{kind:?}");
        let enabled = [0, 1].map(|n| {
            set(&mut mcu, UENUM, n);
            (get(&mut mcu, UECONX), get(&mut mcu, UECFG1X), get(&mut mcu, UESTA0X) >> 7)
        });
        assert_eq!(enabled, [(1, 1 << 1, 1), (0, 1 << 1, 1)], "{kind:?}");

        to(&mut mcu, ms(53) + Time::from_us(1)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), UDINT_WAKEUPI | UDINT_EORSTI, "{kind:?}");
    }
}

/// Section 22.4: a reset is "SE0 state with a minimum duration of 2.5µs", and
/// Atmel-7799E section 21.4 "with a minimal duration of 100μs". One of 50 µs is
/// too short for USB 2.0 section 7.1.7.5, which is a finding.
#[test]
fn the_atmega16u2_takes_se0_for_a_reset_after_100_us() {
    let heard = |kind, us| {
        let mut mcu = attached(kind, move |_, mut host| async move {
            host.transceiver().reset_send(Time::from_us(us)).await;
        });
        mcu.sim.allow(FindingKind::Protocol);
        to(&mut mcu, ms(4)).unwrap();
        get(&mut mcu, UDINT) & UDINT_EORSTI != 0
    };
    assert!(heard(Kind::WithVbus, 50));
    assert!(!heard(Kind::WithoutVbus, 99));
    assert!(heard(Kind::WithoutVbus, 101));
}

/// Section 22.18.1: SOFI is "set by hardware when an USB "Start Of Frame" PID
/// (SOF) has been detected", and FNUM is the "11-bits Frame Number", "provided
/// in the last received SOF packet". Atmel-7799E sections 21.18.2, 21.18.5 and
/// 21.18.6 say the same.
#[test]
fn a_start_of_frame_packet_sets_sofi_and_the_frame_number() {
    for kind in KINDS {
        let mut mcu = attached(kind, |cx, mut host| async move {
            host.sof(0x5A3).await;
            cx.until(ms(4)).await;
            host.sof(0x5A4).await;
        });
        for (time, frame) in [(4, 0x5A3), (5, 0x5A4)] {
            to(&mut mcu, ms(time)).unwrap();
            assert_eq!(take_udint(&mut mcu), UDINT_WAKEUPI | UDINT_SOFI, "{kind:?}");
            let read = [UDFNUML, UDFNUMH].map(|addr| get(&mut mcu, addr));
            assert_eq!(u16::from_le_bytes(read), frame, "{kind:?}");
            assert_eq!(get(&mut mcu, UDMFN), 0, "{kind:?}");
        }
    }
}

/// Section 22.8: SUSPI is set "after a period of 3ms during which the USB line
/// was inactive". Then WAKEUPI is "triggered as soon as there are non-idle
/// patterns on the data lines", which clears SUSPI, and section 22.18.1 has
/// EORSMI set by "a good "End Of Resume" signal initiated by the host". The bus
/// is idle from 2 ms on, and the host resumes it for 20 ms from 8 ms on.
/// Atmel-7799E sections 21.8 and 21.18.2 say the same.
#[test]
fn an_idle_bus_suspends_the_device_and_the_host_resumes_it() {
    for kind in KINDS {
        let mut mcu = attached(kind, |cx, mut host| async move {
            cx.until(ms(8)).await;
            host.resume().await;
        });
        to(&mut mcu, Time::from_us(4990)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), 0, "{kind:?}");
        to(&mut mcu, Time::from_us(5010)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), UDINT_SUSPI, "{kind:?}");
        to(&mut mcu, Time::from_us(8001)).unwrap();
        assert_eq!(take_udint(&mut mcu), UDINT_WAKEUPI, "{kind:?}");
        to(&mut mcu, ms(28)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), 0, "{kind:?}: the resume goes on");
        to(&mut mcu, Time::from_us(28_010)).unwrap();
        assert_eq!(get(&mut mcu, UDINT) & UDINT_EORSMI, UDINT_EORSMI, "{kind:?}");
    }
}

/// A host that resumes the bus as soon as the device wakes it (USB 2.0 section
/// 7.1.7.7).
pub(super) async fn woken(_: TaskCx, mut host: Host) {
    assert_eq!(host.transceiver().next_event().await, Event::Suspend);
    assert_eq!(host.transceiver().next_event().await, Event::Resume);
    host.resume().await;
}

/// Section 22.10: with the bus suspended, setting RMWKUP sends "the "upstream
/// resume"", "automatically" done "after 5ms of inactivity on the USB line".
/// "When the controller starts to send" it, UPRSMI is set and SUSPI cleared,
/// RMWKUP is cleared at its end, and EORSMI set by the host's "good "End Of
/// Resume" signal". Section 22.18.1: clearing RMWKUP by software "has no
/// effect". Atmel-7799E section 21.10 says the same.
///
/// The rest is as an ATmega32U4 on a Pro Micro board does it. It signals 2 ms
/// after RMWKUP is set, for 4.36 ms, and sets WAKEUPI together with UPRSMI,
/// against section 22.18.1, which has it set "not by an upstream resume". The
/// host goes on for 20 ms from when it hears it.
#[test]
fn rmwkup_wakes_the_host_2_ms_later() {
    for kind in KINDS {
        let mut mcu = attached(kind, woken);
        to(&mut mcu, Time::from_us(5500)).unwrap();
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        set(&mut mcu, UDCON, 0);
        to(&mut mcu, Time::from_us(7490)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), UDINT_SUSPI, "{kind:?}");
        to(&mut mcu, Time::from_us(7510)).unwrap();
        assert_eq!(take_udint(&mut mcu), UDINT_UPRSMI | UDINT_WAKEUPI, "{kind:?}");
        to(&mut mcu, Time::from_us(11_850)).unwrap();
        assert_eq!(get(&mut mcu, UDCON), UDCON_RMWKUP, "{kind:?}");
        to(&mut mcu, Time::from_us(11_870)).unwrap();
        assert_eq!(get(&mut mcu, UDCON), 0, "{kind:?}");
        to(&mut mcu, Time::from_us(27_490)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), 0, "{kind:?}: the resume goes on");
        to(&mut mcu, Time::from_us(27_520)).unwrap();
        assert_eq!(get(&mut mcu, UDINT) & UDINT_EORSMI, UDINT_EORSMI, "{kind:?}");
    }
}

/// As LUFA does it, which freezes the clock and stops the PLL in a suspend and
/// starts both again before it sets RMWKUP, and as Arduino's core does it,
/// which clears SUSPI before. An ATmega32U4 on a Pro Micro board wakes its host
/// too once SUSPI is cleared, and 2 ms after RMWKUP is set, although the bus
/// has been idle for longer than 5 ms.
#[test]
fn a_device_that_stopped_its_clock_and_cleared_suspi_wakes_the_host() {
    for kind in KINDS {
        let mut mcu = attached(kind, woken);
        to(&mut mcu, ms(6)).unwrap();
        assert_eq!(take_udint(&mut mcu), UDINT_SUSPI, "{kind:?}");
        let pll = get(&mut mcu, PLLCSR);
        set(&mut mcu, USBCON, awake(kind) | USBCON_FRZCLK);
        set(&mut mcu, PLLCSR, 0);
        to(&mut mcu, ms(9)).unwrap();
        set(&mut mcu, PLLCSR, pll & !1);
        to(&mut mcu, ms(11)).unwrap();
        set(&mut mcu, USBCON, awake(kind));
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        to(&mut mcu, Time::from_us(12_990)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), 0, "{kind:?}");
        to(&mut mcu, Time::from_us(33_020)).unwrap();
        let flags = UDINT_UPRSMI | UDINT_WAKEUPI | UDINT_EORSMI;
        assert_eq!(get(&mut mcu, UDINT), flags, "{kind:?}");
    }
}

/// Section 21.7.3 lets UDCON be written with FRZCLK set, and does not say what
/// RMWKUP does then. On an ATmega32U4 on a Pro Micro board it waits, and the
/// device signals 2 ms after the clock is let in again.
#[test]
fn rmwkup_with_frzclk_set_waits_for_the_clock() {
    for kind in KINDS {
        let mut mcu = attached(kind, woken);
        to(&mut mcu, ms(6)).unwrap();
        set(&mut mcu, USBCON, awake(kind) | USBCON_FRZCLK);
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        to(&mut mcu, ms(20)).unwrap();
        set(&mut mcu, USBCON, awake(kind));
        to(&mut mcu, Time::from_us(21_990)).unwrap();
        assert_eq!(get(&mut mcu, UDCON), UDCON_RMWKUP, "{kind:?}");
        assert_eq!(get(&mut mcu, UDINT), UDINT_SUSPI, "{kind:?}");
        to(&mut mcu, Time::from_us(22_010)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), UDINT_UPRSMI | UDINT_WAKEUPI, "{kind:?}");
    }
}

/// What Arduino's core does to wake its host: `USB_ClockEnable` clears OTGPADE,
/// and sets it again 1 ms later. An ATmega32U4 on a Pro Micro board stays
/// attached meanwhile.
#[test]
fn a_device_stays_attached_while_its_vbus_pad_is_off() {
    let kind = Kind::WithVbus;
    let mut mcu = attached(kind, woken);
    to(&mut mcu, ms(6)).unwrap();
    set(&mut mcu, UDINT, 0);
    set(&mut mcu, USBCON, USBCON_USBE | USBCON_FRZCLK);
    to(&mut mcu, ms(7)).unwrap();
    set(&mut mcu, USBCON, awake(kind));
    set(&mut mcu, UDCON, UDCON_RMWKUP);
    to(&mut mcu, ms(30)).unwrap();
    let flags = UDINT_UPRSMI | UDINT_WAKEUPI | UDINT_EORSMI;
    assert_eq!(get(&mut mcu, UDINT), flags);
}

/// Section 22.10: "the remote wake-up can only be sent when a SUSPI flag is
/// set". On an ATmega32U4 on a Pro Micro board RMWKUP then stays set on a bus
/// that is not suspended, and nothing else happens, not in the next suspend
/// either. What setting it again does then is not known: that faults.
#[test]
fn rmwkup_on_a_bus_that_is_not_suspended_does_nothing() {
    for kind in KINDS {
        let mut mcu = attached(kind, |cx, mut host| async move {
            host.sof(1).await;
            cx.until(ms(20)).await;
            host.resume().await;
        });
        to(&mut mcu, Time::from_us(3500)).unwrap();
        set(&mut mcu, UDINT, 0);
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        to(&mut mcu, ms(5)).unwrap();
        assert_eq!(get(&mut mcu, UDCON), UDCON_RMWKUP, "{kind:?}");
        assert_eq!(get(&mut mcu, UDINT), 0, "{kind:?}");
        to(&mut mcu, ms(19)).unwrap();
        assert_eq!(get(&mut mcu, UDCON), UDCON_RMWKUP, "{kind:?}");
        assert_eq!(get(&mut mcu, UDINT), UDINT_SUSPI, "{kind:?}");
        let what = "a remote wake-up after one that was asked for without a suspend of the USB \
                    bus and is still set (UDCON RMWKUP)";
        let again = mcu.write(UDCON.into(), Size::Byte, UDCON_RMWKUP.into());
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
        assert_eq!(again, expected, "{kind:?}");
        to(&mut mcu, ms(41)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), UDINT_WAKEUPI | UDINT_EORSMI, "{kind:?}");
        assert_eq!(get(&mut mcu, UDCON), UDCON_RMWKUP, "{kind:?}");
    }
}

/// The datasheets do not say what RMWKUP does without a clock from the PLL, nor
/// what becomes of it if the device detaches or the host resumes the bus first.
#[test]
fn a_remote_wake_up_that_the_datasheets_do_not_describe_faults() {
    let undefined = |what| PeripheralFault::Undefined { what };
    let write = |mcu: &mut Standalone, addr: u16, value: u8| {
        mcu.write(addr.into(), Size::Byte, value.into())
    };
    for kind in KINDS {
        let stopped = "a remote wake-up while the USB controller has no clock (UDCON RMWKUP, \
                       PLLCSR PLLE)";
        let stopped = fault(kind, "USB_DEVICE", undefined(stopped));
        let mut mcu = attached(kind, woken);
        to(&mut mcu, Time::from_us(5500)).unwrap();
        set(&mut mcu, PLLCSR, 0);
        assert_eq!(write(&mut mcu, UDCON, UDCON_RMWKUP), stopped, "{kind:?}");
        set(&mut mcu, USBCON, awake(kind) | USBCON_FRZCLK);
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        assert_eq!(write(&mut mcu, USBCON, awake(kind)), stopped, "{kind:?}");

        let mut mcu = attached(kind, |cx, mut host| async move {
            cx.until(Time::from_us(6500)).await;
            host.resume().await;
        });
        to(&mut mcu, Time::from_us(5500)).unwrap();
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        let what = "a USB host ending the suspend before the remote wake-up that UDCON RMWKUP \
                    asks for";
        assert_eq!(to(&mut mcu, ms(7)), fault(kind, "USB BUS", undefined(what)));

        let mut mcu = attached(kind, |cx, mut host| async move {
            cx.until(Time::from_us(6500)).await;
            host.resume().await;
        });
        to(&mut mcu, Time::from_us(5500)).unwrap();
        set(&mut mcu, USBCON, awake(kind) | USBCON_FRZCLK);
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        assert_eq!(to(&mut mcu, ms(7)), fault(kind, "USB_DEVICE", undefined(what)));

        let mut mcu = attached(kind, woken);
        to(&mut mcu, ms(8)).unwrap();
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        to(&mut mcu, ms(11)).unwrap();
        set(&mut mcu, UDCON, UDCON_DETACH);
        let what = "detaching the USB device before its remote wake-up has ended (UDCON RMWKUP, \
                    DETACH)";
        assert_eq!(to(&mut mcu, ms(12)), fault(kind, "USB_DEVICE", undefined(what)));
    }
}

/// Atmel-7766J section 22.18.1 and Atmel-7799E section 21.18.2: UPRSMI is
/// cleared by software, and "USB clocks must be enabled before".
#[test]
fn clearing_uprsmi_needs_the_clock() {
    for kind in KINDS {
        let mut mcu = attached(kind, woken);
        to(&mut mcu, ms(8)).unwrap();
        set(&mut mcu, UDCON, UDCON_RMWKUP);
        to(&mut mcu, ms(40)).unwrap();
        set(&mut mcu, USBCON, awake(kind) | USBCON_FRZCLK);
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what: STOPPED_FLAG });
        let clear = u32::from(!UDINT_UPRSMI & UDINT_FLAGS);
        assert_eq!(mcu.write(UDINT.into(), Size::Byte, clear), expected, "{kind:?}");
        set(&mut mcu, USBCON, awake(kind));
        set(&mut mcu, UDINT, clear as u8);
        assert_eq!(get(&mut mcu, UDINT) & UDINT_UPRSMI, 0, "{kind:?}");
    }
}

/// Section 21.7.3: with FRZCLK set, only WAKEUPI and VBUSTI may be triggered.
/// Atmel-7799E section 20.4.3 has the others "detected only if the USB clock is
/// enabled". A resume that goes on as the firmware lets the clock in again is
/// heard to its end.
#[test]
fn with_frzclk_set_only_wakeupi_is_raised() {
    for kind in KINDS {
        let mut mcu = attached(kind, |cx, mut host| async move {
            host.sof(1).await;
            cx.until(ms(8)).await;
            host.resume().await;
        });
        set(&mut mcu, USBCON, awake(kind) | USBCON_FRZCLK);
        to(&mut mcu, ms(4)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), UDINT_WAKEUPI, "{kind:?}");
        set(&mut mcu, UDINT, 0);
        to(&mut mcu, ms(7)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), 0, "{kind:?}: no suspend is heard");
        to(&mut mcu, ms(10)).unwrap();
        set(&mut mcu, USBCON, awake(kind));
        assert_eq!(get(&mut mcu, UDFNUML), 0, "{kind:?}: no frame was heard");
    }
}

/// Section 21.12 has the firmware freeze the clock and disable the PLL during a
/// suspend, and enable both again as WAKEUPI is set, while the host still
/// resumes the bus.
#[test]
fn a_resume_is_heard_to_its_end_by_a_device_that_stopped_its_clock() {
    for kind in KINDS {
        let mut mcu = attached(kind, |cx, mut host| async move {
            cx.until(ms(8)).await;
            host.resume().await;
        });
        to(&mut mcu, ms(6)).unwrap();
        assert_eq!(take_udint(&mut mcu), UDINT_SUSPI, "{kind:?}");
        set(&mut mcu, USBCON, awake(kind) | USBCON_FRZCLK);
        set(&mut mcu, PLLCSR, 0);
        to(&mut mcu, ms(9)).unwrap();
        assert_eq!(get(&mut mcu, UDINT), UDINT_WAKEUPI, "{kind:?}");
        set(&mut mcu, PLLCSR, if kind == Kind::WithVbus { PLL_32U4 } else { PLL_16U2 });
        to(&mut mcu, ms(11)).unwrap();
        set(&mut mcu, USBCON, awake(kind));
        set(&mut mcu, UDINT, 0);
        to(&mut mcu, Time::from_us(28_010)).unwrap();
        assert_eq!(get(&mut mcu, UDINT) & UDINT_EORSMI, UDINT_EORSMI, "{kind:?}");
    }
}

/// Section 21.2: "The USB controller requires a 48MHz ±0.25% reference clock".
/// Without one the controller cannot hear the host, which it is told to by
/// FRZCLK being clear: a fault once the host does something, and not before, as
/// firmware may attach before its PLL has locked. Section 6.11.6: PLLUSB halves
/// 96 MHz.
#[test]
fn a_host_that_signals_faults_without_a_48_mhz_clock() {
    let started = |kind, pllfrq: Option<u8>, pllcsr| {
        let script = |cx: TaskCx, mut host: Host| async move {
            cx.until(ms(2)).await;
            host.sof(1).await;
        };
        let mut mcu = on_a_bus(kind, |a| _ = a.halt(), script);
        if let Some(pllfrq) = pllfrq {
            set(&mut mcu, PLLFRQ, pllfrq);
        }
        set(&mut mcu, USBCON, awake(kind));
        set(&mut mcu, UDCON, 0);
        set(&mut mcu, PLLCSR, pllcsr);
        to(&mut mcu, Time::from_us(1_999)).unwrap();
        to(&mut mcu, ms(3))
    };
    let undefined = |kind, what| fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
    let none = "a USB host signalling while the USB controller has no 48 MHz clock from the PLL \
                (PLLCSR PLLE, PLOCK)";
    for kind in KINDS {
        assert_eq!(started(kind, None, 0), undefined(kind, none));
    }
    assert_eq!(started(Kind::WithoutVbus, None, PLL_16U2), Ok(()));
    let with = |pllfrq| started(Kind::WithVbus, Some(pllfrq), PLL_32U4);
    let wrong = "a USB clock that is not 48 MHz (PLLFRQ PDIV, PLLUSB)";
    assert_eq!(with(0b0100), Ok(()));
    assert_eq!(with(0b1010 | 1 << 6), Ok(()));
    assert_eq!(with(0b1010), undefined(Kind::WithVbus, wrong));
    assert_eq!(with(0b0100 | 1 << 6), undefined(Kind::WithVbus, wrong));
}

/// Section 22.18.1: FNCERR is set as "a corrupted Frame Number in start of
/// frame packet is received", which is not modelled: a packet with an error
/// faults, where the run goes on after its finding.
#[test]
fn a_packet_with_an_error_faults() {
    for kind in KINDS {
        let mut mcu = attached(kind, |_, mut host| async move {
            let mut bytes = Packet::Sof { frame: 1 }.to_bytes();
            bytes[1] ^= 1;
            host.bytes_send(&bytes).await;
        });
        mcu.sim.allow(FindingKind::Protocol);
        let what = "a USB packet with an error (UDMFN FNCERR)";
        let expected = fault(kind, "USB BUS", PeripheralFault::Unmodelled { what });
        assert_eq!(to(&mut mcu, ms(4)), expected);
    }
}

/// Section 22.18.1: RSTCPU is "to reset the CPU on the detection of a USB End
/// of Reset signal (without disabling the USB controller and Attached state)",
/// and it is "not affected by the CPU reset". Section 22.4 has the controller
/// follow "the same behavior than after a standard USB End of Reset", which
/// sets EORSTI. Atmel-7799E section 21.18.1: "the next USB bus reset event
/// allows to reset the CPU and all peripherals except the USB controller", and
/// section 10.5.1: USBRF "is set if a USB Reset occurs".
#[test]
fn with_rstcpu_the_end_of_a_reset_resets_all_but_the_usb_controller() {
    for kind in KINDS {
        for rstcpu in [0, kind.rstcpu()] {
            let mut mcu = attached(kind, |_, mut host| async move { host.reset().await });
            let dp = mcu.pad("DP").unwrap();
            set(&mut mcu, UDCON, rstcpu);
            set(&mut mcu, UDIEN, UDINT_SUSPI);
            set(&mut mcu, UECONX, 1);
            set(&mut mcu, UECFG1X, 1 << 1);
            set(&mut mcu, GPIOR0, 0x5A);
            to(&mut mcu, ms(52)).unwrap();
            assert_eq!(mcu.chip.last_reset(), None, "{kind:?}: the reset goes on");
            to(&mut mcu, ms(54)).unwrap();

            let reset = rstcpu != 0;
            let flags = system::MCUSR_PORF | if reset { system::MCUSR_USBRF } else { 0 };
            assert_eq!(get(&mut mcu, system::MCUSR), flags, "{kind:?}");
            assert_eq!(get(&mut mcu, GPIOR0), if reset { 0 } else { 0x5A }, "{kind:?}");
            assert_eq!(get(&mut mcu, PLLCSR) & 1 << 1 == 0, reset, "{kind:?}");

            assert_eq!(get(&mut mcu, USBCON), awake(kind), "{kind:?}");
            assert_eq!(get(&mut mcu, UDCON), rstcpu, "{kind:?}");
            assert_eq!(get(&mut mcu, UDIEN), UDINT_SUSPI, "{kind:?}");
            assert_ne!(get(&mut mcu, UDINT) & UDINT_EORSTI, 0, "{kind:?}");
            assert_eq!([UECONX, UECFG1X].map(|addr| get(&mut mcu, addr)), [1, 1 << 1], "{kind:?}");
            // D+ is pulled up all along.
            let since = (Bound::Excluded(ms(53)), Bound::Unbounded);
            assert_eq!(mcu.nets().level(dp), Level::High, "{kind:?}");
            assert_eq!(mcu.nets().changes_in(dp, since).count(), 0, "{kind:?}");
        }
    }
}

/// Section 8.1: "After all reset sources have gone inactive, a delay counter is
/// invoked, stretching the internal reset." So the chip starts after the
/// start-up time from the end of the reset on the bus, which comes at 53 ms.
/// Table 6-4, and Atmel-7799E table 8-4: 14 CK for a crystal with CKSEL0 set
/// and SUT1:0 of 01.
#[test]
fn the_start_up_time_follows_a_reset_by_the_usb_bus() {
    const END: u64 = 53 * 16_000;
    for kind in KINDS {
        let mut mcu = attached(kind, |_, mut host| async move { host.reset().await });
        set(&mut mcu, UDCON, kind.rstcpu());
        to(&mut mcu, ms(54)).unwrap();
        assert_eq!(mcu.chip.last_reset(), Some((Reset::Usb, END)), "{kind:?}");
        assert_eq!(mcu.chip.running_since(), Some(END + 14), "{kind:?}");
    }
}

/// The PLL is reset with the chip, which the datasheets do not say of the
/// controller's clock. So the controller has none until the firmware starts the
/// PLL again, and a host that signals before then is a fault. While the PLL
/// locks the device misses the bus, to which it has stayed attached: Arduino's
/// firmware for the Uno's ATmega16U2 restarts the PLL after each reset of the
/// bus while the host sends frames, and works on hardware.
#[test]
fn after_a_reset_by_the_usb_bus_the_firmware_starts_the_pll_again() {
    for kind in KINDS {
        let run = |frame_us| {
            let mut mcu = attached(kind, move |cx, mut host| async move {
                host.reset().await;
                cx.until(Time::from_us(frame_us)).await;
                host.sof(7).await;
            });
            set(&mut mcu, UDCON, kind.rstcpu());
            to(&mut mcu, Time::from_us(53_500))?;
            set(&mut mcu, PLLCSR, if kind == Kind::WithVbus { PLL_32U4 } else { PLL_16U2 });
            to(&mut mcu, ms(56))?;
            Ok(get(&mut mcu, UDFNUML))
        };
        let what = "a USB host signalling while the USB controller has no 48 MHz clock from the \
                    PLL (PLLCSR PLLE, PLOCK)";
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
        // The PLL locks 1 ms after 53.5 ms, and the bus is not idle for 3 ms.
        assert_eq!(run(53_400).map(|_| ()), expected);
        assert_eq!(run(54_400), Ok(0));
        assert_eq!(run(54_600), Ok(7));
    }
}

/// SM2:0 of power-down mode.
const POWER_DOWN: u8 = 0b010;

/// SM2:0 of the modes that stop the main clock, table 7-1: power-down,
/// power-save, standby and extended standby.
const STOPPING: [u8; 4] = [POWER_DOWN, 0b011, 0b110, 0b111];

/// A program that does what `setup` writes and goes to sleep with SM2:0 =
/// `sm`, for WAKEUPI to wake it. The handler counts in r20, and r21 is 1 once
/// the program goes on.
fn sleeper(a: &mut Asm, sm: u8, setup: impl FnOnce(&mut Asm)) {
    const HANDLER: u16 = 128;
    a.jmp(HANDLER + 6);
    while a.here() < HANDLER {
        a.jmp(HANDLER);
    }
    a.ldi(16, 0).sts(UDIEN, 16).subi(20, 0xFF).reti().nop();
    setup(a);
    a.ldi(16, UDINT_WAKEUPI).sts(UDIEN, 16);
    a.ldi(16, sm << 1 | 1).sts(system::SMCR, 16);
    a.sei().sleep().ldi(21, 1).halt();
}

/// Section 22.8: "enable the WAKEUPI interrupt (WAKEUPE set). Then, as soon as
/// an non-idle signal is seen by the controller, the WAKEUPI interrupt is
/// triggered." Table 7-1, and Atmel-7799E table 9-1, have the USB asynchronous
/// interrupts wake the chip from power-down.
#[test]
fn a_resume_wakes_the_chip_from_power_down() {
    for kind in KINDS {
        let program = move |a: &mut Asm| {
            sleeper(a, POWER_DOWN, |a| {
                a.ldi(16, USBCON_USBE | USBCON_FRZCLK).sts(USBCON, 16);
                a.ldi(16, awake(kind) | USBCON_FRZCLK).sts(USBCON, 16);
                a.ldi(16, 0).sts(UDCON, 16);
            });
        };
        let mut mcu = on_a_bus(kind, program, |cx, mut host| async move {
            cx.until(ms(8)).await;
            host.resume().await;
        });
        to(&mut mcu, ms(8)).unwrap();
        assert!(mcu.cpu.sleeping, "{kind:?}");
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 0), "{kind:?}");
        to(&mut mcu, ms(20)).unwrap();
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 1), "{kind:?}");
    }
}

/// The datasheets do not say that FRZCLK matters to the wake-up. An ATmega32U4
/// on a Pro Micro board that is in power-down mode with FRZCLK clear sleeps
/// through the host's resume, with the PLL on or off, although WAKEUPE is set.
/// With FRZCLK set the resume wakes it, with the PLL on or off. Leaving the PLL
/// on is against section 6.11.5: a finding.
#[test]
fn the_bus_wakes_the_chip_only_with_frzclk_set() {
    let cases = [(0, false), (0, true), (USBCON_FRZCLK, false), (USBCON_FRZCLK, true)];
    for (kind, (frozen, pll)) in KINDS.into_iter().flat_map(|k| cases.map(|case| (k, case))) {
        let case = format!("{kind:?}, FRZCLK {frozen:#x}, PLL {pll}");
        let program = move |a: &mut Asm| {
            sleeper(a, POWER_DOWN, |a| {
                a.ldi(16, USBCON_USBE | USBCON_FRZCLK).sts(USBCON, 16);
                if pll {
                    let pllcsr = if kind == Kind::WithVbus { PLL_32U4 } else { PLL_16U2 };
                    a.ldi(16, pllcsr).sts(PLLCSR, 16);
                }
                a.ldi(16, awake(kind) | frozen).sts(USBCON, 16);
                a.ldi(16, 0).sts(UDCON, 16);
            });
        };
        let mut mcu = on_a_bus(kind, program, |cx, mut host| async move {
            cx.until(ms(8)).await;
            host.resume().await;
        });
        mcu.sim.allow(FindingKind::ClockStopped);
        to(&mut mcu, ms(7)).unwrap();
        assert!(mcu.cpu.sleeping, "{case}");
        let found: Vec<_> = mcu.sim.findings().iter().map(|found| found.by).collect();
        assert_eq!(found, if pll { vec!["an enabled PLL"] } else { vec![] }, "{case}");
        to(&mut mcu, ms(29)).unwrap();
        let woken = u8::from(frozen != 0);
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (woken, woken), "{case}");
    }
}

/// So it is in the model in each mode that stops the main clock.
#[test]
fn with_frzclk_clear_the_bus_ends_no_mode_that_stops_the_main_clock() {
    for (kind, sm) in KINDS.into_iter().flat_map(|kind| STOPPING.map(|sm| (kind, sm))) {
        let program = move |a: &mut Asm| {
            sleeper(a, sm, |a| {
                a.ldi(16, USBCON_USBE | USBCON_FRZCLK).sts(USBCON, 16);
                a.ldi(16, awake(kind)).sts(USBCON, 16);
                a.ldi(16, 0).sts(UDCON, 16);
            });
        };
        let mut mcu = on_a_bus(kind, program, |cx, mut host| async move {
            cx.until(ms(8)).await;
            host.resume().await;
        });
        to(&mut mcu, ms(29)).unwrap();
        assert!(mcu.cpu.sleeping, "{kind:?}, {sm:#b}");
    }
}
