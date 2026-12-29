//! The ATmega32U4's device at low speed, from Atmel-7766J chapters 6, 21 and
//! 22. The ATmega16U2's has none.

use microsim_proto::usb::packet::DataPid;
use microsim_proto::usb::transaction::{Endpoint, Failure, Host};

use super::host::{attached_at, fault, get, ms, set, take_udint, to, woken};
use super::*;
use crate::mega::Standalone;
use crate::pll::{PLLCSR, PLLFRQ};
use crate::usb::endpoints::*;

const KIND: Kind = Kind::WithVbus;

/// A low-speed device that has attached at 2 ms, on a bus with a host that does
/// `script` from 3 ms on.
fn attached<F: Future<Output = ()> + Send + 'static>(
    script: impl FnOnce(microsim_core::sim::TaskCx, Host) -> F + Send + 'static,
) -> Standalone {
    attached_at(Speed::Low, KIND, script)
}

/// Stop the PLL and start it on the RC oscillator, with the output at 48 MHz
/// (section 6.11.6).
fn rc_select(mcu: &mut Standalone) {
    set(mcu, PLLCSR, 0);
    set(mcu, PLLFRQ, 1 << 7 | 0b0100);
    set(mcu, PLLCSR, 1 << 1);
}

/// USB 2.0 section 7.1.7.6: a host at low speed sends no start-of-frame packets
/// but a keep-alive each millisecond, which keeps the device from suspending.
/// So SOFI, which section 22.18.1 has set by the packet, stays clear. Section
/// 22.8: SUSPI is set 3 ms after the last, which ends at 8 ms.
#[test]
fn keep_alives_keep_the_device_awake_and_set_no_sofi() {
    let mut mcu = attached(|cx, mut host| async move {
        for frame in 4..=8 {
            cx.until(ms(frame)).await;
            host.sof(0).await;
        }
    });
    to(&mut mcu, Time::from_us(10_990)).unwrap();
    assert_eq!(take_udint(&mut mcu), UDINT_WAKEUPI);
    assert_eq!(get(&mut mcu, UDFNUML), 0);
    to(&mut mcu, Time::from_us(11_010)).unwrap();
    assert_eq!(get(&mut mcu, UDINT), UDINT_SUSPI);
}

/// Section 22.4 of a reset, and sections 22.12 and 22.14 of the transfers: they
/// are the same at both speeds.
#[test]
fn a_low_speed_device_is_reset_and_takes_part_in_transactions() {
    const REQUEST: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 8, 0];
    let mut mcu = attached(|cx, mut host| async move {
        host.reset().await;
        cx.until(ms(55)).await;
        let mut endpoint = Endpoint::new(0, 0);
        host.setup(&mut endpoint, REQUEST).await.unwrap();
        cx.until(ms(57)).await;
        assert_eq!(host.r#in(&mut endpoint).await, Ok(vec![18, 1, 0x10, 1]));
        endpoint.toggle = DataPid::Data1;
        // Section 22.12.2: the device NAKs the first status stage.
        assert_eq!(host.out(&mut endpoint, &[]).await, Err(Failure::Nak));
        host.out(&mut endpoint, &[]).await.unwrap();
    });
    to(&mut mcu, ms(54)).unwrap();
    assert_ne!(take_udint(&mut mcu) & UDINT_EORSTI, 0);
    set(&mut mcu, UECONX, UECONX_EPEN);
    set(&mut mcu, UECFG1X, UECFG1X_ALLOC);
    to(&mut mcu, ms(56)).unwrap();
    assert_ne!(get(&mut mcu, UEINTX) & UEINTX_RXSTPI, 0);
    let request = [(); 8].map(|()| get(&mut mcu, UEDATX));
    assert_eq!(request, REQUEST);
    set(&mut mcu, UEINTX, !UEINTX_RXSTPI);
    for byte in [18, 1, 0x10, 1] {
        set(&mut mcu, UEDATX, byte);
    }
    set(&mut mcu, UEINTX, !UEINTX_TXINI);
    to(&mut mcu, ms(58)).unwrap();
    assert_ne!(get(&mut mcu, UEINTX) & UEINTX_RXOUTI, 0);
}

/// Section 22.8 of a resume by the host and section 22.10 of a remote wake-up,
/// which do not depend on the speed: the signalling is K, which at low speed is
/// D+ high.
#[test]
fn a_low_speed_device_is_resumed_and_wakes_its_host() {
    let mut mcu = attached(|cx, mut host| async move {
        cx.until(ms(8)).await;
        host.resume().await;
    });
    to(&mut mcu, ms(7)).unwrap();
    assert_eq!(get(&mut mcu, UDINT), UDINT_SUSPI);
    to(&mut mcu, Time::from_us(28_010)).unwrap();
    assert_eq!(get(&mut mcu, UDINT), UDINT_WAKEUPI | UDINT_EORSMI);

    let mut mcu = attached(woken);
    to(&mut mcu, ms(8)).unwrap();
    set(&mut mcu, UDCON, UDCON_LSM | UDCON_RMWKUP);
    to(&mut mcu, ms(17)).unwrap();
    assert_eq!(take_udint(&mut mcu), UDINT_UPRSMI);
    to(&mut mcu, Time::from_us(18_010)).unwrap();
    assert_eq!(get(&mut mcu, UDCON), UDCON_LSM);
    assert_eq!(take_udint(&mut mcu), UDINT_WAKEUPI, "the host has taken over");
    to(&mut mcu, Time::from_us(28_020)).unwrap();
    assert_eq!(get(&mut mcu, UDINT) & UDINT_EORSMI, UDINT_EORSMI);
}

/// Section 21.4: "the USB module can be configured to operate in low-speed mode
/// with internal RC oscillator as input source clock for the PLL", and "For USB
/// full-speed operation only external crystal oscillator or external source
/// clock can be used". So a host that signals to a full-speed device with that
/// clock is a fault.
#[test]
fn the_rc_oscillator_is_enough_at_low_speed_only() {
    let run = |speed| {
        let mut mcu = attached_at(speed, KIND, |cx, mut host| async move {
            cx.until(ms(4)).await;
            host.reset().await;
        });
        rc_select(&mut mcu);
        to(&mut mcu, ms(55))?;
        Ok(get(&mut mcu, UDINT) & UDINT_EORSTI)
    };
    assert_eq!(run(Speed::Low), Ok(UDINT_EORSTI));
    let what = "USB at full speed with the PLL on the RC oscillator (PLLFRQ PINMUX, CLKSEL0)";
    let expected = fault(KIND, "USB_DEVICE", PeripheralFault::Undefined { what });
    assert_eq!(run(Speed::Full).map(|_| ()), expected);
}
