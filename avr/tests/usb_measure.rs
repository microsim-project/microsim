//! What `tests/firmware/usb-measure.c` measures of the USB controller, against
//! what an ATmega32U4 on a Pro Micro board printed with `usb-measure.py`.

use microsim_avr::atmega32u4;
use microsim_avr::chip::{Config, Standalone};
use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_AVR, elf_parse};
use microsim_proto::usb::Pins;
use microsim_proto::usb::packet::DataPid;

use crate::crystal::on_16_mhz;
use crate::usb_device::host_on;

const ELF: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/usb-measure.elf");

/// The data that measurement 4 reads.
const DATA: [u8; 7] = [0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7];

/// What the host does after it has asked for a measurement.
#[derive(Clone, Copy, PartialEq)]
enum Then {
    /// It reads the results.
    Read,
    /// It suspends the bus, for the device to wake it.
    Suspend,
    /// It suspends the bus, and resumes it 400 ms later.
    SuspendAndResume,
}

/// The results of measurement `n`.
fn measured(n: u8, then: Then) -> Vec<u8> {
    let config = Config::new(atmega32u4::device()).fuses(&[0xFF, 0xD9, 0xFB]).skip_start_up();
    let mut mcu: Standalone = on_16_mhz(config, ["XTAL1", "XTAL2"]);
    mcu.load(&elf_parse(&std::fs::read(ELF).unwrap(), EM_AVR).unwrap()).unwrap();
    // The measurements are of what the documents warn of.
    mcu.sim.allow(FindingKind::UndefinedRegister);
    mcu.sim.allow(FindingKind::ClockStopped);
    let pins = Pins { dp: mcu.pad("DP").unwrap(), dm: mcu.pad("DM").unwrap() };
    let vbus = mcu.pad("VBUS").unwrap();
    let mut socket = mcu.sim.component_build("J1", None).on(mcu.rails);
    let supply = socket.driver_add(vbus, Electrical::PLACEHOLDER);
    socket.drive(supply, Drive::High);
    let mut host = host_on(&mut socket, pins);
    let task = socket.spawn(move |cx| async move {
        // The firmware first stays detached for 300 ms.
        cx.until(Time::from_ms(310)).await;
        let mut control = host.enumerate(5).await.unwrap().control;
        host.configuration_set(&mut control, 1).await.unwrap();
        if n == 4 {
            // Its data comes only once the firmware has tried to read it.
            host.setup(&mut control, [0x40, 3, 0, 0, 0, 0, 7, 0]).await.unwrap();
            cx.delay(Time::from_us(100)).await;
            host.out(&mut control, &DATA).await.unwrap();
            control.toggle = DataPid::Data1;
            while host.r#in(&mut control).await.is_err() {}
        } else {
            let request = [0x40, 1, n, 0, 0, 0, 0, 0];
            host.control_write(&mut control, request, &[]).await.unwrap();
        }
        match then {
            // Measurement 2 waits for 2 ms for a start-of-frame packet.
            Then::Read => cx.delay(Time::from_us(2500)).await,
            Then::Suspend => {
                host.suspend().await;
                host.resumed().await;
            }
            Then::SuspendAndResume => {
                host.suspend().await;
                cx.delay(Time::from_ms(400)).await;
                host.resume().await;
            }
        }
        let results = host.control_read(&mut control, [0xC0, 2, 0, 0, 0, 0, 0, 4]).await;
        cx.stop();
        results.unwrap()
    });
    assert_eq!(mcu.run_until(Time::from_secs(2)).unwrap(), Stop::Requested);
    mcu.sim.result_take(&task).expect("the script has ended")
}

/// The log's entries from step `from` on: UDINT, UDCON and PLLCSR, and the time
/// since the first of them in units of 0.1 ms.
fn log(results: &[u8], from: u8) -> Vec<(u32, [u8; 3])> {
    let entries = results.chunks(8).filter(|entry| entry[3] >= from);
    let entries: Vec<_> =
        entries.map(|e| (u32::from_le_bytes([e[0], e[1], e[2], 0]), [e[4], e[5], e[6]])).collect();
    let start = entries[0].0;
    entries.into_iter().map(|(at, registers)| ((at - start + 12) / 25, registers)).collect()
}

/// UEINTX of endpoint 0 once it is configured, then UENUM and UEINTX of
/// endpoint 4 before FRZCLK is set and after. UENUM does not take 1 and 3: it,
/// UECFG0X, UECFG1X, UECONX and UEINTX stay those of endpoint 4.
#[test]
fn the_endpoints_registers_with_frzclk_set_are_as_measured() {
    let selected = [0x04, 0x81, 0x36, 0x01, 0xA1];
    let mut expected = vec![0x01, 0x04, 0xA1, 0x04, 0xA1];
    expected.extend([selected, selected].concat());
    expected.extend([0x04, 0x81, 0xA1]);
    assert_eq!(measured(2, Then::Read), expected);
}

/// UEINTX, UESTA0X, UESTA1X and the byte count before KILLBK, after it and 100
/// µs later: with nothing written, with three bytes written, and with a bank
/// handed over.
#[test]
fn killbk_is_as_measured() {
    let expected = [
        [[0xA1, 0x80, 0, 0], [0xA0, 0x80, 0, 0], [0xA0, 0x80, 0, 0]],
        [[0xA1, 0x80, 0, 3], [0xA1, 0x80, 0, 3], [0xA1, 0x80, 0, 3]],
        [[0xA1, 0x81, 1, 0], [0xA1, 0x80, 0, 0], [0xA1, 0x80, 0, 0]],
    ];
    assert_eq!(measured(3, Then::Read), expected.concat().concat());
}

/// The data stage's bytes, read before the host has sent them, which gives
/// nothing that means something, and once RXOUTI is set, which gives all of
/// them.
#[test]
fn data_that_comes_after_an_early_read_is_as_measured() {
    let results = measured(4, Then::Read);
    // After the early reads: UEINTX, whose NAKOUTI depends on when the host
    // asks, and the byte count.
    assert_eq!((results[14] & 0x0C, results[15]), (0, 0));
    assert_eq!((results[16] & 0x04, results[17]), (0x04, 7));
    assert_eq!(results[18..25], DATA);
}

/// RMWKUP is set with SUSPI set, with it cleared, and after what Arduino's
/// `USB_ClockEnable` does. The board set UPRSMI and WAKEUPI 2.0 ms later, and
/// cleared RMWKUP after another 4.36 ms. When EORSMI comes is up to the host.
#[test]
fn a_remote_wake_up_is_as_measured() {
    for (n, suspi) in [(17, 1), (18, 0), (19, 0)] {
        let log = log(&measured(n, Then::Suspend), 5);
        let expected = [(0, [suspi, 2, 0x13]), (20, [0x50, 2, 0x13]), (64, [0x50, 0, 0x13])];
        assert_eq!(log[..3], expected, "{n}");
        assert_eq!(log[3].1, [0x70, 0, 0x13], "{n}");
    }
}

/// RMWKUP is set with FRZCLK set. The board signalled 2.0 ms after FRZCLK was
/// cleared, 50 ms later.
#[test]
fn a_remote_wake_up_with_frzclk_set_is_as_measured() {
    let log = log(&measured(20, Then::Suspend), 6);
    let expected = [(0, [1, 2, 0x13]), (20, [0x50, 2, 0x13]), (64, [0x50, 0, 0x13])];
    assert_eq!(log[..3], expected);
}

/// USBSTA and USBINT with OTGPADE set, twice after it is cleared, 1 ms apart,
/// once VBUSTI is cleared, and twice after OTGPADE is set again.
#[test]
fn usbsta_with_the_vbus_pad_off_is_as_measured() {
    let expected = [[3, 0], [2, 1], [2, 1], [2, 0], [3, 1], [3, 1]];
    assert_eq!(measured(5, Then::Read), expected.concat());
}

/// RMWKUP is set before the host suspends the bus. It stays set and does
/// nothing, until the host resumes the bus and after.
#[test]
fn a_remote_wake_up_that_comes_too_early_is_as_measured() {
    let log = log(&measured(27, Then::SuspendAndResume), 1);
    let flags: Vec<_> = log.iter().map(|entry| entry.1).collect();
    let suspend = flags.iter().position(|registers| registers[0] == 1).unwrap();
    let after: Vec<_> = flags[suspend..].iter().filter(|registers| registers[0] != 1).collect();
    assert_eq!(after, [&[0x10, 2, 0x13], &[0x30, 2, 0x13]]);
}

/// In power-down mode with FRZCLK set the host's resume wakes the chip, with
/// WAKEUPI set, with the PLL stopped and with it on. Step 6 would be a wake-up
/// by the watchdog.
#[test]
fn waking_from_power_down_by_the_host_is_as_measured() {
    for (n, pllcsr) in [(24, 0x10), (25, 0x13)] {
        let results = measured(n, Then::SuspendAndResume);
        assert_eq!(log(&results, 5)[0].1, [0x10, 0, pllcsr], "{n}");
        assert!(results.chunks(8).all(|entry| entry[3] != 6), "{n}: woken by the watchdog");
    }
}

/// The watchdog wakes the chip on a bus that stays suspended, with the PLL left
/// on and FRZCLK clear. PLOCK is set at once then, and SUSPI, which the
/// firmware has cleared, stays clear.
#[test]
fn waking_from_power_down_by_the_watchdog_is_as_measured() {
    let log = log(&measured(22, Then::SuspendAndResume), 6);
    let flags: Vec<_> = log.iter().map(|entry| entry.1).collect();
    assert_eq!(flags, [[0, 0, 0x13], [0x10, 0, 0x13], [0x30, 0, 0x13]]);
}
