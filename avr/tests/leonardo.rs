//! Firmware of the Arduino Leonardo's ATmega32U4 on a USB host's bus,
//! `tests/firmware/leonardo`: its boot loader Caterina, and two of LUFA's
//! demos.

use std::collections::BTreeMap;

use microsim_avr::atmega32u4;
use microsim_avr::mega::{Config, Standalone};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, Fault, Finding, FindingKind, PeripheralFault};
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_devices::usb::{Enumerated, Host};
use microsim_loader::{EM_AVR, parse_elf};
use microsim_proto::usb::Pins;
use microsim_proto::usb::transaction::Endpoint;

use crate::crystal::on_16_mhz;
use crate::usb_device::host_on;

/// A firmware and the fuses it runs with.
struct Firmware {
    elf: &'static str,
    /// The high fuse byte. With BOOTRST programmed the chip starts in its boot
    /// section (Atmel-7766J tables 27-5 and 28-4).
    high_fuse: u8,
}

const CATERINA: Firmware = Firmware {
    elf: concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/caterina.elf"),
    high_fuse: 0xD8,
};

const KEYBOARD: Firmware = Firmware {
    elf: concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/lufa-keyboard.elf"),
    high_fuse: 0xD9,
};

const VIRTUAL_SERIAL: Firmware = Firmware {
    elf: concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/lufa-virtual-serial.elf"),
    high_fuse: 0xD9,
};

/// What is around the chip.
struct Bench {
    cx: TaskCx,
    host: Host,
    /// The host's driver of the device's serial port.
    usb: AcmPort,
    /// The demos' joystick switch "up", which pulls PB1 low.
    up: DriverId,
    /// PF4 to PF7, which light the demos' LEDs 1 to 4.
    leds: [NetId; 4],
    /// PB5, which the test's sketch drives high.
    pb5: NetId,
}

impl Bench {
    /// Enumerate the device and open its serial port.
    async fn open(&mut self) {
        let device = self.host.enumerate(5).await.unwrap();
        self.usb.open(&device, LineCoding::new(115_200)).await.unwrap();
    }

    /// Send the boot loader `command` and take `count` bytes in answer.
    async fn ask(&mut self, command: &[u8], count: usize) -> Vec<u8> {
        self.usb.send(command).await;
        self.usb.receive_bytes(count).await
    }
}

/// The fault that a run stops with where the chip faults with `fault`.
fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some("ATmega32U4".into()) };
    Fault::Component { component, fault }
}

/// A chip with `firmware`, and a crystal.
fn build(firmware: &Firmware) -> Standalone {
    let config = Config::new(atmega32u4::device()).fuses(&[0xFF, firmware.high_fuse, 0xFB]);
    let mut mcu: Standalone = on_16_mhz(config.skip_start_up(), ["XTAL1", "XTAL2"]);
    mcu.load(&parse_elf(&std::fs::read(firmware.elf).unwrap(), EM_AVR).unwrap()).unwrap();
    // LUFA's main loops use the endpoints' registers while the bus is
    // suspended, with the USB controller's clock frozen.
    mcu.sim.allow(FindingKind::UndefinedRegister);
    mcu
}

/// Run `mcu` for as long as `script` does, which starts once the device has
/// attached. Returns what the script does, and whether the run faulted.
fn run_on<T: Send + 'static, F: Future<Output = T> + Send + 'static>(
    mcu: &mut Standalone,
    script: impl FnOnce(Bench) -> F + Send + 'static,
) -> (Option<T>, Result<(), Fault>) {
    let pins = Pins { dp: mcu.pad("DP").unwrap(), dm: mcu.pad("DM").unwrap() };
    let [vbus, pb1, pb5] = ["VBUS", "PB1", "PB5"].map(|pad| mcu.pad(pad).unwrap());
    let leds = ["PF4", "PF5", "PF6", "PF7"].map(|pad| mcu.pad(pad).unwrap());
    let mut socket = mcu.sim.build_component("J1", None).on(mcu.rails);
    let supply = socket.add_driver(vbus, Electrical::PLACEHOLDER);
    socket.drive(supply, Drive::High);
    let up = socket.add_driver(pb1, Electrical::PLACEHOLDER);
    let host = host_on(&mut socket, pins);
    let usb = AcmPort::new(&mut socket, &host);
    let task = socket.spawn(move |cx| async move {
        cx.until(Time::from_ms(20)).await;
        let result = script(Bench { cx, host, usb, up, leds, pb5 }).await;
        cx.stop();
        result
    });
    let ran = mcu.run_until(Time::from_secs(1)).map(|stop| assert_eq!(stop, Stop::Requested));
    (mcu.sim.take_result(&task), ran)
}

/// Run `firmware` for as long as `script` does. Returns what that does, and
/// what the simulation found.
fn run<T: Send + 'static, F: Future<Output = T> + Send + 'static>(
    firmware: &Firmware,
    script: impl FnOnce(Bench) -> F + Send + 'static,
) -> Result<(T, Vec<Finding>), Fault> {
    let mut mcu = build(firmware);
    let (result, ran) = run_on(&mut mcu, script);
    ran?;
    Ok((result.expect("the script has ended"), mcu.sim.findings().to_vec()))
}

/// The strings of a device's manufacturer and product.
fn strings(manufacturer: &str, product: &str) -> BTreeMap<u8, String> {
    [(1, manufacturer.to_owned()), (2, product.to_owned())].into()
}

/// The product is string 1 and the manufacturer string 2, against LUFA's use.
/// The names are those of a board that is not Arduino's.
#[test]
fn a_host_enumerates_caterina() {
    let (found, _) = run(&CATERINA, |mut b| async move { b.host.enumerate(5).await }).unwrap();
    let found = found.unwrap();
    assert_eq!((found.device.vendor, found.device.product), (0x1209, 0x0001));
    assert_eq!(found.strings, strings("USB IO board    ", "Unknown    "));
}

/// Until the host resets the bus it is suspended, and LUFA freezes the USB
/// controller's clock. Caterina's main loop then goes on to select an endpoint
/// and to read UEINTX, which Atmel-7766J section 21.7.3 does not list among the
/// registers that are accessible.
#[test]
fn caterina_uses_the_endpoints_while_their_clock_is_frozen() {
    let (_, findings) = run(&CATERINA, |_| async {}).unwrap();
    let frozen = "UENUM to UEINT while the USB controller's clock is frozen (USBCON FRZCLK)";
    assert!(!findings.is_empty());
    assert!(findings.iter().all(|f| f.by == frozen), "{findings:?}");
}

/// AVR109 section 2: the boot loader's commands. The signature comes last byte
/// first, and is 1E 95 87 (Atmel-7766J table 28-6).
#[test]
fn caterina_answers_avr109_commands_over_usb() {
    let ask = |mut b: Bench| async move {
        b.open().await;
        let mut answers = Vec::new();
        for (command, count) in [("S", 7), ("s", 3), ("F", 1), ("N", 1), ("Q", 1), ("b", 3)] {
            answers.push(b.ask(command.as_bytes(), count).await);
        }
        answers
    };
    let (answers, _) = run(&CATERINA, ask).unwrap();
    let expected: [&[u8]; 6] =
        [b"CATERIN", &[0x87, 0x95, 0x1E], &[0xFF], &[0xD8], &[0xFB], &[b'Y', 0, 128]];
    assert_eq!(answers, expected);
}

/// A page of flash with a program that drives PB5 high, and then a pattern.
fn sketch() -> Vec<u8> {
    // sbi DDRB, 5. sbi PORTB, 5. rjmp to itself.
    let mut page: Vec<u8> = [0x9A25_u16, 0x9A2D, 0xCFFF].map(u16::to_le_bytes).concat();
    page.extend((6..128).map(|n| n ^ 0xA5));
    page
}

/// Caterina's handler of TIMER1_COMPA reads the first word of the flash each
/// millisecond, to see whether there is a sketch. The command to write a page
/// leaves RWWSB set, and turns the interrupt on again. Atmel-7766J section
/// 27.3.1: "the RWWSB must be cleared by software before reading code located
/// in the RWW section", without saying what the read gives.
#[test]
fn caterina_writes_a_page_and_then_reads_the_closed_rww_section() {
    let upload = |mut b: Bench| async move {
        b.open().await;
        assert_eq!(b.ask(&[b'A', 0, 0], 1).await, b"\r");
        b.usb.send(&[b'B', 0, 128, b'F']).await;
        assert_eq!(b.ask(&sketch(), 1).await, b"\r");
        b.cx.delay(Time::from_ms(2)).await;
    };
    let mut mcu = build(&CATERINA);
    let (_, ran) = run_on(&mut mcu, upload);
    let what = "a read of the Read-While-Write section while RWWSB is set";
    assert_eq!(ran, Err(in_u1(ComponentFault::Undefined { what })));
    let page = (0..64).flat_map(|word| mcu.mem.flash_word(word).unwrap().to_le_bytes());
    assert_eq!(page.collect::<Vec<_>>(), sketch());
}

/// After a reset from the button Caterina stays, although there is a sketch,
/// and starts it 500 ms after the command to leave.
#[test]
fn caterina_reads_back_a_sketch_and_starts_it() {
    let read_and_leave = |mut b: Bench| async move {
        b.open().await;
        assert_eq!(b.ask(&[b'A', 0, 0], 1).await, b"\r");
        let read = b.ask(&[b'g', 0, 128, b'F'], 128).await;
        assert_eq!(b.ask(b"E", 1).await, b"\r");
        b.usb.close().await.unwrap();
        b.cx.delay(Time::from_ms(490)).await;
        let before = b.cx.level(b.pb5);
        b.cx.delay(Time::from_ms(20)).await;
        (read, before, b.cx.level(b.pb5))
    };
    let mut mcu = build(&CATERINA);
    mcu.mem.load_flash(0, &sketch()).unwrap();
    // The boot loader detaches, and the test's host has no pull-down on D+.
    mcu.sim.allow(FindingKind::FloatingInput);
    let reset = mcu.pad("RESET").unwrap();
    let mut button = mcu.sim.build_component("SW1", None).on(mcu.rails);
    let contact = button.add_driver(reset, Electrical::PLACEHOLDER);
    button.drive(contact, Drive::Low);
    button.spawn(move |cx| async move {
        cx.delay(Time::from_ms(1)).await;
        cx.drive(contact, Drive::HighZ);
    });
    let (result, ran) = run_on(&mut mcu, read_and_leave);
    ran.unwrap();
    let (read, before, after) = result.unwrap();
    assert_eq!(read, sketch());
    assert_ne!(before, Level::High);
    assert_eq!(after, Level::High);
}

/// At power-on Caterina starts a sketch at once.
#[test]
fn caterina_starts_a_sketch_at_power_on() {
    let mut mcu = build(&CATERINA);
    mcu.mem.load_flash(0, &sketch()).unwrap();
    let (level, ran) = run_on(&mut mcu, |b| async move { b.cx.level(b.pb5) });
    ran.unwrap();
    assert_eq!(level, Some(Level::High));
}

/// HID 1.11 appendix B.1: the boot keyboard's report has the modifiers, a
/// reserved byte and six key codes, and the output report the LEDs. The demo
/// types a capital A as the joystick goes up: left shift is bit 1, and A is
/// key code 4 (HID Usage Tables section 10).
#[test]
fn lufas_keyboard_types_and_takes_the_leds() {
    let use_it = |mut b: Bench| async move {
        let mut device = b.host.enumerate(5).await.unwrap();
        b.host.set_configuration(&mut device.control, 1).await.unwrap();
        b.cx.drive(b.up, Drive::Low);
        let mut reports = Endpoint { max_packet: 8, ..Endpoint::new(5, 1) };
        let report = b.host.interrupt_in(&mut reports, 8).await.unwrap();
        // SET_REPORT (HID 1.11 section 7.2.2) of output report 0 to
        // interface 0, with caps lock on.
        let set_report = [0x21, 9, 0, 2, 0, 0, 1, 0];
        b.host.control_write(&mut device.control, set_report, &[1 << 1]).await.unwrap();
        b.cx.delay(Time::from_ms(1)).await;
        (device.device.product, device.strings, report, b.leds.map(|led| b.cx.level(led)))
    };
    let ((product, names, report, leds), _) = run(&KEYBOARD, use_it).unwrap();
    assert_eq!((product, names), (0x2042, strings("Dean Camera", "LUFA Keyboard Demo")));
    assert_eq!(report, [1 << 1, 0, 4, 0, 0, 0, 0, 0]);
    assert_eq!(leds, [Level::Low, Level::Low, Level::High, Level::Low]);
}

/// LUFA reads the chip's unique serial number at 0x0E to 0x17 of the signature
/// row, also on the ATmega32U4, for which Atmel-7766J table 27-6 has these
/// addresses "reserved for future use".
#[test]
fn lufas_virtual_serial_port_reads_an_undocumented_serial_number() {
    let result = run(&VIRTUAL_SERIAL, |mut b| async move { b.host.enumerate(5).await });
    let what = "a read of a reserved address of the fuses, lock bits or signature";
    let fault = in_u1(ComponentFault::Undefined { what });
    assert_eq!(result.err(), Some(fault));
}

/// The CDC driver of LUFA 111009 reads SET_LINE_CODING's data as soon as it has
/// cleared RXSTPI, without waiting for RXOUTI, and so before the host has sent
/// it. LUFA 120730 waits. The host does not ask for the strings, of which the
/// serial number faults.
#[test]
fn lufas_virtual_serial_port_reads_the_line_coding_before_it_has_come() {
    let open = |mut b: Bench| async move {
        b.host.reset().await;
        let mut control = Endpoint { max_packet: 8, ..Endpoint::new(0, 0) };
        b.host.set_address(&mut control, 5).await.unwrap();
        let device = b.host.device_descriptor(&mut control).await.unwrap();
        let configurations = vec![b.host.configuration_descriptor(&mut control, 0).await.unwrap()];
        let strings = BTreeMap::new();
        let device = Enumerated { control, device, configurations, language: None, strings };
        b.usb.open(&device, LineCoding::new(115_200)).await
    };
    let what = "reading UEDATX with no data in the USB endpoint's bank (UEINTX RWAL)";
    let fault = PeripheralFault::Undefined { what };
    let fault = ComponentFault::Peripheral { peripheral: "USB_DEVICE".into(), fault };
    assert_eq!(run(&VIRTUAL_SERIAL, open).err(), Some(in_u1(fault)));
}
