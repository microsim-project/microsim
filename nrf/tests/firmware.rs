//! Firmware written with Nordic's nrfx, whose start-up code and drivers run
//! unchanged. `firmware/build.sh` builds it.

use microsim_core::chip::MachineBuilder;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Sim, State, Time};
use microsim_core::units::Voltage;
use microsim_devices::serial::{Frame, SerialPort};
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_nrf::nrf52840::{Config, Mcu, Standalone, Stop, device};
use microsim_proto::usb::transaction::{Endpoint, Failure};

use crate::chip::{bench, crystal_place, level, usb_host, wait};
use crate::comp::{hold, move_to};
use crate::qspi;
use crate::two_wire::{eeprom_place, pull_up_place};

/// The chip on a XIAO nRF52840, as far as the firmware needs it: with both
/// crystals.
fn xiao(elf: &[u8], celsius: f64) -> Standalone {
    xiao_wired(elf, celsius, [])
}

/// Such a chip, with a wire between the pads of each pair.
fn xiao_wired<const N: usize>(elf: &[u8], celsius: f64, wires: [[&str; 2]; N]) -> Standalone {
    let config = Config::new(device()).part("nRF52840-QIAA-F").temperature(celsius);
    let wire = |sim: &mut Sim, _, chip| {
        wires.iter().fold(chip, |chip: MachineBuilder<_>, &[from, to]| {
            let net = sim.net_add(from);
            chip.pad(from, net).pad(to, net)
        })
    };
    let mut mcu = Standalone::wired(config, wire).unwrap();
    crystal_place(&mut mcu, ["XC1", "XC2"], 32_000_000, None);
    crystal_place(&mut mcu, ["P0.00", "P0.01"], 32_768, None);
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

const LED: &str = "P0.26";

/// A serial adapter on TX and RX, that sends `bytes` after 1 ms, and what it
/// receives.
fn adapter(mcu: &mut Standalone, baud: u64, bytes: &'static [u8]) -> State<Vec<Frame>> {
    let [tx, rx] = ["P1.11", "P1.12"].map(|pad| mcu.pad(pad).unwrap());
    let rails = mcu.rails;
    let received = mcu.sim.state(Vec::new());
    let mut adapter = mcu.sim.component_build("adapter", None).on(rails);
    let mut port = SerialPort::new(&mut adapter, rx, tx, baud);
    let mut frames = received.clone();
    let cx = adapter.cx();
    adapter.spawn(|_| async move {
        cx.delay(Time::from_ms(1)).await;
        port.send(bytes).await;
        loop {
            let frame = port.receive().await;
            frames.with(|frames| frames.push(frame));
        }
    });
    received
}

/// Run until `time`. A check that fails in the firmware stops it earlier, at a
/// breakpoint.
#[track_caller]
fn runs(mcu: &mut Standalone, time: Time) {
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// What the adapter received, all of it without an error.
#[track_caller]
fn text(mcu: &mut Standalone, received: &State<Vec<Frame>>) -> String {
    let frames = mcu.sim.with_state(received, |frames| frames.clone());
    assert!(frames.iter().all(|frame| !frame.framing_error));
    String::from_utf8(frames.iter().map(|frame| frame.byte).collect()).unwrap()
}

/// `firmware/blink.c`: the start-up code applies the workarounds for the errata
/// of revision 3, the clock driver starts the LFXO, which takes 0.25 s, RTC2
/// toggles the LED at 8 Hz, and the TEMP's and the UARTE's drivers report the
/// temperature.
#[test]
fn firmware_with_nrfx_blinks_and_prints_the_temperature() {
    let mut mcu = xiao(include_bytes!("firmware/blink.elf"), -7.25);
    let received = adapter(&mut mcu, 115_200, b"");
    runs(&mut mcu, Time::from_ms(240));
    assert_eq!(level(&mcu, LED), Level::High);
    // The first tick comes 125 ms after the start of the LFXO.
    for n in 0..4 {
        let from = 250 + 125 + 125 * n;
        for (ms, before) in [(from - 1, true), (from + 1, false)] {
            runs(&mut mcu, Time::from_ms(ms));
            let on = (n % 2 == 0) != before;
            assert_eq!(level(&mcu, LED) == Level::Low, on, "at {ms} ms");
        }
    }
    runs(&mut mcu, Time::from_ms(800));
    assert_eq!(text(&mut mcu, &received), "-7.25\r\n-7.25\r\n");
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/echo.c`: the UARTE's driver receives with a buffer of a byte that
/// it changes in time, at 250 kbaud, and TIMER3 has the LED on until 100 µs
/// after the last byte.
#[test]
fn firmware_with_nrfx_echoes_in_upper_case() {
    let mut mcu = xiao(include_bytes!("firmware/echo.elf"), 25.0);
    let received = adapter(&mut mcu, 250_000, b"Hello, XIAO nRF52840!");
    // The adapter sends for 840 µs.
    runs(&mut mcu, Time::from_us(1900));
    assert_eq!(level(&mcu, LED), Level::Low);
    runs(&mut mcu, Time::from_us(2200));
    assert_eq!(level(&mcu, LED), Level::High);
    assert_eq!(text(&mut mcu, &received), "HELLO, XIAO NRF52840!");
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/spi.c`: the drivers of the SPI and of the SPIS, with 5 bytes to
/// send on either side the first time, and 8 on that of the SPIS after that.
/// Each side fills the rest with its own byte.
#[test]
fn firmware_with_nrfx_talks_over_spi() {
    let wires = [["P1.13", "P0.28"], ["P1.15", "P0.29"], ["P1.14", "P0.04"], ["P0.02", "P0.03"]];
    let mut mcu = xiao_wired(include_bytes!("firmware/spi.elf"), 25.0, wires);
    let received = adapter(&mut mcu, 1_000_000, b"");
    runs(&mut mcu, Time::from_ms(2));
    assert_eq!(text(&mut mcu, &received), "ready...\r\nHELLO---\r\nAGAIN---\r\n");
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/each.c`: the driver of the SPIM on each SPIM, with MOSI wired to
/// MISO, and that of the TIMER on each TIMER. The first writes registers that
/// only SPIM3 has to all of them, and an undocumented one for SPIM3. The second
/// writes events of six channels also to the timers that have four.
#[test]
fn firmware_with_nrfx_uses_each_spim_and_each_timer() {
    let mut mcu = xiao_wired(include_bytes!("firmware/each.elf"), 25.0, [["P1.15", "P1.14"]]);
    let received = adapter(&mut mcu, 1_000_000, b"");
    runs(&mut mcu, Time::from_ms(3));
    let spims = "SPIM0 hello\r\nSPIM1 hello\r\nSPIM2 hello\r\nSPIM3 hello\r\n";
    let timers = "TIMER0 100\r\nTIMER1 100\r\nTIMER2 100\r\nTIMER3 100\r\nTIMER4 100\r\n";
    assert_eq!(text(&mut mcu, &received), format!("{spims}{timers}"));
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/qspi.c`: the driver of the QSPI, with the flash of the XIAO
/// nRF52840 on its pins. It sends custom instructions, erases, writes and reads
/// on four lines at 32 MHz, and the CPU runs a function from the flash.
///
/// The driver takes the pins from the QSPI at each custom instruction, for
/// erratum 215. As on the board, nothing holds CS# meanwhile.
#[test]
fn firmware_with_nrfx_uses_the_flash_through_the_qspi() {
    let mut mcu = xiao(include_bytes!("firmware/qspi.elf"), 25.0);
    let received = adapter(&mut mcu, 1_000_000, b"");
    let flash = qspi::flash_add(&mut mcu, &[0x55; 0x3000]);
    runs(&mut mcu, Time::from_ms(100));
    assert_eq!(text(&mut mcu, &received), "856015\r\nsame\r\n5050\r\nffffffff\r\n");
    let memory = flash.memory(&mut mcu.sim);
    for (address, byte) in (0..0x3000).zip(memory) {
        let is_erased = (0x1000..0x2000).contains(&address);
        assert_eq!(byte, if is_erased { 0xFF } else { 0x55 }, "{address:#x}");
    }
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/twi.c`: the TWIM's driver, which has the frequency that the
/// workaround for erratum 219 gives, with an EEPROM and with the TWIS's driver.
#[test]
fn firmware_with_nrfx_talks_over_two_wires() {
    let wires = [["P0.04", "P0.28"], ["P0.05", "P0.29"]];
    let mut mcu = xiao_wired(include_bytes!("firmware/twi.elf"), 25.0, wires);
    let received = adapter(&mut mcu, 1_000_000, b"");
    for pad in ["P0.04", "P0.05"] {
        pull_up_place(&mut mcu, pad);
    }
    eeprom_place(&mut mcu, ["P0.05", "P0.04"]);
    runs(&mut mcu, Time::from_ms(10));
    assert_eq!(text(&mut mcu, &received), "21222324\r\ncafef00d\r\nHELLO\r\nnobody at 23\r\n");
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/analog.c`: the SAADC's driver calibrates, converts two inputs once
/// and one of them with the SAADC's timer, and the PWM's driver plays a
/// sequence in a loop.
#[test]
fn firmware_with_nrfx_measures_and_dims_the_led() {
    let mut mcu = xiao(include_bytes!("firmware/analog.elf"), 25.0);
    let received = adapter(&mut mcu, 1_000_000, b"");
    let (input, gnd) = (mcu.pad("P0.02").unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(input, gnd, Voltage::from_mv(750));
    runs(&mut mcu, Time::from_ms(5));
    assert_eq!(text(&mut mcu, &received), "750\r\n3000\r\n750\r\n");
    // The LED is on for a quarter of each millisecond.
    let mut on = 0;
    for n in 0..400 {
        runs(&mut mcu, Time::from_ms(5) + Time::from_us(10 * n));
        on += u32::from(level(&mcu, LED) == Level::Low);
    }
    assert_eq!(on, 100);
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/threshold.c`: the COMP's driver compares one input and then
/// another, with 0.9 V on the way up and 0.6 V on the way down.
#[test]
fn firmware_with_nrfx_switches_the_led_at_a_threshold() {
    let mut mcu = xiao(include_bytes!("firmware/threshold.elf"), 25.0);
    let received = adapter(&mut mcu, 1_000_000, b"");
    let inputs = ["P0.03", "P0.28"].map(|pad| hold(&mut mcu, pad, 0));
    runs(&mut mcu, Time::from_ms(1));
    for input in [inputs[0], inputs[0], inputs[1]] {
        for (millivolts, led) in
            [(850, Level::High), (950, Level::Low), (650, Level::Low), (550, Level::High)]
        {
            move_to(&mut mcu, input, millivolts);
            wait(&mut mcu, Time::from_us(100));
            assert_eq!(level(&mcu, LED), led, "{millivolts} mV");
        }
    }
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(text(&mut mcu, &received), "3 3\r\n");
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/knob.c`: the QDEC's driver follows an encoder, and the LPCOMP's
/// wakes the chip from System OFF.
#[test]
fn firmware_with_nrfx_reads_a_knob_and_sleeps_until_a_voltage_rises() {
    let mut mcu = xiao(include_bytes!("firmware/knob.elf"), 25.0);
    let received = adapter(&mut mcu, 1_000_000, b"");
    let input = hold(&mut mcu, "P0.03", 1400);
    let phases = ["P1.13", "P1.14"].map(|pad| bench(&mut mcu, pad));
    phases.iter().for_each(|&phase| mcu.sim.drive(phase, Drive::Low));
    runs(&mut mcu, Time::from_ms(5));
    // Each step, forwards and then backwards, lasts longer than a report.
    let forwards = [[false, false], [false, true], [true, true], [true, false]];
    for place in [1, 2, 1, 0, -1, -2, -3, -4_i32] {
        for (phase, high) in phases.into_iter().zip(forwards[place.rem_euclid(4) as usize]) {
            mcu.sim.drive(phase, if high { Drive::High } else { Drive::Low });
        }
        wait(&mut mcu, Time::from_ms(3));
    }
    let places = "P\r\n1\r\n2\r\n1\r\n0\r\n-1\r\n-2\r\n-3\r\n-4\r\n";
    wait(&mut mcu, Time::from_ms(20));
    assert_eq!(text(&mut mcu, &received), places);

    move_to(&mut mcu, input, 1600);
    wait(&mut mcu, Time::from_ms(5));
    assert_eq!(text(&mut mcu, &received), places.to_owned() + "A\r\n");
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/usb.c`: the USBD's driver enumerates as a device of a vendor's,
/// and sends back each packet that it gets on a bulk endpoint.
#[test]
fn firmware_with_nrfx_echoes_bulk_packets_over_usb() {
    let mut mcu = xiao(include_bytes!("firmware/usb.elf"), 25.0);
    let (mut host, _) = usb_host(&mut mcu);
    let mut script = mcu.sim.component_build("the host's script", None);
    let done = script.spawn(|cx| async move {
        cx.delay(Time::from_ms(5)).await;
        let mut found = host.enumerate(9).await.unwrap();
        host.configuration_set(&mut found.control, 1).await.unwrap();
        let mut out = Endpoint::new(9, 1);
        let mut back = Endpoint::new(9, 1);
        let mut echoes = Vec::new();
        for length in [64, 1, 7, 0, 64] {
            let data: Vec<u8> = (0..length).map(|n| 3 * n + length).collect();
            while host.out(&mut out, &data).await == Err(Failure::Nak) {}
            let echo = loop {
                match host.r#in(&mut back).await {
                    Err(Failure::Nak) => {}
                    echo => break echo.unwrap(),
                }
            };
            echoes.push(echo == data);
        }
        (found.strings, echoes)
    });
    runs(&mut mcu, Time::from_ms(200));
    let (strings, echoes) = mcu.sim.result_take(&done).expect("the host is done");
    assert_eq!([&strings[&1][..], &strings[&2]], ["nrf", "Echo"]);
    assert_eq!(echoes, [true; 5]);
    assert_eq!(level(&mcu, LED), Level::Low);
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/serial/serial.c`: TinyUSB's driver echoes on a serial port,
/// enumerates, sleeps with the bus, and wakes the host with a button, twice.
#[test]
fn firmware_with_tinyusb_is_a_serial_port_that_wakes_the_host() {
    let mut mcu = xiao(include_bytes!("firmware/serial.elf"), 25.0);
    let button = bench(&mut mcu, "P1.11");
    let (mut host, _) = usb_host(&mut mcu);
    let mut script = mcu.sim.component_build("the host's script", None);
    let mut port = AcmPort::new(&mut script, &host);
    let task = script.spawn(|cx| async move {
        cx.delay(Time::from_ms(5)).await;
        let mut texts = Vec::new();
        let mut names = Vec::new();
        for text in ["hello, usb! ".repeat(12), "and again".to_owned()] {
            let mut found = host.enumerate(5).await.unwrap();
            port.open(&found, LineCoding::new(115_200)).await.unwrap();
            port.send(text.as_bytes()).await;
            texts.push(port.bytes_receive(text.len()).await);
            port.close().await.unwrap();
            // SET_FEATURE(DEVICE_REMOTE_WAKEUP) (USB 2.0 section 9.4.9).
            let request = [0x00, 0x03, 1, 0, 0, 0, 0, 0];
            host.control_write(&mut found.control, request, &[]).await.unwrap();
            host.suspend().await;
            cx.delay(Time::from_ms(10)).await;
            host.resumed().await;
            // TinyUSB sees the end of the suspend by the next frame.
            cx.delay(Time::from_ms(10)).await;
            names.push((found.device.vendor, found.device.product, found.strings[&2].clone()));
        }
        (names, texts)
    });
    wait(&mut mcu, Time::from_ms(1));
    for _ in 0..2 {
        assert_eq!(level(&mcu, LED), Level::Low);
        while level(&mcu, LED) == Level::Low {
            wait(&mut mcu, Time::from_ms(1));
        }
        wait(&mut mcu, Time::from_ms(20));
        assert_eq!(level(&mcu, LED), Level::High);
        mcu.sim.drive(button, Drive::Low);
        wait(&mut mcu, Time::from_ms(40));
        mcu.sim.drive(button, Drive::HighZ);
    }
    let (names, texts) = mcu.sim.result_take(&task).expect("the host is done");
    let name = (0xCAFE, 0x5284, "nRF52840 serial port".to_owned());
    assert_eq!(names, [name.clone(), name]);
    assert_eq!(texts, ["HELLO, USB! ".repeat(12).as_bytes(), b"AND AGAIN"]);
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/guard.c`: the WDT's driver has the chip reset 5 ms after the last
/// reload, and the firmware reads why. The RNG's driver gets other bytes each
/// time.
#[test]
fn firmware_with_nrfx_is_reset_by_the_watchdog() {
    let mut mcu = xiao(include_bytes!("firmware/guard.elf"), 25.0);
    let received = adapter(&mut mcu, 1_000_000, b"");
    let alive = bench(&mut mcu, "P1.15");
    mcu.sim.drive(alive, Drive::High);
    runs(&mut mcu, Time::from_ms(20));
    let first = text(&mut mcu, &received);
    assert_eq!((&first[..2], first.len()), ("P ", 12));

    mcu.sim.drive(alive, Drive::Low);
    runs(&mut mcu, Time::from_ms(24));
    assert_eq!(text(&mut mcu, &received), first);
    mcu.sim.drive(alive, Drive::High);
    runs(&mut mcu, Time::from_ms(27));
    assert_eq!(text(&mut mcu, &received), first);

    mcu.sim.drive(alive, Drive::Low);
    runs(&mut mcu, Time::from_ms(36));
    let both = text(&mut mcu, &received);
    let second = &both[12..];
    assert_eq!((&second[..2], second.len()), ("W ", 12));
    assert_ne!(first[2..], second[2..]);
    assert_eq!(mcu.sim.findings(), []);
}

/// `firmware/ping.c` on two chips: nrfx's functions set the RADIO up as for
/// Bluetooth Low Energy, its shortcuts and TIFS go from each packet to the
/// answer, and the RSSI is the power of the other chip less what is lost on the
/// way.
#[test]
fn two_chips_with_nrfx_play_ping_pong() {
    let elf = include_bytes!("firmware/ping.elf");
    let mut mcu = xiao(elf, 25.0);
    let role = bench(&mut mcu, "P0.02");
    mcu.sim.drive(role, Drive::Low);
    let received = adapter(&mut mcu, 1_000_000, b"");

    let config = Config::new(device()).part("nRF52840-QIAA-F");
    let other = Mcu::builder("U2", config).rails(mcu.rails).load(&elf_parse(elf, EM_ARM).unwrap());
    let other = other.build(&mut mcu.sim).unwrap();
    let first = std::mem::replace(&mut mcu.id, other);
    crystal_place(&mut mcu, ["XC1", "XC2"], 32_000_000, None);
    mcu.id = first;
    let [one, two] = [first, other].map(|id| mcu.sim.component_of(id.device()));
    mcu.sim.air_loss_set(one, two, 61);

    runs(&mut mcu, Time::from_ms(50));
    let expected: String = (0..20).map(|n| format!("{} 69\n", 2 * n + 1)).collect();
    assert_eq!(text(&mut mcu, &received), expected);
    assert_eq!(mcu.sim.findings(), []);
    let sent = mcu.sim.air().transmissions();
    assert_eq!(sent.len(), 40);
    for pair in sent.chunks(2) {
        let [ping, pong] = pair else { panic!("each has an answer") };
        assert_eq!([ping.from, pong.from], [one, two]);
        assert_eq!(pong.runs[0].start - ping.runs[0].end, Time::from_us(150));
    }
}
