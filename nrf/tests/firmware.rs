//! Firmware written with Nordic's nrfx, whose start-up code and drivers run
//! unchanged. `firmware/build.sh` builds it.

use microsim_core::sim::net::Level;
use microsim_core::sim::{State, Time};
use microsim_devices::serial::{Frame, SerialPort};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_nrf::nrf52840::{Config, Standalone, Stop, device};

use crate::chip::{crystal_place, level};

/// The chip on a XIAO nRF52840, as far as the firmware needs it: with both
/// crystals.
///
/// The words of the FICR that no document has are those from which nrfx tells
/// an nRF52840 of revision 3.
fn xiao(elf: &[u8], celsius: f64) -> Standalone {
    let config = Config::new(device()).part("nRF52840-QIAA-F").temperature(celsius);
    let config = config.ficr_word(0x130, 8).ficr_word(0x134, 3);
    let mut mcu = Standalone::new(config).unwrap();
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
