//! A test written from outside: firmware built from C, a serial port
//! attached to the chip's pins, and a script that talks to it.
//!
//! `tests/firmware/echo.c` replies to every byte with its upper-case form.
//! It sets UBRR0 = 25, so a bit is 16 * 26 = 416 CPU cycles, or exactly
//! 26 us at 16 MHz: 38461.5 Bd, where the port on the bench uses 38400 Bd.

#[path = "support/crystal.rs"]
mod crystal;

use microsim_avr::atmega328p::{Config, Standalone, Stop, device};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_devices::serial::{Frame, SerialPort};
use microsim_loader::{EM_AVR, parse_elf};

const FIRMWARE_BIT: Time = Time::from_us(26);

/// The chip running the echo firmware, and a serial port wired to its
/// USART pins.
fn bench(baud: u64) -> (Standalone, SerialPort) {
    let elf =
        std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/echo.elf")).unwrap();
    let mut mcu = crystal_16mhz();
    mcu.load(&parse_elf(&elf, EM_AVR).unwrap()).unwrap();
    let (rxd, txd) = (mcu.pin("PD0").unwrap(), mcu.pin("PD1").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, baud);
    (mcu, port)
}

#[test]
fn the_firmware_answers_in_upper_case() {
    let (mut mcu, mut port) = bench(38_400);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        // Give the firmware time to set up its USART.
        cx.delay(Time::from_ms(1)).await;
        port.send(b"Hello, world!\n").await;
        let reply = port.receive_bytes(14).await;
        cx.stop();
        (reply, cx.now())
    });

    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let (reply, finished) = mcu.sim.take_result(&script).unwrap();
    assert_eq!(String::from_utf8_lossy(&reply), "HELLO, WORLD!\n");
    // Each reply follows its byte by about one frame, so the last one
    // is in a little after the fifteenth frame time: 1 ms + 3.9 ms.
    assert!(Time::from_us(4900) < finished && finished < Time::from_us(4950), "{finished}");
    assert_eq!(mcu.sim.now(), finished, "the run stopped when the script said so");
}

#[test]
fn the_reply_starts_within_a_bit_time_of_the_end_of_the_frame() {
    let (mut mcu, mut port) = bench(38_400);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        cx.delay(Time::from_ms(1)).await;
        let sent = cx.now();
        port.send_byte(b'a').await;
        let reply = port.receive().await;
        cx.stop();
        (sent, reply)
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let (sent, reply) = mcu.sim.take_result(&script).unwrap();
    assert_eq!((reply.byte, reply.framing_error), (b'A', false));

    // The chip's receiver has the byte when it has sampled the middle
    // of the stop bit: between 3978 and 4004 cycles after the falling
    // edge, depending on where its sample clock happens to be (248.6 to
    // 250.3 us). Waking up, the handler and its write to UDR0 take
    // about 35 cycles more (2.2 us), and the transmitter then waits for
    // the next tick of its bit clock, up to 26 us.
    let latency = reply.start - sent;
    assert!(Time::from_us(248) < latency && latency < Time::from_us(279), "{latency}");

    // 'A' is 0x41: start, 1 0 0 0 0 0 1 0, stop. On the wire every bit
    // is exactly 416 CPU cycles long.
    let history = mcu.nets().history(mcu.pin("PD1").unwrap());
    let frame = &history[history.len() - 6..];
    let expected = [
        (0, Level::Low),
        (1, Level::High),
        (2, Level::Low),
        (7, Level::High),
        (8, Level::Low),
        (9, Level::High),
    ]
    .map(|(bits, level)| (reply.start + Time::from_ps(bits * FIRMWARE_BIT.as_ps()), level));
    assert_eq!(frame, expected);
}

#[test]
fn a_port_at_the_wrong_baud_rate_gets_no_proper_answer() {
    // 10 % slow: by the end of a frame the chip samples a whole bit early.
    let (mut mcu, mut port) = bench(34_560);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        cx.delay(Time::from_ms(1)).await;
        port.send_byte(b'a').await;
        let reply = cx.within(Time::from_ms(5), port.receive()).await;
        cx.stop();
        reply
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let reply: Option<Frame> = mcu.sim.take_result(&script).unwrap();
    assert!(!matches!(reply, Some(Frame { byte: b'A', framing_error: false, .. })), "{reply:?}");
}

#[test]
fn a_script_whose_answer_never_comes_does_not_finish() {
    let (mut mcu, mut port) = bench(38_400);
    // Nothing is sent, so the firmware has nothing to answer. The chip
    // goes to sleep and nothing is left that could ever happen, which the
    // run reports long before the deadline.
    let script = mcu
        .sim
        .build_component("bench", None)
        .on(mcu.rails)
        .spawn(|_| async move { port.receive().await });
    assert_eq!(mcu.run_until(Time::from_secs(10)), Ok(Stop::Halted));
    assert!(mcu.sim.now() < Time::from_ms(1));
    assert!(!mcu.sim.is_finished(&script));
}

/// An ATmega328P on a 16 MHz crystal, undivided: the full swing crystal
/// oscillator, DS40002061B table 9-5, and CKDIV8 unprogrammed. The tests count
/// time from power-on, so it runs its first instruction then.
fn crystal_16mhz() -> Standalone {
    let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8").skip_start_up();
    crystal::on_16_mhz(config, ["PB6", "PB7"])
}
