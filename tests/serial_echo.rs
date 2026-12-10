//! A test written from outside: firmware built from C, a serial port
//! attached to the chip's pins, and a script that talks to it.
//!
//! `tests/firmware/echo.c` replies to every byte with its upper-case form.
//! It sets UBRR0 = 25, so a bit is 16 * 26 = 416 CPU cycles, or exactly
//! 26 us at 16 MHz: 38461.5 Bd, where the port on the bench uses 38400 Bd.

use microsim::avr::atmega328p::{Standalone, Stop, UsartKind};
use microsim::devices::serial::{Frame, SerialPort};
use microsim::loader::{EM_AVR, parse_elf};
use microsim::sim::Time;
use microsim::sim::net::Level;

const KINDS: [UsartKind; 2] = [UsartKind::StateMachine, UsartKind::Async];
const FIRMWARE_BIT: Time = Time::from_us(26);

/// The chip running the echo firmware, and a serial port wired to its
/// USART pins.
fn bench(usart: UsartKind, baud: u64) -> (Standalone, SerialPort) {
    let elf = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/echo.elf")).unwrap();
    let mut mcu = Standalone::with_usart(16_000_000, usart);
    mcu.load(&parse_elf(&elf, EM_AVR).unwrap()).unwrap();
    let (rxd, txd) = (mcu.pin("PD0").unwrap(), mcu.pin("PD1").unwrap());
    let port = SerialPort::new(&mut mcu.sim, rxd, txd, baud);
    (mcu, port)
}

#[test]
fn the_firmware_answers_in_upper_case() {
    for usart in KINDS {
        let (mut mcu, mut port) = bench(usart, 38_400);
        let cx = mcu.sim.cx();
        let script = mcu.sim.spawn(|_| async move {
            // Give the firmware time to set up its USART.
            cx.delay(Time::from_ms(1)).await;
            port.send(b"Hello, world!\n").await;
            let reply = port.receive_bytes(14).await;
            cx.stop();
            (reply, cx.now())
        });

        assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested), "{usart:?}");
        let (reply, finished) = script.take().unwrap();
        assert_eq!(String::from_utf8_lossy(&reply), "HELLO, WORLD!\n", "{usart:?}");
        // Each reply follows its byte by about one frame, so the last one
        // is in a little after the fifteenth frame time: 1 ms + 3.9 ms.
        assert!(Time::from_us(4900) < finished && finished < Time::from_us(4950), "{usart:?}: {finished}");
        assert_eq!(mcu.sim.now(), finished, "the run stopped when the script said so");
    }
}

#[test]
fn the_reply_starts_within_a_bit_time_of_the_end_of_the_frame() {
    for usart in KINDS {
        let (mut mcu, mut port) = bench(usart, 38_400);
        let cx = mcu.sim.cx();
        let script = mcu.sim.spawn(|_| async move {
            cx.delay(Time::from_ms(1)).await;
            let sent = cx.now();
            port.send_byte(b'a').await;
            let reply = port.receive().await;
            cx.stop();
            (sent, reply)
        });
        assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested), "{usart:?}");
        let (sent, reply) = script.take().unwrap();
        assert_eq!((reply.byte, reply.framing_error), (b'A', false), "{usart:?}");

        // The chip's receiver has the byte when it has sampled the middle
        // of the stop bit: between 3978 and 4004 cycles after the falling
        // edge, depending on where its sample clock happens to be (248.6 to
        // 250.3 us). Waking up, the handler and its write to UDR0 take
        // about 35 cycles more (2.2 us), and the transmitter then waits for
        // the next tick of its bit clock, up to 26 us.
        let latency = reply.start - sent;
        assert!(Time::from_us(248) < latency && latency < Time::from_us(279), "{usart:?}: {latency}");

        // 'A' is 0x41: start, 1 0 0 0 0 0 1 0, stop. On the wire every bit
        // is exactly 416 CPU cycles long.
        let history = mcu.nets().history(mcu.pin("PD1").unwrap());
        let frame = &history[history.len() - 6..];
        let expected = [(0, Level::Low), (1, Level::High), (2, Level::Low), (7, Level::High), (8, Level::Low), (9, Level::High)]
            .map(|(bits, level)| (reply.start + Time::from_ps(bits * FIRMWARE_BIT.as_ps()), level));
        assert_eq!(frame, expected, "{usart:?}");
    }
}

#[test]
fn both_usart_models_put_the_same_waveform_on_the_wire() {
    let wire = |usart| {
        let (mut mcu, mut port) = bench(usart, 38_400);
        let cx = mcu.sim.cx();
        mcu.sim.spawn(|_| async move {
            cx.delay(Time::from_ms(1)).await;
            port.send(b"abc").await;
            port.receive_bytes(3).await;
            cx.stop();
        });
        mcu.run_until(Time::from_secs(1)).unwrap();
        (mcu.nets().history(mcu.pin("PD1").unwrap()).to_vec(), mcu.cycles)
    };
    let (state_machine, tasks) = (wire(KINDS[0]), wire(KINDS[1]));
    assert!(state_machine.0.len() > 15);
    assert_eq!(state_machine, tasks);
}

#[test]
fn a_port_at_the_wrong_baud_rate_gets_no_proper_answer() {
    // 10 % slow: by the end of a frame the chip samples a whole bit early.
    let (mut mcu, mut port) = bench(UsartKind::Async, 34_560);
    let cx = mcu.sim.cx();
    let script = mcu.sim.spawn(|_| async move {
        cx.delay(Time::from_ms(1)).await;
        port.send_byte(b'a').await;
        let reply = cx.within(Time::from_ms(5), port.receive()).await;
        cx.stop();
        reply
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let reply: Option<Frame> = script.take().unwrap();
    assert!(!matches!(reply, Some(Frame { byte: b'A', framing_error: false, .. })), "{reply:?}");
}

#[test]
fn a_script_whose_answer_never_comes_does_not_finish() {
    let (mut mcu, mut port) = bench(UsartKind::Async, 38_400);
    // Nothing is sent, so the firmware has nothing to answer. The chip
    // goes to sleep and nothing is left that could ever happen, which the
    // run reports long before the deadline.
    let script = mcu.sim.spawn(|_| async move { port.receive().await });
    assert_eq!(mcu.run_until(Time::from_secs(10)), Ok(Stop::Halted));
    assert!(mcu.sim.now() < Time::from_ms(1));
    assert!(!script.is_finished());
}
