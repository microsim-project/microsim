//! STM8S103F3 firmware echoing UART1 in upper case, from its receive
//! interrupt, with a serial adapter on PD5 and PD6. Rebuild the firmware
//! with `tests/firmware/build.sh`.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::parse_ihex;
use microsim_stm8::power::MAXIMUM;
use microsim_stm8::stm8s103::{Standalone, device};

/// At 16 MHz, UART_DIV = 0x008B makes bits of 139 cycles, 115 108 Bd.
///
/// RM0016 rev 14 section 22.3.4: the baud rate is fMASTER divided by
/// UART_DIV, and table 54 gives BRR1 = 0x08 and BRR2 = 0x0B for 115.2 kBd at
/// 16 MHz.
#[test]
fn the_firmware_echoes_in_upper_case() {
    let path = format!("{}/tests/firmware/echo.ihx", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_ihex(&std::fs::read_to_string(path).unwrap()).unwrap()).unwrap();
    let (pd5, pd6) = (mcu.pin("PD5").unwrap(), mcu.pin("PD6").unwrap());
    let mut adapter = SerialPort::new(&mut mcu.sim, pd6, pd5, 115_200);
    let cx = mcu.sim.cx();
    let session = mcu.sim.spawn(|_| async move {
        // Give the firmware time to start, after tTEMP, and set up.
        cx.delay(MAXIMUM + Time::from_us(200)).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.receive_bytes(17).await
    });
    // Once the last byte is back, the core sleeps and nothing is pending.
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Halted));
    assert_eq!(mcu.sim.take_result(&session).as_deref(), Some(&b"HELLO, WORLD! 123"[..]));
    assert_eq!(mcu.chip.clock().hz(), 16_000_000);

    // Every change on PD5 after the line goes high lies a whole number of
    // bits after the start of its frame.
    let bit_cycles = 139;
    let clock = mcu.chip.clock();
    let history: Vec<(u64, Level)> = mcu
        .nets()
        .history(pd5)
        .iter()
        .map(|&(time, level)| (clock.edge_at_or_after(time), level))
        .collect();
    assert_eq!(history[0].1, Level::Floating, "an input after reset");
    assert_eq!(history[1].1, Level::High, "idle once the transmitter is on");
    let mut start = None;
    let mut frames = 0;
    for pair in history[1..].windows(2) {
        let [(_, previous), (cycle, level)] = [pair[0], pair[1]];
        match start {
            Some(begun) if cycle < begun + 10 * bit_cycles => {
                assert_eq!(
                    (cycle - begun) % bit_cycles,
                    0,
                    "edge at {cycle} in the frame from {begun}"
                );
            }
            _ => {
                assert_eq!(
                    (previous, level),
                    (Level::High, Level::Low),
                    "a frame starts at {cycle}"
                );
                start = Some(cycle);
                frames += 1;
            }
        }
    }
    assert_eq!(frames, 17);
}
