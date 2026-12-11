//! STM32C031 firmware echoing USART2 in upper case, from interrupts, with
//! a serial adapter on PA2/PA3. Rebuild the firmware with
//! `tests/firmware/build.sh`.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, parse_elf};
use microsim_stm32::c0::STM32C031;

/// BRR = 104 at 12 MHz: 104 cycles per bit, 115 385 Bd.
const BIT_CYCLES: u64 = 104;

#[test]
fn the_firmware_echoes_in_upper_case() {
    let path = format!("{}/tests/firmware/echo.elf", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = microsim_stm32::standalone(&STM32C031);
    mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    let (pa2, pa3) = (mcu.pin("PA2").unwrap(), mcu.pin("PA3").unwrap());
    let mut adapter = SerialPort::new(&mut mcu.sim, pa3, pa2, 115_200);
    let cx = mcu.sim.cx();
    let session = mcu.sim.spawn(|_| async move {
        // Give the firmware time to set up.
        cx.delay(Time::from_us(100)).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.receive_bytes(17).await
    });
    // Once the last byte is back, the core sleeps and nothing is pending.
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Halted));
    assert_eq!(session.take().as_deref(), Some(&b"HELLO, WORLD! 123"[..]));

    // Every change on PA2 after the line goes high lies a whole number of
    // bits after the start of its frame.
    let clock = mcu.chip.clock();
    let history: Vec<(u64, Level)> =
        mcu.nets().history(pa2).iter().map(|&(time, level)| (clock.edge_at_or_after(time), level)).collect();
    assert_eq!(history[0].1, Level::Floating, "analog after reset");
    assert_eq!(history[1].1, Level::High, "idle once the transmitter is on");
    let mut start = None;
    let mut frames = 0;
    for pair in history[1..].windows(2) {
        let [(_, previous), (cycle, level)] = [pair[0], pair[1]];
        match start {
            Some(begun) if cycle < begun + 10 * BIT_CYCLES => {
                assert_eq!((cycle - begun) % BIT_CYCLES, 0, "edge at {cycle} in the frame from {begun}");
            }
            _ => {
                assert_eq!((previous, level), (Level::High, Level::Low), "a frame starts at {cycle}");
                start = Some(cycle);
                frames += 1;
            }
        }
    }
    assert_eq!(frames, 17);
}
