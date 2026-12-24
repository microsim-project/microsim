//! STM8S firmware echoing a UART in upper case, from its receive interrupt,
//! with a serial adapter on PD5 and PD6: UART1 on the STM8S103F3, UART2 on
//! the STM8S105 and UART3 on the STM8S207. Rebuild the firmware with
//! `tests/firmware/build.sh`.

use microsim_core::param::Param;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::parse_ihex;
use microsim_stm8::chip::Config;
use microsim_stm8::stm8s103::Standalone;
use microsim_stm8::{Description, stm8s103, stm8s105, stm8s207};

/// tTEMP, at most: DS6120 rev 15 table 20, DS5855 rev 16 and DS5839 rev 13
/// table 19.
const MAXIMUM: Time = Time::from_us(1700);

/// DS6120 rev 15 table 6: the STM8S103F3's UART1 sends on PD5 and receives
/// on PD6, and table 10: its receive interrupt is IRQ 18.
#[test]
fn the_stm8s103s_uart1_echoes_in_upper_case() {
    echoes(stm8s103::device(), "echo");
}

/// DS5855 rev 16 table 5: the STM8S105's UART2 sends on PD5 and receives on
/// PD6, table 8: it is at 0x5240, and table 10: its receive interrupt is IRQ
/// 21.
#[test]
fn the_stm8s105s_uart2_echoes_in_upper_case() {
    echoes(stm8s105::device(), "echo-0x5240");
}

/// DS5839 rev 13 table 6: the STM8S207's UART3 sends on PD5 and receives on
/// PD6, table 9: it is at 0x5240, and table 11: its receive interrupt is IRQ
/// 21.
#[test]
fn the_stm8s207s_uart3_echoes_in_upper_case() {
    echoes(stm8s207::device(), "echo-0x5240");
}

/// `device` running the firmware `firmware` echoes what it receives in upper
/// case, whether its HSI is at the least, the typical or the highest frequency
/// of its datasheet. A frame is 10 bits, so 3 % off is a third of a bit at its
/// end.
fn echoes(device: &'static Description, firmware: &str) {
    for param in [Param::Minimum, Param::Typical, Param::Maximum] {
        echoes_with(Config::new(device).params(param), firmware);
    }
}

/// A chip from `config` running the firmware `firmware` echoes what it receives
/// in upper case.
///
/// At 16 MHz, UART_DIV = 0x008B makes bits of 139 cycles, 115 108 Bd.
/// RM0016 rev 14 section 22.3.4: the baud rate is fMASTER divided by
/// UART_DIV, and table 54 gives BRR1 = 0x08 and BRR2 = 0x0B for 115.2 kBd at
/// 16 MHz.
fn echoes_with(config: Config, firmware: &str) {
    let path = format!("{}/tests/firmware/{firmware}.ihx", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_ihex(&std::fs::read_to_string(path).unwrap()).unwrap()).unwrap();
    let (pd5, pd6) = (mcu.pad("PD5").unwrap(), mcu.pad("PD6").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pd6, pd5, 115_200);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let session = bench.spawn(|_| async move {
        // Give the firmware time to start, after tTEMP, and set up.
        cx.delay(MAXIMUM + Time::from_us(200)).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.receive_bytes(17).await
    });
    // Once the last byte is back, the core sleeps and nothing is pending.
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Halted));
    assert_eq!(mcu.sim.take_result(&session).as_deref(), Some(&b"HELLO, WORLD! 123"[..]));
    assert_eq!(mcu.chip.clock().nominal_hz(), 16_000_000);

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
