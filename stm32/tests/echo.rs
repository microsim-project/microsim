//! STM32C031 firmware echoing USART2 in upper case, from interrupts, with
//! a serial adapter on PA2/PA3: at the reset clock, and after switching to
//! 48 MHz. Rebuild the firmware with `tests/firmware/build.sh`.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, PeripheralFault};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, parse_elf};
use microsim_stm32::stm32c031::{Config, Param, Standalone, device};

/// The STM32C031's tRSTTEMPO, typical: DS13867 rev 4 table 26.
const TYPICAL: Time = Time::from_us(270);

fn chip(firmware: &str) -> Standalone {
    chip_with(Config::new(device()).params(Param::Typical), firmware)
}

/// A chip from `config` with `firmware`.
fn chip_with(config: Config, firmware: &str) -> Standalone {
    let path = format!("{}/tests/firmware/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    mcu
}

/// At 12 MHz, BRR = 104 makes bits of 104 cycles, 115 385 Bd.
///
/// RM0490 rev 6 section 26.5.7: with oversampling by 16 the baud rate is the
/// kernel clock divided by USARTDIV, which is BRR.
#[test]
fn the_firmware_echoes_in_upper_case() {
    let mut mcu = chip("echo.elf");
    echo(&mut mcu, 104);
    assert_eq!(mcu.chip.clock().hz(), 12_000_000);
}

/// At HCLK = 48 MHz and PCLK = 24 MHz, BRR = 208 makes bits of 208 PCLK cycles,
/// 416 of HCLK, 115 385 Bd again.
///
/// RM0490 rev 6 section 26.5.7: the baud rate is the kernel clock divided by
/// USARTDIV, and section 6.2 clocks the APB's peripherals with PCLK.
#[test]
fn the_firmware_echoes_at_48_mhz() {
    let mut mcu = chip("echo-48mhz.elf");
    echo(&mut mcu, 416);
    assert_eq!(mcu.chip.clock().hz(), 48_000_000);
}

/// The echo works at both limits of the HSI48's frequency.
///
/// DS13867 rev 4 table 41 has them. A frame is 10 bits, so 3 % off is a third
/// of a bit at its end. RM0490 rev 6 table 14 allows 48 MHz with one wait
/// state, which the HSI48 may be above.
#[test]
fn the_firmware_echoes_at_the_limits_of_the_hsi48() {
    for (param, hz) in [(Param::Minimum, 46_722_000), (Param::Maximum, 49_368_000)] {
        let config = Config::new(device()).params(Param::Typical).param("fHSI48", param);
        let mut mcu = chip_with(config.unwrap(), "echo-48mhz.elf");
        echo(&mut mcu, 416);
        assert_eq!(mcu.chip.clock().hz(), hz);
    }
}

/// RM0490 rev 6 table 14: 48 MHz needs a flash wait state. On the chip, flash
/// reads would fail; the simulation stops at the write that switches.
#[test]
fn switching_to_48_mhz_without_a_wait_state_is_a_fault() {
    let mut mcu = chip("echo-no-wait-state.elf");
    let Err(Fault::Component { component, fault }) = mcu.run_until(Time::from_ms(1)) else {
        panic!("no fault")
    };
    assert_eq!(component.reference, "U1");
    let ComponentFault::Peripheral { peripheral, fault: PeripheralFault::Unmodelled { what } } =
        fault
    else {
        panic!("{fault}")
    };
    assert_eq!(peripheral, "RCC", "the write that switches");
    assert!(what.contains("LATENCY"), "{what}");
    assert_eq!(mcu.chip.clock().hz(), 12_000_000);
}

/// Send a line to the firmware and check what comes back, and that every
/// bit on PA2 is `bit_cycles` core cycles long.
fn echo(mcu: &mut Standalone, bit_cycles: u64) {
    let (pa2, pa3) = (mcu.pin("PA2").unwrap(), mcu.pin("PA3").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pa3, pa2, 115_200);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let session = bench.spawn(|_| async move {
        // Give the firmware time to start, after tRSTTEMPO, and set up.
        cx.delay(TYPICAL + Time::from_us(100)).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.receive_bytes(17).await
    });
    // Once the last byte is back, the core sleeps and nothing is pending.
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Halted));
    assert_eq!(mcu.sim.take_result(&session).as_deref(), Some(&b"HELLO, WORLD! 123"[..]));

    // Every change on PA2 after the line goes high lies a whole number of
    // bits after the start of its frame.
    let clock = mcu.chip.clock();
    let history: Vec<(u64, Level)> = mcu
        .nets()
        .history(pa2)
        .iter()
        .map(|&(time, level)| (clock.edge_at_or_after(time), level))
        .collect();
    assert_eq!(history[0].1, Level::Floating, "analog after reset");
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
