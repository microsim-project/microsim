//! STM32F303 firmware echoing USART2 in upper case, from interrupts, with a
//! serial adapter on PA2 and PA3, the NUCLEO-F303RE's virtual COM port, and
//! blinking PA5, its LED, from SysTick: at the reset clock, and at 72 MHz from
//! the PLL. Rebuild the firmware with `tests/firmware/f303/build.sh`.
//!
//! A revision Y STM32F303RET6 on a NUCLEO-F303RE runs both builds and echoes
//! the line as the tests do.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32f303::{Config, Param, Standalone, device};

/// The STM32F303's temporization, typical: DocID026415 rev 5 has none of its
/// own, and the description takes the STM32F303xB/C's 2.5 ms.
const TYPICAL: Time = Time::from_us(2500);

fn chip(firmware: &str) -> Standalone {
    let path = format!("{}/tests/firmware/f303/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let config = Config::new(device()).params(Param::Typical);
    let mcu = Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd));
    let mut mcu = mcu.unwrap();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    mcu
}

/// At 8 MHz, BRR = 69 makes bits of 69 cycles, 115 942 Bd.
///
/// RM0316 rev 10 section 29.5.4: with oversampling by 16 the baud rate is the
/// kernel clock divided by USARTDIV, which is BRR. Section 9.2.6: the HSI, 8
/// MHz, is the system clock after reset, and PCLK1 is HCLK undivided.
#[test]
fn the_firmware_echoes_and_blinks_at_8_mhz() {
    let mut mcu = chip("echo.elf");
    echo_and_blink(&mut mcu, 69);
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
}

/// At HCLK = 72 MHz and PCLK1 = 36 MHz, BRR = 313 makes bits of 313 PCLK1
/// cycles, 626 of HCLK, 115 016 Bd.
///
/// RM0316 rev 10 section 29.5.4: the baud rate is the kernel clock divided by
/// USARTDIV, and section 9.2 clocks USART2, on APB1, with PCLK1. A revision Y
/// STM32F303RET6 on a NUCLEO-F303RE reads USART2_BRR as 0x139 with this
/// firmware.
#[test]
fn the_firmware_echoes_and_blinks_at_72_mhz() {
    let mut mcu = chip("echo-72mhz.elf");
    echo_and_blink(&mut mcu, 626);
    assert_eq!(mcu.chip.clock().hz(), 72_000_000);
}

/// Send a line to the firmware and check what comes back, that every bit on
/// PA2 is `bit_cycles` core cycles long, and that PA5 toggles every 100 ms.
///
/// DDI 0403E.e section B3.3.3: SysTick with CLKSOURCE = 1 counts the
/// processor clock.
fn echo_and_blink(mcu: &mut Standalone, bit_cycles: u64) {
    let (pa2, pa3, pa5) =
        (mcu.pad("PA2").unwrap(), mcu.pad("PA3").unwrap(), mcu.pad("PA5").unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pa3, pa2, 115_200);
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let session = bench.spawn(|_| async move {
        // Give the firmware time to start, after the temporization, and set
        // up.
        cx.delay(TYPICAL + Time::from_ms(1)).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.bytes_receive(17).await
    });
    assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.sim.result_take(&session).as_deref(), Some(&b"HELLO, WORLD! 123"[..]));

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

    assert_eq!(mcu.run_until(Time::from_ms(350)), Ok(Stop::Deadline));
    let toggles: Vec<(Time, Level)> =
        mcu.nets().history(pa5).iter().copied().filter(|&(time, _)| time > TYPICAL).collect();
    assert_eq!(toggles.len(), 4, "{toggles:?}");
    assert_eq!(toggles[0].1, Level::Low, "an output, low");
    for pair in toggles[1..].windows(2) {
        assert_eq!(pair[1].0.as_ps() - pair[0].0.as_ps(), Time::from_ms(100).as_ps());
        assert_ne!(pair[0].1, pair[1].1);
    }
}
