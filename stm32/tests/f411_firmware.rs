//! STM32F411 firmware blinking PA5 from SysTick, and echoing USART2 in upper
//! case from interrupts, at the HSI's 16 MHz and at 100 MHz from the PLL.
//! Rebuild the firmware with `tests/firmware/f411/build.sh`.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::Param;
use microsim_stm32::stm32f411::{Config, Standalone, device};

/// The clocks are up by then: DS10314 rev 8 table 41 has the PLL lock in 300 µs
/// at most.
const SET_UP: Time = Time::from_us(400);

/// A chip with typical parameters, whose HSI runs at 16 MHz.
fn chip(firmware: &str) -> Standalone {
    let path = format!("{}/tests/firmware/f411/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let config = Config::new(device()).skip_start_up().params(Param::Typical);
    let mcu = Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd));
    let mut mcu = mcu.unwrap();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    mcu
}

/// PM0214 rev 10 section 4.5.1: with CLKSOURCE, SysTick counts the processor
/// clock, which is HCLK (RM0383 rev 4 section 6.2). PA5 is the LED of the
/// NUCLEO-F411RE.
fn blinks(firmware: &str, hz: u64) {
    let mut mcu = chip(firmware);
    assert_eq!(mcu.run_until(Time::from_ms(450)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.clock().hz(), hz);
    let pa5 = mcu.pad("PA5").unwrap();
    let changes: Vec<_> =
        mcu.nets().history(pa5).iter().copied().filter(|&(time, _)| time > Time::ZERO).collect();
    assert_eq!(changes.len(), 5, "{changes:?}");
    let (start, level) = changes[0];
    assert!(start < SET_UP && level == Level::Low, "an output, low");
    for (i, pair) in changes[1..].windows(2).enumerate() {
        // The first one can come a few cycles late: the instruction cache does
        // not have the code yet that writes GPIOA_ODR.
        let early = Time::from_ms(100).as_ps() - (pair[1].0.as_ps() - pair[0].0.as_ps());
        let cycle = Time::from_secs(1).as_ps() / hz;
        assert!(early <= if i == 0 { 10 * cycle } else { 0 }, "{early} ps");
        assert_ne!(pair[0].1, pair[1].1);
    }
}

#[test]
fn the_firmware_blinks_every_100_ms() {
    blinks("blink.elf", 16_000_000);
}

#[test]
fn the_firmware_blinks_every_100_ms_at_100_mhz() {
    blinks("blink-100mhz.elf", 100_000_000);
}

/// Send a line to the firmware and check what comes back, and that every bit on
/// PA2 is `bit_cycles` core cycles long.
fn echoes(firmware: &str, hz: u64, bit_cycles: u64) {
    let mut mcu = chip(firmware);
    let (pa2, pa3) = (mcu.pad("PA2").unwrap(), mcu.pad("PA3").unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pa3, pa2, 115_200);
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let session = bench.spawn(|_| async move {
        cx.delay(SET_UP).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.bytes_receive(17).await
    });
    // Once the last byte is back, the core sleeps and nothing is pending.
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Halted));
    assert_eq!(mcu.sim.result_take(&session).as_deref(), Some(&b"HELLO, WORLD! 123"[..]));
    assert_eq!(mcu.chip.clock().hz(), hz);

    // Every edge lies a whole number of bits after the start of its frame.
    let clock = mcu.chip.clock();
    let edges = mcu.nets().history(pa2).iter().filter(|&&(time, _)| time > SET_UP);
    let edges = edges.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    let mut frames: Vec<u64> = Vec::new();
    for (cycle, level) in edges {
        match frames.last() {
            Some(start) if cycle < start + 10 * bit_cycles => {
                assert_eq!((cycle - start) % bit_cycles, 0, "{cycle} in the frame from {start}");
            }
            _ => {
                assert_eq!(level, Level::Low, "a frame starts at {cycle}");
                frames.push(cycle);
            }
        }
    }
    assert_eq!(frames.len(), 17);
}

/// RM0383 rev 4 section 19.3.4: a bit lasts USART_BRR periods of PCLK1, 139 at
/// 16 MHz for 115 108 Bd.
#[test]
fn the_firmware_echoes_in_upper_case() {
    echoes("echo.elf", 16_000_000, 139);
}

/// 434 periods of PCLK1's 50 MHz for 115 207 Bd, 868 of HCLK's 100 MHz.
#[test]
fn the_firmware_echoes_in_upper_case_at_100_mhz() {
    echoes("echo-100mhz.elf", 100_000_000, 868);
}
