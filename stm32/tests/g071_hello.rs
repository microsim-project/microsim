//! STM32G071 firmware saying hello on USART2 and then blinking PA5 from
//! SysTick. Rebuild the firmware with `tests/firmware/g071/build.sh`.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, parse_elf};
use microsim_stm32::stm32g071::{Config, Param, Standalone, device};

/// The STM32G071's tRSTTEMPO, typical: DS12232 rev 5 table 23.
const TYPICAL: Time = Time::from_us(250);

/// The firmware prints its line at 115 200 Bd on PA2, the Nucleo-64's
/// virtual COM port, then toggles PA5, the Nucleo-64's LED, every 100 ms.
///
/// RM0444 rev 6 section 33.5.7: with oversampling by 16, the baud rate is
/// the kernel clock divided by BRR, PCLK = 16 MHz after reset (section
/// 5.4.1). DDI 0419E section B3.3.3: SysTick with CLKSOURCE = 1 counts the
/// processor clock.
#[test]
fn the_firmware_says_hello_and_blinks() {
    let path = format!("{}/tests/firmware/g071/hello.elf", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    let (pa2, pa5) = (mcu.pad("PA2").unwrap(), mcu.pad("PA5").unwrap());
    let unused = mcu.sim.add_net("adapter TX");
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), unused, pa2, 115_200);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let session = bench.spawn(|_| async move { adapter.receive_bytes(21).await });
    assert_eq!(mcu.run_until(Time::from_ms(350)), Ok(Stop::Deadline));
    assert_eq!(mcu.sim.take_result(&session).as_deref(), Some(&b"Hello from the G071\r\n"[..]));

    let toggles: Vec<(Time, Level)> =
        mcu.nets().history(pa5).iter().copied().filter(|&(time, _)| time > TYPICAL).collect();
    assert_eq!(toggles.len(), 4, "{toggles:?}");
    assert_eq!(toggles[0].1, Level::Low, "an output, low");
    for pair in toggles[1..].windows(2) {
        assert_eq!(pair[1].0.as_ps() - pair[0].0.as_ps(), Time::from_ms(100).as_ps());
        assert_ne!(pair[0].1, pair[1].1);
    }
}
