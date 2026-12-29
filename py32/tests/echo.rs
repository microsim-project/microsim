//! PY32F030 firmware that says hello on USART1 and echoes in upper case, with
//! a serial adapter on PA2 and PA3. Rebuild the firmware with
//! `tests/firmware/build.sh`.

use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_py32::py32f030::{Config, Param, Standalone, device};

/// Reference Manual V1.6 section 26.3.4: PCLK = 8 MHz and USART_BRR = 69 make
/// 115 942 Bd, which an adapter at 115 200 Bd understands. Datasheet V1.8
/// section 3.1: PA2 and PA3 are USART1_TX and USART1_RX in AF1.
#[test]
fn the_firmware_says_hello_and_echoes_in_upper_case() {
    let path = format!("{}/tests/firmware/echo.elf", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    let (pa2, pa3) = (mcu.pad("PA2").unwrap(), mcu.pad("PA3").unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pa3, pa2, 115_200);
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let session = bench.spawn(|_| async move {
        let hello = adapter.bytes_receive(25).await;
        adapter.send(b"Puya 32!").await;
        (hello, adapter.bytes_receive(8).await)
    });
    assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
    let (hello, echo) = mcu.sim.result_take(&session).expect("the session ends");
    assert_eq!(hello, b"Hello from the PY32F030\r\n");
    assert_eq!(echo, b"PUYA 32!");
}
