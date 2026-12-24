//! C built by avr-gcc for the ATmega2560, with code above 128 kB of flash and
//! a table above 64 kB, tested at its pins.
//!
//! `tests/firmware/far.c` reads its table with ELPM and writes it on
//! USART0's TXD, PE1, then calls code at byte 0x30000 through a trampoline
//! with EICALL. That code toggles PL0 and waits there for four of
//! Timer/Counter0's overflow interrupts, and the firmware writes how many
//! the handler saw. UBRR0 = 25 makes a bit 416 cycles, 26 us at 16 MHz:
//! 38461.5 Bd, where the port on the bench uses 38400 Bd.

#[path = "support/crystal.rs"]
mod crystal;

use microsim_avr::atmega2560::{Config, Standalone, Stop, device};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, parse_elf};

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/far.elf");

/// The ATmega2560 on a 16 MHz crystal, undivided, with the JTAG interface
/// off.
fn board() -> Standalone {
    let config = Config::new(device())
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up();
    crystal::on_16_mhz(config, ["XTAL1", "XTAL2"])
}

/// The firmware's code and table are where `build.sh` links them: past the
/// 64K words a 16-bit program counter reaches, and past the 64 kB Z
/// reaches.
#[test]
fn the_firmware_has_code_above_128_kb_and_a_table_above_64_kb() {
    let segments = parse_elf(&std::fs::read(FIRMWARE).unwrap(), EM_AVR).unwrap();
    let starts: Vec<u32> = segments.iter().map(|segment| segment.addr).collect();
    assert!(starts.contains(&0x3_0000), "{starts:x?}");
    assert!(starts.contains(&0x1_8000), "{starts:x?}");
}

#[test]
fn the_firmware_runs_above_128_kb_and_says_so_on_txd() {
    let mut mcu = board();
    mcu.load(&parse_elf(&std::fs::read(FIRMWARE).unwrap(), EM_AVR).unwrap()).unwrap();
    let (rxd, txd, pl0) =
        (mcu.pad("PE0").unwrap(), mcu.pad("PE1").unwrap(), mcu.pad("PL0").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, 38_400);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        let reply = port.receive_bytes(20).await;
        cx.stop();
        reply
    });

    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let reply = mcu.sim.take_result(&script).unwrap();
    assert_eq!(String::from_utf8_lossy(&reply), "ELPM above 64K\nfar4\n");
    // far_wait toggles PL0 four times, from low: low, high, low, high, low.
    let history = mcu.nets().history(pl0);
    let levels: Vec<_> =
        history.iter().map(|&(_, level)| level).filter(|&level| level != Level::Floating).collect();
    let expected = [Level::Low, Level::High, Level::Low, Level::High, Level::Low];
    assert_eq!(levels, expected, "{history:?}");
}
