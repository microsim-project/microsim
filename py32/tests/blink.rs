//! PY32F030 firmware blinking PA5 from SysTick, sleeping in WFI between
//! ticks. Rebuild the firmware with `tests/firmware/build.sh`.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, parse_elf};
use microsim_py32::py32f030::{Config, Param, Standalone, device};

/// The PY32F030's tRSTTEMPO, typical: Datasheet V1.8 table 5-6.
const TYPICAL: Time = Time::from_us(4_000);

/// PA5 becomes a low output within `start_up` of the typical tRSTTEMPO and
/// then toggles every 100 ms.
fn check(name: &str, start_up: Time) {
    let path = format!("{}/tests/firmware/{name}", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run_until(Time::from_ms(1_050)).unwrap(), Stop::Deadline);
    // PA5 starts in analog mode, undriven.
    let [_, (start, Level::Low), toggles @ ..] = mcu.nets().history(mcu.pin("PA5").unwrap()) else {
        panic!("PA5 did not become a low output");
    };
    assert!(*start > TYPICAL && *start < TYPICAL + start_up, "PA5 became an output at {start}");
    assert_eq!(toggles.len(), 10, "{toggles:?}");
    let first = toggles[0].0 - *start;
    assert!(
        first.as_ps().abs_diff(Time::from_ms(100).as_ps()) < 10_000_000,
        "first toggle after {first}"
    );
    for (k, &(time, level)) in toggles.iter().enumerate() {
        assert_eq!(level, [Level::High, Level::Low][k % 2], "toggle {k}");
        // The PLL's 48 MHz have a period that is not a whole number of
        // picoseconds.
        let due = toggles[0].0 + Time::from_ms(100 * k as u64);
        assert!(time.as_ps().abs_diff(due.as_ps()) < 1_000, "toggle {k} at {time}, not {due}");
    }
}

/// Reference Manual V1.6 section 8.2: the HSI at 8 MHz is the system clock
/// after reset.
#[test]
fn firmware_blinks_a_pin_at_8_mhz() {
    check("blink.elf", Time::from_us(10));
}

/// Reference Manual V1.6 sections 4.8.1 and 8.6: 48 MHz from the PLL, which
/// doubles the HSI's 24 MHz, with the flash's wait state.
#[test]
fn firmware_blinks_a_pin_at_48_mhz_from_the_pll() {
    check("blink-48mhz.elf", Time::from_us(100));
}
