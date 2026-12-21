//! STM32C031 firmware blinking PA5 from SysTick, sleeping in WFI between
//! ticks. Rebuild the firmware with `tests/firmware/build.sh`.

use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, parse_elf};
use microsim_stm32::stm32c031::{Config, Param, Standalone, device};

/// The STM32C031's tRSTTEMPO, typical: DS13867 rev 4 table 26.
const TYPICAL: Time = Time::from_us(270);

/// The times PA5 changed, and the levels, during the first `run` of
/// simulated time.
fn blink(name: &str, run: Time) -> Vec<(Time, Level)> {
    let path = format!("{}/tests/firmware/{name}", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run_until(run).unwrap(), Stop::Deadline);
    let pa5 = mcu.pin("PA5").unwrap();
    mcu.nets().history(pa5).to_vec()
}

fn check(name: &str) {
    let history = blink(name, Time::from_ms(1050));
    // PA5 starts in analog mode, undriven. The firmware starts after the
    // typical tRSTTEMPO, makes PA5 a low output within microseconds, then
    // toggles it every 100 ms.
    let changes: Vec<(Time, Level)> =
        history.into_iter().filter(|&(time, _)| time > Time::ZERO).collect();
    assert_eq!(changes.len(), 11, "{name}: {changes:?}");
    let (start, level) = changes[0];
    assert_eq!(level, Level::Low);
    assert!(
        start > TYPICAL && start < TYPICAL + Time::from_us(10),
        "{name}: PA5 became an output at {start}"
    );
    for (k, pair) in changes[1..].windows(2).enumerate() {
        let interval = pair[1].0.as_ps() - pair[0].0.as_ps();
        assert_eq!(interval, Time::from_ms(100).as_ps(), "{name}: interval {k}");
        assert_ne!(pair[0].1, pair[1].1);
    }
    let first = changes[1].0;
    assert!(
        first > TYPICAL + Time::from_ms(100)
            && first < TYPICAL + Time::from_ms(100) + Time::from_us(10),
        "{name}: first toggle at {first}"
    );
}

/// SysTick counting the processor clock toggles PA5 every 100 ms.
///
/// DDI 0419E section B3.3.3: CLKSOURCE = 1 selects the processor clock, which
/// RM0490 rev 6 section 6.2 gives as HCLK.
#[test]
fn systick_on_the_core_clock_blinks_every_100_ms() {
    check("blink.elf");
}

/// SysTick counting the reference clock toggles PA5 every 100 ms too.
///
/// DDI 0419E section B3.3.3: CLKSOURCE = 0 selects the external reference
/// clock, which RM0490 rev 6 section 6.2 gives as HCLK divided by 8.
#[test]
fn systick_on_the_reference_clock_blinks_every_100_ms() {
    check("blink-reference.elf");
}
