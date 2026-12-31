//! Programs that others wrote for a CH32V, unchanged: examples of ch32fun.
//! Rebuild them with `tests/third_party/build.sh`.

use microsim_ch32::ch32v003::{Config, Param, Standalone, device};
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_RISCV, elf_parse};

/// A CH32V003 with a program.
fn chip(program: &str) -> Standalone {
    let path = format!("{}/tests/third_party/{program}.elf", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_RISCV).unwrap()).unwrap();
    mcu
}

/// The start-up code switches to 48 MHz from the PLL, RM V1.9 section 3.3.2.3,
/// and the program then toggles PC0, PD0, PD4 and PD6 every 250 ms, which it
/// counts with SysTick.
#[test]
fn ch32funs_blink_toggles_its_pins_every_250_ms() {
    let mut mcu = chip("ch32fun-blink");
    assert_eq!(mcu.run_until(Time::from_ms(1_100)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.clock().hz(), 48_000_000);
    let reset = Time::from_us(1_500);
    for pad in ["PC0", "PD0", "PD4", "PD6"] {
        let history = mcu.nets().history(mcu.pad(pad).unwrap());
        let [_, (output, Level::Low), toggles @ ..] = history else {
            panic!("{pad} did not become a low output: {history:?}");
        };
        // The PLL's lock alone takes 100 µs.
        assert!(*output > reset + Time::from_us(100), "{pad} is an output at {output}");
        assert!(*output < reset + Time::from_us(200), "{pad} is an output at {output}");
        assert_eq!(toggles.len(), 5, "{pad}: {toggles:?}");
        for (k, &(time, level)) in (0..).zip(toggles) {
            assert_eq!(level, [Level::High, Level::Low][k % 2], "toggle {k} of {pad}");
            let due = toggles[0].0 + Time::from_ms(250 * k as u64);
            // The other pins' writes and the calls are between the delays.
            let late = time.as_ps() - due.as_ps();
            assert!(late < Time::from_us(20).as_ps(), "toggle {k} of {pad} at {time}, not {due}");
        }
    }
}

/// By default ch32fun's start-up code sets up printing through the debug
/// module.
#[test]
fn printing_through_the_debug_module_is_refused_by_name() {
    let mut mcu = chip("ch32fun-blink-debugprintf");
    let fault = mcu.run_until(Time::from_ms(10)).unwrap_err().to_string();
    assert!(fault.contains("the debug module's data registers"), "{fault}");
}
