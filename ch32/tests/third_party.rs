//! Programs that others wrote for a CH32V, unchanged: examples of ch32fun.
//! Rebuild them with `tests/third_party/build.sh`.

use microsim_ch32::ch32v003::{Config, Param, Standalone, device};
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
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

/// EXTI requests an interrupt at each rising edge of PD3, and the handler sets
/// PC1 and clears it again.
#[test]
fn ch32funs_exti_example_answers_a_rising_edge_with_a_pulse() {
    let mut mcu = chip("ch32fun-exti");
    let [input, output] = ["PD3", "PC1"].map(|pad| mcu.pad(pad).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(input, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    for edge in 1..=4 {
        let time = Time::from_ms(5 * edge);
        let drive = if edge % 2 != 0 { Drive::High } else { Drive::Low };
        mcu.driver_schedule(driver, drive, time);
    }
    assert_eq!(mcu.run_until(Time::from_ms(30)), Ok(Stop::Deadline));
    let history = mcu.nets().history(output);
    let rises = history.iter().filter(|(_, level)| *level == Level::High);
    let rises: Vec<Time> = rises.map(|&(time, _)| time).collect();
    assert_eq!(rises.len(), 2, "{history:?}");
    for (rise, edge) in rises.into_iter().zip([5, 15]) {
        let late = rise - Time::from_ms(edge);
        // The core's cycles are provisional.
        assert!(late < Time::from_us(2), "{late} after the edge");
    }
    assert_eq!(history.last().unwrap().1, Level::Low);
}

/// USART1 sends on PD5 at 115200 baud what the program prints: how many of
/// SysTick's interrupts, one a millisecond, its delays of 500 ms took.
#[test]
fn ch32funs_systick_example_prints_over_the_usart() {
    let mut mcu = chip("ch32fun-systick");
    let [rx, tx] = ["PD6", "PD5"].map(|pad| mcu.pad(pad).unwrap());
    let received = mcu.sim.state(Vec::<u8>::new());
    let rails = mcu.rails;
    let mut adapter = mcu.sim.component_build("adapter", None).on(rails);
    let mut port = SerialPort::new(&mut adapter, rx, tx, 115_200);
    let mut bytes = received.clone();
    adapter.spawn(|_| async move {
        loop {
            let frame = port.receive().await;
            assert!(!frame.framing_error);
            bytes.with(|bytes| bytes.push(frame.byte));
        }
    });
    assert_eq!(mcu.run_until(Time::from_ms(700)), Ok(Stop::Deadline));
    let text = String::from_utf8(mcu.sim.with_state(&received, std::mem::take)).unwrap();
    let start = "\n\nsystick_irq example\ninitializing systick...done.\nBeginning Loop...\n";
    let rest = text.strip_prefix(start).unwrap_or_else(|| panic!("{text:?}"));
    assert!(rest.starts_with("\nMilliseconds taken:\t500\n"), "{rest:?}");
}

/// By default ch32fun's start-up code sets up printing through the debug
/// module.
#[test]
fn printing_through_the_debug_module_is_refused_by_name() {
    let mut mcu = chip("ch32fun-blink-debugprintf");
    let fault = mcu.run_until(Time::from_ms(10)).unwrap_err().to_string();
    assert!(fault.contains("the debug module's data registers"), "{fault}");
}
