//! Programs that others wrote for a CH32V, unchanged: examples of ch32fun.
//! Rebuild them with `tests/third_party/build.sh`.

use microsim_ch32::ch32v003::{Config, Param, Standalone, device};
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{State, Stop, Time};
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

/// Add an adapter for USART1 at 115200 baud on PD6 and PD5. Returns what it
/// receives.
fn adapter_add(mcu: &mut Standalone) -> State<Vec<u8>> {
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
    received
}

fn text_of(mcu: &mut Standalone, received: &State<Vec<u8>>) -> String {
    String::from_utf8(mcu.sim.with_state(received, std::mem::take)).unwrap()
}

/// USART1 sends on PD5 at 115200 baud what the program prints: how many of
/// SysTick's interrupts, one a millisecond, its delays of 500 ms took.
#[test]
fn ch32funs_systick_example_prints_over_the_usart() {
    let mut mcu = chip("ch32fun-systick");
    let received = adapter_add(&mut mcu);
    assert_eq!(mcu.run_until(Time::from_ms(700)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    let start = "\n\nsystick_irq example\ninitializing systick...done.\nBeginning Loop...\n";
    let rest = text.strip_prefix(start).unwrap_or_else(|| panic!("{text:?}"));
    assert!(rest.starts_with("\nMilliseconds taken:\t500\n"), "{rest:?}");
}

/// TIM1 counts 256 cycles of 48 MHz. PD0, its CH1N, is high for one of them
/// less every 5 ms, and PC4, its CH4, is low for one more. Both are active low.
#[test]
fn ch32funs_tim1_example_makes_pwm_whose_duty_changes() {
    let mut mcu = chip("ch32fun-tim1-pwm");
    assert_eq!(mcu.run_until(Time::from_ms(150)), Ok(Stop::Deadline));
    let widths = |pad: &str, of: Level| {
        let history = mcu.nets().history(mcu.pad(pad).unwrap());
        let pulses = history.windows(2).filter(|pair| pair[0].1 == of);
        let cycles = |time: Time| (time.as_ps() * 48 + 500_000) / 1_000_000;
        let mut widths: Vec<u64> = pulses.map(|pair| cycles(pair[1].0 - pair[0].0)).collect();
        widths.dedup();
        widths
    };
    // Each starts with a compare value of 128. That of 0 then keeps PD0 high
    // for 5 ms.
    let (pd0, pc4) = (widths("PD0", Level::High), widths("PC4", Level::Low));
    let [128, 240_000..240_500, ref shrinks @ ..] = pd0[..] else { panic!("{pd0:?}") };
    assert_eq!(shrinks, [255, 254, 253, 252, 251, 250, 249, 248]);
    let [_, 128, ref grows @ ..] = pc4[..] else { panic!("{pc4:?}") };
    assert_eq!(grows, [129, 130, 131, 132, 133, 134, 135, 136]);
}

/// The program sets TIM2 to encoder mode 3 on PC5 and PC2, with pull-ups, and
/// prints how far the encoder turned.
#[test]
fn ch32funs_encoder_example_prints_the_turns_of_an_encoder() {
    let mut mcu = chip("ch32fun-tim2-encoder");
    let received = adapter_add(&mut mcu);
    let bench = mcu.sim.component_add("encoder", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let [a, b] = ["PC5", "PC2"].map(|pad| {
        let net = mcu.pad(pad).unwrap();
        mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
    });
    // The contacts to ground, released, close first on A and then on B.
    for (step, (contact, drive)) in
        (0..).zip([(a, Drive::Low), (b, Drive::Low), (a, Drive::HighZ), (b, Drive::HighZ)])
    {
        mcu.driver_schedule(contact, drive, Time::from_ms(120 + step));
    }
    assert_eq!(mcu.run_until(Time::from_ms(300)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    assert_eq!(text, "Position relative=4 absolute=36867 delta=4\n");
}

/// By default ch32fun's start-up code sets up printing through the debug
/// module.
#[test]
fn printing_through_the_debug_module_is_refused_by_name() {
    let mut mcu = chip("ch32fun-blink-debugprintf");
    let fault = mcu.run_until(Time::from_ms(10)).unwrap_err().to_string();
    assert!(fault.contains("the debug module's data registers"), "{fault}");
}
