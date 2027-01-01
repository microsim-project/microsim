//! Programs that others wrote for a CH32V, unchanged: examples of ch32fun, and
//! the boot loader twiboot. Rebuild them with `tests/third_party/build.sh`.

use microsim_ch32::ch32v003::{Config, Param, Standalone, device};
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{State, Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_devices::swio::Terminal;
use microsim_loader::{EM_RISCV, Segment, elf_parse};
use microsim_proto::i2c::testing::Controller;
use microsim_proto::i2c::{Condition, Labels, Pins, Requirements, Target, Timing};

/// A CH32V003 with a program.
pub fn chip(program: &str) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&segments(program)).unwrap();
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

/// Add an adapter at 115200 baud that sends `text` to `rx` after 10 ms. Returns
/// what it receives from PD5, USART1's TX.
fn adapter_add(mcu: &mut Standalone, rx: &str, text: &'static str) -> State<Vec<u8>> {
    let [rx, tx] = [rx, "PD5"].map(|pad| mcu.pad(pad).unwrap());
    let received = mcu.sim.state(Vec::<u8>::new());
    let rails = mcu.rails;
    let mut adapter = mcu.sim.component_build("adapter", None).on(rails);
    let mut port = SerialPort::new(&mut adapter, rx, tx, 115_200);
    let mut bytes = received.clone();
    let sender = port.clone();
    adapter.spawn(|cx| async move {
        cx.delay(Time::from_ms(10)).await;
        sender.send(text.as_bytes()).await;
    });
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
    let received = adapter_add(&mut mcu, "PD6", "");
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
    let received = adapter_add(&mut mcu, "PD6", "");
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

/// The DMA writes the bytes of a string to USART1's data register, each time
/// that it is empty, and its interrupt toggles PD6.
#[test]
fn ch32funs_dma_example_sends_a_string_through_the_usart() {
    let mut mcu = chip("ch32fun-uart-tx-dma");
    let received = adapter_add(&mut mcu, "PC0", "");
    assert_eq!(mcu.run_until(Time::from_ms(20)), Ok(Stop::Deadline));
    assert_eq!(text_of(&mut mcu, &received), "Hello World!\r\n");
    let led = mcu.nets().history(mcu.pad("PD6").unwrap());
    let levels: Vec<Level> = led.iter().map(|&(_, level)| level).collect();
    assert!(levels.ends_with(&[Level::High, Level::Low]), "{levels:?}");
}

/// The DMA stores what USART1 receives in a buffer that it goes round, and the
/// program toggles PC7 for one command and refuses the others.
#[test]
fn ch32funs_circular_dma_example_answers_commands() {
    let mut mcu = chip("ch32fun-uart-rx-dma");
    let received = adapter_add(&mut mcu, "PD6", "toggle\r\nblink\r\ntoggle\r\n");
    assert_eq!(mcu.run_until(Time::from_ms(20)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    assert_eq!(text, "Horay!\r\nInvalid cmd: blink\r\n\r\nHoray!\r\n");
    let led = mcu.nets().history(mcu.pad("PC7").unwrap());
    let levels: Vec<Level> = led.iter().map(|&(_, level)| level).collect();
    assert_eq!(levels, [Level::Floating, Level::Low, Level::High, Level::Low]);
}

/// TIM1 has the DMA write a byte to port C every 12 cycles of 48 MHz. The
/// program fills one half of the buffer while the DMA sends the other, once
/// with 0x55 and 0xAA in turn, and once with zeros.
#[test]
fn ch32funs_dma_example_writes_a_pattern_to_a_port() {
    let mut mcu = chip("ch32fun-dma-gpio");
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Deadline));
    let history = mcu.nets().history(mcu.pad("PC0").unwrap());
    // How many times PC0 keeps its level for as long, in ns.
    let mut runs: Vec<(u64, usize)> = Vec::new();
    for pair in history.windows(2) {
        let width = ((pair[1].0 - pair[0].0).as_ps() + 500) / 1000;
        match runs.last_mut() {
            Some((last, times)) if *last == width => *times += 1,
            _ => runs.push((width, 1)),
        }
    }
    let [_, _, (250, 2047), ref frames @ ..] = runs[..] else { panic!("{runs:?}") };
    // The run ends within the last.
    let whole = (frames.len() - 1) / 2;
    assert!(whole > 2, "{runs:?}");
    for pair in frames.chunks(2).take(whole) {
        assert_eq!(pair, [(1025 * 250, 1), (250, 1023)], "{runs:?}");
    }
}

/// The DMA sends eight bytes on PC6 at 3 MHz, with the clock on PC5, while PC0
/// is low, every 10,000 counts of SysTick at HCLK / 8.
#[test]
fn ch32funs_spi_example_sends_a_buffer_with_the_dma() {
    let mut mcu = chip("ch32fun-spi-dma");
    assert_eq!(mcu.run_until(Time::from_ms(6)), Ok(Stop::Deadline));
    let [cs, sck, mosi] = ["PC0", "PC5", "PC6"].map(|pad| mcu.pad(pad).unwrap());
    let nets = mcu.nets();
    let edges = |net, to| {
        let history = nets.history(net).iter().skip(1).filter(move |&&(_, level)| level == to);
        history.map(|&(time, _)| time).collect::<Vec<Time>>()
    };
    let (falls, rises) = (edges(cs, Level::Low), edges(cs, Level::High));
    // The program makes PC0 an output before it sets it.
    let start = *falls.iter().find(|&&fall| fall > rises[0]).unwrap();
    let end = *rises.iter().find(|&&rise| rise > start).unwrap();
    let clocks = edges(sck, Level::High);
    let clocks: Vec<Time> = clocks.into_iter().filter(|&t| t > start && t < end).collect();
    assert_eq!(clocks.len(), 64);
    let mut bytes = [0_u8; 8];
    for (index, &time) in clocks.iter().enumerate() {
        let bit = nets.level_before(mosi, time) == Level::High;
        bytes[index / 8] = bytes[index / 8] << 1 | u8::from(bit);
    }
    assert_eq!(bytes, [0, 1, 2, 3, 4, 5, 6, 7]);
    let bits = clocks[7] - clocks[0];
    assert_eq!((bits.as_ps() + 500) / 1000, 7 * 1000 / 3);
}

/// A controller sends four bytes to the target, which answers with the first
/// two of them, 0xBE and 0xEF, and prints both.
#[test]
fn ch32funs_spi_target_example_answers_a_controller() {
    let mut mcu = chip("ch32fun-spi-slave");
    let received = adapter_add(&mut mcu, "PD6", "");
    let bench = mcu.sim.component_add("controller", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let [cs, sck, mosi] = ["PC1", "PC5", "PC6"].map(|pad| {
        let net = mcu.pad(pad).unwrap();
        mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
    });
    // The program polls PC1 with all of port C, also while the target has
    // nothing to put on PC7, its MISO.
    let miso = mcu.pad("PC7").unwrap();
    mcu.sim.allow_on(FindingKind::UnknownInput, miso);
    mcu.drive(cs, Drive::High);
    mcu.drive(sck, Drive::Low);
    mcu.drive(mosi, Drive::Low);
    assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
    mcu.drive(cs, Drive::Low);
    let half = Time::from_us(5);
    let mut answer = Vec::new();
    let mut time = Time::from_ms(10) + Time::from_us(100);
    for byte in [0x12_u8, 0x34, 0x56, 0x78, 0, 0, 0, 0] {
        let mut data = 0_u8;
        for bit in (0..8).rev() {
            mcu.drive(mosi, if byte >> bit & 1 != 0 { Drive::High } else { Drive::Low });
            time += half;
            assert_eq!(mcu.run_until(time), Ok(Stop::Deadline));
            data = data << 1 | u8::from(mcu.nets().level(miso) == Level::High);
            mcu.drive(sck, Drive::High);
            time += half;
            assert_eq!(mcu.run_until(time), Ok(Stop::Deadline));
            mcu.drive(sck, Drive::Low);
        }
        answer.push(data);
        // The target has to handle the byte before the next.
        time += Time::from_us(50);
        assert_eq!(mcu.run_until(time), Ok(Stop::Deadline));
    }
    mcu.drive(cs, Drive::High);
    assert_eq!(mcu.run_until(Time::from_ms(25)), Ok(Stop::Deadline));
    assert_eq!(answer[4..], [0x12, 0x34, 0xBE, 0xEF]);
    let text = text_of(&mut mcu, &received);
    assert_eq!(text, "--- init ---\nRX/MOSI(4): 12 34 56 78  |  TX/MISO(4): 12 34 BE EF\n");
}

/// What an SSD1306 at address 3Ch takes: the bytes of each message to it, after
/// its address. Its timing is not checked.
fn display_add(mcu: &mut Standalone) -> State<Vec<Vec<u8>>> {
    const UNCHECKED: Timing = Timing {
        output_valid: Time::ZERO,
        requirements: Requirements {
            clock_period: Time::ZERO,
            clock_high: Time::ZERO,
            clock_low: Time::ZERO,
            start_hold: Time::ZERO,
            start_setup: Time::ZERO,
            data_setup: Time::ZERO,
            stop_setup: Time::ZERO,
            bus_free: Time::ZERO,
        },
    };
    const LABELS: Labels = Labels {
        scl: "SSD1306 SCL",
        sda: "SSD1306 SDA",
        clock_period: "SSD1306 SCL",
        clock_high: "SSD1306 SCL",
        clock_low: "SSD1306 SCL",
        start_hold: "SSD1306 START",
        start_setup: "SSD1306 START",
        data_setup: "SSD1306 SDA",
        stop_setup: "SSD1306 STOP",
        bus_free: "SSD1306 START",
    };
    let [scl, sda] = ["PC2", "PC1"].map(|pad| mcu.pad(pad).unwrap());
    let messages = mcu.sim.state(Vec::new());
    let mut taken = messages.clone();
    let mut display = mcu.sim.component_build("display", Some("SSD1306")).on(mcu.rails);
    for net in [scl, sda] {
        let pull_up = display.driver_add(net, Electrical::PLACEHOLDER);
        display.drive(pull_up, Drive::PullUp);
    }
    let mut bus =
        Target::new(&mut display, Pins { scl, sda }, UNCHECKED, &LABELS, Electrical::PLACEHOLDER);
    display.spawn(|_| async move {
        loop {
            bus.start().await;
            let mut message = Vec::new();
            let mut byte = bus.receive().await;
            assert_eq!(byte, Ok(0x3C << 1));
            while byte.is_ok() {
                bus.respond(true).await.unwrap();
                byte = bus.receive().await;
                message.extend(byte);
            }
            assert_eq!(byte.unwrap_err().by, Condition::Stop);
            taken.with(|taken| taken.push(message));
        }
    });
    messages
}

/// The program sets up an SSD1306 of 128 by 32 pixels and fills its memory with
/// the bytes from 0 to 255, twice. Each message is a command after a 0, or 32
/// bytes of data after 40h.
///
/// It gives FREQ half of HCLK's 48 MHz, and runs SCL at 1.92 MHz, for which the
/// chip has 400 kHz at most: both are findings.
#[test]
fn ch32funs_i2c_example_draws_on_a_display() {
    let mut mcu = chip("ch32fun-i2c-oled");
    mcu.sim.allow(FindingKind::UnknownFrequency);
    mcu.sim.allow(FindingKind::ClockFrequency);
    let printed = adapter_add(&mut mcu, "PD6", "");
    let messages = display_add(&mut mcu);
    assert_eq!(mcu.run_until(Time::from_ms(250)), Ok(Stop::Deadline));
    let messages = mcu.sim.with_state(&messages, std::mem::take);
    let (data, commands): (Vec<_>, Vec<_>) =
        messages.into_iter().partition(|message| message[0] == 0x40);
    let pixels: Vec<u8> = data.iter().flat_map(|message| &message[1..]).copied().collect();
    let expected: Vec<u8> = (0..512).map(|index| index as u8).collect();
    // The set-up clears the memory first.
    assert_eq!(pixels, [vec![0; 512], expected].concat());
    assert!(commands.iter().all(|command| command.len() == 2 && command[0] == 0), "{commands:?}");
    // Off to begin with, and on at the end of the set-up.
    let commands: Vec<u8> = commands.iter().map(|command| command[1]).collect();
    assert_eq!(commands[0], 0xAE);
    assert!(commands.contains(&0xAF), "{commands:x?}");
    let text = text_of(&mut mcu, &printed);
    assert!(
        text.ends_with(
            "initializing i2c oled...done.\n\rLooping on test modes...buffer fill with binary\n\r"
        ),
        "{text:?}"
    );
}

/// A controller at 100 kHz writes the target's three registers and reads two of
/// them back. PA2 shows bit 0 of the first.
///
/// The program gives FREQ half of HCLK's 48 MHz, which is a finding.
#[test]
fn ch32funs_i2c_target_example_has_registers() {
    let mut mcu = chip("ch32fun-i2c-slave");
    mcu.sim.allow(FindingKind::UnknownFrequency);
    let [scl, sda] = ["PC2", "PC1"].map(|pad| mcu.pad(pad).unwrap());
    let mut bench = mcu.sim.component_build("M", Some("I2C controller")).on(mcu.rails);
    let controller = Controller::on(&mut bench, Pins { scl, sda });
    let done = bench.spawn(move |cx| async move {
        cx.delay(Time::from_ms(10)).await;
        controller.start().await;
        let mut answers = Vec::new();
        for byte in [0x09 << 1, 0, 0x01, 0x22, 0x33] {
            answers.push(controller.send(byte).await);
        }
        controller.stop().await;
        cx.delay(Time::from_us(100)).await;
        controller.start().await;
        for byte in [0x09 << 1, 1] {
            answers.push(controller.send(byte).await);
        }
        controller.start().await;
        answers.push(controller.send(0x09 << 1 | 1).await);
        (answers, controller.receive_all(2).await)
    });
    assert_eq!(mcu.run_until(Time::from_ms(9)), Ok(Stop::Deadline));
    let led = mcu.pad("PA2").unwrap();
    assert_eq!(mcu.nets().level(led), Level::Low);
    assert_eq!(mcu.run_until(Time::from_ms(15)), Ok(Stop::Deadline));
    let (answers, bytes) = mcu.sim.result_take(&done).unwrap();
    assert_eq!((answers, bytes), (vec![true; 8], vec![0x22, 0x33]));
    assert_eq!(mcu.nets().level(led), Level::High);
}

/// A CH32V003 with a program at 5 V, which ADCCLK needs at 24 MHz: DS V1.8
/// table 3-23. `volts` has what sources hold some pads at.
fn chip_with_inputs(program: &str, volts: &[(&str, f64)]) -> Standalone {
    let mut mcu = chip(program);
    mcu.volts_set(5.0);
    for &(pad, volts) in volts {
        let (net, gnd) = (mcu.pad(pad).unwrap(), mcu.rails.gnd);
        mcu.sim.source_add(net, gnd, volts);
    }
    mcu
}

/// The program converts PD4 by software after each blink of PD0, and prints the
/// result: 1024 x 1.7 V / 5 V is 348.
#[test]
fn ch32funs_adc_example_prints_the_voltage_of_a_pin() {
    let mut mcu = chip_with_inputs("ch32fun-adc-polled", &[("PD4", 1.7)]);
    let received = adapter_add(&mut mcu, "PD6", "");
    assert_eq!(mcu.run_until(Time::from_ms(450)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    assert!(text.ends_with("looping...\n\rCount: 0 adc: 348\n\rCount: 1 adc: 348\n\r"), "{text:?}");
}

/// The ADC converts PA2, PA1, PC4 and PD2 without end as an injected group. The
/// program pulls the first three high, and low a second later. PD2, an analog
/// input, stays at 1024 x 3 V / 5 V, 614.
#[test]
fn ch32funs_injection_example_follows_the_pulls_of_its_pins() {
    let mut mcu = chip_with_inputs("ch32fun-adc-injection", &[("PD2", 3.0)]);
    // It calibrates and starts right after ADON.
    mcu.sim.allow(FindingKind::SetupTime);
    let received = adapter_add(&mut mcu, "PD6", "");
    assert_eq!(mcu.run_until(Time::from_ms(1_100)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    assert_eq!(text, "1: 1023 1023 1023 614\n0: 0 0 0 614\n");
}

/// The program drives its pins high, and a second later low, and reads them
/// with the ADC and as inputs. PA2 has a pull, PC4 and PC1 are open drains, PD2
/// is push-pull, and PA1 is an analog input, which reads as 0.
/// The current of its pull-up leaves 10 mV on PC4 while that is low, which is 2
/// steps of the ADC.
#[test]
fn ch32funs_gpio_and_adc_example_reads_its_pins_back() {
    let mut mcu = chip_with_inputs("ch32fun-gpio-and-adc", &[("PA1", 3.0)]);
    let open_drains = ["PC1", "PC4"].map(|pad| mcu.pad(pad).unwrap());
    let mut board = mcu.sim.component_build("pull-ups", None).on(mcu.rails);
    for net in open_drains {
        let pull_up = board.driver_add(net, Electrical::PLACEHOLDER);
        board.drive(pull_up, Drive::PullUp);
    }
    let received = adapter_add(&mut mcu, "PD6", "");
    assert_eq!(mcu.run_until(Time::from_ms(2_050)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    let high = "1: 1023 614 1023 1023\n   0 1 1 1 1\n\n";
    assert_eq!(text, format!("{high}0: 0 614 2 0\n   0 0 0 0 0\n\n"));
}

/// TIM1's update triggers the ADC every 10 x 1001 cycles of 48 MHz, the DMA
/// stores 128 results, and USART1 sends them: 1024 x 2 V / 5 V is 410.
#[test]
fn ch32funs_timer_example_samples_a_pin_at_a_fixed_rate() {
    let mut mcu = chip_with_inputs("ch32fun-adc-timer", &[("PC4", 2.0)]);
    let received = adapter_add(&mut mcu, "PD6", "");
    // The buffer takes 27 ms to fill, and the bytes 22 ms to send.
    assert_eq!(mcu.run_until(Time::from_ms(27)), Ok(Stop::Deadline));
    let start = "Initializing ADC...\r\nCalibrating ADC...\r\nInitializing timer...\r\n";
    assert_eq!(text_of(&mut mcu, &received), start);
    assert_eq!(mcu.run_until(Time::from_ms(60)), Ok(Stop::Deadline));
    let bytes = mcu.sim.with_state(&received, std::mem::take);
    assert!(bytes.len() >= 256, "{}", bytes.len());
    assert!(bytes[..256].chunks(2).all(|sample| sample == 410_u16.to_le_bytes()), "{bytes:?}");
}

/// Attach a debug probe to SWIO. Returns the text that it takes from the
/// program, which prints through the debug module as ch32fun does by default.
fn terminal_add(mcu: &mut Standalone) -> State<Vec<u8>> {
    let (swio, rails) = (mcu.pad("PD1").unwrap(), mcu.rails);
    let received = mcu.sim.state(Vec::<u8>::new());
    let mut probe = mcu.sim.component_build("probe", None).on(rails);
    let mut terminal = Terminal::new(&mut probe, swio);
    let mut bytes = received.clone();
    probe.spawn(|_| async move {
        loop {
            let text = terminal.receive().await;
            bytes.with(|bytes| bytes.extend(text));
        }
    });
    received
}

/// A debugger takes the text that the program prints.
#[test]
fn ch32fun_prints_to_a_debugger_through_the_debug_module() {
    let mut mcu = chip("ch32fun-systick-debugprintf");
    let received = terminal_add(&mut mcu);
    assert_eq!(mcu.run_until(Time::from_ms(700)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    let start = "\n\nsystick_irq example\ninitializing systick...done.\nBeginning Loop...\n";
    let rest = text.strip_prefix(start).unwrap_or_else(|| panic!("{text:?}"));
    assert!(rest.starts_with("\nMilliseconds taken:\t500\n"), "{rest:?}");
}

/// DATA0 of the debug module.
const DATA0: u32 = 0xE000_00F4;

/// The first print gives up "after ~120ms", as ch32fun.c has it, or "around
/// 200ms", as ch32fun.h has it, and says so in bit 6. Later ones return at
/// once, so the pins then toggle every 250 ms.
#[test]
fn ch32fun_gives_up_printing_without_a_debugger() {
    let mut mcu = chip("ch32fun-systick-debugprintf");
    assert_eq!(mcu.run_until(Time::from_ms(1_200)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(DATA0, Size::Word).unwrap() & 0xC0, 0xC0);
    let history = mcu.nets().history(mcu.pad("PD0").unwrap());
    let rises: Vec<_> = history.iter().filter(|(_, level)| *level == Level::High).collect();
    let [&(first, _), &(second, _), ..] = rises[..] else { panic!("{history:?}") };
    // The program waits 100 ms before it prints.
    let gave_up = first.as_ps() - Time::from_ms(100).as_ps();
    let around = Time::from_ms(100).as_ps()..Time::from_ms(220).as_ps();
    assert!(around.contains(&gave_up), "it gave up after {gave_up} ps");
    let period = second.as_ps() - first.as_ps();
    let around = Time::from_ms(500).as_ps()..Time::from_ms(502).as_ps();
    assert!(around.contains(&period), "the pins have a period of {period} ps: {history:?}");
}

/// The program erases the page at 0x0800_3700 and programs it from the buffer.
/// It prints that "Test results: PASS" if it reads back what it wrote.
#[test]
fn ch32funs_flash_example_programs_a_page() {
    let mut mcu = chip("ch32fun-flashtest");
    let received = adapter_add(&mut mcu, "PD6", "");
    // It ends in a loop.
    assert_eq!(mcu.run_until(Time::from_ms(300)), Ok(Stop::Halted));
    let text = text_of(&mut mcu, &received);
    assert!(text.ends_with("\n\nTest results: PASS\n"), "{text}");
    for n in 0..16 {
        assert_eq!(mcu.read(0x0800_3700 + 4 * n, Size::Word), Ok(0xABCD_1234 + n));
    }
}

/// The program goes into Standby mode after 5 s, and the automatic wake-up
/// wakes it every 2.048 s: 64 counts of the LSI over 4096.
///
/// The probe has no answer in Standby mode, for which the program waits 5 s
/// first. So it misses the last character of each text, which goes out on its
/// own: when the chip wakes, ch32fun's SystemInit() clears it.
#[test]
fn ch32funs_standby_example_wakes_by_itself() {
    let mut mcu = chip("ch32fun-standby-autowake");
    assert_eq!(mcu.run_until(Time::from_ms(4_990)), Ok(Stop::Deadline));
    let received = terminal_add(&mut mcu);
    assert_eq!(mcu.run_until(Time::from_ms(5_100)), Ok(Stop::Deadline));
    let text = text_of(&mut mcu, &received);
    assert_eq!(text, "\r\n\r\nlow power example\r\n\r\nentering sleep loop\r");
    assert!(mcu.cpu.sleeping());
    for wakes in 0..3 {
        let end = Time::from_ms(5_100 + 2_048 * (wakes + 1));
        assert_eq!(mcu.run_until(end), Ok(Stop::Deadline));
        assert_eq!(text_of(&mut mcu, &received), format!("\r\nawake, {wakes}\r"));
        assert!(mcu.cpu.sleeping());
    }
}

/// The segments of a program.
fn segments(program: &str) -> Vec<Segment> {
    let path = format!("{}/tests/third_party/{program}.elf", env!("CARGO_MANIFEST_DIR"));
    elf_parse(&std::fs::read(path).unwrap(), EM_RISCV).unwrap()
}

/// A chip as shipped, with twiboot for its boot loader.
fn twiboot_chip() -> Standalone {
    let config = Config::new(device()).params(Param::Typical);
    Standalone::new(config.boot_loader(&segments("twiboot")).unwrap()).unwrap()
}

const I2C1_STAR1: u32 = 0x4000_5414;

/// twiboot's I2C address, for a write.
const TWIBOOT: u8 = 0x29 << 1;

/// Send `bytes` to twiboot. Returns which it acknowledged.
async fn twiboot_send(controller: &Controller, bytes: &[u8]) -> Vec<bool> {
    controller.start().await;
    let mut answers = vec![controller.send(TWIBOOT).await];
    for &byte in bytes {
        answers.push(controller.send(byte).await);
    }
    answers
}

/// What twiboot answers to the command `bytes`, if the controller lets it have
/// `pause` after its address.
async fn twiboot_ask(controller: &Controller, bytes: &[u8], count: usize, pause: Time) -> Vec<u8> {
    let answers = twiboot_send(controller, bytes).await;
    assert!(answers.iter().all(|&answer| answer), "{bytes:x?}: {answers:?}");
    controller.start().await;
    assert!(controller.send(TWIBOOT | 1).await);
    controller.cx.delay(pause).await;
    let answer = controller.receive_all(count).await;
    controller.stop().await;
    answer
}

/// twiboot's command for the flash at `offset`.
fn twiboot_flash(offset: usize) -> Vec<u8> {
    [&[0x02, 0x01][..], &(offset as u32).to_be_bytes()].concat()
}

/// How long the controller waits after the address of a read. twiboot has
/// NOSTRETCH set and has its first byte ready after about 20 us.
const PAUSE: Time = Time::from_us(30);

/// twiboot runs from the system memory. An I2C controller asks it for its
/// version and the chip's, has it program ch32fun's blink into the flash page
/// by page, reads that back and has it started.
#[test]
fn twiboot_programs_the_flash_over_i2c_and_starts_the_program() {
    let mut image = Vec::new();
    for Segment { addr, data } in segments("ch32fun-blink") {
        image.resize(image.len().max(addr as usize + data.len()), 0xFF);
        image[addr as usize..][..data.len()].copy_from_slice(&data);
    }
    image.resize(image.len().next_multiple_of(64), 0xFF);
    let mut mcu = twiboot_chip();
    let [scl, sda] = ["PC2", "PC1"].map(|pad| mcu.pad(pad).unwrap());
    let mut bench = mcu.sim.component_build("M", Some("I2C controller")).on(mcu.rails);
    let controller = Controller::on(&mut bench, Pins { scl, sda });
    let program = image.clone();
    let done = bench.spawn(move |cx| async move {
        // It waits for 200 ms first.
        cx.delay(Time::from_ms(210)).await;
        let version = twiboot_ask(&controller, &[0x01], 12, PAUSE).await;
        let chip = twiboot_ask(&controller, &[0x02, 0x00, 0, 0, 0, 0], 12, PAUSE).await;
        for (page, data) in (0..).zip(program.chunks(64)) {
            let command = [&twiboot_flash(64 * page)[..], data].concat();
            let answers = twiboot_send(&controller, &command).await;
            assert!(answers.iter().all(|&answer| answer), "page {page}: {answers:?}");
            controller.stop().await;
            // It erases and programs the page, each in 3 ms.
            cx.delay(Time::from_ms(7)).await;
        }
        let command = twiboot_flash(0);
        let read = twiboot_ask(&controller, &command, program.len(), PAUSE).await;
        twiboot_send(&controller, &[0x01, 0x80]).await;
        controller.stop().await;
        (version, chip, read, cx.now())
    });
    assert_eq!(mcu.run_until(Time::from_ms(1_000)), Ok(Stop::Deadline));
    let (version, chip, read, started) = mcu.sim.result_take(&done).unwrap();
    assert_eq!(version, b"TWIBOOT v4.0");
    // The chip ID, the flash's 16 KB and the 64 bytes of a page.
    assert_eq!(chip, [0x00, 0x30, 0x05, 0x00, 0, 0, 0x40, 0, 0, 64, 0, 0]);
    assert!(read == image, "the program reads back");
    assert!(started < Time::from_ms(700), "{started}");
    let pads = ["PC0", "PD0", "PD4", "PD6"];
    for pad in pads {
        let history = mcu.nets().history(mcu.pad(pad).unwrap());
        let toggles = history.iter().filter(|(time, _)| *time > started).count();
        assert!(toggles >= 2, "{pad} blinks: {history:?}");
    }
}

/// At 100 kHz without a pause after the address, SCL rises for the first bit 5
/// us after ADDR. RM V1.9 section 13.5.4 has that as an underrun, which sets
/// OVR. twiboot reads I2C_STAR1 and I2C_DATAR to clear it, but OVR is "RW0": it
/// stays set, and twiboot sends nothing more.
// TODO: check on hardware.
#[test]
fn twiboot_cannot_answer_a_controller_that_does_not_pause() {
    let mut mcu = twiboot_chip();
    let [scl, sda] = ["PC2", "PC1"].map(|pad| mcu.pad(pad).unwrap());
    let mut bench = mcu.sim.component_build("M", Some("I2C controller")).on(mcu.rails);
    let controller = Controller::on(&mut bench, Pins { scl, sda });
    let done = bench.spawn(move |cx| async move {
        cx.delay(Time::from_ms(210)).await;
        twiboot_ask(&controller, &[0x01], 12, Time::ZERO).await
    });
    assert_eq!(mcu.run_until(Time::from_ms(220)), Ok(Stop::Deadline));
    assert_eq!(mcu.sim.result_take(&done).unwrap(), [0; 12]);
    assert_ne!(mcu.read(I2C1_STAR1, Size::Word).unwrap() & 1 << 11, 0, "OVR");
}

/// Without a command, twiboot starts the program 200 ms and a second after the
/// reset. It counts them with SysTick, at the HSI's 24 MHz divided by 3.
#[test]
fn twiboot_starts_the_program_after_a_second_without_a_command() {
    let mut mcu = twiboot_chip();
    mcu.load(&segments("ch32fun-blink")).unwrap();
    assert_eq!(mcu.run_until(Time::from_ms(1_250)), Ok(Stop::Deadline));
    let history = mcu.nets().history(mcu.pad("PC0").unwrap());
    let (output, _) = history[1];
    assert!(output > Time::from_ms(1_200) && output < Time::from_ms(1_210), "{history:?}");
}
