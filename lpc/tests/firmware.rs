//! Firmware written with NXP's MCUXpresso SDK, whose start-up code and drivers
//! run unchanged. `firmware/build.sh` builds it.

use microsim_core::peripheral::Size as AccessSize;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::units::Voltage;
use microsim_devices::usb::Host;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_parts::memory::eeprom_24xx::{self, Size};
use microsim_parts::memory::w25q16jv::{self, Part, Timing};

use crate::bench::{Bench, PMC, SYSCON};

/// Pressing the button `button` for 10 ms.
fn press(b: &mut Bench, button: DriverId) {
    b.drive(button, Drive::Low);
    b.wait(Time::from_ms(10)).unwrap();
    b.drive(button, Drive::HighZ);
    b.wait(Time::from_ms(10)).unwrap();
}

/// `firmware/blink.c`: the clock driver has the core run at 96 MHz, and SysTick
/// toggles PIO1_6 every 50 ms.
#[test]
fn firmware_with_the_sdk_blinks_a_pin() {
    let mut b = Bench::running(include_bytes!("firmware/blink.elf"));
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(["PIO1_6", "PIO1_7", "PIO1_4"].map(|pad| b.level(pad)), [Level::High; 3]);
    for n in 0..4 {
        b.wait(Time::from_ms(48)).unwrap();
        assert_eq!(b.level("PIO1_6") == Level::High, n % 2 == 0, "before tick {n}");
        b.wait(Time::from_ms(2)).unwrap();
        assert_eq!(b.level("PIO1_6") == Level::Low, n % 2 == 0, "after tick {n}");
    }
    assert_eq!(b.findings(), []);
}

/// `firmware/blink.c`: the drivers of the PINT and the GINT call the program
/// back when a button is pressed, and when two are.
#[test]
fn firmware_with_the_sdk_has_interrupts_of_its_buttons() {
    let mut b = Bench::running(include_bytes!("firmware/blink.elf"));
    let [user, wake] = ["PIO1_9", "PIO1_18"].map(|pad| b.driver_add(pad));
    b.wait(Time::from_ms(1)).unwrap();
    for level in [Level::Low, Level::High] {
        press(&mut b, user);
        assert_eq!(b.level("PIO1_4"), level);
    }
    press(&mut b, wake);
    assert_eq!(b.level("PIO1_7"), Level::High);
    b.drive(wake, Drive::Low);
    press(&mut b, user);
    assert_eq!(b.level("PIO1_7"), Level::Low);
    assert_eq!(b.findings(), []);
}

/// A bit at 115200 baud.
fn baud() -> Time {
    Time::from_ps(1_000_000_000_000 / 115_200)
}

/// The characters that TXD, on PIO0_30, has carried since `from`, each in the
/// middle of its bits.
fn text(b: &Bench, from: Time) -> String {
    let (net, nets) = (b.0.pad("PIO0_30").unwrap(), b.0.sim.nets());
    let high = |time| nets.level_at(net, time) == Level::High;
    let (mut text, mut at) = (String::new(), from);
    let falls: Vec<_> =
        nets.changes_in(net, from..).filter(|change| change.to == Level::Low).collect();
    for fall in falls.into_iter().map(|change| change.time) {
        if fall < at {
            continue;
        }
        let middle = |bit: u64| fall + Time::from_ps(baud().as_ps() * (2 * bit + 1) / 2);
        let byte = (0..8).map(|bit| u8::from(high(middle(bit + 1))) << bit).sum::<u8>();
        assert!(high(middle(9)), "a stop bit after {text:?}");
        text.push(byte.into());
        at = middle(9);
    }
    text
}

/// `firmware/hello.c`: the USART driver has its characters go out at 115200
/// baud, and the interrupt of the receive FIFO brings it those that come in.
#[test]
fn firmware_with_the_sdk_talks_over_a_usart() {
    let mut b = Bench::running(include_bytes!("firmware/hello.elf"));
    let rxd = b.driver_add("PIO0_29");
    b.drive(rxd, Drive::High);
    b.wait(Time::from_ms(4)).unwrap();
    assert_eq!(text(&b, Time::ZERO), "Hello from the LPC55S69\r\n");
    let from = b.0.now();
    for byte in *b"HAL" {
        for bit in 0..10 {
            let high = (u32::from(byte) << 1 | 1 << 9) >> bit & 1 != 0;
            b.drive(rxd, if high { Drive::High } else { Drive::Low });
            b.wait(baud()).unwrap();
        }
    }
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(text(&b, from), "IBM");
    assert_eq!(b.findings(), []);
}

/// `firmware/flash.c`: the SPI driver writes to a flash chip at 24 MHz, and
/// reads from it by the interrupts of the FIFOs.
#[test]
fn firmware_with_the_sdk_writes_to_a_flash_chip() {
    let mut b = Bench::running(include_bytes!("firmware/flash.elf"));
    let pads = ["PIO1_1", "PIO1_2", "PIO0_26", "PIO1_3"];
    let [cs, clk, di, r#do] = pads.map(|pad| b.0.pad(pad).unwrap());
    let [wp, hold] = ["WP", "HOLD"].map(|name| b.0.sim.net_add(name));
    for net in [cs, wp, hold] {
        let pull = b.net_driver_add(net);
        b.drive(pull, Drive::PullUp);
    }
    let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
    let rails = b.0.rails;
    let mut board = b.0.sim.component_build("U2", Some("W25Q16JV")).on(rails);
    w25q16jv::add(&mut board, pins, Part::Iq, Timing::MAX_3V0, &[]);
    b.wait(Time::from_ms(10)).unwrap();
    assert_eq!(text(&b, Time::ZERO), "EF4015 is the flash\r\n");
    // Two periods of the function clock of 48 MHz. The first change is that of
    // the pin, which had floated.
    let edges: Vec<_> = b.0.sim.nets().changes_in(clk, Time::ZERO..).skip(1).take(3).collect();
    assert!((edges[2].time - edges[0].time).as_ps().abs_diff(1_000_000 / 24) < 100);
    assert_eq!(b.findings(), []);
}

/// `firmware/eeprom.c`: the I2C driver writes to an EEPROM at 400 kHz, waits
/// until it acknowledges again, and reads from it by the interrupt.
#[test]
fn firmware_with_the_sdk_writes_to_an_eeprom() {
    let mut b = Bench::running(include_bytes!("firmware/eeprom.elf"));
    let [sda, scl] = ["PIO0_13", "PIO0_14"].map(|pad| b.0.pad(pad).unwrap());
    let ground = b.0.sim.net_add("GND");
    let low = b.net_driver_add(ground);
    b.drive(low, Drive::Low);
    for net in [sda, scl] {
        let pull = b.net_driver_add(net);
        b.drive(pull, Drive::PullUp);
    }
    let pins = eeprom_24xx::Pins { a0: ground, a1: ground, a2: ground, scl, sda, wp: ground };
    let rails = b.0.rails;
    let mut board = b.0.sim.component_build("U2", Some("24LC256")).on(rails);
    let timing = eeprom_24xx::Timing::VCC_2V5;
    let blank = vec![0xFF; Size::Kbit256.bytes()];
    let eeprom = eeprom_24xx::add(&mut board, pins, Size::Kbit256, timing, blank);
    b.wait(Time::from_ms(15)).unwrap();
    let expected = "The EEPROM remembers\r\n";
    assert_eq!(text(&b, Time::ZERO), expected);
    let memory = eeprom.memory(&mut b.0.sim);
    assert_eq!(&memory[0x1238..][..expected.len()], expected.as_bytes());
    assert_eq!(b.findings(), []);
}

/// `firmware/timers.c`: the driver of the CTIMER gives a PWM signal and
/// captures a pulse, and that of the MRT times one of twice the length.
#[test]
fn firmware_with_the_sdk_measures_a_pulse_with_a_timer() {
    let mut b = Bench::running(include_bytes!("firmware/timers.elf"));
    let input = b.driver_add("PIO0_1");
    b.drive(input, Drive::Low);
    b.wait(Time::from_ms(1)).unwrap();
    // Its edges in a millisecond, of 50 us each.
    let start = b.0.now();
    b.wait(Time::from_ms(1)).unwrap();
    let pwm = b.0.sim.nets().changes_in(b.0.pad("PIO0_0").unwrap(), start..);
    let edges: Vec<_> = pwm.map(|change| (change.time, change.to)).collect();
    assert!((39..=41).contains(&edges.len()), "{}", edges.len());
    for pair in edges.windows(2) {
        let length = (pair[1].0 - pair[0].0).as_ps() / 1000;
        let expected = if pair[0].1 == Level::High { 12_500 } else { 37_500 };
        assert!(length.abs_diff(expected) < 30, "{:?} for {length} ns", pair[0].1);
    }
    for length in [100, 730] {
        let start = b.0.now();
        b.drive(input, Drive::High);
        b.wait(Time::from_us(length)).unwrap();
        b.drive(input, Drive::Low);
        b.wait(Time::from_ms(3)).unwrap();
        let answer = b.0.sim.nets().changes_in(b.0.pad("PIO1_6").unwrap(), start..);
        let [up, down] = answer.map(|change| change.time).collect::<Vec<_>>()[..] else {
            panic!("it does not answer with a pulse");
        };
        let answer = (down - up).as_ps() / 1_000_000;
        assert!(answer.abs_diff(2 * length) <= 4, "{answer} us for {length} us");
    }
    assert_eq!(b.findings(), []);
}

/// `firmware/pwm.c`: the driver of the SCTimer gives a PWM signal, and captures
/// pulses whose lengths it takes as the duty cycle.
#[test]
fn firmware_with_the_sdk_gives_a_signal_with_the_sctimer() {
    let mut b = Bench::running(include_bytes!("firmware/pwm.elf"));
    let input = b.driver_add("PIO0_0");
    b.drive(input, Drive::Low);
    b.wait(Time::from_ms(2)).unwrap();
    for length in [250, 700, 30] {
        if length != 250 {
            b.drive(input, Drive::High);
            b.wait(Time::from_us(length)).unwrap();
            b.drive(input, Drive::Low);
            b.wait(Time::from_ms(2)).unwrap();
        }
        let start = b.0.now();
        b.wait(Time::from_ms(5)).unwrap();
        let signal = b.0.sim.nets().changes_in(b.0.pad("PIO0_2").unwrap(), start..);
        let edges: Vec<_> = signal.map(|change| (change.time, change.to)).collect();
        assert!((9..=11).contains(&edges.len()), "{}", edges.len());
        for pair in edges.windows(2) {
            let taken = (pair[1].0 - pair[0].0).as_ps() / 1000;
            let high = 1000 * length;
            let expected = if pair[0].1 == Level::High { high } else { 1_000_000 - high };
            assert!(taken.abs_diff(expected) < 30, "{:?} for {taken} ns", pair[0].1);
        }
    }
    assert_eq!(b.findings(), []);
}

/// `firmware/meter.c`: the driver of the ADC calibrates it, a CTIMER triggers
/// its conversions and that of the DMA collects the results.
#[test]
fn firmware_with_the_sdk_measures_voltages() {
    let mut b = Bench::running(include_bytes!("firmware/meter.elf"));
    for (pad, mv) in [("PIO0_23", 900), ("PIO0_10", 2700)] {
        let driver = b.driver_add(pad);
        b.drive(driver, Drive::Voltage(Voltage::from_mv(mv)));
    }
    b.wait(Time::from_ms(15)).unwrap();
    assert_eq!(text(&b, Time::ZERO), "4000 C000\n");
    assert_eq!(b.findings(), []);
}

/// `firmware/logic.c`: the drivers of the PLU, the comparator and the CRC
/// engine set them up, and two of them call the program back.
#[test]
fn firmware_with_the_sdk_uses_the_plu_the_comparator_and_the_crc_engine() {
    let mut b = Bench::running(include_bytes!("firmware/logic.elf"));
    let inputs = ["PIO1_31", "PIO1_30", "PIO0_17"].map(|pad| b.driver_add(pad));
    for input in inputs {
        b.drive(input, Drive::Low);
    }
    let analog = b.driver_add("PIO0_0");
    b.drive(analog, Drive::Voltage(Voltage::from_mv(1000)));
    b.wait(Time::from_ms(2)).unwrap();
    // The check value of CRC-32.
    assert_eq!(text(&b, Time::ZERO), "CBF43926\n");
    for mv in [2000, 1700, 3000, 1000] {
        b.drive(analog, Drive::Voltage(Voltage::from_mv(mv)));
        b.wait(Time::from_us(20)).unwrap();
        assert_eq!(b.level("PIO1_6") == Level::High, mv > 1850, "{mv} mV");
    }
    assert_eq!(b.level("PIO1_4"), Level::Low);
    for bits in 0..8_u32 {
        for (n, &input) in inputs.iter().enumerate() {
            b.drive(input, if bits >> n & 1 != 0 { Drive::High } else { Drive::Low });
        }
        b.wait(Time::from_us(20)).unwrap();
        assert_eq!(b.level("PIO0_27") == Level::High, bits.count_ones() % 2 == 1, "{bits:#b}");
    }
    assert_eq!(b.level("PIO1_4"), Level::High);
    assert_eq!(b.findings(), []);
}

/// `firmware/digest.c`: NXP's `fsl_hashcrypt.c` and `fsl_rng.c` give the
/// digests of FIPS 180's "abc" and of 1000 times "a", the results of NIST SP
/// 800-38A, and what was encrypted with a random key back.
#[test]
fn firmware_with_the_sdk_hashes_and_encrypts() {
    let mut b = Bench::running(include_bytes!("firmware/digest.elf"));
    b.wait(Time::from_ms(12)).unwrap();
    let expected = "AA9993E36\nB41EDECE4\nC41EDECE4\nDF5D3D585\nE9806F66B\nF00000001\nG00000001\n\
                    HAE2D8A57\n";
    assert_eq!(text(&b, Time::ZERO), expected);
    assert_eq!(b.findings(), []);
}

/// `firmware/vault.c`: NXP's `fsl_puf.c` has the keys back from their key codes
/// once the PUF was off for as long as it takes, and AES has the result of NIST
/// SP 800-38A with a hidden one.
#[test]
fn firmware_with_the_sdk_wraps_its_keys_with_the_puf() {
    let mut b = Bench::running(include_bytes!("firmware/vault.elf"));
    b.wait(Time::from_ms(700)).unwrap();
    let successes: String = ('A'..='N').map(|name| format!("{name}00000001\n")).collect();
    assert_eq!(text(&b, Time::ZERO), successes + "O3AD77BB4\n");
    assert_eq!(b.findings(), []);
}

/// `firmware/secret.c`: with NXP's `fsl_prince.c` the program reads what PRINCE
/// has encrypted in the flash, with a key and an IV of the PUF.
#[test]
fn firmware_with_the_sdk_encrypts_its_flash() {
    let mut b = Bench::running(include_bytes!("firmware/secret.elf"));
    b.wait(Time::from_ms(800)).unwrap();
    let successes: String = ('A'..='I').map(|name| format!("{name}00000001\n")).collect();
    assert_eq!(text(&b, Time::ZERO), successes);
    assert_eq!(b.findings(), []);
    // SR_ENABLE1.
    b.write(0x4003_502C, 0);
    let fault = b.0.read(0x4_8000, AccessSize::Word).unwrap_err().to_string();
    assert!(fault.contains("PRINCE does not decrypt"), "{fault}");
}

/// `firmware/update.c`: NXP's `fsl_iap.c` calls the functions of the boot ROM,
/// with which the program counts its starts in the flash. `FFR_Init` reads the
/// ping and the pong page of a new chip.
#[test]
fn firmware_with_the_sdk_updates_the_flash_with_the_boot_rom() {
    let mut b = Bench::running(include_bytes!("firmware/update.elf"));
    for starts in 0..3 {
        let start = b.0.sim.now();
        b.wait(Time::from_ms(12)).unwrap();
        assert_eq!(text(&b, start), format!("K631\nU001\nN00{starts}\nD000\n"));
        // SWRRESETENABLE of the PMC's RESETCTRL, and SWR_RESET of SYSCON.
        b.write(PMC + 0x8, 1 << 3);
        b.write(SYSCON + 0x160, 0x5A00_0001);
    }
    assert_eq!(b.findings(), []);
}

/// The times of the edges on `pad`, and that between two of them in the middle
/// of the run, in nanoseconds.
fn edges(b: &Bench, pad: &str) -> (usize, u64) {
    let changes = b.0.sim.nets().changes_in(b.0.pad(pad).unwrap(), Time::ZERO..);
    let times: Vec<_> = changes.map(|change| change.time.as_ps() / 1000).collect();
    let middle = times.len() / 2;
    (times.len(), times[middle + 1] - times[middle])
}

/// `firmware/watch.c`: the drivers of UTICK, the OS event timer and the RTC
/// call the program back in time, and that of the watchdog keeps it from
/// resetting the chip until the alarm of the RTC.
#[test]
fn firmware_with_the_sdk_runs_the_low_power_timers() {
    let mut b = Bench::running(include_bytes!("firmware/watch.elf"));
    b.wait(Time::from_ms(1990)).unwrap();
    for (pad, count, period) in [
        ("PIO1_6", 3970..=3980, 500_000),
        ("PIO1_4", 197..=199, 328 * 1_000_000 / 32_768 * 1000),
        ("PIO1_7", 81..=82, 25 * 1_000_000 / 1024 * 1000),
    ] {
        let (edges, length) = edges(&b, pad);
        assert!(count.contains(&edges), "{edges} on {pad}");
        assert!(length.abs_diff(period) < 60_000, "{length} ns on {pad}");
    }
    assert_eq!(b.level("PIO1_5"), Level::Low);
    b.wait(Time::from_ms(50)).unwrap();
    assert_eq!(b.level("PIO1_5"), Level::High);
    // The program does not start the timers again.
    let (toggles, _) = edges(&b, "PIO1_6");
    b.wait(Time::from_ms(100)).unwrap();
    assert_eq!(edges(&b, "PIO1_6").0, toggles);
    assert_eq!(b.findings(), []);
}

/// `firmware/sleep.c`: NXP's `fsl_power.c` has the program in deep-sleep mode
/// but for some microseconds after each alarm of the RTC, every second, and
/// after a press of a button.
#[test]
fn firmware_with_the_sdk_sleeps_deeply() {
    let mut b = Bench::running(include_bytes!("firmware/sleep.elf"));
    let button = b.driver_add("PIO0_1");
    b.drive(button, Drive::Low);
    b.wait(Time::from_ms(500)).unwrap();
    for (press, levels) in [
        (None, [Level::Low, Level::High]),
        (Some(Drive::High), [Level::High, Level::High]),
        (None, [Level::High, Level::Low]),
    ] {
        match press {
            Some(press) => b.drive(button, press),
            None => b.wait(Time::from_ms(990)).map(drop).unwrap(),
        }
        b.wait(Time::from_ms(5)).unwrap();
        assert_eq!(["PIO1_5", "PIO1_6"].map(|pad| b.level(pad)), levels);
        assert_eq!(b.level("PIO1_4"), Level::Low);
    }
    let awake = b.0.sim.nets().changes_in(b.0.pad("PIO1_4").unwrap(), Time::ZERO..);
    let times: Vec<_> = awake.map(|change| change.time.as_ps() / 1_000_000).collect();
    // The first edge is as the program first goes to sleep.
    assert_eq!(times.len(), 7);
    assert!(times[1..].chunks(2).all(|awake| awake[1] - awake[0] < 50), "{times:?}");
    assert!((64..90).contains(&(times[3] - 1_495_000)), "{times:?}");
    assert_eq!(b.findings(), []);
}

/// `firmware/doze.c`: NXP's `fsl_power.c` has the program in deep power-down
/// mode, until an alarm of the RTC every second or a wake-up pin, and tells
/// which it was. The RAM that the mode retains has how often.
#[test]
fn firmware_with_the_sdk_powers_down_deeply() {
    let mut b = Bench::running(include_bytes!("firmware/doze.elf"));
    let button = b.driver_add("PIO1_1");
    b.drive(button, Drive::Low);
    let levels = |b: &Bench| {
        ["PIO1_4", "PIO1_5", "PIO1_6", "PIO1_7", "PIO1_8"].map(|pad| b.level(pad) == Level::High)
    };
    b.wait(Time::from_us(500)).unwrap();
    assert_eq!(levels(&b), [true, false, false, false, false]);
    b.wait(Time::from_ms(500)).unwrap();
    assert_eq!(b.level("PIO1_4"), Level::Floating);
    // The alarm a second after the start, and the button 400 ms later.
    b.wait(Time::from_ms(505)).unwrap();
    assert_eq!(levels(&b), [true, false, true, true, false]);
    b.wait(Time::from_ms(400)).unwrap();
    assert_eq!(b.level("PIO1_4"), Level::Floating);
    b.drive(button, Drive::High);
    b.wait(Time::from_us(5_500)).unwrap();
    assert_eq!(levels(&b), [true, true, false, false, true]);
    b.wait(Time::from_ms(595)).unwrap();
    assert_eq!(levels(&b), [true, false, true, true, true]);
    assert_eq!(b.findings(), []);
}

/// Have `host` enumerate the serial port `firmware/serial/serial.c` on `b`,
/// twice, and send it text: what comes back, and the port's name.
fn serial_port(mut b: Bench, mut host: Host) -> (Bench, Vec<String>) {
    let mut script = b.0.sim.component_build("the host's script", None);
    let mut port = AcmPort::new(&mut script, &host);
    let task = script.spawn(|cx| async move {
        cx.delay(Time::from_ms(5)).await;
        let mut texts = Vec::new();
        for text in ["hello, usb! ".repeat(12), "and again".to_owned()] {
            let found = host.enumerate(5).await.unwrap();
            assert_eq!((found.device.vendor, found.device.product), (0xCAFE, 0x5569));
            port.open(&found, LineCoding::new(115_200)).await.unwrap();
            port.send(text.as_bytes()).await;
            let echo = port.bytes_receive(text.len()).await;
            port.close().await.unwrap();
            texts.extend([found.strings[&2].clone(), String::from_utf8(echo).unwrap()]);
        }
        texts
    });
    b.wait(Time::from_ms(300)).unwrap();
    let texts = b.0.sim.result_take(&task).expect("the host is done");
    (b, texts)
}

/// `firmware/serial/serial.c`: TinyUSB's driver of USB0 enumerates and echoes
/// on a serial port, from the FRO.
#[test]
fn firmware_with_tinyusb_is_a_serial_port_on_usb0() {
    let mut b = Bench::running(include_bytes!("firmware/serial.elf"));
    let (host, _) = b.usb_host();
    let (b, texts) = serial_port(b, host);
    let name = "LPC55S69 serial port";
    assert_eq!(texts, [name, &"HELLO, USB! ".repeat(12), name, "AND AGAIN"]);
    assert_eq!(b.findings(), []);
}

/// The same on USB1, whose PHY has a crystal of 16 MHz, on a full-speed host.
#[test]
fn firmware_with_tinyusb_is_a_serial_port_on_usb1() {
    let mut b = Bench::running(include_bytes!("firmware/serial1.elf"));
    b.crystal_add("XTAL32M", 16_000_000, Some(Time::from_us(300)));
    let (host, _) = b.usb1_host();
    let (b, texts) = serial_port(b, host);
    let name = "LPC55S69 serial port";
    assert_eq!(texts, [name, &"HELLO, USB! ".repeat(12), name, "AND AGAIN"]);
    assert_eq!(b.findings(), []);
}

/// `firmware/pair`: CPU0 starts CPU1, which answers numbers with their squares
/// through the mailbox and toggles PIO1_6 every millisecond, until CPU0 stops
/// it.
#[test]
fn firmware_with_the_sdk_runs_on_both_cpus() {
    let mut b = Bench::running(include_bytes!("firmware/pair.elf"));
    b.wait(Time::from_ms(20)).unwrap();
    assert_eq!(text(&b, Time::ZERO), "1 4 9 16 25 ");
    assert_eq!(b.level("PIO1_7"), Level::High);
    let pad = b.0.pad("PIO1_6").unwrap();
    let toggles: Vec<_> =
        b.0.sim.nets().changes_in(pad, Time::ZERO..).map(|change| change.time).collect();
    assert!((9..=12).contains(&toggles.len()), "{toggles:?}");
    for pair in toggles.windows(2).skip(1) {
        let apart = (pair[1] - pair[0]).as_ps().abs_diff(Time::from_ms(1).as_ps());
        assert!(apart < Time::from_us(1).as_ps(), "{apart} ps");
    }
    assert_eq!(b.findings(), []);
}
