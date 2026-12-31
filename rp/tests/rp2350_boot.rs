//! The RP2350 starting from its own boot ROM and a flash, on a board like a
//! Raspberry Pi Pico 2.
//!
//! The images of the ROM are Raspberry Pi's, see `bootrom/README.md`. Sections
//! are those of the RP2350 datasheet, build f6dffdf503a8.

use microsim_core::Fault;
use microsim_core::chip::oscillator::{self, Pins};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Element, Level};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, EM_RISCV, elf_parse};
use microsim_parts::logic::hc595;
use microsim_rp::rp2350::{Config, Param, Standalone, Stop, device};

use crate::rp2350::unmodelled;
use crate::rp2350_flash::board_of;
use crate::rp2350_i2c::{PORT, pcf8574_add};

/// The boot ROM of each revision.
const A2: &[u8] = include_bytes!("bootrom/A2.bin");
const A3: &[u8] = include_bytes!("bootrom/A3.bin");
const A4: &[u8] = include_bytes!("bootrom/A4.bin");

const RISCV: &[u8] = include_bytes!("firmware/pico2-riscv.elf");
const ARM: &[u8] = include_bytes!("firmware/pico2-arm.elf");
const SERIAL: &[u8] = include_bytes!("firmware/pico2-serial.elf");

const SENSORS: &[u8] = include_bytes!("firmware/pico2-sensors.elf");

const FLASH: u32 = 0x1000_0000;

/// What the flash holds with the program `elf`, for a processor of `machine`.
fn image(elf: &[u8], machine: u16) -> Vec<u8> {
    let mut image = Vec::new();
    for segment in elf_parse(elf, machine).unwrap() {
        let start = (segment.addr - FLASH) as usize;
        image.resize(image.len().max(start + segment.data.len()), 0xFF);
        image[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    image
}

/// The board with `rom` in the chip and `image` in its flash.
fn board(rom: &[u8], image: &[u8]) -> Standalone {
    let config = Config::new(device(), rom).part("RP2350A").params(Param::Typical);
    // At 27 °C the temperature sensor has 0.706 V (section 12.4.6).
    let mut mcu = board_of(config.temperature(27.0), image);
    let [input, output] = ["XIN", "XOUT"].map(|pin| mcu.pad(pin).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.component_build("Y1", None);
    let crystal = Crystal::new(Frequency::from_mhz(12));
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(15));
    mcu
}

/// Run for `ms` milliseconds.
fn run(mcu: &mut Standalone, ms: u64) -> Result<Stop, Fault> {
    mcu.run_until(mcu.now() + Time::from_ms(ms))
}

/// The boot ROM finds the image in the flash and starts it. The Pico SDK then
/// sets the chip up, and `main` toggles the LED and sleeps for a millisecond in
/// turn, which the SDK does until an alarm of TIMER0. `sleep_ms` sleeps "at
/// least" as long as asked, and the SDK needs some microseconds for it.
fn assert_starts(rom: &[u8]) {
    let mut mcu = board(rom, &image(RISCV, EM_RISCV));
    run(&mut mcu, 28).unwrap();
    let led = mcu.nets().history(mcu.pad("GPIO25").unwrap());
    let rises: Vec<_> = led.iter().filter(|(_, to)| *to == Level::High).collect();
    let period = rises[1].0.as_ps() - rises[0].0.as_ps();
    assert!((2_000_000_000..2_020_000_000).contains(&period), "{period}");
}

#[test]
fn a_program_with_the_pico_sdk_starts_from_the_flash_on_an_a2() {
    assert_starts(A2);
}

#[test]
fn a_program_with_the_pico_sdk_starts_from_the_flash_on_an_a3() {
    assert_starts(A3);
}

#[test]
fn a_program_with_the_pico_sdk_starts_from_the_flash_on_an_a4() {
    assert_starts(A4);
}

/// Section 5.1.20: the ROM reboots into the other architecture for an image of
/// that. The Cortex-M33 has no model.
#[test]
fn an_image_for_the_cortex_m33_stops_the_run() {
    let mut mcu = board(A4, &image(ARM, EM_ARM));
    let what = "a switch to the Cortex-M33 in ARCHSEL";
    assert_eq!(unmodelled(run(&mut mcu, 40)), ("OTP".into(), what));
}

/// Section 5.2.2, table "Step: Check BOOTSEL": with the chip select of the
/// flash low, as the button of a Pico 2 pulls it through 1 kohm, the ROM skips
/// the flash. It then starts the crystal oscillator for USB, without a write to
/// STARTUP, whose value after reset the datasheet does not give.
#[test]
fn with_bootsel_held_the_boot_rom_skips_the_flash() {
    let mut mcu = board(A4, &image(RISCV, EM_RISCV));
    let (cs, rails) = (mcu.pad("QSPI_SS").unwrap(), mcu.rails);
    let mut sw1 = mcu.sim.component_build("SW1", None).on(rails);
    let resistance = Resistance::from_ohms(1_000);
    sw1.element_add(Element::Resistor { ends: [cs, rails.gnd], resistance });
    let what = "the start-up delay before STARTUP is written";
    assert_eq!(unmodelled(run(&mut mcu, 40)), ("XOSC".into(), what));
    assert!(mcu.nets().history(mcu.pad("QSPI_SCLK").unwrap()).len() <= 1);
}

/// The program of `firmware/sdk2350/serial.c`, an ordinary one of the Pico SDK,
/// has `printf` and `getchar` on UART0. On the other end is a serial port of
/// the SDK's 115200 baud, on GPIO0 and GPIO1 as on a Pico 2.
#[test]
fn a_program_with_the_pico_sdk_prints_and_reads_on_uart0() {
    let mut mcu = board(A4, &image(SERIAL, EM_RISCV));
    let [tx, rx] = ["GPIO0", "GPIO1"].map(|pin| mcu.pad(pin).unwrap());
    let rails = mcu.rails;
    let mut port = {
        let mut adapter = mcu.sim.component_build("adapter", None).on(rails);
        SerialPort::new(&mut adapter, rx, tx, 115_200)
    };
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    // The SDK sends a carriage return before each line feed.
    let session = bench.spawn(|_| async move {
        let mut printed = port.bytes_receive(16).await;
        for key in *b"Pi" {
            port.send(&[key]).await;
            printed.extend(port.bytes_receive(6).await);
        }
        printed
    });
    run(&mut mcu, 40).unwrap();
    let printed = mcu.sim.result_take(&session).expect("the program answered");
    assert_eq!(String::from_utf8(printed).unwrap(), "Hello, RP2350!\r\n1: P\r\n2: i\r\n");
}

/// The program of `firmware/sdk2350/sensors.c` uses the ADC, an I2C and an SPI
/// through the Pico SDK. On the board are a voltage, a PCF8574 and a 74HC595.
#[test]
fn a_program_with_the_pico_sdk_uses_the_adc_an_i2c_and_an_spi() {
    let mut mcu = board(A4, &image(SENSORS, EM_RISCV));
    let rails = mcu.rails;
    let pin = |mcu: &Standalone, number: u32| mcu.pad(&format!("GPIO{number}")).unwrap();
    let analog = pin(&mcu, 26);
    mcu.sim.source_add(analog, rails.gnd, 1.1);
    let bus = [4, 5].map(|number| pin(&mcu, number));
    pcf8574_add(&mut mcu.sim, rails, bus);

    let [rclk, srclk, ser] = [17, 18, 19].map(|number| pin(&mcu, number));
    let [srclr, oe, qh_serial] = ["SRCLR", "OE", "QH_SERIAL"].map(|name| mcu.sim.net_add(name));
    let q = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH"].map(|name| mcu.sim.net_add(name));
    let mut ties = mcu.sim.component_build("ties", None).on(rails);
    let tied = [(srclr, Drive::High), (oe, Drive::Low)]
        .map(|(net, drive)| (ties.driver_add(net, Electrical::PLACEHOLDER), drive));
    drop(ties);
    for (driver, drive) in tied {
        mcu.sim.drive(driver, drive);
    }
    let pins = hc595::Pins { ser, srclk, srclr, rclk, oe, q, qh_serial };
    let mut u3 = mcu.sim.component_build("U3", Some("74HC595")).on(rails);
    hc595::add(&mut u3, pins, hc595::Timing::TYPICAL_4V5);
    drop(u3);

    let [tx, rx] = [0, 1].map(|number| pin(&mcu, number));
    let mut port = {
        let mut adapter = mcu.sim.component_build("adapter", None).on(rails);
        SerialPort::new(&mut adapter, rx, tx, 115_200)
    };
    // 1.1 V and 0.706 V are 1365.3 and 876.3 steps of 3.3 V.
    let expected = format!("1365\r\n876\r\n1 {PORT:02x}\r\ndone\r\n");
    let length = expected.len();
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    let session = bench.spawn(|_| async move { port.bytes_receive(length).await });
    run(&mut mcu, 40).unwrap();
    let printed = mcu.sim.result_take(&session).expect("the program printed its results");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
    let latched = q.map(|net| mcu.nets().level(net) == Level::High);
    let latched = latched.iter().rev().fold(0, |byte, &high| byte << 1 | u32::from(high));
    assert_eq!(latched, PORT);
}
