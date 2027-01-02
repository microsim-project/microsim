//! The RP2350 starting from its own boot ROM and a flash, on a board like a
//! Raspberry Pi Pico 2.
//!
//! The images of the ROM are Raspberry Pi's, see `bootrom/README.md`. Sections
//! are those of the RP2350 datasheet, build f6dffdf503a8.

use std::sync::{Arc, Mutex};

use microsim_asm::{riscv_asm, thumb_asm};
use microsim_core::Fault;
use microsim_core::chip::oscillator::{self, Pins};
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Element, Level};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, EM_RISCV, elf_parse};
use microsim_parts::logic::hc595;
use microsim_rp::rp2350::{Architecture, Config, Param, Standalone, Stop, device};

use crate::rp2350::unmodelled;
use crate::rp2350_flash::board_of;
use crate::rp2350_i2c::{PORT, pcf8574_add};

/// The boot ROM of each revision.
const A2: &[u8] = include_bytes!("bootrom/A2.bin");
const A3: &[u8] = include_bytes!("bootrom/A3.bin");
pub const A4: &[u8] = include_bytes!("bootrom/A4.bin");

const RISCV: &[u8] = include_bytes!("firmware/pico2-riscv.elf");
const ARM: &[u8] = include_bytes!("firmware/pico2-arm.elf");
const SERIAL: &[u8] = include_bytes!("firmware/pico2-serial.elf");
const SERIAL_ARM: &[u8] = include_bytes!("firmware/pico2-serial-arm.elf");
const BLOCKS: &[u8] = include_bytes!("firmware/pico2-blocks.elf");
const BLOCKS_ARM: &[u8] = include_bytes!("firmware/pico2-blocks-arm.elf");
const SENSORS: &[u8] = include_bytes!("firmware/pico2-sensors.elf");
const SENSORS_ARM: &[u8] = include_bytes!("firmware/pico2-sensors-arm.elf");
const CORES: &[u8] = include_bytes!("firmware/pico2-cores.elf");
const CORES_ARM: &[u8] = include_bytes!("firmware/pico2-cores-arm.elf");
const NAPS: &[u8] = include_bytes!("firmware/pico2-naps.elf");
const NAPS_ARM: &[u8] = include_bytes!("firmware/pico2-naps-arm.elf");
const DOUBLE_ARM: &[u8] = include_bytes!("firmware/pico2-double-arm.elf");

const FLASH: u32 = 0x1000_0000;

/// What the flash holds with the program `elf`, for a processor of `machine`.
pub fn image(elf: &[u8], machine: u16) -> Vec<u8> {
    let mut image = Vec::new();
    for segment in elf_parse(elf, machine).unwrap() {
        let start = (segment.addr - FLASH) as usize;
        image.resize(image.len().max(start + segment.data.len()), 0xFF);
        image[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    image
}

/// The board with `rom` in the chip, which starts with the Hazard3 as its OTP
/// has it, and `image` in its flash.
fn board(rom: &[u8], image: &[u8]) -> Standalone {
    board_with(rom, Architecture::RiscV, image)
}

/// The same with `boot_arch` in the OTP.
pub fn board_with(rom: &[u8], boot_arch: Architecture, image: &[u8]) -> Standalone {
    let config =
        Config::new(device(), rom).part("RP2350A").params(Param::Typical).boot_arch(boot_arch);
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

/// The boot ROM finds the image in the flash and starts it, whichever
/// architecture the chip starts with. For the other one the ROM "automatically
/// resets both cores and switches them" (section 3.9.1). The Pico SDK then
/// sets the chip up, and `main` toggles the LED and sleeps for a millisecond in
/// turn, which the SDK does until an alarm of TIMER0. `sleep_ms` sleeps "at
/// least" as long as asked, and the SDK needs some microseconds for it.
fn assert_starts(rom: &[u8]) {
    use Architecture::{Arm, RiscV};
    let programs = [(Arm, image(ARM, EM_ARM)), (RiscV, image(RISCV, EM_RISCV))];
    for boot_arch in [Arm, RiscV] {
        for (architecture, program) in &programs {
            let mut mcu = board_with(rom, boot_arch, program);
            run(&mut mcu, 40).unwrap();
            assert_eq!(mcu.cpu.architecture(), *architecture);
            let reset = (boot_arch != *architecture).then_some(Reset::Watchdog);
            assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), reset);
            let led = mcu.nets().history(mcu.pad("GPIO25").unwrap());
            let rises: Vec<_> = led.iter().filter(|(_, to)| *to == Level::High).collect();
            let period = rises[1].0.as_ps() - rises[0].0.as_ps();
            assert!((2_000_000_000..2_020_000_000).contains(&period), "{period}");
        }
    }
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
    assert_prints_and_reads(board(A4, &image(SERIAL, EM_RISCV)));
    assert_prints_and_reads(board_with(A4, Architecture::Arm, &image(SERIAL_ARM, EM_ARM)));
}

fn assert_prints_and_reads(mut mcu: Standalone) {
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
    assert_uses_the_sensors(board(A4, &image(SENSORS, EM_RISCV)));
    assert_uses_the_sensors(board_with(A4, Architecture::Arm, &image(SENSORS_ARM, EM_ARM)));
}

fn assert_uses_the_sensors(mut mcu: Standalone) {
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

/// What `mcu` prints on UART0 at 115200 baud within `ms` milliseconds, which is
/// as long as `expected`.
fn assert_prints(mut mcu: Standalone, expected: &str, ms: u64) {
    let (rails, [tx, rx]) = (mcu.rails, ["GPIO0", "GPIO1"].map(|pin| mcu.pad(pin).unwrap()));
    let mut port = {
        let mut adapter = mcu.sim.component_build("adapter", None).on(rails);
        SerialPort::new(&mut adapter, rx, tx, 115_200)
    };
    let length = expected.len();
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    let session = bench.spawn(|_| async move { port.bytes_receive(length).await });
    run(&mut mcu, ms).unwrap();
    let printed = mcu.sim.result_take(&session).expect("the program printed its results");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
}

/// The program of `firmware/sdk2350/cores.c` launches core 1 through the boot
/// ROM of the revision, which has it "Wait for core 0 to provide an entry point
/// through Secure SIO FIFO" (section 5.2.2). The two then count together, with
/// atomic instructions and under a spin lock, ring a doorbell and wait for the
/// platform timer, and core 0 resets core 1 and launches it again.
fn assert_runs_both_cores(rom: &[u8]) {
    let expected = "1000000\r\n1002001\r\n1004004\r\ncounted 2000 2000\r\n\
                    doorbell of core 1\r\ndoorbell of core 1\r\nwaited 1 1\r\n\
                    core 1 has 42\r\ncore 0 is done\r\n";
    assert_prints(board(rom, &image(CORES, EM_RISCV)), expected, 60);
    let arm = board_with(rom, Architecture::Arm, &image(CORES_ARM, EM_ARM));
    assert_prints(arm, expected, 60);
}

#[test]
fn a_program_with_the_pico_sdk_runs_both_cores_of_an_a2() {
    assert_runs_both_cores(A2);
}

#[test]
fn a_program_with_the_pico_sdk_runs_both_cores_of_an_a3() {
    assert_runs_both_cores(A3);
}

#[test]
fn a_program_with_the_pico_sdk_runs_both_cores_of_an_a4() {
    assert_runs_both_cores(A4);
}

/// The program of `firmware/sdk2350/blocks.c` moves words through a state
/// machine with two channels of the DMA. Then PIO0 and PIO1 start together and
/// answer each other by their IRQ flags, and PIO2 counts what PIO0 puts on
/// GPIO2 into an entry of its RX FIFO, which the program reads.
#[test]
fn a_program_with_the_pico_sdk_uses_the_pio_blocks_and_the_dma() {
    let expected = "reversed 64 of 64, 1 interrupt\r\ncounted 100 edges\r\ndone\r\n";
    assert_prints(board(A4, &image(BLOCKS, EM_RISCV)), expected, 40);
    let arm = board_with(A4, Architecture::Arm, &image(BLOCKS_ARM, EM_ARM));
    assert_prints(arm, expected, 40);
}

/// The program of `firmware/sdk2350/double.c` computes with doubles, which the
/// SDK's pico_double has the DCP do on the Cortex-M33. "All operations are
/// correctly rounded" in round-to-nearest, as they are here.
#[test]
fn a_program_with_the_pico_sdk_computes_with_doubles() {
    let mcu = board_with(A4, Architecture::Arm, &image(DOUBLE_ARM, EM_ARM));
    let (x, y) = (1234.5678_f64, -0.009_876_543_21_f64);
    let results = [
        ("add", x + y),
        ("subtract", x - y),
        ("multiply", x * y),
        ("divide", x / y),
        ("root", x.sqrt()),
        ("integer", (x * 1000.0).trunc()),
        ("float", f64::from(x as f32)),
    ];
    let lines = results.map(|(name, value)| format!("{name} {:016x}\r\n", value.to_bits()));
    let expected = format!("{}less 0\r\ndone 1234.568\r\n", lines.concat());
    assert_prints(mcu, &expected, 60);
}

/// Section 5.2.3: with the magic numbers in BOOT0 to BOOT3 of POWMAN the boot
/// ROM starts "code preloaded in RAM which was retained during a low-power
/// state", once: it "zeroes BOOT0 before entering the vector". A program of the
/// Pico SDK has come as far as `sleep_ms` when its power goes.
#[test]
fn the_boot_rom_starts_the_boot_vector_of_the_power_manager_after_a_power_down() {
    const SEEN: u32 = 0x2003_0000;
    const POWMAN: u32 = 0x4010_0000;
    let riscv = riscv_asm!(
        base = "0x20020000",
        "
            li a0, 0x20030000
            sw sp, 0(a0)
        1:  wfi
            j 1b
        "
    );
    let thumb = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x20020000",
        "
            ldr r0, =0x20030000
            mov r1, sp
            str r1, [r0]
        1:  wfi
            b 1b
        "
    );
    let programs = [
        (Architecture::RiscV, RISCV, riscv, EM_RISCV, 0x2002_0000),
        (Architecture::Arm, ARM, thumb, EM_ARM, 0x2002_0001),
    ];
    for (architecture, program, vector, machine, entry) in programs {
        let mut mcu = board_with(A4, architecture, &image(program, machine));
        run(&mut mcu, 40).unwrap();
        mcu.load(&elf_parse(vector, machine).unwrap()).unwrap();
        let writes = [
            (0xD0, 0xB007_C0D3),
            (0xD4, entry ^ 0x4FF8_3F2D),
            (0xD8, 0x2004_0000),
            (0xDC, entry),
            (0x84, 0x5AFE_0005), // ALARM_TIME_15TO0
            (0x88, 0x5AFE_0032), // TIMER: PWRUP_ON_ALARM, ALARM_ENAB and RUN
            (0x38, 0x5AFE_0080), // STATE: the switched core is to go off
        ];
        for (offset, value) in writes {
            mcu.write(POWMAN + offset, Size::Word, value).unwrap();
        }
        run(&mut mcu, 4).unwrap();
        assert!(mcu.chip.held_in_reset());
        assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Standby));
        run(&mut mcu, 10).unwrap();
        assert_eq!(mcu.cpu.architecture(), architecture);
        let read = [SEEN, POWMAN + 0xD0].map(|addr| mcu.read(addr, Size::Word).unwrap());
        assert_eq!(read, [0x2004_0000, 0]);
    }
}

/// The program of `firmware/sdk2350/naps.c`, which sleeps, goes dormant and has
/// the power manager power the cores down through the Pico SDK. The always-on
/// timer wakes them, which is bit 6 of LAST_SWCORE_PWRUP, and then a rising
/// edge at GPIO2, which is bit 1.
#[test]
fn a_program_with_the_pico_sdk_powers_the_cores_down_until_the_timer_or_a_pin_wakes_them() {
    let programs = [
        (Architecture::RiscV, image(NAPS, EM_RISCV)),
        (Architecture::Arm, image(NAPS_ARM, EM_ARM)),
    ];
    for (architecture, program) in programs {
        let mut mcu = board_with(A4, architecture, &program);
        let (rails, [tx, rx]) = (mcu.rails, ["GPIO0", "GPIO1"].map(|pin| mcu.pad(pin).unwrap()));
        let mut port = {
            let mut adapter = mcu.sim.component_build("adapter", None).on(rails);
            SerialPort::new(&mut adapter, rx, tx, 115_200)
        };
        let button = mcu.pad("GPIO2").unwrap();
        let mut bench = mcu.sim.component_build("bench", None).on(rails);
        let driver = bench.driver_add(button, Electrical::PLACEHOLDER);
        let printed = Arc::new(Mutex::new(Vec::new()));
        let received = printed.clone();
        let _session = bench.spawn(|_| async move {
            loop {
                let byte = port.bytes_receive(1).await;
                received.lock().unwrap().extend(byte);
            }
        });
        let mut offs = Vec::new();
        for step in 0..400 {
            run(&mut mcu, 1).unwrap();
            if step == 300 {
                mcu.sim.drive(driver, Drive::High);
            }
            if mcu.chip.held_in_reset() != (offs.len() % 2 == 1) {
                offs.push(step);
            }
        }
        // The SDK starts the crystal again after DORMANT, for which it waits
        // 6 ms.
        let expected = "start 1, resumed 0, by 1\r\nslept 5 ms\r\ndormant for 37 ms, 0\r\n\
                        start 2, resumed 1, by 40\r\noff for 1\r\n\
                        start 3, resumed 2, by 2\r\ndone\r\n";
        assert_eq!(String::from_utf8_lossy(&printed.lock().unwrap()), expected);
        // The cores are off for the alarm's 20 ms, and then until the pin
        // rises.
        let [off, on, off_again, on_again] = offs[..] else { panic!("{offs:?}") };
        assert!((18..=21).contains(&(on - off)), "{offs:?}");
        assert!(off_again < 300 && (300..=302).contains(&on_again), "{offs:?}");
    }
}
