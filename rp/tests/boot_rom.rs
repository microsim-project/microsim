//! The RP2040 running its real boot ROM.
//!
//! The ROM's image is not part of Microsim, so these tests are ignored by
//! default. They need `RP2040_BOOTROM` to name a 16 kB image of the ROM of
//! a B2 chip, such as Raspberry Pi's `b2.bin`, and then run with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.

use microsim_asm::thumb_asm;
use microsim_core::chip::oscillator;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::Host;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Part, Pins, Timing};
use microsim_parts::usb::keyboard;
use microsim_proto::usb;
use microsim_rp::rp2040::{self, Config, Mcu, Standalone, device};

/// The fault `fault` in U1, the RP2040 under test.
fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some("RP2040".into()) };
    Fault::Component { component, fault }
}

fn boot_rom() -> Vec<u8> {
    let path = std::env::var_os("RP2040_BOOTROM")
        .expect("RP2040_BOOTROM names an image of the RP2040's boot ROM");
    std::fs::read(&path).unwrap_or_else(|error| panic!("{}: {error}", path.display()))
}

/// A second stage for the ROM to find: the code, filled up to 252 bytes,
/// and its checksum.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.8.1.3.1: "The last four
/// bytes of the image loaded from flash" "are a CRC32 checksum of the
/// first 252 bytes", with the polynomial 0x04c11db7, no reflection, an
/// initial value of 0xffffffff and no final XOR, "as little-endian integer
/// at end of image".
fn second_stage(code: &[u8]) -> Vec<u8> {
    let mut image = code.to_vec();
    image.resize(252, 0);
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in &image {
        crc ^= u32::from(byte) << 24;
        for _ in 0..8 {
            crc = if crc & 1 << 31 != 0 { crc << 1 ^ 0x04C1_1DB7 } else { crc << 1 };
        }
    }
    image.extend(crc.to_le_bytes());
    image
}

/// A second stage that drives QSPI_SD3 low, and then does nothing more:
///
/// ```text
///     ldr r0, =0x4001802c     @ IO_QSPI's GPIO_QSPI_SD3_CTRL
///     ldr r1, =0x3200         @ OEOVER enable, OUTOVER low
///     str r1, [r0]
///     b .
/// ```
const DRIVES_SD3_LOW: [u8; 16] = [
    0x01, 0x48, 0x02, 0x49, 0x01, 0x60, 0xFE, 0xE7, 0x2C, 0x80, 0x01, 0x40, 0x00, 0x32, 0x00, 0x00,
];

/// A second stage that selects the input thresholds for 1.8 V in both banks,
/// and then does nothing more:
///
/// ```text
///     ldr r0, =0x4001c000     @ VOLTAGE_SELECT of PADS_BANK0
///     movs r1, #1
///     str r1, [r0]
///     ldr r0, =0x40020000     @ and of PADS_QSPI
///     str r1, [r0]
///     b .
/// ```
const SELECTS_1V8: [u8; 20] = [
    0x02, 0x48, 0x01, 0x21, 0x01, 0x60, 0x02, 0x48, 0x01, 0x60, 0xFE, 0xE7, 0x00, 0xC0, 0x01, 0x40,
    0x00, 0x00, 0x02, 0x40,
];

/// The code of a program from `thumb_asm!`, which must not depend on
/// where it is.
fn code(elf: &[u8]) -> Vec<u8> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    let [segment] = &segments[..] else { panic!("the program is one segment") };
    segment.data.clone()
}

/// An RP2040 with the real boot ROM on a board with a W25Q16JV that holds
/// `image`, wired as on a Raspberry Pi Pico, with its crystal of 12 MHz
/// (RP2040 datasheet section 2.16.1.1).
///
/// The flash's four data pins float while nothing drives them: the pads
/// of SD0 to SD3 have no pulls out of reset. The ROM reads them then all
/// the same, along with the chip select, and ignores what it read. It
/// does the same with the flash's DO, on SD1, through the SSI while the
/// flash takes in an instruction. The board allows that.
fn pico(image: &[u8]) -> Standalone {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    pico_with(sim, image, &[], rails)
}

/// A Pico as [`pico`] makes it, in `sim`, with the nets of `sim` that `wired`
/// names on its pins.
fn pico_with(sim: Sim, image: &[u8], wired: &[(&str, NetId)], rails: Rails) -> Standalone {
    pico_of(Config::new(device(), &boot_rom()), sim, image, wired, None, rails)
}

/// A Pico as [`pico_with`] makes it, with its chip as `config` has it and
/// USB_VDD on the net `usb_vdd`, or else on the supply of the others.
fn pico_of(
    config: Config,
    mut sim: Sim,
    image: &[u8],
    wired: &[(&str, NetId)],
    usb_vdd: Option<NetId>,
    rails: Rails,
) -> Standalone {
    let nets = rp2040::PINS.map(|name| sim.net_add(name));
    let [clk, cs, di, r#do, wp, hold] = nets;
    let pins = Pins { cs, clk, di, r#do, wp, hold };
    let u2 = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(u2, rails);
    w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, Timing::MAX_3V0, image);
    for net in [di, r#do, wp, hold] {
        sim.allow_on(FindingKind::FloatingInput, net);
    }
    // To take the flash out of continuous read, the ROM clocks it with every
    // data pin high, which is a read from FFFFFFh, beyond its memory. The ROM
    // ignores what it samples then.
    sim.allow_on(FindingKind::UnknownInput, r#do);
    let mut chip = Mcu::builder("U1", config);
    let ends = rp2040::CRYSTAL.map(|name| sim.net_add(name));
    let mut y1 = sim.component_build("Y1", None);
    let on = oscillator::Pins { input: ends[0], output: ends[1], ground: rails.gnd };
    let crystal = Crystal::new(Frequency::from_mhz(12));
    oscillator::crystal_add(&mut y1, on, crystal, Capacitance::from_pf(15));
    let crystal = rp2040::CRYSTAL.into_iter().zip(ends);
    for (name, net) in rp2040::PINS.into_iter().zip(nets).chain(crystal) {
        chip = chip.pad(name, net);
    }
    for &(name, net) in wired {
        chip = chip.pad(name, net);
    }
    if let Some(net) = usb_vdd {
        chip = chip.supply("48", net);
    }
    let id = chip.rails(rails).build(&mut sim).unwrap();
    Standalone { sim, id, rails }
}

/// What a flash holds that firmware in `elf` was written to, from its
/// start, where the XIP address window begins.
fn flash_image(elf: &[u8]) -> Vec<u8> {
    let mut image = vec![0xFF; 0x2_0000];
    for segment in elf_parse(elf, EM_ARM).unwrap() {
        let at = (segment.addr - 0x1000_0000) as usize;
        image[at..at + segment.data.len()].copy_from_slice(&segment.data);
    }
    image
}

/// The boot ROM copies the second stage from the flash into the SRAM and runs
/// it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.8.1: the boot sequence begins
/// by checking which processor it runs on, from the SIO's CPUID. On core 0 the
/// ROM looks for the rescue flag in CHIP_RESET and finds no magic number in the
/// watchdog's scratch registers (section 2.8.1.1). In between, and beyond what
/// the section lists, it enables every clock, clears the NMI masks,
/// takes the pads out of reset and disables the inputs of the pads that the ADC
/// shares. It resets the QSPI pins and the timer, finds that it is not on an
/// FPGA, and reads the flash's chip select pin: "Check if SPI CS pin is tied
/// low (“bootrom button”), and skip flash boot if so." The pad pulls the pin up
/// (table 356), so the ROM goes on to the flash: "Copy 256 bytes from
/// SPI to internal SRAM (SRAM5) and check for valid CRC32 checksum", and "Start
/// executing the loaded code from SRAM".
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_boot_rom_loads_the_second_stage_from_the_flash_and_runs_it() {
    let image = second_stage(&DRIVES_SD3_LOW);
    let mut chip = pico(&image);
    let sd3 = chip.pad("QSPI_SD3").unwrap();
    assert_eq!(chip.run(200_000), Ok(Stop::Halted));
    // The last 256 bytes of the SRAM.
    let loaded: Vec<u8> =
        (0..256).map(|byte| chip.read(0x2004_1F00 + byte, Size::Byte).unwrap() as u8).collect();
    assert_eq!(loaded, image);
    // The ROM had pulled the pin up, for a flash that has /HOLD there.
    let levels: Vec<Level> = chip.nets().history(sd3).iter().map(|&(_, level)| level).collect();
    assert_eq!(levels[levels.len() - 2..], [Level::High, Level::Low]);
}

/// A board with IOVDD at 1.8 V boots from its flash, and its firmware can
/// select the input thresholds for that voltage. Every level on the board is at
/// a rail, so the default ones read them until then.
///
/// Section 2.19.4: "Using a voltage of 1.8 V with the default input thresholds
/// is a safe operating mode". USB_VDD is on 3.3 V of its own, as in section
/// 2.9.7.3. The W25Q16JV stands in for a flash that is made for 1.8 V, which it
/// is not, so the board allows its supply.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn a_board_at_1v8_boots_and_selects_its_thresholds() {
    let image = second_stage(&SELECTS_1V8);
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 1.8);
    let usb = sim.net_add("USB_VDD");
    sim.source_add(usb, rails.gnd, 3.3);
    sim.allow(FindingKind::SupplyRange);
    let mut chip = pico_of(Config::new(device(), &boot_rom()), sim, &image, &[], Some(usb), rails);
    assert_eq!(chip.run(200_000), Ok(Stop::Halted));
    for select in [0x4001_C000, 0x4002_0000] {
        assert_eq!(chip.read(select, Size::Word), Ok(1));
    }
    // The allowance is not for the RP2040, whose setting is right.
    let findings = chip.sim.findings();
    assert!(findings.iter().all(|finding| !finding.by.contains("VOLTAGE_SELECT")));
}

/// The boot ROM skips the flash while the chip select is held low.
///
/// Section 2.8.1: "Check if SPI CS pin is tied low (“bootrom button”), and skip
/// flash boot if so." The ROM then turns to USB device boot, which begins at
/// the oscillators.
///
/// The ROM enables both with a FREQ_RANGE of 0, which is none of their codes.
/// Table 260 has the crystal oscillator "retain the previous value" then, which
/// is "undef" after reset, so it has no model.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_boot_rom_skips_the_flash_while_the_chip_select_is_held_low() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let chip_select = sim.net_add("QSPI_SS");
    let button = sim
        .component_build("bench", None)
        .on(rails)
        .driver_add(chip_select, Electrical::PLACEHOLDER);
    sim.drive(button, Drive::Low);
    let config = Config::new(device(), &boot_rom());
    let id = Mcu::builder("U1", config)
        .pad("QSPI_SS", chip_select)
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    let mut chip = Standalone { sim, id, rails };
    let what = "an invalid FREQ_RANGE";
    assert_eq!(
        chip.run(1_000_000),
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "XOSC".into(),
            fault: PeripheralFault::Unmodelled { what }
        }))
    );
}

/// The second stage sets up the SSI, and the chip then runs code from the
/// flash.
///
/// Section 2.8.1.3: "The flash second stage must configure the SSI and the
/// external flash for the best possible execute-in-place performance", and the
/// rest of the firmware is "executed over the XIP interface, once the second
/// stage has run".
///
/// This second stage sets the SSI up for the W25Q16JV's Fast Read Quad I/O with
/// its instruction on every read, a system clock divided by 4, and pull-ups on
/// the data pins for the flash's mode bits. Then it runs the code that follows
/// it in the flash, which drives QSPI_SD3 low and stays where it is, in the XIP
/// cache.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_second_stage_sets_up_the_ssi_and_the_chip_runs_code_from_the_flash() {
    let stage = code(thumb_asm!(
        "
            ldr r3, =0x18000000     @ XIP_SSI
            movs r1, #0
            str r1, [r3, #0x08]     @ SSIENR: disabled
            str r1, [r3, #0x04]     @ CTRLR1: one data frame
            movs r1, #4
            str r1, [r3, #0x14]     @ BAUDR
            ldr r1, =0x005F0300     @ quad format, 32 bits, EEPROM read
            str r1, [r3]            @ CTRLR0
            ldr r1, =0xEB003219     @ XIP_CMD EBh, 6 wait cycles, an instruction
            movs r2, #0xF4          @ of 8 bits, an address of 24 on four lines
            str r1, [r3, r2]        @ SPI_CTRLR0
            ldr r0, =0x40020000     @ PADS_QSPI
            movs r1, #0x5A          @ as after reset, and PUE
            str r1, [r0, #0x08]     @ GPIO_QSPI_SD0
            str r1, [r0, #0x0C]
            str r1, [r0, #0x10]
            str r1, [r0, #0x14]
            movs r1, #1
            str r1, [r3, #0x08]     @ SSIENR: enabled
            ldr r0, =0x10000101
            bx r0
            .p2align 2
        "
    ));
    let mut image = second_stage(&stage);
    image.extend(DRIVES_SD3_LOW);
    let mut chip = pico(&image);
    let sd3 = chip.pad("QSPI_SD3").unwrap();
    // The loop at the end is in the cache, so nothing happens any more.
    assert_eq!(chip.run(200_000), Ok(Stop::Halted));
    assert_eq!(chip.cpu.pc, 0x1000_0106);
    assert_eq!(chip.nets().level(sd3), Level::Low);
}

/// Firmware written with embassy-rs, unchanged, blinks the LED of a Raspberry
/// Pi Pico.
///
/// Pico-datasheet build d9d02bdfeecd section 2.1: GPIO25 is "Connected to user
/// LED". The firmware, `firmware/pico/src/bin/blink.rs`, toggles the pin every
/// 100 ms. It comes with embassy's second stage for the board's flash, and
/// before it gets to the pin it starts the crystal oscillator and the PLLs,
/// switches the system clock to 125 MHz and sets up the timer, whose alarm
/// wakes it from its sleep.
///
/// The firmware makes the pin an output that is low, turns the LED on, and from
/// there each toggle is 100 ms after the one before, and the little time the
/// firmware takes to get from one to the next.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_embassy_blinks_the_picos_led() {
    let mut chip = pico(&flash_image(include_bytes!("firmware/blink.elf")));
    let led = chip.pad("GPIO25").unwrap();
    chip.sim.advance_to(Time::from_ms(700)).unwrap();
    // Nothing but the reads of floating pins that the board allows.
    let findings = chip.sim.findings();
    assert!(findings.iter().all(|finding| finding.kind == FindingKind::FloatingInput));
    // The pad pulls the pin down until the firmware takes the pull away, and
    // then drives the pin low.
    let history = chip.nets().history(led);
    let levels: Vec<Level> = history.iter().map(|&(_, level)| level).collect();
    assert_eq!(levels[..4], [Level::Low, Level::Floating, Level::Low, Level::High]);
    let toggles = &history[3..];
    assert!(toggles.len() >= 6, "{toggles:?}");
    for pair in toggles.windows(2) {
        let [(earlier, before), (later, after)] = pair else { unreachable!() };
        assert_ne!(before, after);
        let apart = *later - *earlier;
        assert!(apart >= Time::from_ms(100) && apart < Time::from_us(100_100), "{apart:?}");
    }
}

/// Firmware written with embassy-rs, unchanged, echoes what a Raspberry Pi Pico
/// receives on UART0.
///
/// The firmware, `firmware/pico/src/bin/echo.rs`, sets UART0 up for 115200 baud
/// on GPIO0 and GPIO1 and sends back what it receives, in upper case. It takes
/// the characters out of the receive FIFO and puts them into the transmit FIFO
/// in the UART's interrupt.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.2.7.1: with the peripheral
/// clock at 125 MHz the divisor for 115200 baud is 67 and 52/64, which gives
/// 115207 baud. The serial port on the other end keeps its own time, at 115200
/// baud.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_embassy_echoes_on_the_picos_uart() {
    let mut chip = pico(&flash_image(include_bytes!("firmware/echo.elf")));
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let cx = bench.cx();
    let session = bench.spawn(|_| async move {
        // The firmware needs 128 ms for the crystal oscillator alone.
        cx.delay(Time::from_ms(150)).await;
        adapter.send(b"Hello, Pico! 123").await;
        adapter.bytes_receive(16).await
    });
    chip.sim.advance_to(Time::from_ms(160)).unwrap();
    assert_eq!(chip.sim.result_take(&session).as_deref(), Some(&b"HELLO, PICO! 123"[..]));
    let findings = chip.sim.findings();
    assert!(findings.iter().all(|finding| finding.kind == FindingKind::FloatingInput));
}

/// Firmware written with embassy-rs, unchanged, toggles the Pico's LED at each
/// press of a button.
///
/// The firmware, `firmware/pico/src/bin/button.rs`, has the pad of GPIO15 pull
/// the pin up and waits for a falling edge on it, asleep. The button connects
/// the pin to ground while it is pressed. Embassy enables the pin's interrupt
/// for the edge, and the handler of IO_IRQ_BANK0 disables it again and wakes
/// the task, which toggles the LED on GPIO25.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.19.3: "Edge Low: the GPIO has
/// transitioned from a logical 1 to a logical 0". The releases, which are
/// rising edges, do nothing.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_embassy_toggles_the_picos_led_at_each_press_of_a_button() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let wire = sim.net_add("BUTTON");
    let button =
        sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
    let image = flash_image(include_bytes!("firmware/button.elf"));
    let mut chip = pico_with(sim, &image, &[("GPIO15", wire)], rails);
    let led = chip.pad("GPIO25").unwrap();
    // The firmware needs 128 ms for the crystal oscillator alone.
    let presses = [150, 160, 170].map(Time::from_ms);
    for press in presses {
        chip.driver_schedule(button, Drive::Low, press);
        chip.driver_schedule(button, Drive::HighZ, press + Time::from_ms(5));
    }
    chip.sim.advance_to(Time::from_ms(180)).unwrap();
    let findings = chip.sim.findings();
    assert!(findings.iter().all(|finding| finding.kind == FindingKind::FloatingInput));
    // The pad pulls the pin down until the firmware takes the pull away, and
    // then drives the pin low.
    let history = chip.nets().history(led);
    let levels: Vec<Level> = history.iter().map(|&(_, level)| level).collect();
    assert_eq!(
        levels,
        [Level::Low, Level::Floating, Level::Low, Level::High, Level::Low, Level::High]
    );
    // The first press takes the longest, 35 us, and the others 10 us.
    for (&(toggle, _), press) in history[3..].iter().zip(presses) {
        assert!(toggle > press && toggle - press < Time::from_us(50), "{:?}", toggle - press);
    }
}

/// Firmware written with the Pico SDK, unchanged, divides and prints the
/// results on a Raspberry Pi Pico's UART0.
///
/// The firmware, `firmware/sdk/divide.c`, divides signed and unsigned numbers
/// of 32 bits and unsigned ones of 64 with C's `/` and `%`. RP2040-datasheet
/// build 4c5ccacb2c2f section 2.3.1.5: "the default divider AEABI support maps
/// C level / and % to the hardware divider". The results expected are those of
/// the same divisions here.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_divides_and_prints_on_the_picos_uart() {
    let (a, b) = (-1_000_000_007i32, 12_345i32);
    let (c, d) = (4_000_000_007u32, 12_345u32);
    let (e, f) = (1_000_000_000_000_000_003u64, 1_000_003u64);
    // The SDK sends a carriage return before each line feed.
    let expected = format!("{} {}\r\n{} {}\r\n{} {}\r\n", a / b, a % b, c / d, c % d, e / f, e % f);
    let mut chip = pico(&flash_image(include_bytes!("firmware/divide.elf")));
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let length = expected.len();
    let session = bench.spawn(|_| async move { adapter.bytes_receive(length).await });
    chip.sim.advance_to(Time::from_ms(50)).unwrap();
    let printed = chip.sim.result_take(&session).expect("the firmware printed its results");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
    let findings = chip.sim.findings();
    assert!(findings.iter().all(|finding| finding.kind == FindingKind::FloatingInput));
}

/// Firmware written with the Pico SDK, unchanged, launches core 1 from the boot
/// ROM, passes messages to it and back, resets it and launches it again.
///
/// The firmware, `firmware/sdk/launch.c`, uses the SDK's
/// `multicore_launch_core1`, which follows RP2040-datasheet build 4c5ccacb2c2f
/// section 2.8.2: "after reset, processor core 1 sleeps (WFE with SCR.SLEEPDEEP
/// enabled) and remains asleep until woken by user code, via the mailbox".
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_launches_core_1() {
    let expected = "1000000\r\n1002001\r\n1004004\r\ncore 1 has 42\r\ncore 0 has 43\r\n";
    let mut chip = pico(&flash_image(include_bytes!("firmware/launch.elf")));
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let session = bench.spawn(|_| async move { adapter.bytes_receive(expected.len()).await });
    chip.sim.advance_to(Time::from_ms(50)).unwrap();
    let printed = chip.sim.result_take(&session).expect("the firmware printed its results");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
}

/// Firmware written with the Pico SDK, unchanged, is reset by the watchdog that
/// it does not update in time, has the watchdog reboot into code in the SRAM,
/// and finds after each reset what caused it.
///
/// The firmware, `firmware/sdk/reboot.c`, uses the SDK's `watchdog_enable`,
/// `watchdog_update` and `watchdog_reboot`. RP2040-datasheet build 4c5ccacb2c2f
/// section 2.8.1.1: the boot ROM recognises the values that the last writes to
/// SCRATCH4 to SCRATCH7, and goes to the entry point in SCRATCH7. "the Bootrom
/// zeroes scratch 4 before transferring control", so the next reset boots from
/// the flash. Table 569: REASON has TIMER in bit 0 and FORCE in bit 1.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_reboots_with_the_watchdog() {
    let expected = "clean\r\nupdated\r\ntoo late, reason 1\r\nfrom the SRAM, reason 2\r\n";
    let mut chip = pico(&flash_image(include_bytes!("firmware/reboot.elf")));
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let session = bench.spawn(|_| async move {
        let mut bytes = Vec::new();
        while bytes.len() < expected.len() {
            let frame = adapter.receive().await;
            // GPIO0 is pulled down in reset (table 636), which is a break.
            if !frame.framing_error {
                bytes.push(frame.byte);
            }
        }
        bytes
    });
    chip.sim.advance_to(Time::from_ms(150)).unwrap();
    let printed = chip.sim.result_take(&session).expect("the firmware printed what it found");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
}

/// Firmware written with the Pico SDK, unchanged, is a serial port on a
/// Raspberry Pi Pico's USB connector, and sends back what it receives in upper
/// case.
///
/// The firmware, `firmware/sdk/shout.c`, uses the SDK's `stdio_usb`, and so
/// TinyUSB, whose port "should be considered as the reference implementation
/// for this USB controller" (RP2040-datasheet build 4c5ccacb2c2f section
/// 4.1.3.1). The names are those of the SDK's `stdio_usb_descriptors.c`. The
/// serial number is the flash's unique ID, of 64 bits, in hexadecimal.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_is_a_serial_port_on_the_picos_usb() {
    let mut chip = pico(&flash_image(include_bytes!("firmware/shout.elf")));
    let [dp, dm] = rp2040::USB.map(|name| chip.pad(name).unwrap());
    let mut j1 = chip.sim.component_build("J1", None).on(chip.rails);
    // The model's levels take no side between two pulls, so the host has only
    // the pull-down of DM.
    let pull_down = j1.driver_add(dm, Electrical::PLACEHOLDER);
    j1.drive(pull_down, Drive::PullDown);
    let mut host = Host::new(&mut j1, usb::Pins { dp, dm }, "a USB host");
    let mut port = AcmPort::new(&mut j1, &host);
    let text = b"Hello, USB! It takes more than one packet of 64 bytes to send all of this.";
    let session = j1.spawn(|cx| async move {
        while cx.level(dp) != Level::High {
            cx.changed(dp).await;
        }
        let device = host.enumerate(5).await.unwrap();
        port.open(&device, LineCoding::new(115_200)).await.unwrap();
        port.control_lines_set(true, true).await.unwrap();
        port.send(text).await;
        let answer = port.bytes_receive(text.len()).await;
        cx.stop();
        (device.strings.into_values().collect::<Vec<_>>(), answer)
    });
    assert_eq!(chip.sim.run_until(Time::from_ms(800)), Ok(Stop::Requested));
    let (strings, answer) = chip.sim.result_take(&session).expect("the port has answered");
    assert_eq!(String::from_utf8(answer).unwrap(), String::from_utf8_lossy(text).to_uppercase());
    let [manufacturer, product, serial, ..] = &strings[..] else { panic!("{strings:?}") };
    assert_eq!((&manufacturer[..], &product[..]), ("Raspberry Pi", "Pico"));
    assert!(serial.len() == 16 && serial.chars().all(|digit| digit.is_ascii_hexdigit()));
    let findings = chip.sim.findings();
    let from_flash = [FindingKind::FloatingInput, FindingKind::UnknownInput];
    assert!(findings.iter().all(|finding| from_flash.contains(&finding.kind)));
}

/// Firmware written with TinyUSB, unchanged, is the host of a USB keyboard on a
/// Raspberry Pi Pico. It prints what is typed, and switches the LED of Caps
/// Lock.
///
/// The keyboard is a low-speed one, so that its descriptors take several
/// packets of 8 bytes each. TinyUSB has its endpoint 1 polled by the
/// controller, at the 10 ms of its descriptor.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_tinyusb_is_the_host_of_a_keyboard() {
    let mut chip = pico(&flash_image(include_bytes!("firmware/keys.elf")));
    // TinyUSB sets AVAILABLE for a polled endpoint right after the bits next to
    // it: "Don't need delay in host mode as host is in charge"
    // (`_hw_endpoint_buffer_control_update32`). The datasheet asks for a cycle
    // of clk_usb (section 4.1.2.7.1).
    chip.sim.allow(FindingKind::SetupTime);
    let [dp, dm] = rp2040::USB.map(|name| chip.pad(name).unwrap());
    let gnd = chip.rails.gnd;
    let vbus = chip.sim.net_add("VBUS");
    chip.sim.source_add(vbus, gnd, 5.0);
    let mut j1 = chip.sim.component_build("J1", None).on(Rails { vcc: vbus, gnd });
    let keyboard = keyboard::add(&mut j1, usb::Pins { dp, dm }, usb::Speed::Low);
    let expected = ["ffff:0001, 64 bytes\r\nHi!", "gone\r\n"];
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let mut adapter = SerialPort::new(&mut bench, rx, tx, 115_200);
    let printed = bench.spawn(move |cx| async move {
        let printed = adapter.bytes_receive(expected[0].len()).await;
        cx.stop();
        let gone = adapter.bytes_receive(expected[1].len()).await;
        cx.stop();
        [printed, gone]
    });
    // Plugged in once the firmware runs.
    keyboard.plug(&mut chip.sim, false);
    chip.sim.advance_to(Time::from_ms(30)).unwrap();
    keyboard.plug(&mut chip.sim, true);
    // By the HID Usage Tables, H is 0Bh, I is 0Ch, 1 is 1Eh and Caps Lock is
    // 39h. The modifier 2 is the left Shift.
    for (shift, key) in [(2, 0x0B), (0, 0x0C), (0, 0x39), (2, 0x1E)] {
        keyboard.press(&mut chip.sim, shift, key);
    }
    assert_eq!(chip.sim.run_until(Time::from_ms(2000)), Ok(Stop::Requested));
    assert_eq!(keyboard.leds(&mut chip.sim), 2);
    let taken = keyboard.taken(&mut chip.sim);
    assert!(taken.len() >= 7, "{taken:?}");
    for pair in taken.windows(2) {
        let apart = pair[1].0 - pair[0].0;
        assert!(apart > Time::from_us(9_900) && apart < Time::from_us(10_100), "{apart:?}");
    }
    keyboard.plug(&mut chip.sim, false);
    assert_eq!(chip.sim.run_until(Time::from_ms(2000)), Ok(Stop::Requested));
    chip.sim.advance_to(chip.sim.now() + Time::from_ms(1)).unwrap();
    let printed = chip.sim.result_take(&printed).expect("the firmware has printed");
    assert_eq!(printed.map(|part| String::from_utf8(part).unwrap()), expected);
    let expected = [FindingKind::FloatingInput, FindingKind::UnknownInput, FindingKind::SetupTime];
    let findings = chip.sim.findings();
    assert!(findings.iter().all(|finding| expected.contains(&finding.kind)), "{findings:?}");
}

/// Firmware written with the Pico SDK, unchanged, measures the voltages on
/// GPIO26 and GPIO27 and the chip's temperature, and prints the results.
///
/// The firmware, `firmware/sdk/measure.c`, converts each once, and then has the
/// DMA take 8 samples of the two pins in turn, as 8 bits. RP2040-datasheet
/// build 4c5ccacb2c2f section 4.9.5: 891 is the result at 20.1 °C. The others
/// are of 4096 steps in 3.3 V.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_measures_voltages_and_the_temperature() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let [a0, a1] = ["A0", "A1"].map(|name| sim.net_add(name));
    sim.source_add(a0, rails.gnd, 1.0);
    sim.source_add(a1, rails.gnd, 2.5);
    let config = Config::new(device(), &boot_rom()).temperature(20.1);
    let image = flash_image(include_bytes!("firmware/measure.elf"));
    let mut chip = pico_of(config, sim, &image, &[("GPIO26", a0), ("GPIO27", a1)], None, rails);
    let expected = "1241\r\n3103\r\n891\r\n".to_string() + &"77\r\n193\r\n".repeat(4);
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let length = expected.len();
    let session = bench.spawn(|_| async move { adapter.bytes_receive(length).await });
    chip.sim.advance_to(Time::from_ms(50)).unwrap();
    let printed = chip.sim.result_take(&session).expect("the firmware printed its results");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
}

/// Firmware written with the Pico SDK, unchanged, measures the chip's clocks
/// with `frequency_count_khz`, and prints them in kHz.
///
/// The firmware is `firmware/sdk/frequencies.c`. RP2040-datasheet build
/// 4c5ccacb2c2f table 245 has the sources: none, the two PLLs, the ring
/// oscillator and its phase-shifted output, the crystal oscillator, clk_ref,
/// clk_sys, clk_peri, clk_usb, clk_adc and clk_rtc. The SDK has clk_sys at 125
/// MHz, and clk_rtc at 48 MHz over 1024.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_measures_its_clocks() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let config = Config::new(device(), &boot_rom()).param("fROSC", Param::Typical).unwrap();
    let image = flash_image(include_bytes!("firmware/frequencies.elf"));
    let mut chip = pico_of(config, sim, &image, &[], None, rails);
    let khz = [0, 125_000, 48_000, 6_500, 6_500, 12_000, 12_000, 125_000, 125_000];
    let khz = khz.into_iter().chain([48_000, 48_000, 46]);
    let expected: String = khz.map(|khz| format!("{khz}\r\n")).collect();
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let length = expected.len();
    let session = bench.spawn(|_| async move { adapter.bytes_receive(length).await });
    chip.sim.advance_to(Time::from_ms(60)).unwrap();
    let printed = chip.sim.result_take(&session).expect("the firmware printed its clocks");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
}

/// Firmware written with the Pico SDK, unchanged, stops the PLL that it runs
/// from, and the resus circuit revives it.
///
/// The firmware is `firmware/sdk/revive.c`. RP2040-datasheet build 4c5ccacb2c2f
/// section 2.15.5: the circuit "will switch clk_sys to a known good clock
/// source", clk_ref, which the SDK has at 12 MHz. Its callback starts the PLL
/// again.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_survives_a_stop_of_its_pll() {
    let mut chip = pico(&flash_image(include_bytes!("firmware/revive.elf")));
    let expected = "stopping\r\n12000000\r\n125000000\r\nrevived\r\n";
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let session = bench.spawn(|_| async move { adapter.bytes_receive(expected.len()).await });
    chip.sim.advance_to(Time::from_ms(40)).unwrap();
    let printed = chip.sim.result_take(&session).expect("the firmware printed its clocks");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
}

/// Firmware written with the Pico SDK, unchanged, puts the chip into the SLEEP
/// state until an alarm of the timer, and until one of the RTC.
///
/// The firmware is `firmware/sdk/sleep.c`. Core 1 waits in the boot ROM, in
/// deep sleep, as RP2040-datasheet build 4c5ccacb2c2f section 2.11.5.1 needs.
/// The second time only the RTC and UART0 have their clocks, so that the timer
/// stands still, and hardly counts the two to three seconds.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_sleeps_until_an_alarm() {
    let mut chip = pico(&flash_image(include_bytes!("firmware/sleep.elf")));
    let expected = "timer: 0, 20 ms\r\nRTC: 0, 0 ms\r\n";
    let (tx, rx) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let session = bench.spawn(|cx| async move {
        let printed = adapter.bytes_receive(expected.len()).await;
        (printed, cx.now())
    });
    chip.sim.advance_to(Time::from_ms(4000)).unwrap();
    let (printed, at) = chip.sim.result_take(&session).expect("the firmware woke up");
    assert_eq!(String::from_utf8(printed).unwrap(), expected);
    assert!((Time::from_ms(2000)..Time::from_ms(3100)).contains(&at), "{at:?}");
}

/// Firmware written with the Pico SDK, unchanged, puts the chip into the
/// DORMANT state until a pin rises, and then runs at its full speed again.
///
/// The firmware is `firmware/sdk/dormant.c`. Before, it stops the PLLs and the
/// ring oscillator, and after it, it starts them again and sets up all clocks.
/// The timer stands still meanwhile, as RP2040-datasheet build 4c5ccacb2c2f
/// section 2.11.3 has no clock run.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_the_pico_sdk_goes_dormant_until_a_pin_rises() {
    let mut chip = pico(&flash_image(include_bytes!("firmware/dormant.elf")));
    let (asleep, awake) = ("dormant\r\n", "awake: 0, 0 ms, 125000 kHz\r\n");
    let [tx, rx, pin] = ["GPIO0", "GPIO1", "GPIO15"].map(|name| chip.pad(name).unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut button = chip.sim.component_build("button", None).on(chip.rails);
    let driver = button.driver_add(pin, Electrical::PLACEHOLDER);
    let session = button.spawn(|cx| async move {
        let mut printed = Vec::new();
        for _ in 0..2 {
            cx.drive(driver, Drive::Low);
            printed.extend(adapter.bytes_receive(asleep.len()).await);
            cx.delay(Time::from_ms(500)).await;
            cx.drive(driver, Drive::High);
            printed.extend(adapter.bytes_receive(awake.len()).await);
        }
        printed
    });
    chip.sim.advance_to(Time::from_ms(1500)).unwrap();
    let printed = chip.sim.result_take(&session).expect("the firmware woke up twice");
    assert_eq!(String::from_utf8(printed).unwrap(), [asleep, awake].concat().repeat(2));
}

/// Whether `net` was high at `time`.
fn was_high(chip: &Standalone, net: NetId, time: Time) -> bool {
    let history = chip.nets().history(net);
    history[history.partition_point(|&(at, _)| at <= time) - 1].1 == Level::High
}

/// Firmware written with pimoroni-unicorn-rs, a library for Pimoroni's Galactic
/// Unicorn, drives the board's LED matrix, and shows a colour that comes over a
/// UART.
///
/// The firmware is `firmware/unicorn/src/main.rs`. The library has a state
/// machine of PIO0 shift the picture out, which the DMA feeds without an end,
/// and a logger on the USB. The matrix has 11 rows of 53 LEDs. For each row the
/// library sends 14 frames, in which each LED has one bit of its blue, its
/// green and its red, the lowest first, and lights frame n for 2^n steps. The
/// columns come from the right, and the rows from the bottom.
///
/// The light sensor's 1.0 V are 1241 of the ADC's 4096 steps in 3.3 V.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn firmware_written_with_pimoroni_unicorn_rs_shows_a_colour_from_the_uart() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let light = sim.net_add("LIGHT");
    sim.source_add(light, rails.gnd, 1.0);
    let image = flash_image(include_bytes!("firmware/unicorn.elf"));
    let mut chip = pico_with(sim, &image, &[("GPIO28", light)], rails);

    // The computer that powers the board. The model's levels take no side
    // between two pulls, so it has only the pull-down of DM.
    let [dp, dm] = rp2040::USB.map(|name| chip.pad(name).unwrap());
    let mut j1 = chip.sim.component_build("J1", None).on(chip.rails);
    let pull_down = j1.driver_add(dm, Electrical::PLACEHOLDER);
    j1.drive(pull_down, Drive::PullDown);
    let mut host = Host::new(&mut j1, usb::Pins { dp, dm }, "a USB host");
    let computer = j1.spawn(|cx| async move {
        while cx.level(dp) != Level::High {
            cx.changed(dp).await;
        }
        host.enumerate(5).await.unwrap().strings.into_values().collect::<Vec<_>>()
    });

    let [tx, rx] = ["GPIO4", "GPIO5"].map(|name| chip.pad(name).unwrap());
    let adapter = chip.sim.component_add("adapter", None);
    chip.sim.rails_set(adapter, chip.rails);
    let mut adapter = SerialPort::new(&mut chip.sim.build(adapter), rx, tx, 115_200);
    let mut bench = chip.sim.component_build("bench", None).on(chip.rails);
    let session = bench.spawn(|cx| async move {
        assert_eq!(adapter.bytes_receive(6).await, b"ready\n");
        adapter.send(b"88FF00").await;
        let answer = adapter.bytes_receive(5).await;
        let answered = cx.now();
        // The matrix takes 3 ms for a picture. One may have begun before.
        cx.delay(Time::from_ms(6)).await;
        cx.stop();
        (answer, answered)
    });
    assert_eq!(chip.sim.run_until(Time::from_ms(400)), Ok(Stop::Requested));
    let strings = chip.sim.result_take(&computer).expect("the host found the logger");
    assert_eq!(strings[..2], ["Embassy", "USB-serial logger"]);
    let (answer, answered) = chip.sim.result_take(&session).expect("the firmware answered");
    assert_eq!(answer, b"1241\n");

    let [clock, data, latch] = ["GPIO13", "GPIO14", "GPIO15"].map(|name| chip.pad(name).unwrap());
    let row_select = ["GPIO17", "GPIO18", "GPIO19", "GPIO20"].map(|name| chip.pad(name).unwrap());
    let rises = |net| {
        let history = chip.nets().history(net);
        let from = history.partition_point(|&(time, _)| time < answered);
        history[from..].iter().filter(|(_, level)| *level == Level::High).map(|&(time, _)| time)
    };
    // Each row's frames, by the row and the bits that were shifted in.
    let mut clocks = rises(clock).peekable();
    let frames: Vec<(usize, Vec<bool>)> = rises(latch)
        .map(|time| {
            let bits = std::iter::from_fn(|| clocks.next_if(|&clock| clock < time));
            let bits = bits.map(|clock| was_high(&chip, data, clock)).collect();
            let row = row_select
                .iter()
                .rev()
                .fold(0, |row, &bit| row << 1 | usize::from(was_high(&chip, bit, time)));
            (row, bits)
        })
        .collect();
    let first = frames.windows(2).position(|pair| (pair[0].0, pair[1].0) == (10, 0)).unwrap() + 1;
    let mut picture = [[0; 3 * 53]; 11];
    for (index, (row, bits)) in frames[first..first + 11 * 14].iter().enumerate() {
        assert_eq!((*row, bits.len()), (index / 14, 3 * 53));
        for (value, &bit) in picture[*row].iter_mut().zip(bits) {
            *value |= u32::from(bit) << (index % 14);
        }
    }
    // The library scales 0x88 and 0xFF by its brightness, 255/256, to 135 and
    // 254, for which its GAMMA_14BIT has these.
    let mut expected = [[0; 3 * 53]; 11];
    expected[10][3 * 52..].copy_from_slice(&[0, 16_242, 4_043]);
    assert_eq!(picture, expected);
}
