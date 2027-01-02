//! The GPIO, its matrix and the IO MUX. TRM 1.4 chapter 5.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Element, Level};
use microsim_core::units::Resistance;
use microsim_esp::esp32c3::{Config, Standalone, Stop, device};

use crate::chip::{Bus, IRAM, bench, chip, config, idle, idle_of, iram, level, wait};

const GPIO: u32 = 0x6000_4000;
const OUT: u32 = GPIO + 0x004;
const OUT_W1TS: u32 = GPIO + 0x008;
const OUT_W1TC: u32 = GPIO + 0x00C;
const ENABLE: u32 = GPIO + 0x020;
const ENABLE_W1TS: u32 = GPIO + 0x024;
const ENABLE_W1TC: u32 = GPIO + 0x028;
const STRAP: u32 = GPIO + 0x038;
const IN: u32 = GPIO + 0x03C;
const STATUS: u32 = GPIO + 0x044;
const STATUS_W1TS: u32 = GPIO + 0x048;
const STATUS_W1TC: u32 = GPIO + 0x04C;
const PCPU_INT: u32 = GPIO + 0x05C;

/// GPIO_PINn_REG (register 5.14).
const fn pin(n: u32) -> u32 {
    GPIO + 0x074 + 4 * n
}

/// GPIO_FUNCn_OUT_SEL_CFG_REG (register 5.17).
const fn out_sel(n: u32) -> u32 {
    GPIO + 0x554 + 4 * n
}

/// IO_MUX_GPIOn_REG (register 5.21).
const fn mux(n: u32) -> u32 {
    0x6000_9004 + 4 * n
}

/// Fields of IO_MUX_GPIOn_REG: the GPIO function with 20 mA, or 10 mA on
/// GPIO2 to GPIO5.
const MATRIX: u32 = 1 << 12 | 2 << 10;
const WPD: u32 = 1 << 7;
const WPU: u32 = 1 << 8;
const IE: u32 = 1 << 9;

/// PAD_DRIVER of GPIO_PINn_REG, INT_TYPE and the CPU's bit of INT_ENA.
const OPEN_DRAIN: u32 = 1 << 2;
const fn int_type(value: u32) -> u32 {
    value << 7
}
const INT_ENA: u32 = 1 << 13;

/// Table 5.12-1, the columns "DRV" and "Reset".
#[test]
fn the_pins_have_the_reset_values_of_table_5_12_1() {
    let mut mcu = idle();
    let input = |number: u32| match number {
        0 | 1 | 11 => 0x800,
        2..=5 | 7 | 8 | 10 => 0xA00,
        18 | 19 => 0xC00,
        21 => 0x900,
        _ => 0xB00,
    };
    for n in 0..22 {
        assert_eq!(mcu.get(mux(n)), input(n), "GPIO{n}");
        assert_eq!((mcu.get(pin(n)), mcu.get(out_sel(n))), (0, 0x80), "GPIO{n}");
    }
}

/// Table 5.12-1: what a pin does to its net after a reset. U0TXD has its output
/// enabled, and an idle UART sends a high level. GPIO19 has the USB's pull-up.
/// GPIO15 is SPICLK, which SPI0 drives low between transfers.
#[test]
fn the_pins_pull_as_table_5_12_1_has_it_after_a_reset() {
    let mcu = idle();
    for n in (0..22).filter(|&n| n != 11) {
        let expected = match n {
            15 => Level::Low,
            6 | 9 | 12..=17 | 19..=21 => Level::High,
            _ => Level::Floating,
        };
        assert_eq!(level(&mcu, &format!("GPIO{n}")), expected, "GPIO{n}");
    }
}

/// Section 5.5.3, and registers 5.2 to 5.7.
#[test]
fn out_and_enable_drive_the_pins() {
    let mut mcu = idle();
    let pads = ["GPIO3", "GPIO10"];
    let levels = |mcu: &Standalone| pads.map(|pad| level(mcu, pad));
    for n in [3, 10] {
        mcu.set(mux(n), MATRIX);
    }
    assert_eq!(levels(&mcu), [Level::Floating; 2]);
    mcu.set(ENABLE_W1TS, 1 << 3 | 1 << 10);
    assert_eq!(levels(&mcu), [Level::Low; 2]);
    mcu.set(OUT_W1TS, 1 << 10);
    assert_eq!(levels(&mcu), [Level::Low, Level::High]);
    mcu.set(OUT, 1 << 3);
    assert_eq!(levels(&mcu), [Level::High, Level::Low]);
    mcu.set(OUT_W1TC, 1 << 3);
    assert_eq!(levels(&mcu), [Level::Low; 2]);
    assert_eq!((mcu.get(OUT), mcu.get(ENABLE)), (0, 1 << 3 | 1 << 10));
    mcu.set(ENABLE_W1TC, 1 << 3);
    assert_eq!(levels(&mcu), [Level::Floating, Level::Low]);
    mcu.set(ENABLE, 1 << 3);
    assert_eq!(levels(&mcu), [Level::Low, Level::Floating]);
}

/// Register 5.2: bits 25 to 22 "are invalid".
#[test]
fn out_has_22_bits() {
    let mut mcu = idle();
    mcu.set(OUT, !0);
    assert_eq!(mcu.get(OUT), 0x3F_FFFF);
}

/// Section 5.5.2: "set the field IO_MUX_GPIOx_MCU_SEL to desired IO MUX
/// function [...]. This is Function 1 (GPIO function), numeric value 1, for all
/// pins."
#[test]
fn a_pin_needs_the_gpio_function() {
    let mut mcu = idle();
    // GPIO4 is MTMS, and GPIO3 is GPIO3 as function 0 too.
    mcu.set(ENABLE, 1 << 4 | 1 << 3);
    assert_eq!(["GPIO4", "GPIO3"].map(|pad| level(&mcu, pad)), [Level::Floating, Level::Low]);
    mcu.set(mux(4), MATRIX);
    assert_eq!(level(&mcu, "GPIO4"), Level::Low);
    let text = mcu.try_set(mux(3), 3 << 12).unwrap_err().to_string();
    assert!(text.contains("IO_MUX: a reserved function of a pin"), "{text}");
}

/// Register 5.14, PAD_DRIVER: "1: open drain output".
#[test]
fn an_open_drain_pin_only_drives_low() {
    let mut mcu = idle();
    mcu.set(mux(3), MATRIX | WPU);
    mcu.set(pin(3), OPEN_DRAIN);
    mcu.set(OUT, 1 << 3);
    mcu.set(ENABLE, 1 << 3);
    let bench = bench(&mut mcu, "GPIO3");
    assert_eq!(level(&mcu, "GPIO3"), Level::High);
    mcu.drive(bench, Drive::Low);
    assert_eq!(level(&mcu, "GPIO3"), Level::Low);
    mcu.drive(bench, Drive::HighZ);
    mcu.set(OUT, 0);
    assert_eq!(level(&mcu, "GPIO3"), Level::Low);
}

/// Register 5.17, OUT_INV_SEL and OEN_INV_SEL.
#[test]
fn the_matrix_inverts_the_output_and_its_enable() {
    let mut mcu = idle();
    mcu.set(mux(3), MATRIX);
    mcu.set(out_sel(3), 0x80 | 1 << 8 | 1 << 10);
    assert_eq!(level(&mcu, "GPIO3"), Level::High);
    mcu.set(OUT, 1 << 3);
    assert_eq!(level(&mcu, "GPIO3"), Level::Low);
    mcu.set(ENABLE, 1 << 3);
    assert_eq!(level(&mcu, "GPIO3"), Level::Floating);
}

/// Table 5.11-1: U0TXD_out is signal 6, and its output is always enabled with
/// OEN_SEL clear. With it set GPIO_ENABLE_REG enables it.
#[test]
fn the_matrix_gives_a_pin_a_peripherals_signal() {
    let mut mcu = idle();
    mcu.set(mux(3), MATRIX);
    mcu.set(out_sel(3), 6);
    assert_eq!(level(&mcu, "GPIO3"), Level::High);
    mcu.set(out_sel(3), 6 | 1 << 9);
    assert_eq!(level(&mcu, "GPIO3"), Level::Floating);
    mcu.set(ENABLE, 1 << 3);
    assert_eq!(level(&mcu, "GPIO3"), Level::High);
}

/// Section 5.4.4: "it is necessary to enable the input via IO MUX by setting
/// IO_MUX_GPIOx_FUN_IE bit".
#[test]
fn in_reads_the_pins_whose_input_is_enabled() {
    let mut mcu = idle();
    let pad = bench(&mut mcu, "GPIO3");
    mcu.drive(pad, Drive::High);
    mcu.set(mux(3), MATRIX);
    assert_eq!(mcu.get(IN) & 1 << 3, 0);
    mcu.set(mux(3), MATRIX | IE);
    assert_eq!(mcu.get(IN) & 1 << 3, 1 << 3);
    mcu.drive(pad, Drive::Low);
    assert_eq!(mcu.get(IN) & 1 << 3, 0);
}

#[test]
fn reading_a_pin_that_floats_is_a_finding() {
    let mut mcu = idle();
    bench(&mut mcu, "GPIO3");
    let text = mcu.try_get(IN).unwrap_err().to_string();
    assert!(text.contains("GPIO3"), "{text}");
    for (pull, expected) in [(WPU, 1 << 3), (WPD, 0)] {
        let mut mcu = idle();
        bench(&mut mcu, "GPIO3");
        mcu.set(mux(3), MATRIX | IE | pull);
        assert_eq!(mcu.get(IN) & 1 << 3, expected);
    }
}

/// The resistance in ohms between `pad` and the rail that it pulls or drives
/// to, by a resistor of `ohms` to the other rail.
fn measured(mcu: &mut Standalone, pad: &str, up: bool, ohms: u32) -> f64 {
    let (net, rails) = (mcu.pad(pad).unwrap(), mcu.rails);
    let (to, other) = if up { (rails.vcc, rails.gnd) } else { (rails.gnd, rails.vcc) };
    let resistance = Resistance::from_ohms(ohms.into());
    let mut r1 = mcu.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends: [net, other], resistance });
    let across = |a, b| mcu.sim.voltage(a, b).unwrap().abs();
    f64::from(ohms) * across(to, net) / across(net, other)
}

/// Datasheet v2.5 table 5-4: RPU and RPD are 45 kΩ.
#[test]
fn a_pin_pulls_through_45_kilohm() {
    for (pull, up) in [(WPU, true), (WPD, false)] {
        let mut mcu = idle();
        mcu.set(mux(3), MATRIX | pull);
        let ohms = measured(&mut mcu, "GPIO3", up, 10_000);
        assert!((ohms - 45e3).abs() < 1.0, "{ohms}");
    }
}

/// Table 5.12-1, "Drive Strength", with the currents of datasheet v2.5 table
/// 5-4, 40 mA at 0.66 V below the supply for the highest: 1 is about 20 mA and
/// 2 about 10 mA on GPIO2 to GPIO5, GPIO18 and GPIO19, and the other way round
/// elsewhere.
#[test]
fn fun_drv_selects_the_drive_strength() {
    for (number, currents) in [(3, [5.0, 20.0, 10.0, 40.0]), (10, [5.0, 10.0, 20.0, 40.0])] {
        for (drive, milliamps) in (0..).zip(currents) {
            let mut mcu = idle();
            mcu.set(mux(number), 1 << 12 | drive << 10);
            mcu.set(OUT, 1 << number);
            mcu.set(ENABLE, 1 << number);
            let ohms = measured(&mut mcu, &format!("GPIO{number}"), true, 1_000);
            let expected = 660.0 / milliamps;
            // The description gives the voltage at the lowest supply.
            assert!((ohms / expected - 1.0).abs() < 0.1, "GPIO{number}, {drive}: {ohms}");
        }
    }
}

/// Register 5.14, INT_TYPE, as the level of the pin goes up and down.
#[test]
fn a_pins_interrupt_is_pending_by_its_type() {
    // The type, and whether the bit is set after each of a low level, a rising
    // edge, its high level, a falling edge and its low level.
    let cases = [
        (0, [false, false, false, false, false]),
        (1, [false, true, false, false, false]),
        (2, [false, false, false, true, false]),
        (3, [false, true, false, true, false]),
        (4, [true, true, false, true, true]),
        (5, [false, true, true, true, false]),
    ];
    for (kind, expected) in cases {
        let mut mcu = idle();
        let pad = bench(&mut mcu, "GPIO3");
        mcu.drive(pad, Drive::Low);
        mcu.set(mux(3), MATRIX | IE);
        mcu.set(pin(3), int_type(kind) | INT_ENA);
        mcu.run(5).unwrap();
        let mut found = vec![mcu.get(STATUS) == 1 << 3];
        for drive in [Drive::High, Drive::Low] {
            mcu.set(STATUS_W1TC, !0);
            mcu.drive(pad, drive);
            mcu.run(5).unwrap();
            found.push(mcu.get(STATUS) == 1 << 3);
            mcu.set(STATUS_W1TC, !0);
            mcu.run(5).unwrap();
            found.push(mcu.get(STATUS) == 1 << 3);
        }
        // A level that is over stays pending until its bit is cleared, which
        // the loop does just before the edge.
        assert_eq!(found, expected, "type {kind}");
    }
}

/// A program on an ESP32-C3 of revision 0.4 drove a pin that was its own input.
/// A load right after the store had the level in IN and not in STATUS, where
/// the next one had it, 12 cycles of a CPU at 160 MHz later.
#[test]
fn an_edge_gets_to_status_after_it_gets_to_in() {
    let mut mcu = idle();
    let pad = bench(&mut mcu, "GPIO3");
    mcu.drive(pad, Drive::Low);
    mcu.set(mux(3), MATRIX | IE);
    mcu.set(pin(3), int_type(1) | INT_ENA);
    mcu.run(5).unwrap();
    mcu.drive(pad, Drive::High);
    // APB_CLK has 20 MHz.
    wait(&mut mcu, Time::from_ns(50));
    assert_eq!((mcu.get(IN) >> 3 & 1, mcu.get(STATUS)), (1, 0));
    wait(&mut mcu, Time::from_ns(200));
    assert_eq!(mcu.get(STATUS), 1 << 3);
}

/// Registers 5.10 to 5.13: firmware sets and clears the bits, and PCPU_INT has
/// those that are enabled.
#[test]
fn status_is_set_and_cleared_by_firmware() {
    let mut mcu = idle();
    mcu.set(pin(3), INT_ENA);
    mcu.set(STATUS_W1TS, 1 << 3 | 1 << 4);
    assert_eq!((mcu.get(STATUS), mcu.get(PCPU_INT)), (1 << 3 | 1 << 4, 1 << 3));
    mcu.set(STATUS_W1TC, 1 << 3);
    assert_eq!((mcu.get(STATUS), mcu.get(PCPU_INT)), (1 << 4, 0));
    mcu.set(STATUS, 1 << 3);
    assert_eq!(mcu.get(STATUS), 1 << 3);
}

/// Register 5.8 and section 7.1: the levels of GPIO2, GPIO8 and GPIO9 as the
/// chip comes out of its reset.
#[test]
fn strap_has_the_levels_of_the_strapping_pins_at_the_reset() {
    for (levels, expected) in [
        ([Drive::High, Drive::HighZ, Drive::HighZ], 0b1000),
        ([Drive::High, Drive::High, Drive::High], 0b1101),
        ([Drive::Low, Drive::High, Drive::Low], 0b0100),
        ([Drive::Low, Drive::Low, Drive::High], 0b0001),
    ] {
        let mut mcu = Standalone::new(config()).unwrap();
        let pads = ["GPIO9", "GPIO8", "GPIO2"].map(|pad| bench(&mut mcu, pad));
        for (pad, level) in pads.into_iter().zip(levels) {
            mcu.drive(pad, level);
        }
        mcu.load(&[microsim_loader::Segment { addr: IRAM, data: vec![0x6F, 0, 0, 0] }]).unwrap();
        mcu.run(4).unwrap();
        for pad in pads {
            mcu.drive(pad, Drive::Low);
        }
        assert_eq!(mcu.get(STRAP), expected, "{levels:?}");
    }
}

/// Table 7.1-1: GPIO9 has a pull-up, and table 7.2-1: the others do not matter
/// then.
#[test]
fn a_chip_with_nothing_on_its_strapping_pins_boots_from_the_flash() {
    assert_eq!(idle().get(STRAP), 0b1000);
}

/// Table 7.2-1: with GPIO9 low GPIO8 decides the boot mode.
#[test]
fn a_strapping_pin_that_floats_and_matters_is_a_finding() {
    let mut mcu = Standalone::new(config()).unwrap();
    let gpio9 = bench(&mut mcu, "GPIO9");
    mcu.drive(gpio9, Drive::Low);
    mcu.load(&[microsim_loader::Segment { addr: IRAM, data: vec![0x6F, 0, 0, 0] }]).unwrap();
    mcu.run(4).unwrap();
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.get(STRAP), 0);
    let findings = mcu.sim.findings();
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].net, mcu.pad("GPIO8").ok());
}

/// Table 14.7-6: a word gives its parts to a narrower read, and a narrower
/// write is not one that the peripherals take.
#[test]
fn a_register_is_read_in_parts_and_written_as_a_word() {
    let mut mcu = idle();
    mcu.set(OUT, 0x12_3456);
    assert_eq!(mcu.read(OUT, Size::Half).unwrap(), 0x3456);
    assert_eq!(mcu.read(OUT + 2, Size::Byte).unwrap(), 0x12);
    let text = mcu.write(OUT, Size::Byte, 0).unwrap_err().to_string();
    assert!(text.contains("a write of less than a word to a peripheral"), "{text}");
}

/// Registers 5.18 and 5.24. The clock of the registers stops only while nothing
/// uses them, unless the bit is set: "the clock is free running" then.
#[test]
fn the_clock_gates_of_the_registers_change_nothing() {
    let mut mcu = idle();
    assert_eq!(mcu.get(GPIO + 0x62C), 1);
    mcu.set(GPIO + 0x62C, 0);
    assert_eq!(mcu.get(GPIO + 0x62C), 0);
    mcu.set(OUT, 1 << 3);
    assert_eq!(mcu.get(OUT), 1 << 3);
    for value in [1 << 31, 0] {
        mcu.set(GPIO + 0xF20, value);
        assert_eq!(mcu.get(GPIO + 0xF20), value);
    }
}

#[test]
fn what_a_pin_cannot_do_yet_is_a_fault() {
    let cases = [
        (mux(3), 1 << 15, "the filter of a pin's input"),
        (mux(3), WPU | WPD, "a pin with its pull-up and its pull-down"),
        (mux(2), 2 << 12, "a pin's function of the SPI2"),
        (out_sel(3), 45, "ledc_ls_sig_out0"),
        (out_sel(3), 20, "an output signal without a name"),
        (out_sel(3), 129, "an output signal without a name"),
        (ENABLE, 1 << 11, "the output of GPIO11, the pin VDD_SPI,"),
        (ENABLE, 1 << 18, "the output of GPIO18 and GPIO19, which the USB has,"),
        (pin(3), 1, "the synchronisation of a pin's input"),
        (pin(3), 1 << 14, "a pin's non-maskable interrupt"),
        (pin(3), int_type(6), "a reserved INT_TYPE of a pin"),
        (IN, 0, "a write to a read-only register"),
        (GPIO, 0, "BT_SELECT is not modelled"),
        (GPIO + 0x60, 0, "offset 0x60, where it has no register,"),
        (GPIO + 0xF00, 0, "GPIO_SD: SIGMADELTA0 is not modelled"),
    ];
    for (register, value, expected) in cases {
        let text = idle().try_set(register, value).unwrap_err().to_string();
        assert!(text.contains(expected), "{text}");
    }
}

/// ESP-IDF 5.5 sets a bit of them as a bit field, which reads them first. Were
/// what they read anything but 0, that would change other pins.
#[test]
fn the_registers_that_set_and_clear_bits_read_as_zero() {
    let mut mcu = idle();
    mcu.set(OUT_W1TS, 1 << 10);
    mcu.set(ENABLE_W1TS, 1 << 3);
    for register in [OUT_W1TS, OUT_W1TC, ENABLE_W1TS, ENABLE_W1TC, STATUS_W1TS, STATUS_W1TC] {
        assert_eq!(mcu.get(register), 0);
    }
}

/// Datasheet v2.5 table 1-1: the parts with 16 GPIOs do not have the pins of
/// the flash.
#[test]
fn the_package_decides_which_gpios_have_pins() {
    let mcu = idle();
    let with_16 = idle_of(Config::new(device()).part("ESP32-C3FH4X").entry(IRAM));
    let pads = |mcu: &Standalone| (0..22).filter(|n| mcu.pad(&format!("GPIO{n}")).is_ok()).count();
    assert_eq!((pads(&mcu), pads(&with_16)), (21, 15));
}

/// A program in the SRAM that blinks GPIO8, as the LED of many boards is there.
#[test]
fn a_program_in_the_sram_blinks_a_pin() {
    let mut mcu = chip(iram!(
        "
        lui a0, 0x60004
        lui a1, 0x60009
        li a2, 1 << 12 | 2 << 10
        sw a2, 0x24(a1)
        li a2, 1 << 8
        sw a2, 0x24(a0)
        again:
        sw a2, 0x08(a0)
        li a3, 100
        1:
        addi a3, a3, -1
        bnez a3, 1b
        sw a2, 0x0C(a0)
        li a3, 100
        1:
        addi a3, a3, -1
        bnez a3, 1b
        j again
        "
    ));
    assert_eq!(mcu.run_until(Time::from_us(1_000)), Ok(Stop::Deadline));
    let net = mcu.pad("GPIO8").unwrap();
    let history = mcu.nets().history(net);
    let levels: Vec<Level> = history.iter().map(|(_, level)| *level).collect();
    // It floats, is low once its output is enabled, and then blinks.
    assert_eq!(levels[..2], [Level::Floating, Level::Low]);
    assert!(levels.len() > 20, "{levels:?}");
    for pair in levels[1..].windows(2) {
        assert!(matches!(pair, [Level::Low, Level::High] | [Level::High, Level::Low]), "{pair:?}");
    }
}
