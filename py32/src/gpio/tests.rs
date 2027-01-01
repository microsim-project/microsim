//! Tests of the ports, the boot pin and the reset pin against the PY32F030
//! Reference Manual V1.6 ("RM") and the PY32F030 Datasheet V1.8 ("DS").

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, SourceId};
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::py32f030::{Config, Param, Standalone, device};

/// The PY32F030's tRSTTEMPO, typical: DS table 5-6.
const TYPICAL: Time = Time::from_us(4_000);

/// Drives PA5 high and spins. On its first start it asks for a software reset
/// 2,000 loops later. It counts its starts in RAM.
const PA5_ON_THEN_RESET: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA5 an output
        ldr r1, =0xEBFFF7FF
        str r1, [r0]
        movs r1, #0x20      @ GPIOA_BSRR
        str r1, [r0, #0x18]
        ldr r0, =0x20000800 @ the starts
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #1
        bne spin
        ldr r1, =2000
    1:  subs r1, #1
        bne 1b
        ldr r0, =0xE000ED0C @ AIRCR
        ldr r1, =0x05FA0004 @ VECTKEY and SYSRESETREQ
        str r1, [r0]
    spin:
        b spin
    "
);

/// Spins.
const IDLE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        b main
    "
);

fn us(us: u64) -> Time {
    Time::from_us(us)
}

fn chip(config: Config, firmware: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(firmware, EM_ARM).unwrap()).unwrap();
    mcu
}

/// The board's driver on `pin`.
fn bench(mcu: &mut Standalone, pin: &str) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

fn level(mcu: &Standalone, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
}

/// When PA5 went high, oldest first.
fn starts(mcu: &Standalone) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad("PA5").unwrap());
    history.iter().filter(|&&(_, level)| level == Level::High).map(|&(time, _)| time).collect()
}

/// RM section 9.3.1: "PA14-SWCLK: in pull-down mode", "PA13-SWDIO: in pull-up
/// mode" and "PF4-Boot: in pull-down mode". RM section 7.1.3: NRST has the
/// pull-up RPU in figure 7-1. The other pins are in analog mode.
#[test]
fn only_the_debug_boot_and_reset_pins_have_pulls_after_reset() {
    let mcu = chip(Config::new(device()).skip_start_up(), IDLE);
    let high = ["PA13", "PF2"];
    let low = ["PA14", "PF4"];
    for pin in &device().pins {
        let expected = match pin.as_str() {
            pin if high.contains(&pin) => Level::High,
            pin if low.contains(&pin) => Level::Low,
            _ => Level::Floating,
        };
        assert_eq!(level(&mcu, pin), expected, "{pin}");
    }
}

/// RM section 9.4: "The GPIO related registers can be written in word, half
/// word and byte mode." RM section 9.3.5: "the set operation has priority" in
/// GPIOx_BSRR.
#[test]
fn a_port_takes_byte_writes_and_setting_a_bit_wins_over_resetting_it() {
    let program = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021034 @ RCC_IOPENR
            movs r1, #2
            str r1, [r0]
            ldr r0, =0x50000400 @ GPIOB_MODER: PB0 to PB3 outputs
            movs r1, #0x55
            strb r1, [r0]
            ldr r1, =0x00050003 @ GPIOB_BSRR: BR2, BR0, BS1, BS0
            str r1, [r0, #0x18]
        spin:
            b spin
        "
    );
    let mut mcu = chip(Config::new(device()).skip_start_up(), program);
    mcu.advance_to(us(20)).unwrap();
    let levels = ["PB0", "PB1", "PB2", "PB3", "PB4"].map(|pin| level(&mcu, pin));
    assert_eq!(levels, [Level::High, Level::High, Level::Low, Level::Low, Level::Floating]);
}

/// RM table 3-3: with BOOT0 at 1, the system memory is the boot area with
/// nBOOT1 at 1, as shipped, and it is not modelled.
#[test]
fn a_high_level_on_boot0_at_power_on_is_a_fault() {
    for config in [Config::new(device()).skip_start_up(), Config::new(device())] {
        let mut mcu = chip(config, IDLE);
        let boot0 = bench(&mut mcu, "PF4");
        mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
        let text = mcu.advance_to(Time::from_ms(10)).unwrap_err().to_string();
        assert!(text.contains("BOOT0 is high at reset"), "{text}");
    }
}

/// RM table 3-3: with BOOT0 at 0, main flash is the boot area. Only the level
/// as the chip leaves reset counts, so the pin is free before and after.
#[test]
fn boot0_counts_only_as_the_chip_leaves_reset() {
    let mut mcu = chip(Config::new(device()).params(Param::Typical), IDLE);
    let boot0 = bench(&mut mcu, "PF4");
    mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
    mcu.driver_schedule(boot0, Drive::HighZ, TYPICAL - us(1));
    mcu.driver_schedule(boot0, Drive::High, TYPICAL + us(1));
    mcu.advance_to(Time::from_ms(5)).unwrap();
}

/// The boot pin counts at every reset: RM section 3.5 has the CPU boot "after
/// this startup delay has elapsed".
#[test]
fn a_high_level_on_boot0_at_a_software_reset_is_a_fault() {
    let mut mcu = chip(Config::new(device()).skip_start_up(), PA5_ON_THEN_RESET);
    let boot0 = bench(&mut mcu, "PF4");
    mcu.driver_schedule(boot0, Drive::High, us(20));
    mcu.advance_to(us(100)).unwrap();
    let text = mcu.advance_to(Time::from_ms(2)).unwrap_err().to_string();
    assert!(text.contains("BOOT0 is high at reset"), "{text}");
}

/// RM section 7.1.3: "the reset generated inside the chip is not output on the
/// NRST pin", for the power-on reset and a software reset.
#[test]
fn nrst_shows_neither_the_power_on_reset_nor_a_software_reset() {
    let mut mcu = chip(Config::new(device()).params(Param::Typical), PA5_ON_THEN_RESET);
    mcu.advance_to(Time::from_ms(6)).unwrap();
    let starts = starts(&mcu);
    assert_eq!(starts.len(), 2, "{starts:?}");
    assert!(starts[0] > TYPICAL && starts[0] < TYPICAL + us(10), "{starts:?}");
    let nrst = mcu.nets().history(mcu.pad("PF2").unwrap());
    assert!(nrst.iter().all(|&(_, level)| level == Level::High), "{nrst:?}");
}

/// RM section 7.1.3: "NRST must meet the minimum width of 20 us, and the signal
/// less than this width will be filtered out."
#[test]
fn a_reset_pulse_needs_20_us() {
    for (length, enough) in [(us(20), true), (us(20) - Time::from_ns(1), false)] {
        let mut mcu = chip(Config::new(device()).skip_start_up(), PA5_ON_THEN_RESET);
        let nrst = bench(&mut mcu, "PF2");
        mcu.driver_schedule(nrst, Drive::Low, us(50));
        mcu.driver_schedule(nrst, Drive::HighZ, us(50) + length);
        mcu.sim.allow(FindingKind::PulseDuration);
        mcu.advance_to(us(200)).unwrap();
        assert_eq!(mcu.sim.findings().is_empty(), enough, "{length}");
        assert_eq!(starts(&mcu).len(), 2, "{length}");
    }
}

/// RM section 7.1.3, GPIO mode: "the PIN can be used as a standard GPIO, like
/// PF2. The reset function on the pin does not work."
#[test]
fn as_a_gpio_pf2_does_not_reset_the_chip() {
    let config = Config::new(device()).option("NRST_MODE", 1).params(Param::Typical);
    let mut mcu = chip(config, IDLE);
    let pf2 = bench(&mut mcu, "PF2");
    assert_eq!(level(&mcu, "PF2"), Level::Floating);
    mcu.nets_mut().drive(pf2, Drive::Low, Time::ZERO);
    mcu.advance_to(TYPICAL + us(1)).unwrap();
    assert!(!mcu.chip.held_in_reset());
}

/// The chip at 3 V, spinning, with a source that holds `pin` at `volts`.
fn held(pin: &str, volts: f64) -> (Standalone, SourceId) {
    let mut mcu = chip(Config::new(device()).skip_start_up(), IDLE);
    mcu.volts_set(3.0);
    let (net, gnd) = (mcu.pad(pin).unwrap(), mcu.rails.gnd);
    let source = mcu.sim.source_add(net, gnd, volts);
    (mcu, source)
}

/// DS table 5-22: VIL is at most 0.3 VCC, and VIH at least 0.7 VCC. Between
/// them nothing says what the pin reads. PA14 has its pull-down on after reset
/// (RM section 9.3.1), against which the source holds it.
#[test]
fn a_pin_reads_low_up_to_vil_and_high_from_vih() {
    for (volts, bit) in [(0.0, 0), (0.9, 0), (2.1, 1), (3.0, 1)] {
        let (mut mcu, _) = held("PA14", volts);
        mcu.write(0x4002_1034, Size::Word, 1).unwrap(); // RCC_IOPENR
        assert_eq!(mcu.read(0x5000_0010, Size::Word).unwrap() >> 14 & 1, bit, "{volts} V");
    }
    for volts in [0.91, 2.09] {
        let (mut mcu, _) = held("PA14", volts);
        mcu.write(0x4002_1034, Size::Word, 1).unwrap(); // RCC_IOPENR
        let text = mcu.read(0x5000_0010, Size::Word).unwrap_err().to_string();
        assert!(text.contains("PA14"), "{text}");
    }
}

/// DS table 5-24: NRST's VIL is at most 0.2 VCC, lower than the other pins',
/// and its VIH at least 0.7 VCC.
#[test]
fn nrst_has_a_lower_vil_than_the_other_pins() {
    let (mut mcu, source) = held("PF2", 3.0);
    mcu.advance_to(us(10)).unwrap();
    assert!(!mcu.chip.held_in_reset());
    mcu.sim.source_set(source, 0.6);
    mcu.advance_to(us(50)).unwrap();
    assert!(mcu.chip.held_in_reset());
    mcu.sim.source_set(source, 2.1);
    mcu.advance_to(us(60)).unwrap();
    assert!(!mcu.chip.held_in_reset());
    mcu.sim.source_set(source, 0.7);
    let text = mcu.advance_to(us(70)).unwrap_err().to_string();
    assert!(text.contains("PF2"), "{text}");
}

/// RM table 3-3: with BOOT0 at 1, the chip does not boot from main flash. A
/// source holds the pin against its pull-down.
#[test]
fn boot0_is_read_by_its_voltage() {
    for (volts, expected) in [(0.9, None), (1.5, Some("PF4")), (2.1, Some("BOOT0 is high"))] {
        let (mut mcu, _) = held("PF4", volts);
        let text = mcu.advance_to(us(10)).err().map(|fault| fault.to_string());
        match (text, expected) {
            (None, None) => {}
            (Some(text), Some(expected)) if text.contains(expected) => {}
            other => panic!("{volts} V: {other:?}"),
        }
    }
}

/// DS tables 5-22 and 5-24, the PY32F003 Datasheet V1.9 tables 5-19 and 5-21,
/// and the PY32F002A Datasheet V0.2 tables 5-18 and 5-20: RPU and RPD are from
/// 30 kΩ to 70 kΩ, and 50 kΩ typically.
#[test]
fn every_chip_has_the_pulls_of_its_datasheet() {
    use microsim_core::param::Limits;
    use microsim_core::units::Resistance;

    let kohm = |kohm: u64| Some(Resistance::from_ohms(1_000 * kohm));
    let limits = Limits { minimum: kohm(30), typical: kohm(50), maximum: kohm(70) };
    for device in [device(), crate::py32f003::device(), crate::py32f002a::device()] {
        for symbol in ["RPU", "RPD", "RPU(NRST)"] {
            let parameter = device.parameters.iter().find(|other| other.symbol == symbol);
            let resistance = parameter.and_then(microsim_desc::Parameter::resistance);
            assert_eq!(resistance, Some(limits), "{} {symbol}", device.name);
        }
    }
}

const FLASH: u32 = 0x0800_0000;
const SRAM: u32 = 0x2000_0000;

/// Put a stack pointer, a reset vector and `b .` at 8 into the SRAM.
fn load_into_sram(mcu: &mut Standalone) {
    let words = [0x2000_0C00_u32, SRAM + 9, 0xE7FE_E7FE];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: SRAM, data }]).unwrap();
}

/// SYSCFG_CFGR1's MEM_MODE, with SYSCFG clocked by RCC_APBENR2.
fn mem_mode(mcu: &mut Standalone) -> u32 {
    mcu.write(0x4002_1040, Size::Word, 1).unwrap();
    mcu.read(0x4001_0000, Size::Word).unwrap() & 0b11
}

/// RM table 3-3: with BOOT0 at 1 and nBOOT1 at 0, the SRAM is the boot area.
/// Section 3.5: "the CPU fetches the top-of-stack value from address
/// 0x0000 0000, then starts code executes from the boot memory". Section
/// 10.1.1: MEM_MODE is 11 then.
#[test]
fn boot0_high_with_nboot1_at_0_boots_from_the_sram() {
    let config = || Config::new(device()).option("NBOOT1", 0);
    for config in [config().skip_start_up(), config()] {
        let mut mcu = chip(config, IDLE);
        load_into_sram(&mut mcu);
        let boot0 = bench(&mut mcu, "PF4");
        mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
        mcu.advance_to(Time::from_ms(10)).unwrap();
        assert!(!mcu.chip.held_in_reset());
        assert_eq!((mcu.cpu.pc, mcu.cpu.sp()), (SRAM + 8, 0x2000_0C00));
        assert_eq!(mcu.read(0, Size::Word), Ok(0x2000_0C00));
        assert_eq!(mem_mode(&mut mcu), 0b11);
    }
}

/// RM table 3-3: with BOOT0 at 0, main flash is the boot area whatever nBOOT1
/// is, at every reset.
#[test]
fn each_reset_picks_the_boot_memory_anew() {
    let mut mcu = chip(Config::new(device()).option("NBOOT1", 0).skip_start_up(), IDLE);
    load_into_sram(&mut mcu);
    let boot0 = bench(&mut mcu, "PF4");
    for (level, mode, code) in
        [(Drive::HighZ, 0, FLASH), (Drive::High, 0b11, SRAM), (Drive::Low, 0, FLASH)]
    {
        let now = mcu.now();
        mcu.nets_mut().drive(boot0, level, now);
        mcu.reset(Reset::Software).unwrap();
        mcu.advance_to(now + Time::from_ms(10)).unwrap();
        assert_eq!(mem_mode(&mut mcu), mode, "{level:?}");
        let sp = mcu.read(code, Size::Word).unwrap();
        assert_eq!(mcu.read(0, Size::Word), Ok(sp), "{level:?}");
        assert_eq!(mcu.cpu.sp(), sp, "{level:?}");
    }
}

/// RM section 4.6.2 has the main flash out of reach of a chip that boots from
/// the SRAM with the read protection on.
#[test]
fn booting_from_the_sram_with_the_read_protection_on_is_refused() {
    let config = Config::new(device()).option("NBOOT1", 0).option("RDP", 0xBB);
    let mut mcu = chip(config.skip_start_up(), IDLE);
    let boot0 = bench(&mut mcu, "PF4");
    mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
    let text = mcu.advance_to(Time::from_ms(10)).unwrap_err().to_string();
    assert!(text.contains("with the read protection on"), "{text}");
}

/// PY32F040 Reference Manual V0.2 section 9.3.1: "PA14-SWCLK: in pull-down
/// mode", "PA13-SWDIO: in pull-up mode" and "PF8-Boot: in pull-down mode".
/// Section 7.1.3 has NRST, PF2, with a pull-up. The other pins are in analog
/// mode.
#[test]
fn only_the_debug_boot_and_reset_pins_of_the_py32f040_have_pulls_after_reset() {
    let device = crate::py32f040::device();
    let mcu = chip(Config::new(device).skip_start_up(), IDLE);
    for pin in &device.pins {
        let expected = match pin.as_str() {
            "PA13" | "PF2" => Level::High,
            "PA14" | "PF8" => Level::Low,
            _ => Level::Floating,
        };
        assert_eq!(level(&mcu, pin), expected, "{pin}");
    }
}

/// PY32F040 Reference Manual V0.2 table 3-3: with BOOT0, PF8, at 1, the boot
/// area is the SRAM if nBOOT1 is 0, and otherwise the system memory, which is
/// not modelled.
#[test]
fn the_py32f040_boots_by_pf8() {
    let config = || Config::new(crate::py32f040::device()).skip_start_up();
    let mut mcu = chip(config().option("NBOOT1", 0), IDLE);
    load_into_sram(&mut mcu);
    let boot0 = bench(&mut mcu, "PF8");
    mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
    mcu.advance_to(Time::from_ms(10)).unwrap();
    assert_eq!((mcu.cpu.pc, mcu.cpu.sp()), (SRAM + 8, 0x2000_0C00));
    let mut mcu = chip(config(), IDLE);
    let boot0 = bench(&mut mcu, "PF8");
    mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
    let text = mcu.advance_to(Time::from_ms(10)).unwrap_err().to_string();
    assert!(text.contains("BOOT0 is high at reset"), "{text}");
}

/// PY32F040 Reference Manual V0.2 section 9.1: port F has PF0 to PF9. Section
/// 9.4.10: GPIOx_AFRH selects one of 16 functions for pins 8 to 15.
#[test]
fn port_f_of_the_py32f040_has_ten_pins() {
    const GPIOF: u32 = 0x5000_1400;
    let mut mcu = chip(Config::new(crate::py32f040::device()).skip_start_up(), IDLE);
    mcu.write(0x4002_1034, Size::Word, 1 << 5).unwrap(); // RCC_IOPENR
    for (offset, reset, kept, lacked) in [
        (0x00, 0x000C_FFFF, 0x000F_FFFF, 1 << 20),
        // PF2 is NRST, whose bits stay.
        (0x04, 0, 0x3FB, 1 << 10),
        (0x24, 0, 0xFF, 1 << 8),
    ] {
        assert_eq!(mcu.read(GPIOF + offset, Size::Word), Ok(reset));
        mcu.write(GPIOF + offset, Size::Word, kept).unwrap();
        assert_eq!(mcu.read(GPIOF + offset, Size::Word), Ok(kept));
        assert!(mcu.write(GPIOF + offset, Size::Word, lacked).is_err(), "{offset:#x}");
    }
}

/// PY32F031 Reference Manual V0.6 section 9.3.1: "PA14-SWCLK: in pull-down
/// mode", "PA13-SWDIO: in pull-up mode" and "PF7-Boot: in pull-down mode".
/// Section 7.1.2 has NRST, PF2, with a pull-up. The other pins are in analog
/// mode.
#[test]
fn only_the_debug_boot_and_reset_pins_of_the_py32f031_have_pulls_after_reset() {
    let device = crate::py32f031::device();
    let mcu = chip(Config::new(device).skip_start_up(), IDLE);
    for pin in &device.pins {
        let expected = match pin.as_str() {
            "PA13" | "PF2" => Level::High,
            "PA14" | "PF7" => Level::Low,
            _ => Level::Floating,
        };
        assert_eq!(level(&mcu, pin), expected, "{pin}");
    }
}

/// PY32F031 Reference Manual V0.6 table 3-3: with BOOT0, PF7, at 1 and nBOOT1
/// at 0, the boot area is the SRAM.
#[test]
fn the_py32f031_boots_by_pf7() {
    let config = Config::new(crate::py32f031::device()).skip_start_up();
    let mut mcu = chip(config.option("NBOOT1", 0), IDLE);
    load_into_sram(&mut mcu);
    let boot0 = bench(&mut mcu, "PF7");
    mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
    mcu.advance_to(Time::from_ms(10)).unwrap();
    assert_eq!((mcu.cpu.pc, mcu.cpu.sp()), (SRAM + 8, 0x2000_0C00));
}

/// PY32F031 Reference Manual V0.6 section 9.1: port F has PF0 to PF11. Section
/// 9.4.1 gives GPIOF_MODER 0x00FF_3FFF after reset, with PF7 as an input.
#[test]
fn port_f_of_the_py32f031_has_twelve_pins() {
    const GPIOF: u32 = 0x5000_1400;
    let mut mcu = chip(Config::new(crate::py32f031::device()).skip_start_up(), IDLE);
    mcu.write(0x4002_1034, Size::Word, 1 << 5).unwrap(); // RCC_IOPENR
    for (offset, reset, kept, lacked) in [
        (0x00, 0x00FF_3FFF, 0x00FF_FFFF, 1 << 24),
        // PF2 is NRST, whose bits stay.
        (0x04, 0, 0xFFB, 1 << 12),
        (0x24, 0, 0xFFFF, 1 << 16),
    ] {
        assert_eq!(mcu.read(GPIOF + offset, Size::Word), Ok(reset));
        mcu.write(GPIOF + offset, Size::Word, kept).unwrap();
        assert_eq!(mcu.read(GPIOF + offset, Size::Word), Ok(kept));
        assert!(mcu.write(GPIOF + offset, Size::Word, lacked).is_err(), "{offset:#x}");
    }
}

/// PY32F021 Datasheet (Chinese) V0.5 tables 3-3 to 3-5: the functions of I2C2,
/// which the chip lacks by its table 1-1. Those of I2C1 beside them are there.
#[test]
fn the_pin_functions_of_the_py32f021_for_i2c2_are_refused() {
    let mcu = || {
        let config = Config::new(crate::py32f021::device()).skip_start_up();
        let mut mcu = chip(config, IDLE);
        mcu.write(0x4002_1034, Size::Word, 0b10_0011).unwrap(); // RCC_IOPENR
        mcu
    };
    let select = |mcu: &mut Standalone, port: u32, pin: u32, function: u32| {
        let register = 0x5000_0000 + 0x400 * port + 0x20 + 4 * (pin / 8);
        mcu.write(register, Size::Word, function << (4 * (pin % 8)))
    };
    let (a, b, f) = (0, 1, 5);
    let mut lacked = vec![(b, 8, 5), (b, 8, 14), (f, 5, 12), (f, 6, 12)];
    lacked.extend([2, 3, 7, 8, 9, 10, 11, 12].map(|pin| (a, pin, 11)));
    lacked.extend([6, 7, 10, 11].map(|pin| (b, pin, 11)));
    lacked.extend([0, 1, 5, 6].map(|pin| (f, pin, 11)));
    for (port, pin, function) in lacked {
        let fault = select(&mut mcu(), port, pin, function).unwrap_err().to_string();
        assert!(fault.contains("a pin function of I2C2"), "{port}, {pin}, {function}: {fault}");
    }
    // PB6 and PB7 as I2C1's SCL and SDA.
    for pin in [6, 7] {
        select(&mut mcu(), b, pin, 6).unwrap();
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 9.3.1: SWD_MODE at 00 has
/// SWDIO on PA13 and SWCLK on PA14, at 01 on PF1 and PF0, at 10 on PF1 and PA14
/// and at 11 on PA13 and PF0. SWDIO has a pull-up, and SWCLK a pull-down.
#[test]
fn swd_mode_picks_the_py32f032s_pins_with_pulls() {
    for (mode, high, low) in
        [(0, "PA13", "PA14"), (1, "PF1", "PF0"), (2, "PF1", "PA14"), (3, "PA13", "PF0")]
    {
        let config = Config::new(crate::py32f032::device()).option("SWD_MODE", mode);
        let mcu = chip(config.skip_start_up(), IDLE);
        for pin in ["PA13", "PA14", "PF0", "PF1", "PA0", "PF4"] {
            let expected = match pin {
                pin if pin == high => Level::High,
                pin if pin == low || pin == "PF4" => Level::Low,
                _ => Level::Floating,
            };
            assert_eq!(level(&mcu, pin), expected, "{pin} with SWD_MODE at {mode}");
        }
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 3.5: PF4 is the boot pin.
/// Sections 4.5.1 and 4.5.3.3: with the read protection at level 2, or with
/// BOOT_LOCK, the chip boots from main flash alone.
#[test]
fn the_py32f032s_boot_pin_counts_unless_it_is_locked() {
    for (option, value, locked) in
        [("RDP", 0xAA, false), ("RDP", 0xBB, false), ("BOOT_LOCK", 1, true), ("RDP", 0xCC, true)]
    {
        let config = Config::new(crate::py32f032::device()).option(option, value);
        let mut mcu = chip(config.skip_start_up(), IDLE);
        let boot0 = bench(&mut mcu, "PF4");
        mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
        let result = mcu.advance_to(us(10)).map_err(|fault| fault.to_string());
        match result {
            Ok(_) => assert!(locked, "{option} {value:#x}"),
            Err(text) => assert!(!locked && text.contains("BOOT0 is high"), "{option}: {text}"),
        }
    }
}

/// PY32F032 Datasheet V0.11 table 3-2: port B ends at PB8 and port F at PF4.
#[test]
fn the_py32f032_has_no_pins_above_pb8_and_pf4() {
    for (offset, pin) in [(0x400, 8), (0x1400, 4)] {
        let mut mcu = chip(Config::new(crate::py32f032::device()).skip_start_up(), IDLE);
        mcu.write(0x4002_1034, Size::Word, 1 << 5 | 1 << 1).unwrap(); // RCC_IOPENR
        let moder = mcu.read(0x5000_0000 + offset, Size::Word).unwrap();
        let output = |pin: u32| moder & !(0b11 << (2 * pin)) | 0b01 << (2 * pin);
        assert_eq!(mcu.write(0x5000_0000 + offset, Size::Word, output(pin)), Ok(()));
        assert!(
            mcu.write(0x5000_0000 + offset, Size::Word, moder ^ 0b01 << (2 * pin + 2)).is_err()
        );
    }
}

/// PY32T090 Reference Manual V0.3 section 7.2.1 and PY32L090 Reference Manual
/// (Chinese) V0.2 section 7.2.1: SWD_MODE at 00 has SWDIO on PA4 and SWCLK on
/// PA5, at 01 on PB6 and PB5, at 10 on PB6 and PA5 and at 11 on PA4 and PB5.
/// SWDIO has a pull-up, and SWCLK a pull-down. PD8 is the boot pin, with a
/// pull-down.
#[test]
fn swd_mode_picks_the_py32l090s_pins_with_pulls() {
    for (mode, high, low) in
        [(0, "PA4", "PA5"), (1, "PB6", "PB5"), (2, "PB6", "PA5"), (3, "PA4", "PB5")]
    {
        let config = Config::new(crate::py32l090::device()).option("SWD_MODE", mode);
        let mcu = chip(config.skip_start_up(), IDLE);
        for pin in ["PA4", "PA5", "PB5", "PB6", "PA0", "PC0", "PD0", "PD8"] {
            let expected = match pin {
                pin if pin == high => Level::High,
                pin if pin == low || pin == "PD8" => Level::Low,
                _ => Level::Floating,
            };
            assert_eq!(level(&mcu, pin), expected, "{pin} with SWD_MODE at {mode}");
        }
    }
}

/// PY32L090 Reference Manual (Chinese) V0.2 sections 7.3.1, 7.3.3 and 7.3.4:
/// the ports after reset with SWD_MODE at 00. Section 7.3.11 is the last
/// register's.
#[test]
fn the_py32l090s_ports_reset_to_the_manuals_values() {
    let mut mcu = chip(Config::new(crate::py32l090::device()).skip_start_up(), IDLE);
    mcu.write(0x4002_1034, Size::Word, 0xF).unwrap(); // RCC_IOPENR
    for (port, [moder, ospeedr, pupdr]) in (0..).zip([
        [0xFFFF_FAFF, 0x0C00_0000, 0x0000_0900],
        [0xFFFF_FFFF, 0, 0],
        [0xFFFF_FFFF, 0, 0],
        [0x0FFC_FFFF, 0, 0x0002_0000],
    ]) {
        let base = 0x5000_0000 + 0x400 * port;
        for (offset, value) in [(0x00, moder), (0x04, 0), (0x08, ospeedr), (0x0C, pupdr)] {
            assert_eq!(mcu.read(base + offset, Size::Word), Ok(value), "{port} {offset:#x}");
        }
    }
}

/// PY32L090 Reference Manual (Chinese) V0.2 section 3.1.4: PD8 is the boot pin,
/// which counts without BOOT_LOCK. With nBOOT1 at 0 a high level boots from the
/// SRAM, and with it at 1 from the system memory.
#[test]
fn the_py32l090s_boot_pin_counts_unless_it_is_locked() {
    for (options, outcome) in [
        (&[("BOOT_LOCK", 1)][..], Ok(0x0800_0000)),
        (&[("NBOOT1", 0)][..], Ok(SRAM)),
        (&[][..], Err("BOOT0 is high")),
    ] {
        let config = Config::new(crate::py32l090::device());
        let config =
            options.iter().fold(config, |config, &(name, value)| config.option(name, value));
        let mut mcu = chip(config, IDLE);
        load_into_sram(&mut mcu);
        let boot0 = bench(&mut mcu, "PD8");
        mcu.nets_mut().drive(boot0, Drive::High, Time::ZERO);
        let result = mcu.advance_to(Time::from_ms(10)).map_err(|fault| fault.to_string());
        match (result, outcome) {
            (Ok(_), Ok(memory)) => assert_eq!(mcu.cpu.pc & 0xFFFF_F000, memory, "{options:?}"),
            (Err(text), Err(what)) => assert!(text.contains(what), "{text}"),
            (result, _) => panic!("{options:?}: {result:?}"),
        }
    }
}

/// PY32L090 Datasheet V1.4 table 3-2: port D ends at PD13.
#[test]
fn the_py32l090_has_no_pin_above_pd13() {
    let mut mcu = chip(Config::new(crate::py32l090::device()).skip_start_up(), IDLE);
    mcu.write(0x4002_1034, Size::Word, 0xF).unwrap(); // RCC_IOPENR
    let moder = mcu.read(0x5000_0C00, Size::Word).unwrap();
    assert_eq!(mcu.write(0x5000_0C00, Size::Word, moder ^ 0b10 << 24), Ok(()));
    assert!(mcu.write(0x5000_0C00, Size::Word, moder ^ 0b01 << 28).is_err());
}
