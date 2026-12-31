//! Tests of the packages of the STM32U535 and STM32U545, against RM0456 rev 7,
//! DS14216 rev 5 and DS14217 rev 5.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Level};

use super::*;
use crate::adc::u5::tests::what;
use crate::rcc::u5::tests::{of, pass};

/// Each package, the pin of the parts in it, and its GPIOs.
const PACKAGES: [(&str, &str, usize); 14] = [
    ("LQFP48", "C_T", 37),
    ("LQFP48_SMPS", "C_TQ", 33),
    ("UFQFPN48", "C_U", 37),
    ("UFQFPN48_SMPS", "C_UQ", 33),
    ("WLCSP56_SMPS", "N_YQ", 39),
    ("LQFP64", "R_T", 51),
    ("LQFP64_SMPS", "R_TQ", 47),
    ("UFBGA64", "R_I", 51),
    ("UFBGA64_SMPS", "R_IQ", 47),
    ("WLCSP72_SMPS", "J_YQ", 50),
    ("LQFP100", "V_T", 82),
    ("LQFP100_SMPS", "V_TQ", 79),
    ("UFBGA100", "V_I", 82),
    ("UFBGA100_SMPS", "V_IQ", 79),
];

const PWR: u32 = 0x4602_0800;
const CR3: u32 = PWR + 0x08;
const SVMCR: u32 = PWR + 0x10;
const SVMSR: u32 = PWR + 0x3C;
const APCR: u32 = PWR + 0x4C;
const PUCRG: u32 = PWR + 0x80;
const REGSEL: u32 = 1 << 1;
const IO2SV: u32 = 1 << 29;
const IO2VMEN: u32 = 1 << 25;
const GPIOG: u32 = 0x4202_1800;
const EXTI: u32 = 0x4602_2000;

/// The part `name`, with the clocks of PWR and of port G on.
fn chip(name: &str) -> Standalone {
    let part = Box::leak(Box::new(part(name).unwrap()));
    let config = Config::new(part).params(Param::Typical).skip_start_up();
    let mut mcu = of(config);
    mcu.volts_set(3.3);
    clock(&mut mcu, 0x4602_0C94, 1 << 2);
    clock(&mut mcu, 0x4602_0C8C, 1 << 6);
    mcu
}

/// Sets `bits` in the RCC's enable register at `address`.
fn clock(mcu: &mut Standalone, address: u32, bits: u32) {
    let enabled = mcu.read(address, Size::Word).unwrap();
    write(mcu, address, enabled | bits);
    pass(mcu, Time::from_us(1));
}

fn write(mcu: &mut Standalone, address: u32, value: u32) {
    mcu.write(address, Size::Word, value).unwrap();
}

/// Table 2 of DS14216 and DS14217: the packages with their GPIOs, and the sizes
/// of flash that the STM32U535 has in each.
#[test]
fn each_part_has_its_package() {
    let [u535, u545] = [crate::u5::stm32u535(), crate::u5::stm32u545()].map(Result::unwrap);
    assert_eq!(u535.packages, u545.packages);
    assert_eq!(u545.packages.len(), PACKAGES.len());
    let mut count = 0;
    for (package, letters, gpios) in PACKAGES {
        let sizes = match &letters[..1] {
            "C" | "R" => &[('B', 128), ('C', 256), ('E', 512)][..],
            "J" => &[('E', 512)],
            _ => &[('C', 256), ('E', 512)],
        };
        let of = |chip: &str, letter: char| {
            format!("{chip}{}", letters.replace('_', &letter.to_string()))
        };
        let u535 = sizes.iter().map(|&(letter, size)| {
            (crate::stm32u535::part(&of("STM32U535", letter)).unwrap(), size)
        });
        for (part, size) in u535.chain([(part(&of("STM32U545", 'E')).unwrap(), 512)]) {
            assert_eq!(part.package, package);
            assert_eq!(part.flash.1, size << 10);
            let is_gpio = |pad: &&String| pad.as_str() != "NRST";
            assert_eq!(part.pins.iter().filter(is_gpio).count(), gpios, "{package}");
            count += 1;
        }
    }
    assert_eq!(count, u535.parts.len() + u545.parts.len());
}

/// DS14216 rev 5 table 27, and its figures 7 to 20: the pins around the
/// supplies, by which the packages with and without the SMPS differ.
#[test]
fn the_pins_are_those_of_the_table() {
    let chip = crate::u5::stm32u545().unwrap();
    for (package, pins) in [
        ("LQFP48", [("22", "VCAP"), ("25", "PB12"), ("46", "PB9")]),
        ("LQFP48_SMPS", [("20", "VLXSMPS"), ("23", "VDD11"), ("46", "VDD11")]),
        ("UFQFPN48", [("9", "VDDA"), ("36", "VDD"), ("48", "VDD")]),
        ("WLCSP56_SMPS", [("A1", "VDD"), ("H14", "VSS"), ("G5", "VSSSMPS")]),
        ("LQFP64", [("30", "VCAP"), ("48", "VDDUSB"), ("62", "PB9")]),
        ("UFBGA64", [("H7", "VCAP"), ("E4", "VDD"), ("A1", "PC14")]),
        ("UFBGA64_SMPS", [("A8", "VDD"), ("H5", "VLXSMPS"), ("G7", "VSS")]),
        ("WLCSP72_SMPS", [("D1", "VDDIO2"), ("A8", "VDDIO2"), ("B9", "PG15")]),
        ("LQFP100", [("20", "VREF-"), ("21", "VREF+"), ("22", "VDDA")]),
        ("LQFP100_SMPS", [("20", "VREF+"), ("21", "VDDA"), ("98", "VDD11")]),
        ("UFBGA100", [("K1", "VREF-"), ("L1", "VREF+"), ("H3", "VDD")]),
        ("UFBGA100_SMPS", [("H1", "VREF+"), ("K4", "VDD"), ("M10", "VDDSMPS")]),
    ] {
        let package = chip.packages.iter().find(|other| other.name == package).unwrap();
        for (pin, name) in pins {
            let supply = package.supplies.iter().find(|(number, _)| number == pin);
            let pads = package.pins.iter().find(|(number, _)| number == pin);
            let found = supply.map(|(_, names)| names[0].clone());
            let found = found.or_else(|| pads.map(|(_, pads)| pads[0].clone()));
            assert_eq!(found.as_deref(), Some(name), "{} {pin}", package.name);
        }
    }
}

/// RM0456 rev 7 section 10.10.3: "REGSEL is reserved and must be kept at reset
/// value in packages without SMPS."
#[test]
fn a_package_without_the_smps_has_the_ldo_only() {
    let mut mcu = chip("STM32U545RET");
    write(&mut mcu, CR3, 0);
    let error = mcu.write(CR3, Size::Word, REGSEL).unwrap_err();
    assert_eq!(what(error), "the SMPS on a package without it (PWR_CR3 REGSEL)");
    write(&mut chip("STM32U545CETQ"), CR3, REGSEL);
}

/// RM0456 rev 7 section 10.4.5: "After reset, the I/Os supplied by VDDIO2 are
/// logically and electrically isolated and therefore are not available. The
/// isolation must be removed before using any I/O from PG[15:2], by setting the
/// IO2SV bit".
#[test]
fn the_pins_on_vddio2_need_io2sv() {
    let isolated = "a read of the pins PG2 to PG15 with VDDIO2 isolated (IO2SV in PWR_SVMCR clear)";
    let mut mcu = chip("STM32U545JEYQ");
    let pins = [2, 15].map(|pin| mcu.pad(&format!("PG{pin}")).unwrap());
    // PG2 and PG15 high, and PG9 an input with a pull-up.
    write(&mut mcu, GPIOG + 0x14, 1 << 15 | 1 << 2);
    assert_eq!(mcu.read(GPIOG + 0x10, Size::Word), Ok(0), "all in analog mode");
    write(&mut mcu, GPIOG, 0x7FF3_FFDF);
    write(&mut mcu, GPIOG + 0x0C, 1 << 18);
    let levels = |mcu: &Standalone| pins.map(|pin| mcu.nets().level(pin));
    assert_eq!(levels(&mcu), [Level::Floating; 2]);
    assert_eq!(what(mcu.read(GPIOG + 0x10, Size::Word).unwrap_err()), isolated);

    write(&mut mcu, SVMCR, IO2SV);
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(levels(&mcu), [Level::High; 2]);
    assert_eq!(mcu.read(GPIOG + 0x10, Size::Word), Ok(1 << 15 | 1 << 9 | 1 << 2));
    write(&mut mcu, SVMCR, 0);
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(levels(&mcu), [Level::Floating; 2]);
}

/// Those of the other ports are on VDD or VSW, whatever IO2SV says.
#[test]
fn a_pin_of_another_port_needs_no_io2sv() {
    let mut mcu = chip("STM32U545JEYQ");
    clock(&mut mcu, 0x4602_0C8C, 1 << 1);
    // PB2 high.
    write(&mut mcu, 0x4202_0414, 1 << 2);
    write(&mut mcu, 0x4202_0400, 0xFFFF_FFDF);
    let pin = mcu.pad("PB2").unwrap();
    assert_eq!(mcu.nets().level(pin), Level::High);
    assert_eq!(mcu.read(0x4202_0410, Size::Word), Ok(1 << 2));
}

/// The same holds for the pulls of PWR. A package without VDDIO2 has none of
/// the pins, and nothing to isolate.
#[test]
fn pwr_pulls_no_pin_whose_supply_is_isolated() {
    let isolated = "a pull of PWR on PG2 to PG15 with VDDIO2 isolated (IO2SV in PWR_SVMCR clear)";
    let mut mcu = chip("STM32U545JEYQ");
    write(&mut mcu, PUCRG, 1 << 2);
    assert_eq!(what(mcu.write(APCR, Size::Word, 1).unwrap_err()), isolated);
    let mut mcu = chip("STM32U545JEYQ");
    write(&mut mcu, SVMCR, IO2SV);
    write(&mut mcu, PUCRG, 1 << 2);
    write(&mut mcu, APCR, 1);
    let pin = mcu.pad("PG2").unwrap();
    assert_eq!(mcu.nets().level(pin), Level::High);
    assert_eq!(what(mcu.write(SVMCR, Size::Word, 0).unwrap_err()), isolated);
    let mut mcu = chip("STM32U545RETQ");
    write(&mut mcu, PUCRG, 1 << 2);
    write(&mut mcu, APCR, 1);
}

/// RM0456 rev 7 section 10.6.3, and table 189: the monitor of VDDIO2 is on EXTI
/// line 20. DS14216 rev 5 table 35: VIO2VM is 0.96 to 1.05 V, which VDD never
/// comes near, and VDDIO2 is on its net.
#[test]
fn vddio2_has_a_monitor() {
    let mut mcu = chip("STM32U545JEYQ");
    assert_eq!(mcu.read(SVMSR, Size::Word).unwrap() & IO2VMEN, 0);
    // EXTI_RTSR1 and EXTI_IMR1.
    write(&mut mcu, EXTI, 1 << 20);
    write(&mut mcu, EXTI + 0x80, 1 << 20);
    write(&mut mcu, SVMCR, IO2VMEN);
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.read(SVMSR, Size::Word).unwrap() & IO2VMEN, IO2VMEN);
    assert_eq!(mcu.read(EXTI + 0x0C, Size::Word), Ok(1 << 20));
}

/// Table 2 of DS14216: port E is on the 100-pin packages, and works there.
#[test]
fn a_pin_that_only_a_large_package_has_works() {
    let mut mcu = chip("STM32U545VEI");
    clock(&mut mcu, 0x4602_0C8C, 1 << 4);
    write(&mut mcu, 0x4202_1000, 0xFFFF_FFFD);
    write(&mut mcu, 0x4202_1014, 1);
    let pin = mcu.pad("PE0").unwrap();
    assert_eq!(mcu.nets().level(pin), Level::High);
    let other = mcu.pad("PE1").unwrap();
    let rails = mcu.rails;
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    let bench = bench.driver_add(other, Electrical::PLACEHOLDER);
    mcu.drive(bench, Drive::High);
    write(&mut mcu, 0x4202_1000, 0xFFFF_FFF1);
    assert_eq!(mcu.read(0x4202_1010, Size::Word), Ok(0b11));
}
