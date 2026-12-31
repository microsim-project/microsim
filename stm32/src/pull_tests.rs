//! What the pads pull through, measured at the pins: a resistor against the
//! pull makes a divider with it.

use microsim_core::param::{Limits, Param};
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;
use microsim_desc::Parameter;

use crate::{Config, Description, Standalone, pwr, stm32c031, stm32f303, stm32g071};

/// GPIOA of the STM32C031 and the STM32G071, and its registers.
const GPIOA: u32 = 0x5000_0000;
const PUPDR: u32 = GPIOA + 0x0C;

const PULL_UP: u32 = 1;
const PULL_DOWN: u32 = 2;

/// The resistance in ohms, rounded, that `pin` of `mcu` has to VDD, if `up`, or
/// to VSS.
fn measured(mcu: &mut Standalone, pin: &str, up: bool) -> f64 {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let resistance = Resistance::from_ohms(40_000);
    let ends = [net, if up { rails.gnd } else { rails.vcc }];
    let mut r1 = mcu.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends, resistance });
    let [across_r1, vdd] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
    let across_r1 = if up { across_r1 } else { vdd - across_r1 };
    (40_000.0 * (vdd - across_r1) / across_r1).round()
}

/// What PA0 of the chip that `config` builds pulls through with `pull` in
/// PUPDR.
fn pa0(config: Config, pull: u32) -> f64 {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.write(0x4002_1034, Size::Word, 1).unwrap(); // IOPENR: GPIOA
    let moder = mcu.read(GPIOA, Size::Word).unwrap();
    mcu.write(GPIOA, Size::Word, moder & !0b11).unwrap(); // MODER: an input
    let pupdr = mcu.read(PUPDR, Size::Word).unwrap();
    mcu.write(PUPDR, Size::Word, pupdr | pull).unwrap();
    measured(&mut mcu, "PA0", pull == PULL_UP)
}

/// DS13867 rev 4 table 50 and DS12232 rev 5 table 51: RPU and RPD are from 25
/// kΩ to 55 kΩ, and 40 kΩ typically.
#[test]
fn a_pad_pulls_through_the_resistance_of_the_datasheet() {
    for device in [stm32c031::device(), stm32g071::device()] {
        for pull in [PULL_UP, PULL_DOWN] {
            for (param, ohms) in
                [(Param::Minimum, 25e3), (Param::Typical, 40e3), (Param::Maximum, 55e3)]
            {
                assert_eq!(pa0(Config::new(device).params(param), pull), ohms, "{}", device.name);
            }
        }
    }
}

/// PWR pulls a pad through the same resistances as the port does.
///
/// RM0490 rev 6 sections 5.4.8 and 5.4.9 give the pulls no values of their own,
/// and neither does DS13867 rev 4.
#[test]
fn pwr_pulls_a_pad_through_the_resistance_of_the_pad() {
    const PWR: u32 = 0x4000_7000;
    for (pull, ohms) in [(PULL_UP, 30e3), (PULL_DOWN, 50e3)] {
        let config = Config::new(stm32c031::device()).params(Param::Typical);
        let config = config.param("RPU(PA0)", "30 kohm").unwrap();
        let config = config.param("RPD(PA0)", "50 kohm").unwrap();
        let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
        mcu.write(0x4002_103C, Size::Word, 1 << 28).unwrap(); // APBENR1: PWR
        let register = if pull == PULL_UP { pwr::reg::PUCRA } else { pwr::reg::PDCRA };
        mcu.write(PWR + register, Size::Word, 1).unwrap();
        mcu.write(PWR + pwr::reg::CR3, Size::Word, pwr::APC).unwrap();
        assert_eq!(measured(&mut mcu, "PA0", pull == PULL_UP), ohms);
    }
}

#[test]
fn a_test_sets_the_pull_of_every_pad_or_of_one() {
    let config = || Config::new(stm32c031::device()).param("RPU", "30 kohm").unwrap();
    assert_eq!(pa0(config(), PULL_UP), 30e3);
    assert_eq!(pa0(config().param("RPU(PA0)", "50 kohm").unwrap(), PULL_UP), 50e3);
    assert_eq!(pa0(config().param("RPU(PA1)", "50 kohm").unwrap(), PULL_UP), 30e3);
}

/// DS13867 rev 4 table 53 gives NRST a pull-up of its own, RPU, so it does not
/// follow that of the pads.
#[test]
fn nrst_has_a_pull_up_of_its_own() {
    let config = Config::new(stm32c031::device()).params(Param::Typical);
    let config = config.param("RPU", "30 kohm").unwrap();
    let nrst = |config: Config| {
        let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
        measured(&mut mcu, "PF2", true)
    };
    assert_eq!(nrst(config.clone()), 40e3);
    assert_eq!(nrst(config.param("RPU(NRST)", "55 kohm").unwrap()), 55e3);
}

/// The pulls of each chip: DS13867 rev 4 tables 50 and 53, DS12232 rev 5 tables
/// 51 and 55, DocID026415 rev 5 tables 66 and 69, and DS14216 rev 5 tables 95
/// and 102.
#[test]
fn every_chip_has_the_pulls_of_its_datasheet() {
    let kohm = |kohm: u64| Some(Resistance::from_ohms(1_000 * kohm));
    let limits = Limits { minimum: kohm(25), typical: kohm(40), maximum: kohm(55) };
    let pulls = |device: &Description| {
        ["RPU", "RPD", "RPU(NRST)"].map(|symbol| {
            let parameter = device.parameters.iter().find(|other| other.symbol == symbol);
            parameter.and_then(Parameter::resistance)
        })
    };
    for device in [stm32c031::device(), stm32g071::device(), stm32f303::device()] {
        assert_eq!(pulls(device), [Some(limits); 3], "{}", device.name);
    }
    #[cfg(feature = "stm32u5")]
    {
        let limits = Limits { minimum: kohm(30), typical: kohm(40), maximum: kohm(50) };
        assert_eq!(pulls(crate::stm32u545::device()), [Some(limits); 3]);
    }
}
