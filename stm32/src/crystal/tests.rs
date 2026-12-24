//! Tests of the crystal oscillators' pins, on a whole chip whose registers the
//! test reads and writes, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_core::chip::oscillator::{Pins, add_crystal};
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Element, Level};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::Segment;

use super::*;
use crate::oscillator::Requester;
use crate::testing::{LOAD, in_u1, place_crystal};
use crate::{Config, Description, stm32c031, stm32g071};

const RCC_CR: u32 = 0x4002_1000;
const RCC_IOPENR: u32 = 0x4002_1034;
/// RCC_CSR1 on the C0.
const RCC_CSR1: u32 = 0x4002_105C;
const GPIOC: u32 = 0x5000_0800;
const GPIOC_IDR: u32 = GPIOC + 0x10;
const GPIOC_BSRR: u32 = GPIOC + 0x18;
const EXTI: u32 = 0x4002_1800;

/// LSEON and LSERDY of RCC_CSR1.
const LSEON: u32 = 1;
const LSERDY: u32 = 1 << 1;
/// HSEON and HSERDY of RCC_CR.
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;

/// The LSE's pins, OSCX_IN and OSCX_OUT, on the C031: DS13867 rev 4 table 12.
const OSCX: [&str; 2] = ["PC14", "PC15"];
/// The HSE's pins, OSC_IN and OSC_OUT, on the G071 and the 48-pin C031: DS12232
/// rev 5 and DS13867 rev 4, table 12.
const OSC: [&str; 2] = ["PF0", "PF1"];

/// `device` without a crystal, in an endless loop.
fn looping(device: &'static Description) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device).skip_start_up()).unwrap();
    // The stack's top, the reset vector, and `b .`.
    let words = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    mcu
}

/// The STM32C031, with port C clocked and no crystal.
fn c031() -> Standalone {
    let mut mcu = looping(stm32c031::device());
    mcu.write(RCC_IOPENR, Size::Word, 1 << 2).unwrap();
    mcu
}

/// The STM32G071, with no crystal.
fn g071() -> Standalone {
    looping(stm32g071::device())
}

/// `peripheral` of the C031 refusing something it does not model.
fn refused_by<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    let fault = PeripheralFault::Unmodelled { what };
    Err(in_u1(ComponentFault::Peripheral { peripheral: peripheral.into(), fault }))
}

/// Set or clear bits of a register.
#[track_caller]
fn modify(mcu: &mut Standalone, address: u32, clear: u32, set: u32) {
    try_modify(mcu, address, clear, set).unwrap();
}

fn try_modify(mcu: &mut Standalone, address: u32, clear: u32, set: u32) -> Result<(), Fault> {
    let old = mcu.read(address, Size::Word)?;
    mcu.write(address, Size::Word, old & !clear | set)
}

/// A crystal of `hz` without a start-up time.
fn plain(mcu: &mut Standalone, pads: [&str; 2], hz: u64) {
    let [input, output] = pads.map(|pad| mcu.pad(pad).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let crystal = Crystal::new(Frequency::from_hz(hz));
    add_crystal(&mut mcu.sim.build_component("Y1", None), pins, crystal, LOAD);
}

/// Let `time` pass.
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

/// The two pins of an oscillator, without a chip, with a crystal of `hz`.
fn found(accepts: &Accepts, hz: u64) -> Result<Oscillator, PeripheralFault> {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let nets = Pins { input: sim.add_net("IN"), output: sim.add_net("OUT"), ground: rails.gnd };
    let crystal = Crystal::new(Frequency::from_hz(hz));
    add_crystal(&mut sim.build_component("Y1", None), nets, crystal, LOAD);
    let chip = sim.build_component("U1", None).component();
    let pins = CrystalPins { nets, pads: [('F', 0), ('F', 1)], bonded: vec![], chip };
    let (oscillator, findings) = accepts.find(Some(&pins), sim.nets(), Time::ZERO)?;
    assert_eq!(findings, []);
    Ok(oscillator)
}

/// DS12232 rev 5 and DS13867 rev 4, table 39: fOSC_IN is 4 to 48 MHz, and
/// tSU(HSE) 2 ms, typical.
#[test]
fn the_hse_takes_4_to_48_mhz_and_starts_in_2_ms() {
    for (hz, takes) in
        [(3_999_999, false), (4_000_000, true), (48_000_000, true), (48_000_001, false)]
    {
        match found(&HSE, hz) {
            Ok(mut hse) => {
                assert!(takes, "{hz} Hz");
                hse.request(Requester::Rcc, true, Time::ZERO);
                assert_eq!((hse.hz(), hse.ready_at()), (hz, Some(Time::from_ms(2))));
            }
            Err(PeripheralFault::Circuit { what, .. }) => {
                assert!(!takes, "{hz} Hz");
                assert_eq!(what, "a crystal outside the HSE's 4 to 48 MHz (RCC_CR HSEON)");
            }
            Err(fault) => panic!("{hz} Hz: {fault:?}"),
        }
    }
}

/// RM0490 rev 6 section 6.2.4: "The LSE crystal is a 32.768 kHz crystal or
/// ceramic resonator." DS13867 rev 4 and DS12232 rev 5, table 40: tSU(LSE) is
/// 2 s, typical.
#[test]
fn the_lse_takes_32768_hz_and_starts_in_2_s() {
    for accepts in [C0_LSE, LSE] {
        let mut lse = found(&accepts, 32_768).unwrap();
        lse.request(Requester::Rcc, true, Time::ZERO);
        assert_eq!((lse.hz(), lse.ready_at()), (32_768, Some(Time::from_secs(2))));
        assert!(matches!(found(&accepts, 32_000), Err(PeripheralFault::Circuit { .. })));
    }
}

/// The ready flag "goes low after 6" cycles once the enable bit is cleared:
/// RM0490 rev 6 section 6.4.1 for the HSE and section 6.4.22 for the LSE.
#[test]
fn the_ready_flag_drops_six_cycles_after_the_oscillator_stops() {
    for (accepts, hz) in [(HSE, 8_000_000), (LSE, 32_768)] {
        let mut oscillator = found(&accepts, hz).unwrap();
        oscillator.request(Requester::Rcc, true, Time::ZERO);
        let stop = Time::from_secs(3);
        oscillator.request(Requester::Rcc, false, stop);
        let six = Time::from_ps(6 * (1_000_000_000_000 / hz));
        assert!(oscillator.ready(stop + six - Time::from_ps(1)), "{hz} Hz");
        assert!(!oscillator.ready(stop + six), "{hz} Hz");
    }
}

/// DS12232 rev 5 table 39 note 4: the start-up time "can vary significantly
/// with the crystal manufacturer". So the crystal's own comes before the
/// typical one, which table 39 gives as 2 ms.
#[test]
fn the_hse_starts_in_its_crystals_time_or_the_typical_one() {
    let ready_after = |mcu: &mut Standalone, us: u64| {
        modify(mcu, RCC_CR, 0, HSEON);
        wait(mcu, Time::from_us(us - 1));
        assert_eq!(mcu.read(RCC_CR, Size::Word).unwrap() & HSERDY, 0);
        wait(mcu, Time::from_us(2));
        assert_eq!(mcu.read(RCC_CR, Size::Word).unwrap() & HSERDY, HSERDY);
    };
    let mut mcu = g071();
    place_crystal(&mut mcu, OSC, 8_000_000, Time::from_us(700));
    ready_after(&mut mcu, 700);
    let mut mcu = g071();
    plain(&mut mcu, OSC, 8_000_000);
    ready_after(&mut mcu, 2_000);
}

/// DS12232 rev 5 figure 18, of the HSE, and DS13867 rev 4 figure 17, of the
/// LSE, have CL1 and CL2 at the ends of the crystal. The run stops where one is
/// missing.
#[test]
fn an_oscillator_without_load_capacitors_is_a_finding() {
    let started = |mut mcu: Standalone, pads: [&str; 2], hz, register, on| {
        let ends = pads.map(|pad| mcu.pad(pad).unwrap());
        let crystal = Crystal::new(Frequency::from_hz(hz));
        mcu.sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
        mcu.sim.allow_on(FindingKind::LoadCapacitor, ends[0]);
        let fault = try_modify(&mut mcu, register, 0, on).unwrap_err().to_string();
        assert_eq!(mcu.sim.findings().len(), 2);
        fault
    };
    let fault = started(g071(), OSC, 8_000_000, RCC_CR, HSEON);
    assert!(fault.contains("the HSE started without a load capacitor on PF1"), "{fault}");
    let fault = started(c031(), OSCX, 32_768, RCC_CSR1, LSEON);
    assert!(fault.contains("the LSE started without a load capacitor on PC15"), "{fault}");
}

/// The crystal's load capacitors belong to its circuit, and any other part on
/// its nets is named.
///
/// RM0444 rev 6 figure 11 has the crystal with a load capacitor on each side.
#[test]
fn a_part_that_a_crystal_does_not_have_is_named() {
    let mut mcu = g071();
    plain(&mut mcu, OSC, 8_000_000);
    let [input, output] = OSC.map(|pad| mcu.pad(pad).unwrap());
    let capacitance = Capacitance::from_pf(20);
    for (name, net) in [("C1", input), ("C2", output)] {
        let ends = [net, mcu.rails.gnd];
        let capacitor = Element::Capacitor { ends, capacitance };
        mcu.sim.build_component(name, None).add_element(capacitor);
    }
    modify(&mut mcu, RCC_CR, 0, HSEON);

    let mut mcu = g071();
    plain(&mut mcu, OSC, 8_000_000);
    let (rails, output) = (mcu.rails, mcu.pad(OSC[1]).unwrap());
    let driver =
        mcu.sim.build_component("U2", None).on(rails).add_driver(output, Electrical::PLACEHOLDER);
    mcu.sim.drive(driver, Drive::Low);
    let fault = try_modify(&mut mcu, RCC_CR, 0, HSEON).unwrap_err().to_string();
    assert!(fault.contains("U2 on the board, a driver on a net"), "{fault}");
}

/// The fault of a crystal of the wrong frequency names the crystal and the bit
/// that starts the oscillator. In a C0's package with fewer than 48 pins the
/// HSE and the LSE share their pins, so the crystal there suits one of them.
///
/// RM0490 rev 6 section 8.3.13: "HSE and LSE oscillators have one common input
/// pin OSCX_IN and one common output pin OSCX_OUT, which restricts their use to
/// one at a time".
#[test]
fn the_crystal_on_a_small_c0s_shared_pins_starts_one_oscillator() {
    let part = stm32c031::part("STM32C031K6T").unwrap();
    let part: &'static Description = Box::leak(Box::new(part));
    assert_eq!((&part.hse_pins, &part.lse_pins), (&part.lse_pins, &Some(OSCX.map(Into::into))));
    let mut mcu = looping(part);
    plain(&mut mcu, OSCX, 32_768);
    let fault = try_modify(&mut mcu, RCC_CR, 0, HSEON).unwrap_err().to_string();
    assert!(fault.contains("Y1 on the board") && fault.contains("RCC_CR HSEON"), "{fault}");
    modify(&mut mcu, RCC_CSR1, 0, LSEON);
    assert!(try_modify(&mut mcu, RCC_CR, 0, HSEON).is_err(), "with the LSE on");

    let mut mcu = looping(part);
    plain(&mut mcu, OSCX, 8_000_000);
    let fault = try_modify(&mut mcu, RCC_CSR1, 0, LSEON).unwrap_err().to_string();
    assert!(fault.contains("Y1 on the board") && fault.contains("RCC_CSR1 LSEON"), "{fault}");
    modify(&mut mcu, RCC_CR, 0, HSEON);
}

/// In a 48-pin package, the C0's HSE has pins of its own, PF0 and PF1, so that
/// it runs beside the LSE. It does not find a crystal on PC14 and PC15.
///
/// RM0490 rev 6 section 8.3.13: "For the devices housed in 48-pin packages, the
/// HSE and LSE oscillators have separate input and output pins". Section 4.7.6:
/// HSE_NOT_REMAPPED at 1, as table 18 has it shipped, leaves the HSE there.
#[test]
fn a_48_pin_c0_runs_both_oscillators() {
    for name in ["STM32C031C6T", "STM32C031C6U"] {
        assert_eq!(stm32c031::part(name).unwrap().hse_pins, Some(OSC.map(Into::into)), "{name}");
    }
    let mut mcu = c031();
    plain(&mut mcu, OSCX, 32_768);
    plain(&mut mcu, OSC, 8_000_000);
    modify(&mut mcu, RCC_CSR1, 0, LSEON);
    modify(&mut mcu, RCC_CR, 0, HSEON);

    let mut mcu = c031();
    plain(&mut mcu, OSCX, 8_000_000);
    let what = "the HSE on a board without an HSE crystal (RCC_CR HSEON)";
    assert_eq!(try_modify(&mut mcu, RCC_CR, 0, HSEON), refused_by("RCC", what));
}

/// PC14 and PC15 are GPIO pins on the board's nets while no oscillator runs.
///
/// RM0490 rev 6 section 8.3.13: "When the HSE or LSE oscillator is switched OFF
/// (default state after reset), the related oscillator pins can be used as
/// GPIOs."
#[test]
fn the_pins_are_gpio_pins_while_the_oscillators_are_off() {
    let mut mcu = c031();
    let net = mcu.pad("PC14").unwrap();
    modify(&mut mcu, GPIOC, 0b11 << 28, 0b01 << 28);
    mcu.write(GPIOC_BSRR, Size::Word, 1 << 14).unwrap();
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.nets().level(net), Level::High);
    assert_eq!(mcu.read(GPIOC_IDR, Size::Word).unwrap() >> 14 & 1, 1);
}

/// The LSE has PC14 and PC15 while it runs, and the port has them again once it
/// stops. PC13 is the port's all the time.
///
/// RM0490 rev 6 section 8.3.13: when switched on, "the oscillator takes control
/// of its associated pins and the GPIO configuration of these pins has no
/// effect". The model refuses to change it then.
#[test]
fn a_running_oscillator_has_its_pins_until_it_stops() {
    let mut mcu = c031();
    plain(&mut mcu, OSCX, 32_768);
    modify(&mut mcu, RCC_CSR1, 0, LSEON);
    modify(&mut mcu, GPIOC, 0b11 << 26, 0);
    let what = "a change of a GPIO pin that the LSE has while it runs";
    for pin in [14, 15] {
        let write = try_modify(&mut mcu, GPIOC, 0b11 << (2 * pin), 0);
        assert_eq!(write, refused_by("GPIOC", what), "PC{pin}");
    }
    modify(&mut mcu, RCC_CSR1, LSEON, 0);
    modify(&mut mcu, GPIOC, 0b1111 << 28, 0);
}

/// As the LSE on the C0, the HSE on the G0.
///
/// RM0444 rev 6 section 7.3.14. Section 5.4.13: RCC_IOPENR's bit 5 clocks
/// port F, whose MODER is at 0x5000_1400.
#[test]
fn a_running_hse_has_its_pins_until_it_stops() {
    let mut mcu = g071();
    plain(&mut mcu, OSC, 8_000_000);
    mcu.write(RCC_IOPENR, Size::Word, 1 << 5).unwrap();
    modify(&mut mcu, RCC_CR, 0, HSEON);
    for pin in [0, 1] {
        let fault = try_modify(&mut mcu, 0x5000_1400, 0b11 << (2 * pin), 0).unwrap_err();
        let what = "a change of a GPIO pin that the HSE has while it runs";
        assert!(fault.to_string().contains(what), "PF{pin}: {fault}");
    }
    modify(&mut mcu, RCC_CR, HSEON, 0);
    modify(&mut mcu, 0x5000_1400, 0b1111, 0);
}

/// An EXTI line cannot be on a pin that an oscillator has.
///
/// RM0490 rev 6 section 14.5.11: EXTI_EXTICR4's 0x02 puts line 14 on port C.
#[test]
fn an_exti_line_on_a_pin_of_a_running_oscillator_is_refused() {
    let mut mcu = c031();
    plain(&mut mcu, OSCX, 32_768);
    modify(&mut mcu, RCC_CSR1, 0, LSEON);
    mcu.write(EXTI + 0x6C, Size::Word, 0x02 << 16).unwrap();
    mcu.write(EXTI, Size::Word, 1 << 14).unwrap();
    let write = try_modify(&mut mcu, EXTI + 0x80, 0, 1 << 14);
    let what = "an EXTI line on a pin that the LSE has while it runs";
    assert_eq!(write, refused_by("EXTI", what));
}

/// A port that drives or pulls a pin as the oscillator starts is a fault,
/// though RM0490 rev 6 section 8.3.13 has the oscillator override it.
#[test]
fn an_oscillator_does_not_start_while_the_port_drives_or_pulls_its_pins() {
    let what = "the LSE while a GPIO port drives or pulls one of its pins (RCC_CSR1 LSEON)";
    // Output mode, and input mode with PUPDR's pull-up.
    for (moder, pupdr) in [(0b01 << 30, 0), (0, 0b01 << 30)] {
        let mut mcu = c031();
        plain(&mut mcu, OSCX, 32_768);
        modify(&mut mcu, GPIOC, 0b11 << 30, moder);
        modify(&mut mcu, GPIOC + 0x0C, 0, pupdr);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(try_modify(&mut mcu, RCC_CSR1, 0, LSEON), refused_by("RCC", what));
    }
}

/// The LSE keeps its pins through a system reset, as it runs on, and a power-on
/// reset gives them back.
///
/// RM0490 rev 6 section 6.4.22: "Any internal or external reset has no effect
/// on these bits", LSEON among them.
#[test]
fn the_lse_keeps_its_pins_through_a_system_reset() {
    let mut mcu = c031();
    place_crystal(&mut mcu, OSCX, 32_768, Time::from_us(10));
    modify(&mut mcu, RCC_CSR1, 0, LSEON);
    wait(&mut mcu, Time::from_us(20));
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(mcu.read(RCC_CSR1, Size::Word), Ok(LSEON | LSERDY));
    mcu.write(RCC_IOPENR, Size::Word, 1 << 2).unwrap();
    let what = "a change of a GPIO pin that the LSE has while it runs";
    assert_eq!(try_modify(&mut mcu, GPIOC, 0b11 << 28, 0), refused_by("GPIOC", what));
    mcu.reset(Reset::PowerOn).unwrap();
    mcu.write(RCC_IOPENR, Size::Word, 1 << 2).unwrap();
    modify(&mut mcu, GPIOC, 0b11 << 28, 0);
}

/// A system reset stops the HSE, which gives its pins back.
///
/// RM0444 rev 6 section 5.1.2: a system reset sets the registers to their reset
/// values, RCC_CR's HSEON among them.
#[test]
fn a_system_reset_gives_the_hses_pins_back() {
    let mut mcu = g071();
    plain(&mut mcu, OSC, 8_000_000);
    modify(&mut mcu, RCC_CR, 0, HSEON);
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_IOPENR, Size::Word, 1 << 5).unwrap();
    modify(&mut mcu, 0x5000_1400, 0b1111, 0);
}
