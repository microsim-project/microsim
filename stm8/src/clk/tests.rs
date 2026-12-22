//! The HSE and switching the master clock, on an STM8S103F3 with an 8 MHz
//! crystal on its pins, unless a test says otherwise. The programs run from
//! 0x8000, where reset goes, and those that mark a moment do it on PD4, a
//! push-pull output.

use microsim_asm::stm8_asm;
use microsim_core::chip::oscillator::{Pins, Why, add_crystal};
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Element, Level, NetId};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_core::{Component, ComponentFault};
use microsim_loader::parse_ihex;

use super::*;
use crate::Description;
use crate::chip::{Config, Standalone};
use crate::halt::tests::{SLACK, driver, fault_by, marked, named, read, run, unmodelled_in};
use crate::shared::Shared;
use crate::{stm8s103, stm8s207};

const ECKR_ADDR: u32 = 0x50C1;
const CMSR_ADDR: u32 = 0x50C3;
const SWR_ADDR: u32 = 0x50C4;
const SWCR_ADDR: u32 = 0x50C5;

/// The crystal of the tests.
const CRYSTAL: Crystal = Crystal::new(Frequency::from_mhz(8));

/// 2048 cycles of [`CRYSTAL`], HSECNT as shipped.
const STABILISATION: Time = Time::from_us(256);

/// A chip of `device` with nothing on its pins, running `hex`, starting at
/// once.
fn bare_chip(device: &'static Description, hex: &str) -> Standalone {
    let config = Config::new(device);
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// The nets of OSCIN and OSCOUT, PA1 and PA2. DS6120 rev 15 table 6.
fn oscillator_pins(mcu: &Standalone) -> [NetId; 2] {
    ["PA1", "PA2"].map(|pin| mcu.pin(pin).unwrap())
}

/// Put `element` on the board as the part `reference`.
fn place(mcu: &mut Standalone, reference: &str, element: Element) {
    let rails = mcu.rails;
    mcu.sim.build_component(reference, None).on(rails).add_element(element);
}

/// A chip of `device` with `crystal` as Y1 on its pins, with load capacitors of
/// 20 pF, running `hex`.
fn chip_on(device: &'static Description, crystal: Crystal, hex: &str) -> Standalone {
    let mut mcu = bare_chip(device, hex);
    let [input, output] = oscillator_pins(&mcu);
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.build_component("Y1", None);
    add_crystal(&mut y1, pins, crystal, Capacitance::from_pf(20));
    mcu
}

/// A chip of `device` with [`CRYSTAL`], running `hex`.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    chip_on(device, CRYSTAL, hex)
}

/// The CLK's fault over the part `reference` of the board, which is `what`.
fn over(reference: &str, what: &'static str) -> ComponentFault {
    let part = Component { reference: reference.into(), value: None };
    ComponentFault::Circuit { peripheral: "CLK".into(), part: part.into(), what }
}

/// Firmware that starts the HSE.
const START: &str = stm8_asm!("mov 0x50C1, #0x01\n jra .");

/// An STM8S103F3 with [`CRYSTAL`], running `hex`.
fn chip(hex: &str) -> Standalone {
    chip_of(stm8s103::device(), hex)
}

/// The time 16 cycles take, from the core's cycle on.
fn sixteen_cycles(mcu: &Standalone) -> Time {
    let cycle = mcu.cycles();
    mcu.time_of_cycle(cycle + 16) - mcu.time_of_cycle(cycle)
}

/// Write the option byte at `addr` and its complement after it, as a
/// programmer does.
fn program_option(mcu: &mut Standalone, addr: u32, value: u8) {
    mcu.write(addr, Size::Byte, value.into()).unwrap();
    mcu.write(addr + 1, Size::Byte, (!value).into()).unwrap();
}

/// OPT5, HSECNT. DS6120 rev 15 table 11.
const OPT5: u32 = 0x4809;

// ---- the HSE ----

/// RM0016 rev 14 section 9.1.1: "by default a delay of 2048 osc cycles is
/// inserted before the clock signal is released", and HSERDY says when it
/// is. DS6120 rev 15 table 33: tSU(HSE), 1 ms typical, is "measured from
/// the moment it is enabled (by software) to a stabilized [...]
/// oscillation", and the model counts the 2048 cycles after it. Section
/// 9.9.2: HSEEN is CLK_ECKR bit 0 and HSERDY bit 1.
#[test]
fn hseen_starts_the_hse_which_is_ready_after_its_start_up_time_and_2048_cycles() {
    let mut mcu = chip(stm8_asm!("nop\n nop\n mov 0x50C1, #0x01\n jra ."));
    let ready = TYPICAL_START_UP + STABILISATION;
    run(&mut mcu, ready);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x01);
    run(&mut mcu, ready + Time::from_us(5));
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
}

/// DS6120 rev 15 table 12: HSECNT, OPT5, gives the HSE's stabilisation
/// time, 2048, 128, 8 or 0.5 HSE cycles, here of a 1 MHz crystal.
#[test]
fn hsecnt_sets_the_stabilisation_time() {
    let crystal = Crystal::new(Frequency::from_mhz(1));
    for (hsecnt, stabilisation) in [
        (0x00, Time::from_us(2048)),
        (0xB4, Time::from_us(128)),
        (0xD2, Time::from_us(8)),
        (0xE1, Time::from_ns(500)),
    ] {
        let hex = stm8_asm!("nop\n nop\n mov 0x50C1, #0x01\n jra .");
        let mut mcu = chip_on(stm8s103::device(), crystal, hex);
        program_option(&mut mcu, OPT5, hsecnt);
        let ready = TYPICAL_START_UP + stabilisation;
        run(&mut mcu, ready);
        assert_eq!(read(&mut mcu, ECKR_ADDR), 0x01, "HSECNT {hsecnt:#04x}");
        run(&mut mcu, ready + Time::from_us(5));
        assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03, "HSECNT {hsecnt:#04x}");
    }
}

/// DS6120 rev 15 table 12 gives HSECNT four values, so the others are
/// undefined.
#[test]
fn a_value_of_hsecnt_that_the_datasheet_does_not_give_is_undefined() {
    let mut mcu = chip(stm8_asm!("jra ."));
    program_option(&mut mcu, OPT5, 0x01);
    let what = "a value of HSECNT that the datasheet reserves";
    assert_eq!(
        fault_by(&mut mcu, Time::from_ms(1)),
        named("FLASH", PeripheralFault::Undefined { what })
    );
}

/// RM0016 rev 14 section 9.9.2: HSEEN is "set and cleared by software",
/// and clearing it switches the oscillator off.
#[test]
fn clearing_hseen_stops_the_hse() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x50C1, #0x01\n ld a, #0xFF\n wait: dec a\n jrne wait\n\
         mov 0x50C1, #0x00\n jra ."
    ));
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x00);
}

/// DS6120 rev 15 table 33: the crystal is of 1 to 16 MHz on the STM8S103,
/// and DS5839 rev 13 table 32 of 1 to 24 MHz on the STM8S207.
#[test]
fn the_hse_with_a_crystal_outside_what_the_datasheet_allows_faults() {
    let (small, large) = (stm8s103::device(), stm8s207::device());
    for (device, hz, max) in [
        (small, 999_999, Some(16)),
        (small, 1_000_000, None),
        (small, 16_000_000, None),
        (small, 16_000_001, Some(16)),
        (large, 999_999, Some(24)),
        (large, 24_000_000, None),
        (large, 24_000_001, Some(24)),
    ] {
        let mut mcu = chip_on(device, Crystal::new(Frequency::from_hz(hz)), START);
        let what = match max {
            None => {
                run(&mut mcu, Time::from_ms(1));
                continue;
            }
            Some(16) => "a crystal outside the 1 to 16 MHz of the chip's datasheet",
            Some(_) => "a crystal outside the 1 to 24 MHz of the chip's datasheet",
        };
        assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), over("Y1", what), "{hz} Hz");
    }
}

/// DS6120 rev 15 table 33 note 4: tSU(HSE) "can vary significantly with the
/// crystal manufacturer", so a crystal that gives its own has that one.
#[test]
fn a_crystal_that_gives_its_start_up_time_takes_that_long() {
    let start_up = Time::from_ms(3);
    let crystal = Crystal { start_up: Some(start_up), ..CRYSTAL };
    let mut mcu = chip_on(stm8s103::device(), crystal, START);
    run(&mut mcu, start_up + STABILISATION - Time::from_us(5));
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x01);
    run(&mut mcu, start_up + STABILISATION + Time::from_us(5));
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
}

/// DS6120 rev 15 figure 18: a capacitor from either end of the resonator to
/// ground. One that is missing stops the run.
#[test]
fn the_hse_runs_from_a_crystal_with_its_load_capacitors() {
    let started = |capacitors: &[(&str, &str)]| {
        let mut mcu = bare_chip(stm8s103::device(), START);
        let (ends, gnd) = (oscillator_pins(&mcu), mcu.rails.gnd);
        place(&mut mcu, "Y1", Element::Crystal { ends, crystal: CRYSTAL });
        for &(reference, pin) in capacitors {
            let ends = [mcu.pin(pin).unwrap(), gnd];
            let capacitance = Capacitance::from_pf(20);
            place(&mut mcu, reference, Element::Capacitor { ends, capacitance });
        }
        mcu.run_to(Time::from_ms(2)).map_err(|fault| fault.to_string())?;
        Ok::<_, String>(read(&mut mcu, ECKR_ADDR))
    };
    assert_eq!(started(&[("C1", "PA1"), ("C2", "PA2")]), Ok(0x03));
    let fault = started(&[("C1", "PA1")]).unwrap_err();
    assert!(fault.contains("the HSE started without a load capacitor on PA2"), "{fault}");
}

/// A part that DS6120 rev 15 figure 18 does not have stops the HSE from
/// starting, by its name.
#[test]
fn the_hse_with_a_part_that_does_not_belong_on_its_pins_faults() {
    let mut mcu = chip(START);
    let ends = oscillator_pins(&mcu);
    place(&mut mcu, "Y2", Element::Crystal { ends, crystal: CRYSTAL });
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), over("Y2", Why::SecondCrystal.what()));

    let mut mcu = chip(START);
    let ends = [mcu.pin("PA1").unwrap(), mcu.rails.vcc];
    let resistance = Resistance::from_ohms(10_000);
    place(&mut mcu, "R1", Element::Resistor { ends, resistance });
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), over("R1", Why::Element.what()));
}

/// The board may have a crystal that the firmware does not use, and then the
/// chip runs from the HSI as without one.
#[test]
fn a_crystal_changes_nothing_while_the_hse_is_off() {
    let mut mcu = chip(stm8_asm!("jra ."));
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
}

/// Without a crystal on the board there is nothing for the HSE to run.
#[test]
fn the_hse_on_a_board_without_a_crystal_faults() {
    let what = "the HSE on a board without a crystal (CLK_ECKR.HSEEN)";
    for hex in [START, stm8_asm!("mov 0x50C4, #0xB4\n jra .")] {
        let mut mcu = bare_chip(stm8s103::device(), hex);
        assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));
    }
}

/// DS6120 rev 15 table 6: OSCIN is PA1 and OSCOUT PA2, the crystal's
/// pins, so a port output there fights it.
#[test]
fn an_output_on_oscin_or_oscout_while_the_hse_runs_faults() {
    let mut mcu = chip(stm8_asm!("mov 0x50C1, #0x01\n mov 0x5002, #0x02\n jra ."));
    let what = "an output or a pull-up on OSCIN or OSCOUT while the HSE runs";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("PA", what));

    let mut mcu = chip(stm8_asm!("mov 0x5002, #0x04\n mov 0x50C1, #0x01\n jra ."));
    let what = "the HSE while a port drives or pulls up OSCIN or OSCOUT";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));

    // PA3 is no pin of the crystal's.
    let mut mcu = chip(stm8_asm!("mov 0x5002, #0x08\n mov 0x50C1, #0x01\n jra ."));
    run(&mut mcu, Time::from_ms(2));
}

/// RM0016 rev 14 table 21: CR1 pulls an input up, which neither it nor the
/// datasheets describe on the pins of a running HSE.
#[test]
fn a_pull_up_on_oscin_or_oscout_while_the_hse_runs_faults() {
    let mut mcu = chip(stm8_asm!("mov 0x50C1, #0x01\n mov 0x5003, #0x02\n jra ."));
    let what = "an output or a pull-up on OSCIN or OSCOUT while the HSE runs";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("PA", what));

    let mut mcu = chip(stm8_asm!("mov 0x5003, #0x04\n mov 0x50C1, #0x01\n jra ."));
    let what = "the HSE while a port drives or pulls up OSCIN or OSCOUT";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));

    // Let go of just before the HSE starts.
    let hex = stm8_asm!("mov 0x5003, #0x06\n mov 0x5003, #0x00\n mov 0x50C1, #0x01\n jra .");
    run(&mut chip(hex), Time::from_ms(2));
}

/// RM0016 rev 14 section 11.9.2: PA_IDR reads the whole port, so firmware
/// that looks at PA3 reads the crystal's pins with it. They have no logic
/// level, and read as 0, as pins that nothing drives do.
#[test]
fn reading_a_port_with_a_crystal_on_two_of_its_pins_gives_the_others() {
    for hex in [
        stm8_asm!("mov 0x5003, #0x08\n loop: ld a, 0x5001\n ld 0x0000, a\n jra loop"),
        stm8_asm!(
            "mov 0x5003, #0x08\n mov 0x50C1, #0x01\n loop: ld a, 0x5001\n ld 0x0000, a\n\
             jra loop"
        ),
    ] {
        let mut mcu = chip(hex);
        run(&mut mcu, Time::from_ms(2));
        assert_eq!(read(&mut mcu, 0x0000), 0x08);
    }
}

/// While the port drives a pin of the crystal's, the level that the pin takes
/// matters, and it is not modelled.
#[test]
fn reading_a_pin_that_the_port_pulls_up_against_a_crystal_faults() {
    let mut mcu = chip(stm8_asm!("mov 0x5003, #0x02\n nop\n ld a, 0x5001\n jra ."));
    let fault = fault_by(&mut mcu, Time::from_ms(1));
    let ComponentFault::Unsolved { net, parts, .. } = fault else { panic!("{fault}") };
    assert_eq!((&net[..], &parts[0].reference[..]), ("PA1", "Y1"));
}

// ---- switching ----

/// Automatic switching to the HSE: SWEN, then the HSE in CLK_SWR, and wait
/// for SWBSY to clear. Marks PD4 then.
const AUTOMATIC: &str = stm8_asm!(
    "mov 0x5011, #0x10\n mov 0x5012, #0x10\n\
     mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n\
     wait: btjt 0x50C5, #0, wait\n bset 0x500F, #4\n jra ."
);

/// RM0016 rev 14 section 9.2.2 and figure 22: with SWEN set, a write to
/// CLK_SWR sets SWBSY and starts the target. "As soon as the target clock
/// source is ready (stabilized), the content of the CLK_SWR register is
/// copied to the Clock master status register (CLK_CMSR)", and "The SWBSY
/// bit is cleared and the new clock source replaces the old one. The SWIF
/// flag in the CLK_SWCR is set".
#[test]
fn automatic_switching_switches_once_the_hse_is_ready() {
    let mut mcu = chip(AUTOMATIC);
    let ready = TYPICAL_START_UP + STABILISATION;
    run(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, SWR_ADDR), 0xB4);
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x03);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x01);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xB4);
    assert_eq!(read(&mut mcu, SWR_ADDR), 0xB4);
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x0A);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(2));
    let switched = marked(&mcu, "PD4").unwrap();
    assert!(switched >= ready && switched <= ready + Time::from_us(10), "{switched}");
}

/// RM0016 rev 14 section 9.2.2 and figure 23: with SWEN clear, SWIF is set
/// once the target is ready, and the old clock goes on until the firmware
/// sets SWEN.
#[test]
fn manual_switching_sets_swif_once_the_hse_is_ready_and_waits_for_swen() {
    let mut mcu = chip(stm8_asm!("mov 0x50C5, #0x00\n mov 0x50C4, #0xB4\n jra ."));
    run(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x01);
    run(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x09);
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, SWR_ADDR), 0xB4);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
}

/// RM0016 rev 14 figure 23: the firmware clears SWIF and sets SWEN "to
/// execute the switch", which updates CLK_CMSR and clears SWBSY, and sets
/// no SWIF.
#[test]
fn setting_swen_after_swif_switches_at_once_without_setting_swif_again() {
    let hex = stm8_asm!(
        "mov 0x5011, #0x10\n mov 0x5012, #0x10\n\
         mov 0x50C5, #0x00\n mov 0x50C4, #0xB4\n wait: btjf 0x50C5, #3, wait\n\
         bres 0x50C5, #3\n bset 0x500F, #4\n bset 0x50C5, #1\n jra ."
    );
    let mut mcu = chip(hex);
    run(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xB4);
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x02);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(2));
}

/// RM0016 rev 14 section 9.8, table 16: SWIF with SWIEN requests the
/// interrupt, IRQ 2 (DS6120 rev 15 table 10). Its handler clears SWIF,
/// counts at 0x0000, and marks PD4.
#[test]
fn swif_with_swien_requests_the_clk_interrupt() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int start\n int clk\n\
         start: mov 0x0000, #0\n mov 0x5011, #0x10\n mov 0x5012, #0x10\n rim\n\
         mov 0x50C5, #0x06\n mov 0x50C4, #0xB4\n jra .\n\
         clk: bres 0x50C5, #3\n bset 0x500F, #4\n inc 0x0000\n iret"
    );
    let mut mcu = chip(hex);
    run(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, 0x0000), 1);
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x06);
    let ready = TYPICAL_START_UP + STABILISATION;
    let handled = marked(&mcu, "PD4").unwrap();
    assert!(handled >= ready && handled <= ready + Time::from_us(10), "{handled}");
}

/// RM0016 rev 14 section 9.2.2: "software can reset the current switch
/// operation by clearing the SWBSY flag. This will restore the CLK_SWR
/// register to its previous content (old master clock)." The HSE, which the
/// switch started, goes on.
#[test]
fn clearing_swbsy_ends_the_switch() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x50C5, #0x00\n mov 0x50C4, #0xB4\n bres 0x50C5, #0\n bset 0x50C5, #1\n jra ."
    ));
    run(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, SWR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x02);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
}

/// RM0016 rev 14 section 9.9.4: CLK_SWR's "contents are write protected
/// while a clock switch is ongoing".
#[test]
fn clk_swr_is_write_protected_during_a_switch() {
    let mut mcu =
        chip(stm8_asm!("mov 0x50C5, #0x00\n mov 0x50C4, #0xB4\n mov 0x50C4, #0xE1\n jra ."));
    run(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, SWR_ADDR), 0xB4);
}

/// RM0016 rev 14 section 9.2.2: a switch back to the HSI, which runs, is
/// done at once, here at HSI/8 as HSIDIV has it.
#[test]
fn switching_back_to_the_hsi() {
    let hex = stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n wait: btjt 0x50C5, #0, wait\n\
         mov 0x50C5, #0x02\n mov 0x50C4, #0xE1\n jra ."
    );
    let mut mcu = chip(hex);
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x0A);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
}

/// RM0016 rev 14 section 9.9.2: HSEEN "cannot be cleared when HSE is
/// selected as clock master", and section 9.9.6: HSIDIV divides the HSI,
/// which is not the master clock.
#[test]
fn hseen_stays_set_and_hsidiv_does_nothing_while_the_hse_is_the_master_clock() {
    let hex = stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n wait: btjt 0x50C5, #0, wait\n\
         mov 0x50C1, #0x00\n mov 0x50C6, #0x00\n jra ."
    );
    let mut mcu = chip(hex);
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(2));
}

/// RM0016 rev 14 section 9.2.1: "after a reset the clock controller
/// configures the master clock source as HSI RC clock output divided by 8",
/// and section 9.9.2: CLK_ECKR resets to 0x00, the HSE off.
#[test]
fn a_reset_brings_back_the_hsi_and_stops_the_hse() {
    let mut mcu = chip(AUTOMATIC);
    run(&mut mcu, Time::from_ms(2));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x00);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
}

/// The done criterion: RM0016 rev 14 section 22.3.4, the UART's bits last
/// UART_DIV cycles of fMASTER, the crystal's once the firmware switches to
/// it. UART_DIV 833, 0x0341, in BRR1 0x34 and BRR2 0x01, is 9600 baud at 8
/// MHz (section 22.7.4), with bits of 104.125 µs. The firmware switches,
/// enables the transmitter, waits for its idle frame and sends 0x55, which
/// alternates every bit.
#[test]
fn a_uart_keeps_the_baud_rate_of_the_crystal_after_a_switch() {
    let hex = stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n wait: btjt 0x50C5, #0, wait\n\
         mov 0x5012, #0x22\n mov 0x5233, #0x01\n mov 0x5232, #0x34\n mov 0x5235, #0x08\n\
         ld a, #0xFF\n idle: dec a\n jrne idle\n mov 0x5231, #0x55\n jra ."
    );
    let mut mcu = chip(hex);
    run(&mut mcu, Time::from_ms(5));
    let pd5 = mcu.pin("PD5").unwrap();
    let history = mcu.nets().history(pd5);
    let start = history.iter().position(|&(_, level)| level == Level::Low).unwrap();
    let edges: Vec<Time> = history[start..].iter().map(|&(time, _)| time).collect();
    let bit = Time::from_ps(104_125_000);
    assert_eq!(edges.len(), 10, "{history:?}");
    for pair in edges.windows(2) {
        assert_eq!(pair[1] - pair[0], bit, "{history:?}");
    }
}

// ---- what is not modelled ----

/// RM0016 rev 14 section 9.9.4 gives CLK_SWR three values.
#[test]
fn a_value_of_clk_swr_that_selects_no_clock_is_undefined() {
    let mut mcu = chip(stm8_asm!("mov 0x50C4, #0x42\n jra ."));
    let what = "a value of CLK_SWR that selects no clock";
    assert_eq!(
        fault_by(&mut mcu, Time::from_ms(1)),
        named("CLK", PeripheralFault::Undefined { what })
    );
}

/// DS5839 rev 13 table 13: "1 wait state is required if fCPU > 16 MHz",
/// which OPT7 sets, and which the FLASH refuses.
#[test]
fn switching_to_a_crystal_above_16_mhz_faults() {
    let crystal = Crystal::new(Frequency::from_mhz(24));
    let mut mcu = chip_on(stm8s207::device(), crystal, AUTOMATIC);
    let what = "a master clock above 16 MHz, which needs the flash wait state of OPT7";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(2)), unmodelled_in("CLK", what));
}

/// RM0016 rev 14 does not say what clearing HSEEN does while a switch to
/// the HSE waits for it.
#[test]
fn clearing_hseen_during_a_switch_to_the_hse_faults() {
    let mut mcu =
        chip(stm8_asm!("mov 0x50C5, #0x00\n mov 0x50C4, #0xB4\n bres 0x50C1, #0\n jra ."));
    let what = "clearing CLK_ECKR.HSEEN during a switch to the HSE";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));
}

/// A switch to the HSI, the master clock, with SWEN clear waits for SWEN,
/// and Halt mode stops the clocks under it, which RM0016 rev 14 does not
/// describe.
#[test]
fn halt_during_a_clock_switch_faults() {
    let mut mcu = chip(stm8_asm!("mov 0x50C5, #0x00\n mov 0x50C4, #0xE1\n halt"));
    let what = "Halt or Active-halt mode during a clock switch";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));
}

/// RM0016 rev 14 section 9.9.4: 0xD2 selects the LSI "only if LSI_EN
/// option bit is set", which it is not as shipped (DS6120 rev 15 table 11).
#[test]
fn switching_to_the_lsi_with_lsi_en_clear_is_undefined() {
    let mut mcu = chip(stm8_asm!("mov 0x50C4, #0xD2\n jra ."));
    let what = "switching the master clock to the LSI with OPT3.LSI_EN clear";
    assert_eq!(
        fault_by(&mut mcu, Time::from_ms(1)),
        named("CLK", PeripheralFault::Undefined { what })
    );
}

/// RM0016 rev 14 section 10.2.2 recommends the HSI before Halt mode, and
/// the datasheets give the wakeup time only with it: DS6120 rev 15 table
/// 29 has tWU(AH) for "HSI (after wakeup)".
#[test]
fn halt_with_the_hse_as_master_clock_and_fhwu_clear_faults() {
    let hex =
        stm8_asm!("mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n wait: btjt 0x50C5, #0, wait\n halt");
    let mut mcu = chip(hex);
    let what = "Halt or Active-halt mode with the HSE or the LSI as master clock and \
                CLK_ICKR.FHWU clear, whose wakeup time the datasheets do not give";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(2)), unmodelled_in("CLK", what));
}

// ---- the LSI ----

/// The LSI's start-up time in the tests, the longest the datasheets allow.
const LSI_START_UP: Time = Time::from_us(7);

/// OPT3, with LSI_EN its bit 3. DS6120 rev 15 tables 11 and 12.
const OPT3: u32 = 0x4805;
const LSI_EN: u8 = 0x08;

/// RM0016 rev 14 section 9.9.1: LSIEN, CLK_ICKR bit 3, switches the LSI on,
/// and LSIRDY, bit 4, is set once it is stable, after tsu(LSI), 7 µs at
/// most (DS6120 rev 15 table 35). Clearing LSIEN switches it off.
#[test]
fn lsien_starts_the_lsi_which_is_ready_after_its_start_up_time() {
    let mut mcu = chip(stm8_asm!("nop\n nop\n bset 0x50C0, #3\n jra ."));
    run(&mut mcu, LSI_START_UP);
    assert_eq!(read(&mut mcu, 0x50C0), 0x0B);
    run(&mut mcu, LSI_START_UP + Time::from_us(5));
    assert_eq!(read(&mut mcu, 0x50C0), 0x1B);

    let mut mcu = chip(stm8_asm!("bset 0x50C0, #3\n bres 0x50C0, #3\n jra ."));
    run(&mut mcu, Time::from_us(20));
    assert_eq!(read(&mut mcu, 0x50C0), 0x03);
}

/// RM0016 rev 14 section 9.9.1: LSIEN "is set by hardware whenever the LSI
/// oscillator is required", such as "When BEEP is enabled", and "cannot be
/// cleared" then. BEEP_CSR 0x2E enables the beeper (section 13.3.1).
#[test]
fn lsien_reads_set_while_the_beeper_needs_the_lsi() {
    let mut mcu = chip(stm8_asm!("mov 0x50F3, #0x2E\n bres 0x50C0, #3\n jra ."));
    run(&mut mcu, Time::from_us(20));
    assert_eq!(read(&mut mcu, 0x50C0), 0x1B);
}

/// Automatic switching to the LSI.
const TO_THE_LSI: &str =
    stm8_asm!("mov 0x50C5, #0x02\n mov 0x50C4, #0xD2\n wait: btjt 0x50C5, #0, wait\n jra .");

/// A chip with LSI_EN set, running `hex`.
fn with_lsi_en(hex: &str) -> Standalone {
    let mut mcu = chip(hex);
    program_option(&mut mcu, OPT3, LSI_EN);
    mcu
}

/// RM0016 rev 14 sections 9.1.3 and 9.9.4: with LSI_EN set, 0xD2 in
/// CLK_SWR switches the master clock to the LSI. The chip's edges are then
/// the LSI's, which the IWDG, the AWU and the beeper count.
#[test]
fn the_lsi_becomes_the_master_clock_with_lsi_en() {
    let mut mcu = with_lsi_en(TO_THE_LSI);
    run(&mut mcu, Time::from_us(100));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xD2);
    assert_eq!(read(&mut mcu, SWCR_ADDR), 0x0A);
    assert_eq!(read(&mut mcu, 0x50C0), 0x1B);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(125));
    let cycle = mcu.cycles();
    let lsi = mcu.chip.domains().clock(mcu.chip.shared::<Shared>().domains.lsi);
    for cycle in cycle..cycle + 3 {
        let time = mcu.time_of_cycle(cycle);
        assert_eq!(lsi.time_of_edge(lsi.edge_at_or_after(time)), time, "cycle {cycle}");
    }
}

/// RM0016 rev 14 section 9.9.1: LSIEN "cannot be cleared when LSI is
/// selected as master clock source".
#[test]
fn lsien_stays_set_while_the_lsi_is_the_master_clock() {
    let hex = stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xD2\n wait: btjt 0x50C5, #0, wait\n\
         bres 0x50C0, #3\n jra ."
    );
    let mut mcu = with_lsi_en(hex);
    run(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, 0x50C0), 0x1B);
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xD2);
}

/// RM0016 rev 14 section 9.2.2: "the old master clock source will not be
/// powered off automatically", and "can be powered off using the bits in"
/// CLK_ICKR. A switch to the LSI set LSIEN (section 9.9.1), so the LSI runs
/// on until the firmware clears it.
#[test]
fn the_lsi_runs_on_after_a_switch_away_from_it_until_lsien_is_cleared() {
    let hex = stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xD2\n wait: btjt 0x50C5, #0, wait\n\
         mov 0x50C4, #0xE1\n back: btjt 0x50C5, #0, back\n jra ."
    );
    let mut mcu = with_lsi_en(hex);
    run(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, 0x50C0), 0x1B);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));

    let hex = stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xD2\n wait: btjt 0x50C5, #0, wait\n\
         mov 0x50C4, #0xE1\n back: btjt 0x50C5, #0, back\n bres 0x50C0, #3\n jra ."
    );
    let mut mcu = with_lsi_en(hex);
    run(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, 0x50C0), 0x03);
}

// ---- the HSI ----

/// RM0016 rev 14 section 9.9.1: HSIEN "cannot be cleared when HSI is
/// selected as clock master", and switches it off once it is not.
#[test]
fn clearing_hsien_switches_the_hsi_off_once_it_is_not_the_master_clock() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n wait: btjt 0x50C5, #0, wait\n\
         mov 0x50C0, #0x00\n jra ."
    ));
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, 0x50C0), 0x00);
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xB4);
}

/// RM0016 rev 14 section 9.9.1: HSIEN "is set by hardware [...] When
/// switching to HSI clock", and HSIRDY once it is stable, after tsu(HSI),
/// 1 µs at most (DS6120 rev 15 table 34). The program stores CLK_ICKR and
/// CLK_SWCR at once after the write of CLK_SWR, at 0x0001 and 0x0002, and
/// CLK_ICKR again once SWIF says the HSI is ready, at 0x0003.
#[test]
fn a_switch_to_the_hsi_starts_it_and_waits_for_tsu_hsi() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n wait: btjt 0x50C5, #0, wait\n\
         mov 0x50C0, #0x00\n mov 0x50C5, #0x00\n mov 0x50C4, #0xE1\n\
         mov 0x0001, 0x50C0\n mov 0x0002, 0x50C5\n\
         ready: btjf 0x50C5, #3, ready\n mov 0x0003, 0x50C0\n jra ."
    ));
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, 0x0001), 0x01, "HSIEN, not ready");
    assert_eq!(read(&mut mcu, 0x0002), 0x01, "SWBSY");
    assert_eq!(read(&mut mcu, 0x0003), 0x03, "HSIEN and HSIRDY");
}

// ---- fCPU ----

/// fCPU's edges fall every `divider` cycles from the cycle a divider holds
/// from, and those before it keep their cycles.
#[test]
fn fcpu_counts_its_edges_across_a_change_of_divider() {
    let mut cpu = CpuClock::new();
    assert_eq!((cpu.edges_before(10), cpu.cycle_of(9)), (10, 9));
    cpu.set_divider(10, 4);
    assert_eq!((cpu.divider_at(9), cpu.divider_at(10)), (1, 4));
    assert_eq!(cpu.cycle_of(9), 9);
    for (edge, cycle) in [(10, 10), (11, 14), (12, 18)] {
        assert_eq!(cpu.cycle_of(edge), cycle);
        assert_eq!(cpu.edges_before(cycle), edge);
        assert_eq!(cpu.edges_before(cycle + 1), edge + 1);
    }
}

/// The time between two toggles of PD2 by a loop, with `hex` setting
/// CLK_CKDIVR before it, and the time of sixteen cycles of the chip's clock
/// then.
fn toggles(hex: &str) -> (Time, Time) {
    let mut mcu = chip(hex);
    run(&mut mcu, Time::from_ms(10));
    let pin = mcu.pin("PD2").unwrap();
    let history = mcu.nets().history(pin);
    let times: Vec<Time> = history.iter().map(|&(time, _)| time).collect();
    let n = times.len();
    assert!(n > 4, "{n} toggles");
    assert_eq!(times[n - 1] - times[n - 2], times[n - 2] - times[n - 3]);
    (times[n - 1] - times[n - 2], sixteen_cycles(&mcu))
}

/// RM0016 rev 14 sections 9.4 and 9.9.6: CPUDIV divides fMASTER for the
/// CPU, by 2 for 1 and 128 for 7. Section 10.1.1: "The other peripherals
/// (clocked by fMASTER) are not affected", so the chip's clock stays
/// 2 MHz, HSI/8.
#[test]
fn cpudiv_divides_the_cpu_clock_and_not_the_peripherals() {
    let (full, fmaster) = toggles(stm8_asm!(
        "mov 0x5011, #0x04\n mov 0x5012, #0x04\n mov 0x50C6, #0x18\n\
         loop: bcpl 0x500F, #2\n jra loop"
    ));
    assert_eq!(fmaster, Time::from_us(8));
    for (hex, divider) in [
        (
            stm8_asm!(
                "mov 0x5011, #0x04\n mov 0x5012, #0x04\n mov 0x50C6, #0x19\n\
                 loop: bcpl 0x500F, #2\n jra loop"
            ),
            2,
        ),
        (
            stm8_asm!(
                "mov 0x5011, #0x04\n mov 0x5012, #0x04\n mov 0x50C6, #0x1F\n\
                 loop: bcpl 0x500F, #2\n jra loop"
            ),
            128,
        ),
    ] {
        let (period, fmaster) = toggles(hex);
        assert_eq!(period, Time::from_ps(full.as_ps() * divider));
        assert_eq!(fmaster, Time::from_us(8));
    }
}

/// RM0016 rev 14 section 9.9.6: CLK_CKDIVR resets to 0x18, CPUDIV 0, so a
/// reset gives the CPU fMASTER again.
#[test]
fn a_reset_puts_fcpu_back_to_fmaster() {
    let hex = stm8_asm!("mov 0x50C6, #0x1F\n jra .");
    let mut mcu = chip(hex);
    run(&mut mcu, Time::from_ms(1));
    let shared = mcu.chip.shared::<Shared>();
    assert_eq!(shared.cpu_clock.divider_at(mcu.cycles()), 128);
    mcu.reset(Reset::External).unwrap();
    let shared = mcu.chip.shared::<Shared>();
    assert_eq!(shared.cpu_clock.divider_at(mcu.cycles()), 1);
}

// ---- Halt mode ----

/// Programs that switch to the HSE or the LSI, set FHWU and halt, with
/// port D's interrupt, IRQ 6, raised by a falling edge on PD3, pulled up.
/// The handler counts at 0x0000 and marks the moment on PD2.
const HALTING_ON_THE_HSE: &str = stm8_asm!(
    "int start\n int start\n int start\n int start\n int start\n int start\n\
     int start\n int start\n int pd\n\
     start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
     mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
     mov 0x50C5, #0x02\n mov 0x50C4, #0xB4\n wait: btjt 0x50C5, #0, wait\n\
     bset 0x50C0, #2\n halt\n loop: jra loop\n\
     pd: bset 0x500F, #2\n inc 0x0000\n iret"
);
const HALTING_ON_THE_LSI: &str = stm8_asm!(
    "int start\n int start\n int start\n int start\n int start\n int start\n\
     int start\n int start\n int pd\n\
     start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
     mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
     mov 0x50C5, #0x02\n mov 0x50C4, #0xD2\n wait: btjt 0x50C5, #0, wait\n\
     bset 0x50C0, #2\n halt\n loop: jra loop\n\
     pd: bset 0x500F, #2\n inc 0x0000\n iret"
);

/// The time of PD3's falling edge in the Halt mode tests, after the switch.
const EDGE: Time = Time::from_ms(2);

/// tWU(H) with the flash powered down, DS6120 rev 15 table 29.
const T_WU_H: Time = Time::from_us(54);

/// Drive PD3 low at [`EDGE`].
fn fall_at_edge(mcu: &mut Standalone) {
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let pd3 = driver(mcu, bench, "PD3");
    mcu.schedule_drive(pd3, Drive::Low, EDGE);
}

/// RM0016 rev 14 section 9.1.2: FHWU "automatically selects the HSI clock
/// as master clock after MCU wakeup from Halt", and section 10.2.2: "the
/// master clock is stopped" in Halt mode, so the HSE starts again as the
/// chip wakes, as HSEEN stays set. DS6120 rev 15 table 29: the chip wakes
/// tWU(H) after the edge.
#[test]
fn with_fhwu_the_chip_wakes_from_halt_on_the_hsi_and_the_hse_starts_again() {
    let mut mcu = chip(HALTING_ON_THE_HSE);
    fall_at_edge(&mut mcu);
    run(&mut mcu, EDGE + Time::from_us(100));
    assert_eq!(read(&mut mcu, 0x0000), 1);
    let woken = marked(&mcu, "PD2").unwrap() - EDGE;
    assert!(woken >= T_WU_H && woken <= T_WU_H + SLACK, "{woken}");
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, SWR_ADDR), 0xE1);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x01);
    run(&mut mcu, EDGE + T_WU_H + TYPICAL_START_UP + STABILISATION + SLACK);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
}

/// As with the HSE: with FHWU the chip wakes on the HSI. The LSI stops in
/// Halt mode, as nothing drives the AWU (RM0016 rev 14 section 10.2.3), and
/// starts again as LSIEN stays set (section 9.2.2).
#[test]
fn with_fhwu_the_chip_wakes_from_halt_on_the_hsi_and_the_lsi_starts_again() {
    let mut mcu = with_lsi_en(HALTING_ON_THE_LSI);
    fall_at_edge(&mut mcu);
    run(&mut mcu, EDGE - Time::from_us(10));
    assert_eq!(mcu.chip.shared::<Shared>().lsi.ready_at(), None);
    run(&mut mcu, EDGE + T_WU_H + SLACK);
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
    assert_eq!(read(&mut mcu, 0x50C0), 0x0F);
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
    run(&mut mcu, EDGE + T_WU_H + SLACK + LSI_START_UP);
    assert_eq!(read(&mut mcu, 0x0000), 1);
    assert_eq!(read(&mut mcu, 0x50C0), 0x1F);
}

mod external;
mod output;
