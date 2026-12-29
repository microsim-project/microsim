//! Tests of the bidirectional break inputs, RM0490 rev 6 sections 17.3.17,
//! 17.4.20 and 20.4.14, on TIM16 and TIM1 of the STM32C031 and TIM16 of the
//! STM32G071.

use microsim_arm::mcu::Standalone;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::tim16_tests::{Bench, bench};
use super::*;

const GPIOA: u32 = 0x5000_0000;
const GPIOB: u32 = 0x5000_0400;
/// The setting of a bidirectional break, with MOE set.
const ON: u32 = MOE | BKE | BKBID;

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Word, value).unwrap();
}

/// TIM16 with its BKIN, PB5, open-drain and pulled up, as section 20.4.14 asks
/// for, and TIMx_BDTR at `bdtr` from cycle 50 on.
fn bidirectional(bdtr: u32) -> Bench {
    let mut b = bench();
    write(&mut b.mcu, GPIOB + 0x04, 1 << 5); // OTYPER
    write(&mut b.mcu, GPIOB + 0x0C, 1 << 10); // PUPDR
    b.at(50).set(reg::BDTR, bdtr).at(60);
    b
}

fn bkin(b: &Bench) -> Level {
    b.mcu.nets().level(b.mcu.pad("PB5").unwrap())
}

/// RM0490 rev 6 section 20.4.14: "Any break request [...] from break inputs
/// forces a low level on the break input to signal the fault event". Without
/// BKBID the pin is an input alone.
#[test]
fn a_break_holds_a_bidirectional_input_low() {
    for (bdtr, expected) in [(ON, Level::Low), (MOE | BKE, Level::High)] {
        let mut b = bidirectional(bdtr);
        assert_eq!(bkin(&b), Level::High);
        b.break_drive(Drive::Low, 100).break_drive(Drive::HighZ, 110).at(120);
        assert_eq!(bkin(&b), expected, "BDTR {bdtr:#x}");
        assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (0, BIF));
    }
}

/// RM0490 rev 6 section 20.4.14: "The break software events (BG) also cause the
/// break I/O to be forced to '0'", but "only if the break is enabled (BKE =
/// 1)". Otherwise "the outputs are put in safe state and the break flag is set,
/// but there is no effect on the break I/O".
#[test]
fn a_software_break_reaches_the_pin_with_bke_alone() {
    for (bdtr, expected) in [(ON, Level::Low), (MOE | BKBID, Level::High)] {
        let mut b = bidirectional(bdtr);
        b.at(100).set(reg::EGR, BG).at(110);
        assert_eq!(bkin(&b), expected, "BDTR {bdtr:#x}");
        assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (0, BIF));
    }
}

/// RM0490 rev 6 section 20.4.14, "Arming and re-arming break circuitry": BKDSRM
/// releases the pin, hardware clears it "when the application break condition
/// disappears", and then "the MOE bit can be set to re-enable the PWM outputs".
#[test]
fn bkdsrm_releases_the_pin_and_clears_once_the_break_is_over() {
    let mut b = bidirectional(ON);
    b.break_drive(Drive::Low, 100).at(110);
    b.set(reg::BDTR, ON).at(115);
    assert_eq!(b.read(reg::BDTR) & MOE, 0, "MOE cannot be set during the break");
    b.set(reg::BDTR, BKE | BKBID | BKDSRM).at(130);
    assert_eq!((bkin(&b), b.read(reg::BDTR) & BKDSRM), (Level::Low, BKDSRM), "still held outside");
    b.break_drive(Drive::HighZ, 140).at(139);
    assert_eq!(b.read(reg::BDTR) & BKDSRM, BKDSRM);
    b.at(140);
    assert_eq!((bkin(&b), b.read(reg::BDTR)), (Level::High, BKE | BKBID));
    b.set(reg::SR, 0).set(reg::BDTR, ON).at(150);
    assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (MOE, 0));
    b.break_drive(Drive::Low, 160).break_drive(Drive::HighZ, 170).at(180);
    assert_eq!(bkin(&b), Level::Low, "armed again");
}

/// RM0490 rev 6 section 20.6.14: a write of BKDSRM "takes a delay of 1 APB
/// clock cycle to become effective". The pin's release then ends the break.
#[test]
fn bkdsrm_acts_after_an_apb_clock_cycle() {
    let mut b = bidirectional(ON);
    b.break_drive(Drive::Low, 100).break_drive(Drive::HighZ, 110).at(120);
    b.set(reg::BDTR, BKE | BKBID | BKDSRM);
    assert_eq!(bkin(b.at(121)), Level::Low);
    assert_eq!(bkin(b.at(122)), Level::High);
}

/// RM0490 rev 6 section 20.4.14: "The BKDSRM bit cannot disarm the break
/// protection as long as the outputs are enabled (MOE bit is set)".
#[test]
fn bkdsrm_does_not_disarm_while_moe_is_set() {
    let mut b = bidirectional(ON);
    b.set(reg::BDTR, ON | BKDSRM).break_drive(Drive::Low, 100).break_drive(Drive::HighZ, 110);
    b.at(120);
    assert_eq!((bkin(&b), b.read(reg::BDTR)), (Level::Low, BKE | BKBID));
}

/// RM0490 rev 6 section 20.4.14: "The bidirectional mode is inhibited if the
/// polarity bits are not correctly set (active high polarity), for safety
/// purposes."
#[test]
fn an_active_high_break_input_stays_an_input() {
    for (bkinp, bkp, expected) in [
        (0, 0, Level::Low),
        (BKINP, BKP, Level::Low),
        (BKINP, 0, Level::Floating),
        (0, BKP, Level::Floating),
    ] {
        let mut b = bidirectional(0);
        b.set(reg::AF1, BKINE | bkinp).set(reg::BDTR, BKE | BKBID | bkp).at(100);
        b.set(reg::EGR, BG);
        let output = b.mcu.nets().find("TIM16_BKIN").unwrap();
        assert_eq!(b.mcu.nets().level(output), expected, "BKINP {bkinp:#x} BKP {bkp:#x}");
    }
}

/// RM0490 rev 6 section 17.3.17: "The bidirectional mode is available for both
/// the break and break2 inputs", with BKBID and BK2BID, BKDSRM and BK2DSRM. A
/// break signals on its own pin alone.
#[test]
fn each_break_of_tim1_signals_on_its_own_pin() {
    for (event, pins, disarm) in
        [(BG, [Level::Low, Level::High], BKDSRM), (B2G, [Level::High, Level::Low], BK2DSRM)]
    {
        let mut b = tim1_tests::bench();
        write(&mut b.mcu, GPIOA + 0x04, 1 << 6); // OTYPER: PA6, BKIN
        write(&mut b.mcu, GPIOA + 0x0C, 1 << 12); // PUPDR
        write(&mut b.mcu, GPIOB + 0x04, 1 << 12); // OTYPER: PB12, BKIN2
        write(&mut b.mcu, GPIOB + 0x0C, 1 << 24); // PUPDR
        let levels = |b: &tim1_tests::Bench| {
            ["PA6", "PB12"].map(|pin| b.mcu.nets().level(b.mcu.pad(pin).unwrap()))
        };
        let on = OSSI | OSSR | BKE | BK2E | BKBID | BK2BID;
        b.at(50).set(reg::BDTR, on).at(100).set(reg::EGR, event).at(110);
        assert_eq!(levels(&b), pins, "EGR {event:#x}");
        b.set(reg::BDTR, on | disarm).at(120);
        assert_eq!((levels(&b), b.read(reg::BDTR)), ([Level::High; 2], on), "EGR {event:#x}");
    }
}

/// TIM16 of the STM32G071 with a bidirectional BKIN on PB5, pulled up, and a
/// pulse on it from cycle 100 on that lasts `length` cycles.
fn g071(length: u64) -> Standalone {
    let config = crate::stm32g071::Config::new(crate::stm32g071::device());
    let mut mcu = g0_tests::chip_as(config);
    write(&mut mcu, 0x4002_1034, 0b10); // RCC_IOPENR: GPIOB
    write(&mut mcu, GPIOB + 0x20, 2 << 20); // AFRL: PB5 AF2
    write(&mut mcu, GPIOB + 0x04, 1 << 5); // OTYPER
    write(&mut mcu, GPIOB + 0x0C, 1 << 10); // PUPDR
    let moder = mcu.read(GPIOB, Size::Word).unwrap();
    write(&mut mcu, GPIOB, moder & !(0b11 << 10) | 0b10 << 10);
    write(&mut mcu, 0x4001_4400 + reg::BDTR, ON);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pin = mcu.pad("PB5").unwrap();
    let driver = mcu.nets_mut().driver_add(pin, bench, Electrical::PLACEHOLDER);
    for (drive, cycle) in [(Drive::Low, 100), (Drive::HighZ, 100 + length)] {
        let time = mcu.time_of_cycle(cycle);
        mcu.driver_schedule(driver, drive, time);
    }
    mcu
}

/// ES0418 rev 6 section 2.8.4: on the STM32G071 "The bidirectional break/break2
/// mode is not functional when the pulse width on break/break2 input is lower
/// than two tim_ker_clk periods", while the break itself is generated.
#[test]
fn a_short_break_does_not_reach_the_pin_of_a_g071() {
    for (length, expected) in [(1, Level::High), (2, Level::Low), (5, Level::Low)] {
        let mut mcu = g071(length);
        let end = mcu.time_of_cycle(120);
        let erratum = matches!(
            mcu.advance_to(end),
            Err(Fault::Component {
                fault: ComponentFault::Finding { kind: FindingKind::Erratum, .. },
                ..
            })
        );
        assert_eq!(erratum, expected == Level::High, "{length} cycles");
        let mut mcu = g071(length);
        mcu.sim.allow(FindingKind::Erratum);
        mcu.advance_to(end).unwrap();
        assert_eq!(mcu.nets().level(mcu.pad("PB5").unwrap()), expected, "{length} cycles");
        let sr = mcu.read(0x4001_4400 + reg::SR, Size::Word).unwrap();
        assert_eq!(sr & BIF, BIF);
    }
}

/// ES0418 rev 6 section 2.8.4: "This limitation is also valid when software
/// break events are generated (the break event is correctly generated
/// internally but not reflected on break inputs)."
#[test]
fn a_software_break_does_not_reach_the_pin_of_a_g071() {
    let mut mcu = g071(5);
    mcu.sim.allow(FindingKind::Erratum);
    let time = mcu.time_of_cycle(50);
    mcu.advance_to(time).unwrap();
    write(&mut mcu, 0x4001_4400 + reg::EGR, BG);
    let time = mcu.time_of_cycle(60);
    mcu.advance_to(time).unwrap();
    assert_eq!(mcu.nets().level(mcu.pad("PB5").unwrap()), Level::High);
    assert_eq!(mcu.read(0x4001_4400 + reg::BDTR, Size::Word).unwrap() & MOE, 0);
}
