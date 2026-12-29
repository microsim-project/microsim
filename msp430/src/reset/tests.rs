//! The RST/NMI pin, driven by a test bench on a net of the board.
//!
//! Most programs stop the watchdog, read IFG1 into r5, clear its reset
//! flags and drive P1.0 high, so that P1.0 says whether the chip runs.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind};
use microsim_loader::{EM_MSP430, elf_parse};

use super::BY;
use crate::chip::tests::{config, of_u1, r};
use crate::chip::{Config, Standalone};
use crate::sfr::ifg1;

/// Stops the watchdog, keeps IFG1 in r5, clears PORIFG and RSTIFG, and
/// drives P1.0 high, writing P1OUT whole, as a POR leaves it unknown.
const RUNS: &[u8] = msp430_asm!(
    "mov #0x5a80, &0x0120
     mov.b &0x0002, r5
     bic.b #0x0c, &0x0002
     mov.b #1, &0x0021
     mov.b #1, &0x0022
     jmp ."
);

/// The chip `config` builds, running `elf`, with RST/NMI on a net of the
/// board that a test bench drives as `rst` from power-on, and that driver.
fn board(config: Config, elf: &[u8], rst: Drive) -> (Standalone, DriverId) {
    let mut bench = None;
    let mut mcu = Standalone::wired(config, |sim, rails, chip| {
        let net = sim.net_add("RST");
        let mut component = sim.component_build("bench", None).on(rails);
        let driver = component.driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, rst);
        bench = Some(driver);
        chip.pad("RST", net)
    })
    .unwrap();
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    (mcu, bench.unwrap())
}

fn p10(mcu: &Standalone) -> Level {
    mcu.nets().level(mcu.pad("P1.0").unwrap())
}

/// IFG1's reset flags in r5, as the program read them.
fn reset_flags(mcu: &Standalone) -> u8 {
    r(mcu, 5) as u8 & (ifg1::WDTIFG | ifg1::PORIFG | ifg1::RSTIFG)
}

/// The finding that the run to `time` stops with: its kind, net and what
/// noticed it.
fn finding(mcu: &mut Standalone, time: Time) -> (FindingKind, Option<String>, &'static str) {
    let Err(fault) = mcu.advance_to(time) else { panic!("no finding") };
    let ComponentFault::Finding { kind, net, by, .. } = of_u1(fault) else {
        panic!("not a finding")
    };
    (kind, net, by)
}

fn run_to(mcu: &mut Standalone, us: u64) {
    assert_eq!(mcu.advance_to(Time::from_us(us)), Ok(Stop::Deadline));
}

/// "If the RST/NMI pin is set to the reset function, the CPU is held in the
/// reset state as long as the RST/NMI pin is held low. After the input
/// changes to a high state, the CPU starts program execution at the word
/// address stored in the reset vector, 0FFFEh, and the RSTIFG flag is set."
/// SLAU144K section 2.2.1.1. A low RST/NMI is a POR, section 2.1, which sets
/// PORIFG: see [`crate::sfr`].
#[test]
fn rst_low_holds_the_chip_in_reset_until_it_rises() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::Low);
    run_to(&mut mcu, 100);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(p10(&mcu), Level::Floating);
    mcu.driver_schedule(bench, Drive::High, Time::from_us(100));
    run_to(&mut mcu, 200);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG | ifg1::RSTIFG);
}

/// A low pulse on RST/NMI resets the running chip, which sets RSTIFG and
/// PORIFG and clears WDTIFG. SLAU144K section 2.2.1.1, SLAS735J table 7:
/// WDTIFG is "Reset on VCC power-on or a reset condition at the RST/NMI pin
/// in reset mode".
#[test]
fn a_low_pulse_on_rst_resets_the_running_chip() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    run_to(&mut mcu, 50);
    assert_eq!((p10(&mcu), reset_flags(&mcu)), (Level::High, ifg1::PORIFG));
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(60));
    run_to(&mut mcu, 55);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(p10(&mcu), Level::Floating);
    run_to(&mut mcu, 150);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG | ifg1::RSTIFG);
}

/// A reset on RST/NMI is a POR, SLAU144K section 2.1, which resets
/// Timer_A's registers, "00h with POR" (table 12-3), as a PUC does not.
#[test]
fn a_reset_on_rst_clears_what_only_a_por_resets() {
    let program = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov &0x0172, r6
         mov #0x1234, &0x0172
         jmp ."
    );
    let (mut mcu, bench) = board(config(), program, Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(60));
    run_to(&mut mcu, 150);
    assert_eq!(r(&mcu, 6), 0);
}

/// SLAS735J, "POR, BOR": t(reset), the "Pulse duration needed at RST/NMI pin
/// to accepted reset internally", is at least 2 µs. A shorter pulse may or
/// may not reset the chip.
#[test]
fn a_pulse_on_rst_shorter_than_t_reset_is_a_finding() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(51));
    let rst = Some("RST".to_owned());
    assert_eq!(finding(&mut mcu, Time::from_us(100)), (FindingKind::PulseDuration, rst, BY));
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(52));
    run_to(&mut mcu, 100);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG | ifg1::RSTIFG);
}

/// RST/NMI has no pull-up of its own: SLAU144K table 2-3 has the board pull
/// it up with 47 kΩ. Left open it floats, and nobody knows whether the chip
/// is in reset.
#[test]
fn an_open_rst_is_a_finding() {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(RUNS, EM_MSP430).unwrap()).unwrap();
    let rst = Some("RST".to_owned());
    assert_eq!(finding(&mut mcu, Time::from_us(10)), (FindingKind::FloatingInput, rst, BY));
}

/// An RST/NMI whose level nobody knows is a finding too.
#[test]
fn an_rst_whose_level_nobody_knows_is_a_finding() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    mcu.driver_schedule(bench, Drive::Unknown, Time::from_us(50));
    let rst = Some("RST".to_owned());
    assert_eq!(finding(&mut mcu, Time::from_us(100)), (FindingKind::UnknownInput, rst, BY));
}

/// The chip with the power-on reset of td(BOR), 2000 µs typically.
/// SLAS735J, "POR, BOR".
fn powering_up() -> Config {
    let config = Config::new(crate::msp430g2553::device()).part("MSP430G2553IN20");
    let config = config.params(microsim_core::param::Param::Typical);
    config.param("fDCO(7,3)", microsim_core::units::Frequency::from_hz(1_000_000)).unwrap()
}

/// An RST/NMI on VCC from power-on leaves the power-on reset alone: the chip
/// starts after td(BOR), with PORIFG set and RSTIFG clear. SLAS735J table 7.
#[test]
fn an_rst_high_from_power_on_leaves_the_power_on_reset_alone() {
    let (mut mcu, _) = board(powering_up(), RUNS, Drive::High);
    run_to(&mut mcu, 1_900);
    assert!(mcu.chip.held_in_reset());
    run_to(&mut mcu, 2_100);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG);
}

/// SLAS735J table 7 has RSTIFG both "Set on a reset condition at RST/NMI
/// pin" and "Reset on VCC power-up", so after an RST/NMI low during the
/// power-on reset, which a low RST/NMI then extends, it holds no defined
/// value, and reading IFG1 is a finding.
#[test]
fn rstifg_after_an_rst_low_during_power_on_is_undefined() {
    for (rises, starts) in [(1_000, 2_100), (3_000, 3_100)] {
        let (mut mcu, bench) = board(powering_up(), RUNS, Drive::Low);
        mcu.driver_schedule(bench, Drive::High, Time::from_us(rises));
        run_to(&mut mcu, starts - 200);
        assert!(mcu.chip.held_in_reset(), "{rises} µs");
        let (kind, _, _) = finding(&mut mcu, Time::from_us(starts));
        assert_eq!(kind, FindingKind::UndefinedRegister, "{rises} µs");
    }
}

// ---- NMI mode ----

/// Selects NMI mode on the falling edge, with the watchdog stopped, and
/// enables the NMI, whose handler keeps IFG1 in r5 and sets r15.
const NMI_FALLING: &[u8] = msp430_asm!(
    "mov #0x0400, sp
     mov #0, r15
     mov #0x5ae0, &0x0120
     bis.b #0x10, &0x0000
     jmp .
 nmi:
     mov.b &0x0002, r5
     mov #1, r15
     reti
     .section .vectors, \"a\"
     .space 2 * 30
     .word nmi
     "
);

/// [`NMI_FALLING`], on the rising edge.
const NMI_RISING: &[u8] = msp430_asm!(
    "mov #0x0400, sp
     mov #0, r15
     mov #0x5aa0, &0x0120
     bis.b #0x10, &0x0000
     jmp .
 nmi:
     mov.b &0x0002, r5
     mov #1, r15
     reti
     .section .vectors, \"a\"
     .space 2 * 30
     .word nmi
     "
);

/// "If the RST/NMI pin is configured by user software to the NMI function, a
/// signal edge selected by the WDTNMIES bit generates an NMI interrupt if
/// the NMIIE bit is set. The RST/NMI flag NMIIFG is also set." SLAU144K
/// section 2.2.1.1. WDTNMIES set selects the falling edge, section 10.3.1,
/// and the pin's low level does not reset the chip.
#[test]
fn in_nmi_mode_a_falling_edge_with_wdtnmies_set_requests_the_nmi() {
    let (mut mcu, bench) = board(config(), NMI_FALLING, Drive::High);
    run_to(&mut mcu, 50);
    assert_eq!(r(&mcu, 15), 0);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    run_to(&mut mcu, 100);
    assert!(!mcu.chip.held_in_reset());
    assert_eq!((r(&mcu, 15), r(&mcu, 5) as u8 & ifg1::NMIIFG), (1, ifg1::NMIIFG));
}

/// With WDTNMIES clear, the NMI is on the rising edge, not the falling one.
/// SLAU144K section 10.3.1: "0b = NMI on rising edge".
#[test]
fn in_nmi_mode_a_rising_edge_with_wdtnmies_clear_requests_the_nmi() {
    let (mut mcu, bench) = board(config(), NMI_RISING, Drive::High);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    run_to(&mut mcu, 100);
    assert_eq!(r(&mcu, 15), 0);
    mcu.driver_schedule(bench, Drive::High, Time::from_us(100));
    run_to(&mut mcu, 150);
    assert_eq!(r(&mcu, 15), 1);
}

/// "If a PUC occurs from a different source while the NMI signal is low,
/// the device will be held in the reset state because a PUC changes the
/// RST/NMI pin to the reset function." SLAU144K section 2.2.1.1. A low
/// RST/NMI in reset mode is a POR, section 2.1: it resets TACCR0, which is
/// "00h with POR" (table 12-3), and sets RSTIFG as the pin rises. Here the
/// watchdog's PUC comes after 64 cycles of SMCLK, WDTISx = 3, with
/// WDTCNTCL, and the program after the POR keeps IFG1 in r5.
#[test]
fn a_puc_while_rst_is_low_in_nmi_mode_holds_the_chip_in_a_por() {
    let program = msp430_asm!(
        "mov.b &0x0002, r5
         bit.b #0x08, r5
         jnz again
         mov #0x1234, &0x0172
         mov #0x5a6b, &0x0120
         mov.b #1, &0x0021
         mov.b #1, &0x0022
         jmp .
     again:
         mov #0x5a80, &0x0120
         mov.b #1, &0x0021
         mov.b #1, &0x0022
         jmp ."
    );
    let (mut mcu, bench) = board(config(), program, Drive::High);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(30));
    run_to(&mut mcu, 50);
    assert_eq!(p10(&mcu), Level::High);
    run_to(&mut mcu, 150);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(p10(&mcu), Level::Floating);
    assert!(matches!(mcu.chip.last_reset(), Some((Reset::External, _))));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(150));
    run_to(&mut mcu, 250);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu) & ifg1::RSTIFG, ifg1::RSTIFG);
    assert_eq!(mcu.read(0x0172, Size::Half).unwrap(), 0, "TACCR0 after a POR");
}

/// Clearing WDTNMI gives RST/NMI the reset function again, so a low pin
/// resets the chip then. SLAU144K section 10.3.1.
#[test]
fn clearing_wdtnmi_while_rst_is_low_resets_the_chip() {
    let program = msp430_asm!(
        "mov #0x5aa0, &0x0120
         mov #100, r4
     wait:
         dec r4
         jnz wait
         mov #0x5a80, &0x0120
         jmp ."
    );
    let (mut mcu, bench) = board(config(), program, Drive::High);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(20));
    run_to(&mut mcu, 100);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, 1_000);
    assert!(mcu.chip.held_in_reset());
}

/// The chip waits for td(BOR) again, and PORIFG is set. RAM holds nothing.
/// SLAS735J, "POR, BOR", and table 7.
#[test]
fn a_chip_whose_supply_returns_starts_as_at_power_on() {
    const RAM: u32 = 0x0200;
    let (mut mcu, _) = board(powering_up(), RUNS, Drive::High);
    mcu.sim.allow(FindingKind::Unpowered);
    run_to(&mut mcu, 2_100);
    mcu.write(RAM, Size::Word, 0x1234).unwrap();
    assert_eq!(p10(&mcu), Level::High);
    mcu.volts_set(0.0);
    run_to(&mut mcu, 5_000);
    assert_eq!(p10(&mcu), Level::Floating);
    mcu.volts_set(3.0);
    run_to(&mut mcu, 6_900);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.mem.peek(RAM), None);
    run_to(&mut mcu, 7_100);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG);
}

// ---- The brownout reset ----

/// The chip of `config` running [`RUNS`] with RST/NMI on VCC, on `volts`
/// from power-on, which may be too low for it to run. Below 1.8 V, the
/// lowest VCC at which SLAS735J gives the pins' thresholds, RST/NMI has no
/// known level.
fn on_volts(config: Config, volts: f64) -> Standalone {
    let mut mcu = Standalone::wired(config, |sim, rails, chip| {
        let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
        sim.source_set(source, volts);
        chip.pad("RST", rails.vcc)
    })
    .unwrap();
    mcu.load(&elf_parse(RUNS, EM_MSP430).unwrap()).unwrap();
    for kind in [FindingKind::SupplyRange, FindingKind::SpeedGrade, FindingKind::UnknownInput] {
        mcu.sim.allow(kind);
    }
    mcu
}

/// Put `mcu` on `volts` and run it until `us`. Whether it is held in reset
/// then.
fn held_at(mcu: &mut Standalone, volts: f64, us: u64) -> bool {
    mcu.volts_set(volts);
    run_to(mcu, us);
    mcu.chip.held_in_reset()
}

/// SLAS735J, "POR, BOR", note 2: "During power up, the CPU begins code
/// execution following a period of td(BOR) after VCC = V(B_IT-) +
/// Vhys(B_IT-)", 1.35 V and 140 mV typically.
#[test]
fn the_chip_starts_td_bor_after_vcc_rises_above_v_bit_plus() {
    let mut mcu = on_volts(powering_up(), 1.48);
    run_to(&mut mcu, 3_000);
    assert!(mcu.chip.held_in_reset());
    assert!(held_at(&mut mcu, 1.5, 4_900));
    run_to(&mut mcu, 5_100);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG);
}

/// The brownout reset holds the chip "until VCC rises above V(B_IT+)", and a
/// skipped start-up lets it go then. SLAU144K section 2.1.1.
#[test]
fn a_chip_that_skips_its_start_up_waits_for_vcc() {
    let mut mcu = on_volts(config(), 1.0);
    run_to(&mut mcu, 100);
    assert!(mcu.chip.held_in_reset());
    assert!(!held_at(&mut mcu, 3.0, 200));
    assert_eq!(p10(&mcu), Level::High);
}

/// VCC below V(B_IT-) resets the running chip, as a POR, which sets PORIFG.
/// It stays in reset until VCC rises above V(B_IT-) + Vhys(B_IT-), and for
/// td(BOR) after. SLAU144K section 2.1.1, SLAS735J "POR, BOR" and table 7.
#[test]
fn vcc_below_v_bit_minus_resets_the_chip_until_it_rises_past_the_hysteresis() {
    let mut mcu = on_volts(powering_up(), 3.0);
    run_to(&mut mcu, 2_100);
    mcu.write(0x0002, Size::Byte, 0).unwrap();
    assert!(!mcu.chip.held_in_reset());
    assert!(held_at(&mut mcu, 1.34, 2_200));
    assert_eq!(p10(&mcu), Level::Floating);
    assert!(held_at(&mut mcu, 1.48, 3_000));
    assert!(held_at(&mut mcu, 3.0, 4_900));
    run_to(&mut mcu, 5_100);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG);
}

/// A VCC that stays above V(B_IT-), 1.35 V typically, resets nothing.
/// SLAS735J, "POR, BOR".
#[test]
fn vcc_above_v_bit_minus_resets_nothing() {
    let mut mcu = on_volts(config(), 3.0);
    run_to(&mut mcu, 100);
    assert!(!held_at(&mut mcu, 1.36, 200));
    assert!(!held_at(&mut mcu, 3.0, 300));
}

/// A drop below V(B_IT-), however short, resets the chip. SLAS735J gives
/// no shortest drop.
#[test]
fn a_short_drop_below_v_bit_minus_resets_the_chip() {
    let mut mcu = on_volts(config(), 3.0);
    run_to(&mut mcu, 100);
    mcu.volts_set(1.0);
    let ended = Time::from_us(100) + Time::from_ns(1);
    assert_eq!(mcu.advance_to(ended), Ok(Stop::Deadline));
    mcu.volts_set(3.0);
    run_to(&mut mcu, 101);
    assert!(mcu.chip.held_in_reset());
    run_to(&mut mcu, 200);
    assert!(!mcu.chip.held_in_reset());
}

/// SLAS735J, "RAM": V(RAMh), 1.6 V at the least, is "the minimum supply
/// voltage VCC when the data in RAM remains unchanged". Below it, the model
/// has the RAM forget what it holds.
#[test]
fn ram_forgets_what_it_holds_below_v_ramh() {
    const RAM: u32 = 0x0200;
    for (volts, kept) in [(1.6, Some(0x34)), (1.59, None)] {
        let mut mcu = on_volts(config(), 3.0);
        run_to(&mut mcu, 100);
        mcu.write(RAM, Size::Word, 0x1234).unwrap();
        assert!(!held_at(&mut mcu, volts, 200), "{volts} V");
        assert!(!held_at(&mut mcu, 3.0, 300), "{volts} V");
        assert_eq!(mcu.mem.peek(RAM), kept, "{volts} V");
        // What firmware writes after the drop, it keeps.
        mcu.write(RAM, Size::Word, 0x5678).unwrap();
        assert!(!held_at(&mut mcu, 3.3, 400), "{volts} V");
        assert_eq!(mcu.mem.peek(RAM), Some(0x78), "{volts} V");
    }
}

/// A drop below V(B_IT-) during td(BOR) starts it again once VCC has risen.
/// SLAS735J, "POR, BOR", note 2.
#[test]
fn a_drop_during_td_bor_starts_it_again() {
    let mut mcu = on_volts(powering_up(), 3.0);
    run_to(&mut mcu, 1_000);
    assert!(held_at(&mut mcu, 1.0, 1_100));
    assert!(held_at(&mut mcu, 3.0, 3_000));
    run_to(&mut mcu, 3_200);
    assert_eq!(p10(&mcu), Level::High);
    assert_eq!(reset_flags(&mcu), ifg1::PORIFG);
}
