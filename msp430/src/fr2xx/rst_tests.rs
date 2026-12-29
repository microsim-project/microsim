//! RST/NMI of the MSP430FR2433, at its pin. SLAU445I sections 1.2, 1.7 and
//! 1.14.3, SLASE59F section 7.1.4.
//!
//! SFRRPCR is at 0104h, SFRIE1 at 0100h and SFRIFG1 at 0102h, SYSUNIV at
//! 015Ah and SYSRSTIV at 015Eh. The user NMI's vector is 61, at 0FFFAh. The
//! programs stop the watchdog first.

use microsim_asm::msp430_asm;
use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::tests::{MAX_CYCLES, PART, config, load, named, of_u1, r};
use crate::fr2xx::chip::{Config, Standalone};
use crate::msp430fr2433::device;
use crate::reset::BY;

/// Stops the watchdog, keeps SYSRSTIV in r5, counts its runs in r7, which
/// RAM keeps through a BOR as nothing clears it, and drives P1.0 high,
/// writing P1OUT whole, as a PUC leaves it undefined.
const RUNS: &[u8] = msp430_asm!(
    cpu = "msp430x",
    base = "0xc400",
    "mov #0x5a80, &0x01cc
     mov &0x015e, r5
     cmp #0x02, r5
     jne counted
     mov #0, &0x2000
counted:
     inc &0x2000
     mov &0x2000, r7
     mov.b #1, &0x0202
     mov.b #1, &0x0204
     bic #1, &0x0130
     jmp ."
);

/// The chip `config` builds with `elf` loaded, and a driver of RST/NMI on
/// the board, which drives it as `rst`.
fn board(config: Config, elf: &[u8], rst: Drive) -> (Standalone, DriverId) {
    let mut mcu = load(config, elf);
    let net = mcu.pad("RST").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.driver_schedule(driver, rst, Time::ZERO);
    (mcu, driver)
}

/// Run `mcu` until `us` microseconds after power-on.
fn run_to(mcu: &mut Standalone, us: u64) {
    let stop = mcu.advance_to(Time::from_us(us));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// The level of the chip's pin `name`.
fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

/// The finding that the run to `us` microseconds stops with: its kind, net
/// and what noticed it.
fn finding(mcu: &mut Standalone, us: u64) -> (FindingKind, Option<String>, &'static str) {
    let Err(fault) = mcu.advance_to(Time::from_us(us)) else { panic!("no finding") };
    let ComponentFault::Finding { kind, net, by, .. } = of_u1(fault) else {
        panic!("not a finding")
    };
    (kind, net, by)
}

/// The fault that `elf` stops with.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(load(config(), elf).run(MAX_CYCLES).unwrap_err())
}

/// SLASE59F table 4-1: the RGE package bonds RST/NMI to pin 1, which the
/// chip has. SFRRPCR's reset value, 001Ch, selects the reset function with
/// the pull resistor enabled as a pullup, SLAU445I figure 1-20, so the pin
/// is high with nothing on the board.
#[test]
fn rst_left_open_is_pulled_up() {
    let mut mcu = load(config(), RUNS);
    run_to(&mut mcu, 100);
    assert_eq!(level(&mcu, "RST"), Level::High);
    assert_eq!(level(&mcu, "P1.0"), Level::High);
}

/// "In reset mode, the RST/NMI pin is active low, and a pulse applied to
/// this pin that meets the reset timing specifications generates a BOR-type
/// device reset", SLASE59F section 7.1.4. SYSRSTIV then gives 04h, "RSTIFG
/// RST/NMI (BOR)", table 6-9. A BOR sets LOCKLPM5, so P1.0 floats until the
/// program clears it again.
#[test]
fn rst_low_resets_the_chip_with_a_bor() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    run_to(&mut mcu, 50);
    assert_eq!((r(&mcu, 5), r(&mcu, 7)), (0x02, 1));
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(60));
    run_to(&mut mcu, 55);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(level(&mcu, "P1.0"), Level::Floating);
    run_to(&mut mcu, 1_200);
    assert_eq!((r(&mcu, 5), r(&mcu, 7)), (0x04, 2));
    assert_eq!(level(&mcu, "P1.0"), Level::High);
}

/// tWAKE-UP-RESET, "Wake-up time from RST or BOR event to active mode", is
/// typically 1 ms, measured from "the edge of an external wake-up signal",
/// SLASE59F table 5-3 and its note 2: the chip is held while RST/NMI is
/// low, and for 1 ms after it rises.
#[test]
fn the_chip_starts_twake_up_reset_after_rst_rises() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(500));
    run_to(&mut mcu, 1_490);
    assert!(mcu.chip.held_in_reset());
    run_to(&mut mcu, 1_510);
    assert!(!mcu.chip.held_in_reset());
}

/// tRESET, the "Pulse duration required at RST/NMI pin to accept a reset",
/// is at least 2 µs, SLASE59F table 5-3. A shorter pulse may or may not
/// reset the chip.
#[test]
fn a_pulse_on_rst_shorter_than_treset_is_a_finding() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(51));
    let rst = Some("RST".to_owned());
    assert_eq!(finding(&mut mcu, 100), (FindingKind::PulseDuration, rst, BY));
}

/// A pulse of tRESET is no finding.
#[test]
fn a_pulse_on_rst_of_treset_is_no_finding() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(52));
    run_to(&mut mcu, 1_200);
    assert_eq!(r(&mcu, 7), 2);
}

/// An RST/NMI whose level nobody knows is a finding.
#[test]
fn an_rst_whose_level_nobody_knows_is_a_finding() {
    let (mut mcu, bench) = board(config(), RUNS, Drive::High);
    mcu.driver_schedule(bench, Drive::Unknown, Time::from_us(50));
    let rst = Some("RST".to_owned());
    assert_eq!(finding(&mut mcu, 100), (FindingKind::UnknownInput, rst, BY));
}

/// A RST/NMI low from power-on holds the chip on after the power-on reset,
/// SLAU445I figure 1-1, which then is one by the pin: SYSRSTIV gives the
/// brownout's 02h, and then 04h, table 6-9.
#[test]
fn rst_low_through_power_on_holds_the_chip_until_it_rises() {
    let program = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         mov &0x015e, r6
         jmp ."
    );
    let config = Config::new(device()).part(PART).params(Param::Typical);
    let (mut mcu, bench) = board(config, program, Drive::Low);
    mcu.driver_schedule(bench, Drive::High, Time::from_us(2_000));
    run_to(&mut mcu, 2_990);
    assert!(mcu.chip.held_in_reset());
    run_to(&mut mcu, 3_100);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x02, 0x04));
}

/// SYSRSTUP cleared selects the pulldown, SLAU445I table 1-11, which pulls
/// an open RST/NMI low in its reset function, and so resets the chip. The
/// BOR selects the pullup again, as SFRRPCR's bits are `-1`, which pulls the
/// pin up, and the chip starts tWAKE-UP-RESET later.
#[test]
fn sysrstup_cleared_pulls_an_open_rst_down_which_resets_the_chip() {
    let program = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x02, r5
         jne done
         bic #0x04, &0x0104
done:
         jmp ."
    );
    let mut mcu = load(config(), program);
    run_to(&mut mcu, 50);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(level(&mcu, "RST"), Level::High);
    run_to(&mut mcu, 1_200);
    assert_eq!(r(&mcu, 5), 0x04);
    assert_eq!(level(&mcu, "RST"), Level::High);
}

/// The NMI program: SYSNMI with SYSNMIIES as `ies`, NMIIE, and a handler of
/// the user NMI that keeps SYSUNIV in r6 and counts in r8. The pin's NMI
/// does not reset the chip, which counts its runs in r7.
fn nmi_program(falling: bool) -> &'static [u8] {
    match falling {
        true => msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0x3000, sp
             inc r7
             mov #0x1f, &0x0104
             bis #0x10, &0x0100
             jmp .
isr:
             mov &0x015a, r6
             inc r8
             reti
             .section .vectors, \"a\"
             .space 2 * 61
             .word isr
             "
        ),
        false => msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0x3000, sp
             inc r7
             mov #0x1d, &0x0104
             bis #0x10, &0x0100
             jmp .
isr:
             mov &0x015a, r6
             inc r8
             reti
             .section .vectors, \"a\"
             .space 2 * 61
             .word isr
             "
        ),
    }
}

/// "Setting SYSNMI causes the RST/NMI pin to be configured as an external
/// NMI source. The external NMI is edge sensitive and its edge is
/// selectable by SYSNMIIES. Setting the NMIIE enables the interrupt of the
/// external NMI. Upon an external NMI event, the NMIIFG is set", SLAU445I
/// section 1.7. SYSUNIV gives it as 02h, SLASE59F table 6-9, and the read
/// clears it.
#[test]
fn in_nmi_mode_a_falling_edge_with_sysnmiies_set_requests_the_user_nmi() {
    let (mut mcu, bench) = board(config(), nmi_program(true), Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    run_to(&mut mcu, 200);
    assert!(!mcu.chip.held_in_reset());
    assert_eq!((r(&mcu, 6), r(&mcu, 7), r(&mcu, 8)), (0x02, 1, 1));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(200));
    run_to(&mut mcu, 300);
    assert_eq!(r(&mcu, 8), 1);
}

/// With SYSNMIIES clear the NMI is on a rising edge, SLAU445I table 1-11.
#[test]
fn in_nmi_mode_a_rising_edge_with_sysnmiies_clear_requests_the_user_nmi() {
    let (mut mcu, bench) = board(config(), nmi_program(false), Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    run_to(&mut mcu, 100);
    assert_eq!(r(&mcu, 8), 0);
    mcu.driver_schedule(bench, Drive::High, Time::from_us(100));
    run_to(&mut mcu, 200);
    assert_eq!((r(&mcu, 6), r(&mcu, 7), r(&mcu, 8)), (0x02, 1, 1));
}

/// SFRRPCR's bits are `-0` and `-1`, SLAU445I figure 1-20, so a PUC, here
/// by a wrong password written to WDTCTL, selects the reset function again.
#[test]
fn a_puc_selects_the_reset_function_again() {
    let mcu = {
        let mut mcu = load(
            config(),
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 mov &0x015e, r5
                 mov &0x0104, r6
                 cmp #0x02, r5
                 jne done
                 mov #0x1d, &0x0104
                 mov #0, &0x01cc
done:
                 jmp ."
            ),
        );
        let stop = mcu.run(MAX_CYCLES);
        assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
        mcu
    };
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x18, 0x1C));
}

/// "Modifying this bit can trigger an NMI. Modify this bit when SYSNMI = 0
/// to avoid triggering an accidental NMI", SLAU445I table 1-11.
#[test]
fn changing_sysnmiies_with_sysnmi_set_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x1d, &0x0104
         mov #0x1f, &0x0104
         jmp ."
    );
    let what = "SYSNMIIES changed with SYSNMI set, which \"can trigger an NMI\"";
    assert_eq!(fault(elf), named("RESET", PeripheralFault::Undefined { what }));
}

/// SYSNMIIES may change with SYSNMI clear, and in the write that sets it.
#[test]
fn sysnmiies_changes_with_sysnmi_clear() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x1e, &0x0104
         mov #0x1c, &0x0104
         mov #0x1f, &0x0104
         mov &0x0104, r5
         jmp ."
    );
    let mut mcu = load(config(), elf);
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(r(&mcu, 5), 0x1F);
}

/// "The device's internal pull-down resistor on the TEST/SBWTCK pin gets
/// disabled if the SYS control bit SFRRPCR.SYSRSTRE is cleared", erratum
/// PORT28 in SLAZ664S. TEST has no model.
#[test]
fn clearing_sysrstre_faults_naming_erratum_port28() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #0x08, &0x0104
         jmp ."
    );
    let what = "SYSRSTRE cleared, which disables TEST's pulldown too (erratum PORT28), and \
                TEST has no model";
    assert_eq!(fault(elf), named("RESET", PeripheralFault::Unmodelled { what }));
}

/// SYSUNIV gives NMIIFG, 02h, ahead of OFIFG, 04h, SLASE59F table 6-9, each
/// read clearing the flag it gives. OFIFG is set after a reset, SLAU445I
/// figure 1-19.
#[test]
fn sysuniv_gives_nmiifg_ahead_of_ofifg() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         bis #0x10, &0x0102
         bis #0x12, &0x0100
         jmp .
isr:
         mov &0x015a, r6
         mov &0x015a, r7
         bic #0x12, &0x0100
         reti
         .section .vectors, \"a\"
         .space 2 * 61
         .word isr
         "
    );
    let mut mcu = load(config(), elf);
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!((r(&mcu, 6), r(&mcu, 7)), (0x02, 0x04));
}

/// RST/NMI resets the chip in LPM4 too, with MCLK stopped: the BOR comes
/// from the pin, not from a clock, SLAU445I figure 1-1.
#[test]
fn rst_low_resets_the_chip_in_lpm4() {
    let program = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x02, r5
         jne done
         bis #0xf0, sr
done:
         jmp ."
    );
    let (mut mcu, bench) = board(config(), program, Drive::High);
    run_to(&mut mcu, 50);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(50));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(60));
    run_to(&mut mcu, 1_200);
    assert_eq!(r(&mcu, 5), 0x04);
}

/// A pulse of tRESET resets the chip also where it comes and goes between
/// two edges of MCLK, here the VLO divided by 128, about 78 Hz, with edges
/// 12.8 ms apart: SELMS 011b in CSCTL4 at 0188h and DIVM 111b in CSCTL5 at
/// 018Ah, SLAU445I tables 3-8 and 3-9.
#[test]
fn a_pulse_on_rst_between_two_edges_of_mclk_resets_the_chip() {
    let program = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x02, r5
         jne done
         mov #0x0103, &0x0188
         mov #0x1007, &0x018a
done:
         jmp ."
    );
    let (mut mcu, bench) = board(config(), program, Drive::High);
    mcu.driver_schedule(bench, Drive::Low, Time::from_us(5_000));
    mcu.driver_schedule(bench, Drive::High, Time::from_us(5_003));
    run_to(&mut mcu, 40_000);
    assert_eq!(r(&mcu, 5), 0x04);
}
