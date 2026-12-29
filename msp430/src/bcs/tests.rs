//! The basic clock module+ of the MSP430G2553, through firmware. SLAU144K
//! chapter 5.
//!
//! The registers are BCSCTL3 at 053h, DCOCTL at 056h, BCSCTL1 at 057h and
//! BCSCTL2 at 058h, SLAU144K table 5-1. The programs stop the watchdog
//! first, unless a test needs it, as it counts SMCLK.

use microsim_asm::msp430_asm;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Element, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::{Capacitance, Frequency, Ratio};
use microsim_core::{Component, ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::{EM_MSP430, elf_parse};

use super::{Calibrated, Tick, dco_wake};
use crate::chip::tests::{
    MAX_CYCLES, config, crystal_place, crystal_watch, finish, of_u1, r, standalone,
};
use crate::chip::{Config, Standalone};
use crate::sfr::{IFG1, Shared, ifg1};

/// The chip built from `config`, with `elf` loaded.
fn built(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = standalone(config).unwrap();
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    mcu
}

/// The chip built from `config` after it ran `elf` to its end.
fn ran(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = built(config, elf);
    finish(&mut mcu);
    mcu
}

/// The chip with a watch crystal on its pins that starts up in `start_up`,
/// and `elf` loaded.
fn on_crystal(start_up: Time, elf: &[u8]) -> Standalone {
    let mut mcu = built(config(), elf);
    crystal_place(&mut mcu, crystal_watch(start_up));
    mcu
}

/// The fault that the program `elf` stops with, on the chip `config`.
fn fault_with(config: Config, elf: &[u8]) -> ComponentFault {
    of_u1(built(config, elf).run(MAX_CYCLES).unwrap_err())
}

/// The basic clock module's fault, `what` it starts with.
fn bcs(fault: ComponentFault) -> PeripheralFault {
    let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
    assert_eq!(peripheral, "BCS");
    fault
}

/// MCLK's frequency, which is the chip's clock's, in Hz.
fn mclk(mcu: &Standalone) -> u64 {
    mcu.chip.clock().hz()
}

fn ofifg(mcu: &Standalone) -> bool {
    mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::OFIFG != 0
}

/// Why the chip `config` cannot be built.
fn refused(config: Config) -> String {
    match standalone(config) {
        Err(BuildError::Config { why, .. }) => why,
        Err(error) => panic!("{error:?}"),
        Ok(_) => panic!("built"),
    }
}

/// "DCOCTL 60h with PUC", "BCSCTL1 87h with POR", "BCSCTL2 00h with PUC"
/// and "BCSCTL3 05h with PUC": without a crystal, LFXT1OF, bit 0, is set.
/// SLAU144K table 5-1 and section 5.3.4.
#[test]
fn the_registers_read_as_after_reset() {
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b &0x0056, r4
             mov.b &0x0057, r5
             mov.b &0x0058, r6
             mov.b &0x0053, r7
             jmp ."
        ),
    );
    assert_eq!([4, 5, 6, 7].map(|n| r(&mcu, n)), [0x60, 0x87, 0x00, 0x05]);
    assert_eq!(mclk(&mcu), 1_000_000);
}

/// "To use the calibrated settings, the information is copied into the
/// DCOCTL and BCSCTL1 registers", as in SLAU144K section 5.2.5.2's example,
/// from CALBC1_xMHZ and CALDCO_xMHZ in segment A, SLAS735J table 11.
fn calibrates(at: Calibrated, bcsctl1: u8, dcoctl: u8, hz: u64, elf: &[u8]) {
    let config = config().calibrated(at, bcsctl1, dcoctl, hz);
    let mcu = ran(config, elf);
    assert_eq!(mclk(&mcu), hz);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (u16::from(bcsctl1), u16::from(dcoctl)));
}

#[test]
fn the_dco_runs_at_1_mhz_from_its_calibration() {
    calibrates(
        Calibrated::Mhz1,
        0x86,
        0xC1,
        1_003_000,
        msp430_asm!(
            "mov #0x5a80, &0x0120
             clr.b &0x0056
             mov.b &0x10ff, &0x0057
             mov.b &0x10fe, &0x0056
             mov.b &0x0057, r5
             mov.b &0x0056, r6
             jmp ."
        ),
    );
}

/// Runs from the 8 MHz calibration, and reads the settings back.
fn mhz8() -> &'static [u8] {
    msp430_asm!(
        "mov #0x5a80, &0x0120
             clr.b &0x0056
             mov.b &0x10fd, &0x0057
             mov.b &0x10fc, &0x0056
             mov.b &0x0057, r5
             mov.b &0x0056, r6
             jmp ."
    )
}

#[test]
fn the_dco_runs_at_8_mhz_from_its_calibration() {
    calibrates(Calibrated::Mhz8, 0x8D, 0x8B, 7_990_000, mhz8());
}

#[test]
fn the_dco_runs_at_12_mhz_from_its_calibration() {
    calibrates(
        Calibrated::Mhz12,
        0x8E,
        0x8F,
        12_040_000,
        msp430_asm!(
            "mov #0x5a80, &0x0120
             clr.b &0x0056
             mov.b &0x10fb, &0x0057
             mov.b &0x10fa, &0x0056
             mov.b &0x0057, r5
             mov.b &0x0056, r6
             jmp ."
        ),
    );
}

#[test]
fn the_dco_runs_at_16_mhz_from_its_calibration() {
    calibrates(
        Calibrated::Mhz16,
        0x8F,
        0x91,
        15_970_000,
        msp430_asm!(
            "mov #0x5a80, &0x0120
             clr.b &0x0056
             mov.b &0x10f9, &0x0057
             mov.b &0x10f8, &0x0056
             mov.b &0x0057, r5
             mov.b &0x0056, r6
             jmp ."
        ),
    );
}

/// SLAS735J, recommended operating conditions: fSYSTEM is at most 6 MHz at
/// 1.8 V, 12 MHz at 2.7 V and 16 MHz at 3.3 V, and by figure 1 linear in
/// between, so 8 MHz needs 2.1 V.
#[test]
fn an_mclk_beyond_the_safe_operating_area_is_a_finding() {
    let run = |volts| {
        let config = config().calibrated(Calibrated::Mhz8, 0x8D, 0x8B, 8_000_000);
        let mut mcu = built(config, mhz8());
        mcu.volts_set(volts);
        mcu.run(1_000).err().map(|fault| fault.to_string())
    };
    assert_eq!(run(2.1), None);
    let fault = run(2.09).unwrap();
    let finding = "U1 (MSP430G2553IN20): the clock (8 MHz, which needs DVCC at 2.1 V) was faster \
                   than the supply allows";
    assert!(fault.starts_with(finding), "{fault}");
}

/// SLAS735J gives tDCO,LPM3/4 as 1.5 µs typical at 1 MHz.
#[test]
fn the_dco_wakes_in_1_5_us_at_1_mhz() {
    assert_eq!(dco_wake(7, 1_000_000), Some(Time::from_ns(1_500)));
}

/// SLAS735J figure 15 plots tDCO,LPM3/4 from 12 µs at 0.1 MHz down to 0.3
/// µs at 6 MHz for RSELx = 0 to 11, and from 0.8 µs at 5 MHz to 0.38 µs at
/// 20 MHz for RSELx = 12 to 15, straight between the points read off it on
/// its log-log axes.
#[test]
fn the_dco_wakes_as_figure_15_plots() {
    assert_eq!(dco_wake(0, 100_000), Some(Time::from_us(12)));
    assert_eq!(dco_wake(11, 6_000_000), Some(Time::from_ns(300)));
    assert_eq!(dco_wake(12, 5_000_000), Some(Time::from_ns(800)));
    assert_eq!(dco_wake(15, 20_000_000), Some(Time::from_ns(380)));
    // Halfway between 1 and 2 MHz on the log axis, √(1.5 × 0.8) µs.
    assert_eq!(dco_wake(9, 1_414_214), Some(Time::from_ps(1_095_445)));
    // The two ranges of RSELx are two curves.
    assert!(dco_wake(11, 5_500_000) < dco_wake(12, 5_500_000));
}

/// Outside the frequencies figure 15 plots, the model has no wake-up time.
#[test]
fn the_dco_has_no_wake_up_time_off_figure_15() {
    assert_eq!(dco_wake(0, 90_000), None);
    assert_eq!(dco_wake(11, 7_000_000), None);
    assert_eq!(dco_wake(12, 4_000_000), None);
    assert_eq!(dco_wake(15, 25_000_000), None);
}

/// When P1.0, which `elf`'s handler of P1.3's interrupt sets, rose: P1.3
/// rises at 100 µs.
fn handled_at(elf: &[u8]) -> Time {
    let mut mcu = built(config(), elf);
    let (rails, net) = (mcu.rails, mcu.pad("P1.3").unwrap());
    let button =
        mcu.sim.component_build("S1", None).on(rails).driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);
    mcu.driver_schedule(button, Drive::High, Time::from_us(100));
    mcu.advance_to(Time::from_us(200)).unwrap();
    let history = mcu.nets().history(mcu.pad("P1.0").unwrap());
    let rose = history.iter().find(|&&(_, level)| level == Level::High);
    rose.expect("the handler ran").0
}

/// Woken from LPM3 for an interrupt, the CPU takes it after tCPU,LPM3/4,
/// "1/fMCLK + tClock,LPM3/4": with the DCO at 1 MHz, a cycle after its 1.5
/// µs, which ends at an edge of MCLK, so 3 µs later than from LPM0, where
/// the DCO runs. SLAS735J "Wake-Up From Lower-Power Modes (LPM3/4)".
#[test]
fn the_cpu_wakes_from_lpm3_once_the_dco_has_started() {
    let lpm0 = handled_at(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         clr.b &0x0021
         bis.b #0x01, &0x0022
         clr.b &0x0024
         clr.b &0x0023
         mov.b #0x08, &0x0025
         bis #0x0018, sr
         jmp .
     isr:
         bis.b #0x01, &0x0021
         clr.b &0x0023
         reti
         .section .vectors, \"a\"
         .space 2 * 18
         .word isr
         "
    ));
    let lpm3 = handled_at(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         clr.b &0x0021
         bis.b #0x01, &0x0022
         clr.b &0x0024
         clr.b &0x0023
         mov.b #0x08, &0x0025
         bis #0x00d8, sr
         jmp .
     isr:
         bis.b #0x01, &0x0021
         clr.b &0x0023
         reti
         .section .vectors, \"a\"
         .space 2 * 18
         .word isr
         "
    ));
    assert_eq!(lpm3 - lpm0, Time::from_us(3));
}

/// The times, in ms, at which MCLK at 8 MHz was found too fast for a supply
/// that falls to 2 V at 1 ms. `elf` sleeps before that, and wakes for a rising
/// edge on P1.3, which comes at 2 ms.
fn too_fast_around_sleep(elf: &[u8]) -> Vec<u64> {
    let config = config().calibrated(Calibrated::Mhz8, 0x8D, 0x8B, 8_000_000);
    let mut mcu = built(config, elf);
    mcu.volts_set(3.3);
    mcu.sim.allow(FindingKind::SpeedGrade);
    let (rails, net) = (mcu.rails, mcu.pad("P1.3").unwrap());
    let button =
        mcu.sim.component_build("S1", None).on(rails).driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);
    mcu.driver_schedule(button, Drive::High, Time::from_ms(2));
    mcu.advance_to(Time::from_ms(1)).unwrap();
    assert!(mcu.cpu.cpu.sleeping());
    mcu.volts_set(2.0);
    mcu.advance_to(Time::from_ms(3)).unwrap();
    assert_eq!(r(&mcu, 15), 1, "woken once");
    mcu.sim.findings().iter().map(|finding| finding.time.as_ps() / 1_000_000_000).collect()
}

/// SLAU144K table 2-2: MCLK and SMCLK are disabled in LPM3, and SMCLK is
/// active in LPM0.
#[test]
fn mclk_is_not_too_fast_in_a_mode_that_stops_it_and_smclk() {
    let lpm3 = too_fast_around_sleep(msp430_asm!(
        "mov #0x0400, sp
         clr r15
         mov #0x5a80, &0x0120
         clr.b &0x0056
         mov.b &0x10fd, &0x0057
         mov.b &0x10fc, &0x0056
         clr.b &0x0024
         clr.b &0x0023
         mov.b #0x08, &0x0025
         bis #0x00d8, sr
         jmp .
     isr:
         clr.b &0x0023
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 18
         .word isr
         "
    ));
    assert_eq!(lpm3, [2], "as it wakes");
    let lpm0 = too_fast_around_sleep(msp430_asm!(
        "mov #0x0400, sp
         clr r15
         mov #0x5a80, &0x0120
         clr.b &0x0056
         mov.b &0x10fd, &0x0057
         mov.b &0x10fc, &0x0056
         clr.b &0x0024
         clr.b &0x0023
         mov.b #0x08, &0x0025
         bis #0x0018, sr
         jmp .
     isr:
         clr.b &0x0023
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 18
         .word isr
         "
    ));
    assert_eq!(lpm0, [1], "as the supply falls");
}

/// "1-MHz tolerance overall" is -6 to +6 %, and "the calibrated settings
/// affect the DCOx, MODx, and RSELx bits, and clear all other bits, except
/// XT2OFF which remains set". SLAS735J "Calibrated DCO Frequencies,
/// Tolerance", SLAU144K section 5.2.5.2.
#[test]
fn a_calibration_outside_the_datasheets_tolerance_is_refused() {
    let why = refused(config().calibrated(Calibrated::Mhz1, 0x86, 0xC1, 1_070_000));
    assert!(why.contains("outside the ±6 %"), "{why}");
    let why = refused(config().calibrated(Calibrated::Mhz1, 0x96, 0xC1, 1_000_000));
    assert!(why.contains("only RSELx and XT2OFF"), "{why}");
}

/// SRSEL = fDCO(RSEL+1,DCO)/fDCO(RSEL,DCO) is typically 1.35, SDCO =
/// fDCO(RSEL,DCO+1)/fDCO(RSEL,DCO) 1.08, and with MODx the average is 32 ×
/// fDCO(RSEL,DCO) × fDCO(RSEL,DCO+1) / (MOD × fDCO(RSEL,DCO) + (32 – MOD) ×
/// fDCO(RSEL,DCO+1)). SLAS735J "DCO Frequency".
#[test]
fn a_dco_setting_without_a_frequency_of_its_own_takes_the_typical_steps() {
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x88, &0x0057
             jmp ."
        ),
    );
    assert_eq!(mclk(&mcu), 1_350_000);
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x80, &0x0056
             jmp ."
        ),
    );
    assert_eq!(mclk(&mcu), 1_080_000);
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x70, &0x0056
             jmp ."
        ),
    );
    assert_eq!(mclk(&mcu), 32 * 1_080_000_000_000 / (16 * 1_000_000 + 16 * 1_080_000));
}

/// "When DCOx = 07h, the MODx bits have no effect". SLAU144K section
/// 5.2.5.2.
#[test]
fn modx_has_no_effect_with_dcox_7() {
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0xe0, &0x0056
             mov.b &0x0056, r5
             mov.b #0xf0, &0x0056
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5), 0xE0);
    assert_eq!(mclk(&mcu), 1_360_489);
}

/// A setting given its own frequency runs at it.
#[test]
fn a_dco_setting_given_a_frequency_runs_at_it() {
    let mcu = ran(
        config().dco_at(13, 0x60, 7_800_000),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x8d, &0x0057
             jmp ."
        ),
    );
    assert_eq!(mclk(&mcu), 7_800_000);
}

/// fDCO(15,3) is 12.0 to 18.5 MHz, SLAS735J "DCO Frequency". From an
/// fDCO(7,3) of 0.80 MHz, the typical steps give 8.83 MHz.
#[test]
fn a_dco_setting_whose_steps_leave_the_datasheets_range_faults() {
    let fault = fault_with(
        config().param("fDCO(7,3)", "800 kHz").unwrap(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             clr.b &0x0056
             mov.b #0x8f, &0x0057
             mov.b #0x60, &0x0056
             jmp ."
        ),
    );
    assert!(matches!(bcs(fault), PeripheralFault::Unmodelled { what }
        if what.contains("Config::dco_at")));
}

/// fDCO(15,7) is 16 to 26 MHz. SLAS735J "DCO Frequency".
#[test]
fn a_dco_frequency_outside_the_datasheets_range_is_refused() {
    let why = refused(config().dco_at(15, 0xE0, 30_000_000));
    assert!(why.contains("outside the 16000000 to 26000000 Hz"), "{why}");
}

/// DIVMx: "Divider for MCLK", 11b = /8. SLAU144K section 5.3.3.
#[test]
fn divm_divides_mclk() {
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x30, &0x0058
             jmp ."
        ),
    );
    assert_eq!(mclk(&mcu), 125_000);
}

/// "The crystal oscillator fault bits LFXT1OF, and XT2OF are set if the
/// corresponding crystal oscillator is turned on and not operating
/// properly. The fault bits remain set as long as the fault condition
/// exists", and the OFIFG flag "is set and latched at POR or when an
/// oscillator fault (LFXT1OF, or XT2OF) is detected". After a PUC, LFXT1
/// runs a crystal, LFXT1Sx = 00. SLAU144K section 5.2.7 and table 5-5.
#[test]
fn a_missing_crystal_sets_the_oscillator_fault_flag() {
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b &0x0002, r4
             bic.b #2, &0x0002
             mov.b &0x0002, r5
             mov.b &0x0053, r6
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 4) & 0x02, 0x02, "OFIFG after POR");
    assert_eq!(r(&mcu, 5) & 0x02, 0x02, "OFIFG again after it was cleared");
    assert_eq!(r(&mcu, 6) & 0x01, 0x01, "LFXT1OF");
}

/// The sequence of SLAU144K section 5.2.7.1: "Clear the OFIFG flag", "Test
/// OFIFG, and repeat steps 2 through 4 until OFIFG remains cleared". The
/// fault bit is "automatically cleared if the enabled oscillators function
/// normally", section 5.2.7: once the crystal has started.
#[test]
fn the_fault_flag_stays_clear_once_the_crystal_has_started() {
    let mut mcu = on_crystal(
        Time::from_ms(5),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             again: bic.b #2, &0x0002
             bit.b #2, &0x0002
             jnz again
             mov.b &0x0053, r6
             jmp ."
        ),
    );
    assert_eq!(mcu.advance_to(Time::from_ms(4)), Ok(Stop::Deadline));
    assert!(ofifg(&mcu), "OFIFG while the crystal starts");
    finish(&mut mcu);
    assert!(!ofifg(&mcu));
    assert_eq!(r(&mcu, 6) & 0x01, 0, "LFXT1OF");
    assert!(mcu.cycles() >= 5_000, "{}", mcu.cycles());
}

/// "When OFIFG is set, MCLK is sourced from the DCO". With SELMx = 11 it is
/// LFXT1CLK otherwise. SLAU144K sections 5.2.7 and 5.3.3.
#[test]
fn mclk_runs_from_the_crystal_only_without_a_fault() {
    let program = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0058
         again: bic.b #2, &0x0002
         bit.b #2, &0x0002
         jnz again
         jmp ."
    );
    let mut mcu = on_crystal(Time::from_ms(1), program);
    assert_eq!(mcu.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    assert_eq!(mclk(&mcu), 1_000_000);
    let stop = mcu.advance_to(Time::from_ms(3));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(mclk(&mcu), 32_768);
}

/// With "LFXT1Sx = 10" the VLO gives the low-frequency clock and "the
/// LFXT1 crystal oscillators are disabled", so there is no crystal to fail.
/// SLAU144K section 5.2.2.
#[test]
fn selecting_the_vlo_clears_the_crystals_fault() {
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0x20, &0x0053
             bic.b #2, &0x0002
             mov.b &0x0002, r5
             mov.b &0x0053, r6
             jmp ."
        ),
    );
    assert_eq!((r(&mcu, 5) & 0x02, r(&mcu, 6)), (0, 0x24));
}

/// "If OFIE is set, the OFIFG requests an NMI interrupt. When the interrupt
/// is granted, the OFIE is reset automatically." The NMI's vector is at
/// 0FFFCh. SLAU144K section 5.2.7, SLAS735J table 5.
#[test]
fn an_oscillator_fault_requests_the_nmi() {
    let mcu = ran(
        config(),
        msp430_asm!(
            "mov #0x0400, sp
             mov #0x5a80, &0x0120
             bis.b #2, &0x0000
             jmp .
         nmi:
             mov.b &0x0000, r5
             mov #1, r15
             reti
             .section .vectors, \"a\"
             .space 2 * 30
             .word nmi
             "
        ),
    );
    assert_eq!((r(&mcu, 15), r(&mcu, 5) & 0x02), (1, 0));
}

/// The WDT+ in interval timer mode with WDTSSEL counts ACLK, here the VLO,
/// whose frequency differs from chip to chip: 64 of its cycles are 5333 µs
/// at the typical 12 kHz and 3200 µs at 20 kHz. SLAU144K sections 5.2.2 and
/// 10.3.1, SLAS735J "Internal Very-Low-Power Low-Frequency Oscillator (VLO)".
#[test]
fn the_watchdog_counts_aclk_from_the_vlo() {
    let program = msp430_asm!(
        "mov #0x5a80, &0x0120
             bis.b #0x20, &0x0053
             mov #0x5a1f, &0x0120
             jmp ."
    );
    let flag = |mcu: &Standalone| mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG != 0;
    for (vlo, before, after) in [("12 kHz", 5_300, 5_400), ("20 kHz", 3_150, 3_250)] {
        let mut mcu = built(config().param("fVLO", vlo).unwrap(), program);
        assert_eq!(mcu.advance_to(Time::from_us(before)), Ok(Stop::Deadline));
        assert!(!flag(&mcu), "{vlo}");
        assert_eq!(mcu.advance_to(Time::from_us(after)), Ok(Stop::Deadline));
        assert!(flag(&mcu), "{vlo}");
    }
}

/// DIVSx: "Divider for SMCLK", 01b = /2: the WDT+'s 64 cycles of SMCLK are
/// 128 of MCLK. SLAU144K section 5.3.3.
#[test]
fn divs_divides_smclk() {
    let mut mcu = built(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x02, &0x0058
             mov #0x5a1b, &0x0120
             jmp ."
        ),
    );
    let flag = |mcu: &Standalone| mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG != 0;
    let at = |mcu: &Standalone, cycle| mcu.time_of_cycle(cycle);
    assert_eq!(mcu.advance_to(at(&mcu, 100)), Ok(Stop::Deadline));
    assert!(!flag(&mcu));
    assert_eq!(mcu.advance_to(at(&mcu, 200)), Ok(Stop::Deadline));
    assert!(flag(&mcu));
}

/// A change of SMCLK is "synchronized … to avoid critical race conditions",
/// SLAU144K section 5.2.8, so the WDT+ counts the cycles before it at the old
/// rate and the rest at the new one. After the interval timer's first few
/// cycles at the full SMCLK, DIVSx = 11b, /8, makes the remaining cycles of 64
/// eight times as long: the flag comes after about 480 cycles, against 64
/// without the change and 512 with all of them divided. SLAU144K section 5.3.3.
#[test]
fn the_watchdog_counts_on_across_a_change_of_smclk() {
    let mut mcu = built(
        config(),
        msp430_asm!(
            "mov #0x5a1b, &0x0120
             mov.b #0x06, &0x0058
             jmp ."
        ),
    );
    let flag = |mcu: &Standalone| mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG != 0;
    let at = |mcu: &Standalone, cycle| mcu.time_of_cycle(cycle);
    assert_eq!(mcu.advance_to(at(&mcu, 460)), Ok(Stop::Deadline));
    assert!(!flag(&mcu));
    assert_eq!(mcu.advance_to(at(&mcu, 500)), Ok(Stop::Deadline));
    assert!(flag(&mcu));
}

/// The chip with the watchdog stopped, which a test drives as a debugger
/// does. Its loop of 3 cycles, NOP and JMP, ends a run at a cycle that is
/// none of every other one.
fn held() -> Standalone {
    built(config(), msp430_asm!("mov #0x5a80, &0x0120\n again: nop\n jmp again"))
}

/// Have the VLO give the low-frequency clock from 250 µs, at the typical
/// 12 kHz of SLAS735J.
fn vlo_on(mcu: &mut Standalone) -> Tick {
    go(mcu, Time::from_us(250));
    let on = written(mcu, 0x0053, Size::Byte, 0x20);
    assert_eq!(on, Time::from_us(250));
    Tick::new(12_000, on)
}

/// [`held`] on the VLO from 250 µs.
fn on_the_vlo() -> (Standalone, Tick) {
    let mut mcu = held();
    let vlo = vlo_on(&mut mcu);
    (mcu, vlo)
}

/// Run `mcu` to `time`.
fn go(mcu: &mut Standalone, time: Time) {
    let stop = mcu.advance_to(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// Write `value` to `addr` as a debugger does, and give the time of the
/// write: that of the chip's next cycle.
fn written(mcu: &mut Standalone, addr: u32, size: Size, value: u32) -> Time {
    let time = mcu.chip.clock().time_of_edge(mcu.cycles());
    mcu.write(addr, size, value).unwrap();
    time
}

/// The time of MCLK's `n`th edge after `time`.
fn mclk_edge(mcu: &Standalone, time: Time, n: u64) -> Time {
    let clock = mcu.chip.clock();
    clock.time_of_edge(clock.edge_at_or_after(time + Time::from_ps(1)) + n - 1)
}

/// Whether WDTIFG is set.
fn wdtifg(mcu: &Standalone) -> bool {
    mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG != 0
}

/// A switch of MCLK's source is synchronised: "The current clock cycle
/// continues until the next rising edge. The clock remains high until the
/// next rising edge of the new clock. The new clock source is selected and
/// continues with a full high period." SLAU144K section 5.2.8 and figure 5-9.
/// Switched to the VLO, SELMx = 11b, at 300 µs, the DCO's cycle ends at
/// 301 µs, and the next at the VLO's edge after the one at 333.3 µs that
/// MCLK stays high through: at 416.7 µs. SLAU144K section 5.3.3.
#[test]
fn a_switch_of_mclk_to_the_vlo_waits_for_an_edge_of_each_clock() {
    let (mut mcu, vlo) = on_the_vlo();
    mcu.write(0x0002, Size::Byte, 0x00).unwrap();
    go(&mut mcu, Time::from_us(300));
    let at = written(&mut mcu, 0x0058, Size::Byte, 0xc0);
    assert_eq!(at, Time::from_us(300));
    go(&mut mcu, Time::from_us(600));
    assert_eq!(mclk_edge(&mcu, at, 1), Time::from_us(301));
    let hold = vlo.nth_after(Time::from_us(301), 1);
    assert_eq!(hold, vlo.nth_after(vlo.phase, 1));
    assert_eq!(mclk_edge(&mcu, at, 2), vlo.nth_after(hold, 1));
    assert_eq!(mclk_edge(&mcu, at, 3), vlo.nth_after(hold, 2));
    assert_eq!(mclk(&mcu), 12_000);
}

/// Back to the DCO at an edge of the VLO, the VLO's cycle ends at its next
/// edge, and MCLK stays high through the DCO's next edge: the cycle after
/// ends a period of the DCO after that. SLAU144K section 5.2.8. No document
/// gives the DCO's phase: the model has its edges from the time of the
/// switch.
#[test]
fn a_switch_of_mclk_back_to_the_dco_waits_for_an_edge_of_each_clock() {
    let (mut mcu, vlo) = on_the_vlo();
    mcu.write(0x0002, Size::Byte, 0x00).unwrap();
    mcu.write(0x0058, Size::Byte, 0xc0).unwrap();
    go(&mut mcu, Time::from_us(450));
    let at = written(&mut mcu, 0x0058, Size::Byte, 0x00);
    assert_eq!(vlo.at_or_after(at), at, "the write is at a VLO edge");
    go(&mut mcu, Time::from_us(700));
    let last = vlo.nth_after(at, 1);
    assert_eq!(mclk_edge(&mcu, at, 1), last);
    let dco = Tick::new(1_000_000, at);
    assert_eq!(mclk_edge(&mcu, at, 2), dco.nth_after(last, 2));
    assert_eq!(mclk_edge(&mcu, at, 3), dco.nth_after(last, 3));
    assert_eq!(mclk(&mcu), 1_000_000);
}

/// The WDT+'s interval timer, started to count 64 cycles of SMCLK, WDTISx =
/// 11b, has counted 63 when SMCLK switches to the VLO, SELS = 1. The DCO's
/// cycle continues to its next edge, which is the 64th, and sets WDTIFG
/// then, not at the VLO's next edge, 333.3 µs. SLAU144K sections 5.2.8,
/// 5.3.3 and 10.3.1.
#[test]
fn the_old_clocks_last_edge_counts_after_a_switch_of_smclk() {
    let mut mcu = held();
    go(&mut mcu, Time::from_us(200));
    let start = written(&mut mcu, 0x0120, Size::Half, 0x5a1b);
    vlo_on(&mut mcu);
    go(&mut mcu, start + Time::from_ns(62_500));
    assert_eq!(written(&mut mcu, 0x0058, Size::Byte, 0x08), start + Time::from_us(63));
    go(&mut mcu, start + Time::from_us(63));
    assert!(!wdtifg(&mcu));
    go(&mut mcu, start + Time::from_us(64));
    assert!(wdtifg(&mcu));
}

/// Switched with fewer counted, the DCO's next edge counts, the VLO's edge at
/// 333.3 µs that SMCLK stays high through does not, and those after it do.
/// SLAU144K section 5.2.8.
#[test]
fn the_edge_that_a_switch_of_smclk_waits_for_does_not_count() {
    let mut mcu = held();
    go(&mut mcu, Time::from_us(200));
    let start = written(&mut mcu, 0x0120, Size::Half, 0x5a1b);
    let vlo = vlo_on(&mut mcu);
    go(&mut mcu, start + Time::from_ns(60_500));
    let at = written(&mut mcu, 0x0058, Size::Byte, 0x08);
    let counted = (at - start).as_ps() / 1_000_000;
    assert!(counted < 63, "{counted}");
    let hold = vlo.nth_after(at + Time::from_us(1), 1);
    assert_eq!(hold, vlo.nth_after(vlo.phase, 1));
    let last = vlo.nth_after(hold, 64 - (counted + 1));
    go(&mut mcu, last - Time::from_us(3));
    assert!(!wdtifg(&mcu));
    go(&mut mcu, last + Time::from_us(1));
    assert!(wdtifg(&mcu));
}

/// The WDT+ hears of a change of ACLK too: here DIVAx = 01b, /2, SLAU144K
/// section 5.3.2, just after the interval timer starts to count ACLK from the
/// VLO at 12 kHz, so that its 64 cycles take 10.67 ms rather than 5.33 ms.
#[test]
fn the_watchdog_counts_on_across_a_change_of_aclk() {
    let mut mcu = built(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0x20, &0x0053
             mov #0x5a1f, &0x0120
             bis.b #0x10, &0x0057
             jmp ."
        ),
    );
    let flag = |mcu: &Standalone| mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG != 0;
    assert_eq!(mcu.advance_to(Time::from_us(10_500)), Ok(Stop::Deadline));
    assert!(!flag(&mcu));
    assert_eq!(mcu.advance_to(Time::from_us(10_800)), Ok(Stop::Deadline));
    assert!(flag(&mcu));
}

/// "BCSCTL1 87h with POR": XT2OFF, XTS and DIVAx are rw-(0) and rw-(1),
/// which a PUC leaves alone, and RSELx is rw-1. A write without the
/// watchdog's password causes a PUC. SLAU144K sections 5.3.2 and 10.2.
#[test]
fn a_puc_keeps_the_aclk_divider() {
    let mut mcu = built(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b &0x0057, r5
             cmp.b #0xb7, r5
             jeq done
             mov.b #0xb0, &0x0057
             mov #0, &0x0120
         done:
             jmp ."
        ),
    );
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0xB7);
}

/// "XTS = 1 is not supported in MSP430x20xx and MSP430G2xx devices", and
/// LFXT1Sx = 01 is "Reserved". SLAU144K tables 5-3 and 5-5.
#[test]
fn xts_and_the_reserved_lfxt1_setting_are_undefined() {
    let undefined =
        |elf| matches!(bcs(fault_with(config(), elf)), PeripheralFault::Undefined { .. });
    assert!(undefined(msp430_asm!("mov #0x5a80, &0x0120\n mov.b #0xc7, &0x0057\n jmp .")));
    assert!(undefined(msp430_asm!("mov #0x5a80, &0x0120\n mov.b #0x14, &0x0053\n jmp .")));
}

/// An external clock on XIN takes the port's pin, and the DCO's external
/// resistor is not one the MSP430G2553 has.
#[test]
fn an_external_clock_and_dcor_are_unmodelled() {
    let unmodelled =
        |elf| matches!(bcs(fault_with(config(), elf)), PeripheralFault::Unmodelled { .. });
    assert!(unmodelled(msp430_asm!("mov #0x5a80, &0x0120\n mov.b #0x30, &0x0053\n jmp .")));
    assert!(unmodelled(msp430_asm!("mov #0x5a80, &0x0120\n mov.b #0x01, &0x0058\n jmp .")));
}

/// The registers are bytes.
#[test]
fn a_word_access_to_the_registers_faults() {
    let fault = bcs(fault_with(config(), msp430_asm!("mov &0x0056, r5\n jmp .")));
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
}

/// OSCOFF turns LFXT1 off when it sources neither MCLK nor SMCLK, SLAU144K
/// section 5.2.3, and what LFXT1OF reads then is not documented.
#[test]
fn reading_lfxt1of_while_oscoff_stops_the_crystal_faults() {
    let fault = bcs(fault_with(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             bis #0x20, sr
             mov.b &0x0053, r5
             jmp ."
        ),
    ));
    assert!(matches!(fault, PeripheralFault::Unmodelled { .. }), "{fault:?}");
}

/// Firmware that stops the watchdog, and nothing else.
fn idle() -> &'static [u8] {
    msp430_asm!("mov #0x5a80, &0x0120\n jmp .")
}

/// The BCS+'s fault over the part `reference` of the board, which is `what`.
fn over(reference: &str, what: &'static str) -> ComponentFault {
    let part = Component { reference: reference.into(), value: None };
    ComponentFault::Circuit { peripheral: "BCS".into(), part: part.into(), what }
}

/// The fault that the chip stops with as LFXT1 starts, after a reset, with
/// `crystal` on its pins.
fn fault_on(crystal: Crystal) -> ComponentFault {
    let mut mcu = built(config(), idle());
    crystal_place(&mut mcu, crystal);
    of_u1(mcu.run(MAX_CYCLES).unwrap_err())
}

/// fFault,LF is 10 Hz to 10 kHz, and fLFXT1,LF,logic up to 50 kHz. SLAS735J
/// "Crystal Oscillator, XT1, Low-Frequency Mode".
#[test]
fn a_crystal_outside_the_datasheets_range_faults() {
    let what = "a crystal outside the 10 to 50 kHz of SLAS735J's LF mode";
    for hz in [8_000, 10_000, 50_001, 8_000_000] {
        let crystal = Crystal::new(Frequency::from_hz(hz));
        let crystal = Crystal { start_up: Some(Time::from_ms(1)), ..crystal };
        assert_eq!(fault_on(crystal), over("Y1", what), "{hz}");
    }
}

/// "Low-frequency crystals often require hundreds of milliseconds to start
/// up, depending on the crystal", SLAU144K section 5.2.3, and neither
/// document gives a time for one that does not say.
#[test]
fn a_crystal_that_does_not_give_its_start_up_time_faults() {
    let what = "a crystal for LFXT1 that does not give its start-up time";
    assert_eq!(fault_on(Crystal::new(Frequency::from_hz(32_768))), over("Y1", what));
}

/// "A watch crystal connects to XIN and XOUT without any other external
/// components", and "Additional external capacitors can be added if
/// necessary". SLAU144K section 5.2.3.
#[test]
fn a_crystal_may_have_capacitors_but_no_second_crystal() {
    let on_board = |second: bool| {
        let mut mcu = on_crystal(Time::from_ms(1), idle());
        let ends = ["P2.6", "P2.7"].map(|pin| mcu.pad(pin).unwrap());
        let ground = mcu.rails.gnd;
        for (reference, net) in ["C1", "C2"].into_iter().zip(ends) {
            let capacitance = Capacitance::from_pf(10);
            let capacitor = Element::Capacitor { ends: [net, ground], capacitance };
            mcu.sim.component_build(reference, None).element_add(capacitor);
        }
        if second {
            let crystal = Element::Crystal { ends, crystal: crystal_watch(Time::from_ms(1)) };
            mcu.sim.component_build("Y2", None).element_add(crystal);
        }
        mcu.run(MAX_CYCLES).map(drop).map_err(of_u1)
    };
    assert_eq!(on_board(false), Ok(()));
    assert_eq!(on_board(true), Err(over("Y2", "a second crystal on the oscillator's pins")));
}

/// "Software can disable LFXT1 by setting OSCOFF, if LFXT1CLK does not
/// source SMCLK or MCLK", and LFXT1OF is set while the crystal oscillator
/// is "turned on and not operating properly": switched on again, the
/// crystal starts again. SLAU144K sections 5.2.3 and 5.2.7.
#[test]
fn the_crystal_starts_again_after_oscoff() {
    let mut mcu = on_crystal(
        Time::from_ms(1),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             again: bic.b #2, &0x0002
             bit.b #2, &0x0002
             jnz again
             bis #0x20, sr
             bic #0x20, sr
             mov.b &0x0002, r5
             mov.b &0x0053, r6
             jmp ."
        ),
    );
    finish(&mut mcu);
    assert_eq!((r(&mcu, 5) & 0x02, r(&mcu, 6) & 0x01), (0x02, 0x01));
}

/// LFXT1OF is r-(1), which only a POR resets, SLAU144K section 5.3.4: a
/// PUC leaves the crystal running.
#[test]
fn a_puc_leaves_the_crystal_running() {
    let mut mcu = on_crystal(
        Time::from_ms(1),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b &0x0053, r6
             bit.b #1, r6
             jz done
             again: bic.b #2, &0x0002
             bit.b #2, &0x0002
             jnz again
             mov #0, &0x0120
         done:
             jmp ."
        ),
    );
    finish(&mut mcu);
    assert_eq!(r(&mcu, 6), 0x04);
}

/// A chip whose typical steps stay in SLAS735J's ranges up to RSELx = 15.
fn fast() -> Config {
    config().param("fDCO(7,3)", "1.1 MHz").unwrap()
}

/// The fault of `elf`, which SLAZ440K BCL12 rules out.
fn bcl12(elf: &[u8]) {
    let fault = fault_with(fast(), elf);
    assert!(matches!(bcs(fault), PeripheralFault::Undefined { what } if what.contains("BCL12")));
}

/// "After switching RSELx bits [...] from a value of >13 to a value of <12
/// OR from a value of <12 to a value of >13, the resulting clock delivered
/// by the DCO can stop". SLAZ440K BCL12.
#[test]
fn switching_rsel_across_12_and_13_is_undefined() {
    bcl12(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x8e, &0x0057
         jmp ."
    ));
    bcl12(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x8d, &0x0057
         mov.b #0x8e, &0x0057
         mov.b #0x8b, &0x0057
         jmp ."
    ));
}

/// "When switching RSEL from >13 to <12, use an intermediate frequency
/// step. The intermediate RSEL value should be 13", and from below 12 "set
/// RSEL to its default value first (RSEL = 7)". SLAZ440K BCL12.
#[test]
fn switching_rsel_through_13_is_allowed() {
    let mcu = ran(
        fast(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x8d, &0x0057
             mov.b #0x8e, &0x0057
             mov.b #0x8d, &0x0057
             mov.b #0x8b, &0x0057
             jmp ."
        ),
    );
    // fDCO(11,3): four typical steps of 1.35 from 1.1 MHz.
    assert_eq!(mclk(&mcu).abs_diff(3_653_708) / 100, 0, "{}", mclk(&mcu));
}

/// "if all of the RSELx bits in the BSCTL1 register are set, modifying the
/// DCOCTL register to change the DCOx or the MODx bits could also result in
/// DCO dead time or DCO hang up". SLAZ440K BCL12.
#[test]
fn changing_dcoctl_with_rsel_15_is_undefined() {
    bcl12(msp430_asm!(
        "mov #0x5a80, &0x0120
         clr.b &0x0056
         mov.b #0x8f, &0x0057
         mov.b #0x60, &0x0056
         mov.b #0x61, &0x0056
         jmp ."
    ));
}

/// "the 3-step clock startup sequence consisting of clearing DCOCTL,
/// loading the BCSCTL1 target value, and finally loading the DCOCTL target
/// value [...] is not affected by BCL12 if (and only if) it is executed
/// after a device reset (PUC) prior to any other modifications being made to
/// BCSCTL1". SLAZ440K BCL12.
#[test]
fn the_start_up_sequence_after_a_puc_is_spared() {
    let mcu = ran(
        config().calibrated(Calibrated::Mhz16, 0x8F, 0x95, 16_000_000),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             clr.b &0x0056
             mov.b &0x10f9, &0x0057
             mov.b &0x10f8, &0x0056
             jmp ."
        ),
    );
    assert_eq!(mclk(&mcu), 16_000_000);
    bcl12(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x87, &0x0057
         clr.b &0x0056
         mov.b #0x8f, &0x0057
         jmp ."
    ));
    bcl12(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x8f, &0x0057
         jmp ."
    ));
}

/// SLAU144K section 5.2.8 from the clock's side: a switch at 20.5 µs from 1
/// MHz to 100 kHz from 3 µs keeps the old clock's edge at 21 µs, stays high
/// through the new one's at 23 µs, and then has the new one's: 33 µs and on.
fn synchronised() -> Tick {
    let (old, new) = (Tick::new(1_000_000, Time::ZERO), Tick::new(100_000, Time::from_us(3)));
    new.synchronised(old, Time::from_ns(20_500))
}

#[test]
fn a_synchronised_clock_has_the_old_clocks_next_edge_and_the_new_ones_after_the_held_one() {
    let tick = synchronised();
    let us = Time::from_us;
    let from = Time::from_ns(20_500);
    assert_eq!([1, 2, 3].map(|n| tick.nth_after(from, n)), [us(21), us(33), us(43)]);
    assert_eq!([us(21), us(25), us(23)].map(|from| tick.nth_after(from, 1)), [us(33); 3]);
    assert_eq!(
        [us(21), us(23), us(32), us(33)].map(|to| tick.edges_between(from, to)),
        [1, 1, 1, 2]
    );
    assert_eq!(tick.at_or_after(us(21)), us(21));
    assert_eq!(tick.at_or_after(Time::from_ns(21_001)), us(33));
}

/// The half periods of a synchronised clock: it is high from the old clock's
/// last edge through the full high period after the new one's it waits for.
#[test]
fn a_synchronised_clock_falls_after_the_full_high_period_of_the_new_one() {
    let tick = synchronised();
    let (us, from) = (Time::from_us, Time::from_ns(20_500));
    assert_eq!([1, 2, 3].map(|halves| tick.halves_after(from, halves)), [us(21), us(28), us(33)]);
    let half = Ratio::from_ppm(500_000);
    assert_eq!(tick.fall_after(us(21), half), us(28));
    assert_eq!(tick.fall_after(us(28), half), us(38));
    let high = [us(21), us(22), us(27), us(28), us(33)].map(|time| tick.high_at(time, half));
    assert_eq!(high, [true, true, true, false, true]);
}
