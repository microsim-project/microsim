//! PWR tests, on a whole STM32G071 whose core sleeps while the test reads and
//! writes registers, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32g071::{PART, device};
use crate::{Config, Param, hse};

const PWR: u32 = 0x4000_7000;
const RCC: u32 = 0x4002_1000;
const RCC_CR: u32 = RCC;
const RCC_CFGR: u32 = RCC + 0x08;
const RCC_PLLCFGR: u32 = RCC + 0x0C;
/// RM0444 rev 6 section 5.4.15.
const RCC_APBENR1: u32 = RCC + 0x3C;
const PWREN: u32 = 1 << 28;
const RCC_BDCR: u32 = RCC + 0x5C;
/// RCC_BDCR's RTCSEL at LSI. RM0444 rev 6 section 5.4.23.
const RTCSEL_LSI: u32 = 0b10 << 8;
const FLASH_ACR: u32 = 0x4002_2000;
/// FLASH_ACR after reset, with LATENCY at 0. RM0444 rev 6 section 3.7.1.
const FLASH_ACR_RESET: u32 = 0x0004_0600;

/// PWR_CR1 after reset, but for range 2.
const RANGE_2: u32 = FPD_STOP | VOS_RANGE_2;
/// tVOST, typically. DS12232 rev 5 table 35.
const TVOST: Time = Time::from_us(20);

const NO_PIN: &str = "a bit in PWR of a wake-up pin that the chip does not have";
const TOO_FAST: &str = "an HCLK frequency above what FLASH_ACR LATENCY allows in the \
                        voltage range, at which flash reads fail";

/// The STM32G071's wake-up pins, WKUP1, 2, 4, 5 and 6. DS12232 rev 5 table 12.
const WKUP: u32 = 0b11_1011;

/// The pull registers of the G071's ports with their bits: all of ports A, B
/// and C, PD9, PD8 and PD6 to PD0, and PF2 to PF0.
///
/// RM0444 rev 6 sections 4.4.8 to 4.4.19.
const PULLS: [(u32, u32); 5] = [
    (reg::PUCRA, 0xFFFF),
    (reg::PUCRB, 0xFFFF),
    (reg::PUCRC, 0xFFFF),
    (reg::PUCRD, 0x037F),
    (reg::PUCRF, 0x0007),
];

/// `peripheral` of the G071 refusing something it does not model.
fn refused_by<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: peripheral.into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("PWR", what)
}

/// A G071 as `config` has it, sleeping in a WFI loop, with PWR's clock
/// enabled.
fn bench_of(config: Config) -> Standalone {
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    mcu
}

/// A G071 with the typical tVOST.
fn bench() -> Standalone {
    bench_of(Config::new(device()).param("tVOST", Param::Typical).unwrap())
}

/// Enable PWR's clock, which a reset disables.
fn clock(mcu: &mut Standalone) {
    mcu.write(RCC_APBENR1, Size::Word, PWREN).unwrap();
}

fn read(mcu: &mut Standalone, offset: u32) -> Result<u32, Fault> {
    mcu.read(PWR + offset, Size::Word)
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(PWR + offset, Size::Word, value)
}

fn latency(mcu: &mut Standalone, latency: u32) -> Result<(), Fault> {
    mcu.write(FLASH_ACR, Size::Word, FLASH_ACR_RESET | latency)
}

fn vosf(mcu: &mut Standalone) -> bool {
    read(mcu, reg::SR2).unwrap() & VOSF != 0
}

/// A G071 in range 2, at 16 MHz with a wait state.
fn in_range_2(mut mcu: Standalone) -> Standalone {
    latency(&mut mcu, 1).unwrap();
    write(&mut mcu, reg::CR1, RANGE_2).unwrap();
    let settled = mcu.now() + Time::from_us(41);
    mcu.run_to(settled).unwrap();
    assert!(!vosf(&mut mcu));
    mcu
}

/// After reset, PWR_CR1 has range 1 and FPD_STOP, PWR_CR2 bit 8, PWR_CR3
/// EIWUL, and the rest are 0, but PWR_SR2.
///
/// RM0444 rev 6 sections 4.4.1 to 4.4.19. Not settled: section 4.4.6 leaves
/// PWR_SR2's flags open. The model has FLASH_RDY and REGLPS set, as section
/// 4.1.3 has the regulators "always enabled after a reset".
#[test]
fn registers_read_their_reset_values() {
    let mut mcu = bench();
    assert_eq!(read(&mut mcu, reg::CR1), Ok(0x0000_0208));
    assert_eq!(read(&mut mcu, reg::CR2), Ok(0x0000_0100));
    assert_eq!(read(&mut mcu, reg::CR3), Ok(0x0000_8000));
    assert_eq!(read(&mut mcu, reg::SR2), Ok(FLASH_RDY | REGLPS));
    for offset in [reg::CR4, reg::SR1, reg::SCR] {
        assert_eq!(read(&mut mcu, offset), Ok(0), "{offset:#x}");
    }
    for (pucr, _) in PULLS {
        assert_eq!((read(&mut mcu, pucr), read(&mut mcu, pucr + 4)), (Ok(0), Ok(0)), "{pucr:#x}");
    }
}

/// The regulator takes tVOST from range 1 to range 2 and back, and VOSF is
/// set until then.
///
/// RM0444 rev 6 sections 4.4.1 and 4.4.6, and DS12232 rev 5 table 35: 20 µs
/// typical, the "Time until VOSF flag is cleared in PWR_SR2".
#[test]
fn vosf_is_set_until_the_regulator_is_in_the_new_range() {
    let mut mcu = bench();
    latency(&mut mcu, 1).unwrap();
    for cr1 in [RANGE_2, CR1_RESET] {
        assert!(!vosf(&mut mcu));
        write(&mut mcu, reg::CR1, cr1).unwrap();
        let start = mcu.now();
        assert_eq!(read(&mut mcu, reg::CR1), Ok(cr1));
        assert!(vosf(&mut mcu));
        mcu.run_to(start + TVOST - Time::from_ns(100)).unwrap();
        assert!(vosf(&mut mcu), "{cr1:#x}");
        mcu.run_to(start + TVOST + Time::from_ns(100)).unwrap();
        assert!(!vosf(&mut mcu), "{cr1:#x}");
    }
}

/// tVOST differs from chip to chip, up to 40 µs, so firmware that waits the
/// typical time and not for VOSF fails on some.
///
/// DS12232 rev 5 table 35.
#[test]
fn a_slow_regulator_takes_40_us() {
    let config = Config::new(device()).param("tVOST", Param::Maximum).unwrap();
    let mut mcu = in_range_2(bench_of(config));
    let start = mcu.now();
    write(&mut mcu, reg::CR1, CR1_RESET).unwrap();
    mcu.run_to(start + Time::from_us(39)).unwrap();
    assert!(vosf(&mut mcu));
    assert_eq!(latency(&mut mcu, 0), refused_by("FLASH", TOO_FAST));
    mcu.run_to(start + Time::from_us(41)).unwrap();
    assert!(!vosf(&mut mcu));
}

/// Range 2 needs a wait state at 16 MHz, before VOS selects it.
///
/// RM0444 rev 6 section 4.1.4, whose sequence adjusts LATENCY first, and
/// table 13: 8 MHz with no wait state in range 2.
#[test]
fn range_2_needs_a_wait_state_at_16_mhz() {
    let mut mcu = bench();
    assert_eq!(write(&mut mcu, reg::CR1, RANGE_2), refused(TOO_FAST));
    let mut mcu = bench();
    latency(&mut mcu, 1).unwrap();
    write(&mut mcu, reg::CR1, RANGE_2).unwrap();
    assert_eq!(latency(&mut mcu, 0), refused_by("FLASH", TOO_FAST));
}

/// The limits of range 2 hold until VOSF clears on the way to range 1, with
/// no read of PWR to notice it.
///
/// RM0444 rev 6 section 4.1.4: "Wait until the VOSF flag is cleared" comes
/// before "Adjust number of wait states".
#[test]
fn range_1_allows_its_clocks_once_vosf_clears() {
    let mut mcu = in_range_2(bench());
    write(&mut mcu, reg::CR1, CR1_RESET).unwrap();
    assert_eq!(latency(&mut mcu, 0), refused_by("FLASH", TOO_FAST));
    let mut mcu = in_range_2(bench());
    write(&mut mcu, reg::CR1, CR1_RESET).unwrap();
    let start = mcu.now();
    mcu.run_to(start + TVOST + Time::from_us(1)).unwrap();
    latency(&mut mcu, 0).unwrap();
}

/// tVOST is a time, not a number of cycles: a slower HCLK does not stretch
/// it.
///
/// DS12232 rev 5 table 35. RM0444 rev 6 section 5.4.1: HSIDIV at 0b111 divides
/// HSI16 by 128.
#[test]
fn a_change_of_hclk_does_not_move_the_end_of_vosf() {
    let mut mcu = in_range_2(bench());
    // 8 MHz, which takes no wait state in range 2.
    mcu.write(RCC_CR, Size::Word, 0x0000_0D00).unwrap();
    latency(&mut mcu, 0).unwrap();
    // The clock changes again at a cycle of its own, as by a core's store.
    let later = mcu.now() + Time::from_us(1);
    mcu.run_to(later).unwrap();
    write(&mut mcu, reg::CR1, CR1_RESET).unwrap();
    let start = mcu.now();
    mcu.write(RCC_CR, Size::Word, 0x0000_3D00).unwrap();
    // The first edge of 125 kHz at or after 20 µs is at most 8 µs later.
    mcu.run_to(start + TVOST + Time::from_us(9)).unwrap();
    // Range 2 would need a wait state at 16 MHz. Nothing before this write
    // has PWR look at the time.
    mcu.write(RCC_CR, Size::Word, 0x0000_0500).unwrap();
}

/// Range 2 is refused while the PLL runs faster than it allows, even with
/// HSISYS as the system clock, and allowed once the PLL is off.
///
/// RM0444 rev 6 table 36, and DS12232 rev 5 table 43: PLLRCLK at up to 16 MHz
/// in range 2, and the VCO at up to 128 MHz.
#[test]
fn range_2_is_refused_while_the_pll_is_too_fast_for_it() {
    let pll = |n: u32, r: u32| 0b10 | n << 8 | (r - 1) << 29 | 1 << 28;
    let run = |pllcfgr: u32| {
        let mut mcu = bench();
        latency(&mut mcu, 1).unwrap();
        mcu.write(RCC_PLLCFGR, Size::Word, pllcfgr).unwrap();
        mcu.write(RCC_CR, Size::Word, 0x0100_0500).unwrap();
        mcu
    };
    let vco = "a PLL VCO frequency outside the voltage range's limits (DS12232 rev 5 table 43)";
    let r = "a PLLRCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)";
    assert_eq!(write(&mut run(pll(9, 8)), reg::CR1, RANGE_2), refused(vco));
    assert_eq!(write(&mut run(pll(8, 2)), reg::CR1, RANGE_2), refused(r));
    write(&mut run(pll(8, 8)), reg::CR1, RANGE_2).unwrap();
    let mut mcu = run(pll(8, 2));
    mcu.write(RCC_CR, Size::Word, 0x0000_0500).unwrap();
    write(&mut mcu, reg::CR1, RANGE_2).unwrap();
}

/// An output of the running PLL that range 2 has too fast rules it out from
/// when RCC_PLLCFGR enables it.
///
/// RM0444 rev 6 section 5.2.4 lets the enables change while the PLL runs, and
/// table 36 gives PLLRCLK 16 MHz in range 2.
#[test]
fn enabling_a_fast_pll_output_rules_out_range_2() {
    let mut mcu = bench();
    latency(&mut mcu, 1).unwrap();
    mcu.write(RCC_PLLCFGR, Size::Word, 0b10 | 8 << 8 | 1 << 29).unwrap();
    mcu.write(RCC_CR, Size::Word, 0x0100_0500).unwrap();
    mcu.write(RCC_PLLCFGR, Size::Word, 0b10 | 8 << 8 | 1 << 29 | 1 << 28).unwrap();
    let r = "a PLLRCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)";
    assert_eq!(write(&mut mcu, reg::CR1, RANGE_2), refused(r));
}

/// Range 2 is refused while an HSE above 16 MHz runs.
///
/// RM0444 rev 6 table 36.
#[test]
fn range_2_is_refused_with_an_hse_above_16_mhz() {
    let run = |hz: u64| {
        let crystal = hse::Hse { hz, start_up: Time::from_ms(1) };
        let mut mcu = bench_of(Config::new(device()).hse(crystal));
        latency(&mut mcu, 1).unwrap();
        mcu.write(RCC_CR, Size::Word, 0x0001_0500).unwrap();
        write(&mut mcu, reg::CR1, RANGE_2)
    };
    let refusal = "an HSE above 16 MHz in voltage range 2 (RM0444 rev 6 table 36)";
    assert_eq!(run(24_000_000), refused(refusal));
    assert_eq!(run(16_000_000), Ok(()));
}

/// The system clock runs at 64 MHz in range 1, and at 16 MHz in range 2.
///
/// RM0444 rev 6 sections 4.1.4 and 5.2.8.
#[test]
fn range_2_refuses_a_64_mhz_pll() {
    let mut mcu = in_range_2(bench());
    mcu.write(RCC_PLLCFGR, Size::Word, 0b10 | 8 << 8 | 1 << 29 | 1 << 28).unwrap();
    let r = "a PLLRCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)";
    assert_eq!(mcu.write(RCC_CR, Size::Word, 0x0100_0500), refused_by("RCC", r));
    let mut mcu = in_range_2(bench());
    write(&mut mcu, reg::CR1, CR1_RESET).unwrap();
    let settled = mcu.now() + TVOST + Time::from_us(1);
    mcu.run_to(settled).unwrap();
    latency(&mut mcu, 2).unwrap();
    mcu.write(RCC_PLLCFGR, Size::Word, 0b10 | 8 << 8 | 1 << 29 | 1 << 28).unwrap();
    mcu.write(RCC_CR, Size::Word, 0x0100_0500).unwrap();
    mcu.write(RCC_CFGR, Size::Word, 0b010).unwrap();
}

/// VOS takes no 00 or 11: "Cannot be written (forbidden by hardware)".
///
/// RM0444 rev 6 section 4.4.1.
#[test]
fn vos_takes_only_the_two_ranges() {
    let refusal = refused("a value of PWR_CR1's VOS that cannot be written (0b00 or 0b11)");
    for vos in [0b00, 0b11] {
        assert_eq!(write(&mut bench(), reg::CR1, FPD_STOP | vos << 9), refusal, "{vos:#04b}");
    }
}

/// VOS may not change again while VOSF is set, which the manual does not
/// describe. Other bits may.
///
/// RM0444 rev 6 section 4.1.4.
#[test]
fn vos_may_not_change_while_vosf_is_set() {
    let mut mcu = bench();
    latency(&mut mcu, 1).unwrap();
    write(&mut mcu, reg::CR1, RANGE_2).unwrap();
    write(&mut mcu, reg::CR1, RANGE_2 | DBP).unwrap();
    let refusal = refused("changing PWR_CR1's VOS while PWR_SR2's VOSF is set");
    assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET), refusal);
}

/// RCC_BDCR takes writes only while DBP is set, and a reset clears DBP.
///
/// RM0444 rev 6 sections 4.1.2, 4.4.1 and 5.4.23.
#[test]
fn dbp_unlocks_rcc_bdcr() {
    let mut mcu = bench();
    let bdcr = |mcu: &mut Standalone, value| {
        mcu.write(RCC_BDCR, Size::Word, value).unwrap();
        mcu.read(RCC_BDCR, Size::Word).unwrap()
    };
    assert_eq!(bdcr(&mut mcu, RTCSEL_LSI), 0);
    write(&mut mcu, reg::CR1, CR1_RESET | DBP).unwrap();
    assert_eq!(read(&mut mcu, reg::CR1), Ok(CR1_RESET | DBP));
    assert_eq!(bdcr(&mut mcu, RTCSEL_LSI), RTCSEL_LSI);
    write(&mut mcu, reg::CR1, CR1_RESET).unwrap();
    assert_eq!(bdcr(&mut mcu, RTCSEL_LSI | 1 << 15), RTCSEL_LSI, "RTCEN");
    write(&mut mcu, reg::CR1, CR1_RESET | DBP).unwrap();
    mcu.reset(Reset::External).unwrap();
    assert_eq!(bdcr(&mut mcu, RTCSEL_LSI | 1 << 15), RTCSEL_LSI, "RTCEN");
}

/// PWR_CR1 keeps LPMS, with Stop 1 at 001, FPD_STOP and FPD_LPSLP. LPMS 010
/// is reserved.
///
/// RM0444 rev 6 section 4.4.1.
#[test]
fn cr1_keeps_the_low_power_mode() {
    let mut mcu = bench();
    for lpms in [LPMS_STOP, LPMS_STOP_1, LPMS_STANDBY, LPMS_SHUTDOWN, 0b111] {
        let value = VOS_RANGE_1 | FPD_LPSLP | lpms;
        write(&mut mcu, reg::CR1, value).unwrap();
        assert_eq!(read(&mut mcu, reg::CR1), Ok(value), "{lpms:#05b}");
    }
    let refusal = refused("a reserved value of PWR_CR1's LPMS");
    assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | 0b010), refusal);
}

/// Low-power run mode and the reserved bits of PWR_CR1 are refused.
///
/// RM0444 rev 6 section 4.4.1.
#[test]
fn low_power_run_mode_is_refused() {
    let mut mcu = bench();
    let refusal = refused("Low-power run mode (PWR_CR1 LPR)");
    assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | LPR), refusal);
    let refusal =
        refused("PWR_CR1's FPD_LPRUN, the flash memory powered down in Low-power run mode");
    assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | FPD_LPRUN), refusal);
    for bit in [6, 7, 11, 12, 13, 15, 16, 31] {
        let refusal = refused("a reserved bit of PWR_CR1");
        assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | 1 << bit), refusal, "{bit}");
    }
}

/// The voltage detectors are refused, as the model does not see VDD. Their
/// thresholds are kept.
///
/// RM0444 rev 6 section 4.4.2. It gives PVM_VDDIO2, bits 10 to 8, to the
/// STM32G0B1 and G0C1 only, and reserves it on the others. PWR_CR2's reset
/// value has bit 8 set all the same.
#[test]
fn the_voltage_detectors_are_refused() {
    let mut mcu = bench();
    write(&mut mcu, reg::CR2, 0x100 | PVDRT | PVDFT).unwrap();
    assert_eq!(read(&mut mcu, reg::CR2), Ok(0x17E));
    let refusal = refused("the programmable voltage detector (PWR_CR2 PVDE)");
    assert_eq!(write(&mut mcu, reg::CR2, 0x100 | PVDE), refusal);
    let refusal = refused("the monitoring of the DAC's supply (PWR_CR2 PVMENDAC)");
    assert_eq!(write(&mut mcu, reg::CR2, 0x100 | PVMENDAC), refusal);
    for value in [0x000, 0x300, 0x500, 0x900] {
        assert_eq!(write(&mut mcu, reg::CR2, value), refused("a reserved bit of PWR_CR2"));
    }
}

/// PWR_CR3 keeps EIWUL, APC, ENB_ULP and RRS, and PWR_CR4 VBRS and the
/// polarities of the wake-up pins.
///
/// RM0444 rev 6 sections 4.4.3 and 4.4.4.
#[test]
fn cr3_and_cr4_keep_what_is_written() {
    let mut mcu = bench();
    for value in [0, RRS, ENB_ULP, APC, 0x8700] {
        write(&mut mcu, reg::CR3, value).unwrap();
        assert_eq!(read(&mut mcu, reg::CR3), Ok(value), "{value:#x}");
    }
    write(&mut mcu, reg::CR4, VBRS | WKUP).unwrap();
    assert_eq!(read(&mut mcu, reg::CR4), Ok(VBRS | WKUP));
    for bit in [6, 7, 11, 14, 16] {
        let refusal = refused("a reserved bit of PWR_CR3");
        assert_eq!(write(&mut mcu, reg::CR3, 1 << bit), refusal, "{bit}");
    }
    for bit in [6, 7, 10, 16] {
        let refusal = refused("a reserved bit of PWR_CR4");
        assert_eq!(write(&mut mcu, reg::CR4, 1 << bit), refusal, "{bit}");
    }
}

/// Charging the battery on VBAT is refused.
///
/// RM0444 rev 6 section 4.4.4.
#[test]
fn charging_the_battery_is_refused() {
    let refusal = refused("charging a battery on VBAT (PWR_CR4 VBE)");
    assert_eq!(write(&mut bench(), reg::CR4, VBE), refusal);
}

/// The G071 has the wake-up pins WKUP1, 2, 4, 5 and 6, and enabling one is
/// refused. It has no WKUP3.
///
/// DS12232 rev 5 table 12. RM0444 rev 6 sections 4.4.3, 4.4.4 and 4.4.7 give
/// the bits of WKUP3 without a note, and are of the whole series.
#[test]
fn the_wake_up_pins_are_those_of_the_datasheet() {
    let mut mcu = bench();
    let refusal = refused("a wake-up pin enabled in PWR_CR3, whose flag the model does not set");
    for bit in [0, 1, 3, 4, 5] {
        assert_eq!(write(&mut mcu, reg::CR3, 1 << bit), refusal, "EWUP{}", bit + 1);
    }
    write(&mut mcu, reg::SCR, CSBF | WKUP).unwrap();
    for offset in [reg::CR3, reg::CR4, reg::SCR] {
        assert_eq!(write(&mut mcu, offset, 1 << 2), refused(NO_PIN), "{offset:#x}");
    }
}

/// The pull registers keep the bits of the G071's pins, and refuse the
/// others.
///
/// RM0444 rev 6 sections 4.4.8 to 4.4.19: PWR_PUCRD's and PWR_PDCRD's bits 15
/// to 10 and 7, and PWR_PUCRF's and PWR_PDCRF's 13 to 3, are reserved on the
/// STM32G071.
#[test]
fn the_pull_registers_have_the_bits_of_the_pins() {
    let mut mcu = bench();
    for (pucr, bits) in PULLS {
        for (offset, what) in
            [(pucr, "a reserved bit of PWR_PUCRx"), (pucr + 4, "a reserved bit of PWR_PDCRx")]
        {
            write(&mut mcu, offset, bits).unwrap();
            assert_eq!(read(&mut mcu, offset), Ok(bits), "{offset:#x}");
            for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
                assert_eq!(write(&mut mcu, offset, 1 << bit), refused(what), "{offset:#x}, {bit}");
            }
        }
    }
}

/// The G071 has no port E, and its backup registers are TAMP's.
///
/// RM0444 rev 6 sections 4.4.16, 4.4.17 and 4.4.20, and section 31.6.8 for
/// TAMP_BKPxR.
#[test]
fn absent_registers_are_not_modelled() {
    let mut mcu = bench();
    for offset in [0x1C, 0x40, 0x44, 0x50, reg::BKP0R, reg::BKP3R] {
        let Err(Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. }) =
            read(&mut mcu, offset)
        else {
            panic!("{offset:#x} was read");
        };
        assert_eq!(fault, PeripheralFault::NoModel { register: None, offset }, "{offset:#x}");
    }
}

/// Accesses to PWR_CR1, PWR_CR2 and PWR_SR2 take a standard APB access. A read
/// of PWR_SR1 takes two cycles more, a write of PWR_SCR three, and either of
/// the others two to read and three to write.
///
/// RM0444 rev 6 sections 4.4.1 to 4.4.19.
#[test]
fn most_registers_take_extra_apb_cycles() {
    for offset in [reg::CR1, reg::CR2, reg::SR2] {
        assert_eq!((extra_apb_cycles(offset, false), extra_apb_cycles(offset, true)), (0, 0));
    }
    assert_eq!(extra_apb_cycles(reg::SR1, false), 2);
    assert_eq!(extra_apb_cycles(reg::SCR, true), 3);
    for offset in [reg::CR3, reg::CR4, reg::PUCRA, reg::PDCRF] {
        assert_eq!((extra_apb_cycles(offset, false), extra_apb_cycles(offset, true)), (2, 3));
    }
}

/// tVOST is a parameter of the chip, 20 µs typical and 40 µs at most.
///
/// DS12232 rev 5 table 35.
#[test]
fn tvost_is_20_us_typical_and_40_us_at_most() {
    let (typical, maximum) = (Some(Time::from_us(20)), Some(Time::from_us(40)));
    let limits = microsim_desc::Limits { minimum: None, typical, maximum };
    assert_eq!(device().voltage_scaling, Some(limits));
}

/// A reset puts the registers back, and range 1 with its clocks.
///
/// RM0444 rev 6 section 5.1.2: "A system reset sets all registers to their
/// reset value unless otherwise specified in the register descriptions." The
/// descriptions of section 4.4 except only the exit from Standby and PWRRST.
#[test]
fn every_reset_puts_the_registers_back() {
    for cause in [Reset::PowerOn, Reset::External, Reset::Software, Reset::Watchdog] {
        let mut mcu = in_range_2(bench());
        write(&mut mcu, reg::CR2, 0x100 | PVDFT).unwrap();
        write(&mut mcu, reg::CR3, RRS).unwrap();
        write(&mut mcu, reg::CR4, VBRS).unwrap();
        // The regulator is on its way as the reset comes.
        write(&mut mcu, reg::CR1, CR1_RESET | LPMS_STOP_1).unwrap();
        mcu.reset(cause).unwrap();
        clock(&mut mcu);
        assert_eq!(read(&mut mcu, reg::CR1), Ok(CR1_RESET), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::CR2), Ok(CR2_RESET), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::CR3), Ok(CR3_RESET), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::CR4), Ok(0), "{cause:?}");
        assert!(!vosf(&mut mcu), "{cause:?}");
        latency(&mut mcu, 0).unwrap();
        assert_eq!(write(&mut mcu, reg::CR1, RANGE_2), refused(TOO_FAST), "{cause:?}");
    }
}

/// Deep sleep is refused, as the G071's Stop modes have no model.
///
/// RM0444 rev 6 section 4.3.6.
#[test]
fn deep_sleep_is_refused() {
    // SCR, at 0xE000_ED10, with SLEEPDEEP: DDI0419 E section B3.2.7.
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0xE000ED10
        movs r1, #4
        str r1, [r0]
        wfi
        b .
    "
    );
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let result = mcu.run(100_000);
    let Err(Fault::Component { fault, .. }) = result else { panic!("{result:?}") };
    assert_eq!(fault, ComponentFault::Unmodelled { what: "deep sleep (SCR SLEEPDEEP)" });
}
