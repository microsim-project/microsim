//! Tests of the brown-out reset, which FLASH_OPTR switches on.
//!
//! RM is the PY32F030 Reference Manual V1.6, DS the PY32F030 Datasheet V1.8.
//! The parameters are typical, so the thresholds are those that RM section
//! 4.8.6 gives, and tRSTTEMPO is 4 ms (DS table 5-6).

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::Segment;

use crate::py32f030::{Config, Standalone, device};
use crate::testing::{Bench, RCC_CSR};

const FLASH: u32 = 0x4002_2000;
/// The thresholds for a rising VCC, by BOR_LEV. Those for a falling one are 0.1
/// V lower.
const RISING: [f64; 8] = [1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2];
/// RCC_CSR's RMVF and PWRRSTF: RM section 8.6.19.
const RMVF: u32 = 1 << 23;
const PWRRSTF: u32 = 1 << 27;

fn config(level: u32) -> Config {
    Config::new(device()).option("BOR_EN", 1).option("BOR_LEV", level).params(Param::Typical)
}

/// The bench at 3.3 V, with the brown-out reset at `level`.
fn bench(level: u32) -> Bench {
    let mut b = Bench::with(config(level), FLASH);
    b.mcu.volts_set(3.3);
    b.at(100);
    b
}

/// Whether the chip is in reset with VCC at `volts`, `us` microseconds later.
/// VCC may go below what the chip is specified for, which is a finding, and so
/// is NRST then.
fn held(mcu: &mut Standalone, volts: f64, us: u64) -> bool {
    mcu.volts_set(volts);
    let deadline = mcu.now() + Time::from_us(us);
    loop {
        match mcu.advance_to(deadline) {
            Ok(stop) => {
                assert_eq!(stop, Stop::Deadline);
                break;
            }
            Err(Fault::Component { fault: ComponentFault::Finding { .. }, .. }) => {}
            Err(fault) => panic!("{fault}"),
        }
    }
    let allowed = [FindingKind::SupplyRange, FindingKind::UnknownInput];
    assert!(mcu.sim.findings().iter().all(|found| allowed.contains(&found.kind)));
    mcu.chip.held_in_reset()
}

/// RM section 4.8.6, BOR_LEV: "000: BOR rising threshold is 1.8 V, falling
/// threshold is 1.7 V" to "111: BOR rising threshold is 3.2 V, falling
/// threshold is 3.1 V".
#[test]
fn bor_lev_selects_the_thresholds_of_the_brown_out_reset() {
    for (level, rising) in (0..).zip(RISING) {
        let mut b = bench(level);
        assert!(!held(&mut b.mcu, 3.3, 1), "{level}");
        assert!(!held(&mut b.mcu, rising - 0.09, 1), "{level}, falling");
        assert!(held(&mut b.mcu, rising - 0.11, 1), "{level}, falling");
        assert!(held(&mut b.mcu, rising - 0.01, 1), "{level}, rising");
        assert!(!held(&mut b.mcu, rising + 0.01, 1), "{level}, rising");
    }
}

/// PY32F040 Reference Manual V0.2 section 4.7.7: BOR_EN is bit 5 of FLASH_SDKR
/// and BOR_LEV its bits 15 to 13, with the PY32F030's thresholds.
#[test]
fn the_py32f040_has_the_brown_out_resets_options_in_flash_sdkr() {
    for (level, rising) in (0..).zip(RISING) {
        let config = Config::new(crate::py32f040::device());
        let config = config.option("BOR_EN", 1).option("BOR_LEV", level).params(Param::Typical);
        let mut b = Bench::with(config, FLASH);
        assert_eq!(b.read(0x24), level << 13 | 1 << 5 | 0x1F, "{level}");
        assert!(!held(&mut b.mcu, 3.3, 1), "{level}");
        assert!(!held(&mut b.mcu, rising - 0.09, 1), "{level}, falling");
        assert!(held(&mut b.mcu, rising - 0.11, 1), "{level}, falling");
        assert!(held(&mut b.mcu, rising - 0.01, 1), "{level}, rising");
        assert!(!held(&mut b.mcu, rising + 0.01, 1), "{level}, rising");
    }
}

/// PY32F040-E Reference Manual V0.2 section 4.7.7: they are in FLASH_BORCR,
/// with the same bits and thresholds.
#[test]
fn the_py32f040_e_has_the_brown_out_resets_options_in_flash_borcr() {
    for (level, rising) in (0..).zip(RISING) {
        let config = Config::new(crate::py32f040_e::device());
        let config = config.option("BOR_EN", 1).option("BOR_LEV", level).params(Param::Typical);
        let mut b = Bench::with(config, FLASH);
        assert_eq!(b.read(0x24), level << 13 | 1 << 5, "{level}");
        assert!(!held(&mut b.mcu, 3.3, 1), "{level}");
        assert!(held(&mut b.mcu, rising - 0.11, 1), "{level}, falling");
        assert!(!held(&mut b.mcu, rising + 0.01, 1), "{level}, rising");
    }
}

/// DS table 5-6: a chip's thresholds lie within 0.1 V of the typical ones. The
/// tables of the PY32F003 Datasheet V1.9 and the PY32F002A Datasheet V0.2 have
/// the same.
#[test]
fn the_thresholds_are_parameters_of_the_chip() {
    for chip in [device(), crate::py32f003::device(), crate::py32f002a::device()] {
        for (n, typical) in (1..).zip(RISING) {
            let name = format!("VBOR{n}");
            let parameter = chip.parameters.iter().find(|parameter| parameter.symbol == name);
            let limits = parameter.unwrap().voltage().unwrap();
            let volts = [limits.minimum, limits.typical, limits.maximum]
                .map(|limit| (limit.unwrap().as_volts() * 10.0).round() / 10.0);
            let near = [typical - 0.1, typical, typical + 0.1].map(|v| (v * 10.0).round() / 10.0);
            assert_eq!(volts, near, "{name}");
        }
    }
}

/// RM figure 5-2: with the brown-out reset on, tRSTTEMPO begins as VCC crosses
/// its rising threshold, at power-on and after VCC was too low.
#[test]
fn trsttempo_counts_from_the_rising_threshold() {
    // 2.4 V and 2.3 V.
    let mut mcu = Standalone::new(config(3)).unwrap();
    // The stack, the entry point and B . there.
    let data = [0x2000_1000_u32, 0x9, 0xE7FE_E7FE].iter().flat_map(|word| word.to_le_bytes());
    mcu.load(&[Segment { addr: 0x0800_0000, data: data.collect() }]).unwrap();
    assert!(held(&mut mcu, 2.35, 10_000));
    assert!(held(&mut mcu, 2.45, 3_990));
    assert!(!held(&mut mcu, 2.45, 20));
    assert!(held(&mut mcu, 2.25, 10_000));
    assert!(held(&mut mcu, 3.3, 3_990));
    assert!(!held(&mut mcu, 3.3, 20));
    // A dip while tRSTTEMPO runs starts it anew.
    assert!(held(&mut mcu, 2.25, 100));
    assert!(held(&mut mcu, 3.3, 3_000));
    assert!(held(&mut mcu, 2.25, 100));
    assert!(held(&mut mcu, 3.3, 3_990));
    assert!(!held(&mut mcu, 3.3, 20));
}

/// The chip sees a dip that is over before its next clock cycle, of 125 ns.
#[test]
fn a_short_dip_of_vcc_resets_the_chip() {
    let mut b = bench(3);
    b.or(RCC_CSR, RMVF);
    b.at(200);
    let start = b.mcu.now();
    for (ns, volts) in [(10, 2.0), (30, 3.3)] {
        assert_eq!(b.mcu.advance_to(start + Time::from_ns(ns)), Ok(Stop::Deadline));
        b.mcu.volts_set(volts);
    }
    assert!(!held(&mut b.mcu, 3.3, 10));
    assert_ne!(b.mcu.read(RCC_CSR, Size::Word).unwrap() & PWRRSTF, 0);
}

/// RM section 7.1.1: a brown-out reset is a power reset. Section 8.6.19:
/// PWRRSTF is the flag of that.
#[test]
fn a_brown_out_reset_is_a_power_reset() {
    let mut b = bench(3);
    b.or(RCC_CSR, RMVF);
    b.at(200);
    assert_eq!(b.mcu.read(RCC_CSR, Size::Word).unwrap() & PWRRSTF, 0);
    assert!(held(&mut b.mcu, 2.2, 10));
    assert!(!held(&mut b.mcu, 3.3, 10));
    assert_ne!(b.mcu.read(RCC_CSR, Size::Word).unwrap() & PWRRSTF, 0);
}

/// RM section 4.8.6: "0: BOR is not enabled". It is shipped so, with BOR_LEV at
/// 111.
#[test]
fn without_bor_en_a_low_vcc_resets_nothing() {
    let mut b = Bench::new(FLASH);
    assert!(!held(&mut b.mcu, 3.3, 10));
    b.or(RCC_CSR, RMVF);
    assert!(!held(&mut b.mcu, 1.75, 10));
    assert_eq!(b.mcu.read(RCC_CSR, Size::Word).unwrap() & PWRRSTF, 0);
}
