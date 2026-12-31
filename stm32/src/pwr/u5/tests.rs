//! Tests of PWR on the STM32U545, on the whole chip: RM0456 rev 7 chapter 10
//! and DS14216 rev 5.

use microsim_asm::thumb_asm;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::clocks::TOO_FAST;
use crate::stm32u545::{PART, Standalone, device};
use crate::{Config, Param};

/// RM0456 rev 7 table 6.
const PWR: u32 = 0x4602_0800;
const RCC: u32 = 0x4602_0C00;
const FLASH_ACR: u32 = 0x4002_2000;

// RCC's registers, sections 11.8.1, 11.8.2, 11.8.32 and 11.8.49.
const RCC_CR: u32 = RCC;
const RCC_ICSCR1: u32 = RCC + 0x08;
const RCC_AHB3ENR: u32 = RCC + 0x94;
const RCC_BDCR: u32 = RCC + 0xF0;
/// SRAM4EN, which is set after reset, and PWREN.
const PWREN: u32 = 1 << 31 | 1 << 2;
/// RCC_BDCR's BDRST, section 11.8.49.
const BDRST: u32 = 1 << 16;
/// MSIRGSEL, with MSIS in range 0, 48 MHz, and MSIK in range 4.
const MSIS_48_MHZ: u32 = 4 << 24 | 1 << 23;
/// The same with MSIS in range 4.
const MSIS_4_MHZ: u32 = 4 << 28 | MSIS_48_MHZ;

/// Does nothing, for ever.
const SPIN: &[u8] = thumb_asm!(".word 0x20001000, main\n .thumb_func\nmain:\n nop\n b main");

/// The chip, with the times that `param` gives it, with PWR's clock on.
fn with(param: Param) -> Standalone {
    let config = Config::new(device()).params(param).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    mcu
}

pub(super) fn chip() -> Standalone {
    with(Param::Typical)
}

/// `peripheral` refusing something it does not model.
pub(super) fn refusal<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

pub(super) fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(PWR + offset, Size::Word).unwrap()
}

pub(super) fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(PWR + offset, Size::Word, value)
}

/// Run the chip for `us` microseconds.
pub(super) fn pass(mcu: &mut Standalone, us: u64) {
    let until = mcu.sim.now() + Time::from_us(us);
    mcu.advance_to(until).unwrap();
}

/// The time since `start` in whole microseconds.
fn since(mcu: &Standalone, start: Time) -> u64 {
    (mcu.sim.now() - start).as_ps() / 1_000_000
}

/// VOS of voltage range `range`.
fn vos(range: u32) -> u32 {
    (4 - range) << 16
}

/// Change to voltage range `range`, and wait until it is there.
fn enter(mcu: &mut Standalone, range: u32) {
    write(mcu, reg::VOSR, vos(range)).unwrap();
    pass(mcu, 100);
    assert_eq!(read(mcu, reg::VOSR), vos(range) | VOSRDY);
}

/// Have PWR change to the SMPS, and wait until it has.
fn on_smps(mcu: &mut Standalone) {
    write(mcu, reg::CR3, REGSEL).unwrap();
    pass(mcu, 20);
    assert_eq!(read(mcu, reg::SVMSR) & REGS, REGS);
}

/// RM0456 rev 7 sections 10.10.1 to 10.10.16. After reset, PWR is in range 4 on
/// the LDO (section 10.5.2).
#[test]
fn the_registers_start_at_their_reset_values() {
    let mut mcu = chip();
    for register in REGISTERS {
        assert_eq!(Some(read(&mut mcu, register.offset)), register.reset, "{}", register.name);
    }
}

/// RM0456 rev 7 section 11.8.32: PWREN is clear after reset.
#[test]
fn pwr_needs_its_clock() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let off = "PWR with its clock disabled in RCC_AHB3ENR";
    assert_eq!(mcu.read(PWR, Size::Word), refusal("PWR", off));
    assert_eq!(mcu.write(PWR, Size::Word, 0), refusal("PWR", off));
}

/// How long the voltage rises on `chip`, in microseconds, from range `from` to
/// range `to`, by VOSRDY and ACTVOSRDY.
fn rise(mcu: &mut Standalone, from: u32, to: u32) -> u64 {
    enter(mcu, from);
    let start = mcu.sim.now();
    write(mcu, reg::VOSR, vos(to)).unwrap();
    for _ in 0..100 {
        let vosr = read(mcu, reg::VOSR);
        assert_eq!(vosr & VOS, vos(to));
        let ready = vosr & VOSRDY != 0;
        assert_eq!(read(mcu, reg::SVMSR) & ACTVOSRDY != 0, ready);
        if ready {
            return since(mcu, start);
        }
        pass(mcu, 1);
    }
    panic!("the voltage does not rise");
}

/// DS14216 rev 5 table 76: tVOST, the typical and the longest, from one range
/// to another, by regulator. It has no time from range 4 to range 2 or from
/// range 3 to range 1.
#[test]
fn a_faster_range_is_ready_after_tvost() {
    for (from, to, ldo, smps) in [
        (4, 3, [19, 21], [25, 38]),
        (3, 2, [13, 15], [13, 23]),
        (2, 1, [12, 14], [12, 17]),
        (4, 1, [42, 47], [48, 76]),
    ] {
        for (index, param) in [Param::Typical, Param::Maximum].into_iter().enumerate() {
            let mut mcu = with(param);
            let time = rise(&mut mcu, from, to);
            assert!(time.abs_diff(ldo[index]) <= 1, "{from} {to} LDO: {time}");
            let mut mcu = with(param);
            on_smps(&mut mcu);
            let time = rise(&mut mcu, from, to);
            assert!(time.abs_diff(smps[index]) <= 1, "{from} {to} SMPS: {time}");
        }
    }
}

/// RM0456 rev 7 section 10.10.4: VOSRDY says "voltage level >= VOS selected
/// level", which it is as the voltage falls.
#[test]
fn a_slower_range_is_ready_at_once() {
    let mut mcu = chip();
    enter(&mut mcu, 1);
    write(&mut mcu, reg::VOSR, vos(3)).unwrap();
    assert_eq!(read(&mut mcu, reg::VOSR), vos(3) | VOSRDY);
    assert_eq!(read(&mut mcu, reg::SVMSR), vos(3) | ACTVOSRDY);
}

/// RM0456 rev 7 section 10.5.4: the software has to "wait until the VOSRDY flag
/// is set" before it raises the frequency. Table 54: 48 MHz needs range 3 and a
/// wait state. Table 115: range 4 has no MSI at 48 MHz.
#[test]
fn the_msi_runs_at_48_mhz_once_the_voltage_allows_it() {
    let too_fast =
        "the MSI at 48 MHz in voltage range 4, which allows 24 MHz (RM0456 rev 7 table 115)";
    let mut mcu = chip();
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    write(&mut mcu, reg::VOSR, vos(3)).unwrap();
    pass(&mut mcu, 10);
    assert_eq!(mcu.write(RCC_ICSCR1, Size::Word, MSIS_48_MHZ), refusal("RCC", too_fast));
    let mut mcu = chip();
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    enter(&mut mcu, 3);
    mcu.write(RCC_ICSCR1, Size::Word, MSIS_48_MHZ).unwrap();
}

/// RM0456 rev 7 section 10.5.4: before the range is lowered, "reduce the system
/// frequency to a value lower than range L maximum frequency".
#[test]
fn a_range_too_slow_for_the_clocks_is_refused() {
    let mut mcu = chip();
    enter(&mut mcu, 1);
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    mcu.write(RCC_ICSCR1, Size::Word, MSIS_48_MHZ).unwrap();
    write(&mut mcu, reg::VOSR, vos(3)).unwrap();
    let too_fast =
        "the MSI at 48 MHz in voltage range 4, which allows 24 MHz (RM0456 rev 7 table 115)";
    assert_eq!(write(&mut mcu, reg::VOSR, vos(4)), refusal("PWR", too_fast));

    // Without a wait state, range 1 has 32 MHz, and range 4 has 12 (table 54).
    let mut mcu = chip();
    enter(&mut mcu, 1);
    mcu.write(RCC_CR, Size::Word, 0x35 | 1 << 8).unwrap();
    pass(&mut mcu, 10);
    mcu.write(RCC + 0x1C, Size::Word, 1).unwrap();
    assert_eq!(write(&mut mcu, reg::VOSR, vos(4)), refusal("PWR", TOO_FAST));
    mcu.write(RCC + 0x1C, Size::Word, 0).unwrap();
    write(&mut mcu, reg::VOSR, vos(4)).unwrap();
    mcu.write(RCC_ICSCR1, Size::Word, MSIS_4_MHZ).unwrap();
}

/// DS14216 rev 5 table 76: tLDO and tSMPS, "time to REGS change in PWR_SVMSR",
/// the typical and the longest, in ranges 1 to 4.
#[test]
fn regs_follows_regsel_once_the_regulator_has_changed() {
    let change = |mcu: &mut Standalone, regsel: u32| {
        let start = mcu.sim.now();
        write(mcu, reg::CR3, regsel).unwrap();
        assert_eq!(read(mcu, reg::CR3), regsel);
        for _ in 0..100 {
            if read(mcu, reg::SVMSR) & REGS == regsel {
                return since(mcu, start);
            }
            pass(mcu, 1);
        }
        panic!("the regulator does not change");
    };
    for (range, smps, ldo) in [
        (1, [16, 19], [14, 16]),
        (2, [16, 19], [14, 18]),
        (3, [17, 20], [15, 17]),
        (4, [14, 16], [16, 20]),
    ] {
        for (index, param) in [Param::Typical, Param::Maximum].into_iter().enumerate() {
            let mut mcu = with(param);
            enter(&mut mcu, range);
            let time = change(&mut mcu, REGSEL);
            assert!(time.abs_diff(smps[index]) <= 1, "SMPS, range {range}: {time}");
            let time = change(&mut mcu, 0);
            assert!(time.abs_diff(ldo[index]) <= 1, "LDO, range {range}: {time}");
        }
    }
}

#[test]
fn a_change_during_another_is_refused() {
    let range = "another voltage range while the voltage or the regulator still changes";
    let regulator = "another regulator while the voltage or the regulator still changes";
    let mut mcu = chip();
    write(&mut mcu, reg::VOSR, vos(1)).unwrap();
    // The same range again is no change.
    write(&mut mcu, reg::VOSR, vos(1)).unwrap();
    assert_eq!(write(&mut mcu, reg::VOSR, vos(2)), refusal("PWR", range));
    let mut mcu = chip();
    write(&mut mcu, reg::VOSR, vos(1)).unwrap();
    assert_eq!(write(&mut mcu, reg::CR3, REGSEL), refusal("PWR", regulator));
    let mut mcu = chip();
    write(&mut mcu, reg::CR3, REGSEL).unwrap();
    assert_eq!(write(&mut mcu, reg::CR3, 0), refusal("PWR", regulator));
    let mut mcu = chip();
    write(&mut mcu, reg::CR3, REGSEL).unwrap();
    assert_eq!(write(&mut mcu, reg::VOSR, vos(1)), refusal("PWR", range));
}

/// RM0456 rev 7 section 10.10.11: DBP "must be set to enable the write access"
/// to the backup domain, where RCC_BDCR is.
#[test]
fn dbp_lets_writes_through_to_the_backup_domain() {
    let mut mcu = chip();
    let lsion = 1 << 26;
    mcu.write(RCC_BDCR, Size::Word, lsion).unwrap();
    assert_eq!(mcu.read(RCC_BDCR, Size::Word), Ok(0));
    write(&mut mcu, reg::DBPR, DBP).unwrap();
    assert_eq!(read(&mut mcu, reg::DBPR), DBP);
    mcu.write(RCC_BDCR, Size::Word, lsion).unwrap();
    assert_eq!(mcu.read(RCC_BDCR, Size::Word), Ok(lsion));
}

/// RM0456 rev 7 sections 10.10.1, 10.10.3, 10.10.4 and 10.10.11. Section
/// 10.5.2: "after reset, the regulator is the LDO, in range 4".
#[test]
fn a_reset_puts_the_registers_back() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR1, LPMS | RRSB | ULPMEN).unwrap();
    assert_eq!(read(&mut mcu, reg::CR1), LPMS | RRSB | ULPMEN);
    on_smps(&mut mcu);
    enter(&mut mcu, 1);
    write(&mut mcu, reg::DBPR, DBP).unwrap();
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    for register in REGISTERS {
        assert_eq!(Some(read(&mut mcu, register.offset)), register.reset, "{}", register.name);
    }
}

/// RM0456 rev 7 sections 10.10.13 to 10.10.16: only a secure access may write
/// PWR_SECCFGR and SPRIV, PWR_SVMSR is read-only, and CSSF clears flags that no
/// low-power mode has set.
#[test]
fn some_writes_change_nothing() {
    let mut mcu = chip();
    for (offset, value) in [
        (reg::SECCFGR, 0xF0FF),
        (reg::PRIVCFGR, SPRIV),
        (reg::SVMSR, REGS),
        (reg::SR, CSSF),
        (reg::VOSR, BOOSTRDY),
    ] {
        let before = read(&mut mcu, offset);
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), before);
    }
}

/// RM0456 rev 7 section 10.10.5: ASV and USV are "used to validate" VDDA and
/// VDDUSB, and are clear after reset.
#[test]
fn asv_and_usv_are_kept_until_a_reset() {
    let mut mcu = chip();
    write(&mut mcu, reg::SVMCR, ASV | IO2SV | USV).unwrap();
    assert_eq!(read(&mut mcu, reg::SVMCR), 0x7000_0000);
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    assert_eq!(read(&mut mcu, reg::SVMCR), 0);
}

/// RM0456 rev 7 section 10.10.16: a ready flag is set while its supply is
/// "equal or above the threshold", for which DS14216 rev 5 table 35 has 1.15 to
/// 1.28 V (VUVM), 1.58 to 1.75 V (VAVM1) and 1.73 to 1.95 V (VAVM2). Embassy
/// waits for VDDA1RDY as it starts.
#[test]
fn a_monitor_says_whether_its_supply_is_there() {
    let mut mcu = chip();
    let monitors = UVMEN | AVM1EN | AVM2EN;
    let ready = |mcu: &mut Standalone| read(mcu, reg::SVMSR) & (monitors | IO2VMEN);
    mcu.volts_set(3.3);
    pass(&mut mcu, 1);
    assert_eq!(ready(&mut mcu), 0);
    for enabled in [UVMEN, AVM1EN, AVM2EN, monitors] {
        write(&mut mcu, reg::SVMCR, enabled).unwrap();
        assert_eq!(read(&mut mcu, reg::SVMCR), enabled);
        assert_eq!(ready(&mut mcu), enabled);
    }
    write(&mut mcu, reg::SVMCR, 0).unwrap();
    assert_eq!(ready(&mut mcu), 0);
}

/// The limits of the thresholds, on a board that gives VDDA apart from VDD.
#[test]
fn a_monitor_of_vdda_follows_its_threshold() {
    let limits = |least, most| {
        format!("VDDA within the limits of {least}, {most} V, as its monitor is read")
    };
    for (enabled, mv, expected) in [
        (AVM1EN, 1_570, Ok(0)),
        (AVM1EN, 1_590, Err(limits("VAVM1", "1.58 to 1.75"))),
        (AVM1EN, 1_740, Err(limits("VAVM1", "1.58 to 1.75"))),
        (AVM1EN, 1_760, Ok(AVM1EN)),
        (AVM2EN, 1_720, Ok(0)),
        (AVM2EN, 1_740, Err(limits("VAVM2", "1.73 to 1.95"))),
        (AVM2EN, 1_940, Err(limits("VAVM2", "1.73 to 1.95"))),
        (AVM2EN, 1_960, Ok(AVM2EN)),
    ] {
        // Pin 13 of the LQFP64 is VDDA.
        let config = Config::new(device()).params(Param::Typical).skip_start_up();
        let mut mcu = Standalone::wired(config, |sim, rails, chip| {
            let vdda = sim.net_add("VDDA");
            sim.source_add(vdda, rails.gnd, f64::from(mv) / 1000.0);
            chip.supply("13", vdda)
        })
        .unwrap();
        mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
        mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
        write(&mut mcu, reg::SVMCR, enabled).unwrap();
        let status = mcu.read(PWR + reg::SVMSR, Size::Word);
        match expected {
            Ok(ready) => assert_eq!(status.unwrap() & (0b1111 << 24), ready, "{mv} mV"),
            Err(what) => {
                let fault = status.unwrap_err().to_string();
                assert!(fault.contains(&what), "{mv} mV: {fault}");
            }
        }
    }
}

#[test]
fn what_pwr_does_not_model_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, 1 << 8, "switching off the power of an SRAM (PWR_CR1 SRAM1PD to SRAM4PD)"),
        (reg::CR1, 1 << 11, "switching off the power of an SRAM (PWR_CR1 SRAM1PD to SRAM4PD)"),
        (reg::CR1, 1 << 10, "setting a reserved bit of PWR_CR1"),
        (reg::CR2, 1 << 8, "the ICACHE's SRAM switched off in Stop mode (PWR_CR2 ICRAMPDS)"),
        (reg::CR2, 1 << 3, "setting a reserved bit of PWR_CR2"),
        (reg::CR2, 1 << 7, "setting a reserved bit of PWR_CR2"),
        (reg::CR2, 1 << 10, "setting a reserved bit of PWR_CR2"),
        (reg::CR2, 1 << 15, "setting a reserved bit of PWR_CR2"),
        (reg::CR3, 1, "setting a reserved bit of PWR_CR3"),
        (reg::VOSR, BOOSTEN, "the booster in voltage range 3 or 4 (PWR_VOSR BOOSTEN)"),
        (reg::VOSR, 1 << 19, "setting a reserved bit of PWR_VOSR"),
        (reg::SVMCR, 1 << 4, "the PVD (PWR_SVMCR PVDE and PVDLS)"),
        (reg::SVMCR, IO2VMEN, "the monitor of VDDIO2, which the LQFP64 does not have (IO2VMEN)"),
        (reg::SVMCR, 1 << 31, "setting a reserved bit of PWR_SVMCR"),
        (reg::BDCR1, 1 << 4, "the monitoring of the backup domain (PWR_BDCR1 MONEN)"),
        (reg::BDCR1, 1 << 1, "setting a reserved bit of PWR_BDCR1"),
        (reg::BDCR2, 1 << 0, "charging the battery on VBAT (PWR_BDCR2 VBE and VBRS)"),
        (reg::BDCR2, 1 << 1, "charging the battery on VBAT (PWR_BDCR2 VBE and VBRS)"),
        (reg::BDCR2, 1 << 2, "setting a reserved bit of PWR_BDCR2"),
        (reg::DBPR, 2, "setting a reserved bit of PWR_DBPR"),
        (reg::PRIVCFGR, NSPRIV, "privileged access only to PWR (PWR_PRIVCFGR NSPRIV)"),
        (reg::PRIVCFGR, 4, "setting a reserved bit of PWR_PRIVCFGR"),
        (reg::SR, 8, "setting a reserved bit of PWR_SR"),
    ] {
        assert_eq!(write(&mut chip(), offset, value), refusal("PWR", what));
    }
    let narrow = "a byte or half-word access to PWR, of which RM0456 says nothing";
    assert_eq!(chip().read(PWR, Size::Byte), refusal("PWR", narrow));
}

/// PWR_BDCR1 keeps BREN over a system reset, and a backup domain reset clears
/// it, as does a power-on reset.
///
/// RM0456 rev 7 section 10.10.9: "Backup domain reset value: 0x0000 0000" and
/// "System reset: not affected". The manual has DBP protect the register.
/// ES0587 rev 6 section 2.2.8 has it that DBP does not.
#[test]
fn bren_is_in_the_backup_domain_and_dbp_does_not_protect_it() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, reg::DBPR), 0);
    write(&mut mcu, reg::BDCR1, BREN).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR1), BREN);
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR1), BREN);

    write(&mut mcu, reg::DBPR, DBP).unwrap();
    mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR1), 0);
    let held = "setting PWR_BDCR1's BREN while RCC_BDCR's BDRST holds it in reset";
    assert_eq!(write(&mut mcu, reg::BDCR1, BREN), refusal("PWR", held));
    mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    write(&mut mcu, reg::BDCR1, BREN).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR1), BREN);
    mcu.reset(Reset::PowerOn).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR1), 0);
}

/// RM0456 rev 7 section 10.10.9: BREN "can be written only when the regulator
/// is LDO".
#[test]
fn bren_changes_on_the_ldo_only() {
    let mut mcu = chip();
    let smps = "a change of PWR_BDCR1's BREN on the SMPS, which takes one on the LDO only \
                (RM0456 rev 7 section 10.10.9)";
    write(&mut mcu, reg::BDCR1, BREN).unwrap();
    write(&mut mcu, reg::CR3, REGSEL).unwrap();
    pass(&mut mcu, 100);
    write(&mut mcu, reg::BDCR1, BREN).unwrap();
    assert_eq!(write(&mut mcu, reg::BDCR1, 0), refusal("PWR", smps));
    write(&mut mcu, reg::CR3, 0).unwrap();
    pass(&mut mcu, 100);
    write(&mut mcu, reg::BDCR1, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR1), 0);
}

/// PWR_CR2 keeps the bits of the SRAMs of peripherals without a model too, and
/// a reset clears it.
///
/// RM0456 rev 7 section 10.10.2: "Reset value: 0x0000 0000".
#[test]
fn a_reset_clears_pwr_cr2() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR2, 0x7A77).unwrap();
    assert_eq!(read(&mut mcu, reg::CR2), 0x7A77);
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    assert_eq!(read(&mut mcu, reg::CR2), 0);
}
