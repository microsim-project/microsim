//! Tests of the STM32U545 with TrustZone on.
//!
//! RM is RM0456 rev 7.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32u545::{Config, Standalone, device};
use crate::{CoreConfig, flash};

/// The program loops at `main`. The stubs after it load, store and set
/// CONTROL.
const PROGRAM: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        b .
        nop
        ldr r2, [r0]
        b .
        str r1, [r0]
        b .
        msr control, r1
        b .
    "
);
/// Where the stubs are in the secure alias of the flash.
const LOAD: u32 = 0x0C00_000C;
const STORE: u32 = 0x0C00_0010;
const CONTROL: u32 = 0x0C00_0014;
/// What r2 holds before a load.
const UNTOUCHED: u32 = 0xBAD0_BAD0;

struct Bench {
    mcu: Standalone,
}

impl Bench {
    fn of(config: Config) -> Bench {
        let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
        mcu.load(&elf_parse(PROGRAM, EM_ARM).unwrap()).unwrap();
        Bench { mcu }
    }

    /// A chip with TrustZone on.
    fn new() -> Bench {
        Bench::of(with_trustzone())
    }

    fn run(&mut self, pc: u32, r0: u32, r1: u32) -> Result<(), String> {
        let cpu = &mut self.mcu.cpu;
        (cpu.pc, cpu.r[0], cpu.r[1], cpu.r[2]) = (pc, r0, r1, UNTOUCHED);
        let later = self.mcu.now() + Time::from_us(5);
        self.mcu.advance_to(later).map(|_| ()).map_err(|fault| fault.to_string())
    }

    fn try_load(&mut self, addr: u32) -> Result<u32, String> {
        self.run(LOAD, addr, 0).map(|()| self.mcu.cpu.r[2])
    }

    fn try_store(&mut self, addr: u32, value: u32) -> Result<(), String> {
        self.run(STORE, addr, value)
    }

    #[track_caller]
    fn load(&mut self, addr: u32) -> u32 {
        self.try_load(addr).unwrap()
    }

    #[track_caller]
    fn store(&mut self, addr: u32, value: u32) {
        self.try_store(addr, value).unwrap();
    }

    /// Have the SAU say that `first..=last` is Non-secure.
    fn non_secure(&mut self, first: u32, last: u32) {
        self.store(0xE000_EDD8, 0);
        self.store(0xE000_EDDC, first);
        self.store(0xE000_EDE0, last & !0x1F | 1);
        self.store(0xE000_EDD0, 1);
    }

    /// Set RCC_AHB1ENR's BKPSRAMEN, RCC_AHB3ENR's PWREN and PWR_DBPR's DBP.
    fn backup_sram_enable(&mut self) {
        for (offset, bit) in [(0x88, 28), (0x94, 2)] {
            let old = self.mcu.read(0x4602_0C00 + offset, Size::Word).unwrap();
            self.mcu.write(0x4602_0C00 + offset, Size::Word, old | 1 << bit).unwrap();
        }
        self.mcu.write(0x4602_0828, Size::Word, 1).unwrap();
    }

    fn unprivileged(&mut self) {
        self.run(CONTROL, 0, 1).unwrap();
    }
}

fn with_trustzone() -> Config {
    Config::new(device()).option("TZEN", 1)
}

// ---- the core ----

/// RM section 2.2.1: "Cortex-M33 is in secure state after reset". Section 2.2:
/// "Up to eight SAU configurable regions are available". Table 26: it boots
/// from SECBOOTADD0, which is 0x0C00_0000 as shipped.
#[test]
fn the_core_starts_secure_at_the_secure_boot_address() {
    let mut b = Bench::new();
    assert_eq!(b.load(0xE000_ED08), 0x0C00_0000, "VTOR");
    assert_eq!(b.load(0xE000_EDD4), 8, "SAU_TYPE");
    b.store(0xE002_ED08, 0x0800_0400);
    assert_eq!(b.load(0xE002_ED08), 0x0800_0400, "VTOR_NS");
    let CoreConfig::Armv8m(shipped) = device().core else { panic!("not an ARMv8-M core") };
    // BOOT_LOCK is not part of the address.
    let there = core(shipped, 0x0C04_207F);
    assert_eq!(there.init_vtor, 0x0C04_2000);
}

/// With TZEN at 0, as shipped, the core has no Secure state.
#[test]
fn the_core_has_no_secure_state_without_tzen() {
    let config = Config::new(device());
    assert!(!is_on(device(), &config.options));
    assert!(is_on(device(), &with_trustzone().options));
    let mut b = Bench::of(config);
    b.run(0x0800_000C, 0xE000_EDD0, 0).unwrap_err();
    let mut b = Bench::of(Config::new(device()));
    b.run(0x0800_000C, 0xE000_ED08, 0).unwrap();
    assert_eq!(b.mcu.cpu.r[2], 0x0800_0000, "VTOR");
}

/// The core loads its vectors from another secure page than the first.
#[test]
fn the_core_starts_where_secbootadd0_says() {
    let config = with_trustzone().option("SECBOOTADD0", 0x0C00_2000 >> 7);
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    let vectors = [0x2000_1000u32, 0x0C00_2009, 0xBF00_E7FE];
    let data = vectors.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[microsim_loader::Segment { addr: 0x0C00_2000, data }]).unwrap();
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.pc, 0x0C00_2008);
}

/// RM table 3: the aliases of the flash, the SRAMs and the peripherals are NSC,
/// and all else is Nonsecure.
#[test]
fn the_idau_has_the_secure_aliases_as_non_secure_callable() {
    for (first, last, attribute) in [
        (0x0000_0000, 0x0BFF_FFFF, Attribute::NonSecure),
        (0x0C00_0000, 0x0FFF_FFFF, Attribute::NonSecureCallable),
        (0x1000_0000, 0x2FFF_FFFF, Attribute::NonSecure),
        (0x3000_0000, 0x3FFF_FFFF, Attribute::NonSecureCallable),
        (0x4000_0000, 0x4FFF_FFFF, Attribute::NonSecure),
        (0x5000_0000, 0x5FFF_FFFF, Attribute::NonSecureCallable),
        (0x6000_0000, 0xDFFF_FFFF, Attribute::NonSecure),
    ] {
        assert_eq!(idau(first), Idau { attribute, region: None }, "{first:#x}");
        assert_eq!(idau(last), Idau { attribute, region: None }, "{last:#x}");
    }
}

/// RM figure 3: each alias has a place outside it, and back.
#[test]
fn an_alias_shows_the_address_it_was_made_of() {
    for (addr, secure) in [
        (0x0800_0000, 0x0C00_0000),
        (0x0BFF_FFFF, 0x0FFF_FFFF),
        (0x2000_0000, 0x3000_0000),
        (0x2FFF_FFFF, 0x3FFF_FFFF),
        (0x4000_0000, 0x5000_0000),
        (0x4FFF_FFFF, 0x5FFF_FFFF),
    ] {
        assert_eq!((alias(addr), canonical(secure)), (Some(secure), addr));
        assert_eq!((alias(secure), canonical(addr)), (None, addr));
    }
    for addr in [0x07FF_FFFF, 0x1000_0000, 0x1FFF_FFFF, 0x6000_0000, 0xE000_0000] {
        assert_eq!((alias(addr), canonical(addr)), (None, addr));
    }
}

// ---- the aliases ----

/// RM table 6 and figure 3: SRAM1 at 0x3000_0000 and SRAM2 behind it, both at
/// 0x0E00_0000 on the C-bus, SRAM4 at 0x3800_0000, the backup SRAM at
/// 0x5003_6400, and the RAMs of the FDCAN and the USB.
#[test]
fn the_memories_are_at_their_secure_aliases_too() {
    let mut b = Bench::new();
    b.backup_sram_enable();
    for (value, places) in (1..).zip([
        vec![0x2000_0100, 0x3000_0100, 0x0A00_0100, 0x0E00_0100],
        vec![0x2001_0000, 0x3001_0000, 0x0A01_0000, 0x0E01_0000],
        vec![0x2002_FFFC, 0x3002_FFFC, 0x0A02_FFFC, 0x0E02_FFFC],
        vec![0x2003_0000, 0x3003_0000, 0x0A03_0000, 0x0E03_0000],
        vec![0x2003_FFFC, 0x3003_FFFC, 0x0A03_FFFC, 0x0E03_FFFC],
        vec![0x2800_3FFC, 0x3800_3FFC],
        vec![0x4003_6400, 0x5003_6400],
    ]) {
        for &written in &places {
            b.store(written, value << 8 | written >> 24);
            for &read in &places {
                assert_eq!(b.load(read), value << 8 | written >> 24, "{written:#x} {read:#x}");
            }
        }
    }
    for addr in [0x3004_0000, 0x3800_4000, 0x0E04_0000, 0x0C08_0000] {
        let error = b.try_load(addr).unwrap_err();
        assert!(error.contains(&format!("{addr:#x}")), "{error}");
    }
}

/// RM table 51: the system memory and the RSS have no model.
#[test]
fn the_system_memory_and_the_rss_fault_by_name() {
    for (addr, what) in [(0x0BF9_0000, "bootloader"), (0x0FF8_0000, "RSS"), (0x0FF8_7FFC, "RSS")] {
        let error = Bench::new().try_load(addr).unwrap_err();
        assert!(error.contains(what), "{error}");
    }
}

/// RM table 6: every peripheral is at 0x1000_0000 above its address too. One
/// that is securable is not secure after a reset (section 2.2.1).
#[test]
fn the_peripherals_are_at_their_secure_aliases_too() {
    let mut b = Bench::new();
    // TIM2EN and TIM3EN in RCC_APB1ENR1, ADC12EN in RCC_AHB2ENR1.
    b.store(0x5602_0C9C, 0b11);
    b.store(0x5602_0C8C, 1 << 30 | 1 << 10);
    let (psc, ccr) = (0x4000_0028, 0x4202_8308);
    b.store(psc + OFFSET, 77);
    assert_eq!([b.load(psc), b.load(psc + OFFSET)], [77; 2]);
    // The common registers of the ADC, which are the model's of ADC1.
    b.store(ccr + OFFSET, 1 << 22);
    assert_eq!([b.load(ccr), b.load(ccr + OFFSET)], [1 << 22; 2]);
    b.non_secure(0x4000_0000, 0x4FFF_FFFF);
    b.store(psc, 78);
    assert_eq!([b.load(psc), b.load(psc + OFFSET)], [78; 2]);
    b.unprivileged();
    b.store(psc, 79);
    assert_eq!([b.load(psc), b.load(psc + OFFSET)], [79; 2]);
}

/// Every peripheral of the chip answers at its alias as it does at its address,
/// also those that share the model of another.
#[test]
fn every_peripheral_has_its_alias() {
    let mut b = Bench::new();
    for peripheral in &device().peripherals {
        for &(first, _) in &peripheral.blocks {
            let Some(secure) = alias(first) else { continue };
            let what = |result: Result<u32, _>| {
                result.map_err(|fault: microsim_core::Fault| fault.to_string())
            };
            let [at, there] = [first, secure].map(|addr| what(b.mcu.read(addr, Size::Word)));
            assert_eq!(at, there, "{}", peripheral.name);
        }
    }
}

// ---- who may reach what ----

/// RM table 5 and section 2.2.2: the peripherals that are TrustZone-aware have
/// rules of their own, which have no model. A Secure and privileged access
/// reaches them.
#[test]
fn a_trustzone_aware_peripheral_takes_trusted_accesses_alone() {
    let what = "a Non-secure or unprivileged access to a TrustZone-aware peripheral";
    // RCC_CR, PWR_VOSR, GPIOA_MODER, EXTI_RTSR1 and SYSCFG_CFGR1.
    // RCC's bits for PWR and SYSCFG are set before.
    let registers = [0x4602_0C00, 0x4602_080C, 0x4202_0000, 0x4602_2000, 0x4600_0404];
    for register in registers {
        let bench = || {
            let mut b = Bench::new();
            b.store(0x4602_0C94, 1 << 31 | 1 << 2);
            b.store(0x4602_0CA8, 1 << 1);
            b.store(0x4602_0C8C, 1 << 30 | 1);
            b
        };
        let mut b = bench();
        let value = b.load(register + OFFSET);
        assert_eq!(b.load(register), value, "{register:#x}");
        b.store(register + OFFSET, value);
        b.non_secure(0x4000_0000, 0x4FFF_FFFF);
        assert_eq!(b.load(register + OFFSET), value);
        assert!(b.try_load(register).unwrap_err().contains(what));
        let mut b = bench();
        b.non_secure(0x4000_0000, 0x4FFF_FFFF);
        assert!(b.try_store(register, value).unwrap_err().contains(what));
        let mut b = bench();
        b.unprivileged();
        assert!(b.try_load(register + OFFSET).unwrap_err().contains(what));
    }
}

/// RM table 4: the TZSC says whether the registers of the ICACHE and DCACHE1
/// are secure, which they are not after a reset.
#[test]
fn the_registers_of_the_caches_are_not_secure_after_a_reset() {
    let mut b = Bench::new();
    // RCC_AHB1ENR's DCACHE1EN.
    let enabled = b.load(0x4602_0C88);
    b.store(0x4602_0C88, enabled | 1 << 30);
    b.non_secure(0x4000_0000, 0x4FFF_FFFF);
    for register in [0x4003_0400, 0x4003_1400] {
        assert_eq!(b.load(register), b.load(register + OFFSET), "{register:#x}");
    }
}

/// The registers that say what of such a peripheral is secure or privileged
/// have no model with TrustZone on. Those next to them do.
#[test]
fn the_registers_about_rights_fault_by_name() {
    let what = "a register that says what is secure or privileged, with TrustZone on";
    // RCC_SECCFGR and RCC_PRIVCFGR, GPIOA_SECCFGR, EXTI_SECCFGR1 and
    // EXTI_PRIVCFGR1, SYSCFG_SECCFGR and SYSCFG_CSLCKR.
    for register in
        [0x4602_0D10, 0x4602_0D14, 0x4202_0030, 0x4602_2014, 0x4602_2018, 0x4600_0400, 0x4600_0410]
    {
        let mut b = Bench::new();
        for addr in [register, register + OFFSET] {
            let error = b.mcu.read(addr, Size::Word).unwrap_err().to_string();
            assert!(error.contains(what), "{error}");
            let error = b.mcu.write(addr, Size::Word, 0).unwrap_err().to_string();
            assert!(error.contains(what), "{error}");
        }
        let mut off = Bench::of(Config::new(device()));
        for (offset, value) in [(0x8C, 1 << 30 | 1), (0xA8, 1 << 1)] {
            off.mcu.write(0x4602_0C00 + offset, Size::Word, value).unwrap();
        }
        assert_eq!(off.mcu.read(register, Size::Word).map_err(|e| e.to_string()), Ok(0));
    }
}

/// What makes accesses of its own, or has a memory behind it, needs the GTZC.
#[test]
fn a_peripheral_that_needs_the_gtzc_faults_by_name() {
    for (register, what) in [
        (0x4002_0000, "a DMA with TrustZone on"),
        (0x4602_5000, "a DMA with TrustZone on"),
        (0x420C_8000, "SDMMC1 with TrustZone on"),
        (0x420D_1400, "OCTOSPI1 with TrustZone on"),
    ] {
        for addr in [register, register + OFFSET] {
            let mut b = Bench::new();
            assert!(b.try_load(addr).unwrap_err().contains(what), "{addr:#x}");
            assert!(b.try_store(addr, 0).unwrap_err().contains(what), "{addr:#x}");
        }
    }
}

/// RM section 5.4.6: after a reset the SRAMs, with the backup SRAM, are "secure
/// and privileged by default". The GTZC, which can change that, has no model.
#[test]
fn the_srams_take_trusted_accesses_alone() {
    let what = "access to an SRAM, which the GTZC has to permit";
    for addr in
        [0x2000_0100, 0x2002_FFFC, 0x2003_0000, 0x2003_FFFC, 0x0A00_0100, 0x2800_0000, 0x4003_6400]
    {
        let mut b = Bench::new();
        b.backup_sram_enable();
        b.store(addr, 5);
        b.non_secure(0x0A00_0000, 0x4FFF_FFFF);
        let secure = alias(addr).unwrap();
        assert_eq!(b.load(secure), 5, "{secure:#x}");
        let error = b.try_load(addr).unwrap_err();
        assert!(error.contains(what), "{error}");
        assert!(b.try_store(addr, 6).unwrap_err().contains(what));
        assert_eq!(b.load(secure), 5);
        b.unprivileged();
        assert!(b.try_load(secure).unwrap_err().contains(what), "{secure:#x}");
        assert!(b.try_store(secure, 6).unwrap_err().contains(what));
    }
}

/// The same goes for a fetch. SRAM4 is not on the C-bus (RM section 2.3.3).
#[test]
fn the_srams_run_trusted_code_alone() {
    let mut b = Bench::new();
    b.mcu.write(0x2000_0100, Size::Half, 0xE7FE).unwrap();
    b.run(0x3000_0100, 0, 0).unwrap();
    b.unprivileged();
    let error = b.run(0x3000_0100, 0, 0).unwrap_err();
    assert!(error.contains("a fetch from memory that refuses code"), "{error}");
    let error = Bench::new().try_load(0x1200_0000).unwrap_err();
    assert!(error.contains("0x12000000"), "{error}");
}

/// With its ECC on, SRAM2 is a model of its own, which takes the same accesses.
#[test]
fn sram2_with_ecc_takes_trusted_accesses_alone() {
    let mut b = Bench::of(with_trustzone().option("SRAM2_ECC", 0));
    for addr in [0x3003_0000, 0x0E03_0000] {
        b.store(addr, 5);
        assert_eq!([b.load(addr), b.load(canonical(addr))], [5; 2]);
    }
    b.non_secure(0x0A00_0000, 0x2FFF_FFFF);
    assert_eq!(b.load(0x3003_0000), 5);
    for addr in [0x2003_0000, 0x0A03_0000] {
        assert!(b.try_load(addr).is_err(), "{addr:#x}");
        assert!(b.try_store(addr, 0).is_err(), "{addr:#x}");
    }
    b.unprivileged();
    assert!(b.try_load(0x3003_0000).is_err());
}

/// The rules hold after a reset too.
#[test]
fn a_reset_leaves_the_srams_secure() {
    let mut b = Bench::new();
    b.mcu.reset(Reset::Software).unwrap();
    b.mcu.advance_to(b.mcu.now() + Time::from_ms(2)).unwrap();
    b.non_secure(0x2000_0000, 0x2FFF_FFFF);
    assert!(b.try_load(0x2000_0100).is_err());
    assert_eq!(b.mcu.read(0x5002_2000 + flash::u5::reg::SECCR, Size::Word), Ok(1 << 31));
}
