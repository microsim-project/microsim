//! Tests of RCC, PWR, SYSCFG, EXTI and the GPIO ports with TrustZone on, on a
//! whole STM32U545.
//!
//! The core makes Secure accesses at the secure aliases and Non-secure ones
//! outside them. `poke` and `peek` are a debugger's, which are Secure and
//! privileged.
//!
//! RM is RM0456 rev 7.

use microsim_core::Lines;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Level};

use super::aware::Aware;
use super::tests::Bench;
use super::*;
use crate::gtzc::tests::SECURABLE;
use crate::gtzc::{
    EXTI as EXTI_SOURCE, OTFDEC1 as OTFDEC1_SOURCE, PWR as PWR_SOURCE, RCC as RCC_SOURCE,
};
use crate::saes;
use crate::stm32u545::{Config, device};

pub const RCC: u32 = 0x4602_0C00;
const PWR: u32 = 0x4602_0800;
const SYSCFG: u32 = 0x4600_0400;
const EXTI: u32 = 0x4602_2000;
const GPIOA: u32 = 0x4202_0000;
const GPIOB: u32 = 0x4202_0400;
const GPIOH: u32 = 0x4202_1C00;
pub const TZSC1: u32 = 0x4003_2400;
const TZSC2: u32 = 0x4602_3000;

/// The registers of RCC.
const CR: u32 = 0x00;
const CFGR1: u32 = 0x1C;
const CFGR2: u32 = 0x20;
const CIER: u32 = 0x50;
const CIFR: u32 = 0x54;
const CICR: u32 = 0x58;
const AHB2ENR1: u32 = 0x8C;
const RCC_SECCFGR: u32 = 0x110;
const RCC_PRIVCFGR: u32 = 0x114;
/// Those of PWR.
const PWR_SECCFGR: u32 = 0x30;
const PWR_PRIVCFGR: u32 = 0x34;
/// Those of a port.
const MODER: u32 = 0x00;
const PUPDR: u32 = 0x0C;
const IDR: u32 = 0x10;
const ODR: u32 = 0x14;
const BSRR: u32 = 0x18;
const AFRL: u32 = 0x20;
const BRR: u32 = 0x28;
const GPIO_SECCFGR: u32 = 0x30;
/// Those of EXTI.
const RTSR1: u32 = 0x00;
const SWIER1: u32 = 0x08;
const RPR1: u32 = 0x0C;
const SECCFGR1: u32 = 0x14;
const PRIVCFGR1: u32 = 0x18;
const EXTICR1: u32 = 0x60;
const LOCKR: u32 = 0x70;
const IMR1: u32 = 0x80;

pub const NON_SECURE: Rights = Rights { secure: false, privileged: true };
pub const SECURE_USER: Rights = Rights { secure: true, privileged: false };
pub const USER: Rights = Rights { secure: false, privileged: false };

/// The chip with the clocks of PWR, SYSCFG and the ports A, B and H on. The
/// core runs Secure code, whose accesses are Non-secure outside the secure
/// aliases.
pub fn bench() -> Bench {
    let mut b = Bench::protected();
    clock(&mut b);
    b
}

pub fn clock(b: &mut Bench) {
    for (offset, bits) in [(0x94, 1 << 2), (0xA8, 1 << 1), (AHB2ENR1, 0b1000_0011)] {
        let old = b.peek(RCC + offset);
        b.poke(RCC + offset, old | bits);
    }
}

/// The chip with TrustZone off.
pub fn open() -> Bench {
    let mut b = Bench::of(Config::new(device()));
    clock(&mut b);
    b
}

impl Bench {
    /// The bits of `aware`'s register at `offset` that a write with `rights`
    /// does not reach.
    pub(super) fn hidden(&self, aware: Aware, offset: u32, rights: Rights) -> u32 {
        aware.hidden(offset, false, rights, self.mcu.chip.shared::<Shared>())
    }

    /// The same of a read.
    pub(super) fn unread(&self, aware: Aware, offset: u32, rights: Rights) -> u32 {
        aware.hidden(offset, true, rights, self.mcu.chip.shared::<Shared>())
    }

    pub fn lines(&self) -> Lines {
        *self.mcu.chip.io.interrupts(self.mcu.cycles())
    }

    fn level(&self, pad: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pad).unwrap())
    }

    /// Have PA5 be TIM2_CH1, which is AF1, forced high or low, with every pin
    /// of the port Non-secure: OC1M is 101 or 100, and CC1E set.
    fn timer(&mut self, high: bool) {
        self.poke(RCC + 0x9C, 1);
        self.poke(0x4000_0018, if high { 0x50 } else { 0x40 });
        self.poke(0x4000_0020, 1);
        self.poke(GPIOA + GPIO_SECCFGR, 0);
        self.poke(GPIOA + AFRL, 1 << 20);
        self.poke(GPIOA + MODER, 0xABFF_FBFF);
        self.pass(2);
    }

    pub fn pass(&mut self, us: u64) {
        let later = self.mcu.now() + Time::from_us(us);
        self.mcu.advance_to(later).unwrap();
    }
}

/// Registers, by their offset, with bits of theirs.
type Bits = &'static [(u32, u32)];

// ---- RCC ----

/// The places of the bits of RCC_SECCFGR: RM section 11.8.51.
const HSISEC: u32 = 0;
const HSESEC: u32 = 1;
const MSISEC: u32 = 2;
const LSISEC: u32 = 3;
const LSESEC: u32 = 4;
const SYSCLKSEC: u32 = 5;
const PRESCSEC: u32 = 6;
const PLL1SEC: u32 = 7;
const PLL2SEC: u32 = 8;
const PLL3SEC: u32 = 9;
const ICLKSEC: u32 = 10;
const HSI48SEC: u32 = 11;
const RMVFSEC: u32 = 12;

/// RM table 117, with the places of the fields from RM sections 11.8.1 to
/// 11.8.50.
const TABLE_117: &[(u32, Bits)] = &[
    (HSISEC, &[(0x00, 0x700), (0x10, 0x001F_0FFF), (CIER, 1 << 3)]),
    (HSESEC, &[(0x00, 0x001F_0000), (CIER, 1 << 4 | 1 << 10)]),
    (MSISEC, &[(0x00, 0xFF), (0x08, 0xFFCF_FFFF), (0x0C, 0xF_FFFF), (0xF4, 0xFF00)]),
    (MSISEC, &[(CIER, 1 << 2 | 1 << 11)]),
    (LSISEC, &[(0xF0, 0x1F00_0000), (CIER, 1 << 0)]),
    (LSESEC, &[(0xF0, 0x0300_18FF), (CIER, 1 << 1)]),
    (SYSCLKSEC, &[(0x1C, 0x7F00_003F), (0xE0, 0x00C0_0000)]),
    (PRESCSEC, &[(0x20, 0x77F), (0x24, 0x70)]),
    (PLL1SEC, &[(0x28, 0x7_FF1F), (0x34, 0x7F7F_FFFF), (0x38, 0xFFF8), (0x00, 0x0300_0000)]),
    (PLL1SEC, &[(CIER, 1 << 6)]),
    (PLL2SEC, &[(0x2C, 0x7_0F1F), (0x3C, 0x7F7F_FFFF), (0x40, 0xFFF8), (0x00, 0x0C00_0000)]),
    (PLL2SEC, &[(CIER, 1 << 7)]),
    (PLL3SEC, &[(0x30, 0x7_0F1F), (0x44, 0x7F7F_FFFF), (0x48, 0xFFF8), (0x00, 0x3000_0000)]),
    (PLL3SEC, &[(CIER, 1 << 8)]),
    (ICLKSEC, &[(0xE0, 0x0C00_0000)]),
    (HSI48SEC, &[(0x00, 0x3000), (0x14, 0x1FF), (CIER, 1 << 5)]),
    (RMVFSEC, &[(0xF4, 0x0080_0000)]),
];

/// RM table 117: each bit of RCC_SECCFGR makes these secure, and no others. The
/// bits of RCC_CIFR and RCC_CICR are where RCC_CIER has its.
#[test]
fn rcc_seccfgr_hides_the_bits_of_its_functions() {
    let mut b = bench();
    let offsets = (0..RCC_SECCFGR).step_by(4).filter(|offset| !(0x60..0xE0).contains(offset));
    for function in HSISEC..=RMVFSEC {
        b.poke(RCC + RCC_SECCFGR, 1 << function);
        let rows = TABLE_117.iter().filter(|(of, _)| *of == function);
        let expected: Vec<_> = rows.flat_map(|(_, bits)| bits.iter()).collect();
        for offset in offsets.clone() {
            let at = if matches!(offset, CIFR | CICR) { CIER } else { offset };
            let bits = expected.iter().find(|(of, _)| *of == at).map_or(0, |(_, bits)| *bits);
            let hidden = b.hidden(Aware::Rcc, offset, NON_SECURE);
            // Where all that a register has is secure, so are its reserved
            // bits.
            let hidden = if hidden == u32::MAX { bits } else { hidden };
            assert_eq!(hidden, bits, "RCC_SECCFGR bit {function} at {offset:#x}");
            assert_eq!(b.hidden(Aware::Rcc, offset, SECURE_USER), 0);
        }
    }
}

/// RM section 11.5.1: "Nonsecure read returns 0 and write accesses are ignored.
/// No illegal access event is generated", and "Nonsecure bits: no restriction".
#[test]
fn a_secure_bit_of_rcc_reads_as_zero_and_ignores_writes() {
    let mut b = bench();
    let reset = b.peek(RCC + CR);
    assert_eq!(b.load(RCC + CR), reset);
    b.poke(RCC + RCC_SECCFGR, 1 << MSISEC);
    assert_eq!(b.load(RCC + CR), reset & !0xFF);
    assert_eq!(b.load(RCC + CR + OFFSET), reset);
    // HSION is Non-secure. MSIKON and MSISON keep their values.
    b.store(RCC + CR, 1 << 8);
    b.pass(10);
    assert_eq!(b.peek(RCC + CR), reset | 1 << 8 | 1 << 10);
    // A register of a secure function alone.
    b.poke(RCC + RCC_SECCFGR, 1 << PRESCSEC);
    b.store(RCC + CFGR2, 8);
    assert_eq!(b.peek(RCC + CFGR2), 0);
    b.store(RCC + CFGR2 + OFFSET, 8);
    assert_eq!([b.load(RCC + CFGR2), b.load(RCC + CFGR2 + OFFSET)], [0, 8]);
    // PLL1DIVR, which is not to be written while PLL1 is on (section 11.8.12),
    // with PLL1 on from the MSIS, in voltage range 3.
    b.poke(PWR + 0x0C, 1 << 16);
    b.pass(100);
    b.poke(RCC + 0x34, 0x0F0F_1E3F);
    b.poke(RCC + 0x28, 1 << 16 | 1);
    let cr = b.peek(RCC + CR);
    b.poke(RCC + CR, cr | 1 << 24);
    b.poke(RCC + RCC_SECCFGR, 1 << PLL1SEC);
    b.store(RCC + 0x34, 0);
    assert_eq!(b.load(RCC + 0x34), 0);
    b.assert_quiet();
}

/// RM section 11.5.1: "A nonsecure write access to RCC_SECCFGR is ignored and
/// generates an illegal access event." It "can be read by secure or nonsecure
/// access".
#[test]
fn rcc_seccfgr_is_for_secure_code_to_write() {
    let mut b = bench();
    b.store(RCC + RCC_SECCFGR + OFFSET, 0x1FFF);
    b.assert_quiet();
    assert_eq!(b.load(RCC + RCC_SECCFGR), 0x1FFF);
    b.assert_quiet();
    b.store(RCC + RCC_SECCFGR, 0);
    b.assert_event(RCC_SOURCE);
    assert_eq!(b.load(RCC + RCC_SECCFGR), 0x1FFF);
    // It takes narrow accesses too (section 11.8.51).
    b.mcu.write(RCC + RCC_SECCFGR + 1, Size::Byte, 0x01).unwrap();
    assert_eq!(b.mcu.read(RCC + RCC_SECCFGR, Size::Half).unwrap(), 0x01FF);
    b.poke(RCC + RCC_SECCFGR, 0x1200);
    assert_eq!(b.mcu.read(RCC + RCC_SECCFGR + 1, Size::Byte).unwrap(), 0x12);
    let error = b.try_store(RCC + RCC_SECCFGR + OFFSET, 1 << 13).unwrap_err();
    assert!(error.contains("a reserved bit of RCC_SECCFGR"), "{error}");
}

/// RM sections 11.8.51 and 10.10.13: with TrustZone off, they read 0 and ignore
/// writes, and every bit is Non-secure.
#[test]
fn nothing_of_rcc_and_pwr_is_secure_with_trustzone_off() {
    let mut b = open();
    for register in [RCC + RCC_SECCFGR, PWR + PWR_SECCFGR] {
        b.store(register, u32::MAX);
        assert_eq!(b.load(register), 0);
    }
    for offset in (0..RCC_SECCFGR).step_by(4) {
        assert_eq!(b.hidden(Aware::Rcc, offset, USER), 0, "{offset:#x}");
    }
    // SPRIV too is for Secure code to write, but NSPRIV works.
    for register in [RCC + RCC_PRIVCFGR, PWR + PWR_PRIVCFGR] {
        b.store(register, 0b11);
        assert_eq!(b.load(register), 0b10);
    }
}

/// RM section 11.5.2: NSPRIV and SPRIV of RCC_PRIVCFGR keep the Non-secure and
/// the secure bits for privileged code. Everybody reads RCC_SECCFGR and
/// RCC_PRIVCFGR.
#[test]
fn rcc_privcfgr_keeps_bits_for_privileged_code() {
    const SECURE: u32 = 0xFF;
    let mut b = bench();
    b.poke(RCC + RCC_SECCFGR, 1 << MSISEC);
    let cases = [
        (0b00, 0, SECURE),
        (0b01, SECURE, SECURE),
        (0b10, !SECURE, u32::MAX),
        (0b11, u32::MAX, u32::MAX),
    ];
    for (config, of_secure, of_non_secure) in cases {
        b.poke(RCC + RCC_PRIVCFGR, config);
        assert_eq!(b.hidden(Aware::Rcc, CR, SECURE_USER), of_secure, "{config:#b}");
        assert_eq!(b.hidden(Aware::Rcc, CR, USER), of_non_secure, "{config:#b}");
        assert_eq!(b.hidden(Aware::Rcc, CR, NON_SECURE), SECURE);
        assert_eq!(b.hidden(Aware::Rcc, CR, Rights::ALL), 0);
    }
    b.unprivileged();
    for alias in [0, OFFSET] {
        assert_eq!(b.load(RCC + RCC_SECCFGR + alias), 1 << MSISEC);
        assert_eq!(b.load(RCC + RCC_PRIVCFGR + alias), 0b11);
        assert_eq!(b.load(RCC + CR + alias), 0);
    }
}

/// RM sections 11.5.2, 10.8.2 and 10.10.14: "SPRIV [...] can be written with
/// secure privileged access only", and NSPRIV "with privileged access only,
/// secure or nonsecure". While SPRIV is set, only privileged code writes
/// RCC_SECCFGR and PWR_SECCFGR.
#[test]
fn the_bits_about_privilege_are_for_privileged_code_to_write() {
    for (secure, privileged) in
        [(RCC + RCC_SECCFGR, RCC + RCC_PRIVCFGR), (PWR + PWR_SECCFGR, PWR + PWR_PRIVCFGR)]
    {
        let mut b = bench();
        b.store(privileged, 0b11);
        assert_eq!(b.load(privileged), 0b10);
        b.store(privileged + OFFSET, 0b01);
        assert_eq!(b.load(privileged), 0b01);
        b.store(privileged, 0b10);
        assert_eq!(b.load(privileged), 0b11);
        b.unprivileged();
        b.store(privileged + OFFSET, 0);
        b.store(privileged, 0);
        assert_eq!(b.load(privileged), 0b11);
        b.store(secure + OFFSET, 1);
        assert_eq!(b.load(secure), 0);
        b.poke(privileged, 0b10);
        b.store(secure + OFFSET, 1);
        assert_eq!(b.load(secure), 1);
        b.assert_quiet();
        let what = "setting a reserved bit of RCC_PRIVCFGR or PWR_PRIVCFGR";
        let error = b.mcu.write(privileged, Size::Word, 4).unwrap_err().to_string();
        assert!(error.contains(what), "{error}");
    }
}

/// RM section 11.5.1: "When a peripheral is configured as secure, its related
/// clock, reset, clock source selection and clock enable during low-power modes
/// control bits, are also secure". The offsets and bits are those of RM
/// sections 11.8.21 to 11.8.48.
#[test]
fn the_bits_of_rcc_of_a_secure_peripheral_are_secure() {
    // The TZSC, SECCFGRx and the bit, and what is secure then.
    let cases: &[((u32, u32), Bits)] = &[
        // TIM2, whose bits are all of its bank.
        ((TZSC1 + 0x10, 0), &[(0x74, 1), (0x9C, 1), (0xC4, 1)]),
        // USART3, with USART3SEL.
        ((TZSC1 + 0x10, 10), &[(0x74, 1 << 18), (0x9C, 1 << 18), (0xC4, 1 << 18), (0xE0, 0x30)]),
        // USART1, with USART1SEL.
        ((TZSC1 + 0x14, 3), &[(0x7C, 1 << 14), (0xA4, 1 << 14), (0xCC, 1 << 14), (0xE0, 0b11)]),
        // TIM17, with TIMICSEL.
        ((TZSC1 + 0x14, 6), &[(0x7C, 1 << 18), (0xA4, 1 << 18), (0xCC, 1 << 18), (0xE0, 7 << 29)]),
        // SAES, with SHSION and SHSIRDY, SHSIRDY's flag, and SAESSEL.
        (
            (TZSC1 + 0x18, 15),
            &[
                (0x64, 1 << 20),
                (0x8C, 1 << 20),
                (0xB4, 1 << 20),
                (0x00, 0b11 << 14),
                (CIER, 1 << 12),
                (0xE4, 1 << 11),
            ],
        ),
        // SDMMC1, with SDMMCSEL.
        ((TZSC1 + 0x18, 17), &[(0x64, 1 << 27), (0x8C, 1 << 27), (0xB4, 1 << 27), (0xE4, 1 << 14)]),
        // LPTIM4, with LPTIM34SEL and LPTIM4AMEN.
        (
            (TZSC2 + 0x10, 5),
            &[
                (0x80, 1 << 13),
                (0xA8, 1 << 13),
                (0xD0, 1 << 13),
                (0xE8, 0b11 << 8),
                (0xD8, 1 << 13),
            ],
        ),
        // ADC4, with ADCDACSEL and ADC4AMEN.
        (
            (TZSC2 + 0x10, 8),
            &[(0x6C, 1 << 5), (0x94, 1 << 5), (0xBC, 1 << 5), (0xE8, 7 << 12), (0xD8, 1 << 25)],
        ),
    ];
    let mut b = bench();
    let offsets = || (0..RCC_SECCFGR).step_by(4);
    let hidden = |b: &Bench| -> Vec<u32> {
        offsets().map(|offset| b.hidden(Aware::Rcc, offset, NON_SECURE)).collect()
    };
    let before = hidden(&b);
    for &((register, bit), bits) in cases {
        b.poke(register, 1 << bit);
        for ((offset, hidden), before) in offsets().zip(hidden(&b)).zip(&before) {
            let at = if matches!(offset, CIFR | CICR) { CIER } else { offset };
            let expected = bits.iter().find(|(of, _)| *of == at).map_or(0, |(_, bits)| *bits);
            assert_eq!(hidden & !before, expected, "{register:#x} bit {bit} at {offset:#x}");
        }
        b.poke(register, 0);
    }
    // A Non-secure access does not switch the clock off.
    b.poke(RCC + 0x9C, 0b11);
    b.poke(TZSC1 + 0x10, 1);
    b.store(RCC + 0x9C, 0);
    assert_eq!(b.peek(RCC + 0x9C), 1);
}

/// The same for USART6, I2C5 and I2C6 of the STM32U595, with their fields in
/// RCC_CCIPR2 (RM section 11.8.47) and their bits in DBGMCU_APB1HFZR (section
/// 75.12.4).
#[test]
fn the_bits_of_a_secure_peripheral_of_the_stm32u595_are_secure() {
    let config = Config::new(crate::stm32u595::device()).option("TZEN", 1);
    let mut b = Bench::protected_of(config);
    clock(&mut b);
    for (bit, clocks, enable, ccipr2, freeze) in [
        (21, [0x74, 0x9C, 0xC4], 25, 0b11 << 16, 0),
        (22, [0x78, 0xA0, 0xC8], 6, 0b11 << 24, 1 << 6),
        (23, [0x78, 0xA0, 0xC8], 7, 0b11 << 26, 1 << 7),
    ] {
        b.poke(TZSC1 + 0x10, 1 << bit);
        for offset in clocks {
            assert_eq!(b.hidden(Aware::Rcc, offset, NON_SECURE), 1 << enable, "{offset:#x}");
        }
        assert_eq!(b.hidden(Aware::Rcc, 0xE4, NON_SECURE), ccipr2);
        assert_eq!(b.hidden(Aware::Dbgmcu, 0x0C, NON_SECURE), freeze);
    }
}

/// The bits of RCC of the TrustZone-aware peripherals and the memories: GPIO
/// (RM section 13.3.18, "as soon as at least one I/O in the GPIO is secure"),
/// PWR (10.8.1), SYSCFG (15.3.1), the FLASH (table 62), and the SRAMs
/// (5.8.1).
#[test]
fn the_clocks_of_the_trustzone_aware_peripherals_are_secure_as_they_are() {
    let mut b = bench();
    let is_hidden =
        |b: &Bench, offset, bit: u32| b.hidden(Aware::Rcc, offset, NON_SECURE) >> bit & 1 != 0;
    // GPIOBEN, and GPIOHEN, whose port has three pins.
    for (register, bit, reset) in [(GPIOB, 1, 0xFFFF), (GPIOH, 7, 0b1011)] {
        assert_eq!(b.load(register + GPIO_SECCFGR), reset);
        for (secure, expected) in [(reset, true), (1 << 1, true), (0, false)] {
            b.poke(register + GPIO_SECCFGR, secure);
            assert_eq!(is_hidden(&b, AHB2ENR1, bit), expected);
        }
    }
    // PWREN and SYSCFGEN.
    let cases = [(PWR + PWR_SECCFGR, 0x94, 2, 1 << 12), (SYSCFG, 0xA8, 1, 1)];
    for (register, offset, bit, secure) in cases {
        for (value, expected) in [(0, false), (secure, true)] {
            b.poke(register, value);
            assert_eq!(is_hidden(&b, offset, bit), expected, "{register:#x}");
        }
    }
    b.poke(SYSCFG, 1 << 3 | 1 << 1);
    assert!(!is_hidden(&b, 0xA8, 1), "FPUSEC and CLASSBSEC are not SYSCFGSEC");
    // GTZC1EN, GTZC2EN and OTFDEC1EN.
    for (offset, bit) in [(0x88, 24), (0x94, 12), (0x8C, 23)] {
        assert!(is_hidden(&b, offset, bit), "{offset:#x}");
    }
    // BKPSRAMEN, with all of the backup SRAM in a Non-secure sub-region:
    // GTZC1_TZSC_MPCWM4AR and GTZC1_TZSC_MPCWM4ACFGR.
    assert!(is_hidden(&b, 0x88, 28));
    b.poke(TZSC1 + 0x74, 64 << 16);
    b.poke(TZSC1 + 0x70, 1);
    assert!(!is_hidden(&b, 0x88, 28));
    b.poke(TZSC1 + 0x74, 32 << 16);
    assert!(is_hidden(&b, 0x88, 28), "half of it");
    // SRAM1EN, SRAM2EN, and SRAM4EN with SRAM4AMEN, whose blocks are secure
    // after a reset. INVSECSTATE turns that around.
    let srams = [
        (0x4003_2C00, 12, 0x88, 31),
        (0x4003_3000, 4, 0x8C, 30),
        (0x4602_3800, 1, 0x94, 31),
        (0x4602_3800, 1, 0xD8, 31),
    ];
    for (mpcbb, super_blocks, offset, bit) in srams {
        let blocks_set = |b: &mut Bench, value| {
            (0..super_blocks).for_each(|index| b.poke(mpcbb + 0x100 + 4 * index, value));
        };
        assert!(is_hidden(&b, offset, bit), "{mpcbb:#x}");
        b.poke(mpcbb, 1 << 30);
        assert_eq!(b.peek(mpcbb), 1 << 30);
        assert!(!is_hidden(&b, offset, bit));
        blocks_set(&mut b, 0);
        assert!(is_hidden(&b, offset, bit));
        b.poke(mpcbb, 0);
        assert!(!is_hidden(&b, offset, bit));
        b.poke(mpcbb + 0x100 + 4 * (super_blocks - 1), 1 << 31);
        assert!(is_hidden(&b, offset, bit));
        blocks_set(&mut b, u32::MAX);
    }
}

/// RM table 62: the flash is secure as it has a secure page, and INV of
/// FLASH_SECCR turns that around. FLASHEN is bit 8 of RCC_AHB1ENR. The core
/// starts in a secure page, so the flash is never without one here.
#[test]
fn the_clock_of_the_flash_is_secure_as_a_page_is() {
    const FLASH: u32 = 0x4002_2000;
    let flash_hidden = |b: &Bench| b.hidden(Aware::Rcc, 0x88, NON_SECURE) >> 8 & 1 != 0;
    let inverted = |b: &mut Bench| {
        for key in [0x4567_0123, 0xCDEF_89AB] {
            b.poke(FLASH + 0x0C, key);
        }
        b.poke(FLASH + 0x2C, 1 << 29);
        b.pass(1);
    };
    let mut b = bench();
    b.pass(1);
    assert!(flash_hidden(&b));
    inverted(&mut b);
    assert!(!flash_hidden(&b));
}

/// RM table 118: "RCC" is the interrupt of the Non-secure ready flags, and
/// "RCC_S" that of the secure ones. Table 186 has them at 9 and 10.
#[test]
fn a_secure_ready_flag_requests_rcc_s() {
    let mut b = bench();
    // HSI16RDYIE, and HSION.
    b.poke(RCC + CIER, 1 << 3);
    let old = b.peek(RCC + CR);
    b.poke(RCC + CR, old | 1 << 8);
    b.pass(10);
    assert_eq!(b.peek(RCC + CIFR), 1 << 3);
    assert_eq!(b.lines(), Lines::line(9));
    b.poke(RCC + RCC_SECCFGR, 1 << HSISEC);
    b.pass(1);
    assert_eq!(b.lines(), Lines::line(10));
    assert_eq!(b.load(RCC + CIFR), 0);
    // Non-secure code does not clear it.
    b.store(RCC + CICR, 1 << 3);
    assert_eq!(b.peek(RCC + CIFR), 1 << 3);
    b.store(RCC + CICR + OFFSET, 1 << 3);
    b.pass(1);
    assert_eq!(b.lines(), Lines::default());
}

// ---- PWR ----

/// RM table 109, with the places of the fields from RM sections 10.10.1 to
/// 10.10.18.
#[test]
fn pwr_seccfgr_hides_the_bits_of_its_functions() {
    const CSSF: u32 = 1;
    let mut b = bench();
    // The pins, which make the pulls secure, are another test's.
    let offsets = || (0..0x50).step_by(4).filter(|&offset| !matches!(offset, 0x30 | 0x34));
    let functions: &[(u32, Bits)] = &[
        (12, &[(0x00, u32::MAX), (0x04, u32::MAX), (0x38, CSSF)]),
        (13, &[(0x08, u32::MAX), (0x10, u32::MAX)]),
        (14, &[(0x20, u32::MAX), (0x24, u32::MAX), (0x28, u32::MAX)]),
        (15, &[(0x4C, u32::MAX)]),
        // WUP1SEC and WUP8SEC.
        (0, &[(0x14, 1), (0x18, 1), (0x1C, 0b11), (0x48, 1)]),
        (7, &[(0x14, 1 << 7), (0x18, 1 << 7), (0x1C, 0b11 << 14), (0x48, 1 << 7)]),
    ];
    for &(function, bits) in functions {
        b.poke(PWR + PWR_SECCFGR, 1 << function);
        for offset in offsets() {
            let expected = bits.iter().find(|(of, _)| *of == offset).map_or(0, |(_, bits)| *bits);
            let hidden = b.hidden(Aware::Pwr, offset, NON_SECURE);
            assert_eq!(hidden, expected, "PWR_SECCFGR bit {function} at {offset:#x}");
        }
    }
    b.poke(PWR + PWR_SECCFGR, 0);
    // "RCC_SECCFGR SYSCLKSEC": VOS and BOOSTEN of PWR_VOSR, and USBPWREN and
    // USBBOOSTEN, with VDD11USBDIS by section 10.10.4.
    b.poke(RCC + RCC_SECCFGR, 1 << SYSCLKSEC);
    assert_eq!(b.hidden(Aware::Pwr, 0x0C, NON_SECURE), 0b11_1111 << 16);
    // PWR_PUCRB and PWR_PDCRB, by the pins of port B.
    b.poke(GPIOB + GPIO_SECCFGR, 0x0102);
    for (offset, expected) in [(0x58, 0x0102), (0x5C, 0x0102), (0x50, 0xFFFF)] {
        assert_eq!(b.hidden(Aware::Pwr, offset, NON_SECURE), expected);
    }
}

/// RM section 10.8.1: the secured bits are RAZ and WI. "A nonsecure write
/// access to PWR_SECCFGR is WI and generates an illegal access event".
#[test]
fn a_secure_bit_of_pwr_reads_as_zero_and_ignores_writes() {
    let mut b = bench();
    b.store(PWR + PWR_SECCFGR + OFFSET, 1 << 14 | 1);
    b.store(PWR + PWR_SECCFGR, 0);
    b.assert_event(PWR_SOURCE);
    assert_eq!(b.load(PWR + PWR_SECCFGR), 1 << 14 | 1);
    // PWR_DBPR, and PWR_WUCR2 with WUPP1 and WUPP2.
    b.store(PWR + 0x28, 1);
    assert_eq!(b.peek(PWR + 0x28), 0);
    b.store(PWR + 0x28 + OFFSET, 1);
    assert_eq!([b.load(PWR + 0x28), b.load(PWR + 0x28 + OFFSET)], [0, 1]);
    b.store(PWR + 0x18, 0b11);
    assert_eq!(b.peek(PWR + 0x18), 0b10);
    b.assert_quiet();
    let error = b.try_store(PWR + PWR_SECCFGR + OFFSET, 1 << 8).unwrap_err();
    assert!(error.contains("a reserved bit"), "{error}");
}

/// RM section 10.8.2: "The VOSRDY and BOOSTRDY bits in PWR_VOSR, PWR_SR,
/// PWR_SVMSR, PWR_BDSR and PWR_WUSR, can be read with privileged or
/// unprivileged accesses", also while NSPRIV is set.
#[test]
fn unprivileged_code_reads_the_status_of_pwr() {
    let mut b = open();
    b.store(PWR + PWR_PRIVCFGR, 0b10);
    // LPMS, for a register that unprivileged code does not read.
    b.store(PWR, 1);
    let readable = [0x38, 0x3C, 0x44].map(|offset| b.peek(PWR + offset));
    let vosr = b.peek(PWR + 0x0C);
    assert_ne!(vosr & 1 << 15, 0, "VOSRDY");
    b.unprivileged();
    assert_eq!([0x38, 0x3C, 0x44].map(|offset| b.load(PWR + offset)), readable);
    assert_ne!(readable, [0; 3]);
    assert_eq!(b.load(PWR + 0x0C), vosr & 0b11 << 14);
    assert_eq!(b.load(PWR), 0);
    b.store(PWR, 0);
    assert_eq!(b.peek(PWR), 1);
    assert_eq!(b.load(PWR + PWR_PRIVCFGR), 0b10);
    // PWR_SR, PWR_SVMSR, PWR_BDSR and PWR_WUSR.
    for offset in [0x38, 0x3C, 0x40, 0x44] {
        assert_eq!(b.unread(Aware::Pwr, offset, USER), 0, "{offset:#x}");
    }
}

// ---- SYSCFG ----

/// RM table 131: SYSCFG_SECCFGR's FPUSEC, CLASSBSEC and SYSCFGSEC make these
/// registers secure, whose Non-secure accesses are "RAZ/WI" and illegal.
#[test]
fn a_secure_register_of_syscfg_takes_no_non_secure_access() {
    // SYSCFG_FPUIMR, SYSCFG_CFGR2, and SYSCFG_CCCR.
    for (function, offset, value) in [(3, 0x08, 1), (1, 0x14, 1), (0, 0x24, 5)] {
        let mut b = bench();
        let reset = b.peek(SYSCFG + offset);
        assert_eq!(b.load(SYSCFG + offset), reset);
        b.assert_quiet();
        b.store(SYSCFG + OFFSET, 1 << function);
        assert_eq!(b.load(SYSCFG), 1 << function);
        b.store(SYSCFG + offset + OFFSET, value);
        b.assert_quiet();
        assert_eq!(b.load(SYSCFG + offset), 0);
        b.assert_event(gtzc::SYSCFG);
        b.store(SYSCFG + offset, 0);
        b.assert_event(gtzc::SYSCFG);
        assert_eq!(b.load(SYSCFG + offset + OFFSET), value);
    }
    // The other two that go by SYSCFGSEC, and SYSCFG_CCVR.
    let mut b = bench();
    b.poke(SYSCFG, 0b1010);
    b.load(SYSCFG + 0x1C);
    b.assert_quiet();
    b.poke(SYSCFG, 1);
    for offset in [0x1C, 0x20] {
        b.load(SYSCFG + offset);
        b.assert_event(gtzc::SYSCFG);
    }
}

/// RM sections 15.3.12 and 15.3.13 of the STM32U595: the registers of the PHY
/// are secure with OTGSEC of GTZC1_TZSC_SECCFGR3. By section 11.5.1 so are
/// OTGEN and OTGHSPHYEN of RCC_AHB2ENR1, and OTGHSSEL.
#[test]
fn the_registers_of_the_phy_are_secure_with_the_otg_hs() {
    let config = Config::new(crate::stm32u595::device()).option("TZEN", 1);
    let mut b = Bench::protected_of(config);
    clock(&mut b);
    b.poke(SYSCFG, 0b1011);
    for is_secure in [false, true] {
        b.poke(TZSC1 + 0x18, u32::from(is_secure) << 10);
        for offset in [0x74, 0x7C] {
            b.poke(SYSCFG + 0x74, 1 << 1);
            let reads = if is_secure { 0 } else { b.peek(SYSCFG + offset) };
            assert_eq!(b.load(SYSCFG + offset), reads, "{offset:#x}");
            if is_secure {
                b.assert_event(gtzc::SYSCFG);
            } else {
                b.assert_quiet();
            }
        }
        let hidden = if is_secure { 0b11 << 14 } else { 0 };
        assert_eq!(b.hidden(Aware::Rcc, AHB2ENR1, NON_SECURE) & 0b11 << 14, hidden);
        let selection = if is_secure { 0b11 << 30 } else { 0 };
        assert_eq!(b.hidden(Aware::Rcc, 0xE4, NON_SECURE), selection);
    }
}

/// RM table 131 and section 15.3.1: Secure code writes SYSCFG_SECCFGR, and
/// FPUSEC if it is privileged. SYSCFG_CSLCKR and SYSCFG_RSSCMDR take Secure
/// accesses alone. With TrustZone off, the three are RAZ/WI.
#[test]
fn syscfg_has_registers_for_secure_code_alone() {
    let mut b = bench();
    b.store(SYSCFG, 0b1011);
    b.assert_event(gtzc::SYSCFG);
    assert_eq!(b.load(SYSCFG), 0);
    for offset in [0x10, 0x2C] {
        assert_eq!(b.load(SYSCFG + offset), 0);
        b.assert_event(gtzc::SYSCFG);
        b.store(SYSCFG + offset, 1);
        b.assert_event(gtzc::SYSCFG);
        assert_eq!(b.load(SYSCFG + offset + OFFSET), 0);
        b.store(SYSCFG + offset + OFFSET, 0);
        b.assert_quiet();
    }
    b.unprivileged();
    b.store(SYSCFG + OFFSET, 0b1011);
    assert_eq!(b.load(SYSCFG), 0b0011);
    b.poke(SYSCFG, 0b1000);
    b.store(SYSCFG + OFFSET, 0b0011);
    assert_eq!(b.load(SYSCFG), 0b1011);
    // SYSCFG_CSLCKR is for privileged code.
    b.store(SYSCFG + 0x10 + OFFSET, 1);
    b.assert_quiet();
    let refused = |value: u32, offset, what: &str| {
        let error = bench().try_store(SYSCFG + offset + OFFSET, value).unwrap_err();
        assert!(error.contains(what), "{error}");
    };
    refused(1, 0x10, "a lock of the core's secure registers (SYSCFG_CSLCKR)");
    refused(1, 0x2C, "a command to the root security services (SYSCFG_RSSCMDR)");
    refused(1 << 2, 0, "setting a reserved bit of SYSCFG_SECCFGR");
    let mut b = open();
    for offset in [0, 0x10, 0x2C] {
        b.store(SYSCFG + offset, 1);
        assert_eq!(b.load(SYSCFG + offset), 0);
    }
}

/// RM section 15.2.2: "An unprivileged access to a privileged register is
/// RAZ/WI", which SYSCFG_CSLCKR, SYSCFG_FPUIMR and SYSCFG_CNSLCKR are, with
/// TrustZone off too.
#[test]
fn unprivileged_code_does_not_reach_the_registers_of_syscfg_for_the_core() {
    for mut b in [bench(), open()] {
        b.poke(SYSCFG + 0x08, 1);
        b.poke(SYSCFG + 0x04, 1 << 9);
        b.unprivileged();
        b.store(SYSCFG + 0x08, 2);
        // A lock that would be a fault.
        b.store(SYSCFG + 0x0C, 1);
        assert_eq!([b.load(SYSCFG + 0x08), b.load(SYSCFG + 0x0C)], [0, 0]);
        assert_eq!(b.peek(SYSCFG + 0x08), 1);
        assert_eq!(b.load(SYSCFG + 0x04), 1 << 9);
    }
}

/// RM section 11.4.24: a peripheral's registers need its clock, SYSCFG_SECCFGR
/// too.
#[test]
fn syscfg_seccfgr_needs_the_clock_of_syscfg() {
    let mut b = Bench::protected();
    let error = b.try_load(SYSCFG + OFFSET).unwrap_err();
    assert!(error.contains("SYSCFG with its clock disabled"), "{error}");
    let error = b.try_store(SYSCFG + OFFSET, 1).unwrap_err();
    assert!(error.contains("SYSCFG with its clock disabled"), "{error}");
}

/// RM section 15.3.2: PBx_FMP "can be read and written only with secure access
/// if PBx is secure in GPIOB", and BOOSTEN and ANASWVDD if ADC12 or ADC4 is
/// secure.
#[test]
fn syscfg_cfgr1_goes_by_the_pins_and_the_adcs() {
    let mut b = bench();
    let hidden = |b: &Bench| b.hidden(Aware::Syscfg, 0x04, NON_SECURE);
    assert_eq!(hidden(&b), 0xF << 16);
    b.poke(GPIOB + GPIO_SECCFGR, !(1 << 7) & 0xFFFF);
    assert_eq!(hidden(&b), 0b1101 << 16);
    b.store(SYSCFG + 0x04, 0xF << 16);
    assert_eq!(b.peek(SYSCFG + 0x04), 1 << 17);
    assert_eq!(b.hidden(Aware::Syscfg, 0x04, SECURE_USER), 0);
    b.poke(GPIOB + GPIO_SECCFGR, 0);
    for (register, bit) in [(TZSC1 + 0x18, 8), (TZSC2 + 0x10, 8)] {
        b.poke(register, 1 << bit);
        assert_eq!(hidden(&b), 0b11 << 8);
        b.poke(register, 0);
    }
    assert_eq!(hidden(&b), 0);
    b.assert_quiet();
}

// ---- EXTI ----

/// RM section 23.5: the bits of a secure line "can only be modified and read by
/// a secure access", and those of a privileged one by a privileged access. A
/// write is discarded, and a read returns 0. EXTI_EXTICRx have 8 bits for each
/// line.
#[test]
fn a_protected_line_of_exti_reads_as_zero_and_ignores_writes() {
    let mut b = bench();
    b.poke(EXTI + SECCFGR1, 1 << 1);
    b.poke(EXTI + PRIVCFGR1, 1 << 2);
    for (rights, lines) in
        [(Rights::ALL, 0), (NON_SECURE, 0b010), (SECURE_USER, 0b100), (USER, 0b110)]
    {
        for offset in [RTSR1, 0x04, SWIER1, RPR1, 0x10, IMR1, 0x84] {
            assert_eq!(b.hidden(Aware::Exti, offset, rights), lines, "{offset:#x}");
        }
        let fields = [0, 0xFF00, 0x00FF_0000, 0x00FF_FF00][lines as usize / 2];
        assert_eq!(b.hidden(Aware::Exti, EXTICR1, rights), fields);
        assert_eq!(b.hidden(Aware::Exti, EXTICR1 + 4, rights), 0);
    }
    for (offset, all) in [(RTSR1, 0b111), (IMR1, 0b111), (EXTICR1, 0x0001_0101)] {
        b.store(EXTI + offset, all);
        assert_eq!(b.peek(EXTI + offset), all & !b.hidden(Aware::Exti, offset, NON_SECURE));
        b.poke(EXTI + offset, all);
        assert_eq!(b.load(EXTI + offset), all & !b.hidden(Aware::Exti, offset, NON_SECURE));
    }
    // A trigger, and clearing the flag.
    b.store(EXTI + SWIER1, 0b111);
    assert_eq!(b.peek(EXTI + RPR1), 0b101);
    b.poke(EXTI + SWIER1, 0b010);
    b.store(EXTI + RPR1, 0b111);
    assert_eq!(b.peek(EXTI + RPR1), 0b010);
    b.assert_quiet();
}

/// RM section 23.6.6: "a nonsecure write access is ignored and causes the
/// generation of an illegal access event. A nonsecure read returns the register
/// data." SECx of a privileged line is for privileged code.
#[test]
fn exti_seccfgr1_is_for_secure_code_to_write() {
    let mut b = bench();
    b.store(EXTI + SECCFGR1, 1);
    b.assert_event(EXTI_SOURCE);
    b.store(EXTI + SECCFGR1 + OFFSET, 0b11);
    assert_eq!(b.load(EXTI + SECCFGR1), 0b11);
    b.poke(EXTI + PRIVCFGR1, 0b101);
    b.unprivileged();
    b.store(EXTI + SECCFGR1 + OFFSET, 0b1100);
    assert_eq!(b.load(EXTI + SECCFGR1), 0b1001);
    b.assert_quiet();
    let error = b.try_store(EXTI + SECCFGR1 + OFFSET, 1 << 26).unwrap_err();
    assert!(error.contains("setting a reserved bit of EXTI_SECCFGR1"), "{error}");
}

/// RM section 23.6.7: PRIVx of a secure line is for Secure code. An
/// unprivileged write does nothing, with TrustZone off too.
#[test]
fn exti_privcfgr1_is_for_privileged_code_to_write() {
    let mut b = bench();
    b.poke(EXTI + SECCFGR1, 0b10);
    b.store(EXTI + PRIVCFGR1, 0b11);
    assert_eq!(b.load(EXTI + PRIVCFGR1), 0b01);
    b.store(EXTI + PRIVCFGR1 + OFFSET, 0b10);
    assert_eq!(b.load(EXTI + PRIVCFGR1), 0b10);
    b.unprivileged();
    b.store(EXTI + PRIVCFGR1 + OFFSET, 0);
    assert_eq!(b.load(EXTI + PRIVCFGR1), 0b10);
    b.assert_quiet();

    let mut b = open();
    b.store(EXTI + PRIVCFGR1, 1);
    b.store(EXTI + IMR1, 0b11);
    b.unprivileged();
    b.store(EXTI + PRIVCFGR1, 0);
    assert_eq!([b.load(EXTI + PRIVCFGR1), b.load(EXTI + IMR1)], [1, 0b10]);
}

/// RM section 23.6.9: LOCK keeps EXTI_SECCFGR1 and EXTI_PRIVCFGR1 until a
/// reset. To Non-secure code it "returns zero data", and every such access is
/// illegal.
#[test]
fn exti_lockr_keeps_what_is_secure_and_privileged() {
    let mut b = bench();
    b.poke(EXTI + SECCFGR1, 1);
    b.store(EXTI + LOCKR, 1);
    b.assert_event(EXTI_SOURCE);
    b.store(EXTI + LOCKR + OFFSET, 1);
    b.assert_quiet();
    assert_eq!(b.load(EXTI + LOCKR + OFFSET), 1);
    assert_eq!(b.load(EXTI + LOCKR), 0);
    b.assert_event(EXTI_SOURCE);
    b.poke(EXTI + SECCFGR1, 0);
    b.poke(EXTI + PRIVCFGR1, 1);
    b.poke(EXTI + LOCKR, 0);
    let registers = [SECCFGR1, PRIVCFGR1, LOCKR].map(|offset| b.peek(EXTI + offset));
    assert_eq!(registers, [1, 0, 1]);
    b.mcu.reset(Reset::Software).unwrap();
    let registers = [SECCFGR1, PRIVCFGR1, LOCKR].map(|offset| b.peek(EXTI + offset));
    assert_eq!(registers, [0; 3]);
}

// ---- the GPIO ports ----

/// RM table 128: SECy makes these bits of pin y secure.
#[test]
fn gpio_seccfgr_hides_the_bits_of_its_pins() {
    let mut b = bench();
    b.poke(GPIOB + GPIO_SECCFGR, 1 << 1 | 1 << 10);
    let two = 0b11 << 2 | 0b11 << 20;
    let one = 1 << 1 | 1 << 10;
    let expected = [
        (MODER, two),
        (0x04, one),
        (0x08, two),
        (PUPDR, two),
        (IDR, one),
        (ODR, one),
        (BSRR, one | one << 16),
        (0x1C, one),
        (AFRL, 0xF << 4),
        (AFRL + 4, 0xF << 8),
        (BRR, one),
        (0x2C, one),
    ];
    for (offset, bits) in expected {
        assert_eq!(b.hidden(Aware::Port(1), offset, NON_SECURE), bits, "{offset:#x}");
        assert_eq!(b.hidden(Aware::Port(1), offset, SECURE_USER), 0);
    }
}

/// RM section 13.3.18: "Non secure-read or write accesses on secured bits are
/// RAZ/WI. There is no illegal access event generated." After a reset "all GPIO
/// ports are secure".
#[test]
fn a_secure_pin_reads_as_zero_and_ignores_writes() {
    let mut b = bench();
    assert_eq!(b.load(GPIOB + MODER), 0);
    b.store(GPIOB + ODR, 0xFFFF);
    assert_eq!(b.peek(GPIOB + ODR), 0);
    b.store(GPIOB + GPIO_SECCFGR + OFFSET, !0b10 & 0xFFFF);
    // PB1 and PB2 as outputs, of which only the first becomes one.
    b.store(GPIOB + MODER, 0b01_0100);
    let reset = device().peripheral("GPIOB").unwrap().register("MODER").unwrap().reset.value;
    assert_eq!(b.peek(GPIOB + MODER), reset & !(0b11 << 2) | 0b01 << 2);
    b.store(GPIOB + BSRR, 0b110);
    assert_eq!(b.peek(GPIOB + ODR), 0b010);
    b.poke(GPIOB + ODR, 0b110);
    b.store(GPIOB + BRR, 0b110);
    assert_eq!(b.peek(GPIOB + ODR), 0b100);
    assert_eq!([b.load(GPIOB + ODR), b.load(GPIOB + ODR + OFFSET)], [0, 0b100]);
    // "A nonsecure write access to this register is discarded." Everybody reads
    // it.
    b.store(GPIOB + GPIO_SECCFGR, 0);
    assert_eq!(b.load(GPIOB + GPIO_SECCFGR), 0xFFFD);
    b.assert_quiet();
}

/// GPIOx_IDR has a secure pin's level for Secure code alone. That the pin
/// floats is no finding of Non-secure code's, which does not see it.
#[test]
fn a_secure_pin_that_is_read_by_non_secure_code_is_not_looked_at() {
    let mut b = bench();
    let pads = ["PB1", "PB2"].map(|pad| b.mcu.pad(pad).unwrap());
    let part = b.mcu.sim.component_add("U2", None);
    let rails = b.mcu.rails;
    b.mcu.sim.rails_set(part, rails);
    let electrical = Electrical::PLACEHOLDER;
    let [_, driver] = pads.map(|net| b.mcu.nets_mut().driver_add(net, part, electrical));
    b.mcu.drive(driver, Drive::High);
    b.poke(GPIOB + MODER, !(0b1111 << 2));
    b.poke(GPIOB + PUPDR, 0);
    b.poke(GPIOB + GPIO_SECCFGR, 0b010);
    assert_eq!(b.load(GPIOB + IDR), 0b100);
    assert_eq!(b.mcu.sim.findings().len(), 0);
    let error = b.try_load(GPIOB + IDR + OFFSET).unwrap_err();
    assert!(error.contains("read a floating input on PB1"), "{error}");
}

/// RM section 13.4.13: with TrustZone off, GPIOx_SECCFGR is "RAZ/WI". With it
/// on, SECy of a pin that the port lacks is reserved, and GPIOxRST puts the
/// register back.
#[test]
fn gpio_seccfgr_has_the_pins_of_the_port() {
    let mut b = open();
    b.store(GPIOA + GPIO_SECCFGR, 0);
    assert_eq!(b.load(GPIOA + GPIO_SECCFGR), 0);
    assert_eq!(b.load(GPIOA + MODER), b.peek(GPIOA + MODER));

    let mut b = bench();
    b.store(GPIOA + GPIO_SECCFGR + OFFSET, 0x1234);
    assert_eq!(b.load(GPIOA + GPIO_SECCFGR), 0x1234);
    b.mcu.write(GPIOA + GPIO_SECCFGR, Size::Byte, 0x56).unwrap();
    assert_eq!(b.load(GPIOA + GPIO_SECCFGR), 0x1256);
    for reset in [1, 0] {
        b.poke(RCC + 0x64, reset);
    }
    assert_eq!(b.load(GPIOA + GPIO_SECCFGR), 0xFFFF);
    let error = b.try_store(GPIOH + GPIO_SECCFGR + OFFSET, 1 << 2).unwrap_err();
    assert!(error.contains("a pin that the port does not have in GPIOx_SECCFGR"), "{error}");
}

/// RM table 12: a pin that is not secure carries nothing of a secure
/// peripheral. Its output is "Zero". A secure pin carries the signals of both.
#[test]
fn a_secure_peripheral_drives_a_non_secure_pin_low() {
    let mut b = bench();
    b.timer(true);
    assert_eq!(b.level("PA5"), Level::High);
    // SPI1SEC. PA5 is SPI1_SCK too, but as AF5.
    b.poke(TZSC1 + 0x14, 1 << 1);
    b.pass(1);
    assert_eq!(b.level("PA5"), Level::High);
    // TIM2SEC. The port hears of it from the TZSC, and of the pin itself.
    b.poke(TZSC1 + 0x10, 1);
    b.pass(1);
    assert_eq!(b.level("PA5"), Level::Low);
    b.poke(GPIOA + GPIO_SECCFGR, 1 << 5);
    b.pass(1);
    assert_eq!(b.level("PA5"), Level::High);
    b.poke(TZSC1 + 0x10, 0);
    b.pass(1);
    assert_eq!(b.level("PA5"), Level::High);
    b.poke(GPIOA + GPIO_SECCFGR, 0);
    b.poke(TZSC1 + 0x10, 1);
    b.pass(1);
    assert_eq!(b.level("PA5"), Level::Low);
    // What the peripheral does not drive goes to the pull-up. With CC1E clear,
    // TIM2 leaves the pin alone.
    b.poke(GPIOA + PUPDR, 0b01 << 10);
    b.poke(0x4000_0020, 0);
    b.pass(1);
    assert_eq!(b.level("PA5"), Level::High);
}

/// RM section 13.3.18: "the input data to the secure peripheral is forced to 0
/// (I/O input pin value is ignored)". LPUART1, which GTZC2's TZSC has, reads
/// PA3, its AF8.
#[test]
fn a_secure_peripheral_reads_a_non_secure_pin_as_low() {
    let mut b = bench();
    b.poke(GPIOA + GPIO_SECCFGR, 0);
    b.poke(GPIOA + AFRL, 8 << 12);
    b.poke(GPIOA + MODER, 0xABFF_FFBF);
    b.poke(GPIOA + PUPDR, 0b01 << 6);
    b.pass(1);
    let input = |b: &Bench| b.mcu.nets().level(b.mcu.nets().find("LPUART1_RX").unwrap());
    assert_eq!(input(&b), Level::High);
    b.poke(TZSC2 + 0x10, 1 << 1);
    b.pass(1);
    assert_eq!(input(&b), Level::Low);
    assert_eq!(b.level("PA3"), Level::High);
    b.poke(GPIOA + GPIO_SECCFGR, 1 << 3);
    b.pass(1);
    assert_eq!(input(&b), Level::High);
}

/// RM table 13: the inputs of an ADC, OPAMP1 and COMP1 that are not secure are
/// not connected to a secure pin.
#[test]
fn an_analog_input_on_a_secure_pin_needs_a_secure_peripheral() {
    let powered = || {
        let mut b = bench();
        b.mcu.volts_set(3.3);
        // COMPEN and OPAMPEN, ASV, and ANASWVDD.
        let old = b.peek(RCC + 0xA8);
        b.poke(RCC + 0xA8, old | 1 << 15 | 1 << 14);
        b.poke(PWR + 0x10, 1 << 30);
        b.poke(SYSCFG + 0x04, 1 << 9);
        let gnd = b.mcu.rails.gnd;
        for pad in ["PB1", "PB2", "PA0", "PA1"] {
            let net = b.mcu.pad(pad).unwrap();
            b.mcu.sim.source_add(net, gnd, 1.0);
        }
        b
    };
    // COMP1 with PB2 and PB1, and OPAMP1 with PA0 and PA1: SECCFGR's bit, the
    // port, its two pins, the control register and its value.
    let opamp = (6, GPIOA, 0b11, 0x4600_5000, 1 << 31 | 1);
    let comp = (7, GPIOB, 0b110, 0x4600_5400, 0b001 << 8 | 0b0110 << 4 | 1);
    for (source, port, pins, register, on) in [opamp, comp] {
        let start = |b: &mut Bench| -> Result<(), String> {
            b.mcu.write(register, Size::Word, on).map_err(|fault| fault.to_string())?;
            let later = b.mcu.now() + Time::from_us(50);
            b.mcu.advance_to(later).map(|_| ()).map_err(|fault| fault.to_string())
        };
        // Each of the pins alone, and then a secure peripheral, and no secure
        // pin.
        for pin in (0..16).filter(|pin| pins >> pin & 1 != 0) {
            let mut b = powered();
            b.poke(port + GPIO_SECCFGR, 1 << pin);
            let error = start(&mut b).unwrap_err();
            assert!(error.contains("on a secure pin, whose switch stays open"), "{error}");
        }
        let mut b = powered();
        b.poke(TZSC2 + 0x10, 1 << source);
        assert_eq!(start(&mut b), Ok(()));
        let mut b = powered();
        b.poke(port + GPIO_SECCFGR, 0);
        assert_eq!(start(&mut b), Ok(()));
    }
}

/// The reset of RCC's puts back SYSCFG_SECCFGR too.
#[test]
fn a_reset_of_syscfg_alone_puts_its_registers_back() {
    let mut b = bench();
    b.poke(SYSCFG, 0b1011);
    for reset in [1 << 1, 0] {
        b.poke(RCC + 0x80, reset);
    }
    assert_eq!(b.load(SYSCFG), 0);
    b.poke(RCC + RCC_SECCFGR, 1);
    b.poke(PWR + PWR_SECCFGR, 1);
    b.poke(GPIOA + GPIO_SECCFGR, 0);
    b.poke(RCC + CFGR1, 1 << 4);
    b.mcu.reset(Reset::Software).unwrap();
    clock(&mut b);
    let registers = [RCC + RCC_SECCFGR, PWR + PWR_SECCFGR, GPIOA + GPIO_SECCFGR];
    assert_eq!(registers.map(|register| b.peek(register)), [0, 0, 0xFFFF]);
}

// ---- LPGPIO1 ----

const LPGPIO1: u32 = 0x4602_0000;

/// The chip with the port PA1, which is line 0, secure, and PB1, line 3, not:
/// DS14216 rev 5 tables 28 and 29. Both select LPGPIO1, which is AF11.
fn lpgpio() -> Bench {
    let mut b = bench();
    // LPGPIO1EN, section 11.8.32.
    let old = b.peek(RCC + 0x94);
    b.poke(RCC + 0x94, old | 1);
    for port in [GPIOA, GPIOB] {
        let (afrl, moder) = (b.peek(port + AFRL), b.peek(port + MODER));
        b.poke(port + AFRL, afrl & !0xF0 | 0xB0);
        b.poke(port + MODER, moder & !0b1100 | 0b1000);
        b.poke(port + GPIO_SECCFGR, 0);
    }
    b.poke(GPIOA + GPIO_SECCFGR, 1 << 1);
    b
}

/// RM section 14.3.5: LPGPIO1's security "is directly issued from
/// GPIOx_SECCFGR", and "A nonsecure write to a secure I/O register bit is
/// ignored", a read "returns 0", and "No bus error is generated". The offsets
/// are those of section 14.4.
#[test]
fn a_line_of_lpgpio1_is_secure_as_its_pin_is() {
    const SECURE: u32 = LPGPIO1 + OFFSET;
    let mut b = lpgpio();
    // LPGPIO_MODER and LPGPIO_ODR.
    for register in [0x00, 0x14] {
        b.store(LPGPIO1 + register, 0b1001);
        assert_eq!(b.load(SECURE + register), 0b1000, "{register:#x}");
        b.store(SECURE + register, 0b0001);
        b.store(LPGPIO1 + register, 0b1000);
        assert_eq!(b.load(SECURE + register), 0b1001, "{register:#x}");
        assert_eq!(b.load(LPGPIO1 + register), 0b1000, "{register:#x}");
    }
    // LPGPIO_BRR, and LPGPIO_BSRR with its bits to set and to reset.
    b.store(LPGPIO1 + 0x28, 0b1001);
    assert_eq!(b.load(SECURE + 0x14), 0b0001);
    b.store(LPGPIO1 + 0x18, 0b1000 | 1 << 16);
    assert_eq!(b.load(SECURE + 0x14), 0b1001);
    b.store(LPGPIO1 + 0x18, 1 << 19 | 1 << 16);
    assert_eq!(b.load(SECURE + 0x14), 0b0001);
    b.store(SECURE + 0x14, 0);
    b.store(LPGPIO1 + 0x18, 0b1001);
    assert_eq!(b.load(SECURE + 0x14), 0b1000);
    b.store(SECURE + 0x14, 0b1001);
    b.pass(1);
    // LPGPIO_IDR.
    assert_eq!((b.load(SECURE + 0x10), b.load(LPGPIO1 + 0x10)), (0b1001, 0b1000));
    b.assert_quiet();
    // There are no rules about privilege.
    b.unprivileged();
    assert_eq!(b.load(SECURE + 0x14), 0b1001);
}

/// Non-secure code does not look at a secure pin, also if that floats, which
/// is a finding of code that does.
#[test]
fn a_secure_line_that_floats_is_no_finding_of_non_secure_code() {
    let mut b = lpgpio();
    // Something else is on the net of PA1. PB1 is high.
    let part = b.mcu.sim.component_add("U2", None);
    let net = b.mcu.pad("PA1").unwrap();
    b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.poke(LPGPIO1, 0b1000);
    b.poke(LPGPIO1 + 0x14, 0b1000);
    b.pass(1);
    assert_eq!(b.load(LPGPIO1 + 0x10), 0b1000);
    assert_eq!(b.mcu.sim.findings().len(), 0);
    let error = b.try_load(LPGPIO1 + OFFSET + 0x10).unwrap_err();
    assert!(error.contains("read a floating input on PA1"), "{error}");
}

/// RM section 14.3.6: "The LPGPIO clock and reset control bits in the RCC are
/// automatically configured as secured as soon as at least one I/O with LPGPIO
/// alternate function is secure".
#[test]
fn the_clock_of_lpgpio1_is_secure_as_a_line_is() {
    let mut b = lpgpio();
    // RCC_AHB3RSTR, RCC_AHB3ENR and RCC_AHB3SMENR, and LPGPIO1AMEN.
    let bits = [(0x6C, 1), (0x94, 1), (0xBC, 1), (0xD8, 1 << 26)];
    let hidden =
        |b: &Bench| bits.map(|(offset, bit)| b.hidden(Aware::Rcc, offset, NON_SECURE) & bit);
    // The ports C, D and E have pins of its lines too.
    let old = b.peek(RCC + AHB2ENR1);
    b.poke(RCC + AHB2ENR1, old | 0b1_1111);
    for port in 2..5 {
        b.poke(GPIOA + 0x400 * port + GPIO_SECCFGR, 0);
    }
    assert_eq!(hidden(&b), bits.map(|(_, bit)| bit));
    // PA2 has no line.
    b.poke(GPIOA + GPIO_SECCFGR, 1 << 2);
    assert_eq!(hidden(&b), [0; 4]);
    b.poke(GPIOB + GPIO_SECCFGR, 1 << 4);
    assert_eq!(hidden(&b), bits.map(|(_, bit)| bit));
}

// ---- OTFDEC1 ----

/// OTFDEC1, its OTFDEC_PRIVCFGR and OTFDEC_R1NONCER0: sections 52.6.2 and
/// 52.6.6.
const OTFDEC1: u32 = 0x420C_5000;
const OTFDEC_PRIVCFGR: u32 = 0x10;
const NONCER0: u32 = 0x2C;

fn otfdec(mut b: Bench) -> Bench {
    // OTFDEC1EN, section 11.8.30.
    let old = b.peek(RCC + AHB2ENR1);
    b.poke(RCC + AHB2ENR1, old | 1 << 23);
    b
}

/// RM section 3.5.5: "the OTFDEC can only be initialized by secure
/// applications", and "Any application (secure or nonsecure) can verify the
/// initialization context". Section 52.6.3: "Nonsecure AHB write access
/// (HNONSEC = 1) is discarded".
#[test]
fn otfdec1_takes_the_writes_of_secure_code_alone() {
    let mut b = otfdec(bench());
    b.store(OTFDEC1 + OFFSET + NONCER0, 5);
    assert_eq!(b.load(OTFDEC1 + NONCER0), 5);
    b.assert_quiet();
    b.store(OTFDEC1 + NONCER0, 6);
    b.assert_event(OTFDEC1_SOURCE);
    assert_eq!(b.load(OTFDEC1 + NONCER0), 5);
    b.store(OTFDEC1 + OTFDEC_PRIVCFGR, 1);
    b.assert_event(OTFDEC1_SOURCE);
    // It has to have its clock all the same.
    let error = bench().try_store(OTFDEC1 + NONCER0, 6).unwrap_err();
    assert!(error.contains("clock disabled in RCC"), "{error}");
    assert_eq!(b.load(OTFDEC1 + OTFDEC_PRIVCFGR), 0);
    b.assert_quiet();
}

/// RM section 52.6.3: "Unprivileged reads return zero and unprivileged writes
/// are ignored if PRIV bit is set in OTFDEC_PRIVCFGR", also with TrustZone off.
/// OTFDEC_PRIVCFGR itself takes privileged writes alone (section 52.6.2).
#[test]
fn priv_keeps_otfdec1_for_privileged_code() {
    for (b, alias) in [(bench(), OFFSET), (open(), 0)] {
        let mut b = otfdec(b);
        let at = OTFDEC1 + alias;
        b.store(at + NONCER0, 5);
        b.unprivileged();
        b.store(at + OTFDEC_PRIVCFGR, 1);
        assert_eq!(b.load(at + OTFDEC_PRIVCFGR), 0);
        b.store(at + NONCER0, 6);
        assert_eq!(b.load(at + NONCER0), 6);
        b.poke(OTFDEC1 + OTFDEC_PRIVCFGR, 1);
        assert_eq!(b.load(at + OTFDEC_PRIVCFGR), 1);
        assert_eq!(b.load(at + NONCER0), 0);
        b.store(at + NONCER0, 7);
        assert_eq!(b.peek(OTFDEC1 + NONCER0), 6);
        // OTFDEC1RST, section 11.8.22.
        b.poke(RCC + 0x64, 1 << 23);
        b.poke(RCC + 0x64, 0);
        assert_eq!(b.load(at + OTFDEC_PRIVCFGR), 0);
    }
}

// ---- DBGMCU ----

const DBGMCU: u32 = 0xE004_4000;

/// RM section 75.12.3: "The bits corresponding to a secure peripheral (or DMA
/// channel) can only be modified by a secure access", and "All bits can be
/// read". The bits are those of section 75.12.4.
#[test]
fn a_freeze_bit_is_secure_as_its_peripheral_is() {
    let freezes = [
        (0x08, "TIM2 TIM3 TIM4 TIM5 TIM6 TIM7 - - - - - WWDG IWDG - - - - - - - - I2C1 I2C2"),
        (0x0C, "- I2C4 - - - LPTIM2"),
        (0x10, "- - - - - - - - - - - TIM1 - TIM8 - - TIM15 TIM16 TIM17"),
        (0x14, "- - - - - - - - - - I2C3 - - - - - - LPTIM1 LPTIM3 LPTIM4"),
    ];
    let mut b = bench();
    let mut found = 0;
    for (_, seccfgr, names) in SECURABLE {
        for (bit, name) in names.split(' ').enumerate().filter(|&(_, name)| name != "-") {
            b.poke(seccfgr, 1 << bit);
            for (offset, bits) in freezes {
                let bit = bits.split(' ').position(|of| of == name).map_or(0, |bit| 1 << bit);
                assert_eq!(b.hidden(Aware::Dbgmcu, offset, NON_SECURE), bit, "{name}");
                assert_eq!(b.hidden(Aware::Dbgmcu, offset, SECURE_USER), 0, "{name}");
                assert_eq!(b.unread(Aware::Dbgmcu, offset, NON_SECURE), 0, "{name}");
                found += bit.count_ones();
            }
        }
        b.poke(seccfgr, 0);
    }
    assert_eq!(found, 21);
    // The channels of the GPDMA and the LPDMA, and RTCSEC and WUTSEC of the
    // RTC.
    for (offset, bit) in [(0x88, 0), (0x94, 9), (0xA8, 21)] {
        let old = b.peek(RCC + offset);
        b.poke(RCC + offset, old | 1 << bit);
    }
    b.poke(PWR + 0x28, 1);
    for (register, value, offset, bits) in [
        (0x4002_0000, 0x8001, 0x20, 0x8001),
        (0x4602_5000, 0b1010, 0x28, 0b1010),
        (0x4600_7820, 1 << 15, 0x14, 1 << 30),
        (0x4600_7820, 1 << 2, 0x14, 1 << 30),
    ] {
        assert_eq!(b.hidden(Aware::Dbgmcu, offset, NON_SECURE), 0);
        b.poke(register, value);
        assert_eq!(b.hidden(Aware::Dbgmcu, offset, NON_SECURE), bits, "{register:#x}");
        b.poke(register, 0);
    }
    // The core's Secure code writes them.
    b.poke(TZSC1 + 0x10, 1);
    b.store(DBGMCU + 0x08, 1);
    assert_eq!(b.load(DBGMCU + 0x08), 1);
}

// ---- the SAES ----

const SAES: u32 = 0x420C_0C00;

/// The SAES, which is not secure, after its fetch of a random number.
fn saes() -> Bench {
    let mut b = bench();
    // SHSION, and SAESEN and RNGEN of RCC_AHB2ENR1.
    let old = b.peek(RCC);
    b.poke(RCC, old | 1 << 14);
    b.pass(100);
    let old = b.peek(RCC + AHB2ENR1);
    b.poke(RCC + AHB2ENR1, old | 1 << 20 | 1 << 18);
    b.pass(100);
    b
}

/// Write a key of 128 bits by the SAES's address `at`, and set EN.
fn saes_key(b: &mut Bench, at: u32, cr: u32) {
    b.store(at + saes::reg::CR, cr);
    for x in 0..4 {
        b.store(at + saes::reg::KEYR0 + 4 * x, x);
    }
    b.store(at + saes::reg::CR, cr | saes::EN);
}

/// RM section 50.7.1, of KEYPROT: "When KEYVALID is set, key error flag (KEIF)
/// is set when an access to any registers is detected, this access having a
/// security context (for example, secure, nonsecure) that does not match the
/// one of the application that loaded the key", where without it "application
/// can transfer the ownership of the SAES". Section 50.7.18: "In this case,
/// KEYVALID and EN bits are cleared."
///
/// Section 50.7.18 has only the accesses to SAES_CR and SAES_DOUTR do so. The
/// model goes by section 50.7.1, as section 50.4.15 has it of "accessing the
/// SAES".
#[test]
fn a_key_of_the_saes_is_protected_from_the_other_state() {
    for (owner, other) in [(SAES, SAES + OFFSET), (SAES + OFFSET, SAES)] {
        let mut b = saes();
        saes_key(&mut b, owner, 0);
        assert_eq!(b.load(other + saes::reg::SR), saes::KEYVALID);
        assert_eq!(b.load(other + saes::reg::CR), saes::EN);
        for (register, reads) in [
            (saes::reg::CR, true),
            (saes::reg::SR, true),
            (saes::reg::DOUTR, true),
            (saes::reg::DINR, false),
            (saes::reg::IER, false),
        ] {
            let mut b = saes();
            saes_key(&mut b, owner, saes::KEYPROT);
            assert_eq!(b.load(owner + saes::reg::SR), saes::KEYVALID);
            assert_eq!(b.load(owner + saes::reg::CR), saes::KEYPROT | saes::EN);
            assert_eq!(b.load(owner + saes::reg::ISR), 0);
            if reads {
                let expected = if register == saes::reg::CR { saes::KEYPROT } else { 0 };
                assert_eq!(b.load(other + register), expected, "{register:#x}");
            } else {
                b.store(other + register, 0);
            }
            assert_eq!(b.load(owner + saes::reg::ISR), saes::KEIF, "{register:#x}");
            assert_eq!(b.load(owner + saes::reg::SR), 0, "{register:#x}");
            assert_eq!(b.load(owner + saes::reg::CR), saes::KEYPROT, "{register:#x}");
        }
    }
}

/// EN "re-initializes the SAES peripheral" (section 50.7.1), so the calculation
/// that such an access finds has no result.
#[test]
fn a_key_error_ends_the_calculation() {
    let mut b = saes();
    saes_key(&mut b, SAES + OFFSET, saes::KEYPROT);
    for _ in 0..4 {
        b.store(SAES + OFFSET + saes::reg::DINR, 0);
    }
    b.load(SAES + saes::reg::SR);
    b.pass(100);
    assert_eq!(b.load(SAES + OFFSET + saes::reg::ISR), saes::KEIF);
}

/// RM section 50.4.12: "Secure SAES uses secure DHUK. Nonsecure SAES uses
/// nonsecure DHUK", and "KEYSEL\[2:0\] values different from zero (normal key)
/// automatically protect the key registers".
#[test]
fn each_state_has_a_dhuk_of_its_own() {
    let encrypted = [SAES, SAES + OFFSET].map(|at| {
        let mut b = saes();
        b.store(at + saes::reg::CR, saes::DHUK);
        b.pass(50);
        b.store(at + saes::reg::CR, saes::DHUK | saes::EN);
        for _ in 0..4 {
            b.store(at + saes::reg::DINR, 0);
        }
        b.pass(50);
        let word = b.load(at + saes::reg::DOUTR);
        assert_eq!(b.load(at + saes::reg::ISR), saes::CCF);
        b.load(SAES + SAES + OFFSET - at);
        assert_eq!(b.load(at + saes::reg::ISR), saes::CCF | saes::KEIF);
        word
    });
    assert_ne!(encrypted[0], encrypted[1]);
}
