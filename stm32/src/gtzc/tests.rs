//! Tests of the GTZCs on a whole STM32U545.
//!
//! The core makes the accesses. Those of the test are a debugger's, which are
//! Secure and privileged, and reach the memories whatever the GTZC says.
//!
//! RM is RM0456 rev 7.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;

use super::*;
use crate::PeripheralDescription;
use crate::octospi::{reg, tests as octospi};
use crate::stm32u545::{Config, device};
use crate::trustzone::tests::{Bench, with_trustzone};

mod u585;
mod u595;
mod u599;

/// RM table 6.
const TZSC1: u32 = 0x4003_2400;
const TZIC1: u32 = 0x4003_2800;
const MPCBB1: u32 = 0x4003_2C00;
const MPCBB2: u32 = 0x4003_3000;
const TZSC2: u32 = 0x4602_3000;
const TZIC2: u32 = 0x4602_3400;
const MPCBB4: u32 = 0x4602_3800;
/// How far the secure alias of a peripheral or an SRAM is above it.
const ALIAS: u32 = 0x1000_0000;
/// RM sections 5.6 to 5.11.
const SECCFGR1: u32 = 0x10;
const PRIVCFGR1: u32 = 0x20;
const SR1: u32 = 0x10;
const FCR1: u32 = 0x20;
const MPCWM1: u32 = 0x40;
const MPCWM4: u32 = 0x70;
const CFGLOCKR1: u32 = 0x10;
const SECCFGR0: u32 = 0x100;
const PRIVCFGR0: u32 = 0x200;
const SRWILADIS: u32 = 1 << 31;
/// GTZC's interrupt line: RM table 186.
const IRQ: u32 = 8;

const ALL: Rights = Rights::ALL;
const SECURE_USER: Rights = Rights { secure: true, privileged: false };
const NON_SECURE: Rights = Rights { secure: false, privileged: true };
const USER: Rights = Rights { secure: false, privileged: false };

/// The SECCFGRx, in the order of [`State`], and the TZIC and the offset of the
/// IERx with the same bits.
const REGISTER_PLACES: [(u32, u32); 6] =
    [(TZIC1, 0), (TZIC1, 4), (TZIC1, 8), (TZIC1, 12), (TZIC2, 0), (TZIC2, 4)];

impl Bench {
    /// A chip with TrustZone on and the GTZCs clocked, on which the core makes
    /// Non-secure accesses outside the secure aliases.
    pub fn protected() -> Bench {
        Bench::protected_of(with_trustzone())
    }

    pub(crate) fn protected_of(config: Config) -> Bench {
        let mut b = Bench::of(config);
        b.gtzc_enable();
        b.non_secure(0x0A00_0000, 0x0BFF_FFFF);
        // Region 1 of the SAU.
        b.store(0xE000_EDD8, 1);
        b.store(0xE000_EDDC, 0x2000_0000);
        b.store(0xE000_EDE0, 0x4FFF_FFE1);
        b
    }

    /// A chip with TrustZone off and the GTZCs clocked.
    fn open() -> Bench {
        let mut b = Bench::of(Config::new(device()));
        b.gtzc_enable();
        b
    }

    pub fn poke(&mut self, addr: u32, value: u32) {
        self.mcu.write(addr, Size::Word, value).unwrap();
    }

    pub fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    /// The flags of both TZICs, which this clears.
    pub fn events(&mut self) -> [u32; 6] {
        let flags = REGISTER_PLACES.map(|(tzic, offset)| self.peek(tzic + SR1 + offset));
        for ((tzic, offset), flags) in REGISTER_PLACES.into_iter().zip(flags) {
            self.poke(tzic + FCR1 + offset, flags);
        }
        flags
    }

    /// Whether the only illegal access since the last time was to `source`.
    #[track_caller]
    pub fn assert_event(&mut self, source: Source) {
        self.assert_events(&[source]);
    }

    /// Whether the illegal accesses since the last time were to `sources`.
    #[track_caller]
    pub fn assert_events(&mut self, sources: &[Source]) {
        let mut expected = [0; 6];
        for source in sources {
            expected[source.register] |= 1 << source.bit;
        }
        assert_eq!(self.events(), expected);
    }

    #[track_caller]
    pub fn assert_quiet(&mut self) {
        self.assert_events(&[]);
    }

    fn requests(&self) -> bool {
        let lines = self.mcu.chip.io.interrupts(self.mcu.cycles());
        *lines == microsim_core::Lines::line(IRQ)
    }
}

// ---- the peripherals ----

/// The securable peripherals in the order of the bits of
/// GTZC1_TZSC_SECCFGR1 to GTZC1_TZSC_SECCFGR3 (RM sections 5.6.2 to 5.6.4) and
/// GTZC2_TZSC_SECCFGR1 (section 5.9.2). A dash is a reserved bit, or of a
/// peripheral that the STM32U545 lacks.
pub(crate) const SECURABLE: [(usize, u32, &str); 4] = [
    (
        0,
        TZSC1 + SECCFGR1,
        "TIM2 TIM3 TIM4 TIM5 TIM6 TIM7 WWDG IWDG SPI2 - USART3 UART4 UART5 I2C1 I2C2 CRS I2C4 \
         LPTIM2 FDCAN1",
    ),
    (1, TZSC1 + SECCFGR1 + 4, "TIM1 SPI1 TIM8 USART1 TIM15 TIM16 TIM17 SAI1 - USB"),
    (
        2,
        TZSC1 + SECCFGR1 + 8,
        "MDF1 CORDIC FMAC CRC TSC - ICACHE DCACHE1 ADC1 DCMI - AES HASH RNG PKA SAES - SDMMC1 - - \
         OCTOSPI1 - RAMCFG",
    ),
    (
        4,
        TZSC2 + SECCFGR1,
        "SPI3 LPUART1 I2C3 LPTIM1 LPTIM3 LPTIM4 OPAMP COMP ADC4 VREFBUF - DAC1 ADF1",
    ),
];

/// RM sections 5.6.2 to 5.6.4 and 5.9.2: a bit of SECCFGRx makes its peripheral
/// secure, and SRx of the TZIC has the same bit for an access to it that is not
/// (sections 5.7.5 to 5.7.7 and 5.10.3).
#[test]
fn each_securable_peripheral_has_its_bit() {
    let mut b = Bench::protected();
    let mut count = 0;
    for (register, seccfgr, names) in SECURABLE {
        let mut present = 0;
        for (bit, name) in (0..).zip(names.split(' ')).filter(|&(_, name)| name != "-") {
            present |= 1 << bit;
            count += 1;
            b.poke(seccfgr, 1 << bit);
            assert_eq!(b.peek(seccfgr), 1 << bit, "{name}");
            let base = device().peripheral(name).unwrap().base;
            assert_eq!(b.try_load(base), Ok(0), "{name}");
            b.assert_event(source(register, bit));
        }
        b.poke(seccfgr, DOCUMENTED[register]);
        // "If not present, consider this bit as reserved and kept at reset
        // value."
        assert_eq!(b.peek(seccfgr), present, "{seccfgr:#x}");
        b.poke(seccfgr, 0);
    }
    // PSSI shares the bit of DCMI, and ADC12 that of ADC1.
    b.poke(TZSC1 + SECCFGR1 + 8, 1 << 9 | 1 << 8);
    for (name, bit) in [("PSSI", 9), ("ADC12", 8)] {
        assert_eq!(b.try_load(device().peripheral(name).unwrap().base), Ok(0), "{name}");
        b.assert_event(source(2, bit));
    }
    let securable = |peripheral: &&PeripheralDescription| securable(&peripheral.name).is_some();
    assert_eq!(count + 2, device().peripherals.iter().filter(securable).count());
}

/// TIM2_PSC, with TIM2 clocked.
const PSC: u32 = 0x4000_0028;

fn with_tim2(mut b: Bench) -> Bench {
    b.poke(0x4602_0C9C, 1);
    b.poke(PSC, 5);
    b
}

/// RM section 5.4.2: an illegal access reads 0 or is ignored, and one that is
/// unprivileged does so with "no illegal access event". One to a peripheral
/// that is not secure is legal in both states.
#[test]
fn a_secure_or_privileged_peripheral_takes_its_accesses_alone() {
    let mut b = with_tim2(Bench::protected());
    assert_eq!([b.load(PSC), b.load(PSC + ALIAS)], [5; 2]);
    b.poke(TZSC1 + SECCFGR1, 1);
    b.assert_quiet();
    b.store(PSC, 6);
    b.assert_event(source(0, 0));
    assert_eq!([b.load(PSC), b.load(PSC + ALIAS)], [0, 5]);
    b.assert_event(source(0, 0));
    b.poke(TZSC1 + PRIVCFGR1, 1);
    b.store(PSC + ALIAS, 7);
    b.unprivileged();
    b.store(PSC + ALIAS, 8);
    assert_eq!(b.load(PSC + ALIAS), 0);
    b.assert_quiet();
    assert_eq!(b.load(PSC), 0);
    b.assert_event(source(0, 0));
    assert_eq!(b.peek(PSC), 7);
    b.poke(TZSC1 + SECCFGR1, 0);
    assert_eq!(b.load(PSC), 0);
    b.assert_quiet();
}

/// RM section 3.5.7: "When the TrustZone is deactivated, the resource isolation
/// using privilege stays available".
#[test]
fn a_peripheral_can_be_privileged_with_trustzone_off() {
    let mut b = with_tim2(Bench::open());
    b.poke(TZSC1 + PRIVCFGR1, 1);
    assert_eq!(b.load(PSC), 5);
    b.unprivileged();
    b.store(PSC, 6);
    assert_eq!(b.load(PSC), 0);
    assert_eq!(b.peek(PSC), 5);
    b.poke(TZSC1 + PRIVCFGR1, 0);
    assert_eq!(b.load(PSC), 5);
}

/// RM section 5.6.2: SECCFGRx is "Write-secure access only", with the bit of a
/// peripheral that is privileged for privileged code. "Read accesses are
/// authorized for any type of transactions".
#[test]
fn seccfgr_is_for_secure_code_to_write() {
    let own = source(3, 14);
    for (tzsc, own) in [(TZSC1, own), (TZSC2, source(5, 14))] {
        let mut b = Bench::protected();
        let seccfgr = tzsc + SECCFGR1;
        b.store(seccfgr + ALIAS, 0b111);
        b.assert_quiet();
        b.store(seccfgr, 0);
        b.assert_event(own);
        assert_eq!(b.load(seccfgr), 0b111);
        b.poke(tzsc + PRIVCFGR1, 0b10);
        b.unprivileged();
        b.store(seccfgr + ALIAS, 0b1000);
        assert_eq!([b.load(seccfgr), b.load(seccfgr + ALIAS)], [0b1010; 2]);
        b.assert_quiet();
    }
}

/// RM section 5.6.5: PRIVCFGRx is for privileged code to write, with the bit of
/// a peripheral that is secure for Secure code.
#[test]
fn privcfgr_is_for_privileged_code_to_write() {
    for tzsc in [TZSC1, TZSC2] {
        let mut b = Bench::protected();
        let privcfgr = tzsc + PRIVCFGR1;
        b.poke(tzsc + SECCFGR1, 0b10);
        b.store(privcfgr, 0b111);
        assert_eq!(b.load(privcfgr), 0b101);
        b.store(privcfgr + ALIAS, 0b10);
        assert_eq!(b.load(privcfgr), 0b10);
        b.store(privcfgr, 0b1);
        assert_eq!(b.load(privcfgr), 0b11);
        b.unprivileged();
        for addr in [privcfgr, privcfgr + ALIAS] {
            b.store(addr, 0);
            assert_eq!(b.load(addr), 0b11);
        }
        b.assert_quiet();
    }
}

/// RM section 5.6.1: LCK, for Secure and privileged code, locks both kinds
/// until a reset.
#[test]
fn lck_keeps_the_registers_until_a_reset() {
    for (tzsc, own) in [(TZSC1, source(3, 14)), (TZSC2, source(5, 14))] {
        let mut b = Bench::protected();
        for offset in [SECCFGR1, PRIVCFGR1] {
            b.poke(tzsc + offset, 1);
        }
        b.store(tzsc, 1);
        b.assert_event(own);
        assert_eq!(b.load(tzsc + ALIAS), 0);
        b.store(tzsc + ALIAS, 1);
        b.store(tzsc + ALIAS, 0);
        assert_eq!([b.load(tzsc + ALIAS), b.load(tzsc)], [1, 0]);
        b.assert_event(own);
        for offset in [SECCFGR1, PRIVCFGR1] {
            b.store(tzsc + offset + ALIAS, 0);
            assert_eq!(b.peek(tzsc + offset), 1);
        }
        b.unprivileged();
        assert_eq!(b.load(tzsc + ALIAS), 0);
        b.assert_quiet();
        b.mcu.reset(Reset::Software).unwrap();
        b.mcu.advance_to(b.mcu.now() + Time::from_ms(2)).unwrap();
        b.gtzc_enable();
        for offset in [0, SECCFGR1, PRIVCFGR1] {
            assert_eq!(b.peek(tzsc + offset), 0, "{offset:#x}");
        }
        b.poke(tzsc + SECCFGR1, 1);
        assert_eq!(b.peek(tzsc + SECCFGR1), 1);
    }
}

// ---- the SRAMs ----

/// A block of each SRAM, not the first: its address, its place on the C-bus,
/// its MPCBB, the super-block and the bit, and the source.
const BLOCKS: [(u32, Option<u32>, u32, u32, u32, Source); 5] = [
    (0x2000_0600, Some(0x0A00_0600), MPCBB1, 0, 3, SRAM1),
    // The last block of page 1 of SRAM1, and the first of page 3.
    (0x2000_FE00, Some(0x0A00_FE00), MPCBB1, 3, 31, SRAM1),
    (0x2002_0000, Some(0x0A02_0000), MPCBB1, 8, 0, SRAM1),
    // In page 2 of SRAM2.
    (0x2003_C200, Some(0x0A03_C200), MPCBB2, 3, 1, SRAM2),
    (0x2800_0400, None, MPCBB4, 0, 2, SRAM4),
];

/// RM section 5.8.4: with its SECy clear, a block takes "Nonsecure access
/// only", and with it set "Secure access only". Each has 512 bytes.
#[test]
fn a_block_takes_the_accesses_of_its_state_alone() {
    for config in [with_trustzone(), with_trustzone().option("SRAM2_ECC", 0)] {
        for (addr, code, mpcbb, super_block, bit, source) in BLOCKS {
            let mut b = Bench::protected_of(config.clone());
            let last = addr + BLOCK - 4;
            for at in [addr - 4, addr, last, last + 4] {
                b.store(at + ALIAS, at);
            }
            b.poke(mpcbb + SECCFGR0 + 4 * super_block, !(1 << bit));
            for at in [Some(addr), Some(last), code].into_iter().flatten() {
                b.assert_quiet();
                assert_eq!(b.load(at), if at == last { last } else { addr }, "{at:#x}");
                b.store(at, 7);
                b.assert_quiet();
                let secure = at + if at < 0x2000_0000 { 0x0400_0000 } else { ALIAS };
                assert_eq!(b.load(secure), 0, "{secure:#x}");
                b.assert_event(source);
                b.store(secure, 8);
                b.assert_event(source);
                assert_eq!(b.load(at), 7);
                b.store(at, if at == last { last } else { addr });
            }
            for at in [addr - 4, last + 4] {
                assert_eq!([b.load(at), b.load(at + ALIAS)], [0, at], "{at:#x}");
                b.assert_event(source);
                b.store(at, 9);
                b.assert_event(source);
                assert_eq!(b.load(at + ALIAS), at);
            }
        }
    }
}

/// RM section 5.8.5: with its PRIVy set, a block takes privileged accesses
/// alone, with TrustZone off too. Section 3.5.7 has the others silent.
#[test]
fn a_privileged_block_is_closed_to_unprivileged_code() {
    for (addr, code, mpcbb, super_block, bit, _) in BLOCKS {
        for has_trustzone in [false, true] {
            let mut b = if has_trustzone { Bench::protected() } else { Bench::open() };
            let alias = if has_trustzone { ALIAS } else { 0 };
            b.poke(addr, 5);
            b.poke(addr + BLOCK, 6);
            b.poke(mpcbb + PRIVCFGR0 + 4 * super_block, 1 << bit);
            // The block after the last of a super-block has its own register.
            if has_trustzone && bit == 31 {
                b.poke(mpcbb + PRIVCFGR0 + 4 * super_block + 4, 0);
            }
            assert_eq!(b.load(addr + alias), 5);
            b.unprivileged();
            assert_eq!([b.load(addr + alias), b.load(addr + BLOCK + alias)], [0, 6], "{addr:#x}");
            b.store(addr + alias, 7);
            if let Some(code) = code.filter(|_| !has_trustzone) {
                assert_eq!(b.load(code), 0);
                b.store(code, 7);
            }
            if has_trustzone {
                b.assert_quiet();
            }
            assert_eq!(b.peek(addr), 5);
            b.poke(mpcbb + PRIVCFGR0 + 4 * super_block, 0);
            assert_eq!(b.load(addr + alias), 5);
        }
    }
}

/// RM section 5.8.1: SRWILADIS has blocks that are not secure take Secure reads
/// and writes. "Secure fetch on nonsecure block is always considered illegal".
#[test]
fn srwiladis_opens_non_secure_blocks_to_secure_data_accesses() {
    for (addr, _, mpcbb, super_block, bit, source) in BLOCKS {
        let mut b = Bench::protected();
        // Two instructions, "b ." both.
        b.poke(addr, 0xE7FE_E7FE);
        b.poke(mpcbb + SECCFGR0 + 4 * super_block, !(1 << bit));
        b.poke(mpcbb + PRIVCFGR0 + 4 * super_block, 0);
        assert_eq!(b.load(addr + ALIAS), 0);
        b.assert_event(source);
        b.poke(mpcbb, SRWILADIS);
        assert_eq!([b.load(addr), b.load(addr + ALIAS)], [0xE7FE_E7FE; 2]);
        b.store(addr + ALIAS, 0xE7FE_BF00);
        assert_eq!(b.load(addr), 0xE7FE_BF00);
        // It opens no secure block to Non-secure code.
        assert_eq!(b.load(addr + BLOCK), 0);
        b.assert_event(source);
        let error = b.run(addr + ALIAS, 0, 0).unwrap_err();
        assert!(error.contains("a fetch from memory that refuses code"), "{error}");
    }
}

/// The same with the ECC of SRAM2 on, which has a model of its own then.
#[test]
fn srwiladis_opens_sram2_with_ecc_too() {
    let mut b = Bench::protected_of(with_trustzone().option("SRAM2_ECC", 0));
    let (addr, _, mpcbb, super_block, bit, source) = BLOCKS[3];
    b.poke(mpcbb + SECCFGR0 + 4 * super_block, !(1 << bit));
    b.poke(mpcbb + PRIVCFGR0 + 4 * super_block, 0);
    b.store(addr, 0x1234_5678);
    assert_eq!(b.load(addr + ALIAS), 0);
    b.assert_event(source);
    b.poke(mpcbb, SRWILADIS);
    assert_eq!(b.load(addr + ALIAS), 0x1234_5678);
    b.assert_quiet();
}

/// The same of a block with code that is secure, or privileged. The core
/// fetches from the first, and from the second with privilege.
#[test]
fn a_fetch_from_a_block_of_another_state_or_privilege_stops_the_run() {
    for (is_privileged, runs) in [(false, true), (true, false)] {
        let mut b = Bench::protected();
        b.poke(0x2000_0600, 0xE7FE_E7FE);
        b.poke(MPCBB1 + PRIVCFGR0, u32::from(is_privileged) << 3);
        b.run(0x3000_0600, 0, 0).unwrap();
        b.unprivileged();
        assert_eq!(b.run(0x3000_0600, 0, 0).is_ok(), runs);
    }
}

/// RM sections 5.8.4, 5.8.5 and 5.11.3: after a reset, all blocks are secure
/// and privileged with TrustZone on, and none is with it off. The registers of
/// the super-blocks that an SRAM does not have are a fault (table 32).
#[test]
fn the_blocks_are_secure_and_privileged_after_a_reset() {
    for (mpcbb, count) in [(MPCBB1, 12), (MPCBB2, 4), (MPCBB4, 1)] {
        for (mut b, value) in [(Bench::protected(), u32::MAX), (Bench::open(), 0)] {
            for _ in 0..2 {
                for index in 0..count {
                    for first in [SECCFGR0, PRIVCFGR0] {
                        assert_eq!(b.peek(mpcbb + first + 4 * index), value);
                        b.poke(mpcbb + first + 4 * index, 0x5555_5555);
                    }
                }
                for first in [SECCFGR0, PRIVCFGR0] {
                    b.mcu.read(mpcbb + first + 4 * count, Size::Word).unwrap_err();
                    b.mcu.write(mpcbb + first + 4 * count, Size::Word, 0).unwrap_err();
                }
                b.mcu.reset(Reset::Software).unwrap();
                b.mcu.advance_to(b.mcu.now() + Time::from_ms(2)).unwrap();
                b.gtzc_enable();
            }
        }
    }
}

/// The SRAMs follow their registers at a reset.
#[test]
fn a_reset_makes_the_srams_secure_again() {
    let mut b = Bench::protected();
    for (mpcbb, addr) in [(MPCBB1, 0x2000_0000), (MPCBB2, 0x2003_0000), (MPCBB4, 0x2800_0000)] {
        b.poke(mpcbb + SECCFGR0, 0);
        b.poke(addr, 5);
        assert_eq!(b.load(addr), 5);
    }
    b.mcu.reset(Reset::Software).unwrap();
    b.mcu.advance_to(b.mcu.now() + Time::from_ms(2)).unwrap();
    b.gtzc_enable();
    b.non_secure(0x2000_0000, 0x2FFF_FFFF);
    for (addr, source) in [(0x2000_0000, SRAM1), (0x2003_0000, SRAM2), (0x2800_0000, SRAM4)] {
        assert_eq!(b.load(addr), 0);
        b.assert_event(source);
    }
}

/// RM sections 5.8.4 and 5.8.5: SECCFGRx is for Secure code to write, with the
/// bit of a privileged block for privileged code. PRIVCFGRx is for privileged
/// code, with the bit of a secure block for Secure code. "Any read is allowed."
#[test]
fn the_registers_of_the_blocks_go_by_state_and_privilege() {
    let own = [(MPCBB1, source(3, 25)), (MPCBB2, source(3, 27)), (MPCBB4, source(5, 25))];
    for (mpcbb, own) in own {
        let mut b = Bench::protected();
        let (seccfgr, privcfgr) = (mpcbb + SECCFGR0, mpcbb + PRIVCFGR0);
        b.poke(seccfgr, 0b0110);
        b.store(seccfgr, 0);
        b.assert_event(own);
        assert_eq!(b.load(seccfgr), 0b0110);
        b.store(privcfgr, 0b1010);
        b.assert_quiet();
        assert_eq!([b.load(privcfgr), b.load(privcfgr + ALIAS)], [0b1110; 2]);
        b.store(privcfgr + ALIAS, 0b0100);
        assert_eq!(b.load(privcfgr), 0b0100);
        b.unprivileged();
        b.store(privcfgr + ALIAS, 0);
        b.store(privcfgr, 0);
        assert_eq!(b.load(privcfgr), 0b0100);
        b.store(seccfgr + ALIAS, 0b0001);
        assert_eq!(b.load(seccfgr), 0b0101);
        b.assert_quiet();
    }
}

/// RM sections 5.8.1 and 5.8.2: CR and CFGLOCKR1 are for Secure and privileged
/// code. GLOCK keeps CR, and SPLCKy the registers of super-block y, until a
/// reset.
#[test]
fn the_locks_of_an_mpcbb_hold_until_a_reset() {
    let own = [(MPCBB1, source(3, 25), 12), (MPCBB2, source(3, 27), 4), (MPCBB4, source(5, 25), 1)];
    for (mpcbb, own, count) in own {
        let mut b = Bench::protected();
        let last = 4 * (count - 1);
        for register in [mpcbb, mpcbb + CFGLOCKR1] {
            b.store(register, 1);
            b.assert_event(own);
            assert_eq!(b.load(register), 0);
            b.assert_event(own);
        }
        b.store(mpcbb + ALIAS, SRWILADIS | 1 << 30);
        assert_eq!(b.load(mpcbb + ALIAS), SRWILADIS | 1 << 30);
        b.store(mpcbb + ALIAS, 1 << 30 | 1);
        b.store(mpcbb + ALIAS, SRWILADIS);
        assert_eq!(b.load(mpcbb + ALIAS), 1 << 30 | 1);
        assert_eq!(b.load(mpcbb), 0);
        b.assert_event(own);
        b.store(mpcbb + CFGLOCKR1 + ALIAS, 1 << (count - 1));
        b.store(mpcbb + CFGLOCKR1 + ALIAS, 0);
        assert_eq!(b.load(mpcbb + CFGLOCKR1 + ALIAS), 1 << (count - 1));
        for first in [SECCFGR0, PRIVCFGR0] {
            b.store(mpcbb + first + last + ALIAS, 0);
            assert_eq!(b.peek(mpcbb + first + last), u32::MAX);
            if count > 1 {
                b.store(mpcbb + first + ALIAS, 0);
                assert_eq!(b.peek(mpcbb + first), 0);
            }
        }
        b.unprivileged();
        assert_eq!([b.load(mpcbb + ALIAS), b.load(mpcbb + CFGLOCKR1 + ALIAS)], [0; 2]);
        b.assert_quiet();
        b.mcu.reset(Reset::Software).unwrap();
        b.mcu.advance_to(b.mcu.now() + Time::from_ms(2)).unwrap();
        b.gtzc_enable();
        assert_eq!([b.peek(mpcbb), b.peek(mpcbb + CFGLOCKR1)], [0; 2]);
        b.poke(mpcbb + SECCFGR0 + last, 0);
        assert_eq!(b.peek(mpcbb + SECCFGR0 + last), 0);
    }
}

/// The core splits an unaligned access, and each part goes by its own block.
#[test]
fn an_unaligned_access_goes_by_both_of_its_blocks() {
    let mut b = Bench::protected();
    b.poke(MPCBB1 + SECCFGR0, !(1 << 3));
    b.poke(0x2000_05FC, 0x2222_1111);
    b.poke(0x2000_0600, 0x4444_3333);
    assert_eq!(b.load(0x2000_05FE), 0x3333_0000);
    b.assert_event(SRAM1);
    assert_eq!(b.load(0x3000_05FE), 0x2222);
    b.assert_event(SRAM1);
}

// ---- the watermarks ----

const BACKUP: u32 = 0x4003_6400;

/// RM section 5.4.3 and table 31: MPCWM4 has a sub-region of the backup SRAM in
/// units of 32 bytes. Outside it, the memory is "secure-privileged".
#[test]
fn a_watermark_opens_a_part_of_the_backup_sram() {
    let mut b = Bench::protected();
    b.backup_sram_enable();
    let (first, last) = (BACKUP + 3 * 32, BACKUP + 5 * 32 - 4);
    for addr in [first - 4, first, last, last + 4] {
        b.store(addr + ALIAS, addr);
        assert_eq!(b.load(addr), 0);
        b.assert_event(BACKUP_SRAM);
    }
    b.poke(TZSC1 + MPCWM4 + 4, 3 | 2 << 16);
    b.poke(TZSC1 + MPCWM4, tzsc::SREN | tzsc::PRIV);
    for addr in [first, last] {
        assert_eq!(b.load(addr), addr);
        b.store(addr, addr + 1);
        b.assert_quiet();
        // RM section 5.6.8: "Only nonsecure data accesses are granted".
        assert_eq!(b.load(addr + ALIAS), 0);
        b.assert_event(BACKUP_SRAM);
        assert_eq!(b.load(addr), addr + 1);
    }
    for addr in [first - 4, last + 4] {
        b.store(addr, 0);
        b.assert_event(BACKUP_SRAM);
        assert_eq!(b.load(addr + ALIAS), addr);
    }
    b.unprivileged();
    assert_eq!(b.load(first), 0);
    b.assert_quiet();
    b.poke(TZSC1 + MPCWM4, tzsc::SREN);
    assert_eq!(b.load(first), first + 1);
    b.poke(TZSC1 + MPCWM4, tzsc::SREN | tzsc::SEC);
    assert_eq!(b.load(first + ALIAS), first + 1);
    // Without a sub-region, the rule of the whole memory applies.
    b.poke(TZSC1 + MPCWM4, tzsc::SEC);
    assert_eq!(b.load(first + ALIAS), 0);
    b.assert_quiet();
}

/// The backup SRAM is open with TrustZone off, and the watermarks "are not
/// accessible" (RM section 5.4.6).
#[test]
fn the_watermarks_do_nothing_with_trustzone_off() {
    let mut b = Bench::open();
    b.backup_sram_enable();
    b.poke(BACKUP, 5);
    for offset in [MPCWM4 + 4, MPCWM4, MPCWM1, MPCWM1 + 4, MPCWM1 + 8, MPCWM1 + 12] {
        b.poke(TZSC1 + offset, 1);
        assert_eq!(b.peek(TZSC1 + offset), 0, "{offset:#x}");
    }
    b.unprivileged();
    assert_eq!(b.load(BACKUP), 5);
    b.store(BACKUP, 6);
    assert_eq!(b.peek(BACKUP), 6);
}

/// RM sections 5.6.8 to 5.6.10: a length that reaches beyond the memory
/// saturates, one of 0 clears SREN, and SRLOCK keeps a sub-region until a
/// reset.
#[test]
fn a_watermark_saturates_and_locks() {
    // The registers of a sub-region, and the units of its memory.
    for (config, units) in [(MPCWM1, 2048), (MPCWM1 + 8, 2048), (MPCWM4, 64)] {
        let mut b = Bench::protected();
        let (config, extent) = (TZSC1 + config, TZSC1 + config + 4);
        assert_eq!([b.peek(config), b.peek(extent)], [0; 2]);
        b.poke(config, 0x301);
        assert_eq!(b.peek(config), 0x300, "SREN without a length");
        b.poke(extent, 10 | 0xFFF << 16);
        assert_eq!(b.peek(extent), 10 | (units - 10) << 16);
        b.poke(extent, (units - 1) | 1 << 16);
        assert_eq!(b.peek(extent), (units - 1) | 1 << 16);
        b.poke(config, 0x301);
        assert_eq!(b.peek(config), 0x301);
        b.poke(extent, 7);
        assert_eq!([b.peek(config), b.peek(extent)], [0x300, 7]);
        for register in [config, extent] {
            assert_eq!(b.load(register), 0);
            b.assert_event(source(3, 14));
            b.store(register, 1);
            b.assert_event(source(3, 14));
        }
        b.poke(extent, 1 << 16);
        b.poke(config, 0b11);
        b.poke(config, 0);
        b.poke(extent, 0);
        assert_eq!([b.peek(config), b.peek(extent)], [0b11, 1 << 16]);
        b.unprivileged();
        assert_eq!(b.load(config + ALIAS), 0);
        b.assert_quiet();
        b.mcu.reset(Reset::Software).unwrap();
        b.mcu.advance_to(b.mcu.now() + Time::from_ms(2)).unwrap();
        b.gtzc_enable();
        assert_eq!([b.peek(config), b.peek(extent)], [0; 2]);
    }
}

/// RM tables 36 and 37: where sub-regions A and B overlap, "Nonsecure" and
/// "Unprivileged" win.
#[test]
fn an_overlap_of_two_sub_regions_takes_the_weaker_rule() {
    let mut state = State::new(device(), true);
    let unit = 0x2_0000;
    let base = 0x9000_0000;
    let part = |config, start, length| SubRegion { config: config | tzsc::SREN, start, length };
    for [a, b] in [[0, 0], [0, 1], [1, 0], [1, 1]] {
        for (bit, denied) in [(tzsc::SEC, NON_SECURE), (tzsc::PRIV, USER)] {
            state.watermarked[0].parts = [part(a * bit, 1, 2), part(b * bit, 2, 2)];
            for (at, bits) in [(1, a), (2, a & b), (3, b)] {
                for addr in [base + at * unit, base + (at + 1) * unit - 4] {
                    let (source, verdict) = state.memory(addr, denied).unwrap();
                    assert_eq!(source, OCTOSPI1_MEMORY);
                    assert_eq!(verdict == Verdict::Open, bits == 0, "{a} {b} {at}");
                }
            }
            for addr in [base, base + unit - 1, base + 4 * unit] {
                assert_eq!(state.memory(addr, ALL), Some((OCTOSPI1_MEMORY, Verdict::Open)));
                assert_eq!(state.memory(addr, SECURE_USER).unwrap().1, Verdict::Denied);
                assert_eq!(state.memory(addr, NON_SECURE).unwrap().1, Verdict::Illegal);
            }
        }
    }
    assert_eq!(state.memory(base - 1, ALL), None);
    assert_eq!(state.memory(base + 0x1000_0000, ALL), None);
}

/// A chip of `config` with a memory on OCTOSPI1, which is mapped.
fn with_memory(config: Config) -> Bench {
    let Bench { mcu, has_trustzone } = Bench::of(config);
    let mut b = octospi::board(mcu);
    b.set(reg::DCR1, octospi::SIZED).set(reg::DCR2, 1).map(0);
    let mut b = Bench { mcu: b.mcu, has_trustzone };
    b.gtzc_enable();
    b
}

impl Bench {
    /// Load from the memory of OCTOSPI1, which takes some time.
    #[track_caller]
    fn load_slowly(&mut self, addr: u32) -> u32 {
        self.load(addr);
        self.mcu.advance_to(self.mcu.now() + Time::from_us(100)).unwrap();
        self.mcu.cpu.r[2]
    }
}

/// RM section 5.6.8 and table 31: MPCWM1 has the memory of OCTOSPI1 in units of
/// 128 Kbytes, and SECCFGR3 has its registers.
#[test]
fn the_memory_of_octospi1_goes_by_its_watermarks() {
    let mut b = with_memory(with_trustzone());
    let (closed, open) = (0x9000_0000, 0x9002_0000);
    let word = |addr| octospi::word(addr - 0x9000_0000);
    assert_eq!([b.load_slowly(closed), b.load_slowly(open)], [word(closed), word(open)]);
    b.poke(TZSC1 + MPCWM1 + 12, 1 | 1 << 16);
    b.poke(TZSC1 + MPCWM1 + 8, tzsc::SREN);
    // Secure code reaches the part that is not secure no more.
    assert_eq!(b.load_slowly(open), 0);
    b.assert_event(OCTOSPI1_MEMORY);
    b.non_secure(0x9000_0000, 0x9FFF_FFFF);
    assert_eq!(
        [b.load_slowly(open), b.load_slowly(open + 0x1_FFFC)],
        [word(open), word(open + 0x1_FFFC)]
    );
    b.assert_quiet();
    for addr in [closed + 0x1_FFFC, open + 0x2_0000] {
        assert_eq!(b.load_slowly(addr), 0);
        b.assert_event(OCTOSPI1_MEMORY);
        b.store(addr, 0);
        b.assert_event(OCTOSPI1_MEMORY);
    }
    // The registers are open until SECCFGR3 closes them.
    let ccr = 0x420D_1400 + reg::CCR;
    b.non_secure(0x4000_0000, 0x4FFF_FFFF);
    assert_ne!(b.load(ccr), 0);
    b.poke(TZSC1 + SECCFGR1 + 8, 1 << 20);
    assert_eq!(b.load(ccr), 0);
    b.assert_event(source(2, 20));
    b.unprivileged();
    assert_ne!(b.load(ccr + ALIAS), 0);
}

/// A refused fetch would be a bus error (RM section 5.4.2), but looks like the
/// read of a halfword.
#[test]
fn a_refused_halfword_of_octospi1s_memory_is_a_fault() {
    let mut b = with_memory(with_trustzone());
    b.poke(TZSC1 + MPCWM1 + 4, 1 << 16);
    b.poke(TZSC1 + MPCWM1, tzsc::SREN);
    let error = b.run(0x9000_0000, 0, 0).unwrap_err();
    assert!(error.contains("a halfword read by the core, which may be a fetch"), "{error}");
    b.assert_event(OCTOSPI1_MEMORY);
    // One of the debugger is no fetch, and neither is a write, by "strh r1,
    // [r0]".
    assert_eq!(b.mcu.read(0x9000_0000, Size::Half).unwrap(), 0);
    b.poke(0x2000_0000, 0xE7FE_8001);
    b.run(0x3000_0000, 0x9000_0000, 5).unwrap();
    b.assert_event(OCTOSPI1_MEMORY);
}

/// The memory is open with TrustZone off.
#[test]
fn the_memory_of_octospi1_is_open_with_trustzone_off() {
    let mut b = with_memory(Config::new(device()));
    b.unprivileged();
    assert_eq!(b.load_slowly(0x9000_0000), octospi::word(0));
}

// ---- the TZICs ----

/// RM section 5.4.5: "On unmasked illegal event, TZIC generates the GTZC_IRQn
/// interrupt". A flag is set whether it is enabled or not, and a 1 in FCRx
/// clears it.
#[test]
fn an_enabled_flag_requests_the_interrupt() {
    // CRS and SPI3.
    for (tzsc, tzic, bit, name) in [(TZSC1, TZIC1, 15, "CRS"), (TZSC2, TZIC2, 0, "SPI3")] {
        let mut b = Bench::protected();
        let base = device().peripheral(name).unwrap().base;
        b.poke(tzsc + SECCFGR1, 1 << bit);
        b.load(base);
        assert_eq!((b.peek(tzic + SR1), b.requests()), (1 << bit, false));
        b.store(tzic + ALIAS, 1 << bit);
        assert_eq!((b.load(tzic + ALIAS), b.requests()), (1 << bit, true));
        // Read-only, and write-only.
        b.store(tzic + SR1 + ALIAS, 0);
        assert_eq!(b.load(tzic + FCR1 + ALIAS), 0);
        b.store(tzic + FCR1 + ALIAS, 1 << 1);
        assert!(b.requests());
        b.store(tzic + FCR1 + ALIAS, 1 << bit);
        assert_eq!((b.load(tzic + SR1 + ALIAS), b.requests()), (0, false));
        b.load(base);
        assert!(b.requests());
        b.mcu.reset(Reset::Software).unwrap();
        assert!(!b.requests());
        b.mcu.advance_to(b.mcu.now() + Time::from_ms(2)).unwrap();
        b.gtzc_enable();
        assert_eq!([b.peek(tzic), b.peek(tzic + SR1)], [0; 2]);
    }
}

/// RM section 5.4.5: "For each illegal event source, a status flag and a clear
/// bit exist".
#[test]
fn a_flag_stays_as_another_is_set() {
    let mut b = Bench::protected();
    // TIM2 and CRS.
    b.poke(TZSC1 + SECCFGR1, 1 << 0 | 1 << 15);
    b.load(device().peripheral("TIM2").unwrap().base);
    b.load(device().peripheral("CRS").unwrap().base);
    assert_eq!(b.peek(TZIC1 + SR1), 1 << 0 | 1 << 15);
}

/// RM sections 5.7.1 to 5.7.4, 5.10.1 and 5.10.2: IERx have a bit for each
/// source. Those of what the chip lacks stay 0.
#[test]
fn the_tzics_have_the_sources_of_the_chip() {
    let mut b = Bench::protected();
    let present = |names: &str| {
        let names = (0..).zip(names.split(' '));
        names.filter(|&(_, name)| name != "-").fold(0, |bits, (bit, _): (u32, _)| bits | 1 << bit)
    };
    // SECCFGR1 to SECCFGR3 have the same bits. Section 5.7.4: GPDMA1,
    // FLASH_REG, FLASH, OTFDEC1, TZSC1, TZIC1, OCTOSPI1_MEM, BKPSRAM, SRAM1,
    // MPCBB1_REG, SRAM2 and MPCBB2_REG.
    let fourth = [0, 1, 2, 3, 14, 15, 16, 18, 24, 25, 26, 27];
    // Section 5.10.2: SYSCFG, RTC, TAMP, PWR, RCC, LPDMA1, EXTI, TZSC2, TZIC2,
    // SRAM4 and MPCBB4_REG.
    let sixth = [0, 1, 2, 3, 4, 5, 6, 14, 15, 24, 25];
    let mask = |bits: &[u32]| bits.iter().fold(0, |mask, bit| mask | 1 << bit);
    let expected = [
        present(SECURABLE[0].2),
        present(SECURABLE[1].2),
        present(SECURABLE[2].2),
        mask(&fourth),
        present(SECURABLE[3].2),
        mask(&sixth),
    ];
    for (((tzic, offset), documented), expected) in
        REGISTER_PLACES.into_iter().zip(DOCUMENTED).zip(expected)
    {
        b.store(tzic + offset + ALIAS, documented);
        assert_eq!(b.peek(tzic + offset), expected, "{tzic:#x} {offset}");
    }
}

/// RM section 5.5: "TZIC is a secure peripheral, thus it systematically
/// generates an illegal access event when accessed by a nonsecure access."
#[test]
fn the_tzics_are_for_secure_and_privileged_code() {
    for (tzic, own) in [(TZIC1, source(3, 15)), (TZIC2, source(5, 15))] {
        let mut b = Bench::protected();
        b.poke(tzic, 1);
        for offset in [0, SR1, FCR1] {
            assert_eq!(b.load(tzic + offset), 0);
            b.assert_event(own);
            b.store(tzic + offset, 0);
            b.assert_event(own);
        }
        b.unprivileged();
        assert_eq!(b.load(tzic + ALIAS), 0);
        b.store(tzic + ALIAS, 0);
        b.assert_quiet();
        assert_eq!(b.peek(tzic), 1);
    }
}

/// RM section 5.4.5: the TZIC "is used only when the system is TrustZone
/// enabled". Section 3.5.7: with TrustZone off, "All secure registers in
/// TrustZone-aware peripherals are RAZ/WI".
#[test]
fn the_secure_registers_read_0_with_trustzone_off() {
    let mut b = Bench::open();
    let registers = [
        TZSC1,
        TZSC1 + SECCFGR1,
        TZSC2,
        TZSC2 + SECCFGR1,
        TZIC1,
        TZIC2,
        MPCBB1,
        MPCBB1 + CFGLOCKR1,
        MPCBB1 + SECCFGR0,
        MPCBB2 + SECCFGR0,
        MPCBB4 + SECCFGR0,
    ];
    for register in registers {
        b.poke(register, 1);
        assert_eq!(b.peek(register), 0, "{register:#x}");
    }
}

/// No document says whether a TZIC without its clock has the flag.
#[test]
fn an_illegal_access_that_an_unclocked_tzic_hears_of_is_a_fault() {
    for addr in [0x2000_0000, 0x2800_0000] {
        let mut b = Bench::new();
        b.non_secure(0x2000_0000, 0x2FFF_FFFF);
        let error = b.try_load(addr).unwrap_err();
        assert!(error.contains("an illegal access while the GTZC that hears of it"), "{error}");
        let error = Bench::new().try_load(TZIC1).unwrap_err();
        assert!(error.contains("a GTZC with its clock disabled in RCC"), "{error}");
    }
}

/// The accesses that the documents do not cover.
#[test]
fn an_unknown_use_of_a_register_is_a_fault() {
    let refuses = |addr, size, value, what: &str| {
        let mut b = Bench::protected();
        let error = b.mcu.write(addr, size, value).unwrap_err().to_string();
        assert!(error.contains(what), "{addr:#x} {error}");
    };
    let reserved = "setting a reserved bit of a GTZC";
    for (addr, value) in [
        (TZSC1, 2),
        (TZSC1 + SECCFGR1, 1 << 20),
        (TZSC1 + PRIVCFGR1 + 4, 1 << 12),
        (TZSC2 + SECCFGR1, 1 << 10),
        (TZSC1 + MPCWM1, 1 << 2),
        (TZSC1 + MPCWM1 + 4, 1 << 11),
        (TZSC1 + MPCWM1 + 4, 1 << 28),
        (TZIC1 + 12, 1 << 5),
        (TZIC2 + FCR1 + 4, 1 << 7),
        (MPCBB1, 2),
        (MPCBB1 + CFGLOCKR1, 1 << 12),
        (MPCBB4 + CFGLOCKR1, 1 << 1),
    ] {
        refuses(addr, Size::Word, value, reserved);
    }
    for addr in [TZSC1, TZIC1, MPCBB1, TZSC2, TZIC2, MPCBB4] {
        refuses(addr, Size::Half, 0, "an access to a GTZC narrower than a word");
    }
    // Of the FSMC, OCTOSPI2 and what is after the registers.
    for (addr, name) in [
        (TZSC1 + 0x50, "MPCWM2ACFGR"),
        (TZSC1 + 0x60, "MPCWM3ACFGR"),
        (TZSC1 + 0x8C, "MPCWM5BR"),
        (TZSC1 + 0x78, ""),
        (TZSC1 + 0xA0, ""),
        (TZSC1 + 4, ""),
        (TZSC1 + SECCFGR1 + 12, ""),
        (TZSC2 + MPCWM1, ""),
        (TZSC2 + SECCFGR1 + 4, ""),
        (TZSC2 + PRIVCFGR1 + 4, ""),
        (TZIC1 + 0x30, ""),
        (TZIC2 + 8, ""),
        (MPCBB1 + CFGLOCKR1 + 4, "CFGLOCKR2"),
        (MPCBB1 + 4, ""),
    ] {
        refuses(addr, Size::Word, 0, name);
    }
}

/// RM section 3.5.4: a peripheral that is a bus master makes Secure accesses if
/// it is secure, and privileged ones if it is privileged.
#[test]
fn a_bus_master_has_the_rights_that_the_tzsc_gives_it() {
    let mut on = State::new(device(), true);
    let sdmmc1 = securable("SDMMC1").unwrap();
    assert_eq!(on.master(sdmmc1), USER);
    on.secure[2] = 1 << 17;
    assert_eq!(on.master(sdmmc1), SECURE_USER);
    on.privileged[2] = 1 << 17;
    assert_eq!(on.master(sdmmc1), ALL);
    on.secure[2] = !(1 << 17);
    assert_eq!(on.master(sdmmc1), NON_SECURE);
    assert_eq!(State::new(device(), false).master(sdmmc1), SECURE_USER);
}
