//! What the GTZCs have more on the STM32U595 and STM32U5A5.

use super::*;
use crate::stm32u595;

const MPCBB3: u32 = 0x4003_3400;
const MPCBB5: u32 = 0x4003_3800;
const CFGLOCKR2: u32 = 0x14;
const SRAM3_BASE: u32 = 0x200D_0000;
const SRAM5_BASE: u32 = 0x201A_0000;

fn secure() -> Config {
    Config::new(stm32u595::device()).option("TZEN", 1)
}

/// RM section 5.8.4: SRAM1 has 1536 blocks, and SRAM3 and SRAM5 1664, with bits
/// in up to GTZC1_MPCBBx_SECCFGR51.
#[test]
fn a_block_of_the_larger_srams_takes_the_accesses_of_its_state_alone() {
    for (mpcbb, base, source, super_block) in [
        (MPCBB1, 0x2000_0000, SRAM1, 47),
        (MPCBB3, SRAM3_BASE, SRAM3, 32),
        (MPCBB3, SRAM3_BASE, SRAM3, 51),
        (MPCBB5, SRAM5_BASE, SRAM5, 0),
        (MPCBB5, SRAM5_BASE, SRAM5, 51),
    ] {
        let mut b = Bench::protected_of(secure());
        let offset = (32 * super_block + 31) * BLOCK;
        let addr = base + offset;
        b.store(addr + ALIAS, 5);
        assert_eq!(b.load(addr), 0);
        b.assert_event(source);
        b.poke(mpcbb + SECCFGR0 + 4 * super_block, !(1 << 31));
        assert_eq!([b.load(addr), b.load(addr - 0x2000_0000 + 0x0A00_0000)], [5, 5]);
        b.assert_quiet();
        b.load(addr - 4);
        b.assert_event(source);
    }
}

/// RM section 5.8.5: with TrustZone off too.
#[test]
fn a_privileged_block_of_sram5_is_closed_to_unprivileged_code() {
    let mut b = Bench::of(Config::new(stm32u595::device()));
    b.gtzc_enable();
    let last = SRAM5_BASE + 0xD_0000 - 4;
    for addr in [last, last - BLOCK] {
        b.poke(addr, 5);
    }
    b.poke(MPCBB5 + PRIVCFGR0 + 4 * 51, 1 << 31);
    b.unprivileged();
    assert_eq!([b.load(last), b.load(last - BLOCK)], [0, 5]);
}

/// RM section 5.8.3: SPLCK32 and up are in GTZC1_MPCBBx_CFGLOCKR2. MPCBB1 has
/// them up to 47, and MPCBB3 and MPCBB5 up to 51.
#[test]
fn the_locks_of_the_higher_super_blocks_are_in_cfglockr2() {
    for (mpcbb, last) in [(MPCBB1, 47), (MPCBB3, 51), (MPCBB5, 51)] {
        let mut b = Bench::protected_of(secure());
        b.store(mpcbb + CFGLOCKR2 + ALIAS, 1 << (last - 32));
        assert_eq!(b.load(mpcbb + CFGLOCKR2 + ALIAS), 1 << (last - 32));
        assert_eq!(b.load(mpcbb + CFGLOCKR1 + ALIAS), 0);
        for (super_block, expected) in [(last, u32::MAX), (last - 32, 0)] {
            b.store(mpcbb + SECCFGR0 + 4 * super_block + ALIAS, 0);
            assert_eq!(b.peek(mpcbb + SECCFGR0 + 4 * super_block), expected);
        }
        let beyond = b.mcu.write(mpcbb + CFGLOCKR2, Size::Word, 1 << (last - 31));
        assert!(beyond.is_err(), "{mpcbb:#x}");
    }
}

/// RM section 5.7.4: IER4 of GTZC1's TZIC has SRAM5 and MPCBB5 as bits 30 and
/// 31 too. Bits 7 and 8 are for what the model does not have.
#[test]
fn the_tzic_has_sram5() {
    let mut b = Bench::protected_of(secure());
    b.store(TZIC1 + 12 + ALIAS, 0b11 << 30);
    assert_eq!(b.peek(TZIC1 + 12), 0b11 << 30);
}

/// RM sections 5.6.2 and 5.7.5: USART6, I2C5 and I2C6 have bits 21 to 23.
#[test]
fn usart6_i2c5_and_i2c6_are_securable() {
    let mut b = Bench::protected_of(secure());
    for (bit, name) in [(21, "USART6"), (22, "I2C5"), (23, "I2C6")] {
        b.poke(TZSC1 + SECCFGR1, 1 << bit);
        assert_eq!(b.peek(TZSC1 + SECCFGR1), 1 << bit, "{name}");
        let base = stm32u595::device().peripheral(name).unwrap().base;
        assert_eq!(b.try_load(base), Ok(0), "{name}");
        b.assert_event(source(0, bit));
    }
    b.poke(TZSC1 + SECCFGR1, DOCUMENTED[0]);
    assert_eq!(b.peek(TZSC1 + SECCFGR1), 0x00EF_FFFF);
}

/// RM sections 5.6.4 and 5.7.5: ADC2 shares the bit of ADC1.
#[test]
fn adc2_is_secure_with_adc1() {
    let mut b = Bench::protected_of(secure());
    b.poke(TZSC1 + 0x18, 1 << 8);
    assert_eq!(b.try_load(stm32u595::device().peripheral("ADC2").unwrap().base), Ok(0));
    b.assert_event(source(2, 8));
}
