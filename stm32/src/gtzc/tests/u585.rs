//! What the GTZCs have more on the STM32U575 and STM32U585.

use super::*;
use crate::stm32u585;

const MPCBB3: u32 = 0x4003_3400;
const SRAM3_BASE: u32 = 0x2004_0000;
const SRAM3_CODE: u32 = 0x0A04_0000;

/// The securable peripherals as in [`SECURABLE`]. Table 32 of the manual has
/// them all on the STM32U585.
const SECURABLE_U585: [(usize, u32, &str); 4] = [
    (
        0,
        TZSC1 + SECCFGR1,
        "TIM2 TIM3 TIM4 TIM5 TIM6 TIM7 WWDG IWDG SPI2 USART2 USART3 UART4 UART5 I2C1 I2C2 CRS \
         I2C4 LPTIM2 FDCAN1 UCPD1",
    ),
    (1, TZSC1 + SECCFGR1 + 4, "TIM1 SPI1 TIM8 USART1 TIM15 TIM16 TIM17 SAI1 SAI2"),
    (
        2,
        TZSC1 + SECCFGR1 + 8,
        "MDF1 CORDIC FMAC CRC TSC DMA2D ICACHE DCACHE1 ADC1 DCMI OTG_FS AES HASH RNG PKA SAES \
         OCTOSPIM SDMMC1 SDMMC2 FMC OCTOSPI1 OCTOSPI2 RAMCFG",
    ),
    (
        4,
        TZSC2 + SECCFGR1,
        "SPI3 LPUART1 I2C3 LPTIM1 LPTIM3 LPTIM4 OPAMP COMP ADC4 VREFBUF - DAC1 ADF1",
    ),
];

fn config() -> Config {
    Config::new(stm32u585::device())
}

fn secure() -> Config {
    config().option("TZEN", 1)
}

/// RM sections 5.6.2 to 5.6.4, 5.7.5 to 5.7.7, 5.9.2 and 5.10.3. A peripheral
/// without a model is secured too: the access does not reach it.
#[test]
fn each_securable_peripheral_has_its_bit() {
    let mut b = Bench::protected_of(secure());
    for (register, seccfgr, names) in SECURABLE_U585 {
        let mut present = 0;
        for (bit, name) in (0..).zip(names.split(' ')).filter(|&(_, name)| name != "-") {
            present |= 1 << bit;
            b.poke(seccfgr, 1 << bit);
            assert_eq!(b.peek(seccfgr), 1 << bit, "{name}");
            let base = stm32u585::device().peripheral(name).unwrap().base;
            assert_eq!(b.try_load(base), Ok(0), "{name}");
            b.assert_event(source(register, bit));
        }
        b.poke(seccfgr, DOCUMENTED[register]);
        assert_eq!(b.peek(seccfgr), present, "{seccfgr:#x}");
        b.poke(seccfgr, 0);
    }
}

/// RM section 5.7.4: IER4 of GTZC1's TZIC has the OTFDECs, the memories of both
/// OCTOSPIs and of the FSMC, and SRAM3 with MPCBB3 too.
#[test]
fn the_tzic_has_the_sources_of_the_chip() {
    let mut b = Bench::protected_of(secure());
    let bits = [0, 1, 2, 3, 4, 14, 15, 16, 17, 18, 19, 24, 25, 26, 27, 28, 29];
    b.store(TZIC1 + 12 + ALIAS, DOCUMENTED[3]);
    assert_eq!(b.peek(TZIC1 + 12), bits.iter().fold(0, |mask, bit| mask | 1 << bit));
}

/// RM section 5.8.4: the 1024 blocks of SRAM3 have bits in
/// GTZC1_MPCBB3_SECCFGR0 to GTZC1_MPCBB3_SECCFGR31.
#[test]
fn a_block_of_sram3_takes_the_accesses_of_its_state_alone() {
    for (super_block, bit) in [(0, 0), (4, 1), (11, 31), (12, 0), (20, 7), (31, 31)] {
        let mut b = Bench::protected_of(secure());
        let offset = (32 * super_block + bit) * BLOCK;
        let addr = SRAM3_BASE + offset;
        b.store(addr + ALIAS, 5);
        assert_eq!(b.load(addr), 0);
        b.assert_event(SRAM3);
        b.poke(MPCBB3 + SECCFGR0 + 4 * super_block, !(1 << bit));
        assert_eq!([b.load(addr), b.load(SRAM3_CODE + offset)], [5, 5]);
        b.assert_quiet();
        assert_eq!(b.load(addr + ALIAS), 0);
        b.assert_event(SRAM3);
        let other = if offset == 0 { addr + BLOCK } else { addr - 4 };
        b.load(other);
        b.assert_event(SRAM3);
    }
}

/// RM section 5.8.5: PRIVCFGR31 has the last 32 blocks, with TrustZone off too.
#[test]
fn a_privileged_block_of_sram3_is_closed_to_unprivileged_code() {
    let mut b = Bench::of(config());
    b.gtzc_enable();
    let last = SRAM3_BASE + 0x8_0000 - 4;
    for addr in [last, last - BLOCK] {
        b.poke(addr, 5);
    }
    b.poke(MPCBB3 + PRIVCFGR0 + 4 * 31, 1 << 31);
    b.unprivileged();
    assert_eq!([b.load(last), b.load(last - BLOCK)], [0, 5]);
}

/// RM table 31: GTZC1_TZSC_MPCWM2 and GTZC1_TZSC_MPCWM3 are the FSMC's, for
/// its NOR and its NAND memories, and GTZC1_TZSC_MPCWM5 is OCTOSPI2's.
/// The unit is 128 Kbytes.
#[test]
fn the_external_memories_have_their_watermarks() {
    let mut state = State::new(stm32u585::device(), true);
    let unit = 0x2_0000;
    for base in [0x6000_0000, 0x7000_0000, 0x8000_0000, 0x9000_0000] {
        let source = match base {
            0x9000_0000 => OCTOSPI1_MEMORY,
            0x7000_0000 => OCTOSPI2_MEMORY,
            _ => FSMC_MEMORY,
        };
        assert_eq!(state.memory(base, NON_SECURE), Some((source, Verdict::Illegal)));
        for memory in &mut state.watermarked {
            memory.parts = [SubRegion::default(); 2];
        }
        let place = state.watermarked.iter().position(|memory| memory.base == base).unwrap();
        state.watermarked[place].parts[0] = SubRegion { config: tzsc::SREN, start: 1, length: 1 };
        for (at, verdict) in
            [(0, Verdict::Illegal), (unit, Verdict::Open), (2 * unit, Verdict::Illegal)]
        {
            assert_eq!(state.memory(base + at, NON_SECURE), Some((source, verdict)), "{base:#x}");
        }
    }
}

/// RM section 10.10.12: PWR_UCPDR "is protected against nonsecure access when
/// UCPD1SEC = 1 in TZSC_SECCFGR", and "against unprivileged access when
/// UCPD1SEC = 1 and SPRIV = 1 in PWR_PRIVCFGR, or when UCPD1SEC = 0 and NSPRIV
/// = 1".
#[test]
fn pwr_ucpdr_is_as_secure_as_ucpd1() {
    const PWR: u32 = 0x4602_0800;
    let (ucpdr, privcfgr) = (PWR + 0x2C, PWR + 0x34);
    // UCPD1SEC, PWR_PRIVCFGR with SPRIV and NSPRIV, and whether Non-secure,
    // Secure, and unprivileged Secure code reads the register.
    for (ucpd1sec, privileged, reads) in [
        (0, 0b00, [1, 1, 1]),
        (1, 0b00, [0, 1, 1]),
        (1, 0b01, [0, 1, 0]),
        (1, 0b10, [0, 1, 1]),
        (0, 0b01, [1, 1, 1]),
        (0, 0b10, [1, 1, 0]),
    ] {
        let mut b = Bench::protected_of(secure());
        let ahb3enr = b.peek(0x4602_0C94);
        b.poke(0x4602_0C94, ahb3enr | 1 << 2);
        b.poke(TZSC1 + SECCFGR1, ucpd1sec << 19);
        b.poke(privcfgr, privileged);
        b.store(ucpdr, 1);
        assert_eq!(b.peek(ucpdr), 1 - ucpd1sec, "{ucpd1sec}");
        b.store(ucpdr + ALIAS, 1);
        let [non_secure, secure] = [ucpdr, ucpdr + ALIAS].map(|addr| b.load(addr));
        b.unprivileged();
        assert_eq!([non_secure, secure, b.load(ucpdr + ALIAS)], reads, "{ucpd1sec} {privileged}");
    }
}

/// RM section 3.5.4: the DMA2D makes Secure accesses if DMA2DSEC is set, and
/// privileged ones if DMA2DPRIV is. An SRAM takes both after a reset. MPCBB3
/// tells of a Non-secure access.
#[test]
fn the_dma2d_has_the_rights_of_its_registers() {
    const DMA2D: u32 = 0x4002_B000;
    const BIT: u32 = 1 << 5;
    for (base, rights, expected, events) in [
        (DMA2D, [0, BIT], 5, [0, 0, 0, 1 << 28, 0, 0]),
        (DMA2D + ALIAS, [BIT, 0], 5, [0; 6]),
        (DMA2D + ALIAS, [BIT, BIT], 0x1234, [0; 6]),
    ] {
        let mut b = Bench::protected_of(secure());
        let ahb1enr = b.peek(0x4602_0C88);
        b.poke(0x4602_0C88, ahb1enr | 1 << 18);
        b.poke(TZSC1 + SECCFGR1 + 8, rights[0]);
        b.poke(TZSC1 + PRIVCFGR1 + 8, rights[1]);
        b.poke(SRAM3_BASE, 5);
        b.events();
        // DMA2D_OCOLR, DMA2D_OMAR, DMA2D_NLR, and DMA2D_CR for a fill.
        for (offset, value) in
            [(0x38, 0x1234), (0x3C, SRAM3_BASE), (0x44, 1 << 16 | 1), (0, 0b011 << 16 | 1)]
        {
            b.poke(base + offset, value);
        }
        while b.peek(base) & 1 != 0 {
            b.pass(1);
        }
        assert_eq!(b.peek(SRAM3_BASE), expected, "{rights:?}");
        assert_eq!(b.events(), events);
    }
}
