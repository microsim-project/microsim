//! Tests of the rights of the channels of the GPDMA and the LPDMA, on a whole
//! STM32U545.
//!
//! As in `aware_tests`, the core makes Secure accesses at the secure aliases
//! and Non-secure ones outside them, and `poke` and `peek` are a debugger's.
//!
//! RM is RM0456 rev 7.

use super::aware_tests::{NON_SECURE, RCC, TZSC1, bench, open};
use super::tests::Bench;
use super::*;
use crate::dma::u5::*;
use crate::gtzc::{GPDMA1 as GPDMA_SOURCE, LPDMA1 as LPDMA_SOURCE, SRAM1, SRAM2};

const GPDMA1: u32 = 0x4002_0000;
const LPDMA1: u32 = 0x4602_5000;
/// RCC_AHB1ENR's GPDMA1EN and RCC_AHB3ENR's LPDMA1EN: sections 11.8.29 and
/// 11.8.32.
const GPDMA1EN: (u32, u32) = (0x88, 1 << 0);
const LPDMA1EN: (u32, u32) = (0x94, 1 << 9);
/// GTZC1_MPCBB1_SECCFGR0 and _PRIVCFGR0, and those of SRAM2 and SRAM4: a bit
/// for each block of 512 bytes.
const BLOCKS1: u32 = 0x4003_2D00;
const BLOCKS2: u32 = 0x4003_3100;
const BLOCKS4: u32 = 0x4602_3900;
const PRIVILEGED: u32 = 0x100;

/// Where the source, the destination and a linked-list item are: the first
/// blocks of SRAM1 and SRAM2, and the third of SRAM1.
const FROM: u32 = 0x2000_0000;
const TO: u32 = 0x2003_0000;
const ITEM: u32 = 0x2000_0400;

const WORD: u32 = 0b10 | 0b10 << 16;
const SECURE: u32 = OFFSET;

/// The chip with both DMAs clocked, and none of the SRAMs' blocks privileged.
fn dmas() -> Bench {
    dmas_of(bench())
}

fn dmas_of(mut b: Bench) -> Bench {
    b.gtzc_enable();
    for (offset, bit) in [GPDMA1EN, LPDMA1EN] {
        let old = b.peek(RCC + offset);
        b.poke(RCC + offset, old | bit);
    }
    for blocks in [BLOCKS1, BLOCKS2, BLOCKS4] {
        b.poke(blocks + PRIVILEGED, 0);
    }
    b
}

/// The register `register` of channel `x`.
fn of(x: u32, register: u32) -> u32 {
    register + reg::STRIDE * x
}

/// RM sections 17.4.14 and 18.4.14: of a secure channel, "A nonsecure read
/// access to a register field of this channel is forced to return 0", "A
/// nonsecure write access to a register field of this channel has no impact",
/// and the DMA "generates a security illegal access pulse signal".
#[test]
fn a_secure_channel_takes_secure_accesses_alone() {
    let mut b = dmas();
    for (dma, source) in [(GPDMA1, GPDMA_SOURCE), (LPDMA1, LPDMA_SOURCE)] {
        b.poke(dma + reg::SECCFGR, 0b10);
        for register in [reg::SAR, reg::DAR, reg::BR1, reg::TR2, reg::LLR] {
            let addr = dma + of(1, register);
            b.store(addr + SECURE, 0x10);
            assert_eq!(b.load(addr + SECURE), 0x10, "{register:#x}");
            b.assert_quiet();
            assert_eq!(b.load(addr), 0, "{register:#x}");
            b.assert_event(source);
            b.store(addr, 0x80);
            b.assert_event(source);
            assert_eq!(b.peek(addr), 0x10, "{register:#x}");
        }
        // The next channel is Non-secure.
        b.store(dma + of(2, reg::SAR), 0x40);
        assert_eq!(b.load(dma + of(2, reg::SAR)), 0x40);
        assert_eq!(b.load(dma + SECURE + of(2, reg::SAR)), 0x40);
        assert_eq!(b.load(dma + reg::SECCFGR), 0b10);
        b.assert_quiet();
    }
}

/// RM sections 17.4.15 and 18.4.15: "An unprivileged read access to a register
/// field of this channel is forced to return 0", and a write "has no impact".
/// It works with TrustZone off too (section 3.5.7).
#[test]
fn a_privileged_channel_takes_privileged_accesses_alone() {
    for (mut b, alias) in [(dmas(), SECURE), (dmas_of(open()), 0)] {
        for dma in [GPDMA1, LPDMA1] {
            b.store(dma + reg::PRIVCFGR, 0b10);
            b.store(dma + of(1, reg::SAR), 0x40);
            assert_eq!(b.load(dma + of(1, reg::SAR)), 0x40);
        }
        b.unprivileged();
        for dma in [GPDMA1, LPDMA1] {
            for dma in [dma, dma + alias] {
                assert_eq!(b.load(dma + of(1, reg::SAR)), 0);
                b.store(dma + of(1, reg::SAR), 0x80);
                assert_eq!(b.peek(dma + of(1, reg::SAR)), 0x40);
                b.store(dma + of(2, reg::SAR), 0x80);
                assert_eq!(b.load(dma + of(2, reg::SAR)), 0x80);
                assert_eq!(b.load(dma + reg::PRIVCFGR), 0b10);
                b.store(dma + reg::PRIVCFGR, 0);
                assert_eq!(b.load(dma + reg::PRIVCFGR), 0b10);
            }
        }
    }
}

/// RM section 17.8.1: "A write access to this register must be secure and
/// privileged", and it "is read-only when GPDMA_CxCR.EN = 1".
#[test]
fn seccfgr_is_for_secure_and_privileged_code_to_write() {
    let mut b = dmas();
    b.store(GPDMA1 + reg::SECCFGR, 0b1);
    b.assert_event(GPDMA_SOURCE);
    assert_eq!(b.peek(GPDMA1 + reg::SECCFGR), 0);
    b.store(GPDMA1 + SECURE + reg::SECCFGR, 0b101);
    assert_eq!(b.load(GPDMA1 + reg::SECCFGR), 0b101);
    // Channel 2 waits for a request, which does not come.
    b.poke(GPDMA1 + of(2, reg::BR1), 4);
    b.poke(GPDMA1 + of(2, reg::CR), EN);
    b.store(GPDMA1 + SECURE + reg::SECCFGR, 0b10);
    assert_eq!(b.load(GPDMA1 + reg::SECCFGR), 0b110);
    b.assert_quiet();
    b.unprivileged();
    b.store(GPDMA1 + SECURE + reg::SECCFGR, 0);
    assert_eq!(b.load(GPDMA1 + reg::SECCFGR), 0b110);
}

/// RM section 17.8.2: "If a channel x is configured as secure
/// (GPDMA_SECCFGR.SECx = 1), the PRIVx bit can be written only by a secure (and
/// privileged) agent", and it "is read-only when GPDMA_CxCR.EN =1".
#[test]
fn privcfgr_keeps_the_bits_of_secure_and_enabled_channels() {
    let mut b = dmas();
    b.poke(GPDMA1 + reg::SECCFGR, 0b1);
    b.store(GPDMA1 + reg::PRIVCFGR, 0b11);
    assert_eq!(b.load(GPDMA1 + reg::PRIVCFGR), 0b10);
    b.assert_quiet();
    b.store(GPDMA1 + SECURE + reg::PRIVCFGR, 0b11);
    assert_eq!(b.load(GPDMA1 + reg::PRIVCFGR), 0b11);
    b.store(GPDMA1 + reg::PRIVCFGR, 0);
    assert_eq!(b.load(GPDMA1 + reg::PRIVCFGR), 0b01);
    b.poke(GPDMA1 + of(3, reg::BR1), 4);
    b.poke(GPDMA1 + of(3, reg::CR), EN);
    b.store(GPDMA1 + SECURE + reg::PRIVCFGR, 0b1100);
    assert_eq!(b.load(GPDMA1 + reg::PRIVCFGR), 0b0100);
}

/// RM section 17.8.3: RCFGLOCKR "can be written by a software agent with secure
/// privileged attributes", "once set, it cannot be reset until a global GPDMA
/// reset", and the configuration of a locked channel "is not writable".
#[test]
fn rcfglockr_keeps_the_rights_of_a_channel_until_a_reset() {
    let mut b = dmas();
    for (dma, source, reset) in
        [(GPDMA1, GPDMA_SOURCE, (0x60, 1)), (LPDMA1, LPDMA_SOURCE, (0x6C, 1 << 9))]
    {
        b.store(dma + SECURE + reg::SECCFGR, 0b01);
        b.store(dma + SECURE + reg::PRIVCFGR, 0b01);
        b.store(dma + reg::RCFGLOCKR, 0b11);
        b.assert_event(source);
        assert_eq!(b.load(dma + reg::RCFGLOCKR), 0);
        b.store(dma + SECURE + reg::RCFGLOCKR, 0b11);
        b.store(dma + SECURE + reg::RCFGLOCKR, 0);
        assert_eq!(b.load(dma + reg::RCFGLOCKR), 0b11);
        b.store(dma + SECURE + reg::SECCFGR, 0b110);
        b.store(dma + SECURE + reg::PRIVCFGR, 0b110);
        assert_eq!(b.load(dma + reg::SECCFGR), 0b101);
        assert_eq!(b.load(dma + reg::PRIVCFGR), 0b101);
        b.assert_quiet();
        // By RCC_AHB1RSTR and RCC_AHB3RSTR.
        b.poke(RCC + reset.0, reset.1);
        b.poke(RCC + reset.0, 0);
        for register in [reg::SECCFGR, reg::PRIVCFGR, reg::RCFGLOCKR] {
            assert_eq!(b.load(dma + register), 0, "{register:#x}");
        }
    }
    b.unprivileged();
    b.store(GPDMA1 + SECURE + reg::RCFGLOCKR, 0b11);
    assert_eq!(b.load(GPDMA1 + reg::RCFGLOCKR), 0);
}

/// RM sections 17.8.4 and 17.8.5: MISR has the channels that are not secure,
/// SMISR those that are, and "An unprivileged software is restricted to read
/// the status of unprivileged" ones.
#[test]
fn the_masked_status_goes_by_state_and_privilege() {
    let mut b = dmas();
    b.poke(BLOCKS1, 0);
    b.poke(GPDMA1 + reg::SECCFGR, 0b1010);
    b.poke(GPDMA1 + reg::PRIVCFGR, 0b1100);
    for x in 0..5 {
        // Channel 4 does not request its interrupt.
        let enables = if x == 4 { 0 } else { TCIE };
        copy(&mut b, GPDMA1, x, [WORD, FROM, FROM + 4], enables);
    }
    b.pass(20);
    b.events();
    assert_eq!(b.load(GPDMA1 + reg::MISR), 0b0101);
    assert_eq!(b.load(GPDMA1 + SECURE + reg::MISR), 0b0101);
    assert_eq!(b.load(GPDMA1 + SECURE + reg::SMISR), 0b1010);
    b.assert_quiet();
    assert_eq!(b.load(GPDMA1 + reg::SMISR), 0);
    b.assert_event(GPDMA_SOURCE);
    b.unprivileged();
    assert_eq!(b.load(GPDMA1 + reg::MISR), 0b0001);
    assert_eq!(b.load(GPDMA1 + SECURE + reg::SMISR), 0b0010);
}

/// RM section 17.8.10, of SSEC and DSEC: "A secure write is ignored when
/// GPDMA_SECCFGR.SECx = 0", and "When GPDMA_SECCFGR.SECx is deasserted, this
/// SSEC bit is also deasserted by hardware".
#[test]
fn ssec_and_dsec_are_of_secure_channels() {
    let mut b = dmas();
    for dma in [GPDMA1, LPDMA1] {
        let tr1 = dma + SECURE + of(1, reg::TR1);
        b.store(tr1, SSEC | DSEC | WORD);
        assert_eq!(b.load(tr1), WORD);
        b.poke(dma + reg::SECCFGR, 0b110);
        b.store(tr1, SSEC | DSEC | WORD);
        b.store(tr1 + reg::STRIDE, DSEC);
        assert_eq!(b.load(tr1), SSEC | DSEC | WORD);
        b.poke(dma + reg::SECCFGR, 0b100);
        assert_eq!(b.load(tr1), WORD);
        assert_eq!(b.load(tr1 + reg::STRIDE), DSEC);
    }
    // With TrustZone off, no channel is secure.
    let mut b = dmas_of(open());
    b.store(GPDMA1 + reg::SECCFGR, 0b1);
    b.store(GPDMA1 + reg::RCFGLOCKR, 0b1);
    b.store(GPDMA1 + reg::TR1, SSEC | DSEC | WORD);
    b.store(GPDMA1 + of(0, reg::TR1), SSEC | DSEC | WORD);
    for (register, value) in [(reg::SECCFGR, 0), (reg::RCFGLOCKR, 0), (of(0, reg::TR1), WORD)] {
        assert_eq!(b.load(GPDMA1 + register), value, "{register:#x}");
    }
}

/// Have channel `x` copy a word by a software request.
fn copy(b: &mut Bench, dma: u32, x: u32, [tr1, sar, dar]: [u32; 3], enables: u32) {
    for (register, value) in
        [(reg::TR1, tr1), (reg::TR2, SWREQ), (reg::BR1, 4), (reg::SAR, sar), (reg::DAR, dar)]
    {
        b.poke(dma + of(x, register), value);
    }
    b.poke(dma + of(x, reg::CR), EN | enables);
}

/// RM table 11: a transfer is done if SSEC goes by the source and DSEC by the
/// destination, which are clear for a Non-secure channel. Its note 1: "When a
/// transfer is blocked, the transfer completes but the corresponding writes are
/// ignored, and reads return zeros. Also an illegal access event to TZIC is
/// automatically triggered by the memory/peripheral used as source or
/// destination." Notes 2 to 4 have a memory that is not secure blocked with
/// SSEC or DSEC set.
#[test]
fn table_11_says_which_transfers_are_blocked() {
    for case in 0..32 {
        let [is_channel, ssec, dsec, from, to] = [0, 1, 2, 3, 4].map(|bit| case >> bit & 1 != 0);
        if !is_channel && (ssec || dsec) {
            continue;
        }
        let mut b = dmas();
        b.poke(FROM, 0x1234_5678);
        b.poke(TO, 0x5555_5555);
        b.poke(BLOCKS1, u32::from(from));
        b.poke(BLOCKS2, u32::from(to));
        b.poke(GPDMA1 + reg::SECCFGR, is_channel.into());
        let tr1 = WORD | if ssec { SSEC } else { 0 } | if dsec { DSEC } else { 0 };
        // The secure aliases are the same places.
        let alias = if case & 8 != 0 { SECURE } else { 0 };
        copy(&mut b, GPDMA1, 0, [tr1, FROM + alias, TO + alias], 0);
        b.pass(5);
        let expected = match (ssec == from, dsec == to) {
            (_, false) => 0x5555_5555,
            (false, true) => 0,
            (true, true) => 0x1234_5678,
        };
        assert_eq!(b.peek(TO), expected, "{case:#07b}");
        assert_eq!(b.peek(GPDMA1 + of(0, reg::SR)), IDLEF | TCF | HTF, "{case:#07b}");
        let sources = [(ssec != from, SRAM1), (dsec != to, SRAM2)];
        let blocked: Vec<_> = sources.iter().filter(|(blocked, _)| *blocked).collect();
        b.assert_events(&blocked.iter().map(|(_, source)| *source).collect::<Vec<_>>());
    }
}

/// RM table 11 without a memory: a peripheral that is not secure takes a
/// secure transfer, and one that is refuses one that is not.
#[test]
fn a_channel_reaches_a_peripheral_as_table_11_says() {
    // TIM2_ARR, TIM2EN and TIM2SEC: sections 11.8.34 and 5.6.2.
    let arr = 0x4000_002C;
    for (dsec, is_secure) in [(false, false), (true, false), (false, true), (true, true)] {
        let mut b = dmas();
        b.poke(RCC + 0x9C, 1);
        b.poke(BLOCKS1, 1);
        b.poke(FROM, 0x1234);
        b.poke(TZSC1 + 0x10, is_secure.into());
        b.poke(GPDMA1 + reg::SECCFGR, 1);
        let old = b.peek(arr);
        let tr1 = WORD | SSEC | if dsec { DSEC } else { 0 };
        copy(&mut b, GPDMA1, 0, [tr1, FROM, arr], 0);
        b.pass(5);
        let is_blocked = is_secure && !dsec;
        assert_eq!(b.peek(arr), if is_blocked { old } else { 0x1234 });
        assert_eq!(b.events() == [0; 6], !is_blocked);
    }
}

/// RM section 17.4.15: of a privileged channel, "the source and destination
/// data transfers are privileged (respectively unprivileged) transfers", and
/// so is the loading of a linked-list item.
#[test]
fn a_privileged_channel_reaches_privileged_memory() {
    for is_privileged in [false, true] {
        let mut b = dmas();
        b.poke(BLOCKS1, 0);
        b.poke(BLOCKS2, 0);
        b.poke(BLOCKS1 + PRIVILEGED, 0b101);
        b.poke(FROM, 0x1234_5678);
        b.poke(ITEM, 4);
        b.poke(ITEM + 4, TO + 4);
        b.poke(ITEM + 8, 0);
        b.poke(GPDMA1 + reg::PRIVCFGR, is_privileged.into());
        linked(&mut b, WORD);
        assert_eq!(b.peek(TO), if is_privileged { 0x1234_5678 } else { 0 });
        assert_eq!(b.peek(TO + 4), if is_privileged { 0x1234_5678 } else { 0 });
        b.assert_quiet();
    }
}

/// Have channel 0 of the GPDMA copy a word from FROM to TO, then load CxBR1,
/// CxDAR and CxLLR from ITEM.
fn linked(b: &mut Bench, tr1: u32) {
    b.poke(GPDMA1 + of(0, reg::LBAR), ITEM & 0xFFFF_0000);
    b.poke(GPDMA1 + of(0, reg::LLR), ITEM & LA | UB1 | 1 << 27 | ULL);
    copy(b, GPDMA1, 0, [tr1, FROM, TO], 0);
    b.pass(5);
}

/// RM section 17.4.14: "the loading of the next linked-list data structure from
/// the GPDMA memory into its register file, is automatically performed with
/// secure transfers", whatever SSEC and DSEC are. Section 3.5.5: that of a
/// channel "configured as nonsecure" with nonsecure ones.
#[test]
fn a_channel_loads_its_items_in_its_state() {
    for (is_secure, item, done) in [(true, 0b100, true), (false, 0b100, false), (false, 0, true)] {
        let mut b = dmas();
        // SRAM1's block of the item, and the others are Non-secure.
        b.poke(BLOCKS1, item);
        b.poke(BLOCKS2, 0);
        b.poke(FROM, 0x1234_5678);
        b.poke(ITEM, 4);
        b.poke(ITEM + 4, TO + 4);
        b.poke(ITEM + 8, 0);
        b.poke(GPDMA1 + reg::SECCFGR, is_secure.into());
        linked(&mut b, WORD);
        assert_eq!(b.peek(TO), 0x1234_5678);
        assert_eq!(b.peek(TO + 4), if done { 0x1234_5678 } else { 0 });
        if done { b.assert_quiet() } else { b.assert_event(SRAM1) }
    }
}

/// RM section 17.8.6, of GPDMA_CxLBAR: "This register must be written by a
/// privileged software."
#[test]
fn lbar_is_for_privileged_code_to_write() {
    let mut b = dmas();
    for dma in [GPDMA1, LPDMA1] {
        b.store(dma + of(0, reg::LBAR), 0x2000_0000);
    }
    b.unprivileged();
    for dma in [GPDMA1, LPDMA1] {
        b.store(dma + of(0, reg::LBAR), 0x2001_0000);
        assert_eq!(b.load(dma + of(0, reg::LBAR)), 0x2000_0000);
    }
}

/// RM table 11 for the LPDMA, which reaches SRAM4 at its secure alias too.
#[test]
fn the_lpdma_copies_in_the_state_of_its_channel() {
    const SRAM4: u32 = 0x2800_0000;
    for (tr1, expected) in [(WORD, 0), (WORD | SSEC | DSEC, 0x1234_5678)] {
        let mut b = dmas();
        b.poke(SRAM4, 0x1234_5678);
        b.poke(LPDMA1 + reg::SECCFGR, 1);
        copy(&mut b, LPDMA1, 0, [tr1, SRAM4 + SECURE, SRAM4 + SECURE + 4], 0);
        b.pass(5);
        assert_eq!(b.peek(SRAM4 + 4), expected);
    }
}

/// RM section 11.5.1: a DMA's clock and reset bits are secure as soon as a
/// channel is, which this takes from table 5's TrustZone-aware peripherals.
#[test]
fn the_clock_of_a_dma_is_secure_as_a_channel_is() {
    let mut b = dmas();
    for (dma, (offset, bit)) in [(GPDMA1, GPDMA1EN), (LPDMA1, LPDMA1EN)] {
        // RCC_AHBxRSTR and RCC_AHBxSMENR.
        for offset in [offset, offset - 0x28, offset + 0x28] {
            assert_eq!(b.hidden(Aware::Rcc, offset, NON_SECURE) & bit, 0);
            b.poke(dma + reg::SECCFGR, 0b1000);
            assert_eq!(b.hidden(Aware::Rcc, offset, NON_SECURE) & bit, bit);
            b.poke(dma + reg::SECCFGR, 0);
        }
    }
    // A reset of the GPDMA by RCC_AHB1RSTR makes its channels Non-secure.
    b.poke(GPDMA1 + reg::SECCFGR, 1);
    b.poke(RCC + 0x60, 1);
    b.poke(RCC + 0x60, 0);
    assert_eq!(b.hidden(Aware::Rcc, 0x88, NON_SECURE) & 1, 0);
    // RCC_SRDAMR's LPDMA1AMEN, section 11.8.45.
    assert_eq!(b.hidden(Aware::Rcc, 0xD8, NON_SECURE) & 1 << 28, 0);
    b.poke(LPDMA1 + reg::SECCFGR, 1);
    assert_ne!(b.hidden(Aware::Rcc, 0xD8, NON_SECURE) & 1 << 28, 0);
}
