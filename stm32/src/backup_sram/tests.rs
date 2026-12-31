//! Tests of the backup SRAM, on the whole STM32U545.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::dma::u5::tests::{GPDMA, channel};
use crate::rcc::u5::tests::{pass, refusal_of};
use crate::stm32u545::{Config, Param, Standalone, device};

const SRAM: u32 = 0x4003_6400;
const LAST: u32 = 0x4003_6BFC;
const RCC_AHB1ENR: u32 = 0x4602_0C88;
const RCC_AHB3ENR: u32 = 0x4602_0C94;
const RCC_BDCR: u32 = 0x4602_0CF0;
const PWR_DBPR: u32 = 0x4602_0828;
/// RCC_AHB1ENR after a reset, with BKPSRAMEN, bit 28 (section 11.8.29).
const AHB1ENR: u32 = 0xD000_0100;
const BKPSRAMEN: u32 = 1 << 28;
const BDRST: u32 = 1 << 16;

const NO_CLOCK: &str = "the backup SRAM with its clock disabled in RCC_AHB1ENR (BKPSRAMEN)";
const HELD: &str = "an access to the backup SRAM while RCC_BDCR's BDRST holds its domain in reset";

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Word, value).unwrap();
}

fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    refusal_of(NAME, what)
}

/// Loads r1 from the address in r0, and stores r2 there, over and over.
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r1, [r0]
        str r2, [r0]
        b main
    "
);

/// The chip with PWR clocked and DBP set. Its core is about to load from the
/// start of the backup SRAM.
fn unlocked() -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = SRAM;
    write(&mut mcu, RCC_AHB3ENR, 1 << 31 | 1 << 2);
    write(&mut mcu, PWR_DBPR, 1);
    mcu
}

/// RM0456 rev 7 table 6: the 2 Kbytes at 0x4003_6400. Its clock runs after a
/// reset (section 11.8.29).
#[test]
fn it_holds_2_kbytes_and_takes_bytes_half_words_and_words() {
    let mut mcu = unlocked();
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(0));
    write(&mut mcu, SRAM, 0x1122_3344);
    write(&mut mcu, LAST, 0x5566_7788);
    mcu.write(SRAM + 1, Size::Byte, 0xAA).unwrap();
    mcu.write(LAST + 2, Size::Half, 0xBBCC).unwrap();
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(0x1122_AA44));
    assert_eq!(mcu.read(LAST, Size::Word), Ok(0xBBCC_7788));
    assert_eq!(mcu.read(LAST + 3, Size::Byte), Ok(0xBB));
    assert_eq!(mcu.read(SRAM + 2, Size::Half), Ok(0x1122));
    assert!(mcu.read(LAST + 4, Size::Word).is_err());
}

/// RM0456 rev 7 section 10.4.7: "After a system reset, the backup domain (...
/// backup registers and backup SRAM) is protected against possible unwanted
/// write accesses".
#[test]
fn a_write_needs_dbp() {
    let mut mcu = unlocked();
    write(&mut mcu, SRAM, 1);
    write(&mut mcu, PWR_DBPR, 0);
    let what = "a write to the backup SRAM while PWR_DBPR's DBP is clear";
    assert_eq!(mcu.write(SRAM, Size::Word, 2), refusal(what));
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(1));
}

/// RM0456 rev 7 section 11.8.29: BKPSRAMEN, the "BKPSRAM clock enable".
#[test]
fn an_access_without_its_clock_is_refused_and_the_content_stays() {
    let mut mcu = unlocked();
    write(&mut mcu, SRAM, 1);
    write(&mut mcu, RCC_AHB1ENR, AHB1ENR & !BKPSRAMEN);
    assert_eq!(mcu.write(SRAM, Size::Word, 2), refusal(NO_CLOCK));
    assert_eq!(mcu.step().map(|_| ()), refusal(NO_CLOCK));
    write(&mut mcu, RCC_AHB1ENR, AHB1ENR);
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(1));
    write(&mut mcu, SRAM, 3);
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(3));
}

/// Its clock does not open it to the core while BDRST is set.
#[test]
fn the_core_does_not_reach_it_during_a_backup_domain_reset() {
    for clocked_again in [false, true] {
        let mut mcu = unlocked();
        write(&mut mcu, RCC_BDCR, BDRST);
        if clocked_again {
            write(&mut mcu, RCC_AHB1ENR, AHB1ENR);
        }
        assert_eq!(mcu.step().map(|_| ()), refusal(HELD));
    }
    let mut mcu = unlocked();
    write(&mut mcu, RCC_BDCR, BDRST);
    write(&mut mcu, RCC_BDCR, 0);
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.r[1], 0);
}

/// The clock is back before the core's load.
#[test]
fn the_core_loads_and_stores() {
    let mut mcu = unlocked();
    write(&mut mcu, SRAM, 0x1234_5678);
    write(&mut mcu, RCC_AHB1ENR, AHB1ENR & !BKPSRAMEN);
    write(&mut mcu, RCC_AHB1ENR, AHB1ENR);
    mcu.cpu.r[2] = 0x9ABC_DEF0;
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.r[1], 0x1234_5678);
    mcu.step().unwrap();
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(0x9ABC_DEF0));
}

/// RM0456 rev 7 section 6.3.1: "BKPSRAM is also erased by hardware in case of a
/// backup domain reset."
#[test]
fn a_backup_domain_reset_erases_it() {
    let mut mcu = unlocked();
    write(&mut mcu, SRAM, 1);
    write(&mut mcu, LAST, 2);
    write(&mut mcu, RCC_BDCR, BDRST);
    assert_eq!(mcu.write(SRAM, Size::Word, 2), refusal(HELD));
    write(&mut mcu, RCC_BDCR, 0);
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(0));
    assert_eq!(mcu.read(LAST, Size::Word), Ok(0));
    write(&mut mcu, SRAM, 3);
    write(&mut mcu, RCC_BDCR, 0);
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(3));
}

/// RM0456 rev 7 section 6.3.1: a system reset is not among what erases it, and
/// section 10.4.7 has it protected afterwards.
#[test]
fn a_system_reset_keeps_it_and_a_power_on_reset_does_not() {
    for (cause, kept) in [(Reset::Software, 1), (Reset::PowerOn, 0)] {
        let mut mcu = unlocked();
        write(&mut mcu, SRAM, 1);
        write(&mut mcu, RCC_AHB1ENR, AHB1ENR & !BKPSRAMEN);
        mcu.reset(cause).unwrap();
        assert_eq!(mcu.read(SRAM, Size::Word), Ok(kept), "{cause:?}");
        // The core loads after the start-up time.
        (mcu.cpu.r[0], mcu.cpu.r[1]) = (SRAM, u32::MAX);
        for _ in 0..3 {
            if mcu.cpu.r[1] == u32::MAX {
                mcu.step().unwrap();
            }
        }
        assert_eq!(mcu.cpu.r[1], kept, "{cause:?}");
        let what = "a write to the backup SRAM while PWR_DBPR's DBP is clear";
        assert_eq!(mcu.write(SRAM, Size::Word, 2), refusal(what));
    }
}

/// RM0456 rev 7 figure 1: the backup SRAM is a slave of the AHB bus matrix that
/// the GPDMA is a master of.
#[test]
fn the_gpdma_writes_and_reads_it() {
    /// CxTR1 for words with SINC and DINC, and CxTR2 with SWREQ (sections
    /// 17.8.12 and 17.8.13).
    const WORDS: u32 = 0b10 | 1 << 3 | 0b10 << 16 | 1 << 19;
    const SWREQ: u32 = 1 << 9;
    const SRAM1: u32 = 0x2000_1000;
    let mut mcu = unlocked();
    (mcu.cpu.r[0], mcu.cpu.r[2]) = (0x2000_0000, 0);
    write(&mut mcu, SRAM1, 0x1122_3344);
    write(&mut mcu, SRAM1 + 4, 0x5566_7788);
    channel(&mut mcu, GPDMA, 0, [WORDS, SWREQ, 8, SRAM1, SRAM]).unwrap();
    pass(&mut mcu, Time::from_us(50));
    assert_eq!(mcu.read(SRAM, Size::Word), Ok(0x1122_3344));
    assert_eq!(mcu.read(SRAM + 4, Size::Word), Ok(0x5566_7788));
    channel(&mut mcu, GPDMA, 1, [WORDS, SWREQ, 8, SRAM, SRAM1 + 8]).unwrap();
    pass(&mut mcu, Time::from_us(50));
    assert_eq!(mcu.read(SRAM1 + 8, Size::Word), Ok(0x1122_3344));
    assert_eq!(mcu.read(SRAM1 + 12, Size::Word), Ok(0x5566_7788));
}
