//! Tests of RAMCFG on the STM32U545, on the whole chip: RM0456 rev 7 chapter 6.

use microsim_asm::thumb_asm;
use microsim_core::sim::{Stop, Time};
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::dma::u5::tests::{GPDMA, channel};
use crate::rcc::u5::tests::{chip, pass, refusal_of};
use crate::stm32u545::{Config, PART, Param, Standalone, device};

mod sram3;
mod sram5;

const RAMCFG: u32 = 0x4002_6000;
const RCC: u32 = 0x4602_0C00;
const RCC_ICSCR1: u32 = RCC + 0x08;
const RCC_AHB1ENR: u32 = RCC + 0x88;
const RCC_AHB3ENR: u32 = RCC + 0x94;
const PWR_VOSR: u32 = 0x4602_080C;
const FLASH_ACR: u32 = 0x4002_2000;

const M1: u32 = 0;
const M2: u32 = STRIDE;
const M4: u32 = 3 * STRIDE;
const M5: u32 = 4 * STRIDE;
/// WSC with one wait state.
const ONE: u32 = 1 << 16;

/// The chip with RAMCFG and PWR clocked, and one wait state of the flash.
fn with_ramcfg() -> Standalone {
    let mut mcu = chip();
    // Section 11.8.29: RAMCFGEN is bit 17.
    mcu.write(RCC_AHB1ENR, Size::Word, 0xD002_0100).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, 1 << 31 | 1 << 2).unwrap();
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    mcu
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(RAMCFG + offset, Size::Word, value)
}

fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    refusal_of("RAMCFG", what)
}

/// Have the MSIS run in `range`: 1 is 24 MHz, 2 is 16 MHz and 4 is 4 MHz
/// (section 11.4.3).
fn msis_set(mcu: &mut Standalone, range: u32) {
    mcu.write(RCC_ICSCR1, Size::Word, range << 28 | 4 << 24 | 1 << 23).unwrap();
}

fn findings(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

/// Section 6.6: the reset values, and WSC in section 6.6.1.
#[test]
fn the_registers_start_at_0_and_keep_wsc() {
    let mut mcu = with_ramcfg();
    for register in REGISTERS {
        let address = RAMCFG + register.offset;
        assert_eq!(mcu.read(address, Size::Word), Ok(0), "{}", register.name);
    }
    for (memory, wsc) in [(M1, 1), (M2, 7), (M4, 2), (M5, 3)] {
        write(&mut mcu, memory + CR, wsc << 16).unwrap();
    }
    for (memory, wsc) in [(M1, 1), (M2, 7), (M4, 2), (M5, 3)] {
        assert_eq!(mcu.read(RAMCFG + memory + CR, Size::Word), Ok(wsc << 16));
    }
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_AHB1ENR, Size::Word, 0xD002_0100).unwrap();
    assert_eq!(mcu.read(RAMCFG + M2 + CR, Size::Word), Ok(0));
}

/// Table 47: in range 4, no wait state up to 16 MHz and one up to 25 MHz.
#[test]
fn the_srams_need_a_wait_state_above_16_mhz_in_range_4() {
    let mut mcu = with_ramcfg();
    mcu.sim.allow(FindingKind::SpeedGrade);
    msis_set(&mut mcu, 2);
    assert_eq!(findings(&mcu), []);
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);

    let mut mcu = with_ramcfg();
    mcu.sim.allow(FindingKind::SpeedGrade);
    write(&mut mcu, M1 + CR, ONE).unwrap();
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade], "SRAM2 needs one too");

    let mut mcu = with_ramcfg();
    write(&mut mcu, M1 + CR, ONE).unwrap();
    write(&mut mcu, M2 + CR, ONE).unwrap();
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), []);
    mcu.sim.allow(FindingKind::SpeedGrade);
    write(&mut mcu, M2 + CR, 0).unwrap();
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);
}

/// Table 47: range 3 and above need no wait states.
#[test]
fn a_change_of_the_voltage_range_counts_too() {
    let mut mcu = with_ramcfg();
    mcu.sim.allow(FindingKind::SpeedGrade);
    mcu.write(PWR_VOSR, Size::Word, 1 << 16).unwrap();
    pass(&mut mcu, Time::from_us(100));
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), []);
    mcu.write(PWR_VOSR, Size::Word, 0).unwrap();
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);
}

/// Sections 6.6.6, 6.6.9 and 6.6.10: the flags may be cleared, and the keys
/// written.
#[test]
fn clearing_flags_and_writing_keys_is_allowed() {
    let mut mcu = with_ramcfg();
    for (offset, value) in
        [(M2 + ICR, 0b11), (M2 + ECCKEYR, 0xAE), (M1 + ERKEYR, 0xCA), (M1 + ERKEYR, 0x53)]
    {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(mcu.read(RAMCFG + offset, Size::Word), Ok(0));
    }
}

/// Sections 11.8.21 and 6.6.1: RCC_AHB1RSTR's RAMCFGRST, bit 17, puts WSC back
/// to 0.
#[test]
fn a_reset_of_ramcfg_alone_takes_the_wait_states_away() {
    let mut mcu = with_ramcfg();
    write(&mut mcu, M1 + CR, ONE).unwrap();
    write(&mut mcu, M2 + CR, ONE).unwrap();
    assert_eq!(mcu.read(RAMCFG + M1 + CR, Size::Word), Ok(ONE));
    for reset in [1 << 17, 0] {
        mcu.write(RCC + 0x60, Size::Word, reset).unwrap();
    }
    assert_eq!(mcu.read(RAMCFG + M1 + CR, Size::Word), Ok(0));
    // Range 4 above 16 MHz needs them.
    mcu.sim.allow(FindingKind::SpeedGrade);
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);
}

const BUSY: &str = "an access to an SRAM while it is erased, which takes until the erase is over";
const PROTECTED: &str = "a write to a page of SRAM2 under write protection (RAMCFG_M2WPR1 and \
                         RAMCFG_M2WPR2)";
const PWR_DBPR: u32 = 0x4602_0828;
/// A word of SRAM1 that the firmware reads and writes while it has nothing else
/// to do, and one that no erase of another SRAM reaches.
const IDLE: u32 = 0x2000_1000;

/// The SRAMs: the offset of their registers, a base, a last word and the size
/// in words (table 6).
const SRAMS: [(u32, u32, u32, u64); 4] = [
    (M1, 0x2000_0000, 0x2002_FFFC, 49_152),
    (M2, 0x2003_0000, 0x2003_FFFC, 16_384),
    (M4, 0x2800_0000, 0x2800_3FFC, 4_096),
    (M5, 0x4003_6400, 0x4003_6BFC, 512),
];

/// Loads r1 from the address in r0. With r3 set, stores r2 there. With r4 set,
/// writes it to the core's SCR and waits for an interrupt.
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cbz r3, 1f
        str r2, [r0]
        b 2f
    1:
        cbz r0, 2f
        ldr r1, [r0]
    2:
        cmp r4, #0
        beq main
        ldr r5, =0xE000ED10
        str r4, [r5]
        wfi
        b main
    "
);

/// The chip of [`with_ramcfg`] with the clocks of SRAM4 and the backup SRAM,
/// DBP set, and a core that runs [`FIRMWARE`].
fn erasable() -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
    mcu
}

fn clock(mcu: &mut Standalone) {
    let enabled = mcu.read(RCC_AHB1ENR, Size::Word).unwrap();
    mcu.write(RCC_AHB1ENR, Size::Word, enabled | 1 << 17).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, 1 << 31 | 1 << 2).unwrap();
}

fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(RAMCFG + offset, Size::Word).unwrap()
}

fn keys(mcu: &mut Standalone, offset: u32, keys: [u32; 2]) {
    for key in keys {
        write(mcu, offset, key).unwrap();
    }
}

fn cycles(mcu: &mut Standalone, cycles: u64) -> Result<(), Fault> {
    let time = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(time).map(|stop| assert_eq!(stop, Stop::Deadline))
}

/// Have the core load from `addr`, or store `value` there.
fn access(mcu: &mut Standalone, addr: u32, value: Option<u32>) -> Result<(), Fault> {
    let idle = mcu.cpu.r[0];
    (mcu.cpu.r[2], mcu.cpu.r[3]) = (value.unwrap_or(0), u32::from(value.is_some()));
    mcu.cpu.r[0] = addr;
    // `main`, so that what the core was about to do does not see them.
    mcu.cpu.pc = 0x0800_0008;
    let result = cycles(mcu, 20);
    (mcu.cpu.r[0], mcu.cpu.r[3]) = (idle, 0);
    result
}

/// The core's access stopped by a guard, with `what`.
fn stopped(what: &'static str) -> Result<(), Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Unmodelled { what },
    })
}

/// Section 6.3.5: the keys, and then SRAMER, erase the memory: "The total
/// duration of each SRAM erase is N AHB clock cycles, where N is the size of
/// the SRAM in 32-bit words." SRAMBUSY is set meanwhile, and SRAMER "is
/// automatically cleared by hardware at the end of the erase operation"
/// (section 6.6.1).
#[test]
fn sramer_erases_each_sram_in_a_cycle_for_each_word() {
    for (memory, first, last, words) in SRAMS {
        let mut mcu = erasable();
        for addr in SRAMS.into_iter().flat_map(|(_, first, last, _)| [first, last]) {
            mcu.write(addr, Size::Word, addr).unwrap();
        }
        keys(&mut mcu, memory + ERKEYR, ERASE_KEYS);
        write(&mut mcu, memory + CR, ONE | SRAMER).unwrap();
        let start = mcu.cycles();
        assert_eq!(read(&mut mcu, memory + CR), ONE | SRAMER);
        while read(&mut mcu, memory + ISR) == SRAMBUSY {
            assert_eq!(read(&mut mcu, memory + CR), ONE | SRAMER);
            cycles(&mut mcu, 1).unwrap();
        }
        let took = mcu.cycles() - start;
        // The core stops at whole instructions.
        assert!((words..words + 8).contains(&took), "{took} for {words} words");
        assert_eq!(read(&mut mcu, memory + CR), ONE);
        for (other, first, last, _) in SRAMS {
            for addr in [first, last] {
                let expected = if other == memory { 0 } else { addr };
                assert_eq!(mcu.read(addr, Size::Word), Ok(expected), "{addr:#x}");
            }
        }
        access(&mut mcu, first, Some(5)).unwrap();
        access(&mut mcu, last, None).unwrap();
        assert_eq!(mcu.read(first, Size::Word), Ok(5));
    }
}

/// Section 6.3.5: "If the SRAM is read or written while an erase is on going,
/// wait states are inserted", which the model does not have. The other SRAMs
/// may be reached.
#[test]
fn an_sram_is_out_of_reach_while_it_is_erased() {
    for (memory, first, last, _) in SRAMS {
        for (addr, value) in [(first, None), (last, Some(1))] {
            let mut mcu = erasable();
            keys(&mut mcu, memory + ERKEYR, ERASE_KEYS);
            write(&mut mcu, memory + CR, SRAMER).unwrap();
            let other = if memory == M1 { SRAMS[1].1 } else { IDLE };
            access(&mut mcu, other, value).unwrap();
            assert_eq!(access(&mut mcu, addr, value), stopped(BUSY), "{addr:#x}");
        }
    }
}

/// Section 6.6.1: SRAMER "can be set by software only after writing the unlock
/// sequence", and section 6.6.10: "Writing a wrong key reactivates the write
/// protection."
#[test]
fn sramer_needs_its_keys() {
    let [first, second] = ERASE_KEYS;
    for sequence in [
        &[][..],
        &[first],
        &[second],
        &[second, first],
        &[first, 0, second],
        &[first, first, second],
        &[first, second, 0],
        &[first, second, second],
        &ECC_KEYS,
    ] {
        let mut mcu = erasable();
        mcu.write(IDLE, Size::Word, 7).unwrap();
        for &key in sequence {
            write(&mut mcu, M1 + ERKEYR, key).unwrap();
        }
        // The keys of another memory do not count.
        keys(&mut mcu, M2 + ERKEYR, ERASE_KEYS);
        write(&mut mcu, M1 + CR, ONE | SRAMER).unwrap();
        assert_eq!(read(&mut mcu, M1 + CR), ONE, "{sequence:x?}");
        assert_eq!(read(&mut mcu, M1 + ISR), 0);
        assert_eq!(mcu.read(IDLE, Size::Word), Ok(7));
    }
    // A wrong key, and then the right ones.
    let mut mcu = erasable();
    write(&mut mcu, M1 + ERKEYR, 1).unwrap();
    keys(&mut mcu, M1 + ERKEYR, ERASE_KEYS);
    write(&mut mcu, M1 + CR, SRAMER).unwrap();
    assert_eq!(read(&mut mcu, M1 + ISR), SRAMBUSY);
}

/// SRAMER is "rs": what a read gave may be written back while the erase runs.
/// Chapter 6 does not say whether the keys unlock a second erase.
#[test]
fn a_second_erase_needs_the_keys_again() {
    let mut mcu = erasable();
    keys(&mut mcu, M5 + ERKEYR, ERASE_KEYS);
    write(&mut mcu, M5 + CR, SRAMER).unwrap();
    cycles(&mut mcu, 500).unwrap();
    write(&mut mcu, M5 + CR, SRAMER).unwrap();
    write(&mut mcu, M5 + CR, 0).unwrap();
    assert_eq!(read(&mut mcu, M5 + CR), SRAMER);
    cycles(&mut mcu, 20).unwrap();
    assert_eq!(read(&mut mcu, M5 + CR), 0);
    let what = "a second write that the keys in RAMCFG_MxERKEYR or RAMCFG_MxECCKEYR unlock, \
                without new ones";
    assert_eq!(write(&mut mcu, M5 + CR, SRAMER), refusal(what));
    keys(&mut mcu, M5 + ERKEYR, ERASE_KEYS);
    write(&mut mcu, M5 + CR, SRAMER).unwrap();
    assert_eq!(read(&mut mcu, M5 + ISR), SRAMBUSY);
}

/// No document says what an erase does in these states.
#[test]
fn an_erase_in_an_undocumented_state_is_refused() {
    const RCC_BDCR: u32 = RCC + 0xF0;
    let backup = "an erase of the backup SRAM by SRAMER without its clock, with PWR_DBPR's DBP \
                  clear or while BDRST holds it in reset";
    let pages = "an erase of SRAM2 by SRAMER with pages under write protection";
    for (addr, value, memory, what) in [
        (RCC_AHB1ENR, 0xC002_0100, M5, backup),
        (PWR_DBPR, 0, M5, backup),
        (RCC_BDCR, 1 << 16, M5, backup),
        (RAMCFG + M2 + WPR2, 1, M2, pages),
    ] {
        let mut mcu = erasable();
        mcu.write(addr, Size::Word, value).unwrap();
        keys(&mut mcu, memory + ERKEYR, ERASE_KEYS);
        assert_eq!(write(&mut mcu, memory + CR, SRAMER), refusal(what), "{addr:#x}");
    }
    // TAMP_CR2's BKERASE, bit 23, and BKBLOCK, bit 22 (section 64.7.2).
    const TAMP_CR2: u32 = 0x4600_7C04;
    let blocks = "an erase of an SRAM by SRAMER while TAMP blocks it";
    let erases = "an erase of an SRAM by SRAMER while a tamper has it erased";
    for (cr2, what) in [(1 << 22, blocks), (1 << 23, erases)] {
        let mut mcu = erasable();
        mcu.write(RCC + 0xA8, Size::Word, 1 << 21).unwrap();
        mcu.write(TAMP_CR2, Size::Word, cr2).unwrap();
        keys(&mut mcu, M2 + ERKEYR, ERASE_KEYS);
        assert_eq!(write(&mut mcu, M2 + CR, SRAMER), refusal(what));
    }
}

/// Section 6.4 has nothing on an erase in Stop mode. Sleep mode has "No
/// effect".
#[test]
fn deep_sleep_during_an_erase_is_refused() {
    // SLEEPDEEP, and SEVONPEND, which changes nothing here.
    for (scr, deep) in [(1 << 2, true), (1 << 4, false)] {
        let mut mcu = erasable();
        keys(&mut mcu, M2 + ERKEYR, ERASE_KEYS);
        write(&mut mcu, M2 + CR, SRAMER).unwrap();
        mcu.cpu.r[4] = scr;
        let what = "Stop, Standby or Shutdown mode while an SRAM is erased";
        let result = cycles(&mut mcu, 20_000);
        assert_eq!(result, if deep { refusal(what) } else { Ok(()) });
        if !deep {
            assert_eq!(read(&mut mcu, M2 + ISR), 0);
        }
    }
}

/// Section 6.3.3: "Each 1-Kbyte page can be write-protected by setting its
/// corresponding PxWP (x = 0 to 63) bit". A write to one is a fault, as the
/// section does not say what becomes of it.
#[test]
fn wpr_protects_the_pages_of_sram2_from_writes() {
    const SRAM2: u32 = 0x2003_0000;
    for page in [0, 7, 8, 31, 32, 63] {
        let start = SRAM2 + 0x400 * page;
        let mut mcu = erasable();
        mcu.write(start, Size::Word, 5).unwrap();
        let register = if page < 32 { WPR1 } else { WPR2 };
        write(&mut mcu, M2 + register, 1 << (page % 32)).unwrap();
        access(&mut mcu, start, None).unwrap();
        assert_eq!(mcu.cpu.r[1], 5);
        for addr in [start.wrapping_sub(4), start + 0x400] {
            if (SRAM2..SRAM2 + 0x1_0000).contains(&addr) {
                access(&mut mcu, addr, Some(1)).unwrap();
                assert_eq!(mcu.read(addr, Size::Word), Ok(1));
            }
        }
        for addr in [start, start + 0x3FC] {
            let mut mcu = erasable();
            write(&mut mcu, M2 + register, 1 << (page % 32)).unwrap();
            assert_eq!(access(&mut mcu, addr, Some(1)), stopped(PROTECTED), "{addr:#x}");
        }
    }
}

/// Sections 6.6.7 and 6.6.8: the bits "are set by software and cleared only by
/// a global RAMCFG reset".
#[test]
fn write_protection_lasts_until_a_reset() {
    let mut mcu = erasable();
    write(&mut mcu, M2 + WPR1, 1).unwrap();
    write(&mut mcu, M2 + WPR2, 2).unwrap();
    write(&mut mcu, M2 + WPR1, 1 << 31).unwrap();
    write(&mut mcu, M2 + WPR2, 0).unwrap();
    assert_eq!([WPR1, WPR2].map(|register| read(&mut mcu, M2 + register)), [1 << 31 | 1, 2]);
    // RAMCFGRST, section 11.8.21.
    for reset in [1 << 17, 0] {
        mcu.write(RCC + 0x60, Size::Word, reset).unwrap();
    }
    assert_eq!([WPR1, WPR2].map(|register| read(&mut mcu, M2 + register)), [0; 2]);
    access(&mut mcu, 0x2003_0000, Some(1)).unwrap();
    write(&mut mcu, M2 + WPR1, 1).unwrap();
    mcu.reset(Reset::Software).unwrap();
    clock(&mut mcu);
    assert_eq!(read(&mut mcu, M2 + WPR1), 0);
    access(&mut mcu, 0x2003_0000, Some(1)).unwrap();
}

/// A page is protected from the GPDMA too.
#[test]
fn the_gpdma_does_not_write_a_protected_page() {
    /// CxTR1 for words with SINC and DINC, and CxTR2 with SWREQ (sections
    /// 17.8.12 and 17.8.13).
    const WORDS: u32 = 0b10 | 1 << 3 | 0b10 << 16 | 1 << 19;
    const SWREQ: u32 = 1 << 9;
    for page in [0, 1] {
        let mut mcu = erasable();
        // GPDMA1EN is bit 0.
        mcu.write(RCC_AHB1ENR, Size::Word, 0xD002_0101).unwrap();
        mcu.write(IDLE, Size::Word, 7).unwrap();
        write(&mut mcu, M2 + WPR1, 1 << page).unwrap();
        let started = channel(&mut mcu, GPDMA, 0, [WORDS, SWREQ, 4, IDLE, 0x2003_0000]);
        let result = started.and_then(|()| cycles(&mut mcu, 100));
        assert_eq!(result.is_err(), page == 0, "{result:?}");
        assert_eq!(mcu.read(0x2003_0000, Size::Word), Ok(if page == 0 { 0 } else { 7 }));
    }
}

#[test]
fn what_ramcfg_does_not_model_is_refused() {
    let off = "RAMCFG with its clock disabled in RCC_AHB1ENR";
    assert_eq!(chip().read(RAMCFG, Size::Word), refusal(off));
    let mut mcu = with_ramcfg();
    let narrow = "an access to RAMCFG narrower than a word";
    assert_eq!(mcu.read(RAMCFG, Size::Byte), refusal(narrow));
    let ecc = "the ECC of SRAM2 or SRAM3 (RAMCFG_MxCR ECCE) on a chip built without the option \
               SRAM2_ECC or SRAM3_ECC at 0";
    let reserved = "setting a reserved bit of RAMCFG_MxCR";
    for (offset, value, what) in [
        (M2 + CR, ECCE, ecc),
        (M1 + CR, ECCE, reserved),
        (M4 + CR, ALE, reserved),
        (M1 + CR, 1 << 1, reserved),
        (M2 + IER, 1 << 2, "setting a reserved bit of RAMCFG_MxIER"),
        (M2 + ICR, 1 << 2, "setting a reserved bit of RAMCFG_MxICR"),
        (M1 + ERKEYR, 1 << 8, "setting a reserved bit of a key register of RAMCFG"),
        (M2 + ECCKEYR, 1 << 8, "setting a reserved bit of a key register of RAMCFG"),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what), "{offset:#x}");
    }
    // The chip has no SRAM3.
    assert!(write(&mut mcu, 2 * STRIDE, 0).is_err());
}
