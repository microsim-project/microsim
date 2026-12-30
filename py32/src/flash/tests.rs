//! Tests of the flash memory interface.
//!
//! RM is the PY32F030 Reference Manual V1.6, DS the PY32F030 Datasheet V1.8.
//! The parameters are typical: programming takes 1 ms and erasing 3 ms (DS
//! table 5-18).

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::py32f030::{Config, Standalone, device};
use crate::testing::{RCC_AHBENR, RCC_CFGR, RCC_CSR};

mod f002b;
mod f002b_c;
mod f031;
mod f040;
mod f040_e;

const FLASH: u32 = 0x0800_0000;
const BASE: u32 = 0x4002_2000;
const RCC_CR: u32 = 0x4002_1000;
const RCC_ICSCR: u32 = 0x4002_1004;
/// A page and a sector that the program is not in.
const TARGET: u32 = FLASH + 0x3000;
/// The interrupt's bit, RM section 12.1.3.
const IRQ: u64 = 1 << 3;

/// Writes the value at `r4 + 4` to the address at `r4`, once that is not 0, and
/// goes on to the next pair.
const WRITER: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r4, =0x20000100
    1:  ldr r2, [r4]
        cmp r2, #0
        beq 1b
        ldr r3, [r4, #4]
        str r3, [r2]
        adds r4, #8
        b 1b
    "
);

/// A PY32F030 whose core runs [`WRITER`] from its flash. The test accesses the
/// registers as a debugger would, and has the core write to the flash.
struct Rig {
    mcu: Standalone,
    /// Where the next address for [`WRITER`] goes.
    next: u32,
}

/// A chip just out of reset.
fn locked() -> Rig {
    with(Config::new(device()).params(Param::Typical))
}

fn with(config: Config) -> Rig {
    let mcu = Standalone::new(config.skip_start_up()).unwrap();
    let mut rig = Rig { mcu, next: 0x2000_0100 };
    rig.load();
    rig
}

/// Reads the word at `r0`, or 4 bytes on writes `r1` to it, and stays there.
const STUB: [u16; 4] = [
    0x6802, // ldr r2, [r0]
    0xE7FE, // b .
    0x6001, // str r1, [r0]
    0xE7FE, // b .
];
/// Where [`STUB`] is in the flash besides, in an SDK area of the steps 2 and 3
/// and outside of it, and where in the RAM.
const INSIDE: u32 = FLASH + 0x1000;
const OUTSIDE: u32 = FLASH + 0x2000;
const IN_RAM: u32 = 0x2000_0800;
/// FLASH_SDKR for an SDK area of the steps 2 and 3, 0x1000 to 0x1FFF of the
/// flash: RM section 4.6.1.
const SDK: u32 = 3 << 8 | 2;
/// What the guard of the flash says.
const FORBIDDEN: &str = "its read protection or its SDK area forbids";

/// A chip whose FLASH_CR is unlocked, with the timing for the 8 MHz HSI.
fn unlocked() -> Rig {
    let mut rig = locked();
    rig.unlock();
    rig.timing_set(1);
    rig
}

impl Rig {
    /// Put [`WRITER`] and [`STUB`] into the flash.
    fn load(&mut self) {
        self.mcu.load(&elf_parse(WRITER, EM_ARM).unwrap()).unwrap();
        let data: Vec<u8> = STUB.iter().flat_map(|half| half.to_le_bytes()).collect();
        let stubs = [INSIDE, OUTSIDE].map(|addr| Segment { addr, data: data.clone() });
        self.mcu.load(&stubs).unwrap();
    }

    /// Have the core run on at `pc`, with `r0` at `address`, for 10 µs.
    fn go(&mut self, pc: u32, address: u32) -> Result<(), String> {
        (self.mcu.cpu.pc, self.mcu.cpu.r[0]) = (pc, address);
        self.wait_us(10)
    }

    /// Have the core read `address` with the [`STUB`] at `stub`.
    fn read_from(&mut self, stub: u32, address: u32) -> Result<u32, String> {
        self.go(stub, address).map(|()| self.mcu.cpu.r[2])
    }

    /// Have the core write to `address` with the [`STUB`] at `stub`.
    fn write_from(&mut self, stub: u32, address: u32) -> Result<(), String> {
        self.go(stub + 4, address)
    }

    /// Have the core stay in the RAM, which has [`STUB`] too.
    fn stay_in_ram(&mut self) {
        for (address, half) in (IN_RAM..).step_by(2).zip(STUB) {
            self.mcu.write(address, Size::Half, half.into()).unwrap();
        }
        self.go(IN_RAM + 2, 0).unwrap();
    }

    /// Program an option register's bytes, load them, and unlock FLASH_CR
    /// again.
    fn relaunch(&mut self, register: u32, value: u32) {
        self.launch_options(register, value);
        self.unlock();
        self.timing_set(1);
    }

    /// Have the DMA read a word of the flash.
    fn dma_read(&mut self, address: u32) -> Result<(), String> {
        const DMA: u32 = 0x4002_0000;
        self.or(RCC_AHBENR, 1);
        // CCR1, CNDTR1, CPAR1 and CMAR1: RM section 11.5. A word from memory
        // to memory.
        for (offset, value) in [(0xC, 1), (0x10, address), (0x14, 0x2000_0700)] {
            self.mcu.write(DMA + offset, Size::Word, value).unwrap();
        }
        let ccr = 1 << 14 | 0b10 << 10 | 0b10 << 8 | 1;
        self.mcu.write(DMA + 0x8, Size::Word, ccr).unwrap();
        self.wait_us(10)
    }

    #[track_caller]
    fn get(&mut self, offset: u32) -> u32 {
        self.mcu.read(BASE + offset, Size::Word).unwrap()
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) {
        self.mcu.write(BASE + offset, Size::Word, value).unwrap();
    }

    /// The fault that a write to a register raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(BASE + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn unlock(&mut self) {
        for key in KEYS {
            self.set(reg::KEYR, key);
        }
    }

    fn options_unlock(&mut self) {
        for key in OPTION_KEYS {
            self.set(reg::OPTKEYR, key);
        }
    }

    /// Copy the factory's timing for the frequency that HSI_FS `index` selects.
    fn timing_set(&mut self, index: u32) {
        let words = [0, 1, 2, 3, 4].map(|word| {
            let address = 0x1FFF_0F1C + 0x14 * index + 4 * word;
            self.mcu.read(address, Size::Word).unwrap()
        });
        // RM sections 4.5.3 to 4.5.7.
        self.set(reg::TS0, words[0] & 0xFF);
        self.set(reg::TS1, words[0] >> 16);
        self.set(reg::TS3, words[0] >> 8 & 0xFF);
        self.set(reg::TS2P, words[1] & 0xFF);
        self.set(reg::TPS3, words[1] >> 16);
        self.set(reg::PERTPE, words[2]);
        self.set(reg::SMERTPE, words[3]);
        self.set(reg::PRGTPE, words[4] & 0xFFFF);
        self.set(reg::PRETPE, words[4] >> 16);
    }

    /// Have the option bytes programmed with `value` for an option register.
    fn options_program(&mut self, register: u32, value: u32) {
        self.program_options_after(register, value, 4010);
    }

    /// Have them programmed, which takes less than `us` microseconds.
    fn program_options_after(&mut self, register: u32, value: u32, us: u64) {
        self.options_unlock();
        self.set(register, value);
        self.set(reg::CR, OPTSTRT);
        self.set(reg::OPTION_START, 0);
        self.wait_us(us).unwrap();
    }

    /// Program an option register's bytes, and load them.
    fn launch_options(&mut self, register: u32, value: u32) {
        self.options_program(register, value);
        self.set(reg::CR, OBL_LAUNCH);
        self.wait_us(10).unwrap();
    }

    /// Set the bits `bits` of the register at `address`.
    fn or(&mut self, address: u32, bits: u32) {
        let value = self.mcu.read(address, Size::Word).unwrap() | bits;
        self.mcu.write(address, Size::Word, value).unwrap();
    }

    fn pf2(&self) -> Level {
        self.mcu.nets().level(self.mcu.pad("PF2").unwrap())
    }

    /// Make PF2 an output, which drives low. RM section 9.4.1.
    fn pf2_as_output(&mut self) -> Result<(), String> {
        const GPIOF_MODER: u32 = 0x5000_1400;
        self.or(0x4002_1034, 1 << 5); // RCC_IOPENR
        let moder = self.mcu.read(GPIOF_MODER, Size::Word).unwrap();
        let written = self.mcu.write(GPIOF_MODER, Size::Word, moder & !(0b11 << 4) | 0b01 << 4);
        self.wait_us(1)?;
        written.map_err(|error| error.to_string())
    }

    fn wait_us(&mut self, us: u64) -> Result<(), String> {
        let later = self.mcu.now() + Time::from_us(us);
        self.mcu
            .advance_to(later)
            .map(|stop| assert_eq!(stop, Stop::Deadline))
            .map_err(|e| e.to_string())
    }

    /// Have the core write `value` to `address`, which it does within 10 µs.
    fn poke(&mut self, address: u32, value: u32) -> Result<(), String> {
        self.mcu.write(self.next + 4, Size::Word, value).unwrap();
        self.mcu.write(self.next, Size::Word, address).unwrap();
        self.next += 8;
        self.wait_us(10)
    }

    /// Have the core write the page at `page` as RM section 4.2.3.2 has it,
    /// with PG set. The operation has started then.
    #[track_caller]
    fn page_write(&mut self, page: u32) {
        for word in 0..32 {
            if word == 31 {
                let cr = self.get(reg::CR);
                self.set(reg::CR, cr | PGSTRT);
            }
            self.poke(page + 4 * word, 0x1234_0000 + word).unwrap();
        }
    }

    #[track_caller]
    fn program(&mut self, page: u32) {
        self.set(reg::CR, PG);
        self.page_write(page);
        self.wait_us(1000).unwrap();
        assert_eq!(self.get(reg::SR), 0);
        self.set(reg::CR, 0);
    }

    #[track_caller]
    fn word(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    fn requests(&self) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() & IRQ != 0
    }
}

/// RM sections 4.8.1 to 4.8.9 give the reset values, and section 4.4.1 the
/// production values of the option bytes.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut rig = locked();
    assert_eq!((rig.get(reg::ACR), rig.get(reg::SR)), (0, 0));
    assert_eq!((rig.get(reg::KEYR), rig.get(reg::OPTKEYR)), (0, 0));
    assert_eq!((rig.get(reg::CR), rig.get(reg::STCR)), (0xC000_0000, 0x6400));
    assert_eq!((rig.get(reg::OPTR), rig.get(reg::SDKR)), (0xBEAA, 0x001F));
    assert_eq!(rig.get(reg::WRPR), 0xFFFF);
    assert_eq!((rig.get(reg::SMERTPE), rig.get(reg::PRETPE)), (0x11940, 0x12C0));
}

/// RM section 4.8.1: LATENCY is bit 0, and the only bit. It is needed above 24
/// MHz.
#[test]
fn latency_is_the_wait_state_that_48_mhz_needs() {
    let mut rig = locked();
    // The HSI at 24 MHz with the factory's trim, and the PLL on it.
    let trim = rig.word(0x1FFF_0F10);
    let icscr = rig.word(RCC_ICSCR) & !0xFFFF;
    rig.mcu.write(RCC_ICSCR, Size::Word, icscr | trim).unwrap();
    let cr = rig.word(RCC_CR);
    rig.mcu.write(RCC_CR, Size::Word, cr | 1 << 24).unwrap();
    rig.wait_us(100).unwrap();
    assert!(rig.mcu.write(RCC_CFGR, Size::Word, 2).is_err(), "without the wait state");
    rig.mcu.write(BASE, Size::Byte, 1).unwrap();
    assert_eq!(rig.get(reg::ACR), 1);
    rig.mcu.write(RCC_CFGR, Size::Word, 2).unwrap();
    assert!(rig.mcu.write(BASE, Size::Word, 0).is_err(), "HCLK is 48 MHz");
    assert!(rig.mcu.write(BASE, Size::Word, 3).is_err(), "a reserved bit");
    assert_eq!(rig.get(reg::ACR), 1);
}

/// RM section 4.8.1 gives FLASH_ACR the reset value 0, and Puya's SVD 0x600.
/// The Rust crate py32f0xx-hal, made from the SVD, writes that.
#[test]
fn flash_acr_takes_its_reserved_bits_as_puyas_svd_has_them() {
    let mut rig = locked();
    for (value, reads) in [(0x601, 1), (0x600, 0)] {
        rig.mcu.write(BASE, Size::Word, value).unwrap();
        assert_eq!(rig.get(reg::ACR), reads);
    }
    for value in [0x602, 0x500, 0x200] {
        assert!(rig.mcu.write(BASE, Size::Word, value).is_err(), "{value:#x}");
    }
}

/// RM section 4.2.3.1: FLASH_CR takes no writes until KEY1 and KEY2 were
/// written to FLASH_KEYR. Setting LOCK locks it again.
#[test]
fn two_keys_unlock_flash_cr_and_lock_locks_it_again() {
    let mut rig = locked();
    rig.set(reg::CR, PG);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    rig.set(reg::KEYR, 0x4567_0123);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    rig.set(reg::KEYR, 0xCDEF_89AB);
    assert_eq!(rig.get(reg::CR), OPTLOCK);
    rig.set(reg::CR, PG);
    assert_eq!(rig.get(reg::CR), OPTLOCK | PG, "OPTLOCK is only set by software");
    rig.set(reg::CR, LOCK);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    rig.set(reg::CR, PG);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    rig.unlock();
    assert_eq!(rig.get(reg::CR), OPTLOCK);
}

/// RM section 4.2.3.1: "This is done after the first write cycle if KEY1 does
/// not match, or during the second write cycle if KEY1 has been correctly
/// written but KEY2 does not match."
#[test]
fn a_wrong_key_is_a_fault() {
    let mut rig = locked();
    let fault = rig.refused(reg::KEYR, KEYS[1]);
    assert!(fault.contains("a wrong key in FLASH_KEYR or FLASH_OPTKEYR"), "{fault}");
    let mut rig = locked();
    rig.set(reg::KEYR, KEYS[0]);
    assert!(rig.refused(reg::KEYR, KEYS[0]).contains("a wrong key"));
    let mut rig = unlocked();
    assert!(rig.refused(reg::OPTKEYR, KEYS[0]).contains("a wrong key"));
    let mut rig = unlocked();
    rig.set(reg::OPTKEYR, OPTION_KEYS[0]);
    assert!(rig.refused(reg::OPTKEYR, 0).contains("a wrong key"));
}

/// RM section 4.4.2: the option bytes unlock after FLASH_CR, with keys of their
/// own. "If software sets the Lock bit, the OPTLOCK bit is also automatically
/// set."
#[test]
fn two_more_keys_unlock_the_option_bytes() {
    let mut rig = locked();
    assert!(rig.refused(reg::OPTKEYR, OPTION_KEYS[0]).contains("FLASH_CR locked"));
    let mut rig = unlocked();
    rig.set(reg::CR, OPTSTRT);
    assert_eq!(rig.get(reg::CR), OPTLOCK, "OPTSTRT is locked");
    rig.set(reg::OPTKEYR, 0x0819_2A3B);
    rig.set(reg::OPTKEYR, 0x4C5D_6E7F);
    assert_eq!(rig.get(reg::CR), 0);
    rig.set(reg::CR, OPTLOCK);
    assert_eq!(rig.get(reg::CR), OPTLOCK);
    rig.options_unlock();
    rig.set(reg::CR, LOCK);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
}

/// RM section 4.2.3.2, steps 4 to 9, and DS table 5-18: tprog is 1.0 ms. RM
/// section 4.8.5: the hardware clears PGSTRT, and not PG.
#[test]
fn a_page_is_programmed_with_32_words_in_tprog() {
    let mut rig = unlocked();
    rig.set(reg::CR, PG | EOPIE);
    rig.page_write(TARGET);
    assert_eq!(rig.get(reg::SR), BSY);
    assert_eq!(rig.get(reg::CR), OPTLOCK | PG | EOPIE | PGSTRT);
    rig.wait_us(985).unwrap();
    assert_eq!((rig.get(reg::SR), rig.requests()), (BSY, false));
    assert_eq!(rig.word(TARGET), u32::MAX);
    rig.wait_us(10).unwrap();
    assert_eq!((rig.get(reg::SR), rig.requests()), (EOP, true));
    assert_eq!(rig.get(reg::CR), OPTLOCK | PG | EOPIE);
    for word in 0..32 {
        assert_eq!(rig.word(TARGET + 4 * word), 0x1234_0000 + word);
    }
    assert_eq!((rig.word(TARGET - 4), rig.word(TARGET + 128)), (u32::MAX, u32::MAX));
    rig.set(reg::SR, EOP);
    assert_eq!((rig.get(reg::SR), rig.requests()), (0, false));
    // The next page, with PG still set.
    rig.page_write(TARGET + 128);
    rig.wait_us(1000).unwrap();
    assert_eq!(rig.word(TARGET + 252), 0x1234_001F);
}

/// RM section 4.8.4, EOP: "This bit is only set if the EOPIE bit in the
/// FLASH_CR register is enabled".
#[test]
fn eop_is_not_set_without_eopie() {
    let mut rig = unlocked();
    rig.set(reg::CR, PER);
    rig.poke(TARGET, 0).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(3000).unwrap();
    assert_eq!(rig.get(reg::SR), 0);
}

/// RM sections 4.2.3.3 to 4.2.3.5: a word written anywhere in a page, a sector
/// or the flash erases it. DS table 5-18: tERASE is 3.0 ms for all.
#[test]
fn a_word_erases_its_page_its_sector_or_all_of_the_flash() {
    let pages = [TARGET - 128, TARGET, TARGET + 128, TARGET + 4096];
    let left = |mode: u32| {
        let mut rig = unlocked();
        for page in pages {
            rig.program(page);
        }
        rig.set(reg::CR, mode | EOPIE);
        rig.poke(TARGET + 0x44, 0x55).unwrap();
        rig.wait_us(2985).unwrap();
        assert_eq!(rig.get(reg::SR), BSY);
        assert_eq!(rig.word(TARGET), 0x1234_0000);
        // The program is gone too after a mass erase, so the core faults.
        let _ = rig.wait_us(10);
        assert_eq!(rig.get(reg::SR), EOP);
        pages.map(|page| rig.word(page + 124) == 0x1234_001F)
    };
    assert_eq!(left(PER), [true, false, true, true]);
    assert_eq!(left(SER), [true, false, false, true]);
    assert_eq!(left(MER), [false; 4]);
}

/// DS table 5-18: at most 1.5 ms to program and 4.5 ms to erase.
#[test]
fn a_chip_may_take_the_datasheets_maximum() {
    let mut rig = with(Config::new(device()).params(Param::Maximum));
    rig.unlock();
    rig.timing_set(1);
    rig.set(reg::CR, PER);
    rig.poke(TARGET, 0).unwrap();
    rig.wait_us(4485).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(10).unwrap();
    assert_eq!(rig.get(reg::SR), 0);
    rig.set(reg::CR, PG);
    rig.page_write(TARGET);
    rig.wait_us(1485).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(10).unwrap();
    assert_eq!(rig.get(reg::SR), 0);
    let config = Config::new(device());
    assert!(config.clone().param("tprog", Time::from_us(1_501)).is_err());
    assert!(config.param("tERASE", Time::from_us(4_501)).is_err());
}

/// RM section 4.2.3: "any attempt to read the Flash memory will stall the bus",
/// and section 4.2.3.1: "any attempt to write FLASH_CR register will cause the
/// AHB bus to stall until the BSY1 bit is cleared". Code in RAM runs on.
#[test]
fn only_accesses_to_the_flash_and_to_flash_cr_wait_for_an_operation() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =copied
            ldr r1, =0x20000201
            subs r2, r1, #1
            movs r3, #end - copied
        1:  subs r3, #2
            ldrh r4, [r0, r3]
            strh r4, [r2, r3]
            bne 1b
            ldr r0, =0x08003000
            ldr r2, =0x40022000
            ldr r3, =0x1FFF0E80
            movs r4, #0
            bx r1
            .align 2
        copied:
            str r0, [r0]        @ starts the erase
            ldr r5, [r2, #0x10] @ FLASH_SR
            cmp r6, #1
            beq 2f
            cmp r6, #2
            beq 3f
            ldr r4, [r0]
            b 4f
        2:  str r4, [r2, #0x14] @ FLASH_CR
            b 4f
        3:  ldr r4, [r3]
        4:  ldr r7, [r2, #0x10]
            b .
        end:
        "
    );
    // The access that waits: the flash, FLASH_CR, and the option bytes.
    for access in 0..3 {
        let mut rig = unlocked();
        rig.mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        rig.set(reg::CR, PER);
        rig.mcu.cpu.r[6] = access;
        rig.wait_us(2900).unwrap();
        assert_eq!((rig.mcu.cpu.r[5], rig.mcu.cpu.r[7]), (BSY, 0), "{access}");
        assert_eq!(rig.get(reg::SR), BSY);
        rig.mcu.cpu.r[7] = 99;
        rig.wait_us(200).unwrap();
        assert_eq!(rig.mcu.cpu.r[7], 0, "the core went on after {access}");
        assert_eq!(rig.mcu.cpu.r[4], [u32::MAX, 0, 0x4155_BEAA][access as usize]);
        assert_eq!(rig.get(reg::CR), OPTLOCK | if access == 1 { 0 } else { PER });
    }
}

/// RM section 4.2.3.2: only 32 words, from a page's first to its last, with
/// PGSTRT set before the last.
#[test]
fn a_page_that_is_not_written_as_the_manual_says_is_a_fault() {
    let fault = |words: &[u32]| {
        let mut rig = unlocked();
        rig.set(reg::CR, PG);
        words.iter().find_map(|word| rig.poke(TARGET + 4 * word, 0).err()).unwrap()
    };
    let order = "not written word by word from its first to its last";
    assert!(fault(&[1]).contains(order));
    assert!(fault(&[0, 2]).contains(order));
    assert!(fault(&[0, 0]).contains(order));
    assert!(fault(&[0, 1, 32]).contains(order));
    let all: Vec<u32> = (0..32).collect();
    assert!(fault(&all).contains("without FLASH_CR's PGSTRT"));

    let mut rig = unlocked();
    rig.set(reg::CR, PG);
    assert!(rig.refused(reg::CR, PG | PGSTRT).contains("other than before the last word"));
    let mut rig = unlocked();
    rig.set(reg::CR, PG);
    rig.poke(TARGET, 0).unwrap();
    rig.set(reg::CR, PG | EOPIE);
    assert!(rig.refused(reg::CR, 0).contains("with part of a page written"));
}

/// AN1065 V1.6 section 14: a page is erased before it is written.
#[test]
fn a_page_that_is_not_erased_cannot_be_programmed() {
    let mut rig = unlocked();
    rig.program(TARGET);
    rig.set(reg::CR, PER);
    rig.poke(TARGET, 0).unwrap();
    rig.wait_us(3000).unwrap();
    rig.program(TARGET);
    rig.set(reg::CR, PG);
    let results: Vec<_> = (0..32)
        .filter_map(|word| {
            if word == 31 {
                rig.set(reg::CR, PG | PGSTRT);
            }
            rig.poke(TARGET + 4 * word, 0).err()
        })
        .collect();
    let [fault] = &results[..] else { panic!("{results:?}") };
    assert!(fault.contains("programming a page of the flash that is not erased"), "{fault}");
}

/// RM section 4.7: a write narrower than a word is a HardFault.
#[test]
fn a_write_to_the_flash_that_starts_nothing_is_a_fault() {
    let fault = |cr: u32, address: u32| {
        let mut rig = unlocked();
        rig.set(reg::CR, cr);
        rig.poke(address, 0).unwrap_err()
    };
    assert!(fault(0, TARGET).contains("no operation selected in FLASH_CR"));
    assert!(fault(PG | PER, TARGET).contains("more than one operation"));
    assert!(fault(PER, 0x3000).contains("through its addresses from 0"));
    assert!(fault(PER, 0x1FFF_0E80).contains("a write to the option bytes"));
    let mut rig = unlocked();
    rig.set(reg::CR, PER);
    let outside = rig.mcu.write(TARGET, Size::Word, 0).unwrap_err().to_string();
    assert!(outside.contains("by a debugger or a DMA"), "{outside}");

    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x08003000
            strh r0, [r0]
            b .
        "
    );
    rig.mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let fault = rig.wait_us(10).unwrap_err();
    assert!(fault.contains("narrower than a word, which is a HardFault"), "{fault}");
}

/// RM section 4.2.3.6 and AN1065: the timing registers have to hold the
/// factory's values for the HSI's frequency. RM section 4.2.3: "the HSI must be
/// turned on".
#[test]
fn an_operation_needs_the_hsi_and_the_factorys_timing_for_it() {
    let mut rig = locked();
    rig.unlock();
    rig.set(reg::CR, PER);
    let fault = rig.poke(TARGET, 0).unwrap_err();
    assert!(fault.contains("other than the factory's for the HSI's frequency"), "{fault}");

    // The HSI at 16 MHz, first with the timing for 8 MHz.
    let at_16_mhz = |index: u32| {
        let mut rig = locked();
        rig.unlock();
        let trim = rig.word(0x1FFF_0F08);
        let icscr = rig.word(RCC_ICSCR) & !0xFFFF;
        rig.mcu.write(RCC_ICSCR, Size::Word, icscr | trim).unwrap();
        rig.timing_set(index);
        rig.set(reg::CR, PER);
        rig.poke(TARGET, 0)
    };
    assert!(at_16_mhz(1).is_err());
    assert_eq!(at_16_mhz(2), Ok(()));

    // The core on the LSI, with the HSI off.
    let mut rig = unlocked();
    rig.mcu.write(RCC_CSR, Size::Word, 1).unwrap();
    rig.wait_us(200).unwrap();
    rig.mcu.write(RCC_CFGR, Size::Word, 3).unwrap();
    rig.mcu.write(RCC_CR, Size::Word, 0).unwrap();
    rig.set(reg::CR, PER);
    rig.mcu.write(rig.next, Size::Word, TARGET).unwrap();
    let fault = rig.wait_us(1000).unwrap_err();
    assert!(fault.contains("with the HSI off"), "{fault}");
}

/// RM sections 4.5.3 to 4.5.7: a chip has words of its own.
#[test]
fn the_timing_that_an_operation_needs_is_this_chips() {
    let config = Config::new(device()).params(Param::Typical);
    let config = config.factory_word(0x1FFF_0F30, 0x0090_3C3D).unwrap();
    let mut rig = with(config);
    rig.unlock();
    rig.timing_set(1);
    assert_eq!((rig.get(reg::TS0), rig.get(reg::TS1), rig.get(reg::TS3)), (0x3D, 0x90, 0x3C));
    rig.set(reg::CR, PER);
    rig.poke(TARGET, 0).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
}

/// RM section 4.4.2: the option bytes are erased and programmed with what the
/// registers hold and its complement, and the registers go on showing the
/// values that were loaded. OBL_LAUNCH resets the chip and loads the new ones.
/// RM section 8.6.19: that sets OBLRSTF, bit 25 of RCC_CSR.
#[test]
fn new_option_bytes_are_loaded_by_obl_launch() {
    let mut rig = unlocked();
    rig.set(reg::WRPR, 0xFFF7);
    assert_eq!(rig.get(reg::WRPR), 0xFFFF, "FLASH_WRPR is write-protected");
    rig.options_unlock();
    rig.set(reg::WRPR, 0xFFF7);
    assert_eq!(rig.get(reg::WRPR), 0xFFF7);
    rig.set(reg::CR, OPTSTRT | EOPIE);
    rig.set(reg::OPTION_START, 0xFF);
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(3990).unwrap();
    assert_eq!(rig.get(reg::SR), BSY, "tERASE and tprog are 4 ms");
    rig.wait_us(20).unwrap();
    assert_eq!((rig.get(reg::SR), rig.get(reg::CR)), (EOP, EOPIE));
    assert_eq!(rig.get(reg::WRPR), 0xFFFF);
    let page = [0x0, 0x4, 0xC].map(|offset| rig.word(0x1FFF_0E80 + offset));
    assert_eq!(page, [0x4155_BEAA, 0xFFE0_001F, 0x0008_FFF7]);

    // Any other reset loads nothing.
    rig.mcu.reset(Reset::Software).unwrap();
    rig.wait_us(10).unwrap();
    assert_eq!(rig.get(reg::WRPR), 0xFFFF);
    rig.unlock();
    rig.options_unlock();
    rig.set(reg::CR, OBL_LAUNCH);
    rig.wait_us(10).unwrap();
    assert_eq!((rig.get(reg::CR), rig.get(reg::WRPR)), (LOCK | OPTLOCK, 0xFFF7));
    assert_ne!(rig.word(RCC_CSR) & 1 << 25, 0);
    // The option bytes stay through every reset.
    rig.mcu.reset(Reset::PowerOn).unwrap();
    rig.wait_us(10).unwrap();
    assert_eq!(rig.get(reg::WRPR), 0xFFF7);
}

/// RM section 4.6.3: a protected sector is neither erased nor programmed, and
/// the flash is not erased "even if only one area is set as write-protected".
/// WRPERR is set, and requests the interrupt with ERRIE.
#[test]
fn write_protection_leaves_the_flash_as_it_is_and_sets_wrperr() {
    let mut rig = unlocked();
    rig.program(TARGET);
    rig.options_unlock();
    // Sector 3, which TARGET is in.
    rig.set(reg::WRPR, 0xFFF7);
    rig.set(reg::CR, OPTSTRT);
    rig.set(reg::OPTION_START, 0);
    rig.wait_us(4010).unwrap();
    // The writer starts again with the reset, and finds nothing to write.
    for address in (0x2000_0100..rig.next).step_by(4) {
        rig.mcu.write(address, Size::Word, 0).unwrap();
    }
    rig.next = 0x2000_0100;
    rig.set(reg::CR, OBL_LAUNCH);
    rig.wait_us(10).unwrap();
    rig.unlock();
    rig.timing_set(1);
    for (mode, address) in [(PER, TARGET), (SER, TARGET), (MER, FLASH + 0x5000)] {
        rig.set(reg::CR, mode | ERRIE | EOPIE);
        rig.poke(address, 0).unwrap();
        assert_eq!((rig.get(reg::SR), rig.requests()), (WRPERR, true));
        rig.set(reg::SR, WRPERR);
        assert_eq!((rig.get(reg::SR), rig.requests()), (0, false));
        assert_eq!(rig.word(TARGET), 0x1234_0000);
    }
    rig.set(reg::CR, PG);
    rig.page_write(TARGET + 128);
    assert_eq!((rig.get(reg::SR), rig.requests()), (WRPERR, false));
    assert_eq!(rig.get(reg::CR), OPTLOCK | PG);
    assert_eq!(rig.word(TARGET + 128), u32::MAX);
    rig.set(reg::SR, WRPERR);
    rig.program(TARGET + 4096);
    assert_eq!(rig.word(TARGET + 4096), 0x1234_0000);
}

/// RM section 4.8.5, OBL_LAUNCH: "This bit cannot be written if the OPTLOCK bit
/// is set." The option byte examples for Puya's LL library, such as
/// WriteOptionBytes, set LOCK and OPTLOCK first and expect the reset.
#[test]
fn obl_launch_while_the_option_bytes_are_locked_is_a_fault() {
    let mut rig = locked();
    assert!(rig.refused(reg::CR, LOCK | OPTLOCK | OBL_LAUNCH).contains("while OPTLOCK is set"));
    rig.unlock();
    assert!(rig.refused(reg::CR, OPTLOCK | OBL_LAUNCH).contains("while OPTLOCK is set"));
    rig.options_unlock();
    rig.set(reg::CR, OBL_LAUNCH);
}

/// RM section 4.8.6: WWDG_SW, bit 13.
#[test]
fn an_option_that_is_not_modelled_and_that_firmware_changes_is_a_fault_once_loaded() {
    let fault = |register: u32, value: u32| {
        let mut rig = unlocked();
        rig.options_program(register, value);
        rig.set(reg::CR, OBL_LAUNCH);
        rig.wait_us(10).unwrap_err()
    };
    assert!(fault(reg::OPTR, 0x9EAA).contains("a WWDG_SW that firmware changed"));
}

/// RM section 4.8.6: BOR_EN, bit 8, and BOR_LEV, bits 11:9, here 011 for 2.4 V
/// and 2.3 V. Section 4.4.2: the options are in force once loaded, by
/// OBL_LAUNCH or a power reset.
#[test]
fn firmware_can_switch_the_brown_out_reset_on() {
    let start = || {
        let mut rig = unlocked();
        rig.mcu.volts_set(3.3);
        rig.options_program(reg::OPTR, 0xB7AA);
        rig
    };
    let mut rig = start();
    rig.mcu.volts_set(2.2);
    rig.wait_us(10).unwrap();
    assert!(!rig.mcu.chip.held_in_reset(), "not loaded yet");
    rig.mcu.volts_set(3.3);
    rig.set(reg::CR, OBL_LAUNCH);
    rig.wait_us(10).unwrap();
    assert!(!rig.mcu.chip.held_in_reset());
    rig.mcu.volts_set(2.2);
    rig.wait_us(10).unwrap();
    assert!(rig.mcu.chip.held_in_reset());

    // Which of the two the detector starts from is not described.
    let mut rig = start();
    rig.mcu.volts_set(2.35);
    rig.set(reg::CR, OBL_LAUNCH);
    assert!(rig.wait_us(10).unwrap_err().contains("between its two thresholds"));
}

/// RM section 4.4.2: "After power-on reset (POR, BOR)" the option bytes are
/// loaded.
#[test]
fn a_brown_out_reset_loads_the_option_bytes() {
    let config = Config::new(device()).option("BOR_EN", 1).params(Param::Typical);
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.volts_set(3.4);
    let mut rig = Rig { mcu, next: 0x2000_0100 };
    rig.load();
    rig.wait_us(10).unwrap();
    rig.unlock();
    rig.timing_set(1);
    rig.options_program(reg::WRPR, 0xFFF7);
    assert_eq!(rig.get(reg::WRPR), 0xFFFF);
    for volts in [3.0, 3.4] {
        rig.mcu.volts_set(volts);
        rig.wait_us(10).unwrap();
    }
    assert_eq!(rig.get(reg::WRPR), 0xFFF7);
}

/// RM section 4.6.1 and table 4-6: the SDK area's own code reads, writes and
/// erases it, and no other code or DMA does. Everybody reaches the rest.
#[test]
fn only_code_in_the_sdk_area_reaches_it() {
    let rig = || {
        let mut rig = unlocked();
        rig.relaunch(reg::SDKR, SDK);
        rig.stay_in_ram();
        rig
    };
    let word = u32::from(STUB[1]) << 16 | u32::from(STUB[0]);
    for address in [INSIDE, OUTSIDE, INSIDE - FLASH] {
        assert_eq!(rig().read_from(INSIDE, address), Ok(word));
    }
    for stub in [OUTSIDE, IN_RAM] {
        assert_eq!(rig().read_from(stub, OUTSIDE), Ok(word));
        for address in [INSIDE, INSIDE - FLASH, FLASH + 0x1FFC] {
            assert!(rig().read_from(stub, address).unwrap_err().contains(FORBIDDEN));
        }
    }
    rig().dma_read(OUTSIDE).unwrap();
    assert!(rig().dma_read(INSIDE).unwrap_err().contains(FORBIDDEN));

    let erase = |stub: u32, address: u32| {
        let mut rig = rig();
        rig.set(reg::CR, PER);
        rig.write_from(stub, address)?;
        assert_eq!(rig.get(reg::SR), BSY);
        rig.wait_us(3000)?;
        Ok::<_, String>(rig.word(address))
    };
    assert_eq!(erase(INSIDE, FLASH + 0x1800), Ok(u32::MAX));
    assert_eq!(erase(INSIDE, OUTSIDE), Ok(u32::MAX));
    assert_eq!(erase(OUTSIDE, FLASH + 0x2800), Ok(u32::MAX));
    assert!(erase(OUTSIDE, FLASH + 0x1800).unwrap_err().contains(FORBIDDEN));
}

/// RM section 4.6.1: "When SDK_STRT[4:0] is greater than SDK_END[4:0], SDK
/// protection is invalid", and with both the same it is a step of 2 KB. The
/// manual does not say what erasing half of it with a sector does.
#[test]
fn an_sdk_area_can_be_one_step_and_is_not_erased_with_half_a_sector() {
    let mut rig = unlocked();
    rig.relaunch(reg::SDKR, 2 << 8 | 2);
    rig.stay_in_ram();
    rig.read_from(IN_RAM, FLASH + 0x1800).unwrap();
    rig.set(reg::CR, SER);
    let fault = rig.write_from(OUTSIDE, FLASH + 0x1800).unwrap_err();
    assert!(fault.contains("in part in the SDK area"), "{fault}");
}

/// RM table 4-6, note 1: "Mass erase command issued from any area will erase
/// the SDK area."
#[test]
fn a_mass_erase_erases_the_sdk_area() {
    let mut rig = unlocked();
    rig.relaunch(reg::SDKR, SDK);
    rig.stay_in_ram();
    rig.set(reg::CR, MER);
    rig.write_from(IN_RAM, OUTSIDE).unwrap();
    rig.wait_us(3000).unwrap();
    assert_eq!((rig.word(FLASH), rig.word(INSIDE)), (u32::MAX, u32::MAX));
}

/// RM section 4.6.2, table 4-6: at level 1, "the program executed in user mode
/// (boot from main Flash memory) can perform all operations on main Flash and
/// option byte". Code in the RAM and the DMA cannot access the flash, but the
/// code can read the option bytes.
#[test]
fn read_protection_keeps_code_in_the_ram_and_the_dma_from_the_flash() {
    let rig = || {
        let mut rig = unlocked();
        rig.relaunch(reg::OPTR, 0xBEBB);
        rig.stay_in_ram();
        rig
    };
    let word = u32::from(STUB[1]) << 16 | u32::from(STUB[0]);
    assert_eq!(rig().read_from(INSIDE, OUTSIDE), Ok(word));
    assert!(rig().read_from(IN_RAM, OUTSIDE).unwrap_err().contains(FORBIDDEN));
    assert!(rig().write_from(IN_RAM, OUTSIDE).unwrap_err().contains(FORBIDDEN));
    assert!(rig().dma_read(OUTSIDE).unwrap_err().contains(FORBIDDEN));
    assert_eq!(rig().read_from(IN_RAM, 0x1FFF_0E80), Ok(0x4144_BEBB));
    // The flash's own code programs it.
    let mut rig = rig();
    for address in (0x2000_0100..rig.next).step_by(4) {
        rig.mcu.write(address, Size::Word, 0).unwrap();
    }
    rig.set(reg::CR, 0);
    rig.mcu.reset(Reset::Software).unwrap();
    rig.unlock();
    rig.timing_set(1);
    rig.program(TARGET);
    assert_eq!(rig.word(TARGET), 0x1234_0000);
}

/// RM section 4.6.2: "Any value except the combination of (0xAA and 0x55)" is
/// level 1. A programmer can have set it.
#[test]
fn a_chip_can_be_built_with_read_protection() {
    let mut rig = with(Config::new(device()).option("RDP", 0).params(Param::Typical));
    assert_eq!(rig.get(reg::OPTR), 0xBE00);
    rig.stay_in_ram();
    assert!(rig.read_from(IN_RAM, OUTSIDE).unwrap_err().contains(FORBIDDEN));
}

/// RM section 4.6.1: when the SDK area is taken back, "the hardware will first
/// trigger mass erase", then program the option bytes, and FLASH_SDKR stays as
/// it is until they are loaded. Section 4.6.2: going back to level 0, "the
/// hardware will perform a mass erase operation". DS table 5-18: tERASE is 3 ms
/// for all of the flash as for the page of the option bytes, and tprog 1 ms.
#[test]
fn taking_back_a_protection_erases_the_flash() {
    for (register, on, off) in [(reg::SDKR, SDK, 0x001F), (reg::OPTR, 0xBEBB, 0xBEAA)] {
        let mut rig = unlocked();
        rig.relaunch(register, on);
        rig.stay_in_ram();
        rig.options_unlock();
        rig.set(register, off);
        rig.set(reg::CR, OPTSTRT);
        rig.set(reg::OPTION_START, 0);
        rig.wait_us(6990).unwrap();
        assert_eq!(rig.get(reg::SR), BSY);
        rig.wait_us(20).unwrap();
        assert_eq!(rig.get(reg::SR), 0);
        for address in (FLASH..FLASH + 0x1_0000).step_by(4) {
            assert_eq!(rig.word(address), u32::MAX);
        }
        let word = if register == reg::SDKR { 0x1FFF_0E84 } else { 0x1FFF_0E80 };
        assert_eq!(rig.word(word) & 0xFFFF, off);
        assert_eq!(rig.get(register), on);
        assert!(rig.read_from(IN_RAM, INSIDE).unwrap_err().contains(FORBIDDEN));

        let mut rig = unlocked();
        rig.relaunch(register, on);
        rig.stay_in_ram();
        rig.program_options_after(register, off, 7010);
        rig.load();
        rig.stay_in_ram();
        rig.set(reg::CR, OBL_LAUNCH);
        rig.wait_us(10).unwrap();
        assert_eq!(rig.get(register), off);
        rig.stay_in_ram();
        rig.read_from(IN_RAM, INSIDE).unwrap();
    }
}

/// RM sections 4.6.1 to 4.6.3 do not say what the chip does with these.
#[test]
fn an_undescribed_change_of_a_protection_is_a_fault() {
    let start = |rig: &mut Rig, register: u32, value: u32| {
        rig.options_unlock();
        rig.set(register, value);
        rig.set(reg::CR, OPTSTRT);
        rig.refused(reg::OPTION_START, 0)
    };
    let mut rig = unlocked();
    rig.relaunch(reg::SDKR, SDK);
    assert!(start(&mut rig, reg::SDKR, 4 << 8 | 2).contains("changing the SDK area"));

    let mut rig = unlocked();
    rig.relaunch(reg::OPTR, 0xBEBB);
    rig.relaunch(reg::WRPR, 0xFFF7);
    assert!(start(&mut rig, reg::OPTR, 0xBEAA).contains("sectors under write protection"));

    let mut rig = unlocked();
    rig.options_program(reg::OPTR, 0xBEBB);
    rig.set(reg::CR, OPTLOCK);
    assert!(start(&mut rig, reg::OPTR, 0xBEAA).contains("never loaded"));
}

/// RM section 3.5: nBOOT1, bit 15 of FLASH_OPTR, matters only with BOOT0 at 1.
/// RM section 4.8.6: BOR_LEV, bits 11:9, is the level of a BOR that BOR_EN has
/// off.
#[test]
fn firmware_can_change_nboot1_and_bor_lev() {
    let mut rig = unlocked();
    rig.launch_options(reg::OPTR, 0x30AA);
    assert_eq!(rig.get(reg::OPTR), 0x30AA);
}

/// RM section 7.1.3, GPIO mode: "the PIN can be used as a standard GPIO, like
/// PF2. The reset function on the pin does not work." Section 4.4.2: the option
/// bytes are loaded by OBL_LAUNCH, and not by the operation that programs them.
#[test]
fn an_nrst_mode_that_firmware_changes_makes_pf2_a_gpio_pin_once_loaded() {
    let mut rig = unlocked();
    rig.options_program(reg::OPTR, 0xFEAA);
    let fault = rig.pf2_as_output().unwrap_err();
    assert!(fault.contains("NRST_MODE"), "{fault}");
    rig.set(reg::CR, OBL_LAUNCH);
    rig.wait_us(10).unwrap();
    // The pull-up of NRST is off.
    assert_eq!(rig.pf2(), Level::Floating);
    // Every other reset leaves it a GPIO pin.
    for cause in [Reset::OptionBytes, Reset::Software, Reset::PowerOn] {
        rig.mcu.reset(cause).unwrap();
        rig.wait_us(10).unwrap();
        assert_eq!(rig.pf2(), Level::Floating, "{cause:?}");
        rig.pf2_as_output().unwrap();
        assert_eq!(rig.pf2(), Level::Low, "{cause:?}");
        rig.wait_us(100).unwrap();
        assert!(!rig.mcu.chip.held_in_reset(), "{cause:?}");
    }
}

/// RM section 7.1.3, reset input mode: "any valid reset signal on the NRST pin
/// is passed to the internal logic". The pin is low since before the option
/// bytes made it the reset pin, which is no power-on reset: PWRRSTF, bit 27 of
/// RCC_CSR (section 8.6.19), stays clear.
#[test]
fn an_nrst_mode_that_firmware_changes_makes_pf2_the_reset_pin_once_loaded() {
    let mut rig = with(Config::new(device()).option("NRST_MODE", 1).params(Param::Typical));
    let net = rig.mcu.pad("PF2").unwrap();
    let bench = rig.mcu.sim.component_add("bench", None);
    rig.mcu.sim.rails_set(bench, rig.mcu.rails);
    let button = rig.mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    rig.mcu.nets_mut().drive(button, Drive::Low, Time::ZERO);
    rig.unlock();
    rig.timing_set(1);
    rig.options_program(reg::OPTR, 0xBEAA);
    assert!(!rig.mcu.chip.held_in_reset());
    rig.or(RCC_CSR, 1 << 23); // RMVF
    rig.set(reg::CR, OBL_LAUNCH);
    rig.wait_us(100).unwrap();
    assert!(rig.mcu.chip.held_in_reset());
    let now = rig.mcu.now();
    rig.mcu.driver_schedule(button, Drive::HighZ, now + Time::from_us(1));
    rig.wait_us(10).unwrap();
    assert!(!rig.mcu.chip.held_in_reset());
    assert_eq!(rig.pf2(), Level::High, "NRST has its pull-up");
    // OBLRSTF, bit 25, and not PWRRSTF.
    assert_eq!(rig.word(RCC_CSR) >> 25 & 0b101, 0b001);
    let fault = rig.pf2_as_output().unwrap_err();
    assert!(fault.contains("NRST_MODE"), "{fault}");
}

/// RM section 22.3.2: a hardware watchdog "is automatically enabled at
/// power-on". Section 4.8.6: IWDG_SW 0 is "Hardware watchdog". Section 22.3.1:
/// it resets the chip 4096 steps of 4 LSI periods later. The LSI runs on
/// through the watchdog's reset, so the second one has no start-up time, which
/// is 150 µs (DS table 5-16).
#[test]
fn an_iwdg_sw_that_firmware_changes_starts_the_watchdog_once_loaded() {
    const IWDGRSTF: u32 = 1 << 29;
    let mut rig = unlocked();
    rig.options_program(reg::OPTR, 0xAEAA);
    rig.wait_us(600_000).unwrap();
    assert_eq!(rig.word(RCC_CSR) & IWDGRSTF, 0);
    rig.set(reg::CR, OBL_LAUNCH);
    rig.wait_us(500_140).unwrap();
    assert_eq!(rig.word(RCC_CSR) & IWDGRSTF, 0);
    rig.wait_us(20).unwrap();
    assert_ne!(rig.word(RCC_CSR) & IWDGRSTF, 0);
    rig.or(RCC_CSR, 1 << 23); // RMVF
    rig.wait_us(499_970).unwrap();
    assert_eq!(rig.word(RCC_CSR) & IWDGRSTF, 0);
    rig.wait_us(50).unwrap();
    assert_ne!(rig.word(RCC_CSR) & IWDGRSTF, 0);
}

/// RM section 4.8.6: IWDG_SW 1 is "Software watchdog", which section 22.3.1 has
/// start with 0xCCCC in IWDG_KR.
#[test]
fn an_iwdg_sw_that_firmware_changes_leaves_the_watchdog_off_once_loaded() {
    let mut rig = with(Config::new(device()).option("IWDG_SW", 0).params(Param::Typical));
    rig.unlock();
    rig.timing_set(1);
    rig.launch_options(reg::OPTR, 0xBEAA);
    rig.wait_us(1_100_000).unwrap();
    // IWDGRSTF, and LSIRDY.
    assert_eq!(rig.word(RCC_CSR) & (1 << 29 | 1 << 1), 0);
}

/// RM section 4.4.1: the word at 0x1FFF_0E88 is reserved. The options that the
/// chip is built with are in the option bytes.
#[test]
fn firmware_can_read_the_option_bytes() {
    let mut rig = with(Config::new(device()).option("NRST_MODE", 1));
    assert_eq!(rig.get(reg::OPTR), 0xFEAA);
    assert_eq!(rig.word(0x1FFF_0E80), 0x0155_FEAA);
    assert_eq!(rig.word(0x1FFF_0E84), 0xFF00_00FF);
    assert_eq!(rig.word(0x1FFF_0E8C), 0x0000_FFFF);
    assert_eq!(rig.mcu.read(0x1FFF_0E81, Size::Byte), Ok(0xFE));
    assert!(rig.mcu.read(0x1FFF_0E88, Size::Word).is_err());
}

/// RM section 4.2.3: "If a reset occurs during Flash program and erase
/// operations, the contents of the Flash memory are not protected."
#[test]
fn a_reset_during_an_operation_is_a_fault() {
    let mut rig = unlocked();
    rig.set(reg::CR, PER);
    rig.poke(TARGET, 0).unwrap();
    let reset = rig.mcu.reset(Reset::External).map_err(|error| error.to_string());
    let fault = reset.and_then(|()| rig.wait_us(10)).unwrap_err();
    assert!(fault.contains("the flash's contents after a reset"), "{fault}");
}

/// RM sections 4.8.4 to 4.8.18.
#[test]
fn reserved_bits_and_the_flashs_sleep_are_faults() {
    let mut rig = unlocked();
    rig.options_unlock();
    let writes = [
        (reg::SR, 1 << 1),
        (reg::CR, 1 << 3),
        (reg::OPTR, 1 << 16),
        (reg::SDKR, 1 << 5),
        (reg::WRPR, 1 << 16),
        (reg::TS0, 1 << 8),
        (reg::TS1, 1 << 9),
        (reg::TPS3, 1 << 11),
        (reg::PERTPE, 1 << 17),
        (reg::PRETPE, 1 << 14),
    ];
    for (offset, value) in writes {
        assert!(rig.refused(offset, value).contains("reserved bit"), "{offset:#x}");
    }
    rig.set(reg::STCR, 0x2800);
    assert_eq!(rig.get(reg::STCR), 0x2800);
    assert!(rig.refused(reg::STCR, 0x2801).contains("the flash's sleep"));
    assert!(rig.refused(reg::OPTION_START, 0).contains("OPTSTRT clear"));
}

/// RM section 4.5.3: a word of the factory's has TS1 in bits 24:16, TS3 in 15:8
/// and TS0 in 7:0. The defaults are the reset values of FLASH_TS0 to
/// FLASH_PRETPE at 24 MHz, and a third of them at 8 MHz.
#[test]
fn the_factorys_timing_is_in_proportion_to_the_hsis_frequency() {
    let word = |address| FACTORY.iter().find(|&&(at, _)| at == address).unwrap().1;
    assert_eq!(word(0x1FFF_0F6C), 432 << 16 | 180 << 8 | 180);
    assert_eq!(word(0x1FFF_0F30), 144 << 16 | 60 << 8 | 60);
    assert_eq!(word(0x1FFF_0F78), 0x11940);
    assert_eq!(word(0x1FFF_0F40), 1600 << 16 | 8000);
    assert_eq!(FACTORY[24].0, 0x1FFF_0F7C);
}
