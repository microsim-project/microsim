//! The flash of 1 and 2 Mbytes of the STM32U575 and STM32U585, and of 2 and 4
//! Mbytes of the STM32U595 and STM32U5A5.

use super::*;
use crate::{stm32u5a5, stm32u575, stm32u585, stm32u595};

/// The parts, and where their bank 2 starts: RM section 7.3.1, table 52 and its
/// note 1.
const LARGE: [(&str, u32); 4] = [
    ("STM32U575RGTQ", 0x0808_0000),
    ("STM32U585RITQ", 0x0810_0000),
    ("STM32U595VITQ", 0x0810_0000),
    ("STM32U5A5ZJTQ", 0x0820_0000),
];
/// FLASH_WRP1AR, FLASH_WRP2AR and FLASH_WRP1BR, FLASH_WRP2BR.
const WRP: [[u32; 2]; 2] = [[0x58, 0x5C], [0x68, 0x6C]];
const SECURE_BASE: u32 = 0x5002_2000;
/// How far the secure alias of the flash is above it.
const ALIAS: u32 = 0x0400_0000;

fn config(name: &str) -> Config {
    let part = match name {
        name if name.starts_with("STM32U575") => stm32u575::part(name),
        name if name.starts_with("STM32U585") => stm32u585::part(name),
        name if name.starts_with("STM32U595") => stm32u595::part(name),
        name => stm32u5a5::part(name),
    };
    Config::new(Box::leak(Box::new(part.unwrap())))
}

/// The same with TrustZone on and the pages from `first` to the end of both
/// banks not secure.
fn split(name: &str, first: u32) -> Config {
    let config = config(name).option("TZEN", 1);
    [("SECWM1_PSTRT", 0), ("SECWM1_PEND", first - 1), ("SECWM2_PSTRT", 0)]
        .into_iter()
        .fold(config.option("SECWM2_PEND", first - 1), |config, (name, value)| {
            config.option(name, value)
        })
}

impl Bench {
    fn large(config: Config) -> Bench {
        let mut b = Bench::of(config);
        b.unlock();
        b
    }

    /// The same with the flash outside the secure alias Non-secure.
    fn large_secure(config: Config) -> Bench {
        let mut b = Bench::of(config);
        // GTZC1EN of RCC_AHB1ENR, for the TZIC.
        let enabled = b.mcu.read(0x4602_0C88, Size::Word).unwrap();
        b.mcu.write(0x4602_0C88, Size::Word, enabled | 1 << 24).unwrap();
        b.store(0xE000_EDD8, 0).store(0xE000_EDDC, FLASH).store(0xE000_EDE0, 0x0BFF_FFE1);
        b.store(0xE000_EDD0, 1);
        b
    }

    /// What the core reads at `address` and its secure alias.
    fn loads(&mut self, address: u32) -> [u32; 2] {
        [address, address + ALIAS]
            .map(|address| self.go(IN_RAM, LOAD, address, 0).pass_us(3).mcu.cpu.r[2])
    }
}

/// RM section 7.3.1: 1 Mbyte has two banks of 64 pages, 2 Mbytes two of 128,
/// and 4 Mbytes two of 256. Each page is erased by itself, and each bank.
#[test]
fn a_larger_flash_has_two_larger_banks() {
    for (part, second) in LARGE {
        let bank = second - FLASH;
        let last = bank / PAGE - 1;
        let mut b = Bench::large(config(part));
        let addresses = [FLASH + 33 * PAGE, FLASH + last * PAGE, second, second + last * PAGE];
        for address in addresses {
            b.set(reg::NSCR, PG).program(address, QUAD_WORD).pass_us(120);
            assert_eq!(b.quad(address), QUAD_WORD, "{address:#x} of the {part}");
        }
        b.erase(PER | last << 3);
        let all = |b: &mut Bench| addresses.map(|at| b.quad(at) == QUAD_WORD);
        assert_eq!(all(&mut b), [true, false, true, true]);
        b.erase(PER | BKER | last << 3);
        assert_eq!(all(&mut b), [true, false, true, false]);
        b.erase(MER2);
        assert_eq!(all(&mut b), [true, false, false, false]);
        assert!(b.mcu.read(second + bank, Size::Word).is_err(), "the end of the {part}");
    }
}

/// The STM32U575 with 1 Mbyte has no page 64 in a bank. Nothing says what its
/// erase does.
#[test]
fn a_page_of_the_larger_flash_is_not_in_the_smaller() {
    let text = Bench::large(config(LARGE[0].0)).refusal(reg::NSCR, PER | 64 << 3 | STRT);
    assert!(text.contains("page"), "{text}");
    Bench::large(config(LARGE[1].0)).set(reg::NSCR, PER | 64 << 3 | STRT);
    let text = Bench::large(config(LARGE[2].0)).refusal(reg::NSCR, PER | 128 << 3 | STRT);
    assert!(text.contains("page"), "{text}");
    Bench::large(config(LARGE[3].0)).set(reg::NSCR, PER | 128 << 3 | STRT);
}

/// DS13086 rev 10 and DS13737 rev 10 table 88: tME is 195 ms for a bank and 390
/// ms for both, and tERASE 1.5 ms. DS13633 rev 3 and DS13543 rev 3 have 220 and
/// 440 ms.
#[test]
fn a_mass_erase_takes_the_time_of_the_larger_bank() {
    for (part, _) in LARGE {
        let mut b = Bench::large(config(part));
        let bank = if part < "STM32U59" { 195_000 } else { 220_000 };
        for (cr, us) in [(PER | 40 << 3, 1_500), (MER1, bank), (MER1 | MER2, 2 * bank)] {
            b.mcu.write(BASE + reg::NSCR, Size::Word, cr | STRT).unwrap();
            b.pass_us(us - 5);
            assert_eq!(b.sr(), BSY, "{cr:#x}");
            b.pass_us(10);
            assert_eq!(b.sr(), 0, "{cr:#x}");
        }
    }
}

/// RM section 7.6.1 and table 63: an area of write protection reaches the pages
/// above 31, in both banks.
#[test]
fn write_protection_reaches_the_higher_pages() {
    for (part, second) in LARGE {
        let last = (second - FLASH) / PAGE - 1;
        // Sections 7.9.18 and 7.9.19: the STM32U59x and STM32U5Ax have a bit
        // more.
        let mask = if part < "STM32U59" { 0x7F } else { 0xFF };
        for (start, [register, _]) in [FLASH, second].into_iter().zip(WRP) {
            let suffix = if start == FLASH { "WRP1A" } else { "WRP2A" };
            let chip = config(part)
                .option(&format!("{suffix}_PSTRT"), last - 1)
                .option(&format!("{suffix}_PEND"), last);
            let mut b = Bench::large(chip);
            assert_eq!(b.get(register) & (mask << 16 | mask), last << 16 | (last - 1), "{part}");
            for (page, flag) in [(last - 2, 0), (last - 1, WRPERR), (last, WRPERR), (31, 0)] {
                b.set(reg::NSCR, PG).program(start + page * PAGE, QUAD_WORD).pass_us(120);
                assert_eq!(b.sr(), flag, "page {page} of the {part}");
                b.set(reg::NSSR, flag);
            }
        }
    }
}

/// RM sections 7.5.1 and 7.5.4: a watermark's area ends at any page of the
/// larger bank, and FLASH_SECBBxR1 to FLASH_SECBBxR8 have a bit for each page.
#[test]
fn the_pages_of_both_banks_are_secure_by_watermark_and_by_block() {
    for (part, second) in LARGE {
        let pages = (second - FLASH) / PAGE;
        let mut b = Bench::large_secure(split(part, 33));
        for (start, secbb) in [(FLASH, reg::SECBB1R1), (second, reg::SECBB2R1)] {
            let at = |page| start + page * PAGE + 0x100;
            assert_eq!(b.loads(at(32)), [0, u32::MAX], "{part}");
            assert_eq!(b.loads(at(33)), [u32::MAX, 0], "{part}");
            for page in [33, 63, 64, 95, 96, 127, 128, 255].into_iter().filter(|&page| page < pages)
            {
                let register = SECURE_BASE + secbb + 4 * (page / 32);
                b.store(register, 1 << (page % 32));
                assert_eq!(b.loads(at(page)), [0, u32::MAX], "page {page} of the {part}");
                let other = if page % 32 == 31 { page - 1 } else { page + 1 };
                assert_eq!(b.loads(at(other)), [u32::MAX, 0], "page {other} of the {part}");
                b.store(register, 0);
                assert_eq!(b.loads(at(page)), [u32::MAX, 0], "page {page} of the {part}");
            }
        }
    }
}

/// RM section 7.7.1: FLASH_PRIVBBxR1 to FLASH_PRIVBBxR8 have a bit for each
/// page too, which closes it to unprivileged code.
#[test]
fn a_higher_page_can_be_privileged() {
    for (part, second) in LARGE {
        let pages = (second - FLASH) / PAGE;
        for (start, privbb) in [(FLASH, reg::PRIVBB1R1), (second, reg::PRIVBB2R1)] {
            for page in [32, 63, 64, 127, 128, 255].into_iter().filter(|&page| page < pages) {
                let mut b = Bench::large(config(part));
                let register = privbb + 4 * (page / 32);
                b.set(register, 1 << (page % 32));
                assert_eq!(b.get(register), 1 << (page % 32));
                b.go(IN_RAM, CONTROL, 0, 1).pass_us(2);
                let read = [page, page - 1]
                    .map(|page| b.go(IN_RAM, LOAD, start + page * PAGE, 0).pass_us(3).mcu.cpu.r[2]);
                assert_eq!(read, [0, u32::MAX], "page {page} of the {part}");
            }
        }
    }
}

/// The registers for the pages 64 to 127 are of a bank with them.
#[test]
fn a_bit_for_a_page_beyond_the_larger_bank_is_a_fault() {
    for register in [reg::PRIVBB1R1, reg::PRIVBB2R1] {
        let mut b = Bench::large(config(LARGE[0].0));
        assert_eq!(b.set(register + 4, u32::MAX).get(register + 4), u32::MAX);
        for beyond in [8, 12] {
            let text = b.refusal(register + beyond, 1);
            assert!(text.contains("a page that the bank does not have"), "{text}");
        }
        let mut b = Bench::large(config(LARGE[1].0));
        assert_eq!(b.set(register + 12, u32::MAX).get(register + 12), u32::MAX);
        // The STM32U595 with 2 Mbytes has the registers of the larger one.
        let text = Bench::large(config(LARGE[2].0)).refusal(register + 16, 1);
        assert!(text.contains("a page that the bank does not have"), "{text}");
        let mut b = Bench::large(config(LARGE[3].0));
        assert_eq!(b.set(register + 28, u32::MAX).get(register + 28), u32::MAX);
    }
}
