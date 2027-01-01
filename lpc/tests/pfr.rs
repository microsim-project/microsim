//! The protected flash region, against the user manual, UM11126 rev 2.8
//! chapter 10 and figure 13.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::Segment;

use crate::bench::{Bench, PMC, SYSCON, config};

/// The scratch, ping and pong pages of the CFPA, and the CMPA (table 272 and
/// figure 13).
const SCRATCH: u32 = 0x9_DE00;
const PING: u32 = 0x9_E000;
const PONG: u32 = 0x9_E200;
const CMPA: u32 = 0x9_E400;
const NMPA: u32 = 0x9_EC00;
const UUID: u32 = 0x9_FC70;

fn load(b: &mut Bench, addr: u32, word: u32) {
    b.0.load(&[Segment { addr, data: word.to_le_bytes().to_vec() }]).unwrap();
}

/// What a chip with `words` in the region does at its start, if it is a fault.
fn start_fault(words: &[(u32, u32)]) -> Option<String> {
    let mut b = Bench::new();
    for &(addr, word) in words {
        load(&mut b, addr, word);
    }
    b.wait(Time::from_us(10)).err().map(|fault| fault.to_string())
}

/// Section 7.5.4.1.1: "Before the first use of the device CFPA and CMPA pages
/// are cleared". Whether that means zeros is not confirmed on hardware.
#[test]
fn the_pages_of_a_new_chip_hold_zeros() {
    let mut b = Bench::new();
    for addr in (SCRATCH..NMPA).step_by(4) {
        assert_eq!(b.read(addr), 0, "{addr:#x}");
        assert_eq!(b.read(addr | 1 << 28), 0, "{addr:#x}");
    }
    assert_eq!(start_fault(&[]), None);
}

/// Figure 13 and tables 182 to 184, and `fsl_iap_ffr.h` for the boot speed.
#[test]
fn a_setting_that_changes_the_start_is_a_fault() {
    for (addr, word, what) in [
        (CMPA, 1 << 7, "boot speed"),
        (CMPA, 1 << 8, "boot speed"),
        (CMPA + 0x1C, 1 << 30, "secure boot"),
        (CMPA + 0x1C, 1 << 31, "secure boot"),
        (CMPA + 0x1C, 1 << 8, "TZM_IMAGE_TYPE"),
        (CMPA + 0x1C, 1 << 9, "TZM_IMAGE_TYPE"),
        (CMPA + 0x20, 1 << 18, "PRINCE"),
        (CMPA + 0x24, 1, "PRINCE"),
        (CMPA + 0x28, 1, "PRINCE"),
        (CMPA + 0x2C, 1 << 31, "PRINCE"),
        (CMPA + 0x38, 1, "remapped"),
        (CMPA + 0x3C, 1, "remapped"),
        (PING + 0x28, 1, "ENABLE_FA_MODE"),
        (PONG + 0x28, 1, "ENABLE_FA_MODE"),
        (PING + 0x2C, 1, "CMPA_PROG_IN_PROGRESS"),
        (PONG + 0x2C, 1, "CMPA_PROG_IN_PROGRESS"),
    ] {
        let fault = start_fault(&[(addr, word)]).unwrap();
        assert!(fault.contains("BOOT") && fault.contains(what), "{addr:#x}: {fault}");
    }
    for word in 0..8 {
        let fault = start_fault(&[(CMPA + 0x1E0 + 4 * word, 1)]).unwrap();
        assert!(fault.contains("a digest seals"), "{fault}");
    }
}

/// Table 175: DEFAULT_ISP_MODE, bits 6 to 4 of the first word, is for in-system
/// programming only. So is the USB ID. The other words of the CFPA are for
/// signed images and for debugging.
#[test]
fn a_setting_that_does_not_change_the_start_has_no_effect() {
    let words = [
        (CMPA, 7 << 4),
        (CMPA + 0x08, 0x1234_1FC9),
        (CMPA + 0x1C, 0xFCFF),
        (PING + 0x08, 1),
        (PONG + 0x18, 5),
        (CMPA + 0x200, 0x9594_0000),
    ];
    assert_eq!(start_fault(&words), None);
}

/// A chip whose program counts in its RAM from the start on.
fn counting() -> Bench {
    Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x20000000
            movs r1, #0
        again:
            adds r1, #1
            str r1, [r0]
            b again
        "
    ))
}

/// Have a page of the CFPA start with these words, and end with a mark, which
/// is its version too.
fn page_load(b: &mut Bench, page: u32, words: &[u32]) {
    for (addr, &word) in (page..).step_by(4).zip(words) {
        load(b, addr, word);
    }
    load(b, page + 0x1DC, words[1]);
}

/// Section 10.2.2: "On subsequent boot, ROM checks if the scratch page is valid
/// and has higher version. ROM erases the oldest of the two protected pages
/// (ping pong pages). Copies the scratch page contents to the erased area." Of
/// two with the same version it is the ping page here, which the manual leaves
/// open.
#[test]
fn a_start_copies_a_newer_scratch_page_to_the_older_page() {
    for (scratch, ping, pong, after) in [
        (3, 2, 1, (2, 3)),
        (3, 1, 2, (3, 2)),
        (1, 0, 0, (1, 0)),
        (2, 2, 1, (2, 1)),
        (2, 1, 3, (1, 3)),
    ] {
        let mut b = Bench::new();
        for (page, version) in [(SCRATCH, scratch), (PING, ping), (PONG, pong)] {
            page_load(&mut b, page, &[0, version, 0, 0]);
        }
        b.wait(Time::from_ms(4)).unwrap();
        for offset in [4, 0x1DC] {
            let versions = [SCRATCH, PING, PONG].map(|page| b.read(page + offset));
            assert_eq!(versions, [scratch, after.0, after.1], "{offset:#x}");
        }
    }
}

/// The program waits for the 2 ms of the erase and the 1.09 ms of the program
/// (LPC55S6x rev 2.5 table 26), and finds the flash controller as after a
/// reset.
#[test]
fn a_program_starts_after_the_update_of_the_cfpa() {
    let mut b = counting();
    b.wait(Time::from_ms(3)).unwrap();
    let count = b.read(0x2000_0000);
    page_load(&mut b, SCRATCH, &[0, 1]);
    b.write(PMC + 0x8, 1 << 3);
    b.write(SYSCON + 0x160, 0x5A00_0001);
    let start = b.0.now();
    b.0.advance_to(start + Time::from_us(3090)).unwrap();
    assert!(b.read(0x2000_0000) >= count);
    b.0.advance_to(start + Time::from_us(3200)).unwrap();
    assert!((1..count / 2).contains(&b.read(0x2000_0000)));
    // STARTA, STOPA and INT_STATUS.
    assert_eq!([0x10, 0x14, 0xFE0].map(|register| b.read(0x4003_4000 + register)), [0, 0, 4]);
    assert_eq!(b.read(PING + 4), 1);
    // It is not copied again.
    b.write(PMC + 0x8, 1 << 3);
    b.write(SYSCON + 0x160, 0x5A00_0001);
    b.wait(Time::from_us(1000)).unwrap();
    assert!(b.read(0x2000_0000) > count / 4);
}

/// Section 10.2.2: the version of a counter "must be higher (increment only) or
/// equal". The manual does not say what the ROM does with a page that is not
/// valid. ES_LPC55S6x rev 2.9 section 3.27, ROM.8: the counter of VENDOR_USAGE
/// is not checked as it should be.
#[test]
fn an_update_of_the_cfpa_that_may_not_be_valid_is_a_fault() {
    let fault = |offset: u32, active, value| {
        start_fault(&[(SCRATCH + 4, 1), (PONG + offset, active), (SCRATCH + offset, value)])
    };
    for counter in [0x08, 0x0C, 0x10] {
        let fault = fault(counter, 3, 1).unwrap();
        assert!(fault.contains("counters go down"), "{fault}");
    }
    assert!(fault(0x1C, 0, 1).unwrap().contains("VENDOR_USAGE"));
    assert!(fault(0x1FC, 0, 1).unwrap().contains("a digest"));
    for (counter, value) in [(0x08, 3), (0x0C, 4), (0x10, 7)] {
        assert_eq!(fault(counter, 3, value), None);
    }
}

/// The settings of the page that was copied count.
#[test]
fn a_setting_of_a_new_page_changes_the_start() {
    let mut b = Bench::new();
    load(&mut b, SCRATCH + 4, 1);
    load(&mut b, SCRATCH + 0x28, 0xC33C_A55A);
    let fault = b.wait(Time::from_ms(4)).unwrap_err().to_string();
    assert!(fault.contains("ENABLE_FA_MODE"), "{fault}");
}

/// The settings count at each start, not only at the first. The manual does not
/// say what the ROM does with an erased page.
#[test]
fn a_reset_with_a_setting_or_an_erased_page_is_a_fault() {
    for (page, what) in [(None, "boot speed"), (Some(CMPA), "erased"), (Some(PONG), "erased")] {
        let mut b = Bench::new();
        b.wait(Time::from_us(10)).unwrap();
        match page {
            None => load(&mut b, CMPA, 1 << 7),
            Some(page) => {
                b.write(0x4003_4010, page / 16);
                b.write(0x4003_4014, page / 16);
                b.write(0x4003_4000, 4);
                b.wait(Time::from_ms(3)).unwrap();
            }
        }
        b.write(PMC + 0x8, 1 << 3);
        b.write(SYSCON + 0x160, 0x5A00_0001);
        let fault = b.wait(Time::from_us(10)).unwrap_err().to_string();
        assert!(fault.contains("BOOT") && fault.contains(what), "{fault}");
    }
}

/// Section 47.8: "128-bit IETF RFC4122 compliant non-sequential Universally
/// Unique Identifier", "from flash PFR region at register location 0x0009_FC70
/// onwards".
#[test]
fn the_uuid_is_the_one_that_the_test_chose_or_a_random_one_by_its_version() {
    let id: [u8; 16] = std::array::from_fn(|n| n as u8 + 1);
    let mut b = Bench::with(config().uuid(id));
    let words = [0, 4, 8, 12].map(|offset| b.read(UUID + offset));
    assert_eq!(words, [0x0403_0201, 0x0807_0605, 0x0C0B_0A09, 0x100F_0E0D]);
    assert_eq!(b.read(UUID | 1 << 28), 0x0403_0201);
    assert_eq!(b.0.read(UUID + 5, Size::Byte), Ok(6));
    assert_eq!(b.0.read(UUID + 14, Size::Half), Ok(0x100F));
    for (addr, size) in [(UUID - 4, Size::Word), (UUID + 16, Size::Byte), (NMPA, Size::Word)] {
        let fault = b.0.read(addr, size).unwrap_err().to_string();
        assert!(fault.contains("NXP's part"), "{fault}");
    }
    assert!(b.0.write(UUID, Size::Word, 0).is_err());

    let mut b = Bench::new();
    // Version 4 is the random one, and variant 1 the one of the RFC.
    let version = b.0.read(UUID + 6, Size::Byte).unwrap();
    let variant = b.0.read(UUID + 8, Size::Byte).unwrap();
    assert_eq!((version >> 4, variant >> 6), (4, 2), "{version:#x} {variant:#x}");
}
