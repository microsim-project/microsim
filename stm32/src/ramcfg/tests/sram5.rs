//! The SRAMs of the STM32U595 and STM32U5A5: RM0456 rev 7 chapter 6.

use super::*;
use crate::adc::u5::tests::what;
use crate::stm32u595;

const M3: u32 = 2 * STRIDE;
const M6: u32 = 5 * STRIDE;
/// SRAM3 and SRAM5, and the end of the latter: table 45.
const SRAM3: u32 = 0x200D_0000;
const SRAM5: u32 = 0x201A_0000;
const END: u32 = 0x2027_0000;
/// Where the C-bus has SRAM1: table 6.
const CODE: u32 = 0x0A00_0000;

/// The chip of [`erasable`] as an STM32U595 with `ecc` in SRAM3_ECC.
fn with(ecc: u32) -> Standalone {
    let config = Config::new(stm32u595::device()).option("SRAM3_ECC", ecc);
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
    // Into the loop.
    cycles(&mut mcu, 20).unwrap();
    mcu
}

/// Table 45: SRAM1 has 768 Kbytes, SRAM2 64, and SRAM3 and SRAM5 832 each, next
/// to each other on both buses.
#[test]
fn the_srams_have_2496_kbytes_on_both_buses() {
    let mut mcu = with(1);
    let words = (0x2001_0000..END).step_by(0x1_0000).flat_map(|at| [at, at + 0xFFFC]);
    for addr in words.clone() {
        access(&mut mcu, addr, Some(addr)).unwrap();
    }
    for addr in words {
        for at in [addr, addr - 0x2000_0000 + CODE] {
            access(&mut mcu, at, None).unwrap();
            assert_eq!(mcu.cpu.r[1], addr, "{at:#x}");
        }
    }
    assert!(mcu.read(END, Size::Word).is_err());
}

/// Section 11.8.31: SRAM5EN is bit 31 of RCC_AHB2ENR2, and set after a reset.
/// The model does not switch it off.
#[test]
fn the_clock_of_sram5_is_on_after_a_reset() {
    let mut mcu = with(1);
    assert_eq!(mcu.read(RCC + 0x90, Size::Word), Ok(1 << 31));
    let error = mcu.write(RCC + 0x90, Size::Word, 0).unwrap_err();
    assert_eq!(what(error), "switching off the clock of an SRAM");
}

/// Section 6.3.5: an erase takes a cycle for each word, of which SRAM5 and
/// SRAM3 have 212 992, and SRAM1 196 608. The other SRAMs stay as they are.
#[test]
fn sramer_erases_the_larger_srams() {
    for (memory, first, end, words) in [
        (M1, 0x2000_0000, 0x200C_0000, 196_608),
        (M3, SRAM3, SRAM5, 212_992),
        (M6, SRAM5, END, 212_992),
    ] {
        let mut mcu = with(1);
        let inside = [first + 0x1_2000, end - 4];
        let outside = [0x2000_2000, 0x200C_0000, SRAM3, SRAM5, END - 8]
            .into_iter()
            .filter(|addr| !(first..end).contains(addr));
        for addr in inside.into_iter().chain(outside.clone()) {
            mcu.write(addr, Size::Word, 7).unwrap();
        }
        // The firmware's loop reads SRAM1 only when told to.
        keys(&mut mcu, memory + ERKEYR, ERASE_KEYS);
        write(&mut mcu, memory + CR, SRAMER).unwrap();
        mcu.advance_to(mcu.now() + Time::from_ns(250) * (words - 20)).unwrap();
        assert_eq!(read(&mut mcu, memory + ISR), SRAMBUSY);
        mcu.advance_to(mcu.now() + Time::from_ns(250) * 40).unwrap();
        assert_eq!(read(&mut mcu, memory + ISR), 0);
        assert_eq!(inside.map(|addr| mcu.read(addr, Size::Word)), [Ok(0), Ok(0)], "{first:#x}");
        for addr in outside {
            assert_eq!(mcu.read(addr, Size::Word), Ok(7), "{addr:#x}");
        }
    }
}

/// Table 47 has the wait states for all the SRAMs. Section 6.6.1: WSC is at the
/// same place for each.
#[test]
fn sram5_needs_a_wait_state_above_16_mhz_in_range_4() {
    for (memories, expected) in
        [(&[M1, M2, M3][..], vec![FindingKind::SpeedGrade]), (&[M1, M2, M3, M6], vec![])]
    {
        let mut mcu = with(1);
        mcu.sim.allow(FindingKind::SpeedGrade);
        mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
        for memory in memories {
            write(&mut mcu, memory + CR, ONE).unwrap();
        }
        msis_set(&mut mcu, 1);
        assert_eq!(findings(&mcu), expected);
    }
}

/// Section 6.3.2: "only the first 256 Kbytes of SRAM3 are with ECC. The next
/// [...] 512 Kbytes for STM32U59x/5Ax/5Fx/5Gx are without ECC, and the last
/// block is used to store the ECC".
#[test]
fn sram3_has_ecc_in_its_first_256_kbytes() {
    for (addr, flags) in [(SRAM3, 1), (SRAM3 + 0x3_FFFC, 1), (SRAM3 + 0x4_0000, 0)] {
        let mut mcu = with(0);
        mcu.write(addr, Size::Word, 0xAA55_AA55).unwrap();
        keys(&mut mcu, M3 + ECCKEYR, [0xAE, 0x75]);
        write(&mut mcu, M3 + CR, 0).unwrap();
        mcu.write(addr, Size::Word, 0xAA55_AA54).unwrap();
        write(&mut mcu, M3 + CR, ECCE).unwrap();
        access(&mut mcu, addr, None).unwrap();
        assert_eq!(read(&mut mcu, M3 + ISR), flags, "{addr:#x}");
    }
    access(&mut with(0), SRAM5 - 0x1_0004, Some(1)).unwrap();
    for addr in [SRAM5 - 0x1_0000, SRAM5 - 4] {
        let text = access(&mut with(0), addr, Some(1)).unwrap_err().to_string();
        assert!(text.contains("the last 64 Kbytes of SRAM3"), "{text}");
    }
}

/// Table 54 has no ECC for SRAM5.
#[test]
fn sram5_has_no_ecc() {
    assert!(write(&mut with(1), M6 + CR, ECCE).is_err());
    for register in [IER, SEAR, DEAR, ICR, ECCKEYR] {
        assert!(with(1).read(RAMCFG + M6 + register, Size::Word).is_err(), "{register:#x}");
    }
}
