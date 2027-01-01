//! SRAM3 of the STM32U575 and STM32U585 with its ECC: RM0456 rev 7 chapter 6.

use super::*;
use crate::adc::u5::tests::what;
use crate::stm32u585;

const M3: u32 = 2 * STRIDE;
const SRAM3: u32 = 0x2004_0000;
const END: u32 = 0x200C_0000;
/// Where the C-bus has SRAM3, behind SRAM1 and SRAM2: table 6.
const CODE: u32 = 0x0A04_0000;
const OPTION: &str = "SRAM3_ECC";

/// The chip of [`erasable`] as an STM32U585 of `config`.
fn of(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
    // Into the loop.
    cycles(&mut mcu, 20).unwrap();
    mcu
}

fn plain() -> Standalone {
    of(Config::new(stm32u585::device()))
}

fn with_ecc() -> Standalone {
    of(Config::new(stm32u585::device()).option(OPTION, 0))
}

/// Table 6: SRAM3 has 512 Kbytes from 0x2004_0000 on, which the C-bus has too.
#[test]
fn sram3_has_512_kbytes_on_both_buses() {
    for mut mcu in [plain(), with_ecc()] {
        let words = (SRAM3..END - 0x1_0000).step_by(0x1_0000).flat_map(|at| [at, at + 0xFFFC]);
        for addr in words.clone() {
            access(&mut mcu, addr, Some(addr)).unwrap();
        }
        for addr in words {
            for at in [addr, addr - SRAM3 + CODE] {
                access(&mut mcu, at, None).unwrap();
                assert_eq!(mcu.cpu.r[1], addr, "{at:#x}");
            }
        }
    }
    let mut mcu = plain();
    access(&mut mcu, END - 4, Some(3)).unwrap();
    assert_eq!(mcu.read(END - 4, Size::Word), Ok(3));
    assert!(mcu.read(END, Size::Word).is_err());
}

/// Section 11.8.30: SRAM3EN is bit 31 of RCC_AHB2ENR1, and set after a reset.
/// The model does not switch it off.
#[test]
fn the_clock_of_sram3_is_on_after_a_reset() {
    let mut mcu = plain();
    let enabled = mcu.read(RCC + 0x8C, Size::Word).unwrap();
    assert_eq!(enabled, 0xC000_0000);
    let error = mcu.write(RCC + 0x8C, Size::Word, enabled & !(1 << 31)).unwrap_err();
    assert_eq!(what(error), "switching off the clock of an SRAM");
}

/// Section 6.3.5: an erase takes a cycle for each of the 131 072 words, with
/// ECC too. SRAM2 stays as it is.
#[test]
fn sramer_erases_sram3() {
    for (mut mcu, last) in [(plain(), END - 4), (with_ecc(), END - 0x1_0004)] {
        for addr in [SRAM3, SRAM3 + 0x4_0000, last, SRAMS[1].1] {
            mcu.write(addr, Size::Word, 7).unwrap();
        }
        keys(&mut mcu, M3 + ERKEYR, ERASE_KEYS);
        write(&mut mcu, M3 + CR, SRAMER).unwrap();
        cycles(&mut mcu, 131_060).unwrap();
        assert_eq!(read(&mut mcu, M3 + ISR), SRAMBUSY);
        cycles(&mut mcu, 20).unwrap();
        assert_eq!(read(&mut mcu, M3 + ISR), 0);
        for addr in [SRAM3, SRAM3 + 0x4_0000, last] {
            assert_eq!(mcu.read(addr, Size::Word), Ok(0), "{addr:#x}");
        }
        assert_eq!(mcu.read(SRAMS[1].1, Size::Word), Ok(7));
    }
    for (mut mcu, addr) in [(plain(), END - 4), (with_ecc(), SRAM3), (with_ecc(), SRAM3 + 0x5_0000)]
    {
        keys(&mut mcu, M3 + ERKEYR, ERASE_KEYS);
        write(&mut mcu, M3 + CR, SRAMER).unwrap();
        access(&mut mcu, IDLE, None).unwrap();
        assert!(access(&mut mcu, addr, None).unwrap_err().to_string().contains(BUSY));
    }
}

/// Write `data` with ECC to `addr`, and `wrong` over it without, by "the
/// procedure to check ECC" of section 6.3.2.
fn spoil(mcu: &mut Standalone, addr: u32, [data, wrong]: [u32; 2]) {
    mcu.write(addr, Size::Word, data).unwrap();
    keys(mcu, M3 + ECCKEYR, [0xAE, 0x75]);
    write(mcu, M3 + CR, 0).unwrap();
    mcu.write(addr, Size::Word, wrong).unwrap();
    write(mcu, M3 + CR, ECCE).unwrap();
}

/// Section 6.3.2: "only the first 256 Kbytes of SRAM3 are with ECC. The next
/// 192 Kbytes for STM32U575/585 [...] are without ECC".
#[test]
fn the_first_half_of_sram3_has_ecc() {
    let mut mcu = with_ecc();
    assert_eq!(read(&mut mcu, M3 + CR), ECCE, "set by the option");
    for (addr, is_coded) in [
        (SRAM3, true),
        (SRAM3 + 0x3_FFFC, true),
        (SRAM3 + 0x4_0000, false),
        (END - 0x1_0004, false),
    ] {
        spoil(&mut mcu, addr, [0xAA55_AA55, 0xAA55_AA54]);
        access(&mut mcu, addr, None).unwrap();
        // SEDC.
        let expected = if is_coded { (0xAA55_AA55, 1) } else { (0xAA55_AA54, 0) };
        assert_eq!((mcu.cpu.r[1], read(&mut mcu, M3 + ISR)), expected, "{addr:#x}");
        write(&mut mcu, M3 + ICR, 1).unwrap();
        spoil(&mut mcu, addr, [0xAA55_AA55, 0xAA55_AA50]);
        access(&mut mcu, addr, None).unwrap();
        // DED.
        let flags = if is_coded { 2 } else { 0 };
        assert_eq!((mcu.cpu.r[1], read(&mut mcu, M3 + ISR)), (0xAA55_AA50, flags));
        write(&mut mcu, M3 + ICR, 2).unwrap();
        assert_eq!(read(&mut mcu, M2 + ISR), 0, "SRAM2's");
    }
}

/// Section 6.3.2: "the last block is used to store the ECC, so cannot be used
/// for application."
#[test]
fn the_last_block_of_sram3_is_for_its_ecc() {
    for (addr, value) in [(END - 0x1_0000, None), (END - 4, Some(1))] {
        let text = access(&mut with_ecc(), addr, value).unwrap_err().to_string();
        assert!(text.contains("the last 64 Kbytes of SRAM3"), "{text}");
    }
}

/// Section 7.9.13: SRAM3_ECC at 1 has the ECC off, as shipped.
#[test]
fn the_ecc_of_sram3_needs_its_option() {
    let mut mcu = plain();
    assert_eq!(read(&mut mcu, M3 + CR), 0);
    let error = write(&mut mcu, M3 + CR, ECCE).unwrap_err();
    assert!(what(error).contains("SRAM3_ECC"));
}

/// Table 47 has the wait states for all the SRAMs.
#[test]
fn sram3_needs_a_wait_state_above_16_mhz_in_range_4() {
    let mut mcu = plain();
    mcu.sim.allow(FindingKind::SpeedGrade);
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    for memory in [M1, M2] {
        write(&mut mcu, memory + CR, ONE).unwrap();
    }
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);
    let mut mcu = plain();
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    for memory in [M1, M2, M3] {
        write(&mut mcu, memory + CR, ONE).unwrap();
    }
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), []);
}
