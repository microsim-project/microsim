//! The RP2350's OTP: its windows and what a blank device holds.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Sim;
use microsim_core::{Fault, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::{Byte, Half, Word};
use microsim_rp::rp2350::{Architecture, Config, Param, Standalone, Stop, device};

use crate::rp2350::{CLR, SET, asm, chip, config, in_peripheral, rom, unmodelled, x};

const OTP: u32 = 0x4012_0000;
const SW_LOCK0: u32 = OTP;
const SBPI_INSTR: u32 = OTP + 0x100;
const USR: u32 = OTP + 0x128;
const CRITICAL: u32 = OTP + 0x148;
const ARCHSEL: u32 = OTP + 0x158;
const ARCHSEL_STATUS: u32 = OTP + 0x15C;
const BOOTDIS: u32 = OTP + 0x160;

/// The windows of section 13.1.
const ECC: u32 = 0x4013_0000;
const RAW: u32 = 0x4013_4000;
const ECC_GUARDED: u32 = 0x4013_8000;
const RAW_GUARDED: u32 = 0x4013_C000;

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

/// The OTP's error of the bus at `addr`, which the core takes as an access
/// fault.
fn refused(addr: u32) -> (String, PeripheralFault) {
    ("OTP".into(), PeripheralFault::BadDataAddress { addr })
}

/// The first `rows` ECC rows, as bytes.
fn ecc_bytes(mcu: &mut Standalone, rows: u32) -> Vec<u8> {
    (0..rows / 2).flat_map(|word| read(mcu, ECC + 4 * word).to_le_bytes()).collect()
}

/// Table 1481: ROSC_CALIB in kHz, LPOSC_CALIB in Hz and NUM_GPIOS, which
/// "Should read 48 in the QFN80 package, and 30 in the QFN60 package".
#[test]
fn a_blank_device_knows_its_oscillators_and_its_package() {
    for (part, gpios) in [("RP2350A", 30), ("RP2350B", 48)] {
        let config = Config::new(device(), &rom())
            .part(part)
            .params(Param::Typical)
            .boot_arch(Architecture::RiscV);
        let mut mcu = Standalone::new(config).unwrap();
        assert_eq!(mcu.read(ECC + 2 * 0x10, Half), Ok(11_000));
        assert_eq!(mcu.read(ECC + 2 * 0x11, Half), Ok(32_768));
        assert_eq!(mcu.read(ECC + 2 * 0x18, Half), Ok(gpios));
    }
}

/// Table 1481: CHIPID0 to CHIPID3 are "a 64-bit random identifier for this
/// chip".
#[test]
fn each_chip_has_an_identifier_of_its_own() {
    let id = |seed| {
        let sim = Sim::with_seed(seed);
        let mut mcu = Standalone::within(sim, config(), |_, _, chip| chip).unwrap();
        ecc_bytes(&mut mcu, 4)
    };
    assert_eq!(id(1), id(1));
    assert_ne!(id(1), id(2));
}

/// Table 1481: INFO_CRC0 and INFO_CRC1 are the "CRC32 of OTP addresses 0x00
/// through 0x6b". The CRC of data with its own CRC behind it is a constant.
#[test]
fn the_chip_information_has_its_crc() {
    let mut mcu = chip();
    let info = ecc_bytes(&mut mcu, 0x38);
    let crc = info.iter().fold(!0_u32, |crc, &byte| {
        (0..8).fold(crc ^ u32::from(byte), |crc, _| crc >> 1 ^ (0xEDB8_8320 * (crc & 1)))
    });
    assert_eq!(crc, 0xDEBB_20E3);
}

/// Section 13.1: an ECC read "returns the ECC-corrected data for two
/// neighbouring rows", and a raw one "the 24-bit contents of a single row". The
/// guarded windows "return the same data". Section 13.3.2: "narrow reads return
/// the correct byte lanes".
#[test]
fn the_four_windows_show_the_same_rows() {
    let mut mcu = chip();
    let pair = read(&mut mcu, ECC + 0x20);
    assert_eq!(pair, 32_768 << 16 | 11_000);
    assert_eq!(read(&mut mcu, ECC_GUARDED + 0x20), pair);
    for window in [RAW, RAW_GUARDED] {
        // Section 13.6.2: the data and its error correction, 0b111100 by the
        // code there.
        assert_eq!(read(&mut mcu, window + 4 * 0x10) & 0xFFFF, 11_000);
        assert_ne!(read(&mut mcu, window + 4 * 0x10) >> 16, 0);
        assert_eq!(read(&mut mcu, window + 4 * 0x10) >> 24, 0);
    }
    for byte in 0..4 {
        assert_eq!(mcu.read(ECC + 0x20 + byte, Byte), Ok(pair >> (8 * byte) & 0xFF));
    }
    let beyond = "an ECC window of the OTP beyond its first 8 kB";
    assert_eq!(unmodelled(mcu.read(ECC + 0x2000, Word)), ("OTP".into(), beyond));
}

/// Section 13.4: "Each flag is redundantly programmed to the same bit position
/// in eight consecutive rows." Section 3.9: with BOOT_ARCH set "the default is
/// RISC-V", and "No CRIT1 flags are set by default".
#[test]
fn boot_arch_gives_the_default_architecture() {
    for (architecture, flag, archsel) in
        [(Architecture::RiscV, 1 << 3, 3), (Architecture::Arm, 0, 0)]
    {
        let mut mcu = Standalone::new(config().boot_arch(architecture)).unwrap();
        for row in 0x40..0x48 {
            assert_eq!(read(&mut mcu, RAW_GUARDED + 4 * row), flag);
        }
        assert_eq!(read(&mut mcu, CRITICAL), flag);
        let selected = [ARCHSEL, ARCHSEL_STATUS].map(|register| read(&mut mcu, register));
        assert_eq!(selected, [archsel; 2]);
    }
}

/// Section 13.5.5 has the permissions of a blank device, and table 1452 their
/// code: NSEC in bits 3:2 and SEC in bits 1:0, 1 for read-only.
#[test]
fn the_locks_are_a_blank_devices_after_reset() {
    let mut mcu = chip();
    for page in 0..64 {
        let expected = match page {
            0 => 0b0101,
            1 | 2 | 62 | 63 => 0b0100,
            _ => 0,
        };
        assert_eq!(read(&mut mcu, SW_LOCK0 + 4 * page), expected, "page {page}");
    }
}

/// Table 1452: "Writes are OR'd with the current value." Section 13.1: a read
/// of what is inaccessible gives "all-ones on permission failure", and a
/// guarded one a bus fault.
#[test]
fn a_page_can_be_locked_until_the_next_reset() {
    let mut mcu = chip();
    let lock = SW_LOCK0 + 4 * 3;
    let rows = [ECC + 2 * 0xC0, RAW + 4 * 0xC0, ECC_GUARDED + 2 * 0xC0, RAW_GUARDED + 4 * 0xC0];
    mcu.write(lock, Word, 1).unwrap();
    assert_eq!(rows.map(|row| read(&mut mcu, row)), [0; 4]);
    mcu.write(lock, Word, 3).unwrap();
    mcu.write(lock + CLR, Word, 3).unwrap();
    assert_eq!(read(&mut mcu, lock), 3);
    assert_eq!([rows[0], rows[1]].map(|row| read(&mut mcu, row)), [!0; 2]);
    for addr in [rows[2], rows[3]] {
        assert_eq!(in_peripheral(mcu.read(addr, Word)), refused(addr));
    }
    mcu.reset(Reset::External).unwrap();
    assert_eq!(read(&mut mcu, lock), 0);
    assert_eq!(read(&mut mcu, rows[3]), 0);
}

/// Section 13.5.4: "Lock words are always world-readable". Section 13.5.3 has
/// them three times in a row.
#[test]
fn the_lock_words_can_always_be_read() {
    let mut mcu = chip();
    mcu.write(SW_LOCK0 + 4 * 62, Word, 0xF).unwrap();
    assert_eq!(read(&mut mcu, RAW + 4 * 0xF81), 0x15_1515);
    assert_eq!(read(&mut mcu, RAW + 4 * 0xFFF), 0x14_1414);
}

/// Section 13.1.1: "Uncorrectable ECC errors return a bus fault if detected."
/// Erratum RP2350-E17: a guarded read "actually checks both rows validity".
#[test]
fn a_raw_row_is_no_ecc_row() {
    let mut mcu = chip();
    // LOCK0 of page 63 is 0, a valid row, and LOCK1 is 0x141414, which is more
    // than a bit away from each.
    let pair = 2 * 0xFFE;
    let addr = ECC_GUARDED + pair;
    assert_eq!(in_peripheral(mcu.read(addr, Half)), refused(addr));
    assert_eq!(mcu.read(ECC + pair, Half), Ok(0));
    let what = "an ECC read of a row with an error of more than a bit";
    let stopped = in_peripheral(mcu.read(ECC + pair + 2, Half));
    assert_eq!(stopped, ("OTP".into(), PeripheralFault::Undefined { what }));
}

/// Section 13.1: a write to the windows "will always return a bus fault", which
/// the core takes as cause 7 of table 378.
#[test]
fn a_write_to_the_windows_is_a_bus_error() {
    let mut mcu = chip();
    let program = asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x40130
        sw zero, 0(a0)
        j .
        .p2align 2
    trap:
        csrr a1, mcause
        j .
        "
    );
    mcu.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(x(&mcu, 11), 7);
}

/// Table 1476: NEXT "always ORs writes into its current contents. It can be set
/// but not cleared by software", and a write of 1 clears NOW.
#[test]
fn the_flag_for_the_next_boot_can_only_be_set() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, BOOTDIS), 0);
    mcu.write(BOOTDIS, Word, 1).unwrap();
    assert_eq!(read(&mut mcu, BOOTDIS), 0);
    mcu.write(BOOTDIS + SET, Word, 2).unwrap();
    mcu.write(BOOTDIS + CLR, Word, 2).unwrap();
    mcu.write(BOOTDIS, Word, 0).unwrap();
    assert_eq!(read(&mut mcu, BOOTDIS), 2);
}

/// Table 1463: DCTRL at 0 "disables USER interface (enables SBPI)".
#[test]
fn programming_the_otp_is_a_fault() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, USR), 1);
    let refused = unmodelled(mcu.write(USR, Word, 0));
    assert_eq!(refused, ("OTP".into(), "the SBPI interface, or an OTP without power"));
    let result: Result<(), Fault> = mcu.write(SBPI_INSTR, Word, 0);
    let expected = PeripheralFault::NoModel { register: Some("SBPI_INSTR".into()), offset: 0x100 };
    assert_eq!(in_peripheral(result), ("OTP".into(), expected));
}
