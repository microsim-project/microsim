//! The eFuses and the silicon revision. TRM 1.4 chapter 4, and the ESP32-C3
//! Series SoC Errata v1.4.

use microsim_core::sim::Time;
use microsim_esp::esp32c3::{Config, Standalone, device};

use crate::chip::{Bus, assert_refuses, config, idle, idle_of, wait};

const EFUSE: u32 = 0x6000_8800;
const RD_MAC_SPI_SYS_0: u32 = EFUSE + 0x44;
const RD_MAC_SPI_SYS_1: u32 = EFUSE + 0x48;
const RD_MAC_SPI_SYS_3: u32 = EFUSE + 0x50;
const RD_MAC_SPI_SYS_5: u32 = EFUSE + 0x58;
const CONF: u32 = EFUSE + 0x1CC;
const CMD: u32 = EFUSE + 0x1D4;
const INT_RAW: u32 = EFUSE + 0x1D8;
const INT_ST: u32 = EFUSE + 0x1DC;
const INT_ENA: u32 = EFUSE + 0x1E0;
const INT_CLR: u32 = EFUSE + 0x1E4;

/// The major and minor number of the revision in the eFuses (Errata v1.4 table
/// 1.1).
fn revision(mcu: &mut Standalone) -> (u32, u32) {
    let [low, high] = [RD_MAC_SPI_SYS_3, RD_MAC_SPI_SYS_5].map(|address| mcu.get(address));
    (high >> 24 & 3, (high >> 23 & 1) << 3 | low >> 18 & 7)
}

#[test]
fn the_efuses_have_the_silicon_revision() {
    let revisions = [
        ("v0.0", (0, 0)),
        ("v0.1", (0, 1)),
        ("v0.2", (0, 2)),
        ("v0.3", (0, 3)),
        ("v0.4", (0, 4)),
        ("v1.1", (1, 1)),
    ];
    for (name, numbers) in revisions {
        let mut mcu = idle_of(config().revision(name).unwrap());
        assert_eq!(revision(&mut mcu), numbers, "{name}");
    }
    assert_eq!(revision(&mut idle()), (1, 1));
    let error = config().revision("v0.5").unwrap_err().to_string();
    assert!(error.contains("v0.4"), "{error}");
}

/// A boot ROM of Espressif's `version`, which does nothing.
fn rom(version: u32) -> Vec<u8> {
    let mut rom = vec![0; 0x6_0000];
    // j .
    rom[..4].copy_from_slice(&0x6F_u32.to_le_bytes());
    rom[0x10..0x14].copy_from_slice(&5_u32.to_le_bytes());
    rom[0x14..0x18].copy_from_slice(&version.to_le_bytes());
    rom
}

/// Espressif's ROMs have 0, 3 and 7 at 0x4000_0014, in the ELF files of the
/// revisions 0, 3 and 101.
#[test]
fn the_revision_is_one_that_the_boot_rom_is_for() {
    let config = |version| Config::new(device()).part("ESP32-C3FH4").rom(rom(version));
    for (version, numbers) in [(0, (0, 2)), (3, (0, 4)), (7, (1, 1))] {
        let mut mcu = Standalone::new(config(version)).unwrap();
        assert_eq!(revision(&mut mcu), numbers);
    }
    let mut mcu = Standalone::new(config(3).revision("v0.3").unwrap()).unwrap();
    assert_eq!(revision(&mut mcu), (0, 3));
    let error = Standalone::new(config(3).revision("v1.1").unwrap()).err().unwrap().to_string();
    assert!(error.contains("its boot ROM is another revision's, and the chip a v1.1"), "{error}");
}

#[test]
fn the_registers_show_the_efuses_that_were_set() {
    let config = config().efuse("RD_USR_DATA3", 0x1234_5678).unwrap();
    let config = config.efuse("RD_MAC_SPI_SYS_5", u32::MAX).unwrap();
    let mut mcu = idle_of(config.revision("v0.3").unwrap());
    assert_eq!(mcu.get(EFUSE + 0x88), 0x1234_5678);
    // The revision does not follow them.
    assert_eq!(mcu.get(RD_MAC_SPI_SYS_5), !(7 << 23));
    assert_eq!((mcu.get(RD_MAC_SPI_SYS_1), mcu.get(RD_MAC_SPI_SYS_0)), (0x0200, 1));
    assert_refuses(mcu.try_set(EFUSE + 0x88, 0), "read-only");
}

#[test]
fn an_efuse_without_a_model_is_refused() {
    // EFUSE_DIS_ICACHE and EFUSE_SPI_BOOT_CRYPT_CNT (table 4.3-1).
    for (register, bits) in [("RD_REPEAT_DATA0", 1 << 8), ("RD_REPEAT_DATA1", 1 << 18)] {
        let error = Standalone::new(config().efuse(register, bits).unwrap()).err().unwrap();
        let error = error.to_string();
        assert!(error.contains(&format!("of {register} have no model")), "{error}");
    }
    assert!(config().efuse("CLK", 0).is_err());
}

/// Section 4.3.1.2: with a bit of EFUSE_RD_DIS, which has one for each of
/// BLOCK4 to BLOCK10, "the data in these blocks are not readable by users".
#[test]
fn a_protected_block_does_not_read() {
    let keys = ["RD_KEY0_DATA7", "RD_KEY1_DATA0", "RD_KEY1_DATA7", "RD_SYS_PART2_DATA0"];
    let set = |rd_dis| {
        let config = config().efuse("RD_REPEAT_DATA0", rd_dis).unwrap();
        idle_of(keys.into_iter().fold(config, |config, key| config.efuse(key, 7).unwrap()))
    };
    for (rd_dis, expected) in [(0, [7, 7, 7, 7]), (1 << 1, [7, 0, 0, 7]), (1 << 6, [7, 7, 7, 0])] {
        let mut mcu = set(rd_dis);
        let words = [0xB8, 0xBC, 0xD8, 0x15C].map(|offset| mcu.get(EFUSE + offset));
        assert_eq!(words, expected, "{rd_dis:#x}");
    }
}

/// Section 4.3.3: EFUSE_OP_CODE has to be 0x5AA5, and then READ_DONE_INT comes.
#[test]
fn a_read_command_ends_with_an_interrupt() {
    let mut mcu = idle();
    assert_refuses(mcu.try_set(CMD, 1), "EFUSE_OP_CODE");
    mcu.set(CONF, 0x5AA5);
    mcu.set(CMD, 1);
    assert_eq!((mcu.get(CMD), mcu.get(INT_RAW), mcu.get(INT_ST)), (0, 1, 0));
    mcu.set(INT_ENA, 1);
    assert_eq!(mcu.get(INT_ST), 1);
    mcu.set(INT_CLR, 1);
    assert_eq!(mcu.get(INT_RAW), 0);
}

#[test]
fn an_efuse_cannot_be_programmed() {
    let mut mcu = idle();
    mcu.set(EFUSE, 1);
    mcu.set(CONF, 0x5A5A);
    assert_refuses(mcu.try_set(CMD, 1 << 1 | 3 << 2), "programming an eFuse");
}

/// Section 12.2.2.2: the timeout of the RTC watchdog's stage 0 is
/// "RTC_CNTL_WDT_STG0_HOLD << (EFUSE_WDT_DELAY_SEL + 1)". 17 << 4 cycles of 136
/// kHz are 2 ms.
#[test]
fn an_efuse_lengthens_the_rtc_watchdogs_first_stage() {
    const RTC_CNTL: u32 = 0x6000_8000;
    let mut mcu = idle_of(config().efuse("RD_REPEAT_DATA1", 3 << 16).unwrap());
    mcu.run(8).unwrap();
    mcu.set(RTC_CNTL + 0xA8, 0x50D8_3AA1);
    mcu.set(RTC_CNTL + 0x94, 17);
    mcu.set(RTC_CNTL + 0xA4, 1 << 31);
    mcu.set(RTC_CNTL + 0x90, 1 << 31 | 1 << 28);
    wait(&mut mcu, Time::from_us(1980));
    assert_eq!(mcu.get(RTC_CNTL + 0x44), 0);
    wait(&mut mcu, Time::from_us(40));
    assert_eq!(mcu.get(RTC_CNTL + 0x44), 1 << 3);
}
