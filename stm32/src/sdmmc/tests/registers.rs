//! Tests of the registers: section 31.10.

use microsim_core::FindingKind;

use super::*;

/// Section 31.10.1: after a reset the lines are at high impedance. In the power
/// cycle state they are low, and at 00 high, "driven High". "When the power-on
/// state has been set, any further write is ignored."
#[test]
fn powerctrl_drives_the_lines() {
    let mut b = bare();
    let levels = |b: &Bench| [b.ck, b.cmd, b.data[0], b.data[7]].map(|net| b.mcu.nets().level(net));
    b.pass(Time::from_us(1));
    assert_eq!(levels(&b)[1..], [Level::High; 3], "by the pull-ups");
    b.set(reg::CLKCR, 1).set(reg::POWER, POWER_CYCLE).pass(Time::from_us(1));
    assert_eq!(levels(&b), [Level::Low; 4]);
    b.set(reg::POWER, 0b01).pass(Time::from_us(1));
    assert_eq!(b.get(reg::POWER), POWER_CYCLE);
    b.set(reg::POWER, 0).pass(Time::from_us(1));
    assert_eq!(levels(&b), [Level::High; 4]);
    b.set(reg::POWER, POWER_ON).set(reg::POWER, 0);
    assert_eq!(b.get(reg::POWER), POWER_ON);
    b.pulls.clone().into_iter().for_each(|pull| b.mcu.drive(pull, Drive::PullDown));
    b.pass(Time::from_us(1));
    assert_eq!(levels(&b)[1..], [Level::Low; 3], "released");
}

/// Section 31.10: "The registers [...] have to be accessed by words", and other
/// accesses are bus errors.
#[test]
fn registers_take_words_alone() {
    let mut b = bare();
    for size in [Size::Byte, Size::Half] {
        for offset in [reg::CLKCR, reg::FIFOR] {
            let fault = format!("{:?}", b.mcu.read(SDMMC1 + offset, size).unwrap_err());
            assert!(fault.contains("BadDataAddress"), "{fault}");
        }
    }
}

/// The registers read back what is written, and refuse their reserved bits.
#[test]
fn registers_read_back() {
    let mut b = bare();
    for (offset, bits) in [
        (reg::CLKCR, HWFC_EN | NEGEDGE | WIDE_8 | PWRSAV | CLKDIV),
        (reg::ARGR, u32::MAX),
        (reg::CMDR, 0x3FF),
        (reg::DTIMER, u32::MAX),
        (reg::DLENR, 0x1FF_FFFF),
        (reg::DCTRL, 0xFE),
        (reg::MASKR, MASK),
        (reg::IDMACTRLR, IDMAEN | IDMABMODE),
        (reg::IDMABSIZER, IDMABNDT),
        (reg::IDMABASER, !0b11),
        (reg::IDMALAR, ULA | ULS | ABR | IDMALA),
        (reg::IDMABAR, !0b11),
    ] {
        b.set(offset, bits);
        assert_eq!(b.get(offset), bits, "{offset:#x}");
        b.set(offset, 0);
        assert_eq!(b.get(offset), 0, "{offset:#x}");
    }
    // Read-only and write-only ones.
    for offset in [reg::RESPCMDR, reg::RESP1R, reg::RESP4R, reg::DCNTR, reg::STAR, reg::ICR] {
        b.set(offset, 1);
        assert_eq!(b.get(offset), 0, "{offset:#x}");
    }
    for (offset, bit) in [
        (reg::POWER, 1 << 5),
        (reg::CLKCR, 1 << 10),
        (reg::CLKCR, 0b11 << 14),
        (reg::CMDR, 1 << 17),
        (reg::DLENR, 1 << 25),
        (reg::DCTRL, 1 << 14),
        (reg::ICR, 1 << 12),
        (reg::MASKR, TXFIFOF),
        (reg::IDMACTRLR, 1 << 2),
        (reg::IDMABSIZER, 1),
        (reg::IDMABASER, 1),
        (reg::IDMALAR, 1 << 16),
        (reg::IDMABAR, 1),
    ] {
        assert!(b.refused(offset, bit).contains("reserved"), "{offset:#x}");
    }
}

/// What the model does not have stops the run by name.
#[test]
fn what_has_no_model_is_refused() {
    let mut b = bare();
    for (offset, value, name) in [
        (reg::POWER, 1 << 2, "voltage switch"),
        (reg::POWER, 1 << 3, "voltage switch"),
        (reg::POWER, DIRPOL, "direction signals"),
        (reg::POWER, POWER_ON, "CLKDIV 0"),
        (reg::CLKCR, DDR | 1, "double data rate"),
        (reg::CLKCR, BUSSPEED | 1, "bus speed"),
        (reg::CLKCR, 1 << 20, "receive clock"),
        (reg::CLKCR, 1 << 21, "receive clock"),
        (reg::CMDR, BOOTMODE, "boot"),
        (reg::CMDR, BOOTEN, "boot"),
        (reg::CMDR, CMDSUSPEND, "suspend"),
        (reg::CMDR, DTHOLD, "DTHOLD"),
        (reg::CMDR, WAITPEND, "WAITPEND"),
        (reg::CMDR, WAITINT, "WAITINT"),
        (reg::DCTRL, 1 << 8, "Read Wait"),
        (reg::DCTRL, 1 << 9, "Read Wait"),
        (reg::DCTRL, 1 << 10, "Read Wait"),
        (reg::DCTRL, SDIOEN, "SDIO"),
        (reg::DCTRL, BOOTACKEN, "boot acknowledgment"),
    ] {
        let refused = b.refused(offset, value);
        assert!(refused.contains(name), "{offset:#x} {value:#x}: {refused}");
    }
    b.set(reg::CLKCR, 1).set(reg::POWER, POWER_ON);
    assert!(b.refused(reg::CLKCR, 0).contains("CLKDIV 0"));
    // SDMMC_ACKTIMER has no model.
    assert!(b.mcu.read(SDMMC1 + 0x40, Size::Word).is_err());
}

/// What the manual rules out: sections 31.10.2 to 31.10.9.
#[test]
fn what_the_manual_rules_out_is_undefined() {
    let mut b = bare();
    b.set(reg::CLKCR, 1);
    assert!(b.refused(reg::CMDR, CPSMEN).contains("not on"));
    b.set(reg::DLENR, 8);
    assert!(b.refused(reg::DCTRL, 3 << 4 | DTEN).contains("not on"));

    let mut b = bench();
    b.set(reg::DLENR, 8);
    assert!(b.refused(reg::CMDR, 24 | CMDTRANS | CPSMEN).contains("no response"));
    for (dlenr, dctrl, name) in [
        (8, 0xF << 4, "DBLOCKSIZE"),
        (8, 4 << 4, "less than a block"),
        (513, MULTIBYTE, "512"),
        (8, 3 << 4 | DTMODE, "started by DTEN"),
        (8, 3 << 4 | STREAM, "stream"),
    ] {
        let mut b = bench();
        b.set(reg::DLENR, dlenr);
        let refused = b.refused(reg::DCTRL, dctrl | DTEN);
        assert!(refused.contains(name), "{refused}");
    }

    let mut b = bench();
    b.command(13 | SHORT, short(13, 0));
    b.set(reg::CMDR, 13 | SHORT | CPSMEN).set(reg::ARGR, 0).set(reg::CLKCR, 1);
    assert!(b.refused(reg::CMDR, 14).contains("CPSMEN"));
    assert!(b.refused(reg::ARGR, 1).contains("CPSMEN"));
    assert!(b.refused(reg::CLKCR, 2).contains("CPSMACT"));

    let mut b = bench();
    b.transfer(8, 3 << 4 | DTDIR | DTEN);
    b.set(reg::DCTRL, 3 << 4 | DTDIR | DTEN).set(reg::DLENR, 8);
    for (offset, value) in [
        (reg::DTIMER, 5),
        (reg::DLENR, 16),
        (reg::DCTRL, 3 << 4 | DTEN),
        (reg::IDMACTRLR, IDMAEN),
        (reg::IDMABASER, SRAM),
        (reg::IDMALAR, ULA),
        (reg::IDMABAR, SRAM),
        (reg::CLKCR, 2),
    ] {
        let mut b = bench();
        b.transfer(8, 3 << 4 | DTDIR | DTEN);
        assert!(b.refused(offset, value).contains("DPSMACT"), "{offset:#x}");
    }
    assert!(b.refused(reg::FIFOR, 0).contains("direction"));

    let mut b = bench();
    b.transfer(512, 9 << 4 | DTEN);
    // More than the 16 that fit, all at once.
    let full = (0..20).find_map(|_| b.mcu.write(SDMMC1 + reg::FIFOR, Size::Word, 0).err());
    assert!(what(full.unwrap()).contains("full FIFO"));
}

/// Nobody says what the empty FIFO reads as. In the model that is 0, for a test
/// that allows it, and the word that comes next counts as read: SD_FindSCR of
/// ST's HAL reads two words when it has one, and waits for DATAEND.
#[test]
fn a_read_of_the_empty_fifo_is_a_finding() {
    for is_allowed in [false, true] {
        let mut b = bench();
        if is_allowed {
            b.mcu.sim.allow(FindingKind::UndefinedRegister);
        }
        let bytes = counted(12);
        b.transfer(12, MULTIBYTE | DTDIR | DTEN);
        b.command(51 | SHORT, short(51, 0).with(block_of(&bytes, 1, 6)));
        while b.star() & RXFIFOE != 0 {
            b.pass(Time::from_ns(250));
        }
        assert_eq!(b.get(reg::FIFOR), words(&bytes)[0]);
        let word = b.mcu.read(SDMMC1 + reg::FIFOR, Size::Word);
        if is_allowed {
            assert_eq!(word.unwrap(), 0);
            assert_eq!(b.take(1), words(&bytes)[2..]);
            b.until(DATAEND);
        } else {
            assert!(format!("{}", word.unwrap_err()).contains("empty FIFO"));
        }
    }
}

/// The next transfer starts with an empty FIFO again.
#[test]
fn a_read_of_the_empty_fifo_is_over_with_the_transfer() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    let bytes = counted(4);
    for _ in 0..2 {
        b.set(reg::ICR, CMDREND | DATAEND);
        b.transfer(4, MULTIBYTE | DTDIR | DTEN);
        b.command(51 | SHORT, short(51, 0).with(block_of(&bytes, 1, 6)));
        assert_eq!(b.take(1), words(&bytes));
        assert_eq!(b.get(reg::FIFOR), 0);
        b.until(DATAEND);
    }
}

/// A command that starts a second transfer is undefined.
#[test]
fn a_second_transfer_is_undefined() {
    let mut b = bench();
    b.transfer(8, 3 << 4 | DTDIR | DTEN).command(17 | SHORT | CMDTRANS, short(17, 0));
    let fault = b.stops(Time::from_us(100));
    assert!(what(fault).contains("while its data path is active"));
}

/// Section 31.10.8: with a DATALENGTH of 0 "no data is transfered and when
/// requested by a CPSMEN and CMDTRANS = 1 also no command is transfered. DTEN
/// and CPSMEN are cleared to 0."
#[test]
fn a_transfer_without_data_does_nothing() {
    let mut b = bench();
    let from = b.now();
    b.set(reg::DCTRL, 3 << 4 | DTDIR | DTEN).set(reg::CMDR, 17 | SHORT | CMDTRANS | CPSMEN);
    assert_eq!(b.get(reg::DCTRL) & DTEN, 0);
    assert_eq!(b.get(reg::CMDR) & CPSMEN, 0);
    b.cycles(60);
    assert!(b.sampled(b.cmd, from).iter().all(|&level| level == Level::High));
    assert_eq!(b.star(), 0);
}

/// Section 31.10.9: FIFORST "can only be written by firmware when IDMAEN = 0
/// and DPSM is active". It flushes the FIFO.
#[test]
fn fiforst_flushes_the_fifo() {
    let mut b = bench();
    b.set(reg::DCTRL, FIFORST);
    assert_eq!(b.get(reg::DCTRL), 0);
    b.transfer(512, 9 << 4 | DTEN).give(&[1; 16]);
    b.set(reg::DCTRL, 9 << 4 | DTEN | FIFORST);
    assert_eq!(b.star() & (TXFIFOE | TXFIFOF), TXFIFOE);
    assert_eq!(b.get(reg::DCTRL), 9 << 4 | DTEN | FIFORST);
}

/// SDMMC1 stands still without its clock, and is reset by RCC_AHB2RSTR1's
/// SDMMC1RST (section 11.8.21).
#[test]
fn rcc_stops_and_resets_the_sdmmc() {
    let mut b = bench();
    b.clocked(false);
    let from = b.now();
    b.cycles(20);
    assert_eq!(b.rises(from), []);
    let fault = b.mcu.read(SDMMC1 + reg::CLKCR, Size::Word).unwrap_err();
    assert!(what(fault).contains("clock disabled"));
    b.clocked(true).cycles(20);
    assert!(!b.rises(from).is_empty());
    // RCC_AHB2RSTR1.
    b.poke(RCC + 0x64, SDMMC1EN).poke(RCC + 0x64, 0).pass(Time::from_us(1));
    assert_eq!([reg::CLKCR, reg::POWER].map(|offset| b.get(offset)), [0, 0]);
    b.set(reg::CLKCR, 1).set(reg::POWER, POWER_ON).command(0, Reply::default()).until(CMDSENT);
}
