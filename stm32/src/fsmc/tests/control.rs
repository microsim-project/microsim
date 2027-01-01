//! Tests of the registers, the errors, and what the model refuses.

use super::*;
use crate::dma::u5::tests::{GPDMA, channel};
use crate::dma::u5::{DINC, SINC};

const HALF_WRITE: Op = Write(Size::Half, WINDOW, 0x1234);
const HALF_READ: Op = Read(Size::Half, WINDOW);
const FAST: u32 = times([1, 1, 1, 0], 0);

/// RM0456 rev 7 section 27.6.6 and table 248.
#[test]
fn the_registers_have_their_reset_values_and_hold_what_is_written() {
    let mut b = bench();
    for register in REGISTERS {
        assert_eq!(b.peek(FMC + register.offset), register.reset.unwrap(), "{}", register.name);
    }
    for bank in 1..=4 {
        let (bcr, btr, bwtr) = (BCR, 0x1234_5678 * bank, BWTR_RESERVED | 0xF000_0000);
        let at = FMC + 8 * (bank - 1);
        b.bank(bank, bcr, btr, bwtr);
        let read = [reg::BCR1, reg::BTR1, reg::BWTR1].map(|offset| b.peek(at + offset));
        assert_eq!(read, [bcr, btr, bwtr]);
    }
    b.poke(FMC + reg::PCSCNTR, 0xF_1234);
    assert_eq!(b.peek(FMC + reg::PCSCNTR), 0xF_1234);
}

#[test]
fn what_the_registers_do_not_take_is_a_fault() {
    let mut b = bench();
    for (offset, value, what) in [
        (reg::BCR1, bcr(SRAM) | 1 << 10, "a reserved bit"),
        (reg::BCR1, bcr(SRAM) & !BIT_7, "a reserved bit"),
        (reg::BCR1, bcr(SRAM) | 1 << 24, "a reserved bit"),
        (reg::BWTR1, 0, "a reserved bit"),
        (reg::PCSCNTR, 1 << 20, "a reserved bit"),
        (0x80, 0, "PCR"),
        (0x88, 0, "PMEM"),
    ] {
        let fault = b.mcu.write(FMC + offset, Size::Word, value).unwrap_err().to_string();
        assert!(fault.contains(what), "{fault}");
    }
    assert!(b.mcu.read(FMC + 0x88, Size::Word).is_err());
    for size in [Size::Byte, Size::Half] {
        assert!(b.mcu.read(FMC + reg::BCR1, size).is_err());
        assert!(b.mcu.write(FMC + reg::BCR1, size, 0).is_err());
    }
    // A debugger cannot wait for the memory.
    b.bank(1, bcr(SRAM), FAST, TIMES_RESET);
    assert!(b.mcu.read(WINDOW, Size::Word).is_err());
}

/// RM0456 rev 7 section 27.4: "The FMC generates an AHB error" for a bank
/// "which is not enabled" and for "the NOR flash bank while the FACCEN bit is
/// reset". Section 27.6.6: with WREN at 0, "an AHB error is reported".
#[test]
fn an_access_to_what_is_not_enabled_is_an_error() {
    for (bcr, reads, writes) in [
        (bcr(SRAM), false, false),
        (bcr(SRAM) & !MBKEN, true, true),
        (bcr(SRAM) & !WREN, false, true),
        (bcr(SRAM) & !FACCEN, false, false),
        (bcr(NOR) & !FACCEN, true, true),
        (bcr(NOR), false, false),
    ] {
        for (op, expected) in [(HALF_READ, reads), (HALF_WRITE, writes)] {
            let mut b = bench();
            for kind in [FindingKind::FloatingInput, FindingKind::SetupTime] {
                b.mcu.sim.allow(kind);
            }
            b.bank(1, bcr, FAST, TIMES_RESET);
            b.ops_write(&[op]);
            let result = b.mcu.advance_to(b.now() + Time::from_us(50));
            let is_error = result.is_err_and(|fault| fault.to_string().contains("0x60000000"));
            assert_eq!(is_error, expected, "{bcr:#x}");
        }
    }
}

/// What RM0456 rev 7 rules out: FMCEN in section 27.6.6, the modes in tables
/// 223 to 238, the phases in the descriptions of FMC_BTRx, and the byte in
/// table 222.
#[test]
fn what_the_manual_rules_out_is_a_fault() {
    let mode = |mode: u32| FAST | mode << 28;
    for (bcr, btr, op, what) in [
        (bcr(SRAM) & !FMCEN, FAST, HALF_READ, "FMCEN"),
        (bcr(3), FAST, HALF_READ, "MTYP"),
        (bcr(SRAM) | MWID, FAST, HALF_READ, "MWID"),
        (bcr(SRAM) | EXTMOD, mode(1), HALF_READ, "ACCMOD"),
        (bcr(SRAM) | EXTMOD, mode(2), HALF_WRITE, "ACCMOD"),
        (bcr(NOR) | EXTMOD, mode(0), HALF_READ, "ACCMOD"),
        (bcr(PSRAM) | EXTMOD | MUXEN, FAST, HALF_READ, "EXTMOD"),
        (bcr(SRAM) | MUXEN, FAST, HALF_READ, "MUXEN"),
        (bcr(PSRAM) & !MWID | MUXEN, FAST, HALF_READ, "MUXEN"),
        (bcr(SRAM), times([1, 1, 0, 0], 0), HALF_READ, "DATAST of 0"),
        (bcr(PSRAM) | MUXEN, times([1, 0, 1, 0], 0), HALF_READ, "ADDHLD of 0"),
        (bcr(PSRAM) | MUXEN, times([0, 1, 1, 0], 0), HALF_READ, "ADDSET of 0"),
        (bcr(SRAM) | EXTMOD, times([0, 1, 1, 0], 0) | 3 << 28, HALF_READ, "ADDSET of 0"),
        (bcr(PSRAM), times([0, 1, 1, 0], 0), HALF_READ, "ADDSET of 0"),
        (bcr(SRAM) | ASYNCWAIT, times([1, 1, 3, 0], 0), HALF_READ, "ASYNCWAIT"),
        (bcr(NOR), FAST, Write(Size::Byte, WINDOW, 1), "a byte write"),
        (bcr(SRAM), FAST, Read(Size::Word, NAND_WINDOW), "the NAND flash controller"),
    ] {
        let mut b = bench();
        b.bank(1, bcr, btr, btr);
        let fault = b.stops(op);
        assert!(fault.contains(what), "{what}: {fault}");
    }
}

/// RM0456 rev 7 tables 239 to 242 for a synchronous access: the type of the
/// memory, EXTMOD, ASYNCWAIT, ACCMOD, and WAITCFG in a write. Section 27.6.6
/// for CPSIZE, and for CCLKEN: "Bank 1 must be configured in Synchronous mode".
/// The model has no FMC_CLK at the frequency of HCLK.
#[test]
fn what_a_synchronous_access_does_not_have_is_a_fault() {
    let both = BURSTEN | CBURSTRW;
    let psram = bcr(PSRAM) | both;
    let times = FAST & !CLKDIV | 1 << 20;
    for (bcr, btr, op, what) in [
        (bcr(SRAM) | both, times, HALF_READ, "that type of memory"),
        (bcr(NOR) | both, times, HALF_WRITE, "that type of memory"),
        (psram | EXTMOD, times, HALF_READ, "EXTMOD"),
        (psram | ASYNCWAIT, times, HALF_READ, "ASYNCWAIT"),
        (psram, times & !ACCMOD | 1 << 28, HALF_READ, "ACCMOD"),
        (psram | WAITEN | WAITCFG, times, HALF_WRITE, "WAITCFG"),
        (psram | 5 << 16, times, HALF_READ, "CPSIZE"),
        (psram & !MWID | MUXEN, times, HALF_READ, "MUXEN"),
        (psram, times & !CLKDIV, HALF_READ, "CLKDIV at 0"),
    ] {
        let mut b = bench();
        b.bank(1, bcr, btr, TIMES_RESET);
        let fault = b.stops(op);
        assert!(fault.contains(what), "{what}: {fault}");
    }
    let mut b = bench();
    b.bank(1, bcr(PSRAM) | CCLKEN, times, TIMES_RESET).bank(2, psram, times, TIMES_RESET);
    let fault = b.stops(Read(Size::Half, WINDOW + BANK_SIZE));
    assert!(fault.contains("bank 1 asynchronous"), "{fault}");
    b = bench();
    b.poke(FMC + reg::BTR1, times & !CLKDIV);
    let fault = b.mcu.write(FMC + reg::BCR1, Size::Word, psram | CCLKEN).unwrap_err().to_string();
    assert!(fault.contains("CLKDIV at 0"), "{fault}");
}

/// Section 27.6.4: "DATAST ≥ 4 × HCLK" at least, with an NWAIT that is not
/// active.
#[test]
fn a_datast_of_4_is_enough_for_asyncwait() {
    let mut b = bench();
    b.answer = Some(0x55AA);
    b.bank(1, bcr(SRAM) | ASYNCWAIT, times([1, 1, 4, 0], 0), TIMES_RESET);
    let nwait = b.nwait;
    b.mcu.sim.drive(nwait, Drive::High);
    assert_eq!(b.run(&[HALF_READ]), [0x55AA]);
}

/// BURSTEN is for reads, and CBURSTRW for writes: the others are asynchronous.
#[test]
fn the_synchronous_modes_are_for_one_direction() {
    let mut b = bench();
    b.answer = Some(0x55AA);
    b.bank(1, bcr(PSRAM) | CBURSTRW, FAST, TIMES_RESET);
    assert_eq!(b.run(&[HALF_READ]), [0x55AA]);
    b.bank(1, bcr(PSRAM) | BURSTEN, FAST, TIMES_RESET);
    b.run(&[HALF_WRITE]);
    assert_eq!(b.findings(), []);
}

/// RCC_AHB2ENR2's FSMCEN and RCC_AHB2RSTR2's FSMCRST (sections 11.8.32 and
/// 11.8.24).
#[test]
fn the_fsmc_has_its_clock_and_its_reset() {
    const AHB2RSTR2: u32 = 0x4602_0C68;
    let mut b = bench();
    b.bank(1, bcr(SRAM), FAST, TIMES_RESET);
    b.poke(AHB2RSTR2, 1).poke(AHB2RSTR2, 0);
    assert_eq!(b.peek(FMC + reg::BCR1), BCR_RESET[0]);
    b.pass(CYCLE * 2);
    assert_eq!(b.wave(NE[0], b.now() - CYCLE, 1), "1");
    b.bank(1, bcr(SRAM), FAST, TIMES_RESET);
    b.answer = Some(0x4321);
    assert_eq!(b.run(&[HALF_READ]), [0x4321]);
    b.poke(AHB2ENR2, 0);
    assert!(b.mcu.read(FMC + reg::BCR1, Size::Word).is_err());
    assert!(b.stops(HALF_READ).contains("clock disabled"));
}

/// The FSMC stands still without its clock in the middle of an access, which is
/// a finding.
#[test]
fn stopping_the_clock_during_an_access_is_a_finding() {
    let mut b = bench();
    b.bank(1, bcr(SRAM), times([1, 1, 100, 0], 0), TIMES_RESET);
    b.ops_write(&[HALF_WRITE]);
    b.pass(CYCLE * 60);
    let kinds: Vec<_> = b.findings().iter().map(|finding| finding.0).collect();
    assert_eq!(kinds, []);
    let fault = b.mcu.write(AHB2ENR2, Size::Word, 0).unwrap_err().to_string();
    assert!(fault.contains(BY), "{fault}");
}

/// The manual does not say what Stop mode does to an access.
#[test]
fn stop_mode_during_an_access_is_a_fault() {
    /// The system control register of the core, with SLEEPDEEP.
    const SCR: u32 = 0xE000_ED10;
    for (datast, is_busy) in [(1, false), (255, true)] {
        let mut b = bench();
        b.bank(1, bcr(SRAM), times([1, 1, datast, 0], 0), TIMES_RESET);
        b.ops_write(&[Write(Size::Word, SCR, 1 << 2), HALF_WRITE, Op::Sleep]);
        let result = b.mcu.advance_to(b.now() + Time::from_us(200));
        let fault = result.err().map(|fault| fault.to_string());
        let refused = fault.is_some_and(|fault| fault.contains("Stop mode during an access"));
        assert_eq!(refused, is_busy);
    }
}

/// ES0499 rev 12 section 2.5.4: "Burst byte write operations to PSRAM do not
/// work", on revisions W and U.
#[test]
fn a_burst_of_bytes_from_the_gpdma_to_a_psram_is_an_erratum() {
    const SOURCE: u32 = 0x2000_2000;
    for (revision, kind, width, beats, is_met) in [
        ("U", PSRAM, 0, 4, true),
        ("W", PSRAM, 0, 4, true),
        ("X", PSRAM, 0, 4, false),
        ("U", SRAM, 0, 4, false),
        ("U", PSRAM, 1, 4, false),
        ("U", PSRAM, 0, 1, false),
    ] {
        let mut b = board(config(revision));
        b.mcu.sim.allow(FindingKind::Erratum);
        b.bank(1, bcr(kind), FAST, TIMES_RESET);
        for offset in (0..8).step_by(4) {
            b.poke(SOURCE + offset, 0x0403_0201 + offset);
        }
        // SBL_1 and DBL_1 are one less than the beats.
        let burst = (beats - 1) << 4 | (beats - 1) << 20;
        let tr1 = width | width << 16 | burst | SINC | DINC;
        const SWREQ: u32 = 1 << 9;
        channel(&mut b.mcu, GPDMA, 0, [tr1, SWREQ, 8, SOURCE, WINDOW]).unwrap();
        b.pass(CYCLE * 200);
        let erratum = b.findings().iter().any(|finding| finding.0 == FindingKind::Erratum);
        assert_eq!(erratum, is_met, "{revision} {kind} {width} {beats}");
        assert!(b.mcu.nets().history(b.net(NWE)).len() >= 8);
    }
}

/// DCACHE1 is in front of the FSMC's memories too (RM0456 rev 7 section 9.4),
/// and would not see that the memory has changed.
#[test]
fn a_read_from_dcache1_that_would_be_stale_is_a_fault() {
    const DCACHE1_CR: u32 = 0x4003_1400;
    const AHB1ENR: u32 = 0x4602_0C88;
    const DCACHE1EN: u32 = 1 << 30;
    for enabled in [0, 1] {
        let mut b = bench();
        b.bank(1, bcr(SRAM), FAST, TIMES_RESET).or(AHB1ENR, DCACHE1EN).poke(DCACHE1_CR, enabled);
        b.answer = Some(0x1234);
        assert_eq!(b.run(&[HALF_READ, HALF_READ]), [0x1234; 2]);
        // What the core writes goes into its line.
        b.answer = Some(0x5678);
        let write = Write(Size::Half, WINDOW, 0x5678);
        assert_eq!(b.run(&[write, HALF_READ])[1], 0x5678);
        b.answer = Some(0x9ABC);
        b.ops_write(&[HALF_READ]);
        let mut result = Ok(());
        for _ in 0..200 {
            let now = b.now();
            result = result.and_then(|()| b.mcu.advance_to(now + QUARTER).map(|_| ()));
            if result.is_err() {
                break;
            }
            b.answer_drive();
        }
        assert_eq!(result.is_err(), enabled == 1);
    }
}
